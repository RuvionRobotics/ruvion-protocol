//! Host-side client core — the pure-logic mirror of [`Session`](super::Session).
//!
//! Everything a correct protocol client must get right lives HERE, testable
//! without a socket: the seq counter, the latest-only event channel
//! deduplication (including the swallow-history rule on first contact), and the
//! rolling QUERY/CONFIG token. The I/O shell ([`host`](super::host), `std`-only)
//! is deliberately thin: socket + two threads + blocking waits, no protocol
//! decisions.
//!
//! Like [`Session`](crate::Session), this is `no_std` and allocation-free — a client core can
//! run on another microcontroller as well as inside the Python bindings.

use super::wire::{self, ArmCommand, CommandMsg, DesiredMode, GripperCommand, TelemetryMsg};

/// Why a calibration run ended without applying fits (EVT_CALIB_FAILED detail).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibFail {
    /// The command stream went stale mid-run (watchdog).
    Stream,
    /// The fit was rejected as implausible.
    Fit,
    /// The flash write failed (also latched as FAULT_CALIB_FLASH).
    Flash,
    /// The host streamed `desired = Idle` mid-run.
    HostAbort,
    /// This firmware cannot calibrate over the protocol.
    Unavailable,
    /// Already calibrated this power cycle — the run COMPLETED earlier; a
    /// power reset is required to calibrate again.
    OncePerBoot,
    /// The arm this firmware calibrates is not in use.
    ArmNotInUse,
    /// The other arm does not hang at home, at rest, as the run was planned.
    OtherArmNotHome,
    Other(u16),
}

impl CalibFail {
    fn from_detail(d: u16) -> Self {
        match d {
            wire::CALIB_FAIL_STREAM => Self::Stream,
            wire::CALIB_FAIL_FIT => Self::Fit,
            wire::CALIB_FAIL_FLASH => Self::Flash,
            wire::CALIB_FAIL_ABORTED => Self::HostAbort,
            wire::CALIB_FAIL_UNAVAILABLE => Self::Unavailable,
            wire::CALIB_FAIL_ONCE_PER_BOOT => Self::OncePerBoot,
            wire::CALIB_FAIL_ARM_NOT_IN_USE => Self::ArmNotInUse,
            wire::CALIB_FAIL_OTHER_ARM_NOT_HOME => Self::OtherArmNotHome,
            other => Self::Other(other),
        }
    }
}

impl core::fmt::Display for CalibFail {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Stream => "the command stream was lost during the run",
            Self::Fit => "the fit was rejected as implausible",
            Self::Flash => "the result could not be written to flash",
            Self::HostAbort => "aborted by the host",
            Self::Unavailable => "the robot cannot run it now, or its firmware has none",
            Self::OncePerBoot => "already calibrated since the robot started; restart it to calibrate again",
            Self::ArmNotInUse => "the arm this robot's firmware calibrates is not in use (see `arms` of the session config)",
            Self::OtherArmNotHome => {
                "the other arm does not hang at home: every joint of it has to be near 0 and at rest, \
                 even when that arm is not in use"
            }
            Self::Other(code) => return write!(f, "reason {code}"),
        })
    }
}

/// Why the energising doorway refused `desired != Idle` (EVT_OPERATE_REJECTED
/// detail bitmask).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reject(pub u16);

impl Reject {
    pub fn no_calibration(self) -> bool {
        self.0 & wire::REJ_NO_CALIB != 0
    }
    pub fn bus(self) -> bool {
        self.0 & wire::REJ_BUS != 0
    }
    pub fn fault_latched(self) -> bool {
        self.0 & wire::REJ_FAULT_LATCHED != 0
    }
    /// A drive service (zero / calibration of one drive) is running.
    pub fn service_running(self) -> bool {
        self.0 & wire::REJ_SERVICE != 0
    }
    /// A drive runs other firmware than the robot carries for it, or has not said which.
    pub fn drive_firmware(self) -> bool {
        self.0 & wire::REJ_DRIVE_FIRMWARE != 0
    }
}

/// A deduplicated, decoded protocol event (TELEMETRY's latest-only channel).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    WatchdogTripped,
    /// Fault latch SET (detail = fault bits). Stream Idle to acknowledge + clear.
    FaultLatched(u16),
    FaultCleared,
    CalibDone,
    CalibFailed(CalibFail),
    OperateRejected(Reject),
    ConfigApplied,
    ConfigRejected,
    Unknown { code: u8, detail: u16 },
}

impl Event {
    fn decode(code: u8, detail: u16) -> Self {
        match code {
            wire::EVT_WATCHDOG_TRIPPED => Self::WatchdogTripped,
            wire::EVT_FAULT_LATCHED => Self::FaultLatched(detail),
            wire::EVT_FAULT_CLEARED => Self::FaultCleared,
            wire::EVT_CALIB_DONE => Self::CalibDone,
            wire::EVT_CALIB_FAILED => Self::CalibFailed(CalibFail::from_detail(detail)),
            wire::EVT_OPERATE_REJECTED => Self::OperateRejected(Reject(detail)),
            wire::EVT_CONFIG_APPLIED => Self::ConfigApplied,
            wire::EVT_CONFIG_REJECTED => Self::ConfigRejected,
            code => Self::Unknown { code, detail },
        }
    }
}

/// The pure client state machine. The I/O shell owns exactly one, feeds every
/// received robot datagram in, and pulls one [`CommandMsg`] per stream period.
pub struct ClientCore {
    seq: u32,
    desired: DesiredMode,
    left: ArmCommand,
    right: ArmCommand,
    left_gripper: GripperCommand,
    right_gripper: GripperCommand,
    /// Last event sequence seen; `None` until the first TELEMETRY — whose event
    /// is HISTORY (latest-only channel), swallowed as the dedup baseline.
    evt_seen: Option<u32>,
    token: u32,
}

impl ClientCore {
    /// `token_seed`: any per-session value (e.g. from the OS clock) so a
    /// restarted client's QUERY/CONFIG tokens don't collide with its former
    /// self's in-flight echoes.
    pub fn new(token_seed: u32) -> Self {
        Self {
            seq: 0,
            desired: DesiredMode::Idle,
            left: ArmCommand::ZERO,
            right: ArmCommand::ZERO,
            left_gripper: GripperCommand::ZERO,
            right_gripper: GripperCommand::ZERO,
            evt_seen: None,
            token: token_seed,
        }
    }

    /// The next QUERY/CONFIG token (rolling — each request gets its own, the
    /// echo identifies the reply).
    pub fn next_token(&mut self) -> u32 {
        self.token = self.token.wrapping_add(1);
        self.token
    }

    pub fn set_desired(&mut self, desired: DesiredMode) {
        self.desired = desired;
    }

    pub fn desired(&self) -> DesiredMode {
        self.desired
    }

    /// The command the stream carries for `arm` now.
    pub fn arm_command(&self, arm: crate::Arm) -> ArmCommand {
        match arm {
            crate::Arm::Left => self.left,
            crate::Arm::Right => self.right,
        }
    }

    /// The command the stream carries for `arm`'s gripper now.
    pub fn gripper_command(&self, arm: crate::Arm) -> GripperCommand {
        match arm {
            crate::Arm::Left => self.left_gripper,
            crate::Arm::Right => self.right_gripper,
        }
    }

    pub fn set_gripper(&mut self, arm: crate::Arm, cmd: GripperCommand) {
        match arm {
            crate::Arm::Left => self.left_gripper = cmd,
            crate::Arm::Right => self.right_gripper = cmd,
        }
    }

    pub fn set_left(&mut self, cmd: ArmCommand) {
        self.left = cmd;
    }

    pub fn set_right(&mut self, cmd: ArmCommand) {
        self.right = cmd;
    }

    /// Build the next stream COMMAND (seq increments; latest targets ride).
    pub fn command(&mut self) -> CommandMsg {
        self.seq = self.seq.wrapping_add(1);
        CommandMsg {
            seq: self.seq,
            desired: self.desired,
            left: self.left,
            right: self.right,
            left_gripper: self.left_gripper,
            right_gripper: self.right_gripper,
        }
    }

    /// Digest a TELEMETRY: returns the decoded event if it is NEW (dedup by
    /// `evt_seq`; the first telemetry's event is history and sets the baseline
    /// silently).
    pub fn on_telemetry(&mut self, t: &TelemetryMsg) -> Option<Event> {
        let first_contact = self.evt_seen.is_none();
        let new = self.evt_seen != Some(t.evt_seq) && t.evt_code != wire::EVT_NONE;
        self.evt_seen = Some(t.evt_seq);
        if first_contact || !new {
            return None;
        }
        Some(Event::decode(t.evt_code, t.evt_detail))
    }
}
