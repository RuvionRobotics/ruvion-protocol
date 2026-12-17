//! Wire format of the host protocol: fixed-size little-endian datagrams,
//! hand-parsed and hand-encoded — no serde, no alloc. The parser is fuzz-safe
//! by construction: exact length, magic/version, in-range enums and finite
//! floats, or the datagram is dropped (return `None`; the caller counts drops).
//!
//! Byte-exact layouts live in `docs/protocol.md` §3 — keep both in sync; the
//! round-trip tests in `tests.rs` are the executable spec.

use crate::Arm;

pub const MAGIC: [u8; 2] = *b"LG";
/// The protocol's MAJOR version, carried in every header (see the crate docs).
pub const VERSION: u8 = 1;
/// The robot's UDP port.
pub const PORT: u16 = 47700;

pub const MSG_COMMAND: u8 = 0x01;
pub const MSG_QUERY: u8 = 0x02;
pub const MSG_SESSION_CONFIG: u8 = 0x03;
/// Drive service (zero / encoder or motor calibration / abort / status) for ONE
/// drive. Only on robots that report [`CAP_DRIVE_SERVICE`]. (0x04/0x84 were
/// CONNECT/CONNECT_ACK and stay retired, so a leftover sender of those can
/// never be mistaken for this.)
pub const MSG_DRIVE_SERVICE: u8 = 0x05;
/// Read the robot's URDF from an offset. Only on robots that report
/// [`CAP_URDF_READ`].
pub const MSG_URDF_READ: u8 = 0x06;
/// A piece of a firmware image for the robot or one of its drives. Only on
/// robots that report [`CAP_FIRMWARE_UPDATE`].
pub const MSG_FIRMWARE_WRITE: u8 = 0x07;
/// Start the firmware image that has arrived whole. Only with
/// [`CAP_FIRMWARE_UPDATE`].
pub const MSG_FIRMWARE_APPLY: u8 = 0x08;
/// The firmware that runs on trial stays: the host has heard it. Only with
/// [`CAP_FIRMWARE_UPDATE`].
pub const MSG_FIRMWARE_CONFIRM: u8 = 0x09;
/// Read the robot's calibration record from an offset. Only on robots that
/// report [`CAP_CALIBRATION_READ`].
pub const MSG_CALIBRATION_READ: u8 = 0x0A;
pub const MSG_TELEMETRY: u8 = 0x81;
pub const MSG_INFO: u8 = 0x82;
pub const MSG_CONFIG_ACK: u8 = 0x83;
pub const MSG_SERVICE_ACK: u8 = 0x85;
pub const MSG_URDF_CHUNK: u8 = 0x86;
pub const MSG_FIRMWARE_ACK: u8 = 0x87;
pub const MSG_CALIBRATION_CHUNK: u8 = 0x8A;

pub const COMMAND_LEN: usize = 352;
pub const QUERY_LEN: usize = 8;
pub const SESSION_CONFIG_LEN: usize = 20;
/// A SESSION_CONFIG without `arms`, as before alpha.8: what a host sends that names no
/// arms, so that older firmware takes it.
pub const SESSION_CONFIG_LEN_ALPHA7: usize = 19;
pub const TELEMETRY_LEN: usize = 287;
pub const INFO_LEN: usize = 372;
/// INFO as firmware of alpha.10 sends it, with the first drive fault's detail as i16 and
/// without its cause and the recent drive faults: still read (cause 0, none recent).
pub const INFO_LEN_ALPHA10: usize = 263;
/// How many of the latest drive faults INFO carries ([`InfoMsg::recent_drive_faults`]).
pub const RECENT_DRIVE_FAULTS: usize = 8;
/// Where they start in INFO, and the bytes each takes.
const RECENT_DRIVE_FAULTS_AT: usize = 268;
const DRIVE_FAULT_NOTE_LEN: usize = 13;
/// INFO as firmware before alpha.10 sends it, without the first drive fault's detail: still
/// read (it comes out as 0).
pub const INFO_LEN_ALPHA9: usize = 261;
/// INFO as firmware before alpha.6 sends it, without the drive faults: still read (they
/// come out as none), so a host can update a robot that runs such firmware.
pub const INFO_LEN_ALPHA5: usize = 237;
pub const CONFIG_ACK_LEN: usize = 23;
pub const DRIVE_SERVICE_LEN: usize = 12;
pub const SERVICE_ACK_LEN: usize = 28;
/// SERVICE_ACK as firmware before alpha.7 sends it, without the drive's temperatures and
/// supply: still read (they come out as unknown).
pub const SERVICE_ACK_LEN_ALPHA6: usize = 20;
pub const URDF_READ_LEN: usize = 12;
/// A URDF_CHUNK is this header followed by up to [`URDF_CHUNK_MAX`] bytes of
/// the URDF, so it is the one datagram whose length varies.
pub const URDF_CHUNK_HEADER_LEN: usize = 20;
/// The most URDF bytes one URDF_CHUNK carries. Keeps the datagram well inside
/// one Ethernet frame, so it is never fragmented.
pub const URDF_CHUNK_MAX: usize = 1024;
pub const CALIBRATION_READ_LEN: usize = 12;
/// A CALIBRATION_CHUNK is laid out like a URDF_CHUNK: this header, then up to
/// [`CALIBRATION_CHUNK_MAX`] bytes of the record.
pub const CALIBRATION_CHUNK_HEADER_LEN: usize = 20;
pub const CALIBRATION_CHUNK_MAX: usize = 1024;
/// Big enough for any protocol datagram (RX/TX scratch).
/// A FIRMWARE_WRITE is this header followed by up to [`FIRMWARE_CHUNK_MAX`]
/// bytes of the image, so its length varies too.
pub const FIRMWARE_WRITE_HEADER_LEN: usize = 24;
/// The most image bytes one FIRMWARE_WRITE carries.
pub const FIRMWARE_CHUNK_MAX: usize = 1024;
pub const FIRMWARE_APPLY_LEN: usize = 20;
pub const FIRMWARE_CONFIRM_LEN: usize = 16;
pub const FIRMWARE_ACK_LEN: usize = 24;
/// The longest datagram either side sends: a full FIRMWARE_WRITE.
pub const MAX_LEN: usize = FIRMWARE_WRITE_HEADER_LEN + FIRMWARE_CHUNK_MAX;
const _: () = assert!(MAX_LEN >= URDF_CHUNK_HEADER_LEN + URDF_CHUNK_MAX);

// INFO capability bits: what this robot implements beyond the core
// (COMMAND / QUERY / SESSION_CONFIG / TELEMETRY, which every robot has).
/// DRIVE_SERVICE: zero and calibrate single drives over the protocol.
pub const CAP_DRIVE_SERVICE: u16 = 1 << 0;
/// URDF_READ: the robot hands out the URDF it was built from.
pub const CAP_URDF_READ: u16 = 1 << 1;
/// FIRMWARE_WRITE / FIRMWARE_APPLY: the robot takes a new firmware over the
/// link, for itself (drive [`FIRMWARE_ROBOT`]).
pub const CAP_FIRMWARE_UPDATE: u16 = 1 << 2;
/// DRIVE_SERVICE UPDATE_FIRMWARE: the robot carries its drives' firmware and
/// puts it on a drive that runs another.
pub const CAP_DRIVE_FIRMWARE: u16 = 1 << 3;
/// CALIBRATION_READ: the robot hands out the calibration it runs with.
pub const CAP_CALIBRATION_READ: u16 = 1 << 4;
/// SESSION_CONFIG `arms`: the robot runs with one of its arms alone, the other
/// not energised.
pub const CAP_ARM_SELECT: u16 = 1 << 5;

// TELEMETRY state_flags bits.
pub const FLAG_STOPPING: u8 = 1 << 0;
pub const FLAG_FAULT_LATCHED: u8 = 1 << 1;
pub const FLAG_CALIB_PRESENT: u8 = 1 << 2;
pub const FLAG_BUS_HEALTHY: u8 = 1 << 3;
/// Operating, but the stream is in a gap: the arm stopped following and holds.
pub const FLAG_HOLDING: u8 = 1 << 4;
/// The robot's firmware came with an update and runs on trial: it stays once
/// the host confirms it (FIRMWARE_CONFIRM), and the robot goes back to the
/// firmware before if that does not come.
pub const FLAG_TRIAL: u8 = 1 << 5;
// b4 is FREE (it carried the retired stiffness governor's `gain_governed`).

// Fault-cause bits (TELEMETRY/INFO `fault_bits`; latched until acknowledged).
pub const FAULT_BUS_DEAD: u16 = 1 << 0;
pub const FAULT_DRIVE_FAULT: u16 = 1 << 1;
pub const FAULT_DRIVE_DROPOUT: u16 = 1 << 2;
pub const FAULT_SENSOR: u16 = 1 << 3;
pub const FAULT_CALIB_FLASH: u16 = 1 << 4;
/// The MOTION watchdog tripped: the host's stream went stale while energised and
/// the arm was quick-stopped. A latching fault like any other (2026-07-17) — it
/// used to quick-stop and then let the SAME stream re-qualify on its own after
/// ~100 ms, which turns a stuttering stream into an enable→trip→enable cycle
/// (felt as the arm juddering). Recovery is the normal fault ack: stream
/// `desired = Idle`, then operate again.
pub const FAULT_WATCHDOG: u16 = 1 << 5;

// Event codes (latest-only; ride every TELEMETRY until replaced).
pub const EVT_NONE: u8 = 0;
pub const EVT_WATCHDOG_TRIPPED: u8 = 1;
pub const EVT_FAULT_LATCHED: u8 = 2;
pub const EVT_FAULT_CLEARED: u8 = 3;
pub const EVT_CALIB_DONE: u8 = 4;
pub const EVT_CALIB_FAILED: u8 = 5;
pub const EVT_OPERATE_REJECTED: u8 = 6;
pub const EVT_CONFIG_APPLIED: u8 = 7;
pub const EVT_CONFIG_REJECTED: u8 = 8;

// EVT_CALIB_FAILED detail codes.
pub const CALIB_FAIL_STREAM: u16 = 1;
pub const CALIB_FAIL_FIT: u16 = 2;
pub const CALIB_FAIL_FLASH: u16 = 3;
pub const CALIB_FAIL_ABORTED: u16 = 4;
/// Reserved (was: firmware without protocol calibration).
pub const CALIB_FAIL_UNAVAILABLE: u16 = 5;
/// Already calibrated this power cycle — power-cycle the robot to recalibrate
/// (one successful run per boot, by design; aborted runs stay retryable).
pub const CALIB_FAIL_ONCE_PER_BOOT: u16 = 6;
/// The arm the robot's firmware calibrates is not in use (SESSION_CONFIG `arms`).
pub const CALIB_FAIL_ARM_NOT_IN_USE: u16 = 7;
/// The other arm does not hang at home, at rest: the run's motion was planned with it
/// there, whether it is in use or not.
pub const CALIB_FAIL_OTHER_ARM_NOT_HOME: u16 = 8;

// EVT_OPERATE_REJECTED detail bits.
pub const REJ_NO_CALIB: u16 = 1 << 0;
pub const REJ_BUS: u16 = 1 << 1;
// bit 2 (was REJ_NONCE) is retired — there is no connection nonce any more.
pub const REJ_FAULT_LATCHED: u16 = 1 << 3;
/// A drive service (zero/calibration of one drive) is running.
pub const REJ_SERVICE: u16 = 1 << 4;
/// A drive runs other firmware than the robot carries for it: DRIVE_SERVICE
/// UPDATE_FIRMWARE puts the right one on it.
pub const REJ_DRIVE_FIRMWARE: u16 = 1 << 5;

// CONFIG_ACK status codes.
pub const CONFIG_OK: u8 = 0;
pub const CONFIG_NOT_IDLE: u8 = 1;
pub const CONFIG_OUT_OF_RANGE: u8 = 2;

// SERVICE_ACK status codes.
/// STATUS asked about a drive that has no job (none ran, or another drive's).
pub const SVC_NONE: u8 = 0;
pub const SVC_RUNNING: u8 = 1;
pub const SVC_DONE: u8 = 2;
/// Ran and failed; `reason` is a `SVC_FAIL_*`, `drive_error` the drive's own code.
pub const SVC_FAILED: u8 = 3;
/// Not started; `reason` is a `SVC_REFUSE_*`.
pub const SVC_REFUSED: u8 = 4;
/// Stopped by an ABORT.
pub const SVC_ABORTED: u8 = 5;

// SERVICE_ACK reason codes, for SVC_REFUSED.
/// The session is not IDLE (operating, calibrating) or a fault is latched.
pub const SVC_REFUSE_NOT_IDLE: u8 = 1;
/// Another job is running — one drive at a time, whichever the op.
pub const SVC_REFUSE_BUSY: u8 = 2;
/// No such drive on this robot, or it does not answer.
pub const SVC_REFUSE_NO_DRIVE: u8 = 3;
/// The drive is there, but cannot be zeroed or calibrated over its bus (on a
/// robot that offers drive services for some of its drives, e.g. one arm on a
/// bus that has them and one on a bus that has not).
pub const SVC_REFUSE_UNSUPPORTED: u8 = 4;
/// The drive runs other firmware than the robot carries for it: ZERO and the
/// calibrations wait for UPDATE_FIRMWARE.
pub const SVC_REFUSE_FIRMWARE: u8 = 5;

// SERVICE_ACK reason codes, for SVC_FAILED.
pub const SVC_FAIL_TIMEOUT: u8 = 1;
/// The drive went to Fault; its error code is in `drive_error`.
pub const SVC_FAIL_DRIVE_FAULT: u8 = 2;
/// Zero: the drive does not read ~0 after a restart. Calibration: the drive
/// rejected what it measured on its re-check.
pub const SVC_FAIL_NOT_STORED: u8 = 3;
/// The host stopped repeating the request while a calibration ran (dead man).
pub const SVC_FAIL_HOST_SILENT: u8 = 4;
/// The drive has no calibration; ZERO needs a calibrated drive.
pub const SVC_FAIL_UNCALIBRATED: u8 = 5;
/// UPDATE_FIRMWARE: the drive did not take the firmware, or does not run it
/// after its restart (it went back to the one before).
pub const SVC_FAIL_FIRMWARE: u8 = 6;

/// The host's declared mode — carried in EVERY command (desired-state pattern:
/// idempotent, so packet loss needs no acknowledgement; the stream is the retry).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DesiredMode {
    Idle,
    Operate,
    Calibrate,
}

/// One arm's share of a COMMAND: the target motion (angles, rates,
/// accelerations) and the host time it is valid at, the feedforward torque
/// and the per-joint stiffness scale (the gain door turns each into kp/kd).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArmCommand {
    pub target_position: [f32; 7],
    pub target_velocity: [f32; 7],
    /// [rad/s²]; with a stamp the robot rides the target, see `stamp_us`.
    pub target_acceleration: [f32; 7],
    pub tau_ff: [f32; 7],
    pub scale: [f32; 7],
    /// The host time [µs, wrapping] the target motion is valid at, on the
    /// host's monotonic clock; 0: unstamped. With a stamp the robot carries
    /// the target on to its own now (it estimates the host clock from the
    /// stamps), so network jitter does not shake it, and follows it exactly
    /// while it keeps within the robot's limits. Unstamped, the target is
    /// taken as of its arrival.
    pub stamp_us: u32,
}

impl ArmCommand {
    /// Hold-at-zero with zero authority — the parse-independent safe default.
    pub const ZERO: Self = Self {
        target_position: [0.0; 7],
        target_velocity: [0.0; 7],
        target_acceleration: [0.0; 7],
        tau_ff: [0.0; 7],
        scale: [0.0; 7],
        stamp_us: 0,
    };
}

/// One arm's gripper share of a COMMAND: the closing force [N] at the jaws,
/// 0 or more. It is the gripper's one command. The robot pulls the jaws open
/// with a spring of its own that grows as they close, so in free air a force
/// is an opening (0: open), and on an object the grip is the force less the
/// spring there. Ignored for an arm without a gripper.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GripperCommand {
    pub force: f32,
}

impl GripperCommand {
    /// No force: the gripper opens.
    pub const ZERO: Self = Self { force: 0.0 };
}

/// The 250 Hz host command (latest wins by `seq`).
///
/// Wire bytes 8..12 are RESERVED (sent zero) — they carried the connection
/// nonce before the connection model was retired; kept as padding so the
/// datagram length and every downstream offset are unchanged.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CommandMsg {
    pub seq: u32,
    pub desired: DesiredMode,
    pub left: ArmCommand,
    pub right: ArmCommand,
    /// Each arm's gripper.
    pub left_gripper: GripperCommand,
    pub right_gripper: GripperCommand,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QueryMsg {
    pub token: u32,
}

/// Session envelope derating + stream timing, applied only while not energised.
///
/// A PARTIAL UPDATE: every field has a "keep the current value" encoding — `0` for
/// the derates/divider/cycles, `GRAV_COMP_KEEP` for gravity. Still idempotent
/// (sending the same message twice changes nothing), but naming one field can
/// never move another. `0` is outside every valid range, so it is unambiguous.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SessionConfigMsg {
    pub token: u32,
    /// `0` = keep current, else the absolute derate ∈ [0.1, 1].
    pub gain_derate: f32,
    /// `0` = keep current, else the absolute derate ∈ [0.2, 1].
    pub vel_derate: f32,
    /// Cyclic COMMAND + TELEMETRY period as 2 kHz TICKS PER MESSAGE (the divider):
    /// rate = 2000/divider Hz, `2..=200` (1000..10 Hz). 0 = keep current. Ticks, not
    /// Hz, so the acked rate is EXACT — no rounding (the host may offer an Hz helper).
    /// Faster is genuinely better here (measured: 1 kHz round-trips in 1.07 ms vs
    /// 2.52 ms at 250 Hz) — but only since the W5500 SPI runs at 50 MHz; see
    /// `SessionConfig::merge`.
    pub stream_divider: u16,
    /// Watchdog = this many stream cycles (2..=5); the effective timeout is
    /// `clamp(cycles × divider, 8, 600)` control ticks = 4..300 ms robot-side.
    /// RATE-RELATIVE by design: a faster stream notices loss faster.
    /// 0 = keep current.
    /// Gravity compensation, tri-state so config stays idempotent like the rest:
    /// 0 = keep current, 1 = ON (default, safe), 2 = OFF (pure torque mode — the
    /// policy provides its own gravity hold). OFF only removes the controller's
    /// gravity feedforward; the FAILURE path (watchdog/fault → quick-stop → the
    /// drives' eddy brake) is unchanged and model-independent, so torque mode
    /// does not weaken the safe state.
    pub gravity_comp: u8,
    /// The arms in use: bit 0 = left, bit 1 = right ([`ARMS_LEFT`], [`ARMS_RIGHT`],
    /// [`ARMS_BOTH`]); 0 = keep current. An arm not in use is not energised, its gripper
    /// neither, and its faults do not stop the other. Only robots with [`CAP_ARM_SELECT`].
    pub arms: u8,
}

/// The arms in use ([`SessionConfigMsg::arms`]), one bit each as in INFO's `connected`.
pub const ARMS_LEFT: u8 = 1 << 0;
pub const ARMS_RIGHT: u8 = 1 << 1;
pub const ARMS_BOTH: u8 = ARMS_LEFT | ARMS_RIGHT;

/// SessionConfigMsg::gravity_comp tri-state values.
pub const GRAV_COMP_KEEP: u8 = 0;
pub const GRAV_COMP_ON: u8 = 1;
pub const GRAV_COMP_OFF: u8 = 2;

/// The drive number of an arm's gripper in a DRIVE_SERVICE (its joints'
/// drives are 1..=7).
pub const GRIPPER_DRIVE: u8 = 8;

/// The `drive` of a FIRMWARE_WRITE / FIRMWARE_APPLY that means the robot's
/// own controller rather than one of an arm's drives (`arm` is then ignored).
pub const FIRMWARE_ROBOT: u8 = 0;

// FIRMWARE_ACK status.
/// No image is being received for this target.
pub const FW_NONE: u8 = 0;
/// Part of the image has arrived: `received` bytes from its start.
pub const FW_RECEIVING: u8 = 1;
/// All of it has arrived and its CRC is right: it can be applied.
pub const FW_COMPLETE: u8 = 2;
/// It is being started: the robot (or drive) restarts into it.
pub const FW_APPLYING: u8 = 3;
/// Not taken; `reason` says why.
pub const FW_REFUSED: u8 = 4;
/// Taken, but it went wrong; `reason` says how. The image is gone and has to
/// be sent again from its start.
pub const FW_FAILED: u8 = 5;
/// The answer to FIRMWARE_CONFIRM: the firmware that runs stays, from now on
/// or as it did already.
pub const FW_CONFIRMED: u8 = 6;

// FIRMWARE_ACK reason for REFUSED.
/// Firmware is only taken and applied in Idle with no drive service running.
pub const FW_REFUSE_NOT_IDLE: u8 = 1;
/// No such target, or the robot cannot update it.
pub const FW_REFUSE_NO_TARGET: u8 = 2;
/// Larger than the target has room for.
pub const FW_REFUSE_TOO_LARGE: u8 = 3;
/// A piece past what has arrived so far, or a new image that does not start
/// at offset 0. `received` says where to go on from.
pub const FW_REFUSE_OUT_OF_ORDER: u8 = 4;
/// FIRMWARE_APPLY for an image that has not arrived whole (or another one).
pub const FW_REFUSE_INCOMPLETE: u8 = 5;
/// FIRMWARE_CONFIRM names another build than the one that runs.
pub const FW_REFUSE_BUILD: u8 = 6;
/// The firmware that runs is on trial: no other image before it is confirmed
/// or given up, since that would overwrite the one to go back to.
pub const FW_REFUSE_TRIAL: u8 = 7;

// FIRMWARE_ACK reason for FAILED.
/// All bytes arrived, but their CRC is not the one announced.
pub const FW_FAIL_CRC: u8 = 1;
/// Writing it to flash failed.
pub const FW_FAIL_FLASH: u8 = 2;
/// All bytes arrived and their CRC is right, but they are not firmware for
/// this target.
pub const FW_FAIL_IMAGE: u8 = 3;

/// What a DRIVE_SERVICE asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServiceOp {
    /// Report the drive and its latest job; starts nothing.
    Status,
    /// Store where the drive's output stands now as its zero (drive flash),
    /// then restart it and check it reads ~0. Nothing moves.
    Zero,
    /// Calibrate the encoders only, keeping the stored motor parameters — what
    /// an assembled joint can do. **The drive moves**: a direct drive walks into
    /// both of its stops, a geared one turns its motor a revolution each way.
    CalibrateEncoders,
    /// Full calibration (motor parameters too). **The drive moves**, faster and
    /// further than for the encoders alone; meant for a free shaft.
    CalibrateMotor,
    /// Stop the running job on this drive now (the drive is restarted).
    Abort,
    /// Put the firmware the robot carries for this drive on it, unless it runs
    /// it already, and check it runs it after its restart. Only on robots with
    /// [`CAP_DRIVE_FIRMWARE`]. Nothing moves; the drive restarts.
    UpdateFirmware,
}

impl ServiceOp {
    pub const fn code(self) -> u8 {
        match self {
            Self::Status => 0,
            Self::Zero => 1,
            Self::CalibrateEncoders => 2,
            Self::CalibrateMotor => 3,
            Self::Abort => 4,
            Self::UpdateFirmware => 5,
        }
    }

    pub const fn from_code(c: u8) -> Option<Self> {
        Some(match c {
            0 => Self::Status,
            1 => Self::Zero,
            2 => Self::CalibrateEncoders,
            3 => Self::CalibrateMotor,
            4 => Self::Abort,
            5 => Self::UpdateFirmware,
            _ => return None,
        })
    }

    /// Whether the op makes the drive move.
    pub const fn moves(self) -> bool {
        matches!(self, Self::CalibrateEncoders | Self::CalibrateMotor)
    }
}

/// One service request for ONE drive of one arm. One-shot exchange like QUERY:
/// idempotent by `token`. A new token starts a job; the host then REPEATS the
/// same datagram (same token) until the ack says DONE / FAILED / ABORTED —
/// every repeat is answered with the job's current state and starts nothing.
/// While a moving job runs, the repeats are also its dead man: if they stop,
/// the robot aborts it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DriveServiceMsg {
    pub token: u32,
    pub arm: Arm,
    /// The arm's drive 1..=7 — a drive, not a joint: the wrist's two motors
    /// are drives 6 and 7 — or [`GRIPPER_DRIVE`], the arm's gripper's.
    pub drive: u8,
    pub op: ServiceOp,
}

/// The answer to a DRIVE_SERVICE, with a snapshot of the drive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServiceAckMsg {
    pub token: u32,
    pub arm: Arm,
    pub drive: u8,
    pub op: ServiceOp,
    /// `SVC_*`.
    pub status: u8,
    /// `SVC_REFUSE_*` / `SVC_FAIL_*`, 0 otherwise.
    pub reason: u8,
    /// Percent, while RUNNING.
    pub progress: u8,
    /// The drive's state code as it reports it (0xFF = no reply).
    pub drive_state: u8,
    /// The drive's error code (0 = none).
    pub drive_error: u8,
    /// The drive's position as it reports it [rad, output side, within half a
    /// turn of its zero] — after a ZERO, this is what proves it.
    pub position: f32,
    /// The drive's temperatures, supply and limits, as it last reported them.
    pub health: DriveHealth,
}

/// How a drive is doing, as it reports it in turn with the others: each field `None`
/// where the drive has not said (a bus that does not carry it, a drive without the
/// sensor, firmware before alpha.7).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DriveHealth {
    /// The drive's board [°C, whole degrees].
    pub board_celsius: Option<f32>,
    /// The motor's NTC [°C, whole degrees].
    pub ntc_celsius: Option<f32>,
    /// The motor's winding, from its resistance as the drive measures it [°C, whole degrees].
    pub winding_celsius: Option<f32>,
    /// The supply at the drive now [V, 10 mV steps].
    pub supply: Option<f32>,
    /// The lowest supply the drive reported since the robot started [V, 10 mV steps].
    pub supply_min: Option<f32>,
    /// What limits the drive now: `LIMIT_*` bits.
    pub limited: Option<u8>,
}

impl DriveHealth {
    pub const UNKNOWN: DriveHealth = DriveHealth {
        board_celsius: None,
        ntc_celsius: None,
        winding_celsius: None,
        supply: None,
        supply_min: None,
        limited: None,
    };
}

/// A temperature on the wire: whole degrees, i8; `i8::MIN` for none.
fn put_celsius(c: Option<f32>) -> u8 {
    match c.filter(|c| c.is_finite()) {
        Some(c) => (c + if c < 0.0 { -0.5 } else { 0.5 }).clamp(-127.0, 127.0) as i8 as u8,
        None => i8::MIN as u8,
    }
}

fn celsius_from(b: u8) -> Option<f32> {
    (b as i8 != i8::MIN).then_some(f32::from(b as i8))
}

/// A voltage on the wire: u16 in 10 mV; 0 for none.
fn put_volts(v: Option<f32>) -> u16 {
    v.filter(|v| v.is_finite() && *v > 0.0).map_or(0, |v| (v * 100.0 + 0.5).clamp(1.0, 65535.0) as u16)
}

fn volts_from(raw: u16) -> Option<f32> {
    (raw != 0).then_some(f32::from(raw) / 100.0)
}

/// Asks for the robot's URDF from `offset` on. The robot answers with one
/// URDF_CHUNK; the host walks the offsets until it has `total_len` bytes.
/// Read-only and stateless like QUERY, so it is answered in any mode, and a lost
/// answer is simply asked for again.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UrdfReadMsg {
    pub token: u32,
    pub offset: u32,
}

/// The fixed part of a URDF_CHUNK. The URDF bytes it carries come alongside,
/// from [`parse_urdf_chunk`]; they are not part of [`RobotMsg`], which holds no
/// borrowed data.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UrdfChunkMsg {
    pub token: u32,
    /// The whole URDF, in bytes.
    pub total_len: u32,
    /// Where this chunk's bytes sit in it. At or past `total_len` the chunk
    /// carries none.
    pub offset: u32,
    /// [`urdf_hash`] of the whole URDF, the same in every chunk. Lets the host
    /// check what it put together, and keep a cached copy until the robot's
    /// URDF changes.
    pub urdf_hash: u32,
}

/// Asks for the robot's calibration record from `offset` on: what its calibration
/// run measured of this unit (gravity, friction, inertia), as the robot uses it now.
/// Answered with one CALIBRATION_CHUNK; read-only and stateless like URDF_READ.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CalibrationReadMsg {
    pub token: u32,
    pub offset: u32,
}

/// The fixed part of a CALIBRATION_CHUNK; the record's bytes come alongside, from
/// [`parse_calibration_chunk`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CalibrationChunkMsg {
    pub token: u32,
    /// The whole record, in bytes.
    pub total_len: u32,
    /// Where this chunk's bytes sit in it. At or past `total_len` the chunk carries none.
    pub offset: u32,
    /// [`urdf_hash`] (FNV-1a) of the whole record, the same in every chunk: it changes
    /// when a calibration run stores a new one.
    pub hash: u32,
}

/// FNV-1a over the URDF bytes, as carried in every URDF_CHUNK.
pub fn urdf_hash(bytes: &[u8]) -> u32 {
    bytes.iter().fold(0x811c_9dc5u32, |h, &b| (h ^ b as u32).wrapping_mul(0x0100_0193))
}

/// The fixed part of a FIRMWARE_WRITE: which image, and where in it the bytes
/// that come alongside (from [`parse_firmware_write`]) sit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FirmwareWriteMsg {
    pub token: u32,
    pub arm: Arm,
    /// [`FIRMWARE_ROBOT`], or an arm's drive.
    pub drive: u8,
    /// The whole image, in bytes. With `image_crc` it names the image: a write
    /// of another starts over.
    pub total_len: u32,
    /// [`firmware_crc`] of the whole image.
    pub image_crc: u32,
    pub offset: u32,
}

/// Start the image named by `total_len` and `image_crc`, which has to have
/// arrived whole.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FirmwareApplyMsg {
    pub token: u32,
    pub arm: Arm,
    pub drive: u8,
    pub total_len: u32,
    pub image_crc: u32,
}

/// The firmware that runs, `build_id` as INFO reports it, stays. A robot whose
/// new firmware runs on trial ([`FLAG_TRIAL`]) goes back to the one before
/// unless it is told this: so a firmware stays only when the host has heard
/// it and it has heard the host.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FirmwareConfirmMsg {
    pub token: u32,
    pub arm: Arm,
    /// [`FIRMWARE_ROBOT`]: a robot confirms its drives itself.
    pub drive: u8,
    pub build_id: u32,
}

/// The robot's answer to FIRMWARE_WRITE, FIRMWARE_APPLY and FIRMWARE_CONFIRM.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FirmwareAckMsg {
    pub token: u32,
    pub arm: Arm,
    pub drive: u8,
    /// `FW_*`.
    pub status: u8,
    /// `FW_REFUSE_*` or `FW_FAIL_*`, 0 otherwise.
    pub reason: u8,
    /// Bytes of the image that have arrived, all from its start: where the
    /// host goes on from.
    pub received: u32,
    /// The image being received, 0 and 0 with none.
    pub total_len: u32,
    pub image_crc: u32,
}

/// CRC-32 (IEEE, as zlib) over a firmware image, as FIRMWARE_WRITE and
/// FIRMWARE_APPLY announce it.
pub fn firmware_crc(bytes: &[u8]) -> u32 {
    !firmware_crc_update(!0, bytes)
}

/// [`firmware_crc`] in pieces: start from `!0`, feed every piece in order,
/// and invert the result.
pub fn firmware_crc_update(crc: u32, bytes: &[u8]) -> u32 {
    bytes.iter().fold(crc, |crc, &byte| {
        (0..8).fold(crc ^ byte as u32, |crc, _| (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg()))
    })
}

/// Any valid host→robot datagram. A FIRMWARE_WRITE is not one of them: it
/// carries borrowed bytes, see [`parse_firmware_write`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HostMsg {
    Command(CommandMsg),
    Query(QueryMsg),
    Config(SessionConfigMsg),
    DriveService(DriveServiceMsg),
    UrdfRead(UrdfReadMsg),
    CalibrationRead(CalibrationReadMsg),
    FirmwareApply(FirmwareApplyMsg),
    FirmwareConfirm(FirmwareConfirmMsg),
}

/// One arm's share of a TELEMETRY.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArmTelemetry {
    pub position: [f32; 7],
    pub velocity: [f32; 7],
    pub torque_cmd: [f32; 7],
    pub torque_act: [f32; 7],
}

impl ArmTelemetry {
    pub const ZERO: Self = Self {
        position: [0.0; 7],
        velocity: [0.0; 7],
        torque_cmd: [0.0; 7],
        torque_act: [0.0; 7],
    };
}

/// One arm's gripper in a TELEMETRY: the opening between its jaws [m] and
/// how fast it grows [m/s], the closing force [N] commanded (as the robot
/// has taken it up) and the closing force its drive gives at the jaws (from
/// its measured torque; on an object, the grip). All zero and `present`
/// false for an arm without a gripper, or one whose drive does not answer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GripperTelemetry {
    pub present: bool,
    pub opening: f32,
    pub velocity: f32,
    pub force_cmd: f32,
    pub force_act: f32,
}

impl GripperTelemetry {
    pub const NONE: Self = Self { present: false, opening: 0.0, velocity: 0.0, force_cmd: 0.0, force_act: 0.0 };
}

/// The 250 Hz robot telemetry (state + event piggyback + both arms).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TelemetryMsg {
    pub tick: u32,
    pub state: u8,
    pub state_flags: u8,
    pub fault_bits: u16,
    pub last_cmd_seq: u32,
    pub cmd_age_ticks: u16,
    pub evt_seq: u32,
    pub evt_code: u8,
    pub evt_detail: u16,
    pub left: ArmTelemetry,
    pub right: ArmTelemetry,
    /// Calibration progress in percent (0..100), meaningful while the state is
    /// CALIBRATING; 0 otherwise. A ~15 min run is otherwise indistinguishable
    /// from a hang.
    pub calib_progress: u8,
    /// Each arm's gripper.
    pub left_gripper: GripperTelemetry,
    pub right_gripper: GripperTelemetry,
}

/// The QUERY response: identity, protocol version and capabilities, and the
/// session-effective limits. QUERY is read-only — anyone may ask, and the
/// answer commits nothing. A host asks it first and knows what it talks to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InfoMsg {
    pub token: u32,
    /// The protocol MINOR this robot implements (MAJOR is the header byte).
    pub protocol_minor: u8,
    /// `CAP_*` bits: what it implements beyond the core.
    pub capabilities: u16,
    pub state: u8,
    pub state_flags: u8,
    pub fault_bits: u16,
    pub build_id: u32,
    pub model_hash: u32,
    /// Connected arms, bit 0 = left, bit 1 = right (same encoding for `calib_present`).
    pub connected: u8,
    pub calib_present: u8,
    /// The connected arms in use, same encoding: the others are not energised
    /// ([`SessionConfigMsg::arms`]). All that are connected where the robot does not say.
    pub active: u8,
    /// Ticks without a command after which the arm stops following and holds.
    pub hold_ticks: u16,
    pub tau_limit: [f32; 7],
    pub v_max: [f32; 7],
    pub a_max: [f32; 7],
    pub kp_max: [f32; 7],
    pub kd_max: [f32; 7],
    pub pos_lo: [f32; 7],
    pub pos_hi: [f32; 7],
    pub gain_derate: f32,
    pub vel_derate: f32,
    /// Session-effective stream divider (2 kHz ticks per message; rate = 2000/divider Hz),
    /// and the motion watchdog: ticks without a command after which the host counts
    /// as gone, the arm is stopped and a fault latched.
    pub stream_divider: u16,
    pub watchdog_ticks: u16,
    /// Gravity compensation in force: 1 = ON (default), 0 = OFF (pure torque mode).
    pub gravity_comp: u8,
    /// The first drive that went into fault since the robot started, with what it said;
    /// [`DriveFaultNote::NONE`] while none has. The cause of a `FAULT_DRIVE_FAULT` that
    /// cleared again, as the drive reported it then.
    pub first_drive_fault: DriveFaultNote,
    /// How often a drive went into fault since the robot started (saturating).
    pub drive_faults: u16,
    /// The longest the robot's control cycle has computed since it started [µs]
    /// (of its 500 µs at 2 kHz); 0: not measured.
    pub cycle_max_us: u16,
    /// The lowest supply voltage a drive reported since the robot started [V]; 0: none
    /// reported (EtherCAT drives do not).
    pub supply_min: f32,
    /// The first drive that gave less torque than it was asked for since the robot
    /// started, at its power (the supply) or its speed: `code`'s low byte its `LIMIT_*`
    /// bits then, the high byte every `LIMIT_*` bit any drive reported since the robot
    /// started (the thermal ones too, which a drive can report at rest). The arm 0 while
    /// none gave way to power or speed (the high byte is kept even then).
    pub first_drive_limit: DriveFaultNote,
    /// How many of the drives' reports said so since the robot started (saturating; a
    /// CAN FD drive reports this about every 4 ms).
    pub drive_limits: u16,
    /// The latest drive faults since the robot started, oldest first, up to
    /// [`RECENT_DRIVE_FAULTS`]; the rest [`DriveFaultNote::NONE`]. Each with what its drive
    /// said, as `first_drive_fault`. `drive_faults` says how many there were in all.
    pub recent_drive_faults: [DriveFaultNote; RECENT_DRIVE_FAULTS],
}

/// Why a drive gives less torque than it was asked for ([`InfoMsg::first_drive_limit`]'s
/// `code`), one bit each: its board too hot,
pub const LIMIT_BOARD_HOT: u16 = 1;
/// its motor too hot,
pub const LIMIT_MOTOR_HOT: u16 = 1 << 1;
/// the supply: its voltage sagging, or the drive at its power,
pub const LIMIT_POWER: u16 = 1 << 2;
/// the motor at its speed,
pub const LIMIT_SPEED: u16 = 1 << 3;
/// more torque asked for than the drive is built to give (the command's, not counted as a
/// reason of the drive's own).
pub const LIMIT_TORQUE: u16 = 1 << 4;

/// A drive going into fault, as INFO keeps the first of them ([`InfoMsg::first_drive_fault`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DriveFaultNote {
    /// 0: none, 1: left arm, 2: right arm.
    pub arm: u8,
    /// The joint's drive, 1..=7; 8: the arm's gripper.
    pub drive: u8,
    /// The drive's error code as it reported it (the ruvion CAN FD drives' code; 0 where
    /// the bus does not carry one, as EtherCAT's cyclic data does not).
    pub code: u16,
    /// The robot's 2 kHz tick when it was seen (TELEMETRY's `tick`).
    pub tick: u32,
    /// Which of the checks behind `code` found it, as [`drive_error_detail`] reads it: 0 for
    /// a code with one check, for a drive that does not send it, and in
    /// [`InfoMsg::first_drive_limit`].
    pub cause: u8,
    /// What that check measured, as [`drive_error_detail`] reads it; 0 where it measures
    /// nothing, for a drive that does not send it, and in [`InfoMsg::first_drive_limit`].
    pub detail: i32,
}

impl DriveFaultNote {
    pub const NONE: Self = Self { arm: 0, drive: 0, code: 0, tick: 0, cause: 0, detail: 0 };
}

/// A ruvion CAN FD drive's error code ([`DriveFaultNote::code`], DRIVE_SERVICE's
/// `drive_error`) in words; "unknown" for one this protocol does not know.
pub fn drive_error_name(code: u16) -> &'static str {
    match code {
        0 => "none",
        1 => "command timeout",
        2 => "CAN bus off",
        3 => "watchdog reset",
        4 => "undervoltage",
        5 => "overvoltage",
        6 => "3V3 supply",
        7 => "board overtemperature",
        8 => "NTC defective",
        9 => "overcurrent",
        10 => "current offset",
        11 => "current sum",
        12 => "phase open",
        13 => "encoder communication",
        14 => "encoder signal weak",
        15 => "encoder jump",
        16 => "encoder mismatch",
        17 => "gate driver",
        18 => "gate driver config",
        19 => "overspeed",
        20 => "calibration",
        21 => "control overrun",
        22 => "winding overtemperature",
        23 => "motor overtemperature",
        24 => "encoder frozen",
        25 => "encoder speed",
        _ => "unknown",
    }
}

/// A drive fault's [`DriveFaultNote::cause`] and [`DriveFaultNote::detail`] in words: which of
/// the checks behind `code` found it and what it measured (`None` where the drive said neither,
/// a drive before 2026-12-17 for most codes, or for a code this protocol does not know). The
/// ruvion CAN FD drives' causes and units, as their manual lists them:
///
/// - 4 undervoltage: 1 below the limit for 15 ms, 2 the supply gone; the bus [mV].
/// - 5 overvoltage: 1 one sample at the 32 V trip, 2 too high already when its check ended
///   (the supply set too high); the bus [mV].
/// - 6 3V3 supply: 1 at the check, 2 while running; the analog supply [mV].
/// - 7 board, 22 winding, 23 motor overtemperature: [0.1 °C].
/// - 8 NTC defective: 1 the board's out of range [ADC counts], 2 the motor's reads nothing
///   at the check [0.1 % of the supply], 3 the motor's missed this many readings in a row.
/// - 9 overcurrent: 1..3 phase A..C over the limit [mA], 4..6 phase A..C at the ADC's end
///   [ADC counts].
/// - 10 current offset: 1..3 phase A..C, how far from the ADC's middle [counts].
/// - 11 current sum: the three currents' sum [mA].
/// - 13 encoder communication: 1 the commutation encoder unanswered while running (reads
///   failed in a row), 2 the AS5048A unanswered while homing (at which reading), 3 the
///   magnet sensor not set up at the start (1 AS5048A error flag or no answer, 2 MA600 no
///   answer, 3 MA600 filter register invalid, 4 MA600 filter not taken), 4 an encoder
///   unanswered while calibrating.
/// - 14 encoder signal weak: the weakest coil amplitude, of the 4096 the sensor holds near 3250.
/// - 16 encoder mismatch: 1 the motor's voltage, 2 the RAA2P3200's coils disagree with the
///   position; by how much [electrical degrees].
/// - 17 gate driver: 1 at the check, 2 while running, 3 with the winding shorted, 4 while
///   calibrating; the DRV8323's FAULT_STATUS_1 in bits 0..10 and VGS_STATUS_2 in bits 11..21.
/// - 18 gate driver config: 1 SPI failed, 2 a register read back wrong (its address in bits
///   16.., what it read below), 3 a read failed, 4 the status read all ones (as 17).
/// - 19 overspeed: [milli turns/s].
/// - 20 calibration: the step that refused, and what it measured ([`calibration_cause`]).
/// - 21 control overrun: how long the control loop stood still [µs].
/// - 24 encoder frozen: the position the encoder kept sending, in its counts.
/// - 25 encoder speed: the motor's induced voltage in percent of what the encoder's speed makes
///   (about 0: the motor stood while the encoder said it turned; 32767: the other way).
pub fn drive_error_detail(code: u16, cause: u8, detail: i32) -> Option<DriveErrorDetail> {
    let known = matches!(code, 4..=11 | 13 | 14 | 16..=25);
    (known && (cause, detail) != (0, 0)).then_some(DriveErrorDetail { code, cause, value: detail })
}

/// See [`drive_error_detail`]; says itself in words through `Display`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DriveErrorDetail {
    pub code: u16,
    pub cause: u8,
    pub value: i32,
}

/// The DRV8323's status bits as [`drive_error_detail`] gets them for codes 17 and 18, from
/// bit 0: FAULT_STATUS_1, then VGS_STATUS_2 from bit 11.
const DRV8323_BITS: [&str; 22] = [
    "VDS overcurrent low side C",
    "VDS overcurrent high side C",
    "VDS overcurrent low side B",
    "VDS overcurrent high side B",
    "VDS overcurrent low side A",
    "VDS overcurrent high side A",
    "overtemperature shutdown",
    "undervoltage lockout",
    "gate drive fault",
    "VDS overcurrent",
    "fault",
    "gate fault low side C",
    "gate fault high side C",
    "gate fault low side B",
    "gate fault high side B",
    "gate fault low side A",
    "gate fault high side A",
    "charge pump undervoltage",
    "overtemperature warning",
    "sense amplifier C overcurrent",
    "sense amplifier B overcurrent",
    "sense amplifier A overcurrent",
];

/// A calibration's refusal (drive error 20) by its cause: what refused, and the unit of what it
/// measured (`""`: it measures nothing).
pub fn calibration_cause(cause: u8) -> (&'static str, &'static str) {
    match cause {
        1 => ("no stored motor to keep", ""),
        2 => ("the flash was not written", ""),
        3 => ("the shaft went too far", "milli motor turns"),
        4 => ("stuck at a stop", ""),
        5 => ("no stop found", ""),
        6 => ("the arc between the stops too short", "milli motor turns"),
        7 => ("a spin did not reach its speed", "milli motor turns/s reached"),
        10 => ("the resistance fit failed", "phase (0 = A)"),
        11 => ("a phase's resistance out of range", "mΩ"),
        12 => ("the average resistance out of range", "mΩ"),
        13 => ("the phases' resistances too far apart", "0.1 %"),
        14 => ("the dead-time voltage out of range", "mV"),
        15 => ("the inductance fit failed", ""),
        16 => ("the inductance out of range", "µH"),
        17 => ("the torque-constant fit failed", ""),
        18 => ("the torque constant out of range", "mNm/A"),
        19 => ("the flux linkage split", "µWb"),
        20 => ("the encoder's periods wrong", "periods"),
        21 => ("the encoder saw too little motion", "milli encoder turns"),
        22 => ("the encoder's arc too short", "milli encoder turns"),
        23 => ("the magnet sensor's error too large", "milli degrees"),
        24 => ("the encoder's direction wrong", ""),
        25 => ("the encoder ratio not a whole number", "thousandths"),
        26 => ("the encoder's ripple too large", "milli radians"),
        27 => ("the stored magnet sensor is not the one built", "sensor (0 AS5048A, 1 MA600)"),
        28 => ("the encoder ratio wrong", ""),
        29 => ("the commutation fit failed", ""),
        30 => ("the latency out of range", "µs"),
        31 => ("the commutation offset out of range", "milli radians"),
        32 => ("the vernier saw too little motion", "milli motor turns"),
        33 => ("the vernier fit failed", ""),
        34 => ("the vernier ratio wrong", "thousandths"),
        35 => ("the homing too far off", "milli degrees"),
        _ => ("unknown", ""),
    }
}

fn phase(cause: u8) -> char {
    match cause {
        1 | 4 => 'A',
        2 | 5 => 'B',
        3 | 6 => 'C',
        _ => '?',
    }
}

fn celsius(f: &mut core::fmt::Formatter<'_>, v: i32) -> core::fmt::Result {
    write!(f, "{}.{} °C", v / 10, (v % 10).abs())
}

fn volts(f: &mut core::fmt::Formatter<'_>, mv: i32) -> core::fmt::Result {
    write!(f, "{}.{:02} V", mv / 1000, (mv % 1000).abs() / 10)
}

/// The DRV8323 bits set in `bits`, most telling first (the summary bits only where nothing
/// says more).
fn drv8323(f: &mut core::fmt::Formatter<'_>, bits: i32) -> core::fmt::Result {
    let bits = bits as u32;
    let specific = bits & !(1 << 8 | 1 << 9 | 1 << 10);
    let shown = if specific != 0 { specific } else { bits };
    let mut first = true;
    for (_, name) in DRV8323_BITS.iter().enumerate().filter(|(k, _)| shown & 1 << k != 0) {
        write!(f, "{}{name}", if first { "" } else { ", " })?;
        first = false;
    }
    if first {
        write!(f, "no status bit set")?;
    }
    write!(f, " (status {bits:#08x})")
}

impl core::fmt::Display for DriveErrorDetail {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let (cause, v) = (self.cause, self.value);
        match (self.code, cause) {
            (4, 1) => { write!(f, "below the limit for 15 ms at ")?; volts(f, v) }
            (4, 2) => { write!(f, "the supply gone, at ")?; volts(f, v) }
            (4, _) => volts(f, v),
            (5, 1) => { write!(f, "at the trip, ")?; volts(f, v) }
            (5, 2) => { write!(f, "the supply too high when the drive started, ")?; volts(f, v) }
            (5, _) => volts(f, v),
            (6, 1) => { write!(f, "at the start, the analog supply at ")?; volts(f, v) }
            (6, _) => { write!(f, "the analog supply at ")?; volts(f, v) }
            (7 | 22 | 23, _) => celsius(f, v),
            (8, 1) => write!(f, "the board's NTC out of range, {v} ADC counts"),
            (8, 2) => write!(f, "the motor's NTC reads nothing at the start ({}.{} % of the supply)", v / 10, v % 10),
            (8, 3) => write!(f, "the motor's NTC missed {v} readings in a row"),
            (9, 1..=3) => write!(f, "phase {} at {} mA", phase(cause), v),
            (9, 4..=6) => write!(f, "phase {} at the ADC's end ({v} counts)", phase(cause)),
            (10, 1..=3) => write!(f, "phase {} {v} counts off the middle", phase(cause)),
            (11, _) => write!(f, "the currents sum to {v} mA"),
            (13, 1) => write!(f, "the commutation encoder failed {v} reads in a row"),
            (13, 2) => write!(f, "the AS5048A did not answer while homing (reading {v})"),
            (13, 3) => write!(f, "the magnet sensor not set up at the start: {}", match v {
                1 => "AS5048A error flag stays or no answer",
                2 => "MA600 does not answer",
                3 => "MA600 filter register invalid",
                4 => "MA600 filter not taken",
                _ => "unknown",
            }),
            (13, 4) => write!(f, "an encoder did not answer while calibrating"),
            (14, _) => write!(f, "coil amplitude {v} (normal about 3250, limit 1400)"),
            (16, 1) => write!(f, "the motor's voltage disagrees by {v} electrical degrees"),
            (16, 2) => write!(f, "the coils disagree by {v} electrical degrees"),
            (17, _) => {
                write!(f, "{}", match cause {
                    1 => "at the start: ",
                    2 => "while running: ",
                    3 => "with the winding shorted: ",
                    4 => "while calibrating: ",
                    _ => "",
                })?;
                drv8323(f, v)
            }
            (18, 1) => write!(f, "SPI to the DRV8323 failed"),
            (18, 2) => write!(f, "register {} read back {:#06x}", (v as u32) >> 16, v & 0xFFFF),
            (18, 3) => write!(f, "reading the DRV8323 failed"),
            (18, 4) => { write!(f, "status reads all ones: ")?; drv8323(f, v) }
            (19, _) => write!(f, "{v} milli turns/s"),
            (20, _) => {
                let (what, unit) = calibration_cause(cause);
                if unit.is_empty() { write!(f, "{what}") } else { write!(f, "{what}: {v} {unit}") }
            }
            (21, _) => write!(f, "the control loop stood still for {v} µs"),
            // Before 2026-12-17 a drive sent it as an i16.
            (24, _) => write!(f, "the encoder kept sending position {}", v as u16),
            (25, _) if v == i32::from(i16::MAX) => write!(f, "the motor turned while the encoder stood"),
            (25, _) => write!(f, "the motor's voltage gave {v} % of the encoder's speed"),
            _ => write!(f, "cause {cause}, measured {v}"),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConfigAckMsg {
    pub token: u32,
    pub status: u8,
    /// The values in force (read-back — regardless of `status`).
    pub gain_derate: f32,
    pub vel_derate: f32,
    pub stream_divider: u16,
    /// Gravity compensation in force (read-back): 1 = ON, 0 = OFF.
    pub gravity_comp: u8,
    /// The arms in use (read-back, `ARMS_*`); 0: the robot does not say (before alpha.8).
    pub arms: u8,
}

/// Any valid robot→host datagram (host-side parsing; the robot only encodes these).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RobotMsg {
    Telemetry(TelemetryMsg),
    Info(InfoMsg),
    ConfigAck(ConfigAckMsg),
    ServiceAck(ServiceAckMsg),
    FirmwareAck(FirmwareAckMsg),
}

// ---- little-endian primitives ----------------------------------------------

#[inline]
fn u16_at(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}

#[inline]
fn u32_at(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

/// Finite-checked f32 read — NaN/Inf anywhere rejects the whole datagram.
#[inline]
fn f32_at(b: &[u8], o: usize) -> Option<f32> {
    let v = f32::from_bits(u32_at(b, o));
    v.is_finite().then_some(v)
}

fn f32x7_at(b: &[u8], o: usize) -> Option<[f32; 7]> {
    let mut out = [0.0f32; 7];
    for k in 0..7 {
        out[k] = f32_at(b, o + 4 * k)?;
    }
    Some(out)
}

#[inline]
fn put_u16(b: &mut [u8], o: usize, v: u16) {
    b[o..o + 2].copy_from_slice(&v.to_le_bytes());
}

#[inline]
fn put_u32(b: &mut [u8], o: usize, v: u32) {
    b[o..o + 4].copy_from_slice(&v.to_le_bytes());
}

#[inline]
fn put_f32(b: &mut [u8], o: usize, v: f32) {
    put_u32(b, o, v.to_bits());
}

fn put_f32x7(b: &mut [u8], o: usize, v: &[f32; 7]) {
    for k in 0..7 {
        put_f32(b, o + 4 * k, v[k]);
    }
}

fn put_header(b: &mut [u8], msg_type: u8) {
    b[0] = MAGIC[0];
    b[1] = MAGIC[1];
    b[2] = VERSION;
    b[3] = msg_type;
}

// ---- parsing (both directions share the header check) -----------------------

/// Header + exact-length gate; returns the message type.
fn checked_type(buf: &[u8]) -> Option<u8> {
    if buf.len() < 4 || buf[0..2] != MAGIC || buf[2] != VERSION {
        return None;
    }
    Some(buf[3])
}

/// One arm's block in a COMMAND [bytes].
pub const ARM_COMMAND_LEN: usize = 144;

fn arm_command_at(b: &[u8], o: usize) -> Option<ArmCommand> {
    Some(ArmCommand {
        target_position: f32x7_at(b, o)?,
        target_velocity: f32x7_at(b, o + 28)?,
        target_acceleration: f32x7_at(b, o + 56)?,
        tau_ff: f32x7_at(b, o + 84)?,
        scale: f32x7_at(b, o + 112)?,
        stamp_us: u32_at(b, o + 140),
    })
}

fn put_arm_command(b: &mut [u8], o: usize, a: &ArmCommand) {
    put_f32x7(b, o, &a.target_position);
    put_f32x7(b, o + 28, &a.target_velocity);
    put_f32x7(b, o + 56, &a.target_acceleration);
    put_f32x7(b, o + 84, &a.tau_ff);
    put_f32x7(b, o + 112, &a.scale);
    put_u32(b, o + 140, a.stamp_us);
}

/// One gripper's block in a COMMAND [bytes].
pub const GRIPPER_COMMAND_LEN: usize = 24;
/// Where the grippers' blocks start in a COMMAND (after both arms').
const GRIPPER_COMMAND_AT: usize = 16 + 2 * ARM_COMMAND_LEN;

fn gripper_command_at(b: &[u8], o: usize) -> Option<GripperCommand> {
    Some(GripperCommand { force: f32_at(b, o)? })
}

/// The force, then 20 bytes reserved (sent zero).
fn put_gripper_command(b: &mut [u8], o: usize, g: &GripperCommand) {
    put_f32(b, o, g.force);
    b[o + 4..o + GRIPPER_COMMAND_LEN].fill(0);
}

/// One gripper's block in a TELEMETRY [bytes].
pub const GRIPPER_TELEMETRY_LEN: usize = 17;
/// Where the grippers' blocks start in a TELEMETRY (after `calib_progress`).
const GRIPPER_TELEMETRY_AT: usize = 253;

fn gripper_telemetry_at(b: &[u8], o: usize) -> Option<GripperTelemetry> {
    Some(GripperTelemetry {
        present: b[o] != 0,
        opening: f32_at(b, o + 1)?,
        velocity: f32_at(b, o + 5)?,
        force_cmd: f32_at(b, o + 9)?,
        force_act: f32_at(b, o + 13)?,
    })
}

fn put_gripper_telemetry(b: &mut [u8], o: usize, g: &GripperTelemetry) {
    b[o] = g.present as u8;
    put_f32(b, o + 1, g.opening);
    put_f32(b, o + 5, g.velocity);
    put_f32(b, o + 9, g.force_cmd);
    put_f32(b, o + 13, g.force_act);
}

fn arm_telemetry_at(b: &[u8], o: usize) -> Option<ArmTelemetry> {
    Some(ArmTelemetry {
        position: f32x7_at(b, o)?,
        velocity: f32x7_at(b, o + 28)?,
        torque_cmd: f32x7_at(b, o + 56)?,
        torque_act: f32x7_at(b, o + 84)?,
    })
}

fn put_arm_telemetry(b: &mut [u8], o: usize, a: &ArmTelemetry) {
    put_f32x7(b, o, &a.position);
    put_f32x7(b, o + 28, &a.velocity);
    put_f32x7(b, o + 56, &a.torque_cmd);
    put_f32x7(b, o + 84, &a.torque_act);
}

/// Parse a host→robot datagram (the robot's RX path).
pub fn parse_host(buf: &[u8]) -> Option<HostMsg> {
    match checked_type(buf)? {
        MSG_COMMAND if buf.len() == COMMAND_LEN => {
            let desired = match buf[12] {
                0 => DesiredMode::Idle,
                1 => DesiredMode::Operate,
                2 => DesiredMode::Calibrate,
                _ => return None,
            };
            Some(HostMsg::Command(CommandMsg {
                seq: u32_at(buf, 4),
                // bytes 8..12 reserved (was nonce) — ignored.
                desired,
                left: arm_command_at(buf, 16)?,
                right: arm_command_at(buf, 16 + ARM_COMMAND_LEN)?,
                left_gripper: gripper_command_at(buf, GRIPPER_COMMAND_AT)?,
                right_gripper: gripper_command_at(buf, GRIPPER_COMMAND_AT + GRIPPER_COMMAND_LEN)?,
            }))
        }
        MSG_QUERY if buf.len() == QUERY_LEN => Some(HostMsg::Query(QueryMsg { token: u32_at(buf, 4) })),
        MSG_SESSION_CONFIG if buf.len() == SESSION_CONFIG_LEN || buf.len() == SESSION_CONFIG_LEN_ALPHA7 => {
            Some(HostMsg::Config(SessionConfigMsg {
                token: u32_at(buf, 4),
                gain_derate: f32_at(buf, 8)?,
                vel_derate: f32_at(buf, 12)?,
                stream_divider: u16_at(buf, 16),
                gravity_comp: buf[18],
                arms: buf.get(19).copied().unwrap_or(0),
            }))
        }
        MSG_DRIVE_SERVICE if buf.len() == DRIVE_SERVICE_LEN => {
            let drive = buf[9];
            if !(1..=GRIPPER_DRIVE).contains(&drive) {
                return None;
            }
            Some(HostMsg::DriveService(DriveServiceMsg {
                token: u32_at(buf, 4),
                arm: Arm::from_index(buf[8])?,
                drive,
                op: ServiceOp::from_code(buf[10])?,
            }))
        }
        MSG_URDF_READ if buf.len() == URDF_READ_LEN => {
            Some(HostMsg::UrdfRead(UrdfReadMsg { token: u32_at(buf, 4), offset: u32_at(buf, 8) }))
        }
        MSG_CALIBRATION_READ if buf.len() == CALIBRATION_READ_LEN => {
            Some(HostMsg::CalibrationRead(CalibrationReadMsg { token: u32_at(buf, 4), offset: u32_at(buf, 8) }))
        }
        MSG_FIRMWARE_APPLY if buf.len() == FIRMWARE_APPLY_LEN => Some(HostMsg::FirmwareApply(FirmwareApplyMsg {
            token: u32_at(buf, 4),
            arm: Arm::from_index(buf[8])?,
            drive: firmware_target(buf[9])?,
            total_len: u32_at(buf, 12),
            image_crc: u32_at(buf, 16),
        })),
        MSG_FIRMWARE_CONFIRM if buf.len() == FIRMWARE_CONFIRM_LEN => {
            Some(HostMsg::FirmwareConfirm(FirmwareConfirmMsg {
                token: u32_at(buf, 4),
                arm: Arm::from_index(buf[8])?,
                drive: firmware_target(buf[9])?,
                build_id: u32_at(buf, 12),
            }))
        }
        _ => None,
    }
}

fn firmware_target(drive: u8) -> Option<u8> {
    (drive <= GRIPPER_DRIVE).then_some(drive)
}

/// Parse a FIRMWARE_WRITE into its fixed part and the image bytes it carries
/// (the robot's RX path). `None` unless the bytes fit both the chunk limit and
/// the image they claim to be from.
pub fn parse_firmware_write(buf: &[u8]) -> Option<(FirmwareWriteMsg, &[u8])> {
    if checked_type(buf)? != MSG_FIRMWARE_WRITE || buf.len() < FIRMWARE_WRITE_HEADER_LEN {
        return None;
    }
    let data = &buf[FIRMWARE_WRITE_HEADER_LEN..];
    let m = FirmwareWriteMsg {
        token: u32_at(buf, 4),
        arm: Arm::from_index(buf[8])?,
        drive: firmware_target(buf[9])?,
        total_len: u32_at(buf, 12),
        image_crc: u32_at(buf, 16),
        offset: u32_at(buf, 20),
    };
    let end = m.offset as u64 + data.len() as u64;
    if data.is_empty() || data.len() > FIRMWARE_CHUNK_MAX || end > m.total_len as u64 {
        return None;
    }
    Some((m, data))
}

/// Parse a URDF_CHUNK into its fixed part and the URDF bytes it carries (the
/// host's RX path). `None` unless the bytes fit both the chunk limit and the
/// URDF they claim to be from.
pub fn parse_urdf_chunk(buf: &[u8]) -> Option<(UrdfChunkMsg, &[u8])> {
    if checked_type(buf)? != MSG_URDF_CHUNK || buf.len() < URDF_CHUNK_HEADER_LEN {
        return None;
    }
    let data = &buf[URDF_CHUNK_HEADER_LEN..];
    let m = UrdfChunkMsg {
        token: u32_at(buf, 4),
        total_len: u32_at(buf, 8),
        offset: u32_at(buf, 12),
        urdf_hash: u32_at(buf, 16),
    };
    let end = (m.offset as u64) + data.len() as u64;
    if data.len() > URDF_CHUNK_MAX || (!data.is_empty() && end > m.total_len as u64) {
        return None;
    }
    Some((m, data))
}

/// Parse a CALIBRATION_CHUNK into its fixed part and the bytes it carries, like
/// [`parse_urdf_chunk`].
pub fn parse_calibration_chunk(buf: &[u8]) -> Option<(CalibrationChunkMsg, &[u8])> {
    if checked_type(buf)? != MSG_CALIBRATION_CHUNK || buf.len() < CALIBRATION_CHUNK_HEADER_LEN {
        return None;
    }
    let data = &buf[CALIBRATION_CHUNK_HEADER_LEN..];
    let m = CalibrationChunkMsg {
        token: u32_at(buf, 4),
        total_len: u32_at(buf, 8),
        offset: u32_at(buf, 12),
        hash: u32_at(buf, 16),
    };
    let end = (m.offset as u64) + data.len() as u64;
    if data.len() > CALIBRATION_CHUNK_MAX || (!data.is_empty() && end > m.total_len as u64) {
        return None;
    }
    Some((m, data))
}

/// Parse a robot→host datagram (the host tool's RX path; also the round-trip tests).
pub fn parse_robot(buf: &[u8]) -> Option<RobotMsg> {
    match checked_type(buf)? {
        MSG_TELEMETRY if buf.len() == TELEMETRY_LEN => Some(RobotMsg::Telemetry(TelemetryMsg {
            tick: u32_at(buf, 4),
            state: buf[8],
            state_flags: buf[9],
            fault_bits: u16_at(buf, 10),
            last_cmd_seq: u32_at(buf, 12),
            cmd_age_ticks: u16_at(buf, 16),
            evt_seq: u32_at(buf, 20),
            evt_code: buf[24],
            evt_detail: u16_at(buf, 26),
            left: arm_telemetry_at(buf, 28)?,
            right: arm_telemetry_at(buf, 140)?,
            calib_progress: buf[252],
            left_gripper: gripper_telemetry_at(buf, GRIPPER_TELEMETRY_AT)?,
            right_gripper: gripper_telemetry_at(buf, GRIPPER_TELEMETRY_AT + GRIPPER_TELEMETRY_LEN)?,
        })),
        MSG_INFO if [INFO_LEN, INFO_LEN_ALPHA10, INFO_LEN_ALPHA9, INFO_LEN_ALPHA5].contains(&buf.len()) => Some(RobotMsg::Info(InfoMsg {
            token: u32_at(buf, 4),
            protocol_minor: buf[8],
            // byte 9 reserved.
            capabilities: u16_at(buf, 10),
            state: buf[12],
            state_flags: buf[13],
            fault_bits: u16_at(buf, 14),
            build_id: u32_at(buf, 16),
            model_hash: u32_at(buf, 20),
            connected: buf[24],
            calib_present: buf[25],
            active: if buf[9] == 0 { buf[24] } else { buf[9] },
            hold_ticks: u16_at(buf, 26),
            tau_limit: f32x7_at(buf, 28)?,
            v_max: f32x7_at(buf, 56)?,
            a_max: f32x7_at(buf, 84)?,
            kp_max: f32x7_at(buf, 112)?,
            kd_max: f32x7_at(buf, 140)?,
            pos_lo: f32x7_at(buf, 168)?,
            pos_hi: f32x7_at(buf, 196)?,
            gain_derate: f32_at(buf, 224)?,
            vel_derate: f32_at(buf, 228)?,
            stream_divider: u16_at(buf, 232),
            watchdog_ticks: u16_at(buf, 234),
            gravity_comp: buf[236],
            first_drive_fault: if buf.len() >= INFO_LEN_ALPHA9 {
                DriveFaultNote {
                    arm: buf[237],
                    drive: buf[238],
                    code: u16_at(buf, 239),
                    tick: u32_at(buf, 241),
                    cause: if buf.len() >= INFO_LEN { buf[263] } else { 0 },
                    detail: if buf.len() >= INFO_LEN {
                        u32_at(buf, 264) as i32
                    } else if buf.len() >= INFO_LEN_ALPHA10 {
                        i32::from(u16_at(buf, 261) as i16)
                    } else {
                        0
                    },
                }
            } else {
                DriveFaultNote::NONE
            },
            drive_faults: if buf.len() >= INFO_LEN_ALPHA9 { u16_at(buf, 245) } else { 0 },
            cycle_max_us: if buf.len() >= INFO_LEN_ALPHA9 { u16_at(buf, 247) } else { 0 },
            supply_min: if buf.len() >= INFO_LEN_ALPHA9 { f32::from(u16_at(buf, 249)) / 100.0 } else { 0.0 },
            first_drive_limit: if buf.len() >= INFO_LEN_ALPHA9 {
                DriveFaultNote { arm: buf[251], drive: buf[252], code: u16_at(buf, 253), tick: u32_at(buf, 255), cause: 0, detail: 0 }
            } else {
                DriveFaultNote::NONE
            },
            drive_limits: if buf.len() >= INFO_LEN_ALPHA9 { u16_at(buf, 259) } else { 0 },
            recent_drive_faults: core::array::from_fn(|k| {
                if buf.len() < INFO_LEN {
                    return DriveFaultNote::NONE;
                }
                let o = RECENT_DRIVE_FAULTS_AT + k * DRIVE_FAULT_NOTE_LEN;
                DriveFaultNote {
                    arm: buf[o],
                    drive: buf[o + 1],
                    code: u16_at(buf, o + 2),
                    tick: u32_at(buf, o + 4),
                    cause: buf[o + 8],
                    detail: u32_at(buf, o + 9) as i32,
                }
            }),
        })),
        MSG_CONFIG_ACK if buf.len() == CONFIG_ACK_LEN => Some(RobotMsg::ConfigAck(ConfigAckMsg {
            token: u32_at(buf, 4),
            status: buf[8],
            gain_derate: f32_at(buf, 12)?,
            vel_derate: f32_at(buf, 16)?,
            stream_divider: u16_at(buf, 20),

            gravity_comp: buf[22],
            arms: buf[9],
        })),
        MSG_SERVICE_ACK if buf.len() == SERVICE_ACK_LEN || buf.len() == SERVICE_ACK_LEN_ALPHA6 => Some(RobotMsg::ServiceAck(ServiceAckMsg {
            token: u32_at(buf, 4),
            arm: Arm::from_index(buf[8])?,
            drive: buf[9],
            op: ServiceOp::from_code(buf[10])?,
            status: buf[11],
            reason: buf[12],
            progress: buf[13],
            drive_state: buf[14],
            drive_error: buf[15],
            position: f32_at(buf, 16)?,
            health: if buf.len() == SERVICE_ACK_LEN {
                DriveHealth {
                    board_celsius: celsius_from(buf[20]),
                    ntc_celsius: celsius_from(buf[21]),
                    winding_celsius: celsius_from(buf[22]),
                    limited: (buf[23] != 0xFF).then_some(buf[23]),
                    supply: volts_from(u16_at(buf, 24)),
                    supply_min: volts_from(u16_at(buf, 26)),
                }
            } else {
                DriveHealth::UNKNOWN
            },
        })),
        MSG_FIRMWARE_ACK if buf.len() == FIRMWARE_ACK_LEN => Some(RobotMsg::FirmwareAck(FirmwareAckMsg {
            token: u32_at(buf, 4),
            arm: Arm::from_index(buf[8])?,
            drive: firmware_target(buf[9])?,
            status: buf[10],
            reason: buf[11],
            received: u32_at(buf, 12),
            total_len: u32_at(buf, 16),
            image_crc: u32_at(buf, 20),
        })),
        _ => None,
    }
}

// ---- encoding (each returns the exact length written, `None` if `out` is short) ----

pub fn encode_command(m: &CommandMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..COMMAND_LEN)?;
    b.fill(0); // bytes 8..12 (reserved, was nonce) stay zero
    put_header(b, MSG_COMMAND);
    put_u32(b, 4, m.seq);
    b[12] = match m.desired {
        DesiredMode::Idle => 0,
        DesiredMode::Operate => 1,
        DesiredMode::Calibrate => 2,
    };
    put_arm_command(b, 16, &m.left);
    put_arm_command(b, 16 + ARM_COMMAND_LEN, &m.right);
    put_gripper_command(b, GRIPPER_COMMAND_AT, &m.left_gripper);
    put_gripper_command(b, GRIPPER_COMMAND_AT + GRIPPER_COMMAND_LEN, &m.right_gripper);
    Some(COMMAND_LEN)
}

pub fn encode_urdf_read(m: &UrdfReadMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..URDF_READ_LEN)?;
    put_header(b, MSG_URDF_READ);
    put_u32(b, 4, m.token);
    put_u32(b, 8, m.offset);
    Some(URDF_READ_LEN)
}

/// The robot's answer to a URDF_READ: up to [`URDF_CHUNK_MAX`] bytes of `urdf`
/// from `offset`, none if `offset` lies at or past its end. `urdf_hash` is
/// [`urdf_hash`]`(urdf)`, passed in so the robot computes it once rather than
/// for every chunk.
pub fn encode_urdf_chunk(token: u32, offset: u32, urdf: &[u8], urdf_hash: u32, out: &mut [u8]) -> Option<usize> {
    let start = (offset as usize).min(urdf.len());
    let data = &urdf[start..(start + URDF_CHUNK_MAX).min(urdf.len())];
    let len = URDF_CHUNK_HEADER_LEN + data.len();
    let b = out.get_mut(..len)?;
    put_header(b, MSG_URDF_CHUNK);
    put_u32(b, 4, token);
    put_u32(b, 8, urdf.len() as u32);
    put_u32(b, 12, offset);
    put_u32(b, 16, urdf_hash);
    b[URDF_CHUNK_HEADER_LEN..].copy_from_slice(data);
    Some(len)
}

pub fn encode_calibration_read(m: &CalibrationReadMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..CALIBRATION_READ_LEN)?;
    put_header(b, MSG_CALIBRATION_READ);
    put_u32(b, 4, m.token);
    put_u32(b, 8, m.offset);
    Some(CALIBRATION_READ_LEN)
}

/// The robot's answer to a CALIBRATION_READ: up to [`CALIBRATION_CHUNK_MAX`] bytes of
/// `record` from `offset`, none at or past its end. `hash` is [`urdf_hash`]`(record)`.
pub fn encode_calibration_chunk(token: u32, offset: u32, record: &[u8], hash: u32, out: &mut [u8]) -> Option<usize> {
    let start = (offset as usize).min(record.len());
    let data = &record[start..(start + CALIBRATION_CHUNK_MAX).min(record.len())];
    let len = CALIBRATION_CHUNK_HEADER_LEN + data.len();
    let b = out.get_mut(..len)?;
    put_header(b, MSG_CALIBRATION_CHUNK);
    put_u32(b, 4, token);
    put_u32(b, 8, record.len() as u32);
    put_u32(b, 12, offset);
    put_u32(b, 16, hash);
    b[CALIBRATION_CHUNK_HEADER_LEN..].copy_from_slice(data);
    Some(len)
}

pub fn encode_query(m: &QueryMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..QUERY_LEN)?;
    put_header(b, MSG_QUERY);
    put_u32(b, 4, m.token);
    Some(QUERY_LEN)
}

pub fn encode_session_config(m: &SessionConfigMsg, out: &mut [u8]) -> Option<usize> {
    let len = if m.arms == 0 { SESSION_CONFIG_LEN_ALPHA7 } else { SESSION_CONFIG_LEN };
    let b = out.get_mut(..len)?;
    put_header(b, MSG_SESSION_CONFIG);
    put_u32(b, 4, m.token);
    put_f32(b, 8, m.gain_derate);
    put_f32(b, 12, m.vel_derate);
    put_u16(b, 16, m.stream_divider);
    b[18] = m.gravity_comp;
    if let Some(arms) = b.get_mut(19) {
        *arms = m.arms;
    }
    Some(len)
}

pub fn encode_telemetry(m: &TelemetryMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..TELEMETRY_LEN)?;
    b.fill(0);
    put_header(b, MSG_TELEMETRY);
    put_u32(b, 4, m.tick);
    b[8] = m.state;
    b[9] = m.state_flags;
    put_u16(b, 10, m.fault_bits);
    put_u32(b, 12, m.last_cmd_seq);
    put_u16(b, 16, m.cmd_age_ticks);
    put_u32(b, 20, m.evt_seq);
    b[24] = m.evt_code;
    put_u16(b, 26, m.evt_detail);
    put_arm_telemetry(b, 28, &m.left);
    put_arm_telemetry(b, 140, &m.right);
    b[252] = m.calib_progress.min(100);
    put_gripper_telemetry(b, GRIPPER_TELEMETRY_AT, &m.left_gripper);
    put_gripper_telemetry(b, GRIPPER_TELEMETRY_AT + GRIPPER_TELEMETRY_LEN, &m.right_gripper);
    Some(TELEMETRY_LEN)
}

pub fn encode_info(m: &InfoMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..INFO_LEN)?;
    b.fill(0);
    put_header(b, MSG_INFO);
    put_u32(b, 4, m.token);
    b[8] = m.protocol_minor;
    b[9] = m.active;
    put_u16(b, 10, m.capabilities);
    b[12] = m.state;
    b[13] = m.state_flags;
    put_u16(b, 14, m.fault_bits);
    put_u32(b, 16, m.build_id);
    put_u32(b, 20, m.model_hash);
    b[24] = m.connected;
    b[25] = m.calib_present;
    put_u16(b, 26, m.hold_ticks);
    put_f32x7(b, 28, &m.tau_limit);
    put_f32x7(b, 56, &m.v_max);
    put_f32x7(b, 84, &m.a_max);
    put_f32x7(b, 112, &m.kp_max);
    put_f32x7(b, 140, &m.kd_max);
    put_f32x7(b, 168, &m.pos_lo);
    put_f32x7(b, 196, &m.pos_hi);
    put_f32(b, 224, m.gain_derate);
    put_f32(b, 228, m.vel_derate);
    put_u16(b, 232, m.stream_divider);
    put_u16(b, 234, m.watchdog_ticks);
    b[236] = m.gravity_comp;
    b[237] = m.first_drive_fault.arm;
    b[238] = m.first_drive_fault.drive;
    put_u16(b, 239, m.first_drive_fault.code);
    put_u32(b, 241, m.first_drive_fault.tick);
    put_u16(b, 245, m.drive_faults);
    put_u16(b, 247, m.cycle_max_us);
    put_u16(b, 249, (m.supply_min * 100.0 + 0.5).clamp(0.0, 65535.0) as u16);
    b[251] = m.first_drive_limit.arm;
    b[252] = m.first_drive_limit.drive;
    put_u16(b, 253, m.first_drive_limit.code);
    put_u32(b, 255, m.first_drive_limit.tick);
    put_u16(b, 259, m.drive_limits);
    // What a host of alpha.10 reads: the detail as far as an i16 carries it.
    put_u16(b, 261, m.first_drive_fault.detail.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16 as u16);
    b[263] = m.first_drive_fault.cause;
    put_u32(b, 264, m.first_drive_fault.detail as u32);
    for (k, f) in m.recent_drive_faults.iter().enumerate() {
        let o = RECENT_DRIVE_FAULTS_AT + k * DRIVE_FAULT_NOTE_LEN;
        b[o] = f.arm;
        b[o + 1] = f.drive;
        put_u16(b, o + 2, f.code);
        put_u32(b, o + 4, f.tick);
        b[o + 8] = f.cause;
        put_u32(b, o + 9, f.detail as u32);
    }
    Some(INFO_LEN)
}

pub fn encode_config_ack(m: &ConfigAckMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..CONFIG_ACK_LEN)?;
    b.fill(0);
    put_header(b, MSG_CONFIG_ACK);
    put_u32(b, 4, m.token);
    b[8] = m.status;
    b[9] = m.arms;
    put_f32(b, 12, m.gain_derate);
    put_f32(b, 16, m.vel_derate);
    put_u16(b, 20, m.stream_divider);
    b[22] = m.gravity_comp;
    Some(CONFIG_ACK_LEN)
}

/// DRIVE_SERVICE (12 B): header, token u32 @4, arm u8 @8, drive u8 @9, op u8 @10,
/// reserved @11 (zero).
pub fn encode_drive_service(m: &DriveServiceMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..DRIVE_SERVICE_LEN)?;
    b.fill(0);
    put_header(b, MSG_DRIVE_SERVICE);
    put_u32(b, 4, m.token);
    b[8] = m.arm.index();
    b[9] = m.drive;
    b[10] = m.op.code();
    Some(DRIVE_SERVICE_LEN)
}

/// SERVICE_ACK (28 B): header, token u32 @4, arm @8, drive @9, op @10,
/// status @11, reason @12, progress @13, drive_state @14, drive_error @15,
/// position f32 @16, board/NTC/winding °C i8 @20..23 (i8::MIN none), limited @23
/// (0xFF none), supply @24 and its minimum @26 (u16, 10 mV, 0 none).
pub fn encode_service_ack(m: &ServiceAckMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..SERVICE_ACK_LEN)?;
    b.fill(0);
    put_header(b, MSG_SERVICE_ACK);
    put_u32(b, 4, m.token);
    b[8] = m.arm.index();
    b[9] = m.drive;
    b[10] = m.op.code();
    b[11] = m.status;
    b[12] = m.reason;
    b[13] = m.progress.min(100);
    b[14] = m.drive_state;
    b[15] = m.drive_error;
    put_f32(b, 16, m.position);
    let h = &m.health;
    b[20] = put_celsius(h.board_celsius);
    b[21] = put_celsius(h.ntc_celsius);
    b[22] = put_celsius(h.winding_celsius);
    b[23] = h.limited.unwrap_or(0xFF);
    put_u16(b, 24, put_volts(h.supply));
    put_u16(b, 26, put_volts(h.supply_min));
    Some(SERVICE_ACK_LEN)
}

/// FIRMWARE_WRITE: header, token u32 @4, arm @8, drive @9, reserved @10..12,
/// total_len u32 @12, image_crc u32 @16, offset u32 @20, then the bytes.
pub fn encode_firmware_write(m: &FirmwareWriteMsg, data: &[u8], out: &mut [u8]) -> Option<usize> {
    if data.is_empty() || data.len() > FIRMWARE_CHUNK_MAX {
        return None;
    }
    let len = FIRMWARE_WRITE_HEADER_LEN + data.len();
    let b = out.get_mut(..len)?;
    b.fill(0);
    put_header(b, MSG_FIRMWARE_WRITE);
    put_u32(b, 4, m.token);
    b[8] = m.arm.index();
    b[9] = m.drive;
    put_u32(b, 12, m.total_len);
    put_u32(b, 16, m.image_crc);
    put_u32(b, 20, m.offset);
    b[FIRMWARE_WRITE_HEADER_LEN..].copy_from_slice(data);
    Some(len)
}

/// FIRMWARE_APPLY (20 B): header, token u32 @4, arm @8, drive @9, reserved
/// @10..12, total_len u32 @12, image_crc u32 @16.
pub fn encode_firmware_apply(m: &FirmwareApplyMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..FIRMWARE_APPLY_LEN)?;
    b.fill(0);
    put_header(b, MSG_FIRMWARE_APPLY);
    put_u32(b, 4, m.token);
    b[8] = m.arm.index();
    b[9] = m.drive;
    put_u32(b, 12, m.total_len);
    put_u32(b, 16, m.image_crc);
    Some(FIRMWARE_APPLY_LEN)
}

/// FIRMWARE_CONFIRM (16 B): header, token u32 @4, arm @8, drive @9, reserved
/// @10..12, build_id u32 @12.
pub fn encode_firmware_confirm(m: &FirmwareConfirmMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..FIRMWARE_CONFIRM_LEN)?;
    b.fill(0);
    put_header(b, MSG_FIRMWARE_CONFIRM);
    put_u32(b, 4, m.token);
    b[8] = m.arm.index();
    b[9] = m.drive;
    put_u32(b, 12, m.build_id);
    Some(FIRMWARE_CONFIRM_LEN)
}

/// FIRMWARE_ACK (24 B): header, token u32 @4, arm @8, drive @9, status @10,
/// reason @11, received u32 @12, total_len u32 @16, image_crc u32 @20.
pub fn encode_firmware_ack(m: &FirmwareAckMsg, out: &mut [u8]) -> Option<usize> {
    let b = out.get_mut(..FIRMWARE_ACK_LEN)?;
    b.fill(0);
    put_header(b, MSG_FIRMWARE_ACK);
    put_u32(b, 4, m.token);
    b[8] = m.arm.index();
    b[9] = m.drive;
    b[10] = m.status;
    b[11] = m.reason;
    put_u32(b, 12, m.received);
    put_u32(b, 16, m.total_len);
    put_u32(b, 20, m.image_crc);
    Some(FIRMWARE_ACK_LEN)
}

const _: () = assert!(GRIPPER_COMMAND_AT + 2 * GRIPPER_COMMAND_LEN == COMMAND_LEN);
const _: () = assert!(GRIPPER_TELEMETRY_AT + 2 * GRIPPER_TELEMETRY_LEN == TELEMETRY_LEN);
