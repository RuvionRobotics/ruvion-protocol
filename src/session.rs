//! The protocol session state machine — three states + a fault latch
//! (`docs/protocol.md` §2), as pure tick-fed logic.
//!
//! IDLE (drive quick-stop) is the ONLY unsupervised state: every failure path
//! (watchdog, fault, deliberate stop) converges there, which is also where the
//! firmware's fail-silent chain and the drives' own dead-man already point.
//! The machine never touches hardware: [`Session::tick`] returns edge
//! [`Action`]s and the firmware supervisor executes them (CiA402 enable,
//! quick-stop, calibration start). Mode changes arrive as `desired_mode` in
//! every COMMAND (desired-state pattern) — there are no one-shot mode commands
//! to lose, so the machine is driven entirely by the held stream + observed
//! hardware conditions.

use super::wire::{
    CommandMsg, DesiredMode, CALIB_FAIL_ABORTED, CALIB_FAIL_STREAM, EVT_CALIB_DONE,
    EVT_CALIB_FAILED, EVT_FAULT_CLEARED, EVT_FAULT_LATCHED, EVT_NONE, EVT_OPERATE_REJECTED,
    EVT_WATCHDOG_TRIPPED, FAULT_WATCHDOG, FLAG_BUS_HEALTHY, FLAG_CALIB_PRESENT, FLAG_FAULT_LATCHED,
    FLAG_HOLDING, FLAG_STOPPING, REJ_BUS, REJ_DRIVE_FIRMWARE, REJ_FAULT_LATCHED, REJ_NO_CALIB, REJ_SERVICE,
};

/// Session timing/thresholds, in control ticks (2 kHz on the robot).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SessionParams {
    /// Stale threshold — mirrors `SafetyConfig::watchdog_steps` (5 stream
    /// periods; 40 = 20 ms at 250 Hz). Past it the arm stops following: the
    /// controller brakes its references to a standstill and holds there, and
    /// fades any feedforward out. Nothing is latched, the mode stays; the next
    /// command carries on from the held pose. Energising needs an unbroken
    /// stream, so a gap this long also restarts the doorway's qualification.
    pub watchdog_steps: u32,
    /// The host is gone after this many ticks without a command (at least
    /// `watchdog_steps`): the motion watchdog stops the arm (quick-stop) and
    /// latches `FAULT_WATCHDOG`; the stream falls back to Idle and must
    /// re-qualify. A time the ROBOT promises, not a multiple of the stream
    /// period: a host that stutters at any rate only makes the arm hold, and a
    /// stutter of 20-50 ms (a laptop, a busy OS) no longer ends what it was doing.
    pub liveness_steps: u32,
    /// Unbroken-stream requirement before energising (200 = 100 ms @ 2 kHz).
    pub stable_steps: u32,
    /// Controlled-stop cap: quick-stop fires at the latest after this (4000 = 2 s).
    pub stop_timeout_steps: u32,
    /// The controlled stop is done when every joint's |q̇| is below this [rad/s].
    pub stop_velocity: f32,
}

impl SessionParams {
    pub const DEFAULT_2KHZ: Self = Self {
        watchdog_steps: 40,
        liveness_steps: 600,
        stable_steps: 200,
        stop_timeout_steps: 4000,
        stop_velocity: 0.05,
    };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Idle,
    Operating,
    Calibrating,
}

/// Edge actions for the firmware supervisor. `QuickStop` means "disable the
/// drives NOW" (their eddy brake takes over) — the session is already in IDLE
/// when it is returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    None,
    /// Enter OPERATING: run the CiA402 enable sequence; gains ramp from 0.
    Enable,
    /// Enter CALIBRATING: run gravity → friction, ONE atomic flash write.
    BeginCalibration,
    QuickStop,
}

/// Firmware-observed conditions, sampled once per control tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TickStatus {
    pub bus_healthy: bool,
    pub calib_present: bool,
    /// Is gravity comp armed in the session config? Only THEN does Operate need a
    /// calibration (see the `REJ_NO_CALIB` gate) — pure torque mode has nothing to
    /// read out of the fit. Safe to sample per tick even though config is IDLE-only:
    /// the gate is an Idle-state check anyway.
    pub gravity_comp: bool,
    /// Fault causes observed this tick (wire::FAULT_* bits; 0 = none). Level is
    /// fine — the firmware may pass the currently-present cause mask every tick;
    /// the latch/event fire once and the bits only accumulate.
    pub new_fault_bits: u16,
    /// Any fault cause still present now — gates the latch clear.
    pub fault_present: bool,
    /// All |q̇| ≤ `stop_velocity` (only read during a controlled stop).
    pub arm_stopped: bool,
    /// Calibration outcome delivered by the firmware this tick
    /// (`Err` = wire::CALIB_FAIL_* detail code).
    pub calib_result: Option<Result<(), u16>>,
    /// A drive service (zero / calibration of one drive) is running —
    /// [`ServiceDesk::busy`](super::ServiceDesk::busy). The arm must not be
    /// energised meanwhile.
    pub service_running: bool,
    /// Every drive runs the firmware the robot carries for it (true on a robot
    /// that carries none). A drive that runs another keeps the arm from being
    /// energised until DRIVE_SERVICE UPDATE_FIRMWARE has put the right one on it.
    pub drive_firmware_ok: bool,
}

impl TickStatus {
    /// Nominal healthy tick (tests / convenience).
    pub const NOMINAL: Self = Self {
        bus_healthy: true,
        calib_present: true,
        gravity_comp: true,
        new_fault_bits: 0,
        fault_present: false,
        arm_stopped: false,
        calib_result: None,
        service_running: false,
        drive_firmware_ok: true,
    };
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Session {
    params: SessionParams,
    mode: Mode,
    /// Controlled stop in progress (OPERATING, references braking). One-way by
    /// design: flipping `desired` back to Operate mid-stop does NOT abort it —
    /// the stop completes and the host re-enters through the full doorway.
    stopping: bool,
    stop_elapsed: u32,
    fault_latched: bool,
    fault_bits: u16,
    // Held desired state from the last accepted COMMAND.
    desired: DesiredMode,
    /// Idle-first doorway (anti-zombie): set once the host has streamed
    /// `desired = Idle` since boot. A stream that has only ever commanded Operate
    /// (a host left over from before a reboot) can NOT energise — it must arm
    /// through Idle first. Set-once; only a reboot (fresh `Session`) clears it.
    seen_idle: bool,
    last_seq: u32,
    have_stream: bool,
    cmd_age: u32,
    stable: u32,
    /// One OPERATE_REJECTED per qualified attempt (reset when desired leaves Operate).
    reject_reported: bool,
    evt_seq: u32,
    evt_code: u8,
    evt_detail: u16,
}

impl Session {
    /// The host-facing FSM: mode + doorway + motion watchdog + fault + actions.
    /// There is no connection identity to track — every valid COMMAND drives it
    /// (latest wins by `seq`); a fresh boot starts here with `seen_idle` false,
    /// so a pre-reboot Operate stream can never silently re-energise the arm.
    pub fn new(params: SessionParams) -> Self {
        Self {
            params,
            mode: Mode::Idle,
            stopping: false,
            stop_elapsed: 0,
            fault_latched: false,
            fault_bits: 0,
            desired: DesiredMode::Idle,
            seen_idle: false,
            last_seq: 0,
            have_stream: false,
            cmd_age: u32::MAX,
            stable: 0,
            reject_reported: false,
            evt_seq: 0,
            evt_code: EVT_NONE,
            evt_detail: 0,
        }
    }

    // ---- RX side -------------------------------------------------------------

    /// Feed a received COMMAND. Returns whether it was accepted (latest-wins by
    /// wrapping `seq` compare) — the caller only holds the arm payload of accepted
    /// commands. The seq tracking resets on a stale trip, so a restarted stream
    /// (seq from 0) locks back in after one watchdog period.
    pub fn on_command(&mut self, m: &CommandMsg) -> bool {
        if self.have_stream && (m.seq.wrapping_sub(self.last_seq) as i32) <= 0 {
            return false;
        }
        self.have_stream = true;
        self.last_seq = m.seq;
        self.cmd_age = 0;
        if self.desired != m.desired {
            self.reject_reported = false;
        }
        self.desired = m.desired;
        // Idle-first doorway: an explicit `desired = Idle` from the host arms the
        // machine. Only a real host command counts — the stale fallback below does
        // NOT set this, so a host that merely stalls can't self-arm.
        if m.desired == DesiredMode::Idle {
            self.seen_idle = true;
        }
        true
    }

    /// SESSION_CONFIG (mode side): limits never change while energised or faulted.
    pub fn config_allowed(&self) -> bool {
        self.mode == Mode::Idle && !self.fault_latched
    }

    // ---- the per-tick reconciliation ------------------------------------------

    /// One control tick: advance ages, reconcile `desired` vs actual, latch
    /// faults. Call EVERY tick, also in IDLE. Returns the edge action.
    pub fn tick(&mut self, s: &TickStatus) -> Action {
        self.cmd_age = self.cmd_age.saturating_add(1);
        let stale = self.cmd_age >= self.params.watchdog_steps;
        let gone = self.cmd_age >= self.params.liveness_steps.max(self.params.watchdog_steps);
        if gone {
            // A host gone holds nothing: desired falls back to Idle and the
            // stream must re-qualify from zero (stability + seq tracking reset).
            self.have_stream = false;
            self.desired = DesiredMode::Idle;
            self.stable = 0;
            self.reject_reported = false;
        } else if stale {
            // A gap: the arm holds; energising waits for an unbroken stream again.
            self.stable = 0;
        } else {
            self.stable = self.stable.saturating_add(1);
        }

        // Faults first — they win over everything, from any mode. The arm
        // quick-stops on the latch SET edge and the machine holds in Idle until the
        // cause clears AND the host streams Idle (the explicit ack, below).
        if s.new_fault_bits != 0 {
            self.fault_bits |= s.new_fault_bits;
            if !self.fault_latched {
                self.fault_latched = true;
                self.post_event(EVT_FAULT_LATCHED, self.fault_bits);
            }
            if self.mode != Mode::Idle {
                self.enter_idle();
                return Action::QuickStop;
            }
            return Action::None;
        }
        // Latch clear = cause gone AND the host streams desired=Idle (the
        // explicit acknowledgement).
        if self.fault_latched && !s.fault_present && !stale && self.desired == DesiredMode::Idle {
            self.fault_latched = false;
            self.fault_bits = 0;
            self.post_event(EVT_FAULT_CLEARED, 0);
        }

        match self.mode {
            Mode::Idle => self.tick_idle(stale, s),
            Mode::Operating => self.tick_operating(gone, s),
            Mode::Calibrating => self.tick_calibrating(gone, s),
        }
    }

    fn tick_idle(&mut self, stale: bool, s: &TickStatus) -> Action {
        if stale || self.desired == DesiredMode::Idle {
            return Action::None;
        }
        // Idle-first doorway (anti-zombie): a stream that has never commanded Idle
        // since boot cannot leave Idle — it must arm through Idle first. A normal
        // client streams Idle before it operates, so it passes freely; a pre-reboot
        // Operate stream waits here. Still qualifying, not a rejection.
        if !self.seen_idle {
            return Action::None;
        }
        // The doorway proper: stream stable long enough, hardware ready.
        if self.stable < self.params.stable_steps {
            return Action::None; // still qualifying — not a rejection
        }
        let mut rej = 0u16;
        if !s.bus_healthy {
            rej |= REJ_BUS;
        }
        if self.fault_latched {
            rej |= REJ_FAULT_LATCHED;
        }
        if s.service_running {
            rej |= REJ_SERVICE;
        }
        if !s.drive_firmware_ok {
            rej |= REJ_DRIVE_FIRMWARE;
        }
        // A calibration is only required for what actually USES it: the gravity
        // feedforward. With `gravity_comp` off (pure torque mode) the fit is never
        // read — `apply_session` zeroes the confidence and an uncalibrated unit's
        // params are all-zero anyway — so demanding one would be a ceremony that
        // buys nothing. What the gate really protects against is the host BELIEVING
        // gravity is compensated while nothing is: that belief only exists when
        // gravity_comp is armed, so that is exactly where the gate stays.
        //
        // Safe because it cannot be circumvented mid-flight: SESSION_CONFIG is
        // IDLE-only (`CONFIG_NOT_IDLE`), so arming gravity_comp always means passing
        // back through this door. The failure path is untouched either way —
        // quick-stop → the drives' eddy brake never depended on the fit.
        if self.desired == DesiredMode::Operate && !s.calib_present && s.gravity_comp {
            rej |= REJ_NO_CALIB;
        }
        if rej != 0 {
            if !self.reject_reported {
                self.reject_reported = true;
                self.post_event(EVT_OPERATE_REJECTED, rej);
            }
            return Action::None;
        }
        match self.desired {
            DesiredMode::Operate => {
                self.mode = Mode::Operating;
                self.stopping = false;
                self.stop_elapsed = 0;
                Action::Enable
            }
            DesiredMode::Calibrate => {
                self.mode = Mode::Calibrating;
                Action::BeginCalibration
            }
            DesiredMode::Idle => unreachable!(),
        }
    }

    /// `gone`: no command for `liveness_steps`. A shorter gap only makes the
    /// arm hold (the controller does that on the command age), see
    /// [`holding`](Session::holding).
    fn tick_operating(&mut self, gone: bool, s: &TickStatus) -> Action {
        if gone {
            // Watchdog: immediate quick-stop — the same proven path as the
            // fail-silent chain; the drives brake from any speed.
            //
            // It LATCHES, like any other fault (2026-07-17). It used to be "not a
            // fault": the machine dropped to Idle and the very same stream, still
            // asking for Operate, re-qualified on its own after ~100 ms. A host
            // that stutters therefore does not stop — it cycles
            // enable → trip → brake → enable at several Hz, which is what a
            // juddering arm on hardware actually was. A watchdog trip is not
            // something separate from a fault: in both cases the arm was stopped
            // WITHOUT the host asking, so in both cases the host must look and
            // acknowledge. Recovery is the one existing path: cause gone (the
            // stream is back) AND `desired = Idle` streamed → latch clears →
            // operate again. Meanwhile a stubborn Operate stream gets a loud
            // OPERATE_REJECTED(REJ_FAULT_LATCHED), not silence.
            let age = self.cmd_age.min(u16::MAX as u32) as u16;
            self.fault_bits |= FAULT_WATCHDOG;
            self.fault_latched = true;
            self.post_event(EVT_WATCHDOG_TRIPPED, age);
            self.enter_idle();
            return Action::QuickStop;
        }
        if self.desired == DesiredMode::Idle {
            self.stopping = true;
        }
        if self.stopping {
            self.stop_elapsed += 1;
            if s.arm_stopped || self.stop_elapsed >= self.params.stop_timeout_steps {
                self.enter_idle();
                return Action::QuickStop;
            }
        }
        Action::None
    }

    /// A run that ends on its own (done, failed, the stream gone) re-arms the
    /// idle-first doorway: the host is still streaming `Calibrate` when it ends
    /// and only learns of it from the event. Without the re-arm that stream
    /// started the next run at once, whose refusal (or, worse, its motion)
    /// replaced the event before the host saw it -- tiro_v2 (2026-11-27): a
    /// finished run, its CALIB_DONE overwritten by CALIB_FAILED(once per boot)
    /// while the flash write held up the telemetry.
    fn tick_calibrating(&mut self, gone: bool, s: &TickStatus) -> Action {
        // The robot runs the calibration on its own: a gap shorter than the
        // liveness changes nothing; a host gone ends the run.
        if gone {
            self.post_event(EVT_CALIB_FAILED, CALIB_FAIL_STREAM);
            self.enter_idle();
            self.seen_idle = false;
            return Action::QuickStop;
        }
        if self.desired == DesiredMode::Idle {
            self.post_event(EVT_CALIB_FAILED, CALIB_FAIL_ABORTED);
            self.enter_idle();
            return Action::QuickStop;
        }
        match s.calib_result {
            Some(Ok(())) => {
                self.post_event(EVT_CALIB_DONE, 0);
                self.enter_idle();
                self.seen_idle = false;
                Action::QuickStop
            }
            Some(Err(detail)) => {
                self.post_event(EVT_CALIB_FAILED, detail);
                self.enter_idle();
                self.seen_idle = false;
                Action::QuickStop
            }
            None => Action::None,
        }
    }

    fn enter_idle(&mut self) {
        self.mode = Mode::Idle;
        self.stopping = false;
        self.stop_elapsed = 0;
        self.reject_reported = false;
    }

    fn post_event(&mut self, code: u8, detail: u16) {
        self.evt_seq = self.evt_seq.wrapping_add(1);
        self.evt_code = code;
        self.evt_detail = detail;
    }

    // ---- telemetry accessors ---------------------------------------------------

    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// During a controlled stop the firmware feeds the controller a stale
    /// command age, so the references brake at OTG limits (the existing path).
    pub fn stopping(&self) -> bool {
        self.stopping
    }

    pub fn fault_latched(&self) -> bool {
        self.fault_latched
    }

    pub fn fault_bits(&self) -> u16 {
        self.fault_bits
    }

    /// Session-configured watchdog (SESSION_CONFIG stream_divider × cycles → ticks).
    /// Only call while IDLE (the caller gates via `config_allowed`); the value
    /// is already clamped by the caller to the protocol's 4..100 ms window.
    pub fn set_watchdog_steps(&mut self, steps: u32) {
        self.params.watchdog_steps = steps;
    }

    pub fn watchdog_steps(&self) -> u32 {
        self.params.watchdog_steps
    }

    /// Ticks without a command after which the host counts as gone.
    pub fn liveness_steps(&self) -> u32 {
        self.params.liveness_steps.max(self.params.watchdog_steps)
    }

    /// Energised and the stream in a gap: the arm stops following and holds
    /// where it braked to, until a command comes or the host counts as gone.
    pub fn holding(&self) -> bool {
        self.mode == Mode::Operating && self.cmd_age >= self.params.watchdog_steps && !self.stopping
    }

    pub fn last_cmd_seq(&self) -> u32 {
        self.last_seq
    }

    pub fn cmd_age_ticks(&self) -> u16 {
        self.cmd_age.min(u16::MAX as u32) as u16
    }

    pub fn event(&self) -> (u32, u8, u16) {
        (self.evt_seq, self.evt_code, self.evt_detail)
    }

    /// TELEMETRY/INFO `state` byte.
    pub fn state_byte(&self) -> u8 {
        match self.mode {
            Mode::Idle => 0,
            Mode::Operating => 1,
            Mode::Calibrating => 2,
        }
    }

    /// TELEMETRY/INFO `state_flags` byte (bus/calib are firmware-observed).
    pub fn state_flags(&self, bus_healthy: bool, calib_present: bool) -> u8 {
        (self.stopping as u8) * FLAG_STOPPING
            | (self.holding() as u8) * FLAG_HOLDING
            | (self.fault_latched as u8) * FLAG_FAULT_LATCHED
            | (calib_present as u8) * FLAG_CALIB_PRESENT
            | (bus_healthy as u8) * FLAG_BUS_HEALTHY
    }
}
