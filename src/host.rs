//! Blocking host client — the `std` I/O shell around [`ClientCore`].
//!
//! Two background threads per [`Robot`]: TX streams one COMMAND per period
//! (the LIBRARY keeps the watchdog fed, never the caller — a stalled user
//! thread must not quick-stop the arm), RX drains every datagram into a
//! latest-telemetry slot and the deduplicated event queue. The public API is
//! blocking and `Send + Sync` (share a `Robot` across threads freely); every
//! protocol decision lives in the host-tested [`ClientCore`], not here.
//!
//! ```no_run
//! use ruvion_protocol::host::Robot;
//! let robot = Robot::connect("192.168.10.10")?;
//! robot.operate([0.1; 7], std::time::Duration::from_secs(10))?;
//! let state = robot.state()?; // stream targets via set_right(...)
//! # Ok::<(), ruvion_protocol::host::HostError>(())
//! ```

use std::collections::VecDeque;
use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use super::client::{CalibFail, ClientCore, Event, Reject};
use super::session::Mode;
use super::wire::{
    FirmwareAckMsg, FirmwareApplyMsg, FirmwareConfirmMsg, FirmwareWriteMsg,
    self, ArmCommand, ArmTelemetry, GripperCommand, GripperTelemetry, ConfigAckMsg, DesiredMode, DriveServiceMsg, InfoMsg, QueryMsg,
    RobotMsg, ServiceAckMsg, ServiceOp, SessionConfigMsg, TelemetryMsg, UrdfChunkMsg, UrdfReadMsg,
};
use crate::Arm;

/// Everything that can go wrong on the blocking API.
#[derive(Debug)]
pub enum HostError {
    Io(io::Error),
    /// No (matching) reply within the deadline; the payload names the wait.
    Timeout(&'static str),
    /// SESSION_CONFIG answered with a non-OK status (the ack's read-back
    /// values are the ones still in force).
    ConfigRejected { status: u8, ack: ConfigAckMsg },
    /// The energising doorway said no (decoded EVT_OPERATE_REJECTED bits).
    Refused(Reject),
    /// The fault latch is set (TELEMETRY fault bits). Stream Idle to acknowledge
    /// and clear the cause, then re-operate.
    FaultLatched(u16),
    CalibFailed(CalibFail),
    /// No telemetry received (yet) — the robot never spoke.
    NoTelemetry,
    /// `operate()` timed out because the energising doorway never opened, with
    /// the blocking precondition named. The doorway is deliberately SILENT about
    /// unmet preconditions (not-yet-met is not a rejection — the session simply
    /// waits), so without this a caller only sees "timeout" and has nothing to
    /// act on.
    DoorwayBlocked(String),
    /// The URDF the robot sent did not hold together: it changed while being
    /// read, or its bytes do not match the hash the robot sent with them, or it
    /// is not text.
    Urdf(&'static str),
    /// The robot's firmware does not offer this (its INFO lacks the capability).
    Unsupported(&'static str),
    /// The calibration record the robot sent did not hold together.
    Calibration(&'static str),
}

impl From<io::Error> for HostError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

impl core::fmt::Display for HostError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "io: {e}"),
            Self::Timeout(what) => write!(f, "timeout waiting for {what}"),
            Self::Unsupported(what) => write!(f, "the robot's firmware cannot {what}: update it"),
            Self::ConfigRejected { status, .. } => match *status {
                wire::CONFIG_NOT_IDLE => write!(f, "config rejected: session not IDLE"),
                wire::CONFIG_OUT_OF_RANGE => write!(f, "config rejected: value out of range"),
                s => write!(f, "config rejected: status {s}"),
            },
            Self::Refused(r) => {
                write!(f, "refused:")?;
                if r.no_calibration() {
                    write!(f, " no-calibration")?;
                }
                if r.bus() {
                    write!(f, " bus")?;
                }
                if r.fault_latched() {
                    write!(f, " fault-latched")?;
                }
                if r.service_running() {
                    write!(f, " drive-service-running")?;
                }
                if r.drive_firmware() {
                    write!(f, " drive-firmware")?;
                }
                Ok(())
            }
            Self::DoorwayBlocked(why) => write!(f, "timeout waiting for OPERATING — {why}"),
            Self::Urdf(why) => write!(f, "URDF: {why}"),
            Self::Calibration(why) => write!(f, "calibration record: {why}"),
            Self::FaultLatched(bits) => write!(f, "fault latched: {bits:#06x}"),
            Self::CalibFailed(why) => write!(f, "calibration failed: {why:?}"),
            Self::NoTelemetry => write!(f, "no telemetry from the robot"),
        }
    }
}

impl std::error::Error for HostError {}

/// Decoded snapshot of the latest TELEMETRY.
#[derive(Clone, Copy, Debug)]
pub struct RobotState {
    pub mode: Mode,
    pub stopping: bool,
    pub fault_latched: bool,
    pub calib_present: bool,
    pub bus_healthy: bool,
    /// Calibration progress in percent (0..100) while CALIBRATING, else 0.
    pub calib_progress: u8,
    pub fault_bits: u16,
    pub left: ArmTelemetry,
    pub right: ArmTelemetry,
    /// Each arm's gripper (`present` false without one).
    pub left_gripper: GripperTelemetry,
    pub right_gripper: GripperTelemetry,
    /// Robot-side age of the newest accepted COMMAND [2 kHz ticks].
    pub cmd_age_ticks: u16,
    pub tick: u32,
    /// Host-side age of this snapshot — the link-health signal.
    pub age: Duration,
    /// Measured ROUND-TRIP: from putting a COMMAND on the wire to holding the
    /// TELEMETRY that echoes it back (`last_cmd_seq`). This is the delay a
    /// host-side controller actually closes its loop through — the number that
    /// caps how much kd, and hence kp, is usable. Both stamps are our OWN clock,
    /// so no clock sync is involved and no wire field was needed.
    /// `None` until an echo has been matched.
    pub rtt: Option<Duration>,
    /// Latest write→send delay: from `set_command` writing a fresh command to
    /// that command going on the wire. Purely host-side (the caller's own clock).
    /// With send-on-write it is a few µs; heartbeat-only it averages half a TX
    /// period. This is the client-side slice of the write→execute delay that
    /// caps host-side stiffness. `None` until a written command has been sent.
    pub write_send: Option<Duration>,
}

/// Stream/derate settings for [`Robot::configure`] — a PARTIAL update: `None`
/// (or `0`) keeps the current value, so naming one field never moves another.
#[derive(Clone, Copy, Debug, Default)]
pub struct StreamConfig {
    /// `None` = keep current, else the stiffness-envelope derate ∈ [0.1, 1].
    pub gain_derate: Option<f32>,
    /// `None` = keep current, else the velocity-envelope derate ∈ [0.2, 1].
    pub vel_derate: Option<f32>,
    /// 2 kHz ticks per message (the divider); rate = 2000/divider Hz. 0 = keep.
    pub stream_divider: u16,
    /// Gravity compensation: `None` = keep current, `Some(true)` = ON (safe
    /// default), `Some(false)` = OFF (pure torque mode — the policy provides its
    /// own gravity hold). OFF only drops the controller feedforward; the failure
    /// path (quick-stop → eddy brake) is unchanged.
    pub gravity_comp: Option<bool>,
    /// The arms in use (`wire::ARMS_LEFT`, `ARMS_RIGHT`, `ARMS_BOTH`), `None` = keep
    /// current. An arm not in use is not energised, and its faults do not stop the
    /// other. Only robots with `CAP_ARM_SELECT`.
    pub arms: Option<u8>,
}

/// How many send timestamps to keep. At 1 kHz this is 64 ms of history — far
/// more than any plausible round trip, and the seq is stored alongside so a
/// wrapped/stale slot can never be mistaken for a match.
const SEND_LOG: usize = 64;

struct State {
    core: ClientCore,
    /// (seq, when it went on the wire) — indexed by `seq % SEND_LOG`.
    send_log: [(u32, Instant); SEND_LOG],
    /// When a COMMAND last went on the wire (either path). The HEARTBEAT gates on
    /// this — a recent write (or heartbeat) suppresses it, so it only fills gaps.
    last_send: Instant,
    /// Diagnostics, the largest since [`Robot::take_send_timing`]: between two
    /// COMMANDs going out, and one socket `send` call taking.
    send_gap_max: Duration,
    send_call_max: Duration,
    /// When a WRITE last went on the wire. The send-on-write flood cap gates on
    /// THIS, not `last_send`, so a heartbeat firing just before a write can never
    /// trip the cap — the write→send delay stays ~0 regardless of how the caller's
    /// cadence and the heartbeat happen to align.
    last_write_send: Instant,
    /// When the caller last WROTE a fresh command that has not yet been sent —
    /// consumed by the next send to measure `write_send`. `None` between a send
    /// and the next write.
    last_write: Option<Instant>,
    /// Latest measured write→send delay (see `RobotState::write_send`).
    write_send: Option<Duration>,
    /// Latest matched round trip (see `RobotState::rtt`).
    rtt: Option<Duration>,
    telem: Option<TelemetryMsg>,
    telem_at: Option<Instant>,
    info: Option<InfoMsg>,
    ack: Option<ConfigAckMsg>,
    service: Option<ServiceAckMsg>,
    /// The last URDF_CHUNK and its bytes.
    urdf_chunk: Option<(UrdfChunkMsg, Vec<u8>)>,
    /// The last CALIBRATION_CHUNK and its bytes.
    calibration_chunk: Option<(wire::CalibrationChunkMsg, Vec<u8>)>,
    firmware: Option<FirmwareAckMsg>,
    /// User-facing queue, drained by [`Robot::take_events`].
    events: VecDeque<Event>,
    /// Waiter-facing ring (indexed) — `operate`/`calibrate` scan for events
    /// newer than their start without racing the user's drain.
    recent: VecDeque<(u64, Event)>,
    evt_counter: u64,
}

struct Shared {
    /// The host clock's zero for command stamps ([`Robot::host_time_us`]).
    epoch: Instant,
    m: Mutex<State>,
    cv: Condvar,
    sock: UdpSocket,
    running: AtomicBool,
    period_us: AtomicU32,
    /// Send-on-write: a fresh `set_command` sends immediately (flood-capped at a
    /// quarter period), so a freshly-computed torque leaves the host at once
    /// instead of waiting up to a full TX period for the heartbeat — `write_send`
    /// drops from ~a third of a period to a few µs (measured 2026-07-17). The
    /// heartbeat then only fills the gaps writes leave (`tx_loop`). If writes stall,
    /// the 3/4-period gate resumes the feed within ~1.75 periods worst case
    /// (measured ≤1.5 at 1 kHz) — inside the ≥2-period watchdog — and never halves
    /// the rate the way an at-one-period gate did (2026-07-17). Default on.
    send_on_write: AtomicBool,
}

/// A connected robot. All methods are `&self` and thread-safe; dropping the
/// handle streams a controlled stop (best effort) and shuts the threads down.
pub struct Robot {
    sh: Arc<Shared>,
    threads: Vec<JoinHandle<()>>,
}

const RETRIES: u32 = 4;
/// How often a firmware request is repeated while its answer is out.
const FIRMWARE_REPEAT: Duration = Duration::from_millis(100);
/// How long a firmware request is repeated before the robot counts as gone.
/// Long enough for a robot that erases a flash sector before it answers.
pub const FIRMWARE_PATIENCE: Duration = Duration::from_secs(10);
const REPLY_WINDOW: Duration = Duration::from_millis(300);

impl Robot {
    /// Connect to a robot (`"host"` or `"host:port"`; the protocol port is the
    /// default). Performs the initial QUERY (identity + session-effective limits)
    /// and starts the Idle stream — that Idle stream also arms the robot's
    /// idle-first doorway, so a later `operate` is honoured.
    pub fn connect(addr: &str) -> Result<Self, HostError> {
        let addr: SocketAddr = if addr.contains(':') {
            addr.parse().map_err(|_| HostError::Timeout("valid address"))?
        } else {
            format!("{addr}:{}", wire::PORT)
                .parse()
                .map_err(|_| HostError::Timeout("valid address"))?
        };
        let sock = UdpSocket::bind(("0.0.0.0", 0))?;
        sock.connect(addr)?;
        sock.set_read_timeout(Some(Duration::from_millis(25)))?;
        let seed = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.subsec_nanos())
            .unwrap_or(0);
        let sh = Arc::new(Shared {
            epoch: Instant::now(),
            m: Mutex::new(State {
                core: ClientCore::new(seed),
                send_log: [(u32::MAX, Instant::now()); SEND_LOG],
                last_send: Instant::now(),
                send_gap_max: Duration::ZERO,
                send_call_max: Duration::ZERO,
                last_write_send: Instant::now(),
                last_write: None,
                write_send: None,
                rtt: None,
                telem: None,
                telem_at: None,
                info: None,
                ack: None,
                service: None,
                urdf_chunk: None,
                calibration_chunk: None,
                firmware: None,
                events: VecDeque::new(),
                recent: VecDeque::new(),
                evt_counter: 0,
            }),
            cv: Condvar::new(),
            sock,
            running: AtomicBool::new(true),
            period_us: AtomicU32::new(4_000), // 250 Hz until INFO says otherwise
            send_on_write: AtomicBool::new(true),
        });
        let rx = {
            let sh = sh.clone();
            std::thread::spawn(move || rx_loop(&sh))
        };
        let mut robot = Self { sh, threads: vec![rx] };
        let info = robot.query()?;
        robot
            .sh
            .period_us
            .store(u32::from(info.stream_divider.max(1)) * 500, Ordering::Relaxed);
        let tx = {
            let sh = robot.sh.clone();
            std::thread::spawn(move || tx_loop(&sh))
        };
        robot.threads.push(tx);
        // A firmware on trial stays once its host has heard it and told it so. Having read its
        // INFO is having heard it; whether it then hears this is the other half.
        if info.state_flags & wire::FLAG_TRIAL != 0 {
            robot.confirm_firmware(info.build_id)?;
        }
        Ok(robot)
    }

    /// Tells the robot that the firmware it runs, `build_id` as its INFO
    /// reports it, stays. A robot whose new firmware is on trial
    /// ([`wire::FLAG_TRIAL`]) goes back to the one before without this;
    /// [`Robot::connect`] sends it by itself. Returns the answer:
    /// FW_CONFIRMED, or a refusal when the robot runs another build.
    pub fn confirm_firmware(&self, build_id: u32) -> Result<FirmwareAckMsg, HostError> {
        self.firmware_round_trip(|token, buf| {
            let m = FirmwareConfirmMsg { token, arm: Arm::Left, drive: wire::FIRMWARE_ROBOT, build_id };
            wire::encode_firmware_confirm(&m, buf)
        })
    }

    /// The robot's URDF, read chunk by chunk (each token-matched and retried
    /// like QUERY) and checked against the hash the robot sends with it.
    /// Read-only: it can be called in any mode. Only robots that report
    /// [`wire::CAP_URDF_READ`] answer; others let it time out.
    pub fn urdf(&self) -> Result<String, HostError> {
        let mut urdf = Vec::new();
        let mut first: Option<UrdfChunkMsg> = None;
        loop {
            let (m, data) = self.urdf_chunk(urdf.len() as u32)?;
            let first = *first.get_or_insert(m);
            if (m.total_len, m.urdf_hash) != (first.total_len, first.urdf_hash) {
                return Err(HostError::Urdf("the URDF changed while it was being read"));
            }
            if data.is_empty() {
                break;
            }
            urdf.extend_from_slice(&data);
        }
        let expected = first.map_or(0, |m| m.total_len) as usize;
        if urdf.len() != expected || first.is_some_and(|m| wire::urdf_hash(&urdf) != m.urdf_hash) {
            return Err(HostError::Urdf("the bytes do not match the robot's hash"));
        }
        String::from_utf8(urdf).map_err(|_| HostError::Urdf("not UTF-8 text"))
    }

    /// The robot's calibration record: what its calibration run measured of this unit
    /// (gravity, friction, inertia), as the robot uses it now. Its bytes, as
    /// docs/protocol.md lays them out; read like [`urdf`](Self::urdf) and checked against
    /// the robot's hash. Read-only: it can be called in any mode. Only robots that report
    /// [`wire::CAP_CALIBRATION_READ`] answer; others let it time out.
    pub fn calibration(&self) -> Result<Vec<u8>, HostError> {
        let mut record = Vec::new();
        let mut first: Option<wire::CalibrationChunkMsg> = None;
        loop {
            let (m, data) = self.calibration_chunk(record.len() as u32)?;
            let first = *first.get_or_insert(m);
            if (m.total_len, m.hash) != (first.total_len, first.hash) {
                return Err(HostError::Calibration("the record changed while it was being read"));
            }
            if data.is_empty() {
                break;
            }
            record.extend_from_slice(&data);
        }
        let expected = first.map_or(0, |m| m.total_len) as usize;
        if record.len() != expected || first.is_some_and(|m| wire::urdf_hash(&record) != m.hash) {
            return Err(HostError::Calibration("the bytes do not match the robot's hash"));
        }
        Ok(record)
    }

    /// One CALIBRATION_READ → CALIBRATION_CHUNK round trip.
    fn calibration_chunk(&self, offset: u32) -> Result<(wire::CalibrationChunkMsg, Vec<u8>), HostError> {
        for _ in 0..RETRIES {
            let token = {
                let mut st = self.sh.m.lock().unwrap();
                st.core.next_token()
            };
            let mut buf = [0u8; wire::MAX_LEN];
            let n = wire::encode_calibration_read(&wire::CalibrationReadMsg { token, offset }, &mut buf).unwrap();
            self.sh.sock.send(&buf[..n])?;
            let deadline = Instant::now() + REPLY_WINDOW;
            let mut st = self.sh.m.lock().unwrap();
            loop {
                if let Some((m, data)) = &st.calibration_chunk {
                    if m.token == token && m.offset == offset {
                        return Ok((*m, data.clone()));
                    }
                }
                let left = deadline.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    break;
                }
                st = self.sh.cv.wait_timeout(st, left).unwrap().0;
            }
        }
        Err(HostError::Timeout("CALIBRATION_CHUNK"))
    }

    /// One URDF_READ → URDF_CHUNK round trip.
    fn urdf_chunk(&self, offset: u32) -> Result<(UrdfChunkMsg, Vec<u8>), HostError> {
        for _ in 0..RETRIES {
            let token = {
                let mut st = self.sh.m.lock().unwrap();
                st.core.next_token()
            };
            let mut buf = [0u8; wire::MAX_LEN];
            let n = wire::encode_urdf_read(&UrdfReadMsg { token, offset }, &mut buf).unwrap();
            self.sh.sock.send(&buf[..n])?;
            let deadline = Instant::now() + REPLY_WINDOW;
            let mut st = self.sh.m.lock().unwrap();
            loop {
                if let Some((m, data)) = &st.urdf_chunk {
                    if m.token == token && m.offset == offset {
                        return Ok((*m, data.clone()));
                    }
                }
                let left = deadline.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    break;
                }
                st = self.sh.cv.wait_timeout(st, left).unwrap().0;
            }
        }
        Err(HostError::Timeout("URDF_CHUNK"))
    }

    /// Sends `image` as the new firmware of the robot's controller (`drive`
    /// [`wire::FIRMWARE_ROBOT`], `arm` ignored) and starts it: FIRMWARE_WRITE
    /// piece by piece, each repeated until its answer comes, going on from
    /// wherever the robot says the image so far ends, then FIRMWARE_APPLY.
    /// `on_progress` sees the bytes in so far and the total.
    ///
    /// Returns the last answer: FW_APPLYING when the robot restarts into the
    /// image. A refusal or failure is an answer too, not an error; look at its
    /// `status` and `reason`. Whether the new firmware then runs, its
    /// `build_id` in INFO says once the robot is back; it runs on trial until
    /// a [`Robot::connect`] has confirmed it. `Err` only for
    /// transport: no answer for [`FIRMWARE_PATIENCE`].
    pub fn update_firmware(
        &self,
        arm: Arm,
        drive: u8,
        image: &[u8],
        mut on_progress: impl FnMut(u32, u32),
    ) -> Result<FirmwareAckMsg, HostError> {
        let total_len = u32::try_from(image.len()).map_err(|_| HostError::Timeout("an image under 4 GB"))?;
        let image_crc = wire::firmware_crc(image);
        let mut offset = 0u32;
        while offset < total_len {
            let end = (offset as usize + wire::FIRMWARE_CHUNK_MAX).min(image.len());
            let ack = self.firmware_round_trip(|token, buf| {
                let m = FirmwareWriteMsg { token, arm, drive, total_len, image_crc, offset };
                wire::encode_firmware_write(&m, &image[offset as usize..end], buf)
            })?;
            let ours = (ack.total_len, ack.image_crc) == (total_len, image_crc);
            match ack.status {
                wire::FW_RECEIVING if ours => offset = ack.received,
                wire::FW_COMPLETE if ours => offset = total_len,
                wire::FW_REFUSED if ack.reason == wire::FW_REFUSE_OUT_OF_ORDER => offset = if ours { ack.received } else { 0 },
                _ => return Ok(ack),
            }
            on_progress(offset, total_len);
        }
        self.firmware_round_trip(|token, buf| {
            wire::encode_firmware_apply(&FirmwareApplyMsg { token, arm, drive, total_len, image_crc }, buf)
        })
    }

    /// One firmware request, repeated with a fresh token every
    /// [`FIRMWARE_REPEAT`] until its answer comes.
    fn firmware_round_trip(
        &self,
        encode: impl Fn(u32, &mut [u8]) -> Option<usize>,
    ) -> Result<FirmwareAckMsg, HostError> {
        let deadline = Instant::now() + FIRMWARE_PATIENCE;
        while Instant::now() < deadline {
            let token = self.sh.m.lock().unwrap().core.next_token();
            let mut buf = [0u8; wire::MAX_LEN];
            let n = encode(token, &mut buf).expect("a firmware request fits a datagram");
            self.sh.sock.send(&buf[..n])?;
            let until = Instant::now() + FIRMWARE_REPEAT;
            let mut st = self.sh.m.lock().unwrap();
            loop {
                if let Some(a) = st.firmware.take_if(|a| a.token == token) {
                    return Ok(a);
                }
                let left = until.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    break;
                }
                st = self.sh.cv.wait_timeout(st, left).unwrap().0;
            }
        }
        Err(HostError::Timeout("FIRMWARE_ACK"))
    }

    /// Fresh QUERY → INFO (token-matched, retried). Read-only: it reports the
    /// robot's identity + session-effective limits and commits nothing.
    pub fn query(&self) -> Result<InfoMsg, HostError> {
        for _ in 0..RETRIES {
            let token = {
                let mut st = self.sh.m.lock().unwrap();
                st.core.next_token()
            };
            let mut buf = [0u8; wire::MAX_LEN];
            let n = wire::encode_query(&QueryMsg { token }, &mut buf).unwrap();
            self.sh.sock.send(&buf[..n])?;
            let deadline = Instant::now() + REPLY_WINDOW;
            let mut st = self.sh.m.lock().unwrap();
            loop {
                if let Some(i) = st.info {
                    if i.token == token {
                        return Ok(i);
                    }
                }
                let left = deadline.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    break;
                }
                st = self.sh.cv.wait_timeout(st, left).unwrap().0;
            }
        }
        Err(HostError::Timeout("INFO"))
    }

    /// Apply session config (IDLE only, robot-enforced). On success the client
    /// stream re-paces itself to the acknowledged rate.
    pub fn configure(&self, cfg: StreamConfig) -> Result<ConfigAckMsg, HostError> {
        // A robot without it would not answer at all.
        if cfg.arms.is_some() && self.query()?.capabilities & wire::CAP_ARM_SELECT == 0 {
            return Err(HostError::Unsupported("run with one arm alone"));
        }
        for _ in 0..RETRIES {
            let token = {
                let mut st = self.sh.m.lock().unwrap();
                st.core.next_token()
            };
            let msg = SessionConfigMsg {
                token,
                // 0.0 = keep, per the wire contract.
                gain_derate: cfg.gain_derate.unwrap_or(0.0),
                vel_derate: cfg.vel_derate.unwrap_or(0.0),
                stream_divider: cfg.stream_divider,
                gravity_comp: match cfg.gravity_comp {
                    None => wire::GRAV_COMP_KEEP,
                    Some(true) => wire::GRAV_COMP_ON,
                    Some(false) => wire::GRAV_COMP_OFF,
                },
                arms: cfg.arms.unwrap_or(0),
            };
            let mut buf = [0u8; wire::MAX_LEN];
            let n = wire::encode_session_config(&msg, &mut buf).unwrap();
            self.sh.sock.send(&buf[..n])?;
            let deadline = Instant::now() + REPLY_WINDOW;
            let mut st = self.sh.m.lock().unwrap();
            loop {
                if let Some(a) = st.ack {
                    if a.token == token {
                        if a.status != wire::CONFIG_OK {
                            return Err(HostError::ConfigRejected { status: a.status, ack: a });
                        }
                        self.sh
                            .period_us
                            .store(u32::from(a.stream_divider.max(1)) * 500, Ordering::Relaxed);
                        return Ok(a);
                    }
                }
                let left = deadline.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    break;
                }
                st = self.sh.cv.wait_timeout(st, left).unwrap().0;
            }
        }
        Err(HostError::Timeout("CONFIG_ACK"))
    }

    /// The latest telemetry, decoded. `Err(NoTelemetry)` until the robot has
    /// spoken once; check [`RobotState::age`] for link health after that.
    pub fn state(&self) -> Result<RobotState, HostError> {
        let st = self.sh.m.lock().unwrap();
        let (t, at) = match (st.telem, st.telem_at) {
            (Some(t), Some(at)) => (t, at),
            _ => return Err(HostError::NoTelemetry),
        };
        Ok(decode_state(&t, at.elapsed(), st.rtt, st.write_send))
    }

    /// Replace one arm's streamed command. With send-on-write on (the default)
    /// the fresh command goes on the wire immediately, so it does not wait up to
    /// a full TX period for the heartbeat — measured `write_send` drops from ~a
    /// third of a period to a few µs. The immediate send is gated only lightly (a
    /// quarter period) as flood protection: a caller at the stream rate always
    /// passes, a runaway loop is capped at ~4× the rate. The heartbeat fills any
    /// gap the writes leave, and stays clear of them (see `tx_loop`).
    ///
    /// An unstamped command (`stamp_us` 0) is stamped now
    /// ([`host_time_us`](Self::host_time_us)): its target motion is taken as
    /// valid at the moment of the call.
    pub fn set_command(&self, arm: Arm, mut cmd: ArmCommand) {
        if cmd.stamp_us == 0 {
            cmd.stamp_us = self.host_time_us();
        }
        let period = Duration::from_micros(u64::from(self.sh.period_us.load(Ordering::Relaxed)));
        let sow = self.sh.send_on_write.load(Ordering::Relaxed);
        let due = {
            let mut st = self.sh.m.lock().unwrap();
            match arm {
                Arm::Left => st.core.set_left(cmd),
                Arm::Right => st.core.set_right(cmd),
            }
            st.last_write = Some(Instant::now());
            // Flood cap against the last WRITE only (see `last_write_send`).
            sow && st.last_write_send.elapsed() >= period / 4
        };
        if due {
            send_command(&self.sh, true);
        }
    }

    /// Replace `arm`'s gripper command (its closing force), sent on write as
    /// [`set_command`](Self::set_command) does the arm's.
    pub fn set_gripper_command(&self, arm: Arm, cmd: GripperCommand) {
        let period = Duration::from_micros(u64::from(self.sh.period_us.load(Ordering::Relaxed)));
        let sow = self.sh.send_on_write.load(Ordering::Relaxed);
        let due = {
            let mut st = self.sh.m.lock().unwrap();
            st.core.set_gripper(arm, cmd);
            st.last_write = Some(Instant::now());
            sow && st.last_write_send.elapsed() >= period / 4
        };
        if due {
            send_command(&self.sh, true);
        }
    }

    /// The command the stream carries for `arm`'s gripper now.
    pub fn gripper_command(&self, arm: Arm) -> GripperCommand {
        self.sh.m.lock().unwrap().core.gripper_command(arm)
    }

    /// The command the stream carries for `arm` now (the latest written, or
    /// the hold `operate` set): where its target stands.
    pub fn command(&self, arm: Arm) -> ArmCommand {
        self.sh.m.lock().unwrap().core.arm_command(arm)
    }

    /// The host clock command stamps are on: µs since this `Robot` was
    /// made, monotonic, wrapping (every ~71 min); never 0 (0 means unstamped).
    pub fn host_time_us(&self) -> u32 {
        (self.sh.epoch.elapsed().as_micros() as u32).max(1)
    }

    /// Toggle send-on-write (default on). Off = the classic heartbeat-only stream
    /// (one send per TX period). Exposed mainly to A/B the write→send latency.
    pub fn set_send_on_write(&self, on: bool) {
        self.sh.send_on_write.store(on, Ordering::Relaxed);
    }

    /// Drain the event queue (deduplicated, in arrival order).
    /// The stream's own timing since the last call: the longest gap between two
    /// COMMANDs this host put out, and the longest a socket `send` took. Set
    /// against the robot's view of the gaps, it tells a late host from a slow
    /// path (adapter, network).
    pub fn take_send_timing(&self) -> (Duration, Duration) {
        let mut st = self.sh.m.lock().unwrap();
        let t = (st.send_gap_max, st.send_call_max);
        st.send_gap_max = Duration::ZERO;
        st.send_call_max = Duration::ZERO;
        t
    }

    pub fn take_events(&self) -> Vec<Event> {
        let mut st = self.sh.m.lock().unwrap();
        st.events.drain(..).collect()
    }

    /// Energise, holding the CURRENT measured pose at the given per-joint
    /// stiffness scale (the validated hold-current pattern: no jump, gains
    /// ramp robot-side). Blocks until OPERATING. On failure the stream falls
    /// back to Idle.
    ///
    /// The grippers start with no force: they open, or stay open.
    pub fn operate(&self, scale: [f32; 7], timeout: Duration) -> Result<(), HostError> {
        // Fresh measured pose as the hold target for both arms.
        let deadline = Instant::now() + timeout;
        self.arm_idle(deadline)?;
        let t = self.wait_telemetry(deadline)?;
        let now = self.host_time_us();
        let hold = |arm: &ArmTelemetry| ArmCommand {
            target_position: arm.position,
            target_velocity: [0.0; 7],
            target_acceleration: [0.0; 7],
            tau_ff: [0.0; 7],
            scale,
            stamp_us: now,
        };
        let start = {
            let mut st = self.sh.m.lock().unwrap();
            let (l, r) = (hold(&t.left), hold(&t.right));
            st.core.set_left(l);
            st.core.set_right(r);
            st.core.set_gripper(Arm::Left, GripperCommand::ZERO);
            st.core.set_gripper(Arm::Right, GripperCommand::ZERO);
            st.core.set_desired(DesiredMode::Operate);
            st.evt_counter
        };
        let result = self.wait_mode(Mode::Operating, start, deadline, "OPERATING");
        if result.is_err() {
            self.sh.m.lock().unwrap().core.set_desired(DesiredMode::Idle);
        }
        // A bare timeout is useless here: the doorway stays SILENT on an unmet
        // precondition by design, so nothing is rejected and nothing is logged —
        // the caller just waits and gives up. Name the blocker instead.
        match result {
            Err(HostError::Timeout(_)) => Err(HostError::DoorwayBlocked(self.doorway_reason())),
            other => other,
        }
    }

    /// Why the energising doorway did not open, read off the last TELEMETRY in
    /// the order the robot itself checks the preconditions. No extra round trip
    /// is needed — `state_flags` already carries all three.
    fn doorway_reason(&self) -> String {
        let Some(t) = self.sh.m.lock().unwrap().telem else {
            return "the robot sent no telemetry at all (bus down, or it never spoke)".to_string();
        };
        if t.state_flags & wire::FLAG_FAULT_LATCHED != 0 {
            return format!(
                "a fault is latched (bits {:#06x}). Clear the cause, then call idle() to \
                 acknowledge it and retry",
                t.fault_bits
            );
        }
        if t.state_flags & wire::FLAG_BUS_HEALTHY == 0 {
            return "the EtherCAT bus is not healthy — are the drives powered on?".to_string();
        }
        if t.state_flags & wire::FLAG_CALIB_PRESENT == 0 {
            return "the robot has NO stored calibration, so the doorway refuses to energise. \
                    Run calibrate() once (~30 min). Note a firmware flash ERASES it."
                .to_string();
        }
        format!(
            "bus, calibration and fault latch are all fine, so the command stream is the \
             suspect — it must be stable and idle-first armed (cmd_age was {} ticks)",
            t.cmd_age_ticks
        )
    }

    /// One drive service, to its end: sends a DRIVE_SERVICE with a fresh token
    /// and repeats it every `repeat` (the robot answers each repeat with the
    /// job's state; for a calibration the repeats are also its dead man) until
    /// the ack is final — DONE, FAILED, REFUSED, ABORTED, or, for `Status`,
    /// whatever the first answer is. `on_ack` sees every answer (progress).
    ///
    /// `drive`: 1..=7, or 8 for the arm's gripper. Returns the final ack;
    /// inspect `status`/`reason` — a refusal or failure is an answer, not an
    /// error. `Err` only for transport (no answer within `timeout`).
    pub fn drive_service(
        &self,
        arm: Arm,
        drive: u8,
        op: ServiceOp,
        repeat: Duration,
        timeout: Duration,
        mut on_ack: impl FnMut(&ServiceAckMsg),
    ) -> Result<ServiceAckMsg, HostError> {
        let token = self.sh.m.lock().unwrap().core.next_token();
        let msg = DriveServiceMsg { token, arm, drive, op };
        let mut buf = [0u8; wire::MAX_LEN];
        let n = wire::encode_drive_service(&msg, &mut buf).unwrap();
        // `timeout` counts from the last answer, so a long calibration that
        // keeps answering is never cut short by it.
        let mut heard = Instant::now();
        loop {
            self.sh.sock.send(&buf[..n])?;
            let next = Instant::now() + repeat;
            let mut st = self.sh.m.lock().unwrap();
            loop {
                if let Some(a) = st.service.take() {
                    if a.token == token {
                        heard = Instant::now();
                        on_ack(&a);
                        if op == ServiceOp::Status || a.status != wire::SVC_RUNNING {
                            return Ok(a);
                        }
                    }
                }
                let left = next.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    break;
                }
                st = self.sh.cv.wait_timeout(st, left).unwrap().0;
            }
            drop(st);
            if heard.elapsed() > timeout {
                return Err(HostError::Timeout("SERVICE_ACK"));
            }
        }
    }

    /// Controlled stop: stream Idle and block until the session is back in
    /// IDLE (braking to rest takes up to ~2 s robot-side).
    pub fn idle(&self, timeout: Duration) -> Result<(), HostError> {
        let start = {
            let mut st = self.sh.m.lock().unwrap();
            st.core.set_desired(DesiredMode::Idle);
            st.evt_counter
        };
        self.wait_mode(Mode::Idle, start, Instant::now() + timeout, "IDLE")
    }

    /// Run the combined gravity → friction calibration (ONE uninterruptible
    /// run, ~30 min on Tiro — size `timeout` accordingly) and block until it
    /// finishes. On ANY outcome the stream falls back to Idle: done means
    /// done, and a failed run is the operator's call to look, never an
    /// auto-retry. One successful run per power cycle
    /// ([`CalibFail::OncePerBoot`] = it already completed this boot).
    pub fn calibrate(&self, timeout: Duration) -> Result<(), HostError> {
        let deadline = Instant::now() + timeout;
        let start = self.calibrate_begin(deadline)?;
        let r = loop {
            if let Some(r) = self.calibrate_poll(start, deadline.saturating_duration_since(Instant::now())) {
                break r;
            }
            if Instant::now() >= deadline {
                break Err(HostError::Timeout("CALIB_DONE"));
            }
        };
        self.calibrate_end();
        r
    }

    /// Start streaming `desired = Calibrate` and return the event cursor to poll
    /// from. Split out of [`calibrate`](Self::calibrate) so a caller that must stay responsive —
    /// notably the Python binding, which has to let the interpreter see a pending
    /// Ctrl-C — can wait in short slices instead of one uninterruptible block.
    /// Pair every `calibrate_begin` with a [`calibrate_end`](Self::calibrate_end).
    pub fn calibrate_begin(&self, deadline: Instant) -> Result<u64, HostError> {
        self.arm_idle(deadline)?;
        let mut st = self.sh.m.lock().unwrap();
        st.core.set_desired(DesiredMode::Calibrate);
        Ok(st.evt_counter)
    }

    /// Wait until the robot has demonstrably RECEIVED our idle stream, before
    /// asking for a mode change.
    ///
    /// The idle-first doorway needs one command carrying `desired = Idle`, and
    /// `connect` returns the moment the TX thread is spawned — so a script that
    /// calls `operate()`/`calibrate()` right away can flip `desired` before a
    /// single Idle ever went out. The door then waits forever, silently (an unmet
    /// precondition is not a rejection), which looks exactly like a hang. Proof
    /// that it arrived is the robot's own `cmd_age_ticks`: fresh means it is
    /// seeing our stream, and what we stream until this returns is Idle.
    fn arm_idle(&self, deadline: Instant) -> Result<(), HostError> {
        loop {
            let t = self.wait_telemetry(deadline)?;
            if t.cmd_age_ticks < 100 {
                return Ok(());
            }
            if Instant::now() >= deadline {
                return Err(HostError::Timeout("the robot to receive the idle stream"));
            }
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    /// Wait up to `slice` for the run to finish. `None` = still running (keep
    /// polling); `Some` = the outcome. Does NOT touch `desired`, so slicing the
    /// wait never interrupts the run itself.
    pub fn calibrate_poll(&self, start: u64, slice: Duration) -> Option<Result<(), HostError>> {
        let st = self.sh.m.lock().unwrap();
        let found = st.recent.iter().find_map(|&(i, e)| {
            (i >= start
                && matches!(e, Event::CalibDone | Event::CalibFailed(_) | Event::FaultLatched(_)))
            .then_some(e)
        });
        match found {
            Some(Event::CalibDone) => return Some(Ok(())),
            Some(Event::CalibFailed(why)) => return Some(Err(HostError::CalibFailed(why))),
            Some(Event::FaultLatched(bits)) => return Some(Err(HostError::FaultLatched(bits))),
            _ => {}
        }
        if slice.is_zero() {
            return None;
        }
        let _unused = self.sh.cv.wait_timeout(st, slice).unwrap().0;
        None
    }

    /// Stop asking for a calibration (streams `desired = Idle` again). The robot
    /// answers a run cut short with CALIB_FAIL_ABORTED — the flash is untouched.
    pub fn calibrate_end(&self) {
        self.sh.m.lock().unwrap().core.set_desired(DesiredMode::Idle);
    }

    fn wait_telemetry(&self, deadline: Instant) -> Result<TelemetryMsg, HostError> {
        let mut st = self.sh.m.lock().unwrap();
        loop {
            if let (Some(t), Some(at)) = (st.telem, st.telem_at) {
                if at.elapsed() < Duration::from_millis(500) {
                    return Ok(t);
                }
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Err(HostError::NoTelemetry);
            }
            st = self.sh.cv.wait_timeout(st, left).unwrap().0;
        }
    }

    /// Block until the session reports `want` — failing fast on a doorway
    /// rejection or fault event newer than `start`.
    fn wait_mode(
        &self,
        want: Mode,
        start: u64,
        deadline: Instant,
        what: &'static str,
    ) -> Result<(), HostError> {
        let mut st = self.sh.m.lock().unwrap();
        loop {
            if let Some(t) = st.telem {
                if mode_of(t.state) == Some(want) {
                    return Ok(());
                }
            }
            for &(i, e) in st.recent.iter() {
                if i < start {
                    continue;
                }
                match e {
                    Event::OperateRejected(r) => return Err(HostError::Refused(r)),
                    Event::FaultLatched(bits) => return Err(HostError::FaultLatched(bits)),
                    _ => {}
                }
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Err(HostError::Timeout(what));
            }
            st = self.sh.cv.wait_timeout(st, left).unwrap().0;
        }
    }
}

impl Drop for Robot {
    /// Best-effort controlled stop, then thread shutdown. If the process dies
    /// instead, the robot's watchdog quick-stops on its own — by design.
    fn drop(&mut self) {
        let energised = {
            let mut st = self.sh.m.lock().unwrap();
            st.core.set_desired(DesiredMode::Idle);
            st.telem.map(|t| mode_of(t.state) != Some(Mode::Idle)).unwrap_or(false)
        };
        if energised {
            let _ = self.idle(Duration::from_millis(2_500));
        }
        self.sh.running.store(false, Ordering::Relaxed);
        self.sh.cv.notify_all();
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

fn mode_of(state: u8) -> Option<Mode> {
    match state {
        0 => Some(Mode::Idle),
        1 => Some(Mode::Operating),
        2 => Some(Mode::Calibrating),
        _ => None,
    }
}

fn decode_state(
    t: &TelemetryMsg,
    age: Duration,
    rtt: Option<Duration>,
    write_send: Option<Duration>,
) -> RobotState {
    RobotState {
        mode: mode_of(t.state).unwrap_or(Mode::Idle),
        stopping: t.state_flags & wire::FLAG_STOPPING != 0,
        fault_latched: t.state_flags & wire::FLAG_FAULT_LATCHED != 0,
        calib_present: t.state_flags & wire::FLAG_CALIB_PRESENT != 0,
        bus_healthy: t.state_flags & wire::FLAG_BUS_HEALTHY != 0,
        calib_progress: t.calib_progress,
        fault_bits: t.fault_bits,
        left: t.left,
        right: t.right,
        left_gripper: t.left_gripper,
        right_gripper: t.right_gripper,
        cmd_age_ticks: t.cmd_age_ticks,
        tick: t.tick,
        age,
        rtt,
        write_send,
    }
}

/// Put one COMMAND on the wire, stamping the send log (RTT echo), `last_send`,
/// and — if a fresh write was pending — its write→send delay. Unconditional in
/// itself; both callers (the heartbeat and send-on-write) decide via [`maybe_send`]
/// whether a send is due. See [`tx_loop`] for the halving lesson behind that gate.
fn send_command(sh: &Shared, is_write: bool) {
    let cmd = {
        let mut st = sh.m.lock().unwrap();
        let now = Instant::now();
        let c = st.core.command();
        st.send_log[c.seq as usize % SEND_LOG] = (c.seq, now);
        let gap = now.saturating_duration_since(st.last_send);
        st.send_gap_max = st.send_gap_max.max(gap);
        st.last_send = now;
        if is_write {
            st.last_write_send = now;
        }
        // A fresh write is now leaving the host — record how long it waited.
        if let Some(w) = st.last_write.take() {
            st.write_send = Some(now.saturating_duration_since(w));
        }
        c
        // lock drops here — never hold it across the socket send
    };
    let mut buf = [0u8; wire::MAX_LEN];
    if let Some(n) = wire::encode_command(&cmd, &mut buf) {
        let t = Instant::now();
        let _ = sh.sock.send(&buf[..n]);
        let took = t.elapsed();
        let mut st = sh.m.lock().unwrap();
        st.send_call_max = st.send_call_max.max(took);
    }
}

/// The heartbeat gate: send a keep-alive only if at least `min_gap` has passed
/// since ANY send (`last_send`). At the stream rate the writes keep `last_send`
/// fresh, so this stays quiet and only fills the gap when writes stall.
fn maybe_send(sh: &Shared, min_gap: Duration) {
    let due = {
        let st = sh.m.lock().unwrap();
        st.last_send.elapsed() >= min_gap
    };
    if due {
        send_command(sh, false);
    }
}

/// Sleep for the bulk of the wait, then SPIN this last stretch.
///
/// `thread::sleep` on a general-purpose OS returns LATE — usually by tens of µs,
/// under load by milliseconds. At 250 Hz that is invisible (the watchdog is
/// 5 cycles × 8 ticks = 20 ms, i.e. 16 ms of slack). At 1 kHz it is fatal: the
/// watchdog is 5 × 2 ticks = **5 ms**, so ONE overslept wake-up quick-stops the
/// arm — and the arm then cycles enable→trip→enable, which is what a juddering
/// robot on hardware actually was (2026-07-17).
///
/// The watchdog is deliberately RATE-RELATIVE ("N missed messages") — a faster
/// stream should notice loss faster, and widening it to cover a sloppy host would
/// throw that away. So the punctuality belongs HERE. The spin costs ~150 µs of
/// one core per period (15 % at 1 kHz, 4 % at 250 Hz) and buys the low
/// write→execute delay that a stiff host-side controller needs in the first
/// place: the TX wait is one of the two dominant terms in the loop delay (the
/// other is the telemetry period — both scale with the stream rate).
const TX_SPIN: Duration = Duration::from_micros(150);
/// The spin's floor and ceiling, and what it keeps above the latest wake-ups
/// (the TX loop learns how late the OS wakes it and spins that much longer).
const TX_SPIN_SLACK: Duration = Duration::from_micros(50);
const TX_SPIN_MAX: Duration = Duration::from_micros(400);

/// Ask the OS to wake the calling thread on time: the stream's threads, and a
/// caller that writes commands at the stream rate (send-on-write sends from its
/// thread). Returns whether the OS granted it.
///
/// - **macOS**: the user-interactive QoS class. At the default class macOS
///   coalesces timers, and a sleeping sender woke 10-18 ms late, up to 50 ms
///   (tiro_v2, 2026-11-28, the robot's own side never pausing past 1.4 ms).
/// - **Linux**: the real-time `SCHED_FIFO` policy at [`RT_PRIORITY`], which a
///   process gets with `CAP_SYS_NICE` or an `rtprio` limit
///   (`/etc/security/limits.conf`); without either the thread stays as it was
///   and this returns `false`.
/// - Elsewhere: nothing, `false`.
pub fn prefer_punctual_thread() -> bool {
    #[cfg(target_os = "macos")]
    {
        unsafe extern "C" {
            fn pthread_set_qos_class_self_np(qos_class: u32, relative_priority: i32) -> i32;
        }
        /// `QOS_CLASS_USER_INTERACTIVE` from `<sys/qos.h>`.
        const QOS_CLASS_USER_INTERACTIVE: u32 = 0x21;
        // SAFETY: plain libc call on the current thread; it only changes its scheduling class.
        unsafe { pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0) == 0 }
    }
    #[cfg(target_os = "linux")]
    {
        #[repr(C)]
        struct SchedParam {
            sched_priority: i32,
        }
        unsafe extern "C" {
            fn pthread_self() -> usize;
            fn pthread_setschedparam(thread: usize, policy: i32, param: *const SchedParam) -> i32;
        }
        /// `SCHED_FIFO` from `<sched.h>`.
        const SCHED_FIFO: i32 = 1;
        let param = SchedParam { sched_priority: RT_PRIORITY };
        // SAFETY: plain libc calls on the current thread; they only change its scheduling.
        unsafe { pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0 }
    }
    #[cfg(not(any(target_os = "macos", target_os = "linux")))]
    {
        false
    }
}

/// Like [`prefer_punctual_thread`], for a thread that runs every `period` (a
/// stream, a control loop writing commands): on macOS a time-constraint
/// (real-time) thread, what audio threads are — the kernel wakes it within
/// microseconds of its deadline, where the QoS class alone left wake-ups late by
/// up to 7 ms on a laptop on battery. It needs no rights. Elsewhere as
/// [`prefer_punctual_thread`].
///
/// The thread is to use at most [`PERIODIC_COMPUTATION`] of each period (the
/// sender's spin included); one that keeps using more is put back among the
/// ordinary threads by macOS.
pub fn prefer_periodic_thread(period: Duration) -> bool {
    #[cfg(target_os = "macos")]
    {
        #[repr(C)]
        struct MachTimebaseInfo {
            numer: u32,
            denom: u32,
        }
        #[repr(C)]
        struct TimeConstraintPolicy {
            period: u32,
            computation: u32,
            constraint: u32,
            preemptible: i32,
        }
        unsafe extern "C" {
            fn mach_timebase_info(info: *mut MachTimebaseInfo) -> i32;
            fn pthread_self() -> usize;
            fn pthread_mach_thread_np(thread: usize) -> u32;
            fn thread_policy_set(thread: u32, flavor: u32, policy: *const TimeConstraintPolicy, count: u32) -> i32;
        }
        /// `THREAD_TIME_CONSTRAINT_POLICY` and its count (in `integer_t`s) from `<mach/thread_policy.h>`.
        const THREAD_TIME_CONSTRAINT_POLICY: u32 = 2;
        const THREAD_TIME_CONSTRAINT_POLICY_COUNT: u32 = 4;
        let mut tb = MachTimebaseInfo { numer: 0, denom: 0 };
        // SAFETY: fills the struct; no other effect.
        if unsafe { mach_timebase_info(&mut tb) } != 0 || tb.numer == 0 {
            return prefer_punctual_thread();
        }
        // Mach absolute time units from nanoseconds.
        let abs = |d: Duration| (d.as_nanos() as u64 * u64::from(tb.denom) / u64::from(tb.numer)).min(u64::from(u32::MAX)) as u32;
        let constraint = period.min(PERIODIC_CONSTRAINT);
        let policy = TimeConstraintPolicy {
            period: abs(period),
            computation: abs(PERIODIC_COMPUTATION.min(constraint)),
            constraint: abs(constraint),
            preemptible: 1,
        };
        // SAFETY: sets the scheduling policy of the current thread from a filled struct.
        let ok = unsafe {
            thread_policy_set(pthread_mach_thread_np(pthread_self()), THREAD_TIME_CONSTRAINT_POLICY, &policy, THREAD_TIME_CONSTRAINT_POLICY_COUNT)
        } == 0;
        ok || prefer_punctual_thread()
    }
    #[cfg(not(target_os = "macos"))]
    {
        let _ = period;
        prefer_punctual_thread()
    }
}

/// What a [`prefer_periodic_thread`] thread may use of each period, and by when
/// in the period it must have had it.
pub const PERIODIC_COMPUTATION: Duration = Duration::from_micros(500);
pub const PERIODIC_CONSTRAINT: Duration = Duration::from_millis(1);

/// The `SCHED_FIFO` priority [`prefer_punctual_thread`] asks for on Linux: above
/// ordinary real-time work, below the kernel's own threaded interrupts (50) is not
/// the aim — the stream must not wait for a busy NIC interrupt thread either, so
/// it sits just above them.
pub const RT_PRIORITY: i32 = 60;


/// TX: the watchdog feed — a COMMAND every stream period, forever. Re-paces
/// itself when `configure` changes the rate.
///
/// The send is gated at 3/4 period so a send-on-write that already covered this
/// period is not doubled — but 3/4 is comfortably below one period, and the spin
/// below means a tick is never early (its gap since the last send is ≥ one
/// period), so in heartbeat-only mode EVERY tick fires. That distinction is the
/// whole fix for the halving bug of 2026-07-17: a gate at ≈ one period skips
/// whenever a tick lands a hair early, HALVING the rate; a gate well under one
/// period never does. When writes stall, the next tick's gap grows past 3/4
/// period and the heartbeat resumes within ~1.75 periods worst case (one skip,
/// then a guaranteed fire) — inside the ≥2-period watchdog, so the feed holds.
fn tx_loop(sh: &Shared) {
    prefer_punctual_thread();
    let mut periodic: Option<Duration> = None;
    let mut spin = TX_SPIN;
    let mut late_max = Duration::ZERO;
    let mut next = Instant::now();
    while sh.running.load(Ordering::Relaxed) {
        let period = Duration::from_micros(u64::from(sh.period_us.load(Ordering::Relaxed)));
        if periodic != Some(period) {
            // Tell the scheduler the rhythm (macOS: a time-constraint thread). Again
            // whenever `configure` changes the rate.
            prefer_periodic_thread(period);
            periodic = Some(period);
        }
        maybe_send(sh, period * 3 / 4);
        next += period;
        let now = Instant::now();
        if next <= now {
            next = now + period; // fell behind (laptop sleep etc.) — re-sync
            continue;
        }
        let wait = next - now;
        if wait > spin {
            let wake = next - spin;
            std::thread::sleep(wait - spin);
            // How late the OS woke us, a slowly forgetting maximum: the spin
            // covers it, so a late wake-up still sends on time.
            let late = Instant::now().saturating_duration_since(wake);
            late_max = late.max(late_max.mul_f32(0.995));
            spin = (late_max + TX_SPIN_SLACK).clamp(TX_SPIN, TX_SPIN_MAX);
        }
        while Instant::now() < next {
            core::hint::spin_loop();
        }
    }
}

/// RX: drain datagrams into the state slots; every decision is ClientCore's.
fn rx_loop(sh: &Shared) {
    prefer_punctual_thread();
    let mut buf = [0u8; 2048];
    while sh.running.load(Ordering::Relaxed) {
        let n = match sh.sock.recv(&mut buf) {
            Ok(n) => n,
            Err(e)
                if e.kind() == io::ErrorKind::WouldBlock || e.kind() == io::ErrorKind::TimedOut =>
            {
                continue
            }
            Err(_) => continue,
        };
        let Some(msg) = wire::parse_robot(&buf[..n]) else {
            // The one robot datagram that carries borrowed bytes, so it is parsed on its own.
            if let Some((m, data)) = wire::parse_urdf_chunk(&buf[..n]) {
                sh.m.lock().unwrap().urdf_chunk = Some((m, data.to_vec()));
                sh.cv.notify_all();
            } else if let Some((m, data)) = wire::parse_calibration_chunk(&buf[..n]) {
                sh.m.lock().unwrap().calibration_chunk = Some((m, data.to_vec()));
                sh.cv.notify_all();
            }
            continue;
        };
        let mut st = sh.m.lock().unwrap();
        match msg {
            RobotMsg::Telemetry(t) => {
                if let Some(evt) = st.core.on_telemetry(&t) {
                    if st.events.len() >= 128 {
                        st.events.pop_front();
                    }
                    st.events.push_back(evt);
                    let i = st.evt_counter;
                    if st.recent.len() >= 32 {
                        st.recent.pop_front();
                    }
                    st.recent.push_back((i, evt));
                    st.evt_counter += 1;
                }
                // Turn the seq echo into a round trip: the robot reports the last
                // COMMAND it accepted, and we know when we sent that one.
                let slot = st.send_log[t.last_cmd_seq as usize % SEND_LOG];
                if slot.0 == t.last_cmd_seq {
                    st.rtt = Some(slot.1.elapsed());
                }
                st.telem = Some(t);
                st.telem_at = Some(Instant::now());
            }
            RobotMsg::Info(i) => st.info = Some(i),
            RobotMsg::ConfigAck(a) => st.ack = Some(a),
            RobotMsg::ServiceAck(a) => st.service = Some(a),
            RobotMsg::FirmwareAck(a) => st.firmware = Some(a),
        }
        sh.cv.notify_all();
        drop(st);
    }
}

