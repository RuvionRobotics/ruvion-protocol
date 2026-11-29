//! The drive-service desk: which zero / calibration job runs, and what every
//! DRIVE_SERVICE is answered — pure logic like [`Session`](super::Session),
//! fed by the firmware, never touching the bus.
//!
//! Rules (they are the protocol's, not the firmware's):
//!
//! - **One job at a time, robot-wide.** A calibration moves its drive, and on
//!   a coupled joint (the differential wrist) the other drive is part of that
//!   motion; zeroing during it would store a moving position. A second request
//!   while one runs is refused BUSY, whatever drive it names.
//! - **Only from a quiet robot:** the session in IDLE without a latched fault.
//!   While a job runs, the session refuses OPERATE/CALIBRATE
//!   ([`REJ_SERVICE`](super::wire::REJ_SERVICE)) — pass
//!   [`ServiceDesk::busy`] as `TickStatus::service_running`.
//! - **Idempotent by token.** The request that starts a job is answered
//!   RUNNING; repeats of it (same token) are answered with the job's state and
//!   start nothing, also after it ended. A new token is a new job.
//! - **The repeats are the dead man of a moving job.** If they stop for
//!   longer than `host_silence` ticks, [`ServiceDesk::tick`] hands the job back
//!   to be aborted and it fails HOST_SILENT. A zero does not move and is not
//!   watched.
//! - **ABORT** names a drive, not a token: it stops whatever runs on that
//!   drive, from any host.

use super::wire::{
    DriveServiceMsg, ServiceOp, SVC_ABORTED, SVC_DONE, SVC_FAILED, SVC_FAIL_HOST_SILENT, SVC_NONE,
    SVC_REFUSED, SVC_REFUSE_BUSY, SVC_REFUSE_NOT_IDLE, SVC_REFUSE_NO_DRIVE, SVC_REFUSE_UNSUPPORTED,
    SVC_RUNNING,
};

/// A job the firmware has to carry out (or stop).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Job {
    pub token: u32,
    pub arm: crate::Arm,
    pub drive: u8,
    /// Zero, CalibrateEncoders or CalibrateMotor.
    pub op: ServiceOp,
}

/// Where a job stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Running { progress: u8 },
    Done,
    /// `reason` = `SVC_FAIL_*`, `drive_error` = the drive's own code.
    Failed { reason: u8, drive_error: u8 },
    Aborted,
}

/// How a job ended, as the firmware reports it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Done,
    Failed { reason: u8, drive_error: u8 },
}

/// What the desk answers; the firmware adds the drive snapshot
/// (state, error, position) to make the SERVICE_ACK.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    pub status: u8,
    pub reason: u8,
    pub progress: u8,
}

/// What the firmware has to do after a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Order {
    None,
    Start(Job),
    Abort(Job),
}

/// What the robot knows when a request arrives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Conditions {
    /// Session in IDLE and no fault latched.
    pub quiet: bool,
    /// The named drive exists on this robot and answers.
    pub drive_present: bool,
    /// The named drive can be zeroed and calibrated over its bus.
    pub offered: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ServiceDesk {
    /// The latest job (running or ended) and where it stands.
    job: Option<(Job, Phase)>,
    /// Tick of the last repeat of the running job's request.
    last_heard: u32,
    host_silence: u32,
}

impl ServiceDesk {
    /// `host_silence`: control ticks without a repeat after which a moving job
    /// is aborted. The host repeats every ~50–100 ms; 0.5 s is a fair default.
    pub const fn new(host_silence: u32) -> Self {
        Self { job: None, last_heard: 0, host_silence }
    }

    /// A job is running — the session must refuse to energise.
    pub fn busy(&self) -> bool {
        matches!(self.job, Some((_, Phase::Running { .. })))
    }

    /// The running job, if any.
    pub fn running(&self) -> Option<Job> {
        match self.job {
            Some((j, Phase::Running { .. })) => Some(j),
            _ => None,
        }
    }

    fn reply(phase: Phase) -> Reply {
        match phase {
            Phase::Running { progress } => Reply { status: SVC_RUNNING, reason: 0, progress },
            Phase::Done => Reply { status: SVC_DONE, reason: 0, progress: 100 },
            Phase::Failed { reason, .. } => Reply { status: SVC_FAILED, reason, progress: 0 },
            Phase::Aborted => Reply { status: SVC_ABORTED, reason: 0, progress: 0 },
        }
    }

    const fn refused(reason: u8) -> Reply {
        Reply { status: SVC_REFUSED, reason, progress: 0 }
    }

    const NONE: Reply = Reply { status: SVC_NONE, reason: 0, progress: 0 };

    /// A DRIVE_SERVICE arrived at tick `now`.
    pub fn on_request(&mut self, m: &DriveServiceMsg, c: Conditions, now: u32) -> (Reply, Order) {
        let same_drive = |j: &Job| j.arm == m.arm && j.drive == m.drive;
        match m.op {
            ServiceOp::Status => {
                let r = match self.job {
                    Some((j, p)) if same_drive(&j) => Self::reply(p),
                    _ => Self::NONE,
                };
                (r, Order::None)
            }
            ServiceOp::Abort => match self.job {
                Some((j, Phase::Running { .. })) if same_drive(&j) => {
                    self.job = Some((j, Phase::Aborted));
                    (Self::reply(Phase::Aborted), Order::Abort(j))
                }
                Some((j, p)) if same_drive(&j) => (Self::reply(p), Order::None),
                _ => (Self::NONE, Order::None),
            },
            op => {
                // A repeat of the request that made the latest job: its state.
                if let Some((j, p)) = self.job {
                    if j.token == m.token && same_drive(&j) && j.op == op {
                        if matches!(p, Phase::Running { .. }) {
                            self.last_heard = now;
                        }
                        return (Self::reply(p), Order::None);
                    }
                }
                if self.busy() {
                    return (Self::refused(SVC_REFUSE_BUSY), Order::None);
                }
                if !c.quiet {
                    return (Self::refused(SVC_REFUSE_NOT_IDLE), Order::None);
                }
                if !c.drive_present {
                    return (Self::refused(SVC_REFUSE_NO_DRIVE), Order::None);
                }
                if !c.offered {
                    return (Self::refused(SVC_REFUSE_UNSUPPORTED), Order::None);
                }
                let job = Job { token: m.token, arm: m.arm, drive: m.drive, op };
                let phase = Phase::Running { progress: 0 };
                self.job = Some((job, phase));
                self.last_heard = now;
                (Self::reply(phase), Order::Start(job))
            }
        }
    }

    /// Once per control tick. Returns a moving job the host has gone silent
    /// on — the firmware aborts it (restarts the drive); it is already marked
    /// FAILED / HOST_SILENT.
    pub fn tick(&mut self, now: u32) -> Option<Job> {
        let (j, Phase::Running { .. }) = self.job? else {
            return None;
        };
        if j.op.moves() && now.wrapping_sub(self.last_heard) > self.host_silence {
            self.job = Some((j, Phase::Failed { reason: SVC_FAIL_HOST_SILENT, drive_error: 0 }));
            return Some(j);
        }
        None
    }

    /// Progress of the running job [%] (ignored if none runs).
    pub fn progress(&mut self, percent: u8) {
        if let Some((j, Phase::Running { .. })) = self.job {
            self.job = Some((j, Phase::Running { progress: percent.min(99) }));
        }
    }

    /// The firmware finished the running job (ignored if none runs — e.g. it
    /// was aborted in the meantime, which stays the answer).
    pub fn finish(&mut self, outcome: Outcome) {
        if let Some((j, Phase::Running { .. })) = self.job {
            let p = match outcome {
                Outcome::Done => Phase::Done,
                Outcome::Failed { reason, drive_error } => Phase::Failed { reason, drive_error },
            };
            self.job = Some((j, p));
        }
    }

    /// The latest job and where it stands.
    pub fn latest(&self) -> Option<(Job, Phase)> {
        self.job
    }
}
