//! The sticky session config: what SESSION_CONFIG may set, its validity ranges
//! and the partial-update merge. Robot-side state, but part of the contract —
//! every robot validates the same way. (What the derates then DO to the gains is
//! the robot's business: `ruvion_robotics::protocol::gains`.)

/// SESSION_CONFIG validity ranges (doc §3): only ever TIGHTER than the URDF.
pub const GAIN_DERATE_MIN: f32 = 0.1;
pub const VEL_DERATE_MIN: f32 = 0.2;

/// The session's live tunables — derate envelope, stream timing, gravity mode and the
/// arms in use.
///
/// STICKY robot state, NOT tied to any connection: a SESSION_CONFIG applies it
/// while IDLE and it is held (across bus reconnects, across host comings-and-
/// goings) until changed or the robot reboots. A reboot restores
/// [`DEFAULT`](Self::DEFAULT) — so `gravity_comp` re-arms ON every power cycle
/// and a pure-torque session never silently outlives the one that asked for it.
/// Range-validated by [`merge`](Self::merge); the derates then feed
/// `apply_session` (ruvion-robotics), the divider/cycles the stream + motion watchdog.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SessionConfig {
    pub gain_derate: f32,
    pub vel_derate: f32,
    /// 2 kHz ticks per message (the divider); rate = 2000/divider Hz.
    pub stream_divider: u16,
    pub gravity_comp: bool,
    /// The arms in use (`wire::ARMS_*`): the others are not energised and stop nothing.
    pub arms: u8,
}


impl SessionConfig {
    /// Boot defaults: full envelope, 250 Hz, gravity comp ON (pure torque mode is
    /// always an explicit opt-in).
    pub const DEFAULT: Self = Self {
        gain_derate: 1.0,
        vel_derate: 1.0,
        stream_divider: 8,
        gravity_comp: true,
        arms: crate::wire::ARMS_BOTH,
    };

    /// Merge a SESSION_CONFIG request onto this config, validating ranges.
    ///
    /// **A PARTIAL UPDATE: `0` keeps the current value, for EVERY field** (derates,
    /// divider, cycles; `gravity_comp` uses its own keep tri-state). Naming one
    /// field can therefore never silently move another — which matters because this
    /// config is sticky and long-lived. `0` is unambiguous: it is outside every
    /// valid range, so it was never a settable value.
    ///
    /// Returns `None` if a NAMED value is out of range (→ CONFIG_OUT_OF_RANGE):
    /// gain_derate ∈ [0.1, 1], vel_derate ∈ [0.2, 1], divider ∈ [2, 200]
    /// (1000..10 Hz), cycles ∈ [2, 5]. Non-finite is never `0`, so it survives to
    /// the range check and is rejected there.
    ///
    /// `cycles` is deliberately RATE-RELATIVE ("N missed messages"), not an
    /// absolute millisecond figure: a faster stream should also notice loss
    /// faster. Do not widen it to buy a slack watchdog at a high rate — the fix
    /// for a host that cannot feed its own rate is a punctual host, not a robot
    /// that waits longer.
    ///
    /// The full divider range IS usable, but only since the W5500 SPI runs at
    /// 50 MHz. Round-trip (COMMAND on the wire → the TELEMETRY echoing it back),
    /// measured 2026-07-17 against `host_link_idle`:
    ///
    /// ```text
    ///                 SPI 12.5 MHz      SPI 50 MHz
    /// div  rate       RTT p50           RTT p50   watchdog reserve
    ///   8  250 Hz     2.66 ms           2.52 ms    4.4x
    ///   5  400 Hz     2.20 ms           1.86 ms    4.2x
    ///   4  500 Hz     1.80 ms           1.47 ms    4.0x
    ///   3  667 Hz     2.68 ms           1.47 ms    3.8x
    ///   2 1000 Hz     4.59 ms  <- worst 1.07 ms    3.3x  <- best
    /// ```
    ///
    /// At 12.5 MHz the curve had a MINIMUM at 500 Hz and got worse above it (the
    /// link saturated), which nearly got 1 kHz banned from the protocol. The
    /// saturation WAS the SPI clock: at 50 MHz the curve is monotone and 1 kHz is
    /// simply the best. Lesson: do not cap a rate against a bottleneck you have
    /// not exhausted — fix the bottleneck.
    pub fn merge(&self, msg: &crate::wire::SessionConfigMsg) -> Option<Self> {
        let gain_derate = if msg.gain_derate == 0.0 { self.gain_derate } else { msg.gain_derate };
        let vel_derate = if msg.vel_derate == 0.0 { self.vel_derate } else { msg.vel_derate };
        let stream_divider = if msg.stream_divider == 0 { self.stream_divider } else { msg.stream_divider };
        let gravity_comp = match msg.gravity_comp {
            crate::wire::GRAV_COMP_ON => true,
            crate::wire::GRAV_COMP_OFF => false,
            _ => self.gravity_comp,
        };
        let arms = if msg.arms == 0 { self.arms } else { msg.arms };
        if arms & !crate::wire::ARMS_BOTH != 0 {
            return None;
        }
        if !(gain_derate.is_finite() && vel_derate.is_finite())
            || !(GAIN_DERATE_MIN..=1.0).contains(&gain_derate)
            || !(VEL_DERATE_MIN..=1.0).contains(&vel_derate)
            || !(2..=200).contains(&stream_divider)
        {
            return None;
        }
        Some(Self { gain_derate, vel_derate, stream_divider, gravity_comp, arms })
    }
}

