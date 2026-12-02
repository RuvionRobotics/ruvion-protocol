//! The host's clock as the robot sees it, from command stamps
//! ([`ArmCommand::stamp_us`](crate::wire::ArmCommand::stamp_us)).
//!
//! Every stamped command tells the robot one thing exactly: at its arrival
//! the host clock read the stamp plus the time it spent on the way. That time
//! is never less than the link's fastest delivery, and jitter only ever adds
//! to it. So the smallest difference *arrival − stamp* over a recent window
//! is the offset between the clocks plus that fastest delivery — however
//! jittery the link is — and the robot reads the host clock as its own time
//! minus it. The window (1 s) lets it follow the clocks drifting apart; the
//! offset is slewed toward the window's minimum, not stepped, so the host time
//! it reads moves smoothly. A host clock that jumps (a new connection) starts
//! it over.
//!
//! No `std`, fixed memory: the window is kept as the minima of 20 blocks.
//! Times on the robot are its own monotonic clock in µs; an arrival's best at
//! its receipt, not at the control tick that picks it up.

/// The window's blocks; with [`BLOCK_US`] the window is 1 s.
const BLOCKS: usize = 20;
/// One block of the window [µs].
const BLOCK_US: u64 = 50_000;
/// How fast the offset follows the window's minimum [s per s].
const SLEW: f64 = 0.02;
/// An offset this far [µs] from the window's minimum is taken at once
/// (start-up, a host clock that jumped).
const RELOCK_US: f64 = 5_000.0;
/// A stamp this far [µs] past the newest one, or this far back
/// ([`BACK_US`]), starts the clock over: the host's monotonic clock jumped,
/// a new host. (Commands overtaking each other are a few ms apart.)
const JUMP_US: i64 = 10_000_000;
const BACK_US: i64 = 1_000_000;

/// The host clock estimator (see the [module docs](self)).
#[derive(Clone, Copy, Debug)]
pub struct HostClock {
    /// When the offset was last moved [µs, robot clock].
    last_tick: Option<u64>,
    /// The newest stamp, unwrapped [µs].
    newest: Option<i64>,
    /// Per block the least (arrival − stamp) [µs]; `i64::MAX`: none.
    blocks: [i64; BLOCKS],
    /// The block the ring's head is, by its index since 0 µs.
    head: u64,
    offset: Option<f64>,
}

impl Default for HostClock {
    fn default() -> Self {
        Self::new()
    }
}

impl HostClock {
    pub const fn new() -> Self {
        Self { last_tick: None, newest: None, blocks: [i64::MAX; BLOCKS], head: 0, offset: None }
    }

    /// Forget everything (a new host).
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// `stamp` unwrapped near the newest stamp [µs].
    fn unwrap(&self, stamp: u32) -> i64 {
        match self.newest {
            Some(n) => n + i64::from(stamp.wrapping_sub(n as u32) as i32),
            None => i64::from(stamp),
        }
    }

    /// Move the ring to the block of `local` [µs], clearing the blocks passed.
    fn roll(&mut self, local: u64) {
        let b = local / BLOCK_US;
        if b > self.head {
            for i in 1..=(b - self.head).min(BLOCKS as u64) {
                self.blocks[((self.head + i) % BLOCKS as u64) as usize] = i64::MAX;
            }
            self.head = b;
        }
    }

    /// A command stamped `stamp` (not 0) arrived at `local` [µs, robot
    /// clock]: the stamp, unwrapped [µs] (to tell commands apart and space
    /// them).
    pub fn arrived(&mut self, stamp: u32, local: u64) -> i64 {
        let mut s = self.unwrap(stamp);
        if self.newest.is_some_and(|n| s - n > JUMP_US || n - s > BACK_US) {
            self.reset();
            s = i64::from(stamp);
        }
        self.roll(local);
        let slot = &mut self.blocks[(self.head % BLOCKS as u64) as usize];
        *slot = (*slot).min(local as i64 - s);
        if self.newest.is_none_or(|n| s > n) {
            self.newest = Some(s);
        }
        s
    }

    /// Advance to `local` [µs] (once per control tick, after the arrivals):
    /// the offset follows the window's minimum.
    pub fn tick(&mut self, local: u64) {
        self.roll(local);
        let elapsed = self.last_tick.map_or(0, |t| local.saturating_sub(t)) as f64;
        self.last_tick = Some(local);
        let least = self.blocks.iter().copied().min().unwrap_or(i64::MAX);
        if least == i64::MAX {
            return;
        }
        let least = least as f64;
        self.offset = Some(match self.offset {
            Some(o) if (least - o).abs() <= RELOCK_US => {
                let m = SLEW * elapsed;
                o + (least - o).clamp(-m, m)
            }
            _ => least,
        });
    }

    /// The host clock at `local` [µs, unwrapped], once a stamp has come.
    pub fn now_us(&self, local: u64) -> Option<f64> {
        Some(local as f64 - self.offset?)
    }

    /// How old [s] a command stamped `stamp` (unwrapped, from
    /// [`arrived`](Self::arrived)) is at `local` on the host clock: how far
    /// to carry its target on. Slightly negative for a command that came
    /// faster than the window's quickest so far.
    pub fn age(&self, stamp: i64, local: u64) -> Option<f64> {
        Some((self.now_us(local)? - stamp as f64) * 1e-6)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TICK: f64 = 0.0005;

    struct Rng(u64);
    impl Rng {
        fn u(&mut self) -> f64 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
    }

    /// Commands every 4 ms over a link of 0.3 + 0..3 ms (2 % spikes of
    /// 10 ms), clocks drifting `ppm` apart, the host clock wrapping: the host
    /// time the robot reads stays within a little more than the fastest
    /// delivery of the true one.
    fn run(ppm: f64, start_us: u32) -> f64 {
        let mut c = HostClock::new();
        let mut rng = Rng(3);
        let mut worst: f64 = 0.0;
        let (mut next_send, mut inflight) = (0.0f64, Vec::<(f64, u32)>::new());
        let local = |t: f64| (t * 1e6) as u64;
        for tick in 0..2000 * 30u64 {
            let t = tick as f64 * TICK; // robot time [s]
            let host = |t: f64| start_us as f64 + t * (1.0 + ppm * 1e-6) * 1e6; // host clock [µs]
            while next_send <= t {
                let mut delay = 0.0003 + rng.u() * 0.003;
                if rng.u() < 0.02 {
                    delay += 0.01;
                }
                inflight.push((next_send + delay, host(next_send) as u64 as u32));
                next_send += 0.004;
            }
            inflight.sort_by(|a, b| a.0.total_cmp(&b.0));
            while inflight.first().is_some_and(|&(at, _)| at <= t) {
                // Received at its arrival (the link stamps it), not at the tick.
                let (at, stamp) = inflight.remove(0);
                c.arrived(stamp, local(at));
            }
            c.tick(local(t));
            if t > 1.5 {
                let now = c.now_us(local(t)).unwrap();
                // Unwrapped by the clock; compare modulo 2^32.
                let truth = host(t);
                let err = ((now - truth).rem_euclid(4294967296.0) + 2147483648.0).rem_euclid(4294967296.0) - 2147483648.0;
                worst = worst.max(err.abs());
            }
        }
        worst
    }

    #[test]
    fn the_host_clock_is_read_within_the_fastest_delivery() {
        for (ppm, start) in [(0.0, 1_000u32), (300.0, 4_294_000_000), (-500.0, 2_000_000_000)] {
            let worst = run(ppm, start);
            // The fastest delivery is 0.3 ms; the slew may trail drift by a little.
            assert!(worst < 900.0, "{ppm} ppm from {start}: {worst} µs off");
        }
    }

    #[test]
    fn a_new_host_clock_starts_it_over() {
        let mut c = HostClock::new();
        for tick in 0..400u64 {
            if tick % 8 == 0 {
                c.arrived(5_000_000 + (tick as u32) * 500, tick * 500);
            }
            c.tick(tick * 500);
        }
        // The host restarts: its clock reads near zero again.
        for tick in 400..800u64 {
            if tick % 8 == 0 {
                c.arrived(1 + ((tick - 400) as u32) * 500, tick * 500);
            }
            c.tick(tick * 500);
        }
        let now = c.now_us(800 * 500).unwrap();
        assert!((now - 200_000.0).abs() < 1_000.0, "{now}");
    }
}
