//! Motor current monitoring: what a clamp-on current transformer around
//! each motor's common wire says about the leaf.
//!
//! The firmware samples each clamp with the ADC and feeds [`RmsWindow`]; at
//! the end of every window it hands the RMS current in mA to
//! [`Controls::current_sample`](crate::Controls::current_sample). The gate
//! itself ([`Gate`](crate::Gate)) decides what a rise in current means:
//!
//! - near the end of the travel the leaf has hit its end stop: it is
//!   stopped right there, and its time-based position is corrected to the
//!   exact end (so drift never accumulates);
//! - anywhere else it is an obstacle: both leaves stop, then back off
//!   briefly.
//!
//! A rise is measured against the leaf's own running current, learned while
//! it moves (and remembered between movements), so a stiff hinge in winter
//! doesn't need a new threshold. The inrush current of every start is
//! ignored for [`CurrentLimits::inrush_blanking`].

use embassy_time::{Duration, Instant};

use crate::motor::Direction;

/// Accumulates ADC samples (mV) of one clamp and gives the RMS of their AC
/// part: the clamp's DC bias (nominally half the ADC range) is removed by
/// subtracting the window's own mean, so neither its exact value nor its
/// drift with temperature matters.
///
/// Choose the window as a whole number of mains periods (e.g. 100 ms = 5 x
/// 20 ms) and sample often enough for many samples per period (e.g. 1 kHz);
/// the phase of the samples does not matter.
#[derive(Clone, Copy, Debug, Default)]
pub struct RmsWindow {
    count: u32,
    sum: u64,
    sum_sq: u64,
}

impl RmsWindow {
    pub const fn new() -> Self {
        RmsWindow {
            count: 0,
            sum: 0,
            sum_sq: 0,
        }
    }

    pub fn add(&mut self, mv: u16) {
        let mv = mv as u64;
        self.count += 1;
        self.sum += mv;
        self.sum_sq += mv * mv;
    }

    pub fn len(&self) -> u32 {
        self.count
    }

    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// The RMS of the AC component in mV, and starts a new window. `None`
    /// for an empty window.
    pub fn take_rms_mv(&mut self) -> Option<u16> {
        let window = core::mem::take(self);
        if window.count == 0 {
            return None;
        }
        let n = window.count as u64;
        // Variance = E[x^2] - E[x]^2, computed as (n*sum_sq - sum^2) / n^2
        // to stay exact in integers.
        let variance_n2 = (n * window.sum_sq).saturating_sub(window.sum * window.sum);
        Some((isqrt(variance_n2) / n).min(u16::MAX as u64) as u16)
    }
}

fn isqrt(n: u64) -> u64 {
    if n < 2 {
        return n;
    }
    // Newton's method from an overestimate; converges in a few steps.
    let mut x = 1u64 << (64 - n.leading_zeros()).div_ceil(2);
    loop {
        let y = (x + n / x) / 2;
        if y >= x {
            return x;
        }
        x = y;
    }
}

/// Installation-specific current monitoring settings (see the firmware's
/// `physical::gate_config`).
#[derive(Clone, Copy, Debug)]
pub struct CurrentLimits {
    /// Clamp sensitivity: mA of motor current per volt (RMS) of clamp
    /// output. SCT-013-005 (5 A / 1 V): 5000.
    pub ma_per_volt: u32,
    /// After a motor starts, its current is ignored this long: an AC motor
    /// draws a multiple of its running current while it starts up.
    pub inrush_blanking: Duration,
    /// A leaf trips when its current stays above this percentage of its
    /// learned running current ...
    pub rise_percent: u16,
    /// ... but never below this current (noise, a very light leaf) ...
    pub min_trip_ma: u16,
    /// ... and always above this one, learned running current or not.
    pub max_ma: u16,
    /// How long the current has to stay above the threshold to trip.
    pub hold: Duration,
    /// The time one RMS sample covers (the firmware's window). A trip lags
    /// the stall by `hold` plus about this - which learning a travel time
    /// allows for.
    pub rms_window: Duration,
    /// A trip within this last part of the travel (in percent of the full
    /// travel, by the time-based estimate) is the end stop; anywhere before
    /// it, an obstacle. Once the leaf's real travel time for the direction
    /// is learned, the estimate is good and this can be narrow ...
    pub end_zone_percent: u8,
    /// ... before that, the configured time may be off: this wider zone
    /// keeps a leaf faster than configured from taking its own end stop for
    /// an obstacle.
    pub uncalibrated_end_zone_percent: u8,
    /// Every run that doesn't end at a current-confirmed end stop (a stop
    /// command, a light barrier, an obstacle) leaves the estimate a little
    /// less certain; the end zone widens by that much, up to this limit -
    /// beyond it, a trip is still taken for an obstacle.
    pub max_end_zone_percent: u8,
    /// A leaf whose run time is up without its end stop showing in the
    /// current (slower than its travel time) keeps looking for it this much
    /// longer (percent of the travel time, plus however far its estimate
    /// may have drifted) - only while its clamp shows the
    /// motor running, so without a working clamp it stops on time as before.
    pub end_search_percent: u8,
    /// After an obstacle, each leaf backs off for at most this long.
    pub obstacle_reverse: Duration,
    /// Self-check: a clamp reading more than this while its motor is off is
    /// not trusted (no bias circuit, a floating ADC pin, a broken clamp).
    pub idle_max_ma: u16,
    /// ... once it did so for this long; the leaf then runs on time alone.
    pub idle_fault_after: Duration,
}

impl CurrentLimits {
    /// Motor current for a clamp output of `rms_mv`.
    pub fn ma(&self, rms_mv: u16) -> u16 {
        (rms_mv as u64 * self.ma_per_volt as u64 / 1000).min(u16::MAX as u64) as u16
    }
}

/// Samples needed before a learned running current is trusted.
const LEARN_SAMPLES: u16 = 5;
/// Once learned, the running current follows each accepted sample by 1/32
/// of the difference (in 1/16 mA, for precision at small currents): a time
/// constant of about 3 s at 10 samples/s - slow enough that a stall (a
/// jump within a few hundred ms) stands out, fast enough to follow a leaf
/// that gets harder to move along its travel.
const EMA_SHIFT: u32 = 5;
const FIXED: u32 = 16;

/// One leaf's current watch: blanking, learned running current, hold time.
pub(crate) struct LeafGuard {
    /// Running current per direction (index: [`dir_index`]) learned during
    /// earlier movements, in 1/16 mA. Survives between movements, not a
    /// reboot.
    learned: [Option<u32>; 2],
    run: Option<Run>,
    /// The latest sample's sequence number already looked at.
    seen_seq: u32,
    /// When the last sample arrived during a run.
    last_sample: Option<Instant>,
}

struct Run {
    direction: Direction,
    started: Instant,
    /// Running current so far, in 1/16 mA.
    baseline: Option<u32>,
    /// Started without a learned value: the first samples are averaged
    /// plainly, and only the absolute limit applies until there are enough.
    learning: bool,
    accepted: u16,
    over_since: Option<Instant>,
}

fn dir_index(direction: Direction) -> usize {
    match direction {
        Direction::Opening => 0,
        Direction::Closing => 1,
    }
}

impl LeafGuard {
    pub(crate) const fn new() -> Self {
        LeafGuard {
            learned: [None, None],
            run: None,
            seen_seq: 0,
            last_sample: None,
        }
    }

    pub(crate) fn start(&mut self, direction: Direction, now: Instant) {
        let learned = self.learned[dir_index(direction)];
        self.run = Some(Run {
            direction,
            started: now,
            baseline: learned,
            learning: learned.is_none(),
            accepted: 0,
            over_since: None,
        });
    }

    /// The motor stopped: keep what the run learned, if it learned enough.
    pub(crate) fn stop(&mut self) {
        if let Some(run) = self.run.take()
            && run.accepted >= LEARN_SAMPLES
            && let Some(baseline) = run.baseline
        {
            self.learned[dir_index(run.direction)] = Some(baseline);
        }
    }

    /// Whether `seq` is a sample this guard hasn't looked at yet (and marks
    /// it seen).
    pub(crate) fn is_new(&mut self, seq: u32) -> bool {
        let new = seq != self.seen_seq;
        self.seen_seq = seq;
        new
    }

    /// Feeds one RMS sample of the running motor; true once it tripped.
    pub(crate) fn sample(&mut self, limits: &CurrentLimits, ma: u16, now: Instant) -> bool {
        let Some(run) = self.run.as_mut() else {
            return false;
        };
        self.last_sample = Some(now);
        if now - run.started < limits.inrush_blanking {
            return false;
        }

        let learned = !run.learning || run.accepted >= LEARN_SAMPLES;
        let threshold = match run.baseline {
            Some(baseline) if learned => {
                (baseline * limits.rise_percent as u32 / 100 / FIXED).max(limits.min_trip_ma as u32)
            }
            // Still learning: only the absolute limit applies.
            _ => limits.max_ma as u32,
        };

        if ma as u32 >= threshold || ma >= limits.max_ma {
            let since = *run.over_since.get_or_insert(now);
            return now - since >= limits.hold;
        }
        run.over_since = None;

        let fixed = ma as u32 * FIXED;
        run.baseline = Some(match run.baseline {
            None => fixed,
            // Plain running average of the first samples ...
            Some(baseline) if !learned => {
                let n = run.accepted as u32;
                (baseline * n + fixed) / (n + 1)
            }
            // ... then an exponential average.
            Some(baseline) => {
                let delta = fixed as i64 - baseline as i64;
                (baseline as i64 + (delta >> EMA_SHIFT)).max(0) as u32
            }
        });
        run.accepted = run.accepted.saturating_add(1);
        false
    }

    /// Whether the clamp is watching the running motor right now: samples
    /// keep arriving, *and* they show the motor drawing current. A pin
    /// without a clamp reads flat - samples, but nothing to go by.
    pub(crate) fn monitored(&self, limits: &CurrentLimits, now: Instant) -> bool {
        let arriving = self
            .last_sample
            .is_some_and(|at| now - at <= Duration::from_millis(500));
        let sees_motor = self
            .run
            .as_ref()
            .and_then(|run| run.baseline)
            .is_some_and(|baseline| baseline / FIXED > limits.idle_max_ma as u32);
        arriving && sees_motor
    }

    /// The running current learned for `direction`, in mA.
    #[cfg(test)]
    pub(crate) fn learned_ma(&self, direction: Direction) -> Option<u32> {
        self.learned[dir_index(direction)].map(|fixed| fixed / FIXED)
    }
}

/// Self-check of one clamp, run by the firmware on every sample: a clamp
/// that reads current while its motor is off can't be trusted to see an
/// end stop or an obstacle either. Latches until reboot.
#[derive(Clone, Copy, Debug, Default)]
pub struct SensorCheck {
    idle_high_since: Option<Instant>,
    faulty: bool,
}

impl SensorCheck {
    pub const fn new() -> Self {
        SensorCheck {
            idle_high_since: None,
            faulty: false,
        }
    }

    /// Looks at one sample; false once the clamp is considered faulty.
    /// `energized`: whether this leaf's motor is running right now.
    pub fn sample(
        &mut self,
        limits: &CurrentLimits,
        energized: bool,
        ma: u16,
        now: Instant,
    ) -> bool {
        if self.faulty {
            return false;
        }
        if energized || ma <= limits.idle_max_ma {
            self.idle_high_since = None;
            return true;
        }
        let since = *self.idle_high_since.get_or_insert(now);
        if now - since >= limits.idle_fault_after {
            self.faulty = true;
        }
        !self.faulty
    }

    pub fn is_faulty(&self) -> bool {
        self.faulty
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMITS: CurrentLimits = CurrentLimits {
        ma_per_volt: 5000,
        inrush_blanking: Duration::from_millis(1500),
        rise_percent: 140,
        min_trip_ma: 400,
        max_ma: 4000,
        hold: Duration::from_millis(400),
        rms_window: Duration::from_millis(100),
        end_zone_percent: 20,
        uncalibrated_end_zone_percent: 40,
        max_end_zone_percent: 60,
        end_search_percent: 25,
        obstacle_reverse: Duration::from_secs(2),
        idle_max_ma: 150,
        idle_fault_after: Duration::from_secs(2),
    };

    fn at(ms: u64) -> Instant {
        Instant::from_millis(ms)
    }

    /// A 50 Hz sine of `amplitude_mv` around `bias_mv`, sampled at 1 kHz
    /// starting at `phase` (in samples), for `samples` samples.
    fn sine(window: &mut RmsWindow, bias_mv: f64, amplitude_mv: f64, phase: usize, samples: usize) {
        sine_at(
            window,
            1000.0,
            bias_mv,
            amplitude_mv,
            phase as f64 / 1000.0,
            samples,
        );
    }

    fn sine_at(
        window: &mut RmsWindow,
        rate_hz: f64,
        bias_mv: f64,
        amplitude_mv: f64,
        start_s: f64,
        samples: usize,
    ) {
        for i in 0..samples {
            let t = start_s + i as f64 / rate_hz;
            let mv = bias_mv + amplitude_mv * (2.0 * core::f64::consts::PI * 50.0 * t).sin();
            window.add(mv.round() as u16);
        }
    }

    #[test]
    fn rms_of_a_sine_ignores_bias_and_phase() {
        for (bias, phase) in [(1650.0, 0), (1500.0, 7), (1800.0, 13)] {
            let mut w = RmsWindow::new();
            sine(&mut w, bias, 1000.0, phase, 100);
            // 1000 mV peak = 707 mV RMS, give or take rounding of the samples.
            let rms = w.take_rms_mv().unwrap();
            assert!(
                (705..=709).contains(&rms),
                "bias {bias} phase {phase}: {rms}"
            );
            assert!(w.is_empty(), "take starts a new window");
        }
    }

    #[test]
    fn rms_at_the_firmwares_500_hz_is_exact_for_any_phase() {
        // 50 samples at 500 Hz = 100 ms: 10 evenly spaced phases per period.
        for start_us in [0.0, 123.0, 777.0, 1999.0] {
            let mut w = RmsWindow::new();
            sine_at(&mut w, 500.0, 1650.0, 1000.0, start_us / 1e6, 50);
            let rms = w.take_rms_mv().unwrap();
            assert!((705..=709).contains(&rms), "start {start_us} us: {rms}");
        }
    }

    #[test]
    fn rms_of_a_flat_line_is_zero() {
        let mut w = RmsWindow::new();
        for _ in 0..100 {
            w.add(1650);
        }
        assert_eq!(w.take_rms_mv(), Some(0));
        assert_eq!(w.take_rms_mv(), None);
    }

    #[test]
    fn integer_sqrt() {
        for n in [0u64, 1, 2, 3, 4, 15, 16, 17, 1 << 40, u64::MAX] {
            let r = isqrt(n);
            assert!(
                r * r <= n && (r + 1).checked_mul(r + 1).is_none_or(|sq| sq > n),
                "{n}: {r}"
            );
        }
    }

    #[test]
    fn clamp_output_converts_to_motor_current() {
        assert_eq!(LIMITS.ma(200), 1000); // 0.2 V of a 5 A / 1 V clamp
        assert_eq!(LIMITS.ma(1000), 5000);
    }

    /// Feeds `ma` every 100 ms from `from` to `to` (exclusive); returns the
    /// time of the trip, if any.
    fn feed(g: &mut LeafGuard, ma: u16, from: u64, to: u64) -> Option<u64> {
        (from..to)
            .step_by(100)
            .find(|&t| g.sample(&LIMITS, ma, at(t)))
    }

    #[test]
    fn inrush_is_ignored() {
        let mut g = LeafGuard::new();
        g.start(Direction::Opening, at(0));
        assert_eq!(feed(&mut g, 6000, 0, 1500), None);
    }

    #[test]
    fn trips_on_a_sustained_rise_over_the_learned_current() {
        let mut g = LeafGuard::new();
        g.start(Direction::Opening, at(0));
        assert_eq!(feed(&mut g, 1000, 1500, 5000), None);
        // 1.5 A from 5 s on is over 140 % of 1 A: trips after the 400 ms hold.
        assert_eq!(feed(&mut g, 1500, 5000, 7000), Some(5400));
    }

    #[test]
    fn a_moderate_rise_below_the_threshold_keeps_running() {
        let mut g = LeafGuard::new();
        g.start(Direction::Opening, at(0));
        assert_eq!(feed(&mut g, 1000, 1500, 5000), None);
        assert_eq!(feed(&mut g, 1300, 5000, 15_000), None);
    }

    #[test]
    fn a_short_spike_does_not_trip() {
        let mut g = LeafGuard::new();
        g.start(Direction::Closing, at(0));
        assert_eq!(feed(&mut g, 1000, 1500, 5000), None);
        assert_eq!(feed(&mut g, 2000, 5000, 5300), None); // 300 ms < hold
        assert_eq!(feed(&mut g, 1000, 5300, 8000), None);
    }

    #[test]
    fn absolute_limit_trips_while_still_learning() {
        let mut g = LeafGuard::new();
        g.start(Direction::Opening, at(0));
        // Stalled from the first sample after the inrush: nothing learned,
        // but 4 A is too much in any case.
        assert_eq!(feed(&mut g, 4500, 1500, 5000), Some(1900));
    }

    #[test]
    fn learned_current_carries_over_to_a_short_run() {
        let mut g = LeafGuard::new();
        g.start(Direction::Opening, at(0));
        assert_eq!(feed(&mut g, 1000, 1500, 10_000), None);
        g.stop();
        assert_eq!(g.learned_ma(Direction::Opening), Some(1000));
        assert_eq!(g.learned_ma(Direction::Closing), None);

        // A short run that hits the end stop right after the inrush trips
        // against what the previous run learned.
        g.start(Direction::Opening, at(20_000));
        assert_eq!(feed(&mut g, 1600, 21_500, 25_000), Some(21_900));
    }

    #[test]
    fn a_run_too_short_to_learn_keeps_the_old_value() {
        let mut g = LeafGuard::new();
        g.start(Direction::Opening, at(0));
        feed(&mut g, 1000, 1500, 10_000);
        g.stop();
        g.start(Direction::Opening, at(20_000));
        feed(&mut g, 700, 21_500, 21_800); // 3 samples
        g.stop();
        assert_eq!(g.learned_ma(Direction::Opening), Some(1000));
    }

    #[test]
    fn running_current_follows_a_slow_change() {
        let mut g = LeafGuard::new();
        g.start(Direction::Opening, at(0));
        // A leaf getting gradually harder to move (wind, a stiff hinge)
        // raises the baseline with it instead of tripping.
        let mut t = 1500;
        for ma in (1000..1600).step_by(5) {
            assert!(!g.sample(&LIMITS, ma, at(t)), "tripped at {ma} mA");
            t += 100;
        }
    }

    #[test]
    fn noise_floor_never_trips() {
        let mut g = LeafGuard::new();
        g.start(Direction::Opening, at(0));
        feed(&mut g, 50, 1500, 5000);
        // 300 mA is 6x the learned 50 mA, but below min_trip_ma.
        assert_eq!(feed(&mut g, 300, 5000, 9000), None);
    }

    #[test]
    fn sensor_check_flags_a_clamp_reading_current_with_the_motor_off() {
        let mut c = SensorCheck::new();
        assert!(
            c.sample(&LIMITS, true, 3000, at(0)),
            "a running motor draws current"
        );
        assert!(c.sample(&LIMITS, false, 100, at(100)));
        assert!(c.sample(&LIMITS, false, 900, at(200)));
        assert!(c.sample(&LIMITS, false, 900, at(2100)));
        assert!(!c.sample(&LIMITS, false, 900, at(2200)));
        assert!(c.is_faulty());
        assert!(!c.sample(&LIMITS, false, 0, at(3000)), "latched");
    }

    #[test]
    fn sensor_check_forgives_a_short_glitch() {
        let mut c = SensorCheck::new();
        assert!(c.sample(&LIMITS, false, 900, at(0)));
        assert!(c.sample(&LIMITS, false, 0, at(1000)));
        assert!(c.sample(&LIMITS, false, 900, at(1100)));
        assert!(c.sample(&LIMITS, false, 900, at(3000)));
        assert!(!c.is_faulty());
    }
}
