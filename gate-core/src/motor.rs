use embassy_time::{Duration, Instant};

use crate::relays::MotorRelays;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Direction {
    Opening,
    Closing,
}

impl Direction {
    pub fn opposite(self) -> Direction {
        match self {
            Direction::Opening => Direction::Closing,
            Direction::Closing => Direction::Opening,
        }
    }
}

/// Per-leaf timing, see the firmware's `physical::gate_config` for the
/// installation's values.
#[derive(Clone, Copy, Debug)]
pub struct LeafTiming {
    /// Delay between an OPEN command and this leaf starting to open.
    pub open_initial_delay: Duration,
    /// Time this leaf needs to travel from fully closed to fully open.
    pub open_duration: Duration,
    /// Delay between a CLOSE command and this leaf starting to close.
    pub close_initial_delay: Duration,
    /// Time this leaf needs to travel from fully open to fully closed.
    pub close_duration: Duration,
}

/// Which relay is currently energized, and since when - used to derive the
/// up-to-date `position` on demand instead of polling a timer continuously.
#[derive(Clone, Copy, PartialEq)]
enum State {
    Idle,
    Running {
        direction: Direction,
        since: Instant,
        /// Started at the opposite end, confirmed by the motor current:
        /// if this run ends at a confirmed end too, it was one whole
        /// travel, and its duration is the leaf's real travel time.
        from_confirmed_end: bool,
    },
}

fn dir_index(direction: Direction) -> usize {
    match direction {
        Direction::Opening => 0,
        Direction::Closing => 1,
    }
}

/// A learned travel time is only taken within these bounds of the
/// configured one (percent): far outside them, the measurement is more
/// likely wrong (an obstacle taken for the end stop) than the setting.
const LEARN_MIN_PERCENT: u64 = 60;
const LEARN_MAX_PERCENT: u64 = 140;

/// How far off the time-based estimate may be after a run, in percent of
/// the distance it estimated, once the travel time in that direction is
/// learned. Before, the real speed may be anything from 60 to 140 % of the
/// configured one, and the estimate up to two thirds off (100/60 - 1).
const CALIBRATED_DRIFT_PERCENT: u32 = 10;
const UNCALIBRATED_DRIFT_PERCENT: u32 = (100 * 100 / LEARN_MIN_PERCENT - 100) as u32;
/// Added for every run on top: the relay and the motor starting and
/// stopping (about 1 % of the travel).
const DRIFT_PER_RUN: u32 = 3;

/// What became of a measured travel time.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Learned {
    /// The first one for this direction: taken as it is.
    First(Duration),
    /// Averaged into the one learned before.
    Updated(Duration),
    /// Outside the plausible range around the configured time: ignored.
    Implausible,
}

/// One gate leaf, its motor switched by [`MotorRelays`]. There is no
/// position sensor: the position is a time-based estimate derived from how
/// long the motor was energized in each direction.
///
/// * `position` = 0..255, 0 = closed, 255 = open
pub struct Motor<R> {
    relays: R,
    position: u8,
    timing: LeafTiming,
    /// Extra run time added to every movement, so the leaf reliably reaches
    /// its physical end stop despite the position being only an estimate.
    end_stop_overrun: Duration,
    /// Minimum time the motor stays de-energized before it may be started
    /// again, to protect motor and relays from an instant reversal.
    reverse_pause: Duration,
    state: State,
    /// When the relays were last released after running, for `reverse_pause`.
    stopped_at: Option<Instant>,
    /// Real travel time per direction ([`dir_index`]), learned from whole
    /// travels between two current-confirmed end stops; replaces the
    /// configured one wherever a travel time is used.
    learned: [Option<Duration>; 2],
    /// The leaf stopped at an end the motor current confirmed (rather than
    /// one only reached by the time-based estimate).
    at_confirmed_end: bool,
    /// How far `position` may be off from where the leaf really is (in
    /// position units, 0..255): grows with every run that didn't end at a
    /// current-confirmed end, back to 0 at the next one.
    drift: u8,
}

impl<R: MotorRelays> Motor<R> {
    /// `relays` must be released already (their constructors do that).
    pub fn new(
        relays: R,
        timing: LeafTiming,
        end_stop_overrun: Duration,
        reverse_pause: Duration,
        initial_position: u8,
    ) -> Self {
        Motor {
            relays,
            position: initial_position,
            timing,
            end_stop_overrun,
            reverse_pause,
            state: State::Idle,
            stopped_at: None,
            learned: [None, None],
            at_confirmed_end: false,
            drift: 0,
        }
    }

    /// Current position, 0..255 (0 = closed, 255 = open). Always up to date
    /// while idle; call after a command completes/is interrupted.
    pub fn position(&self) -> u8 {
        self.position
    }

    /// Travel time end to end in `direction`: the learned one if there is
    /// one, else the configured one.
    fn full_duration(&self, direction: Direction) -> Duration {
        self.learned[dir_index(direction)].unwrap_or(self.configured_duration(direction))
    }

    fn configured_duration(&self, direction: Direction) -> Duration {
        match direction {
            Direction::Opening => self.timing.open_duration,
            Direction::Closing => self.timing.close_duration,
        }
    }

    /// Travel time end to end in `direction`, as the leaf uses it now.
    pub(crate) fn travel_time(&self, direction: Direction) -> Duration {
        self.full_duration(direction)
    }

    /// The real travel time learned for `direction`, if any.
    pub fn learned_duration(&self, direction: Direction) -> Option<Duration> {
        self.learned[dir_index(direction)]
    }

    /// Restores a travel time learned before a reboot (from flash). Ignored
    /// if implausible for the configured one (the setting changed since).
    pub fn restore_learned_duration(&mut self, direction: Direction, duration: Duration) {
        if self.plausible(direction, duration) {
            self.learned[dir_index(direction)] = Some(duration);
        }
    }

    fn plausible(&self, direction: Direction, duration: Duration) -> bool {
        let configured = self.configured_duration(direction).as_millis();
        let ms = duration.as_millis();
        ms * 100 >= configured * LEARN_MIN_PERCENT && ms * 100 <= configured * LEARN_MAX_PERCENT
    }

    /// Takes in a measured whole travel: the first one as it is, later ones
    /// averaged in by a quarter (so one odd run can't throw it far off).
    pub(crate) fn learn(&mut self, direction: Direction, measured: Duration) -> Learned {
        if !self.plausible(direction, measured) {
            return Learned::Implausible;
        }
        let slot = &mut self.learned[dir_index(direction)];
        let learned = match *slot {
            None => Learned::First(measured),
            Some(old) => {
                let (old, new) = (old.as_millis() as i64, measured.as_millis() as i64);
                Learned::Updated(Duration::from_millis((old + (new - old) / 4) as u64))
            }
        };
        if let Learned::First(d) | Learned::Updated(d) = learned {
            *slot = Some(d);
        }
        learned
    }

    /// Whether a real travel time has been learned for `direction`.
    pub(crate) fn is_calibrated(&self, direction: Direction) -> bool {
        self.learned[dir_index(direction)].is_some()
    }

    /// Delay between a command in `direction` and this leaf starting to move.
    pub(crate) fn initial_delay(&self, direction: Direction) -> Duration {
        match direction {
            Direction::Opening => self.timing.open_initial_delay,
            Direction::Closing => self.timing.close_initial_delay,
        }
    }

    /// Earliest instant this motor may be energized again, honoring
    /// `reverse_pause` after it was last stopped.
    pub(crate) fn ready_at(&self) -> Instant {
        match self.stopped_at {
            Some(stopped_at) => stopped_at + self.reverse_pause,
            None => Instant::from_ticks(0),
        }
    }

    /// How long this leaf has to run to reach the end in `direction` from
    /// its current position, including the end-stop overrun. `None` if the
    /// leaf is already at that end and doesn't need to move at all.
    pub(crate) fn run_time(&self, direction: Direction) -> Option<Duration> {
        let remaining = match direction {
            Direction::Opening => 255 - self.position,
            Direction::Closing => self.position,
        };
        if remaining == 0 {
            return None;
        }
        let full = self.full_duration(direction).as_millis();
        Some(Duration::from_millis(full * remaining as u64 / 255) + self.end_stop_overrun)
    }

    /// Where the leaf is right now by the time-based estimate - `position`
    /// plus whatever the running relay has moved it since it was energized.
    pub(crate) fn estimated_position(&self, now: Instant) -> u8 {
        let State::Running {
            direction,
            since: start,
            ..
        } = self.state
        else {
            return self.position;
        };
        let full = self.full_duration(direction).as_millis().max(1);
        let travelled = ((now - start).as_millis() * 255 / full).min(255) as u8;
        match direction {
            Direction::Opening => self.position.saturating_add(travelled),
            Direction::Closing => self.position.saturating_sub(travelled),
        }
    }

    /// Whether the leaf, running in `direction`, may be within the last
    /// `percent` of its travel (or past it, in the overrun): by the
    /// estimate, widened by how far that may have drifted since the last
    /// confirmed end, up to at most `max_percent`.
    pub(crate) fn in_end_zone(
        &self,
        direction: Direction,
        percent: u8,
        max_percent: u8,
        now: Instant,
    ) -> bool {
        let position = self.estimated_position(now) as u32;
        let remaining = match direction {
            Direction::Opening => 255 - position,
            Direction::Closing => position,
        };
        let zone = (255 * percent as u32 + 100 * self.drift as u32).min(255 * max_percent as u32);
        remaining * 100 <= zone
    }

    /// How far the position estimate may be off by now, as run time in
    /// `direction` - how much longer the leaf may need to reach its end.
    pub(crate) fn drift_time(&self, direction: Direction) -> Duration {
        self.full_duration(direction) * self.drift as u32 / 255
    }

    /// The leaf is at its end stop in `direction` (the motor current said
    /// so): releases the relays and corrects the position to that end.
    /// Returns how long it ran if that was one whole travel, from the other
    /// confirmed end - its real travel time (plus the detection delay).
    pub(crate) fn reached_end(&mut self, direction: Direction) -> Option<Duration> {
        let whole_travel = match self.state {
            State::Running {
                since,
                from_confirmed_end: true,
                ..
            } => Some(Instant::now() - since),
            _ => None,
        };
        self.settle(Instant::now(), Stop::AtEnd);
        self.position = match direction {
            Direction::Opening => 255,
            Direction::Closing => 0,
        };
        self.at_confirmed_end = true;
        self.drift = 0;
        whole_travel
    }

    /// Brings `position` up to date with whatever relay has been energized
    /// since the last state change (up to `moved_until`), and releases both
    /// relays now.
    fn settle(&mut self, moved_until: Instant, stop: Stop) {
        let State::Running {
            direction, since, ..
        } = self.state
        else {
            return;
        };
        let now = Instant::now();
        let before = self.position;
        let mut position = self.estimated_position(moved_until.clamp(since, now));
        let (end, short_of_end) = match direction {
            Direction::Opening => (255, 254),
            Direction::Closing => (0, 1),
        };
        if stop == Stop::Interrupted && position == end {
            // Its time wasn't up and no current confirmed the end: only the
            // estimate says it's there, and it may well not be. Keeping it
            // just short of the end lets the next command in this
            // direction still drive it (and look for the end stop).
            position = short_of_end;
        }
        self.position = position;
        self.at_confirmed_end = false;
        if stop != Stop::AtEnd {
            let rate = if self.is_calibrated(direction) {
                CALIBRATED_DRIFT_PERCENT
            } else {
                UNCALIBRATED_DRIFT_PERCENT
            };
            let moved = position.abs_diff(before) as u32;
            let drift = self.drift as u32 + moved * rate / 100 + DRIFT_PER_RUN;
            self.drift = drift.min(255) as u8;
        }

        self.relays.off(now);
        self.state = State::Idle;
        self.stopped_at = Some(now);
    }

    /// Energizes the motor in `direction` - if its relays allow it yet:
    /// otherwise `Err(at)`, when to try again (they're getting ready).
    pub(crate) fn try_start(&mut self, direction: Direction) -> Result<(), Instant> {
        // From idle this changes nothing; a running motor is settled first,
        // which also means it's no longer at a confirmed end.
        self.settle(Instant::now(), Stop::Interrupted);
        self.relays.try_run(direction, Instant::now())?;
        let opposite_end = match direction {
            Direction::Opening => 0,
            Direction::Closing => 255,
        };
        self.state = State::Running {
            direction,
            since: Instant::now(),
            from_confirmed_end: self.at_confirmed_end && self.position == opposite_end,
        };
        Ok(())
    }

    /// When the relays have something to tidy up while the motor is idle.
    pub(crate) fn tidy_at(&self) -> Option<Instant> {
        match self.state {
            State::Idle => self.relays.tidy_at(),
            State::Running { .. } => None,
        }
    }

    /// Tidies up the idle relays (see [`MotorRelays::tidy`]).
    pub(crate) fn tidy(&mut self) {
        if self.state == State::Idle {
            self.relays.tidy(Instant::now());
        }
    }

    /// Stops the leaf before its time was up (a command, a light barrier,
    /// the other leaf's obstacle): wherever the estimate says it got to,
    /// but never at the end it was heading for.
    pub(crate) fn stop(&mut self) {
        self.settle(Instant::now(), Stop::Interrupted);
    }

    /// Stops the leaf because its run time is up: by time alone it has
    /// reached the end (that's what the overrun is for).
    pub(crate) fn finish(&mut self) {
        self.settle(Instant::now(), Stop::TimeUp);
    }

    /// Stops the leaf at an obstacle the motor current showed `lag` after
    /// the leaf stalled: it stopped moving back then, not now.
    pub(crate) fn stalled(&mut self, lag: Duration) {
        let now = Instant::now();
        let since = now.checked_sub(lag).unwrap_or(now);
        self.settle(since, Stop::Interrupted);
    }
}

/// Why a running leaf stops, for [`Motor::settle`].
#[derive(Clone, Copy, PartialEq, Eq)]
enum Stop {
    /// Before its run time was up.
    Interrupted,
    /// Its run time is up: by time, it's at the end.
    TimeUp,
    /// The motor current confirmed the end stop.
    AtEnd,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::relays::OpenClose;
    use crate::sim::{self, MockPin, PinLog};

    const TIMING: LeafTiming = LeafTiming {
        open_initial_delay: Duration::from_secs(0),
        open_duration: Duration::from_secs(10),
        close_initial_delay: Duration::from_secs(0),
        close_duration: Duration::from_secs(20),
    };

    type TestMotor = Motor<OpenClose<MockPin>>;

    impl TestMotor {
        /// Relays that switch directly always allow it.
        fn start(&mut self, direction: Direction) {
            self.try_start(direction).unwrap();
        }
    }

    fn motor(log: &PinLog, position: u8) -> TestMotor {
        Motor::new(
            OpenClose::new(log.pin("open"), log.pin("close")),
            TIMING,
            Duration::from_secs(1),
            Duration::from_millis(500),
            position,
        )
    }

    #[test]
    fn full_run_includes_overrun_from_both_end_positions() {
        let _clock = sim::reset_clock();
        let log = PinLog::new();
        // Regression: the old u8 math saturated, so a full run from an end
        // position got no overrun at all.
        assert_eq!(
            motor(&log, 0).run_time(Direction::Opening),
            Some(Duration::from_secs(11))
        );
        assert_eq!(
            motor(&log, 255).run_time(Direction::Closing),
            Some(Duration::from_secs(21))
        );
    }

    #[test]
    fn already_at_end_does_not_move() {
        let _clock = sim::reset_clock();
        let log = PinLog::new();
        assert_eq!(motor(&log, 255).run_time(Direction::Opening), None);
        assert_eq!(motor(&log, 0).run_time(Direction::Closing), None);
    }

    #[test]
    fn partial_run_uses_remaining_fraction_of_direction_specific_duration() {
        let _clock = sim::reset_clock();
        let log = PinLog::new();
        let m = motor(&log, 51); // 20% open
        // 80% of 10s open + 1s overrun, 20% of 20s close + 1s overrun.
        assert_eq!(
            m.run_time(Direction::Opening),
            Some(Duration::from_millis(9000))
        );
        assert_eq!(
            m.run_time(Direction::Closing),
            Some(Duration::from_millis(5000))
        );
    }

    #[test]
    fn position_tracks_elapsed_time_per_direction() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 0);

        m.start(Direction::Opening);
        clock.advance(Duration::from_secs(5)); // half of the 10s open time
        m.stop();
        assert_eq!(m.position(), 127);

        m.start(Direction::Closing);
        clock.advance(Duration::from_secs(5)); // a quarter of the 20s close time
        m.stop();
        assert_eq!(m.position(), 64);
    }

    #[test]
    fn position_saturates_at_the_ends() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 200);
        m.start(Direction::Opening);
        clock.advance(Duration::from_secs(30));
        m.finish();
        assert_eq!(m.position(), 255);
    }

    #[test]
    fn an_interrupted_run_never_ends_at_the_end_it_was_heading_for() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 200);
        m.start(Direction::Opening);
        clock.advance(Duration::from_secs(30));
        m.stop(); // the estimate says open, but the time wasn't up
        assert_eq!(m.position(), 254);
        assert!(m.run_time(Direction::Opening).is_some());

        // The end it came from is a different matter: a leaf that barely
        // moved off it is still there.
        let mut m = motor(&log, 0);
        m.start(Direction::Opening);
        m.stop();
        assert_eq!(m.position(), 0);
    }

    #[test]
    fn drift_grows_with_every_unconfirmed_run_and_widens_the_end_zone() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 0); // open 10 s, close 20 s, nothing learned
        let in_zone = |m: &TestMotor| m.in_end_zone(Direction::Opening, 20, 60, Instant::now());

        m.start(Direction::Opening);
        clock.advance(secs(3)); // 76 by the estimate: 30 %
        m.stop();
        // Unlearned, it may be off by two thirds of that, plus 3 per run.
        assert_eq!(m.drift as u32, 76 * 66 / 100 + 3);
        assert_eq!(m.drift_time(Direction::Opening), secs(10) * 53 / 255);

        m.start(Direction::Opening);
        clock.advance(Duration::from_millis(3500)); // 165 by the estimate
        // 20 % (51) + 53 = 104 from the end: 90 to go is in the zone.
        assert!(in_zone(&m));
        m.stop();

        // Never more than 60 %, however uncertain.
        for _ in 0..10 {
            m.start(Direction::Closing);
            clock.advance(secs(1));
            m.start(Direction::Opening);
            clock.advance(Duration::from_millis(500));
        }
        m.stop();
        assert_eq!(m.drift, 255);
        m.start(Direction::Closing);
        clock.advance(secs(20));
        m.finish();
        m.start(Direction::Opening);
        clock.advance(secs(3)); // 30 %: 70 % to go
        assert!(!in_zone(&m));
        clock.advance(Duration::from_millis(1100)); // 59 % to go
        assert!(in_zone(&m));

        // The current confirming an end clears it.
        m.reached_end(Direction::Opening);
        assert_eq!(m.drift, 0);
    }

    #[test]
    fn a_stall_is_placed_where_the_leaf_stopped_moving() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 0);
        m.start(Direction::Opening);
        clock.advance(Duration::from_millis(5500));
        m.stalled(Duration::from_millis(500)); // it stopped at 5 s
        assert_eq!(m.position(), 127);
        assert!(!log.any_high());
        assert_eq!(m.ready_at(), Instant::now() + Duration::from_millis(500));
    }

    #[test]
    fn relays_are_exclusive_and_released_on_stop() {
        let _clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 100);

        m.start(Direction::Opening);
        assert!(log.is_high("open") && !log.is_high("close"));
        m.start(Direction::Closing);
        assert!(!log.is_high("open") && log.is_high("close"));
        m.stop();
        assert!(!log.is_high("open") && !log.is_high("close"));
    }

    #[test]
    fn end_zone_and_end_stop_correct_the_estimate() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 0);

        m.start(Direction::Opening);
        clock.advance(Duration::from_secs(7)); // 70 % of the 10 s open time
        assert!(!m.in_end_zone(Direction::Opening, 20, 60, Instant::now()));
        clock.advance(Duration::from_secs(1)); // 80 %
        assert!(m.in_end_zone(Direction::Opening, 20, 60, Instant::now()));
        assert_eq!(m.estimated_position(Instant::now()), 204);

        // The real leaf was a bit faster: the end stop says it's open.
        m.reached_end(Direction::Opening);
        assert_eq!(m.position(), 255);
        assert!(!log.any_high());
        assert_eq!(m.ready_at(), Instant::now() + Duration::from_millis(500));
    }

    fn secs(s: u64) -> Duration {
        Duration::from_secs(s)
    }

    #[test]
    fn learning_accepts_only_60_to_140_percent_of_the_configured_time() {
        let _clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 0); // open 10 s, close 20 s

        assert_eq!(
            m.learn(Direction::Opening, Duration::from_millis(5999)),
            Learned::Implausible
        );
        assert_eq!(
            m.learn(Direction::Opening, Duration::from_millis(14_001)),
            Learned::Implausible
        );
        assert!(!m.is_calibrated(Direction::Opening));

        // Both bounds included, and per direction: 12 s would be too short
        // for the 20 s close.
        assert_eq!(
            m.learn(Direction::Opening, secs(6)),
            Learned::First(secs(6))
        );
        let mut m = motor(&log, 0);
        assert_eq!(
            m.learn(Direction::Opening, secs(14)),
            Learned::First(secs(14))
        );
        assert_eq!(m.learn(Direction::Closing, secs(11)), Learned::Implausible);
        assert_eq!(
            m.learn(Direction::Closing, secs(12)),
            Learned::First(secs(12))
        );
        assert_eq!(m.learned_duration(Direction::Opening), Some(secs(14)));
        assert_eq!(m.learned_duration(Direction::Closing), Some(secs(12)));
    }

    #[test]
    fn learning_averages_in_a_quarter_and_ignores_outliers() {
        let _clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 0);
        m.learn(Direction::Opening, secs(8));
        assert_eq!(
            m.learn(Direction::Opening, secs(12)),
            Learned::Updated(Duration::from_millis(9000))
        );
        assert_eq!(
            m.learn(Direction::Opening, secs(7)),
            Learned::Updated(Duration::from_millis(8500))
        );
        // An outlier (an obstacle taken for the end stop) doesn't move it.
        assert_eq!(m.learn(Direction::Opening, secs(3)), Learned::Implausible);
        assert_eq!(
            m.learned_duration(Direction::Opening),
            Some(Duration::from_millis(8500))
        );
    }

    #[test]
    fn learned_time_replaces_the_configured_one() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 0);
        m.learn(Direction::Opening, secs(8));
        // Run time: 8 s + 1 s overrun, not 10 s + 1 s.
        assert_eq!(m.run_time(Direction::Opening), Some(secs(9)));
        // Estimate: 4 s is half of the learned 8 s.
        m.start(Direction::Opening);
        clock.advance(secs(4));
        assert_eq!(m.estimated_position(Instant::now()), 127);
        // Closing still uses the configured 20 s.
        m.stop();
        assert_eq!(
            m.run_time(Direction::Closing),
            Some(Duration::from_millis(20_000 * 127 / 255 + 1000))
        );
    }

    #[test]
    fn restoring_drops_a_time_implausible_for_the_configuration() {
        let _clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 0);
        m.restore_learned_duration(Direction::Opening, secs(30));
        m.restore_learned_duration(Direction::Closing, secs(18));
        assert_eq!(m.learned_duration(Direction::Opening), None);
        assert_eq!(m.learned_duration(Direction::Closing), Some(secs(18)));
    }

    #[test]
    fn only_a_travel_between_two_confirmed_ends_measures_a_time() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        // Position 0 from flash: not confirmed by any current.
        let mut m = motor(&log, 0);
        m.start(Direction::Opening);
        clock.advance(secs(9));
        assert_eq!(m.reached_end(Direction::Opening), None);

        // Now at a confirmed open end: the next whole close counts.
        m.start(Direction::Closing);
        clock.advance(secs(19));
        assert_eq!(m.reached_end(Direction::Closing), Some(secs(19)));
    }

    #[test]
    fn a_stop_by_time_or_a_reversal_loses_the_confirmed_end() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 0);
        m.start(Direction::Opening);
        clock.advance(secs(9));
        m.reached_end(Direction::Opening); // confirmed open

        // Closing, then reversed mid-way: no longer from a confirmed end.
        m.start(Direction::Closing);
        clock.advance(secs(2));
        m.start(Direction::Opening);
        clock.advance(secs(1));
        assert_eq!(m.reached_end(Direction::Opening), None);

        // Confirmed open again; closing stopped by time (not by current)
        // ends at an unconfirmed end, so the next opening doesn't count.
        m.start(Direction::Closing);
        clock.advance(secs(21));
        m.finish();
        assert_eq!(m.position(), 0);
        m.start(Direction::Opening);
        clock.advance(secs(9));
        assert_eq!(m.reached_end(Direction::Opening), None);
    }

    #[test]
    fn reverse_pause_starts_when_the_motor_stops() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut m = motor(&log, 100);
        assert_eq!(m.ready_at(), Instant::from_ticks(0));

        m.start(Direction::Opening);
        clock.advance(Duration::from_secs(2));
        m.stop();
        assert_eq!(m.ready_at(), Instant::now() + Duration::from_millis(500));
    }
}
