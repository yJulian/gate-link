//! Gate scenarios with motor current monitoring. A small physical model of
//! the two leaves runs beside the gate on the simulated clock: it moves each
//! leaf while its relay is energized (at its *real* speed, which may differ
//! from the configured run time) and reports a motor current every 100 ms,
//! the way the firmware's clamp measurement does - inrush after a start,
//! running current while moving, stall current against an end stop or an
//! obstacle.

use std::cell::RefCell;
use std::convert::Infallible;

use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, Timer};

use super::tests::{
    A_CLOSE, A_OPEN, B_CLOSE, B_OPEN, CLOSED, IMMEDIATELY, LIMIT, OPEN, gate, snapshot,
};
use super::*;
use crate::current::CurrentLimits;
use crate::motor::LeafTiming;
use crate::relays::OpenClose;
use crate::sim::{self, PinLog, off, on};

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

const SAMPLE_PERIOD: Duration = Duration::from_millis(100);
const INRUSH: Duration = Duration::from_millis(800);
const INRUSH_MA: u16 = 3000;
const RUNNING_MA: u16 = 1000;
const STALL_MA: u16 = 1900;

/// One leaf as the physical world sees it.
struct LeafModel {
    leaf: Leaf,
    open_pin: &'static str,
    close_pin: &'static str,
    /// Real travel time end to end, opening and closing.
    open_ms: u64,
    close_ms: u64,
    /// Real position: 0 = closed, `travel()` = open. The scale is
    /// `open_ms * close_ms`, so a step of either speed is a whole number.
    position: u64,
    /// Direction and since when the motor has been energized.
    running: Option<(Direction, Instant)>,
    /// From this instant on, something blocks the leaf moving in this
    /// direction (`None`: either direction).
    obstacle: Option<(Instant, Option<Direction>)>,
}

impl LeafModel {
    fn new(leaf: Leaf, full_ms: u64, open: bool) -> Self {
        Self::directional(leaf, full_ms, full_ms, open)
    }

    /// A leaf that opens in `open_ms` and closes in `close_ms`.
    fn directional(leaf: Leaf, open_ms: u64, close_ms: u64, open: bool) -> Self {
        let (open_pin, close_pin) = match leaf {
            Leaf::A => (A_OPEN, A_CLOSE),
            Leaf::B => (B_OPEN, B_CLOSE),
        };
        LeafModel {
            leaf,
            open_pin,
            close_pin,
            open_ms,
            close_ms,
            position: if open { open_ms * close_ms } else { 0 },
            running: None,
            obstacle: None,
        }
    }

    fn travel(&self) -> u64 {
        self.open_ms * self.close_ms
    }

    fn blocked(&self, direction: Direction, now: Instant) -> bool {
        let at_end = match direction {
            Direction::Opening => self.position >= self.travel(),
            Direction::Closing => self.position == 0,
        };
        let obstacle = self
            .obstacle
            .is_some_and(|(from, dir)| now >= from && dir.is_none_or(|d| d == direction));
        at_end || obstacle
    }

    /// One sample period passed: move the leaf, then report its current.
    /// The relays only switch on sample boundaries in these scenarios, so
    /// the relay state now is what it was for the whole period.
    fn tick(&mut self, log: &PinLog, now: Instant) -> u16 {
        let direction = if log.is_high(self.open_pin) {
            Some(Direction::Opening)
        } else if log.is_high(self.close_pin) {
            Some(Direction::Closing)
        } else {
            None
        };
        let step = SAMPLE_PERIOD.as_millis();
        if let Some(direction) = direction
            && !self.blocked(direction, now)
        {
            self.position = match direction {
                Direction::Opening => (self.position + step * self.close_ms).min(self.travel()),
                Direction::Closing => self.position.saturating_sub(step * self.open_ms),
            };
        }
        self.running = match (direction, self.running) {
            (Some(d), Some((was, since))) if d == was => Some((d, since)),
            (Some(d), _) => Some((d, now - SAMPLE_PERIOD)),
            (None, _) => None,
        };
        match self.running {
            None => 0,
            Some((_, since)) if now - since < INRUSH => INRUSH_MA,
            Some((direction, _)) if self.blocked(direction, now) => STALL_MA,
            Some(_) => RUNNING_MA,
        }
    }
}

struct World {
    leaves: RefCell<[LeafModel; 2]>,
}

impl World {
    fn new(a: LeafModel, b: LeafModel) -> Self {
        World {
            leaves: RefCell::new([a, b]),
        }
    }

    /// Where `leaf` really is, on the gate's 0..255 scale.
    fn real_position(&self, leaf: Leaf) -> u8 {
        let model = &self.leaves.borrow()[leaf.index()];
        ((model.position * 255 + model.travel() / 2) / model.travel()) as u8
    }

    fn obstacle(&self, leaf: Leaf, from_ms: u64, direction: Option<Direction>) {
        self.leaves.borrow_mut()[leaf.index()].obstacle =
            Some((Instant::from_millis(from_ms), direction));
    }

    /// Reports both currents every sample period, forever.
    async fn run(&self, controls: &Controls, log: &PinLog) -> Infallible {
        loop {
            Timer::after(SAMPLE_PERIOD).await;
            let now = Instant::now();
            for model in self.leaves.borrow_mut().iter_mut() {
                let ma = model.tick(log, now);
                controls.current_sample(model.leaf, ma);
            }
        }
    }
}

/// Runs one gate step with the world reporting currents beside it.
async fn step_with<R: MotorRelays>(
    gate: &mut Gate<'_, R>,
    world: &World,
    controls: &Controls,
    log: &PinLog,
) -> Snapshot {
    // The world first, so a gate polled at the same instant sees its sample.
    match select(world.run(controls, log), gate.step()).await {
        Either::First(never) => match never {},
        Either::Second(snapshot) => snapshot,
    }
}

#[test]
fn end_stop_is_detected_by_current_and_corrects_the_position() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, CLOSED, CLOSED, false).with_current_monitoring(LIMITS);
    // The real leaves take 13 s instead of the configured 15 s.
    let world = World::new(
        LeafModel::new(Leaf::A, 13_000, false),
        LeafModel::new(Leaf::B, 13_000, false),
    );

    controls.open();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);

    // Each leaf stops 400 ms (the hold) after it hit its end stop, instead
    // of running on for the rest of 15 s + 1 s overrun - and is then known
    // to be exactly open.
    assert_eq!(
        log.take(),
        [
            on(0, A_OPEN),
            on(3000, B_OPEN),
            off(13_400, A_OPEN),
            off(16_400, B_OPEN),
        ]
    );
    assert_eq!(settled, snapshot(OPEN, OPEN, false));
    assert!(!controls.obstacle());
    assert!(!controls.energized(Leaf::A) && !controls.energized(Leaf::B));
}

#[test]
fn obstacle_while_closing_stops_both_and_backs_off_in_leaf_order() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, OPEN, OPEN, false).with_current_monitoring(LIMITS);
    let world = World::new(
        LeafModel::new(Leaf::A, 15_000, true),
        LeafModel::new(Leaf::B, 15_000, true),
    );
    world.obstacle(Leaf::B, 5000, Some(Direction::Closing));

    controls.close();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);

    // B (closing first) hits the obstacle at 5 s, trips at 5.4 s, a third
    // of the way: both stop. They back off in opening order - A first, B
    // after its delay - so the leaves retrace what they did, and each for
    // at most 2 s.
    assert_eq!(
        log.take(),
        [
            on(0, B_CLOSE),
            on(3000, A_CLOSE),
            off(5400, B_CLOSE),
            off(5400, A_CLOSE),
            on(6400, A_OPEN), // after the reverse pause
            off(8400, A_OPEN),
            on(8400, B_OPEN),
            off(10_400, B_OPEN),
        ]
    );
    assert!(controls.obstacle());
    assert_eq!(controls.cover_state(), CoverState::Open);
    assert!(settled.leaf_a_position < OPEN && settled.leaf_b_position < OPEN);
}

#[test]
fn leaf_alone_at_an_obstacle_backs_off_without_its_initial_delay() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, CLOSED, CLOSED, false).with_current_monitoring(LIMITS);
    let world = World::new(
        LeafModel::new(Leaf::A, 15_000, false),
        LeafModel::new(Leaf::B, 15_000, false),
    );
    world.obstacle(Leaf::A, 2000, Some(Direction::Opening));

    controls.open();
    clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);

    // B never started (still closed): nothing to keep in order, so A backs
    // off right after the reverse pause instead of waiting its 3 s closing
    // delay.
    assert_eq!(
        log.take(),
        [
            on(0, A_OPEN),
            off(2400, A_OPEN),
            on(3400, A_CLOSE),
            off(5400, A_CLOSE),
        ]
    );
    assert!(controls.obstacle());
}

#[test]
fn obstacle_during_wind_forced_open_does_not_back_off_closing() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, CLOSED, CLOSED, false).with_current_monitoring(LIMITS);
    let world = World::new(
        LeafModel::new(Leaf::A, 15_000, false),
        LeafModel::new(Leaf::B, 15_000, false),
    );
    world.obstacle(Leaf::A, 2000, Some(Direction::Opening));

    controls.wind_trigger();
    clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);

    assert_eq!(log.take(), [on(0, A_OPEN), off(2400, A_OPEN)]);
    assert!(controls.obstacle());
    assert!(controls.wind_locked());
}

#[test]
fn backing_off_never_reverses_again() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, CLOSED, CLOSED, false).with_current_monitoring(LIMITS);
    let world = World::new(
        LeafModel::new(Leaf::A, 15_000, false),
        LeafModel::new(Leaf::B, 15_000, false),
    );
    // Stuck in both directions.
    world.obstacle(Leaf::A, 2000, None);

    controls.open();
    let mut step = Box::pin(step_with(&mut gate, &world, &controls, &log));
    assert!(clock.run_for(&mut step, Duration::from_secs(20)).is_some());
    assert_eq!(
        log.take(),
        [
            on(0, A_OPEN),
            off(2400, A_OPEN),
            on(3400, A_CLOSE),
            off(5400, A_CLOSE),
        ]
    );
}

#[test]
fn next_command_clears_the_obstacle() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, CLOSED, CLOSED, false).with_current_monitoring(LIMITS);
    let world = World::new(
        LeafModel::new(Leaf::A, 15_000, false),
        LeafModel::new(Leaf::B, 15_000, false),
    );
    world.obstacle(Leaf::A, 2000, Some(Direction::Opening));

    controls.open();
    clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    assert!(controls.obstacle());

    world.leaves.borrow_mut()[0].obstacle = None;
    controls.open();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    assert!(!controls.obstacle());
    assert_eq!(settled, snapshot(OPEN, OPEN, false));
}

#[test]
fn without_samples_the_leaves_run_on_time() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, CLOSED, CLOSED, false).with_current_monitoring(LIMITS);

    controls.open();
    let settled = clock.run_until_ready(gate.step(), LIMIT);
    assert_eq!(
        log.take(),
        [
            on(0, A_OPEN),
            on(3000, B_OPEN),
            off(16_000, A_OPEN),
            off(19_000, B_OPEN),
        ]
    );
    assert_eq!(settled, snapshot(OPEN, OPEN, false));
}

#[test]
fn inrush_at_every_start_is_not_an_obstacle() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, CLOSED, CLOSED, false).with_current_monitoring(LIMITS);
    let world = World::new(
        LeafModel::new(Leaf::A, 15_000, false),
        LeafModel::new(Leaf::B, 15_000, false),
    );

    // Open, stop half way, open again: two starts, two inrushes, no trip;
    // the leaves reach the end by current (at 15 s of real travel).
    controls.open();
    let mut step = Box::pin(step_with(&mut gate, &world, &controls, &log));
    assert!(clock.run_for(&mut step, Duration::from_secs(5)).is_none());
    controls.stop();
    clock.run_until_ready(step, LIMIT);
    controls.open();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    assert!(!controls.obstacle());
    assert_eq!(settled, snapshot(OPEN, OPEN, false));
    let switches = log.take();
    assert!(
        switches.iter().all(|s| s.pin == A_OPEN || s.pin == B_OPEN),
        "{switches:?}"
    );
}

#[test]
fn obstacle_at_the_instant_the_other_leaf_is_due_never_starts_it() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, OPEN, OPEN, false).with_current_monitoring(LIMITS);
    let world = World::new(
        LeafModel::new(Leaf::A, 15_000, true),
        LeafModel::new(Leaf::B, 15_000, true),
    );
    // B (closing first) trips at exactly 3 s - when A is due to start.
    world.obstacle(Leaf::B, 2600, Some(Direction::Closing));

    controls.close();
    clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);

    // A never moved (not even for an instant towards the obstacle), so B
    // backs off alone, without its opening delay.
    assert_eq!(
        log.take(),
        [
            on(0, B_CLOSE),
            off(3000, B_CLOSE),
            on(4000, B_OPEN),
            off(6000, B_OPEN),
        ]
    );
}

/// Leaves of different length: A is short and quick, B long and slow, and
/// each moves at a different speed opening and closing.
const SHORT_A: LeafTiming = LeafTiming {
    open_initial_delay: Duration::from_secs(0),
    open_duration: Duration::from_secs(12),
    close_initial_delay: Duration::from_secs(3),
    close_duration: Duration::from_secs(14),
};
const LONG_B: LeafTiming = LeafTiming {
    open_initial_delay: Duration::from_secs(3),
    open_duration: Duration::from_secs(18),
    close_initial_delay: Duration::from_secs(0),
    close_duration: Duration::from_secs(16),
};

fn asymmetric_gate<'c>(
    controls: &'c Controls,
    log: &PinLog,
    position: u8,
) -> Gate<'c, OpenClose<crate::sim::MockPin>> {
    let a = Motor::new(
        OpenClose::new(log.pin(A_OPEN), log.pin(A_CLOSE)),
        SHORT_A,
        Duration::from_secs(1),
        Duration::from_secs(1),
        position,
    );
    let b = Motor::new(
        OpenClose::new(log.pin(B_OPEN), log.pin(B_CLOSE)),
        LONG_B,
        Duration::from_secs(1),
        Duration::from_secs(1),
        position,
    );
    Gate::new(controls, a, b, false, || {}).with_current_monitoring(LIMITS)
}

#[test]
fn asymmetric_leaves_each_stop_at_their_own_end_stop() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = asymmetric_gate(&controls, &log, CLOSED);
    let world = World::new(
        LeafModel::directional(Leaf::A, 12_000, 14_000, false),
        LeafModel::directional(Leaf::B, 18_000, 16_000, false),
    );

    controls.open();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    assert_eq!(
        log.take(),
        [
            on(0, A_OPEN),
            on(3000, B_OPEN),
            off(12_400, A_OPEN),
            off(21_400, B_OPEN)
        ]
    );
    assert_eq!(settled, snapshot(OPEN, OPEN, false));

    // Closing: B first, but only after its reverse pause (it stopped just
    // now); A after its 3 s delay. B needs 16 s, A 14 s.
    controls.close();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    let t = 21_400;
    assert_eq!(
        log.take(),
        [
            on(t + 1000, B_CLOSE),
            on(t + 3000, A_CLOSE),
            // Both at 38.8 s; A is looked at first.
            off(t + 3000 + 14_400, A_CLOSE),
            off(t + 1000 + 16_400, B_CLOSE),
        ]
    );
    assert_eq!(settled, snapshot(CLOSED, CLOSED, false));
    assert!(!controls.obstacle());
}

fn ms(duration: Option<Duration>) -> Option<u64> {
    duration.map(|d| d.as_millis())
}

#[test]
fn leaf_much_faster_than_configured_is_not_taken_for_an_obstacle() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = asymmetric_gate(&controls, &log, CLOSED);
    // B is configured for 18 s but really opens in 13 s: it hits its end
    // stop at 72 % of the configured travel - outside the narrow end zone,
    // inside the wide one used until its travel time is learned.
    let world = World::new(
        LeafModel::directional(Leaf::A, 12_000, 14_000, false),
        LeafModel::directional(Leaf::B, 13_000, 16_000, false),
    );

    controls.open();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    assert_eq!(
        log.take(),
        [
            on(0, A_OPEN),
            on(3000, B_OPEN),
            off(12_400, A_OPEN),
            off(16_400, B_OPEN)
        ]
    );
    assert_eq!(settled, snapshot(OPEN, OPEN, false));
    assert!(!controls.obstacle());
}

#[test]
fn travel_times_are_learned_from_whole_travels_only() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = asymmetric_gate(&controls, &log, CLOSED);
    let world = World::new(
        LeafModel::directional(Leaf::A, 11_000, 15_000, false),
        LeafModel::directional(Leaf::B, 13_000, 17_000, false),
    );

    // Boot position "closed" is only what flash said, not confirmed: this
    // first opening confirms the open end but teaches nothing.
    controls.open();
    clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    assert_eq!(gate.travel_times(), TravelTimes::default());

    // Closing from the confirmed open end to the closed one: whole travels.
    controls.close();
    clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    controls.open();
    clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);

    // The model reports a stall at the very instant it begins; the
    // firmware's windows show it about one window later, which the gate
    // takes off: here that makes each time one window (100 ms) short.
    let times = gate.travel_times();
    assert_eq!(ms(times.a_open), Some(10_900));
    assert_eq!(ms(times.a_close), Some(14_900));
    assert_eq!(ms(times.b_open), Some(12_900));
    assert_eq!(ms(times.b_close), Some(16_900));
    assert!(!controls.obstacle());

    // A movement stopped half way is no whole travel: nothing changes.
    controls.close();
    let mut step = Box::pin(step_with(&mut gate, &world, &controls, &log));
    assert!(clock.run_for(&mut step, Duration::from_secs(6)).is_none());
    controls.stop();
    clock.run_until_ready(step, LIMIT);
    controls.close();
    clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    assert_eq!(gate.travel_times(), times);
}

#[test]
fn learned_times_average_in_a_quarter_of_each_new_travel() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = asymmetric_gate(&controls, &log, CLOSED);
    let world = World::new(
        LeafModel::directional(Leaf::A, 12_000, 14_000, false),
        LeafModel::directional(Leaf::B, 18_000, 16_000, false),
    );
    for _ in 0..3 {
        controls.open();
        clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
        controls.close();
        clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    }
    // 100 ms short, see travel_times_are_learned_from_whole_travels_only.
    assert_eq!(ms(gate.travel_times().a_open), Some(11_900));

    // Winter: A suddenly needs 13.2 s to open. One run moves the learned
    // time a quarter of the way.
    world.leaves.borrow_mut()[0].open_ms = 13_200;
    controls.open();
    clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    assert_eq!(
        ms(gate.travel_times().a_open),
        Some(11_900 + (13_100 - 11_900) / 4)
    );
}

#[test]
fn leaf_slower_than_its_travel_time_keeps_looking_for_its_end_stop() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = asymmetric_gate(&controls, &log, CLOSED);
    // A is configured for 12 s (+1 s overrun) but really needs 14 s.
    let world = World::new(
        LeafModel::directional(Leaf::A, 14_000, 14_000, false),
        LeafModel::directional(Leaf::B, 18_000, 16_000, false),
    );

    controls.open();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    // At 13 s its time is up; with the current watched it looks up to 3 s
    // (25 % of 12 s) longer, and finds the end stop at 14 s.
    assert_eq!(
        log.take(),
        [
            on(0, A_OPEN),
            on(3000, B_OPEN),
            off(14_400, A_OPEN),
            off(21_400, B_OPEN)
        ]
    );
    assert_eq!(settled, snapshot(OPEN, OPEN, false));
}

#[test]
fn without_samples_a_leaf_does_not_look_longer() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = asymmetric_gate(&controls, &log, CLOSED);

    controls.open();
    clock.run_until_ready(gate.step(), LIMIT);
    // No clamp, no samples: on time alone, exactly as configured.
    assert_eq!(
        log.take(),
        [
            on(0, A_OPEN),
            on(3000, B_OPEN),
            off(13_000, A_OPEN),
            off(22_000, B_OPEN)
        ]
    );
}

#[test]
fn restored_travel_times_are_used_and_implausible_ones_dropped() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = asymmetric_gate(&controls, &log, CLOSED).with_travel_times(TravelTimes {
        a_open: Some(Duration::from_secs(4)), // a third of 12 s: dropped
        a_close: None,
        b_open: Some(Duration::from_secs(13)), // configured 18 s: plausible
        b_close: None,
    });
    assert_eq!(ms(gate.travel_times().a_open), None);
    assert_eq!(ms(gate.travel_times().b_open), Some(13_000));

    controls.open();
    clock.run_until_ready(gate.step(), LIMIT);
    // B runs 13 s + 1 s overrun instead of 18 s + 1 s.
    assert_eq!(
        log.take(),
        [
            on(0, A_OPEN),
            on(3000, B_OPEN),
            off(13_000, A_OPEN),
            off(17_000, B_OPEN)
        ]
    );
}

#[test]
fn a_clamp_that_sees_no_running_motor_does_not_make_a_leaf_look_longer() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = asymmetric_gate(&controls, &log, CLOSED);

    // Samples arrive, but read 0 mA while the motors run: no clamp fitted
    // (a pin without signal reads flat). Nothing to go by - run on time.
    let flat = async {
        loop {
            Timer::after(SAMPLE_PERIOD).await;
            controls.current_sample(Leaf::A, 0);
            controls.current_sample(Leaf::B, 0);
        }
    };
    controls.open();
    let step = async {
        match select(flat, gate.step()).await {
            Either::First(never) => never,
            Either::Second(snapshot) => snapshot,
        }
    };
    clock.run_until_ready(step, LIMIT);
    assert_eq!(
        log.take(),
        [
            on(0, A_OPEN),
            on(3000, B_OPEN),
            off(13_000, A_OPEN),
            off(22_000, B_OPEN)
        ]
    );
}

/// Runs one gate step for `ms`, then sends `interrupt` and lets the step
/// settle right away.
fn step_interrupted<R: MotorRelays>(
    clock: &sim::Clock,
    gate: &mut Gate<'_, R>,
    world: &World,
    controls: &Controls,
    log: &PinLog,
    ms: u64,
    interrupt: fn(&Controls),
) -> Snapshot {
    let mut step = Box::pin(step_with(gate, world, controls, log));
    assert!(
        clock
            .run_for(&mut step, Duration::from_millis(ms))
            .is_none()
    );
    interrupt(controls);
    clock.run_until_ready(step, IMMEDIATELY)
}

#[test]
fn a_leaf_stopped_before_its_end_is_not_taken_for_being_there() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, OPEN, OPEN, false).with_current_monitoring(LIMITS);
    // A really needs 17 s to close (not learned yet): when its 15 s are
    // up, the estimate says closed, but it still has 2 s to go.
    let world = World::new(
        LeafModel::directional(Leaf::A, 15_000, 17_000, true),
        LeafModel::new(Leaf::B, 15_000, true),
    );

    controls.close();
    // A started at 3 s, its estimate ran out at 18 s; stopped at 19 s.
    let stopped = step_interrupted(
        &clock,
        &mut gate,
        &world,
        &controls,
        &log,
        19_000,
        Controls::stop,
    );
    assert_ne!(
        stopped.leaf_a_position, CLOSED,
        "only an assumption, never confirmed"
    );
    assert_eq!(controls.cover_state(), CoverState::Open);
    log.take();

    // So the next close still drives it, until the current finds the end.
    controls.close();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    assert_eq!(settled, snapshot(CLOSED, CLOSED, false));
    assert_eq!(world.leaves.borrow()[0].position, 0);
    assert!(!controls.obstacle());
}

#[test]
fn after_interruptions_the_end_stop_is_not_taken_for_an_obstacle() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, CLOSED, CLOSED, false).with_current_monitoring(LIMITS);
    // A (configured 15 s both ways, nothing learned yet) really opens in
    // 10 s and closes in 20 s: every interrupted run in either direction
    // makes its estimate drift further from where it really is.
    let world = World::new(
        LeafModel::directional(Leaf::A, 10_000, 20_000, false),
        LeafModel::new(Leaf::B, 15_000, false),
    );

    controls.open();
    step_interrupted(
        &clock,
        &mut gate,
        &world,
        &controls,
        &log,
        5000,
        Controls::stop,
    );
    controls.close();
    step_interrupted(
        &clock,
        &mut gate,
        &world,
        &controls,
        &log,
        7000,
        Controls::stop,
    );
    // Really 30 % open, but by the estimate (+5 s, -4 s of 15 s) only 7 %.
    log.take();
    let t0 = clock.now_ms();

    controls.open();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    // A hits its end stop after 7 s, where the estimate still has 53 % to
    // go - but that much is within what the estimate may be off by now.
    assert!(!controls.obstacle());
    assert_eq!(settled, snapshot(OPEN, OPEN, false));
    // (It may start again 1 s after it stopped: the reverse pause.)
    assert!(log.take().contains(&off(t0 + 1000 + 7400, A_OPEN)));
}

#[test]
fn a_leaf_stopped_by_an_obstacle_is_placed_where_it_stalled() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, OPEN, OPEN, false).with_current_monitoring(LIMITS);
    let world = World::new(
        LeafModel::new(Leaf::A, 15_000, true),
        LeafModel::new(Leaf::B, 15_000, true),
    );
    world.obstacle(Leaf::B, 5000, Some(Direction::Closing));

    controls.close();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    // B stalled at 5 s, but the current only tripped at 5.4 s: its estimate
    // doesn't count the time it pressed against the obstacle (it would be
    // 8 off otherwise).
    assert!(controls.obstacle());
    assert_eq!(settled.leaf_b_position, world.real_position(Leaf::B));
    // A wasn't stalled: it really moved for all of its 2.4 s, then 2 s back
    // (each run's estimate rounds down, so it may be one off).
    assert!(
        settled
            .leaf_a_position
            .abs_diff(world.real_position(Leaf::A))
            <= 1
    );
}

#[test]
fn after_an_interruption_a_slow_leaf_is_looked_for_as_far_as_it_may_be() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, OPEN, OPEN, false).with_current_monitoring(LIMITS);
    // A really needs 20 s to close, not the configured 15 s (not learned).
    let world = World::new(
        LeafModel::directional(Leaf::A, 15_000, 20_000, true),
        LeafModel::new(Leaf::B, 15_000, true),
    );

    controls.close();
    // A closes from 3 s to 13 s: really half way, by the estimate 2/3.
    step_interrupted(
        &clock,
        &mut gate,
        &world,
        &controls,
        &log,
        13_000,
        Controls::stop,
    );
    log.take();
    let t0 = clock.now_ms();

    controls.close();
    let settled = clock.run_until_ready(step_with(&mut gate, &world, &controls, &log), LIMIT);
    // By the estimate 5 s + 1 s overrun to go, plus the usual 25 % (3.75 s):
    // not enough for the 10 s it really needs. Its drift since the stop
    // makes it look long enough to find the end stop.
    assert!(log.take().contains(&off(t0 + 3000 + 10_400, A_CLOSE)));
    assert_eq!(world.real_position(Leaf::A), CLOSED);
    assert_eq!(settled, snapshot(CLOSED, CLOSED, false));
}
