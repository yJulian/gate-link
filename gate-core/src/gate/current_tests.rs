//! Gate scenarios with motor current monitoring. A small physical model of
//! the two leaves runs beside the gate on the simulated clock: it moves each
//! leaf while its relay is energized (at its *real* speed, which may differ
//! from the configured run time) and reports a motor current every 100 ms,
//! the way the firmware's clamp measurement does - inrush after a start,
//! running current while moving, stall current against an end stop or an
//! obstacle.

use std::cell::RefCell;

use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, Timer};

use super::tests::{A_CLOSE, A_OPEN, B_CLOSE, B_OPEN, CLOSED, LIMIT, OPEN, gate, snapshot};
use super::*;
use crate::current::CurrentLimits;
use crate::motor::LeafTiming;
use crate::sim::{self, PinLog, off, on};

const LIMITS: CurrentLimits = CurrentLimits {
    ma_per_volt: 5000,
    inrush_blanking: Duration::from_millis(1500),
    rise_percent: 140,
    min_trip_ma: 400,
    max_ma: 4000,
    hold: Duration::from_millis(400),
    end_zone_percent: 20,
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
async fn step_with<P: OutputPin<Error = Infallible>>(
    gate: &mut Gate<'_, P>,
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
            off(5400, A_CLOSE),
            off(5400, B_CLOSE),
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
) -> Gate<'c, crate::sim::MockPin> {
    let a = Motor::new(
        log.pin(A_OPEN),
        log.pin(A_CLOSE),
        SHORT_A,
        Duration::from_secs(1),
        Duration::from_secs(1),
        position,
    );
    let b = Motor::new(
        log.pin(B_OPEN),
        log.pin(B_CLOSE),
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
