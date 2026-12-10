//! The gate on the gate-link board's relays: per leaf a power relay feeding
//! a changeover direction relay ([`PowerDirection`]). The direction relay
//! must never switch under load, and the power relay only closes once the
//! direction relay has settled.

use embassy_time::{Duration, Instant};

use super::tests::{CLOSED, LEAF_A, LEAF_B, LIMIT, OPEN, OVERRUN, REVERSE_PAUSE, snapshot};
use super::*;
use crate::relays::PowerDirection;
use crate::sim::{self, MockPin, PinLog, Switch, off, on};

const SETTLE: Duration = Duration::from_millis(100);

const A_PWR: &str = "A_pwr";
const A_DIR: &str = "A_dir";
const B_PWR: &str = "B_pwr";
const B_DIR: &str = "B_dir";

/// The direction relays are energized for closing.
fn gate<'c>(
    controls: &'c Controls,
    log: &PinLog,
    a_position: u8,
    b_position: u8,
) -> Gate<'c, PowerDirection<MockPin>> {
    let relays =
        |pwr, dir| PowerDirection::new(log.pin(pwr), log.pin(dir), Direction::Closing, SETTLE);
    let a = Motor::new(
        relays(A_PWR, A_DIR),
        LEAF_A,
        OVERRUN,
        REVERSE_PAUSE,
        a_position,
    );
    let b = Motor::new(
        relays(B_PWR, B_DIR),
        LEAF_B,
        OVERRUN,
        REVERSE_PAUSE,
        b_position,
    );
    Gate::new(controls, a, b, false, || {})
}

/// Per leaf: a direction relay switches only while the power relay has
/// been open for `SETTLE`, and the power relay closes only `SETTLE` after
/// the direction relay last switched.
fn assert_never_switched_under_load(switches: &[Switch]) {
    for (pwr, dir) in [(A_PWR, A_DIR), (B_PWR, B_DIR)] {
        let (mut powered, mut power_off_at, mut dir_at) = (false, 0, 0);
        for s in switches {
            if s.pin == dir {
                assert!(!powered, "{dir} switched under load at {} ms", s.at_ms);
                assert!(
                    s.at_ms >= power_off_at + 100,
                    "{dir} switched at {} ms",
                    s.at_ms
                );
                dir_at = s.at_ms;
            } else if s.pin == pwr {
                if s.on {
                    assert!(s.at_ms >= dir_at + 100, "{pwr} closed at {} ms", s.at_ms);
                } else {
                    power_off_at = s.at_ms;
                }
                powered = s.on;
            }
        }
    }
}

#[test]
fn closing_energizes_the_direction_relays_first_and_releases_them_when_idle() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, CLOSED, CLOSED);
    clock.advance(Duration::from_secs(1));

    // Opening is the direction relay's rest position: power right away.
    controls.open();
    assert_eq!(
        clock.run_until_ready(gate.step(), LIMIT),
        snapshot(OPEN, OPEN, false)
    );
    controls.close();
    assert_eq!(
        clock.run_until_ready(gate.step(), LIMIT),
        snapshot(CLOSED, CLOSED, false)
    );
    // Idle again: the direction relays drop out.
    let mut idle = Box::pin(gate.step());
    assert!(clock.run_for(&mut idle, Duration::from_secs(1)).is_none());

    let switches = log.take();
    assert_eq!(
        switches,
        [
            on(1000, A_PWR),
            on(4000, B_PWR),
            off(17000, A_PWR),
            off(20000, B_PWR),
            // B: the reverse pause, then its direction relay, then power.
            on(21000, B_DIR),
            on(21100, B_PWR),
            on(23000, A_DIR),
            on(23100, A_PWR),
            off(37100, B_PWR),
            off(39100, A_PWR),
            // Released once the gate is idle, each once its power relay
            // has certainly opened.
            off(39100, B_DIR),
            off(39200, A_DIR),
        ]
    );
    assert_never_switched_under_load(&switches);
    assert!(!log.any_high());
}

#[test]
fn reversing_cuts_the_power_before_the_direction_relay_drops_out() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, OPEN, OPEN);
    clock.advance(Duration::from_secs(1));

    controls.close();
    let mut step = Box::pin(gate.step());
    assert!(clock.run_for(&mut step, Duration::from_secs(5)).is_none());
    controls.open();
    let pending = clock.run_until_ready(step, Duration::from_ticks(0));
    assert_eq!(pending.leaf_a_position, 255 - 32);
    let opened = clock.run_until_ready(gate.step(), LIMIT);
    assert_eq!(opened, snapshot(OPEN, OPEN, false));

    let switches = log.take();
    assert_eq!(
        switches,
        [
            on(1000, B_DIR),
            on(1100, B_PWR),
            on(4000, A_DIR),
            on(4100, A_PWR),
            off(6000, A_PWR),
            off(6000, B_PWR),
            // After the reverse pause: the direction relay drops out, then
            // the power relay closes for opening.
            off(7000, A_DIR),
            on(7100, A_PWR),
            off(9000, B_DIR),
            on(9100, B_PWR),
            off(7100 + 15000 * 32 / 255 + 1000, A_PWR),
            off(9100 + 15000 * 83 / 255 + 1000, B_PWR),
        ]
    );
    assert_never_switched_under_load(&switches);
}

#[test]
fn relays_taken_over_at_boot_settle_before_the_first_start() {
    let clock = sim::reset_clock();
    let log = PinLog::new();
    let controls = Controls::new();
    let mut gate = gate(&controls, &log, CLOSED, CLOSED);

    // A command right at boot: the relays may have been energized before
    // the reset, so nothing switches until they've certainly dropped out.
    controls.open();
    let mut step = Box::pin(gate.step());
    assert!(
        clock
            .run_for(&mut step, Duration::from_millis(500))
            .is_none()
    );
    assert_eq!(log.take(), [on(100, A_PWR)]);
    assert_eq!(Instant::now().as_millis(), 500);
}
