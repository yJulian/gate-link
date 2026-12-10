//! Installation-specific gate timing. Everything here is a compile-time
//! constant - edit and rebuild to tune the gate to the physical leaves.
//!
//! On every OPEN/CLOSE command each leaf independently waits its
//! `*_initial_delay`, then runs for (at most) its `*_duration` plus
//! [`END_STOP_OVERRUN`]. A leaf starting from somewhere mid-travel only runs
//! for the remaining fraction of its duration (plus the overrun), but still
//! waits its full initial delay, so the order the leaves move in is always
//! preserved - which matters for overlapping leaves that must close in a
//! fixed order.
//!
//! Which relays drive leaf A and leaf B is the board's (`physical::board`);
//! the logic using these values lives (unit-tested) in the `gate-core`
//! crate.

use embassy_time::Duration;
use gate_core::{CurrentLimits, Direction, LeafTiming};

/// Leaf A: opens first, closes second.
pub const LEAF_A: LeafTiming = LeafTiming {
    open_initial_delay: Duration::from_secs(0),
    open_duration: Duration::from_secs(15),
    close_initial_delay: Duration::from_secs(3),
    close_duration: Duration::from_secs(15),
};

/// Leaf B: opens second, closes first.
pub const LEAF_B: LeafTiming = LeafTiming {
    open_initial_delay: Duration::from_secs(3),
    open_duration: Duration::from_secs(15),
    close_initial_delay: Duration::from_secs(0),
    close_duration: Duration::from_secs(15),
};

/// Extra run time added to every movement, so a leaf reliably reaches its
/// physical end stop despite the position being only a time-based estimate.
pub const END_STOP_OVERRUN: Duration = Duration::from_secs(1);

/// Minimum time a motor stays de-energized before it may be started again
/// (in particular in the opposite direction), to protect motors and relays
/// from an instant reversal under load.
pub const REVERSE_PAUSE: Duration = Duration::from_millis(1000);

/// Which way a motor runs while its direction relay is energized (on the
/// DIR2 terminal, J7.2/J8.2); the other way is DIR1 (J7.1/J8.1), the
/// relay's rest contact. Wire the motors to match: here the close winding
/// to DIR2, the open winding to DIR1, the common wire to COM.
pub const DIRECTION_RELAY_ENERGIZED_FOR: Direction = Direction::Closing;

/// The gap between switching a motor's power relay and its direction relay
/// (either way round), so the direction relay never switches under load:
/// the G5Q relays take up to 10 ms to operate and 5 ms to release, and an
/// arc dies at the next zero crossing (10 ms at 50 Hz) - with margin.
pub const RELAY_SETTLE: Duration = Duration::from_millis(100);

/// The warning light is on for this long, then off for this long, while
/// blinking.
pub const WARNING_LIGHT_HALF_PERIOD: Duration = Duration::from_millis(500);

/// Motor current monitoring with one hall-effect current sensor per leaf
/// (in the motor's common wire), see `physical::current`.
/// A sustained rise in current near the end of the travel is the end stop:
/// the leaf stops there and its position is corrected; anywhere else it is
/// an obstacle: both leaves stop and back off. `None` runs on time alone.
///
/// The thresholds are relative to each leaf's own running current, learned
/// as it moves, so they rarely need tuning. Likewise each leaf's real
/// travel time per direction is learned from whole travels between two
/// end stops (and kept in flash): the `LEAF_A`/`LEAF_B` durations above
/// only need to be within -40 %/+40 % of the truth, and a leaf that is
/// faster or slower than set still finds its end stops. Watch the "Motor Current Leaf
/// A/B" sensors in Home Assistant during a few runs to check them: running
/// current, the peak at the end stop, and how long the inrush lasts.
pub const CURRENT_LIMITS: Option<CurrentLimits> = Some(CurrentLimits {
    // ACS724-20AB at 5 V: 100 mV/A, halved by the 10k/10k divider to the
    // ADC: 50 mV/A.
    ma_per_volt: 20_000,
    inrush_blanking: Duration::from_millis(1500),
    rise_percent: 140,
    min_trip_ma: 400,
    max_ma: 4000,
    hold: Duration::from_millis(400),
    rms_window: CURRENT_RMS_WINDOW,
    end_zone_percent: 20,
    uncalibrated_end_zone_percent: 40,
    max_end_zone_percent: 60,
    end_search_percent: 25,
    obstacle_reverse: Duration::from_secs(2),
    // Above the ADC noise (a few mV RMS, at 50 mV/A some 100 mA): check
    // what the sensors read with the motors off in Home Assistant.
    idle_max_ma: 250,
    idle_fault_after: Duration::from_secs(2),
});

/// Current sampling: every `CURRENT_SAMPLE_PERIOD` both sensors are read once,
/// and every `CURRENT_RMS_WINDOW` (5 mains periods at 50 Hz) of samples
/// makes one RMS value. 500 Hz puts 10 evenly spaced samples into every
/// 50 Hz period, which gives the RMS of the fundamental exactly (any phase).
pub const CURRENT_SAMPLE_PERIOD: Duration = Duration::from_millis(2);
pub const CURRENT_RMS_WINDOW: Duration = Duration::from_millis(100);
pub const CURRENT_WINDOW: u32 =
    (CURRENT_RMS_WINDOW.as_ticks() / CURRENT_SAMPLE_PERIOD.as_ticks()) as u32;
/// With both motors off, only one window is measured per this pause plus
/// the window (for the sensor self-check), so the CPU can sleep. A motor
/// start is noticed this much later at most - well within the inrush
/// blanking, during which the current is ignored anyway.
pub const CURRENT_IDLE_PAUSE: Duration = Duration::from_millis(900);

/// While a motor runs, the currents are published every this many windows
/// (here: once a second), and once more when both motors are off again.
pub const CURRENT_PUBLISH_EVERY: u32 = 10;
