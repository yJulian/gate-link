//! The eight opto-isolated inputs, read as one port from the input expander
//! and wired to the gate (which input is what:
//! [`crate::board`]).
//!
//! The port is sampled every 10 ms while anything is going on, and what
//! each sample means - debounced presses for buttons and pulses, every
//! change of the light barriers, failing safe when the expander can't be
//! read - is `gate_core::InputBank`'s. Once nothing is in progress, the
//! task sleeps until the expander's interrupt says an input changed (or a
//! second has passed, to notice a dead expander too).

use embassy_futures::select::select;
use embassy_time::{Duration, Timer};
use esp_hal::gpio::Input;
use gate_core::InputBank;
use log::{info, warn};

use crate::board::{
    self, BARRIER_BYPASS, INPUT_KINDS, LIGHT_BARRIER1, LIGHT_BARRIER2, PUSH_BUTTON, RADIO,
    WIND_RESET, WIND_SENSOR,
};
use crate::{Hooks, gate};

const POLL_INTERVAL: Duration = Duration::from_millis(10);
/// Consecutive identical samples needed to accept a press or a release
/// (5 x 10ms = 50ms), so short spikes on long cables - e.g. induced by the
/// motors switching - don't count as a press.
const STABLE_SAMPLES: u8 = 5;
/// Failed reads in a row (5 x 10 ms) after which the light barriers count
/// as broken.
const FAIL_SAFE_AFTER: u8 = 5;
/// Longest sleep while nothing happens.
const IDLE_TIMEOUT: Duration = Duration::from_secs(1);

fn pressed(input: u8, hooks: Hooks) {
    let controls = gate::controls();
    match input {
        PUSH_BUTTON | RADIO => controls.impulse(),
        WIND_SENSOR => controls.wind_trigger(),
        WIND_RESET => controls.reset_wind_lock(),
        BARRIER_BYPASS => {
            // A press only ever arms it. The gate itself doesn't announce
            // that (until it's used up).
            controls.set_barrier_bypass(true);
            (hooks.state_changed)();
        }
        _ => {}
    }
}

fn level(input: u8, active: bool) {
    let controls = gate::controls();
    match input {
        LIGHT_BARRIER1 => controls.barrier1_set(active),
        LIGHT_BARRIER2 => controls.barrier2_set(active),
        _ => {}
    }
}

#[embassy_executor::task]
pub async fn task(mut interrupt: Input<'static>, hooks: Hooks) -> ! {
    let mut expander = board::inputs();
    let mut bank = InputBank::new(INPUT_KINDS, STABLE_SAMPLES, FAIL_SAFE_AFTER);
    let mut configured = false;
    let mut failing = false;

    loop {
        if !configured {
            configured = expander.configure_inputs().is_ok();
        }
        let port = match expander.read_inputs() {
            Ok(port) if configured => Some(port),
            _ => None,
        };
        if port.is_none() != failing {
            failing = port.is_none();
            if failing {
                warn!("Input expander unreachable - light barriers count as broken");
            } else {
                info!("Input expander reachable again");
            }
        }

        let events = bank.sample(port);
        for input in 0..8 {
            if events.pressed & 1 << input != 0 {
                pressed(input, hooks);
            }
            if events.changed & 1 << input != 0 {
                level(input, events.active & 1 << input != 0);
            }
        }

        if bank.is_settled() {
            // The read above cleared the interrupt: it's low again only
            // once an input changes.
            select(interrupt.wait_for_low(), Timer::after(IDLE_TIMEOUT)).await;
        } else {
            Timer::after(POLL_INTERVAL).await;
        }
    }
}
