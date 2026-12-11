//! Glue around `gate_core`: the one static [`Controls`] instance, flash
//! persistence, the gate task and the warning light task. All control logic (leaf sequencing, impulse cycle, light
//! barriers and their bypass, wind lock, when the warning light blinks)
//! lives in the hardware-independent `gate-core` crate, where it's
//! unit-tested.

use gate_core::storage::{GateState, LearnedTravelTimes};
use gate_core::{Controls, Gate, LeafTiming, Motor, PowerDirection};
use log::warn;

use crate::Hooks;
use crate::board::OutputPin;
use crate::gate_config::{
    CURRENT_LIMITS, END_STOP_OVERRUN, REVERSE_PAUSE, WARNING_LIGHT_HALF_PERIOD,
};
use crate::storage::{self, SharedFlash};

/// A leaf's power and direction relay (see [`crate::board`]).
pub type Relays = PowerDirection<OutputPin>;

pub struct MotorSettings {
    /// Already released - the output expander is taken over first thing
    /// (`take_over_outputs`), so the relays are off while the rest of the system boots.
    pub relays: Relays,
    pub timing: LeafTiming,
    pub initial_position: u8, // 0..255, restored from flash so a reboot resumes where it left off
}

static CONTROLS: Controls = Controls::new();

/// The gate's controls and state, for the inputs and the network side.
pub fn controls() -> &'static Controls {
    &CONTROLS
}

/// Blinks the warning light while the gate moves or the barrier bypass is
/// armed (see `gate_core::warning_light`).
#[embassy_executor::task]
pub async fn warning_light_task(pin: OutputPin) -> ! {
    gate_core::warning_light(&CONTROLS, pin, WARNING_LIGHT_HALF_PERIOD).await
}

fn motor(settings: MotorSettings) -> Motor<Relays> {
    Motor::new(
        settings.relays,
        settings.timing,
        END_STOP_OVERRUN,
        REVERSE_PAUSE,
        settings.initial_position,
    )
}

/// Runs the gate forever, persisting position/wind lock to flash after every
/// command whenever they changed - so a power loss never loses track of where
/// the gate was or whether the wind lock was engaged - and likewise the
/// travel times learned from the motor current.
#[embassy_executor::task]
pub async fn task(
    leaf_a: MotorSettings,
    leaf_b: MotorSettings,
    flash: &'static SharedFlash,
    initial_wind_locked: bool,
    hooks: Hooks,
) {
    let mut gate = Gate::new(
        &CONTROLS,
        motor(leaf_a),
        motor(leaf_b),
        initial_wind_locked,
        hooks.state_changed,
    );
    if let Some(limits) = CURRENT_LIMITS {
        gate = gate.with_current_monitoring(limits);
        if let Some(times) = storage::load::<LearnedTravelTimes>(&mut *flash.lock().await).await {
            gate = gate.with_travel_times(times.into());
        }
    }
    // What's in flash right now, so unchanged state isn't rewritten.
    let mut saved = GateState::from(gate.snapshot());
    let mut saved_times = LearnedTravelTimes::from(gate.travel_times());

    loop {
        let state = GateState::from(gate.step().await);
        if state != saved {
            match storage::save(&mut *flash.lock().await, &state).await {
                Ok(()) => saved = state,
                Err(err) => warn!("Failed to persist gate state: {err:?}"),
            }
        }
        let times = LearnedTravelTimes::from(gate.travel_times());
        if times != saved_times {
            match storage::save(&mut *flash.lock().await, &times).await {
                Ok(()) => saved_times = times,
                Err(err) => warn!("Failed to persist learned travel times: {err:?}"),
            }
        }
    }
}
