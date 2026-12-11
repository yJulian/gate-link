//! Bringing the board up: the one place the two firmwares hand their
//! peripherals to.

use alloc::boxed::Box;
use core::ffi::c_void;

use embassy_executor::Spawner;
use esp_hal::analog::adc::{Adc, AdcCalCurve, AdcConfig, Attenuation};
use esp_hal::gpio::{Input, InputConfig};
use esp_hal::i2c::master::{Config as I2cConfig, I2c, SoftwareTimeout};
use esp_hal::peripherals::{ADC1, GPIO0, GPIO1, GPIO3, GPIO8, GPIO10, I2C0};
use esp_hal::time::{Duration, Instant, Rate};
use esp_radio_rtos_driver::{max_task_priority, task_create};
use esp_rtos::embassy::Executor;
use gate_core::PowerDirection;
use gate_core::storage::GateState;
use log::error;

use crate::storage::{self, SharedFlash};
use crate::{Hooks, board, current, gate, gate_config, inputs};

/// What [`start`] needs, apart from the expanders (see [`crate::board`]).
pub struct BoardPins {
    pub input_interrupt: GPIO3<'static>,
    pub current_a: GPIO0<'static>,
    pub current_b: GPIO1<'static>,
    pub adc: ADC1<'static>,
}

/// Brings up I2C and takes over the output expander: every relay and triac
/// off. To be called first thing after reset: the expander keeps its state
/// across a reset of the chip, so until then whatever was on stays on.
/// Without it there is no local control at all, so this keeps trying.
pub fn take_over_outputs(i2c: I2C0<'static>, sda: GPIO8<'static>, scl: GPIO10<'static>) {
    let i2c = I2c::new(
        i2c,
        I2cConfig::default()
            .with_frequency(Rate::from_khz(400))
            .with_software_timeout(SoftwareTimeout::Transaction(Duration::from_millis(10))),
    )
    .expect("I2C config")
    .with_sda(sda)
    .with_scl(scl);
    board::install_bus(i2c);
    while let Err(err) = board::OUTPUTS.init() {
        error!("Output expander unreachable: {err:?} - retrying");
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(100) {}
    }
}

/// For all the gate's tasks, the deepest of which writes to the flash.
const STACK_SIZE: usize = 12 * 1024;

struct Resources {
    pins: BoardPins,
    flash: &'static SharedFlash,
    hooks: Hooks,
}

/// Starts local gate control: the gate itself (position and wind lock
/// restored from flash), the warning light, the inputs and the motor
/// current measurement. From then on push button, radio remote, wind guard
/// and light barriers work, whatever the rest of the firmware does.
///
/// All of it runs in a thread of its own, above every other: the Wi-Fi driver
/// computes a network's key for more than a second when it connects, and so
/// does the cryptography of Matter, and neither a light barrier nor an end
/// stop must wait for that. The gate's tasks only ever compute for a moment.
/// The heap and `esp_rtos` must be up.
pub fn start(pins: BoardPins, flash: &'static SharedFlash, hooks: Hooks) {
    let resources = Box::into_raw(Box::new(Resources { pins, flash, hooks }));
    // SAFETY: `thread` takes the box over, and it's never deleted.
    unsafe {
        task_create(
            "gate",
            thread,
            resources.cast(),
            max_task_priority(),
            None,
            STACK_SIZE,
        );
    }
}

extern "C" fn thread(resources: *mut c_void) {
    // SAFETY: from `start`, for this one call.
    let resources = *unsafe { Box::from_raw(resources.cast::<Resources>()) };
    crate::mk_static!(Executor, Executor::new())
        .run(|spawner| spawner.spawn(start_tasks(spawner, resources).unwrap()));
}

#[embassy_executor::task]
async fn start_tasks(spawner: Spawner, resources: Resources) {
    let Resources { pins, flash, hooks } = resources;
    let state = storage::load::<GateState>(&mut *flash.lock().await)
        .await
        .unwrap_or_default();

    let relays = |power, direction| {
        PowerDirection::new(
            board::OUTPUTS.pin(power),
            board::OUTPUTS.pin(direction),
            gate_config::DIRECTION_RELAY_ENERGIZED_FOR,
            gate_config::RELAY_SETTLE,
        )
    };
    let leaf_a = gate::MotorSettings {
        relays: relays(board::M1_PWR, board::M1_DIR),
        timing: gate_config::LEAF_A,
        initial_position: state.leaf_a_position,
    };
    let leaf_b = gate::MotorSettings {
        relays: relays(board::M2_PWR, board::M2_DIR),
        timing: gate_config::LEAF_B,
        initial_position: state.leaf_b_position,
    };
    spawner.spawn(gate::task(leaf_a, leaf_b, flash, state.wind_locked, hooks).unwrap());
    spawner.spawn(gate::warning_light_task(board::OUTPUTS.pin(board::SSR1)).unwrap());

    // INT_IN has its own pull-up on the board.
    let interrupt = Input::new(pins.input_interrupt, InputConfig::default());
    spawner.spawn(inputs::task(interrupt, hooks).unwrap());

    // Motor current sensors on ADC1 (11 dB: 0..~2.5 V, curve-calibrated to mV).
    let mut adc_config = AdcConfig::new();
    let sensor_a =
        adc_config.enable_pin_with_cal::<_, AdcCalCurve<_>>(pins.current_a, Attenuation::_11dB);
    let sensor_b =
        adc_config.enable_pin_with_cal::<_, AdcCalCurve<_>>(pins.current_b, Attenuation::_11dB);
    let adc = Adc::new(pins.adc, adc_config);
    spawner.spawn(current::task(adc, sensor_a, sensor_b, hooks).unwrap());
}
