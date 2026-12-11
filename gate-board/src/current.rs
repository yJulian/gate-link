//! Motor current measurement: one hall-effect current sensor per leaf,
//! read with ADC1, turned into an RMS current every window and handed to
//! the gate (see `gate_core::current` for what the gate does with it).
//!
//! On the gate-link board (per motor, M1 = leaf A on GPIO0, M2 = leaf B on
//! GPIO1): an ACS724-20AB (U15/U16, 5 V, ±20 A, 100 mV/A around 2.5 V) in
//! the motor's **common** wire - the one that carries the current in both
//! directions - then a 10k/10k divider and 10 nF to the ADC: 1.25 V
//! ± 50 mV/A, within the ADC's 11 dB range up to well over 20 A peak.
//! The RMS is taken around each window's own mean, so the exact zero
//! point (it follows the 5 V rail) doesn't matter.
//!
//! The firmware self-checks each sensor: one that reads current while its
//! motor is off is ignored from then on, and that leaf runs on time alone,
//! as without monitoring.

use embassy_time::{Instant, Ticker, Timer};
use esp_hal::Blocking;
use esp_hal::analog::adc::{Adc, AdcCalCurve, AdcChannel, AdcPin};
use esp_hal::peripherals::{ADC1, GPIO0, GPIO1};
use gate_core::{Leaf, RmsWindow, SensorCheck};
use log::warn;

use crate::Hooks;
use crate::gate;
use crate::gate_config::{
    CURRENT_IDLE_PAUSE, CURRENT_LIMITS, CURRENT_PUBLISH_EVERY, CURRENT_SAMPLE_PERIOD,
    CURRENT_WINDOW,
};

pub type SensorPin<P> = AdcPin<P, ADC1<'static>, AdcCalCurve<ADC1<'static>>>;

/// One calibrated reading, in mV.
fn read<P: AdcChannel>(
    adc: &mut Adc<'static, ADC1<'static>, Blocking>,
    pin: &mut SensorPin<P>,
) -> u16 {
    loop {
        match adc.read_oneshot(pin) {
            Ok(mv) => return mv,
            Err(nb::Error::WouldBlock) => {}
            Err(nb::Error::Other(())) => return 0,
        }
    }
}

#[embassy_executor::task]
pub async fn task(
    mut adc: Adc<'static, ADC1<'static>, Blocking>,
    mut sensor_a: SensorPin<GPIO0<'static>>,
    mut sensor_b: SensorPin<GPIO1<'static>>,
    hooks: Hooks,
) {
    let Some(limits) = CURRENT_LIMITS else {
        return;
    };
    let controls = gate::controls();
    let leaves = [Leaf::A, Leaf::B];
    let mut windows = [RmsWindow::new(); 2];
    let mut checks = [SensorCheck::new(); 2];
    let mut ticker = Ticker::every(CURRENT_SAMPLE_PERIOD);
    let mut count: u32 = 0;
    let mut was_running = false;

    loop {
        windows[0].add(read(&mut adc, &mut sensor_a));
        windows[1].add(read(&mut adc, &mut sensor_b));

        if windows[0].len() >= CURRENT_WINDOW {
            let now = Instant::now();
            for (i, leaf) in leaves.into_iter().enumerate() {
                let ma = limits.ma(windows[i].take_rms_mv().unwrap_or(0));
                let trusted = !checks[i].is_faulty();
                if checks[i].sample(&limits, controls.energized(leaf), ma, now) {
                    controls.current_sample(leaf, ma);
                } else if trusted {
                    warn!(
                        "Leaf {leaf:?}: current sensor reads {ma} mA with the motor off - \
                         ignoring it, the leaf runs on time alone"
                    );
                }
            }

            let running = leaves.into_iter().any(|leaf| controls.energized(leaf));
            count = count.wrapping_add(1);
            if (running && count.is_multiple_of(CURRENT_PUBLISH_EVERY)) || (was_running && !running)
            {
                (hooks.currents_measured)();
            }
            was_running = running;
            if !running {
                Timer::after(CURRENT_IDLE_PAUSE).await;
                ticker.reset();
            }
        }
        ticker.next().await;
    }
}
