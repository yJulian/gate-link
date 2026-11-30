//! Motor current measurement: one clamp-on current transformer per leaf,
//! read with ADC1, turned into an RMS current every window and handed to
//! the gate (see `gate_core::current` for what the gate does with it).
//!
//! Wiring, per leaf (SCT-013-005, 5 A -> 1 V RMS, burden built in; GPIO1 =
//! leaf A, GPIO2 = leaf B):
//!
//! ```text
//!   3V3 ──[10k]──┬──[10k]── GND      bias: 1.65 V, mid-range of the ADC
//!                ├──[10µF]── GND
//!                │
//!   clamp sleeve ┘
//!   clamp tip ─────[1k]──┬────── GPIO1 / GPIO2 (ADC1)
//!                        └─[470nF]── GND     (anti-alias, ~340 Hz: -1 % at 50 Hz)
//! ```
//!
//! The clamp goes around the motor's **common** wire, the one that carries
//! the current in both directions (the open and close wires each only carry
//! one direction, and with a capacitor-run motor not even all of it). At
//! 5 A the output swings 1.65 V ± 1.41 V, within the ADC's 11 dB range; a
//! stalled 230 V gate motor usually stays well below that.
//!
//! The firmware self-checks each clamp: one that reads current while its
//! motor is off (no bias circuit fitted, a floating pin) is ignored from
//! then on, and that leaf runs on time alone, as without monitoring.

use embassy_time::{Instant, Ticker, Timer};
use esp_hal::Blocking;
use esp_hal::analog::adc::{Adc, AdcCalCurve, AdcPin};
use esp_hal::peripherals::{ADC1, GPIO1, GPIO2};
use gate_core::{Leaf, RmsWindow, SensorCheck};
use log::warn;

use crate::physical::gate;
use crate::physical::gate_config::{
    CURRENT_IDLE_PAUSE, CURRENT_LIMITS, CURRENT_PUBLISH_EVERY, CURRENT_SAMPLE_PERIOD,
    CURRENT_WINDOW,
};

pub type ClampPin<P> = AdcPin<P, ADC1<'static>, AdcCalCurve<ADC1<'static>>>;

#[embassy_executor::task]
pub async fn task(
    mut adc: Adc<'static, ADC1<'static>, Blocking>,
    mut clamp_a: ClampPin<GPIO1<'static>>,
    mut clamp_b: ClampPin<GPIO2<'static>>,
) {
    let Some(limits) = CURRENT_LIMITS else {
        return;
    };
    let leaves = [Leaf::A, Leaf::B];
    let mut windows = [RmsWindow::new(); 2];
    let mut checks = [SensorCheck::new(); 2];
    let mut ticker = Ticker::every(CURRENT_SAMPLE_PERIOD);
    let mut count: u32 = 0;
    let mut was_running = false;

    loop {
        // Calibrated readings, in mV.
        windows[0].add(adc.read_blocking(&mut clamp_a));
        windows[1].add(adc.read_blocking(&mut clamp_b));

        if windows[0].len() >= CURRENT_WINDOW {
            let now = Instant::now();
            for (i, leaf) in leaves.into_iter().enumerate() {
                let ma = limits.ma(windows[i].take_rms_mv().unwrap_or(0));
                let trusted = !checks[i].is_faulty();
                if checks[i].sample(&limits, gate::energized(leaf), ma, now) {
                    gate::current_sample(leaf, ma);
                } else if trusted {
                    warn!(
                        "Leaf {leaf:?}: current clamp reads {ma} mA with the motor off - \
                         ignoring it, the leaf runs on time alone"
                    );
                }
            }

            let running = leaves.into_iter().any(gate::energized);
            count = count.wrapping_add(1);
            if (running && count.is_multiple_of(CURRENT_PUBLISH_EVERY)) || (was_running && !running)
            {
                gate::publish_currents();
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
