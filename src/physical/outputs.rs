//! The spare triac outputs SSR2..SSR4, switched from Home Assistant (see
//! `app_core::mqtt::Output`). They start off after every boot and their
//! state is published (retained) after each change and every reconnect.

use app_core::mqtt::{Output, output_messages};
use embedded_hal::digital::OutputPin as _;
use mqtt_async_embedded::packet::QoS;

use crate::infra::mqtt_client;
use crate::physical::board::{OUTPUTS, SPARE_SSRS};

fn pin(output: Output) -> u8 {
    SPARE_SSRS[output.index()]
}

/// Switches `output` and publishes its new state. Never blocks.
pub fn set(output: Output, on: bool) {
    let Ok(()) = OUTPUTS.pin(pin(output)).set_state(on.into());
    publish_state();
}

/// Publishes whether each output is on (retained). Never blocks.
pub fn publish_state() {
    let levels = OUTPUTS.levels();
    let on = Output::ALL.map(|output| levels & 1 << pin(output) != 0);
    for (topic, payload) in output_messages(on) {
        mqtt_client::publish(topic, payload.as_bytes(), QoS::AtLeastOnce, true);
    }
}
