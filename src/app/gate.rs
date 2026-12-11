//! The gate over MQTT: executes inbound commands and publishes the state.
//! Which topic/payload means what is `app_core::mqtt`'s.

use app_core::mqtt::{Command, current_messages, output_messages, state_messages};
use gate_board::{Hooks, gate, outputs};
use mqtt_async_embedded::packet::QoS;

use crate::infra::mqtt_client;

/// What the gate calls when something changed.
pub const HOOKS: Hooks = Hooks {
    state_changed: publish_state,
    currents_measured: publish_currents,
};

/// Executes an MQTT command. Never blocks.
pub fn execute(command: Command) {
    command.apply(gate::controls());
    match command {
        // Doesn't go through the gate task (until it's used up), so publish
        // the new switch state right away.
        Command::SetBarrierBypass(_) => publish_state(),
        Command::SetOutput(output, on) => {
            outputs::set(output, on);
            publish_outputs();
        }
        _ => {}
    }
}

/// Publishes the current cover, wind-lock, barrier-bypass and obstacle state
/// (retained). Never blocks:
/// if MQTT is down the message is simply queued or dropped, and the full
/// state is republished on the next (re)connect anyway.
pub fn publish_state() {
    for (topic, payload) in state_messages(gate::controls()) {
        mqtt_client::publish(topic, payload.as_bytes(), QoS::AtLeastOnce, true);
    }
}

/// Publishes whether each spare output is on (retained). Never blocks.
pub fn publish_outputs() {
    for (topic, payload) in output_messages(outputs::states()) {
        mqtt_client::publish(topic, payload.as_bytes(), QoS::AtLeastOnce, true);
    }
}

/// Publishes both motor currents (not retained: a measurement, stale once
/// published) - only while the broker is connected, never queued. Never
/// blocks.
fn publish_currents() {
    if !mqtt_client::is_connected() {
        return;
    }
    for (topic, payload) in current_messages(gate::controls()) {
        mqtt_client::publish(topic, payload.as_bytes(), QoS::AtMostOnce, false);
    }
}
