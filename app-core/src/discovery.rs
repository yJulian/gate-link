//! Home Assistant MQTT Discovery configs, so the gate, its wind-lock sensor,
//! the wind-lock-reset button, the light barrier bypass switch, the obstacle
//! sensor, the two motor currents and the spare outputs show up as entities
//! without manual YAML.
//!
//! <https://www.home-assistant.io/integrations/mqtt/#mqtt-discovery>

use alloc::vec::Vec;

use serde::Serialize;

use crate::mqtt::*;

#[derive(Serialize, Clone, Copy)]
struct Device {
    identifiers: [&'static str; 1],
    name: &'static str,
    manufacturer: &'static str,
    model: &'static str,
    sw_version: &'static str,
}

#[derive(Serialize)]
struct CoverConfig {
    name: &'static str,
    unique_id: &'static str,
    device_class: &'static str,
    command_topic: &'static str,
    state_topic: &'static str,
    payload_open: &'static str,
    payload_close: &'static str,
    payload_stop: &'static str,
    state_open: &'static str,
    state_opening: &'static str,
    state_closed: &'static str,
    state_closing: &'static str,
    device: Device,
}

#[derive(Serialize)]
struct BinarySensorConfig {
    name: &'static str,
    unique_id: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    device_class: Option<&'static str>,
    state_topic: &'static str,
    payload_on: &'static str,
    payload_off: &'static str,
    device: Device,
}

#[derive(Serialize)]
struct SensorConfig {
    name: &'static str,
    unique_id: &'static str,
    device_class: &'static str,
    unit_of_measurement: &'static str,
    state_class: &'static str,
    state_topic: &'static str,
    device: Device,
}

#[derive(Serialize)]
struct ButtonConfig {
    name: &'static str,
    unique_id: &'static str,
    command_topic: &'static str,
    payload_press: &'static str,
    device: Device,
}

#[derive(Serialize)]
struct SwitchConfig {
    name: &'static str,
    unique_id: &'static str,
    command_topic: &'static str,
    state_topic: &'static str,
    payload_on: &'static str,
    payload_off: &'static str,
    device: Device,
}

fn json(config: &impl Serialize) -> Vec<u8> {
    // Serializing these plain structs of strings can't fail.
    serde_json::to_vec(config).unwrap()
}

/// Every discovery `(topic, payload)` to publish retained: the gate cover,
/// the wind-lock sensor, the barrier bypass switch, the wind-lock reset
/// button, the obstacle sensor, both motor currents, the spare outputs, and
/// an empty payload
/// that removes the retired spare-input sensor.
/// `sw_version` is shown as the device's firmware version in HA.
pub fn configs(sw_version: &'static str) -> Vec<(&'static str, Vec<u8>)> {
    let device = Device {
        identifiers: [NODE_ID],
        name: "Gate",
        manufacturer: "mqtt_gate",
        model: "gate-link (ESP32-C3)",
        sw_version,
    };

    let cover = CoverConfig {
        name: "gate",
        unique_id: "mqtt_gate_cover",
        device_class: "gate",
        command_topic: COVER_COMMAND_TOPIC,
        state_topic: COVER_STATE_TOPIC,
        payload_open: OPEN_PAYLOAD,
        payload_close: CLOSE_PAYLOAD,
        payload_stop: STOP_PAYLOAD,
        state_open: OPEN_STATE,
        state_opening: OPENING_STATE,
        state_closed: CLOSED_STATE,
        state_closing: CLOSING_STATE,
        device,
    };

    let wind = BinarySensorConfig {
        name: "Wind Monitor Input",
        unique_id: "mqtt_gate_wind",
        device_class: Some("safety"),
        state_topic: WIND_STATE_TOPIC,
        payload_on: ON_PAYLOAD,
        payload_off: OFF_PAYLOAD,
        device,
    };

    // Arms the one-shot light barrier bypass (see
    // `gate_core::Controls::set_barrier_bypass`); turns itself off again
    // after the next movement.
    let barrier_bypass = SwitchConfig {
        name: "Light Barrier Bypass",
        unique_id: "mqtt_gate_barrier_bypass",
        command_topic: BARRIER_BYPASS_COMMAND_TOPIC,
        state_topic: BARRIER_BYPASS_STATE_TOPIC,
        payload_on: ON_PAYLOAD,
        payload_off: OFF_PAYLOAD,
        device,
    };

    // Clears the wind lock (see `gate_core::Controls::reset_wind_lock`)
    // without commanding any gate movement itself.
    let reset_anemometer = ButtonConfig {
        name: "Reset Windmonitor",
        unique_id: "mqtt_gate_reset_anemometer",
        command_topic: BUTTON_COMMAND_TOPIC,
        payload_press: RESET_WIND_LOCK_PAYLOAD,
        device,
    };

    // Set when the motor current stopped a movement away from the ends
    // (see `gate_core::Controls::obstacle`); cleared by the next movement.
    let obstacle = BinarySensorConfig {
        name: "Obstacle",
        unique_id: "mqtt_gate_obstacle",
        device_class: Some("problem"),
        state_topic: OBSTACLE_STATE_TOPIC,
        payload_on: ON_PAYLOAD,
        payload_off: OFF_PAYLOAD,
        device,
    };

    let current = |name, unique_id, state_topic| SensorConfig {
        name,
        unique_id,
        device_class: "current",
        unit_of_measurement: "A",
        state_class: "measurement",
        state_topic,
        device,
    };
    let current_a = current(
        "Motor Current Leaf A",
        "mqtt_gate_current_a",
        CURRENT_A_STATE_TOPIC,
    );
    let current_b = current(
        "Motor Current Leaf B",
        "mqtt_gate_current_b",
        CURRENT_B_STATE_TOPIC,
    );

    // The spare triac outputs SSR2..SSR4.
    const OUTPUT_NAMES: [&str; 3] = ["Output 2", "Output 3", "Output 4"];
    const OUTPUT_IDS: [&str; 3] = [
        "mqtt_gate_output2",
        "mqtt_gate_output3",
        "mqtt_gate_output4",
    ];
    let outputs = Output::ALL.map(|output| {
        let i = output.index();
        let config = SwitchConfig {
            name: OUTPUT_NAMES[i],
            unique_id: OUTPUT_IDS[i],
            command_topic: OUTPUT_COMMAND_TOPICS[i],
            state_topic: OUTPUT_STATE_TOPICS[i],
            payload_on: ON_PAYLOAD,
            payload_off: OFF_PAYLOAD,
            device,
        };
        (OUTPUT_CONFIG_TOPICS[i], json(&config))
    });

    let mut configs = alloc::vec![
        (COVER_CONFIG_TOPIC, json(&cover)),
        (WIND_CONFIG_TOPIC, json(&wind)),
        // An empty retained config removes the old spare-input entity from HA.
        (SPARE_INPUT_CONFIG_TOPIC, Vec::new()),
        (BARRIER_BYPASS_CONFIG_TOPIC, json(&barrier_bypass)),
        (BUTTON_CONFIG_TOPIC, json(&reset_anemometer)),
        (OBSTACLE_CONFIG_TOPIC, json(&obstacle)),
        (CURRENT_A_CONFIG_TOPIC, json(&current_a)),
        (CURRENT_B_CONFIG_TOPIC, json(&current_b)),
    ];
    configs.extend(outputs);
    configs
}

#[cfg(test)]
mod tests;
