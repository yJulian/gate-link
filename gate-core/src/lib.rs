//! Hardware-independent gate control logic.
//!
//! Everything that decides *when which relay switches* lives here, generic
//! over `embedded_hal::digital::OutputPin` and free of any ESP32/Wi-Fi/MQTT
//! dependency - so it builds for the firmware target and also runs as plain
//! `cargo test` on the host (see `.cargo/config.toml` alias `test-core`),
//! with embassy-time's mock driver standing in for the hardware clock.
//!
//! The `gate-board` crate only adds the glue to the hardware: the static
//! [`Controls`] instance, the relays, inputs and sensors, and flash access.

#![cfg_attr(not(test), no_std)]

mod current;
mod debounce;
pub mod expander;
mod gate;
mod inputs;
mod motor;
mod outputs;
mod relays;
pub mod storage;
mod warning_light;

#[cfg(test)]
mod sim;

pub use current::{CurrentLimits, RmsWindow, SensorCheck};
pub use debounce::Debouncer;
pub use gate::{Controls, CoverState, Gate, GateCommand, Leaf, Snapshot, TravelTimes};
pub use inputs::{InputBank, InputEvents, InputKind};
pub use motor::{Direction, LeafTiming, Motor};
pub use outputs::Output;
pub use relays::{MotorRelays, OpenClose, PowerDirection};
pub use warning_light::warning_light;
