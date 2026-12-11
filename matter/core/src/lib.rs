//! What the gate means over Matter. Hardware-independent like `gate-core`,
//! so it also runs as `cargo test` on the host (`cargo test-matter` in
//! `matter/`).
//!
//! - [`status`] - the gate's state as Matter sees it, and what to report
//!   when it changes
//! - [`closure`], [`switch`], [`current`], [`identify`] - the cluster
//!   handlers
//! - [`node`] - the endpoints, and all handlers put together
//! - [`setup`] - this device's passcode

#![cfg_attr(not(test), no_std)]
#![recursion_limit = "256"]

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use gate_core::{Controls, Output};

pub mod closure;
pub mod current;
pub mod identify;
pub mod node;
pub mod setup;
pub mod status;
pub mod switch;

#[cfg(test)]
mod test_gate;

/// The board's spare outputs, as the firmware provides them.
pub trait Outputs: Sync {
    fn set(&self, output: Output, on: bool);
    /// In [`Output::ALL`] order.
    fn states(&self) -> [bool; 3];
}

/// Everything the cluster handlers work on.
#[derive(Clone, Copy)]
pub struct Gate<'a> {
    pub controls: &'a Controls,
    pub outputs: &'a dyn Outputs,
    /// To be signalled whenever anything above changed (the firmware does it
    /// from its gate hooks).
    pub changed: &'a Signal<CriticalSectionRawMutex, ()>,
}
