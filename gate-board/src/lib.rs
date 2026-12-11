//! The gate-link board running the gate: everything local, shared by both
//! firmwares (MQTT: the root package, Matter: `matter/`).
//!
//! - [`board`] - the wiring, the I2C bus and the two I/O expanders
//! - [`gate_config`] - the installation's timing and current limits
//! - [`gate`], [`inputs`], [`current`], [`outputs`] - the tasks and glue
//!   around the `gate-core` crate, which holds all the logic (and its tests)
//! - [`storage`], [`boot_button`] - flash and the BOOT button
//!
//! Nothing in here knows about a network or a protocol. A firmware calls
//! [`take_over_outputs`] first thing after reset and [`start`] before any
//! networking, controls the gate through [`gate::controls`] and is told
//! about changes through its [`Hooks`].

#![no_std]

extern crate alloc;

pub mod board;
pub mod boot_button;
pub mod current;
pub mod gate;
pub mod gate_config;
pub mod inputs;
pub mod outputs;
mod start;
pub mod storage;

pub use start::{BoardPins, start, take_over_outputs};

#[doc(hidden)]
pub use static_cell;

/// Turns a value into a `&'static mut` by leaking it into a `static_cell::StaticCell`.
///
/// Embassy tasks require `'static` references for anything they borrow, so this is the
/// standard way to promote a runtime-constructed value (stack resources, driver instances,
/// etc.) to `'static` without actually using a global `static` item for each one.
#[macro_export]
macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: $crate::static_cell::StaticCell<$t> =
            $crate::static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write($val);
        x
    }};
}

/// How the firmware hears about the gate. Called from the gate's own thread,
/// so neither may ever block.
#[derive(Clone, Copy)]
pub struct Hooks {
    /// The gate's state ([`gate::controls`]) changed: movement, position,
    /// wind lock, barrier bypass, obstacle.
    pub state_changed: fn(),
    /// New motor currents were measured (once a second while a motor runs,
    /// and once after both stopped).
    pub currents_measured: fn(),
}
