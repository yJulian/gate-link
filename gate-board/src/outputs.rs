//! The spare triac outputs SSR2..SSR4, switched over the network (see
//! [`gate_core::Output`]). They start off after every boot.

use embedded_hal::digital::OutputPin as _;
use gate_core::Output;

use crate::board::{OUTPUTS, SPARE_SSRS};

fn pin(output: Output) -> u8 {
    SPARE_SSRS[output.index()]
}

/// Switches `output`. Never blocks.
pub fn set(output: Output, on: bool) {
    let Ok(()) = OUTPUTS.pin(pin(output)).set_state(on.into());
}

/// Whether each output is on, in [`Output::ALL`] order.
pub fn states() -> [bool; 3] {
    let levels = OUTPUTS.levels();
    Output::ALL.map(|output| levels & 1 << pin(output) != 0)
}
