//! The board's spare outputs.

/// The board's spare triac outputs, SSR2..SSR4 (230 V, terminals J10..J12;
/// SSR1 is the warning light), switched freely from the network -
/// e.g. a yard light. Off after every boot; never touched by the gate.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Output {
    Ssr2,
    Ssr3,
    Ssr4,
}

impl Output {
    pub const ALL: [Output; 3] = [Output::Ssr2, Output::Ssr3, Output::Ssr4];

    /// 0..3, in the order of [`ALL`](Self::ALL).
    pub fn index(self) -> usize {
        self as usize
    }
}
