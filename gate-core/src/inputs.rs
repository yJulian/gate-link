//! The eight opto-isolated inputs, read as one port from the input expander
//! and sampled periodically: what each sample means for each input.
//!
//! Every input is active-low (the optocoupler pulls the pin low while
//! current flows through the input) and is one of
//! - [`InputKind::Edge`]: debounced, one event per press (push button,
//!   radio remote, wind sensor pulse, ...);
//! - [`InputKind::Level`]: tracked continuously, reported on every change,
//!   no debounce delay (light barriers);
//! - [`InputKind::Unused`].
//!
//! If the port can't be read for a while, the level inputs fail safe: they
//! report active (a light barrier counts as broken) until it can again.

use crate::debounce::Debouncer;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum InputKind {
    Unused,
    Edge,
    Level,
}

/// What one sample brought: bit n = input n.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct InputEvents {
    /// Edge inputs pressed (accepted by their debouncer) with this sample.
    pub pressed: u8,
    /// Level inputs whose state changed with this sample...
    pub changed: u8,
    /// ...and the state of every level input (`1` = active).
    pub active: u8,
}

pub struct InputBank {
    kinds: [InputKind; 8],
    debouncers: [Debouncer; 8],
    /// Level inputs as last reported (`1` = active); `None` before the
    /// first sample, so that one reports them all.
    reported: Option<u8>,
    /// Consecutive failed reads, and after how many the level inputs fail
    /// safe.
    failures: u8,
    fail_safe_after: u8,
}

impl InputBank {
    /// `stable_samples`: how many equal samples a press and a release each
    /// need (see [`Debouncer`]); `fail_safe_after`: how many failed reads in
    /// a row make the level inputs report active.
    pub const fn new(kinds: [InputKind; 8], stable_samples: u8, fail_safe_after: u8) -> Self {
        InputBank {
            kinds,
            debouncers: [Debouncer::new(stable_samples); 8],
            reported: None,
            failures: 0,
            fail_safe_after,
        }
    }

    fn mask(&self, kind: InputKind) -> u8 {
        (0..8)
            .filter(|&i| self.kinds[i] == kind)
            .fold(0, |mask, i| mask | 1 << i)
    }

    /// One sample: the port's pin levels (bit n = input n, `0` = active),
    /// or `None` if it couldn't be read.
    pub fn sample(&mut self, port: Option<u8>) -> InputEvents {
        let levels = self.mask(InputKind::Level);
        let active = match port {
            Some(port) => {
                self.failures = 0;
                !port
            }
            None => {
                self.failures = self.failures.saturating_add(1);
                if self.failures < self.fail_safe_after {
                    return InputEvents {
                        active: self.reported.unwrap_or(0),
                        ..InputEvents::default()
                    };
                }
                // Edge inputs see nothing (no press), level inputs fail safe.
                levels
            }
        };

        let mut pressed = 0;
        for i in 0..8 {
            if self.kinds[i] == InputKind::Edge && self.debouncers[i].sample(active & 1 << i != 0) {
                pressed |= 1 << i;
            }
        }
        let active = active & levels;
        let changed = match self.reported {
            Some(reported) => reported ^ active,
            None => levels,
        };
        self.reported = Some(active);
        InputEvents {
            pressed,
            changed,
            active,
        }
    }

    /// Nothing in progress: until an input changes (or a read fails), more
    /// samples won't report anything - the time to wait for the expander's
    /// interrupt instead of polling.
    pub fn is_settled(&self) -> bool {
        self.failures == 0
            && self.reported.is_some()
            && (0..8).all(|i| self.kinds[i] != InputKind::Edge || self.debouncers[i].is_settled())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use InputKind::{Edge, Level, Unused};

    const KINDS: [InputKind; 8] = [Edge, Edge, Edge, Edge, Level, Level, Edge, Unused];
    const IDLE: u8 = 0xFF;

    fn bank() -> InputBank {
        InputBank::new(KINDS, 5, 5)
    }

    /// The port with `inputs` active (pulled low).
    fn port(inputs: &[u8]) -> Option<u8> {
        Some(inputs.iter().fold(IDLE, |port, &i| port & !(1 << i)))
    }

    #[test]
    fn the_first_sample_reports_every_level_input() {
        let mut bank = bank();
        assert_eq!(
            bank.sample(port(&[5])),
            InputEvents {
                pressed: 0,
                changed: 0b0011_0000,
                active: 0b0010_0000,
            }
        );
        assert_eq!(bank.sample(port(&[5])).changed, 0);
    }

    #[test]
    fn a_press_is_debounced_and_reported_once() {
        let mut bank = bank();
        bank.sample(port(&[]));
        let presses: Vec<u8> = (0..20).map(|_| bank.sample(port(&[1])).pressed).collect();
        assert_eq!(presses.iter().filter(|&&p| p != 0).count(), 1);
        assert_eq!(presses[4], 0b10);
        // A 3-sample spike on another input is no press.
        for _ in 0..3 {
            assert_eq!(bank.sample(port(&[1, 2])).pressed, 0);
        }
        assert_eq!(bank.sample(port(&[1])).pressed, 0);
    }

    #[test]
    fn level_inputs_report_every_change_right_away() {
        let mut bank = bank();
        bank.sample(port(&[]));
        let e = bank.sample(port(&[4]));
        assert_eq!((e.changed, e.active), (0b1_0000, 0b1_0000));
        let e = bank.sample(port(&[4, 5]));
        assert_eq!((e.changed, e.active), (0b10_0000, 0b11_0000));
        let e = bank.sample(port(&[5]));
        assert_eq!((e.changed, e.active), (0b1_0000, 0b10_0000));
    }

    #[test]
    fn unused_inputs_report_nothing() {
        let mut bank = bank();
        bank.sample(port(&[]));
        for _ in 0..10 {
            assert_eq!(bank.sample(port(&[7])), InputEvents::default());
        }
    }

    #[test]
    fn level_inputs_fail_safe_while_the_port_cant_be_read() {
        let mut bank = bank();
        bank.sample(port(&[]));
        // A few failed reads are bridged...
        for _ in 0..4 {
            assert_eq!(bank.sample(None), InputEvents::default());
        }
        // ...then the light barriers count as broken.
        let e = bank.sample(None);
        assert_eq!((e.pressed, e.changed, e.active), (0, 0b11_0000, 0b11_0000));
        assert!(!bank.is_settled());
        assert_eq!(bank.sample(None).changed, 0);
        // Readable again: back to what the pins say.
        let e = bank.sample(port(&[]));
        assert_eq!((e.changed, e.active), (0b11_0000, 0));
    }

    #[test]
    fn settled_once_nothing_is_being_debounced() {
        let mut bank = bank();
        assert!(!bank.is_settled()); // never sampled
        bank.sample(port(&[]));
        assert!(bank.is_settled());
        bank.sample(port(&[0]));
        assert!(!bank.is_settled()); // a press may be coming
        for _ in 0..4 {
            bank.sample(port(&[0]));
        }
        assert!(bank.is_settled()); // pressed, held: nothing until released
        bank.sample(port(&[4])); // a level input changes; input 0 released
        assert!(!bank.is_settled());
    }
}
