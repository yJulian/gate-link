//! The PCA9554/TCA9554 8-bit I²C I/O expanders of the gate-link board: one
//! drives every relay and triac (all outputs), the other reads the eight
//! opto-isolated inputs.
//!
//! After power-up every pin is an input, and the board's pull-downs keep
//! all relay/triac drivers off; the output register, however, starts at
//! all ones. So outputs are only enabled after zeroing it, and releasing
//! all pins back to inputs (see [`RELEASE_ALL`]) is the way to switch
//! everything off at once, even when the output register is not trusted.
//! The expander is not reset with the ESP32: after a reboot whatever was
//! energized before still is, until [`OutputBank::init`].

use core::cell::RefCell;
use core::convert::Infallible;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embedded_hal::digital::{ErrorType, OutputPin};
use embedded_hal::i2c::I2c;

/// Register addresses.
pub const REG_INPUT: u8 = 0;
pub const REG_OUTPUT: u8 = 1;
pub const REG_POLARITY: u8 = 2;
pub const REG_CONFIG: u8 = 3;

/// Written to an expander, makes every pin an input again: on the board
/// that switches every relay and triac off.
pub const RELEASE_ALL: [u8; 2] = [REG_CONFIG, 0xFF];

/// How often a failed write of the outputs is tried again before giving
/// up - relays and triacs switching next to the bus can disturb a transfer.
const WRITE_ATTEMPTS: u8 = 3;

/// One expander at `address` on the bus.
pub struct Pca9554<I> {
    i2c: I,
    address: u8,
}

impl<I: I2c> Pca9554<I> {
    pub const fn new(i2c: I, address: u8) -> Self {
        Pca9554 { i2c, address }
    }

    /// All pins inputs, not inverted.
    pub fn configure_inputs(&mut self) -> Result<(), I::Error> {
        self.i2c.write(self.address, &[REG_POLARITY, 0x00])?;
        self.i2c.write(self.address, &RELEASE_ALL)
    }

    /// All pins outputs, at `levels`: the output register is written first,
    /// so no pin ever drives its power-up `1`.
    pub fn configure_outputs(&mut self, levels: u8) -> Result<(), I::Error> {
        self.write_outputs(levels)?;
        self.i2c.write(self.address, &[REG_CONFIG, 0x00])
    }

    pub fn write_outputs(&mut self, levels: u8) -> Result<(), I::Error> {
        self.i2c.write(self.address, &[REG_OUTPUT, levels])
    }

    /// The input port (pin levels, bit n = pin Pn). Reading also clears the
    /// expander's interrupt output.
    pub fn read_inputs(&mut self) -> Result<u8, I::Error> {
        let mut port = [0];
        self.i2c
            .write_read(self.address, &[REG_INPUT], &mut port)
            .map(|()| port[0])
    }

    /// Every pin an input again (everything off on the output expander).
    pub fn release_all(&mut self) -> Result<(), I::Error> {
        self.i2c.write(self.address, &RELEASE_ALL)
    }
}

/// The output expander, shared by everything that switches one of its pins:
/// a shadow of the output register, so each [`ExpanderPin`] changes only
/// its own bit.
pub struct OutputBank<I> {
    inner: Mutex<CriticalSectionRawMutex, RefCell<Bank<I>>>,
}

struct Bank<I> {
    expander: Pca9554<I>,
    levels: u8,
}

impl<I: I2c> OutputBank<I> {
    /// Takes over the expander; nothing is written yet.
    pub const fn new(expander: Pca9554<I>) -> Self {
        OutputBank {
            inner: Mutex::new(RefCell::new(Bank {
                expander,
                levels: 0,
            })),
        }
    }

    /// Switches every output off and makes the pins outputs. Until this
    /// succeeds, the pins keep whatever they did before the reset.
    pub fn init(&self) -> Result<(), I::Error> {
        self.inner.lock(|bank| {
            let mut bank = bank.borrow_mut();
            bank.levels = 0;
            bank.expander.configure_outputs(0)
        })
    }

    /// The pin `bit` (0..8) of the expander, as an [`OutputPin`].
    pub fn pin(&self, bit: u8) -> ExpanderPin<'_, I> {
        assert!(bit < 8);
        ExpanderPin { bank: self, bit }
    }

    /// The output register as last written.
    pub fn levels(&self) -> u8 {
        self.inner.lock(|bank| bank.borrow().levels)
    }

    fn set(&self, bit: u8, high: bool) {
        self.inner.lock(|bank| {
            let mut bank = bank.borrow_mut();
            let levels = if high {
                bank.levels | 1 << bit
            } else {
                bank.levels & !(1 << bit)
            };
            if levels == bank.levels {
                return;
            }
            for _ in 0..WRITE_ATTEMPTS {
                if bank.expander.write_outputs(levels).is_ok() {
                    bank.levels = levels;
                    return;
                }
            }
            // A relay that can't be switched off may be running a motor:
            // everything off, the hard way, then reboot (which takes the
            // expander over again from scratch).
            let _ = bank.expander.release_all();
            panic!("output expander unreachable: can't set P{bit} to {high}");
        })
    }
}

/// One pin of an [`OutputBank`]. Setting it never fails: if the expander
/// can't be written, that is a [panic](OutputBank) (and a reboot).
pub struct ExpanderPin<'b, I> {
    bank: &'b OutputBank<I>,
    bit: u8,
}

impl<I> ErrorType for ExpanderPin<'_, I> {
    type Error = Infallible;
}

impl<I: I2c> OutputPin for ExpanderPin<'_, I> {
    fn set_low(&mut self) -> Result<(), Infallible> {
        self.bank.set(self.bit, false);
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Infallible> {
        self.bank.set(self.bit, true);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;

    use embedded_hal::i2c::{ErrorKind, ErrorType, Operation};

    use super::*;

    /// A scripted bus: logs every write, answers reads with `input`, and
    /// fails the next `fail` transactions.
    #[derive(Clone, Default)]
    struct Bus(Rc<RefCell<BusState>>);

    #[derive(Default)]
    struct BusState {
        writes: Vec<(u8, Vec<u8>)>,
        input: u8,
        fail: usize,
    }

    impl Bus {
        fn writes(&self) -> Vec<(u8, Vec<u8>)> {
            std::mem::take(&mut self.0.borrow_mut().writes)
        }

        fn fail_next(&self, n: usize) {
            self.0.borrow_mut().fail = n;
        }
    }

    impl ErrorType for Bus {
        type Error = ErrorKind;
    }

    impl I2c for Bus {
        fn transaction(
            &mut self,
            address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), ErrorKind> {
            let mut state = self.0.borrow_mut();
            if state.fail > 0 {
                state.fail -= 1;
                return Err(ErrorKind::Other);
            }
            for op in operations {
                match op {
                    Operation::Write(bytes) => state.writes.push((address, bytes.to_vec())),
                    Operation::Read(buf) => buf.fill(state.input),
                }
            }
            Ok(())
        }
    }

    #[test]
    fn outputs_are_zeroed_before_they_are_enabled() {
        let bus = Bus::default();
        let bank = OutputBank::new(Pca9554::new(bus.clone(), 0x21));
        bank.init().unwrap();
        assert_eq!(
            bus.writes(),
            [
                (0x21, vec![REG_OUTPUT, 0x00]),
                (0x21, vec![REG_CONFIG, 0x00])
            ]
        );
    }

    #[test]
    fn each_pin_changes_only_its_own_bit() {
        let bus = Bus::default();
        let bank = OutputBank::new(Pca9554::new(bus.clone(), 0x21));
        bank.init().unwrap();
        bus.writes();
        let (mut p0, mut p5) = (bank.pin(0), bank.pin(5));
        p5.set_high().unwrap();
        p0.set_high().unwrap();
        p0.set_high().unwrap(); // no change, no write
        p5.set_low().unwrap();
        assert_eq!(
            bus.writes(),
            [
                (0x21, vec![REG_OUTPUT, 0b0010_0000]),
                (0x21, vec![REG_OUTPUT, 0b0010_0001]),
                (0x21, vec![REG_OUTPUT, 0b0000_0001]),
            ]
        );
        assert_eq!(bank.levels(), 0b0000_0001);
    }

    #[test]
    fn a_disturbed_write_is_retried() {
        let bus = Bus::default();
        let bank = OutputBank::new(Pca9554::new(bus.clone(), 0x21));
        bank.init().unwrap();
        bus.writes();
        bus.fail_next(2);
        bank.pin(3).set_high().unwrap();
        assert_eq!(bus.writes(), [(0x21, vec![REG_OUTPUT, 0b1000])]);
    }

    #[test]
    #[should_panic(expected = "output expander unreachable")]
    fn an_unreachable_expander_releases_everything_and_panics() {
        let bus = Bus::default();
        let bank = OutputBank::new(Pca9554::new(bus.clone(), 0x21));
        bank.init().unwrap();
        bus.fail_next(3);
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            bank.pin(0).set_high().unwrap();
        }));
        // The fourth transaction - everything released - got through.
        assert_eq!(bus.writes().last(), Some(&(0x21, RELEASE_ALL.to_vec())));
        std::panic::resume_unwind(result.unwrap_err());
    }

    #[test]
    fn inputs_are_configured_and_read() {
        let bus = Bus::default();
        bus.0.borrow_mut().input = 0b1011_1111;
        let mut inputs = Pca9554::new(bus.clone(), 0x20);
        inputs.configure_inputs().unwrap();
        assert_eq!(inputs.read_inputs(), Ok(0b1011_1111));
        assert_eq!(
            bus.writes(),
            [
                (0x20, vec![REG_POLARITY, 0x00]),
                (0x20, vec![REG_CONFIG, 0xFF]),
                (0x20, vec![REG_INPUT]),
            ]
        );
    }
}
