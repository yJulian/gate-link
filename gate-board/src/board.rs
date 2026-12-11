//! The gate-link board (`pcb/`, gate-link v1.0): what is wired where.
//!
//! ESP32-C6-WROOM-1 (U3):
//! - GPIO8 = I2C_SDA, GPIO10 = I2C_SCL (4.7k pull-ups): both expanders
//! - GPIO3 = INT_IN: the input expander's interrupt (10k pull-up)
//! - GPIO0 = M1_ISENSE_ADC, GPIO1 = M2_ISENSE_ADC (ADC1): motor currents
//! - GPIO9 = BOOT button (SW2); GPIO8 (I2C_SDA) is a strapping pin too and
//!   idles high through its pull-up, as booting from flash needs
//! - GPIO4-7 = JTAG header (J3), GPIO12/13 = USB (J2), GPIO16/17 = UART0
//!   TX/RX (GPIO16 also drives the TX LED)
//!
//! Output expander U14 (TCA9554, A0 high = 0x21), each pin through a
//! MOSFET (gate pull-down, so off while the expander's pins are inputs):
//! - P0 M1_PWR (K1), P1 M1_DIR (K2), P2 M2_PWR (K3), P3 M2_DIR (K4):
//!   per motor a power relay feeding a changeover direction relay. Motor 1
//!   (J7) is leaf A, motor 2 (J8) leaf B; DIR1 is the direction relay's
//!   rest contact, DIR2 its energized one, COM the motor's common wire.
//! - P4..P7 SSR1..SSR4: MOC3063 + BTA12 triacs, 230 V on J9..J12. SSR1 is
//!   the warning light, SSR2..SSR4 spare outputs switched over the network.
//!
//! Input expander U5 (TCA9554, 0x20): P0..P7 = IN1..IN8 (J4, J5), each an
//! optocoupler that pulls its pin low while current flows into the input
//! (up to 24 V against IN_COM): active-low.
//!
//! Every I2C transfer runs inside a critical section on the one bus, so the
//! panic handler can still reach the output expander (see
//! [`release_all_outputs`]).

use core::cell::RefCell;

use critical_section::Mutex;
use embedded_hal::i2c::{ErrorType, I2c as EhI2c, Operation};
use esp_hal::Blocking;
use esp_hal::i2c::master::{Error, I2c};
use gate_core::InputKind;
use gate_core::expander::{OutputBank, Pca9554, RELEASE_ALL};

pub const INPUT_EXPANDER: u8 = 0x20;
pub const OUTPUT_EXPANDER: u8 = 0x21;

/// Output expander pins.
pub const M1_PWR: u8 = 0;
pub const M1_DIR: u8 = 1;
pub const M2_PWR: u8 = 2;
pub const M2_DIR: u8 = 3;
pub const SSR1: u8 = 4;
/// SSR2..SSR4, in [`gate_core::Output::ALL`] order.
pub const SPARE_SSRS: [u8; 3] = [5, 6, 7];

/// Input expander pins (IN1..IN8 = P0..P7).
pub const PUSH_BUTTON: u8 = 0; // IN1
pub const RADIO: u8 = 1; // IN2
pub const WIND_SENSOR: u8 = 2; // IN3
pub const WIND_RESET: u8 = 3; // IN4
pub const LIGHT_BARRIER1: u8 = 4; // IN5
pub const LIGHT_BARRIER2: u8 = 5; // IN6
pub const BARRIER_BYPASS: u8 = 6; // IN7
// IN8 (P7) is not used.

/// What each input is (see [`gate_core::InputBank`]).
pub const INPUT_KINDS: [InputKind; 8] = [
    InputKind::Edge,  // IN1 push button
    InputKind::Edge,  // IN2 radio remote
    InputKind::Edge,  // IN3 wind sensor
    InputKind::Edge,  // IN4 wind lock reset
    InputKind::Level, // IN5 light barrier 1
    InputKind::Level, // IN6 light barrier 2
    InputKind::Edge,  // IN7 light barrier bypass
    InputKind::Unused,
];

static BUS: Mutex<RefCell<Option<I2c<'static, Blocking>>>> = Mutex::new(RefCell::new(None));

/// The I2C bus, for every expander: hands each transaction to the one
/// driver, inside a critical section.
pub struct SharedI2c;

impl ErrorType for SharedI2c {
    type Error = Error;
}

impl EhI2c for SharedI2c {
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        critical_section::with(|cs| {
            let mut bus = BUS.borrow_ref_mut(cs);
            let i2c = bus.as_mut().expect("I2C bus not installed");
            EhI2c::transaction(i2c, address, operations)
        })
    }
}

/// Hands the bus driver over; from now on [`SharedI2c`] works.
pub fn install_bus(i2c: I2c<'static, Blocking>) {
    critical_section::with(|cs| BUS.borrow(cs).replace(Some(i2c)));
}

/// Every relay and triac, behind the output expander.
pub static OUTPUTS: OutputBank<SharedI2c> =
    OutputBank::new(Pca9554::new(SharedI2c, OUTPUT_EXPANDER));

pub type OutputPin = gate_core::expander::ExpanderPin<'static, SharedI2c>;

/// The input expander.
pub fn inputs() -> Pca9554<SharedI2c> {
    Pca9554::new(SharedI2c, INPUT_EXPANDER)
}

/// Switches every relay and triac off, whatever state the rest of the
/// firmware is in - for the panic handler. Does nothing if the bus is in
/// use right now (the panic happened in the middle of a transfer) or was
/// never installed: the reboot that follows takes the expander over again
/// first thing anyway.
pub fn release_all_outputs() {
    critical_section::with(|cs| {
        if let Ok(mut bus) = BUS.borrow(cs).try_borrow_mut()
            && let Some(i2c) = bus.as_mut()
        {
            let _ = EhI2c::write(i2c, OUTPUT_EXPANDER, &RELEASE_ALL);
        }
    });
}
