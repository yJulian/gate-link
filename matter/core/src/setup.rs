//! What this one device needs to be added to a Matter network: its own
//! passcode and discriminator (made up at its first boot, kept in flash) and
//! which network - Wi-Fi or Thread - to ask for.
//!
//! The passcode is deliberately not the well-known test one: whoever knows
//! it and is in Bluetooth range can take over the gate while it isn't
//! commissioned.

use gate_core::storage::Record;
use rs_matter::BasicCommData;
use rs_matter::crypto::Rng;
use rs_matter::dm::clusters::net_comm::NetworkType;
use rs_matter::pairing::{Spake2pVerifierPassword, Spake2pVerifierPasswordRef};
use serde::{Deserialize, Serialize};

const MAX_PASSCODE: u32 = 99_999_998;

/// The network to use while none is commissioned. Once one is, that decides.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
pub enum Network {
    Wifi,
    Thread,
}

impl Network {
    pub fn other(self) -> Self {
        match self {
            Network::Wifi => Network::Thread,
            Network::Thread => Network::Wifi,
        }
    }
}

impl From<Network> for NetworkType {
    fn from(network: Network) -> Self {
        match network {
            Network::Wifi => NetworkType::Wifi,
            Network::Thread => NetworkType::Thread,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
pub struct Setup {
    pub passcode: u32,
    pub discriminator: u16,
    pub network: Network,
}

impl sequential_storage::map::PostcardValue<'_> for Setup {}

impl Record for Setup {
    const KEY: u8 = 4;
}

impl Setup {
    /// A new device's. `rand` must be cryptographically secure.
    pub fn new(rand: &mut impl Rng) -> Self {
        let passcode = loop {
            // 27 bits are just enough; what doesn't fit is thrown again, so
            // every passcode is equally likely.
            let candidate = rand.next_u32() >> 5;
            if is_valid_passcode(candidate) {
                break candidate;
            }
        };
        Setup {
            passcode,
            discriminator: (rand.next_u32() & 0xFFF) as u16,
            network: Network::Wifi,
        }
    }

    pub fn comm_data(&self) -> BasicCommData {
        BasicCommData {
            password: Spake2pVerifierPassword::new_from_ref(Spake2pVerifierPasswordRef::new(
                &self.passcode.to_le_bytes(),
            )),
            discriminator: self.discriminator,
        }
    }
}

/// The ones the Matter Core spec (5.1.7.1) allows.
fn is_valid_passcode(passcode: u32) -> bool {
    let repeated_digit = passcode.is_multiple_of(11_111_111);
    (1..=MAX_PASSCODE).contains(&passcode)
        && !repeated_digit
        && passcode != 12_345_678
        && passcode != 87_654_321
}

#[cfg(test)]
mod tests;
