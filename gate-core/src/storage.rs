//! The flash records - here [`GateState`] and the [`LearnedTravelTimes`],
//! and whatever else implements [`Record`] - kept in one
//! `sequential-storage` log-structured map, so writes get wear-leveling and
//! power-loss safety without logic of our own.
//!
//! Generic over the flash region, so the same code runs against the ESP
//! `app_cfg` partition (see `gate_board::storage`, which only adds the
//! partition lookup) and against a simulated flash in the tests.
//!
//! Both firmwares (MQTT and Matter) use the same partition. Keys in use:
//!
//! | key | record |
//! |-----|--------|
//! | 1 | `app_core::config::AppConfig` (MQTT firmware) |
//! | 2 | [`GateState`] |
//! | 3 | [`LearnedTravelTimes`] |
//! | 4 | `matter_core::setup::Setup` (Matter firmware) |

use embedded_storage_async::nor_flash::{MultiwriteNorFlash, NorFlash};
use sequential_storage::Error;
use sequential_storage::cache::NoCache;
use sequential_storage::map::{MapConfig, MapStorage, PostcardValue, Value};
use serde::{Deserialize, Serialize};

use embassy_time::Duration;

use crate::gate::{Snapshot, TravelTimes};

/// Something kept in flash, under its own key (see the module docs).
pub trait Record: for<'a> Value<'a> {
    const KEY: u8;
}

/// Must fit the largest serialized record plus its key and item header.
const DATA_BUFFER_LEN: usize = 512;

/// Gate position and wind-lock latch, persisted so a power loss doesn't lose
/// track of where the leaves were or whether the wind lock was engaged.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct GateState {
    pub leaf_a_position: u8,
    pub leaf_b_position: u8,
    pub wind_locked: bool,
}

impl PostcardValue<'_> for GateState {}

impl Record for GateState {
    const KEY: u8 = 2;
}

impl From<Snapshot> for GateState {
    fn from(snapshot: Snapshot) -> Self {
        GateState {
            leaf_a_position: snapshot.leaf_a_position,
            leaf_b_position: snapshot.leaf_b_position,
            wind_locked: snapshot.wind_locked,
        }
    }
}

/// The real travel times the gate learned from the motor current (see
/// [`crate::Gate::travel_times`]), in ms. A record of its own, so the
/// gate state's format stays as it was; erasing the config keeps it (it
/// describes the gate, not the network).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct LearnedTravelTimes {
    pub a_open_ms: Option<u32>,
    pub a_close_ms: Option<u32>,
    pub b_open_ms: Option<u32>,
    pub b_close_ms: Option<u32>,
}

impl PostcardValue<'_> for LearnedTravelTimes {}

impl Record for LearnedTravelTimes {
    const KEY: u8 = 3;
}

fn to_ms(d: Option<Duration>) -> Option<u32> {
    d.map(|d| d.as_millis().min(u32::MAX as u64) as u32)
}

fn from_ms(ms: Option<u32>) -> Option<Duration> {
    ms.map(|ms| Duration::from_millis(ms as u64))
}

impl From<TravelTimes> for LearnedTravelTimes {
    fn from(t: TravelTimes) -> Self {
        LearnedTravelTimes {
            a_open_ms: to_ms(t.a_open),
            a_close_ms: to_ms(t.a_close),
            b_open_ms: to_ms(t.b_open),
            b_close_ms: to_ms(t.b_close),
        }
    }
}

impl From<LearnedTravelTimes> for TravelTimes {
    fn from(t: LearnedTravelTimes) -> Self {
        TravelTimes {
            a_open: from_ms(t.a_open_ms),
            a_close: from_ms(t.a_close_ms),
            b_open: from_ms(t.b_open_ms),
            b_close: from_ms(t.b_close_ms),
        }
    }
}

/// The record map over one whole flash region.
pub struct Store<S: NorFlash> {
    map: MapStorage<u8, S, NoCache>,
    buffer: [u8; DATA_BUFFER_LEN],
}

impl<S: NorFlash> Store<S> {
    /// Uses all of `flash`. Panics if its size isn't a multiple of the erase
    /// size, or less than two erase pages.
    pub fn new(flash: S) -> Self {
        let len = flash.capacity() as u32;
        Store {
            map: MapStorage::new(flash, MapConfig::new(0..len), NoCache::new()),
            buffer: [0; DATA_BUFFER_LEN],
        }
    }

    /// `None` if it was never saved (or removed).
    pub async fn load<R: Record>(&mut self) -> Result<Option<R>, Error<S::Error>> {
        self.map.fetch_item(&mut self.buffer, &R::KEY).await
    }

    pub async fn save<R: Record>(&mut self, record: &R) -> Result<(), Error<S::Error>> {
        self.map.store_item(&mut self.buffer, &R::KEY, record).await
    }

    /// Hands the flash back, e.g. to simulate a reboot with a fresh `Store`.
    #[cfg(test)]
    fn into_flash(self) -> S {
        self.map.destroy().0
    }
}

impl<S: MultiwriteNorFlash> Store<S> {
    /// Removes one record, keeping the others.
    pub async fn remove<R: Record>(&mut self) -> Result<(), Error<S::Error>> {
        self.map.remove_item(&mut self.buffer, &R::KEY).await
    }
}

#[cfg(test)]
mod tests;
