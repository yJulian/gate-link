//! The flash records - [`AppConfig`], [`GateState`] and the learned
//! [`LearnedTravelTimes`], and what OpenThread keeps
//! ([`ThreadSettings`]) - all in one
//! `sequential-storage` log-structured map, so writes get wear-leveling and
//! power-loss safety without logic of our own.
//!
//! Generic over the flash region, so the same code runs against the ESP
//! `app_cfg` partition (see the firmware's `infra::storage`, which only adds
//! the partition lookup) and against a simulated flash in the tests.

use embedded_storage_async::nor_flash::{MultiwriteNorFlash, NorFlash};
use sequential_storage::Error;
use sequential_storage::cache::NoCache;
use sequential_storage::map::{MapConfig, MapStorage};
use serde::{Deserialize, Serialize};

use embassy_time::Duration;
use gate_core::TravelTimes;

use crate::config::AppConfig;
use crate::thread::ThreadSettings;

const CONFIG_KEY: u8 = 1;
const GATE_STATE_KEY: u8 = 2;
const TRAVEL_TIMES_KEY: u8 = 3;
const THREAD_SETTINGS_KEY: u8 = 4;

/// The most OpenThread's settings may take in RAM (4 bytes more per entry
/// than their data, which also covers their serialized form).
pub const MAX_THREAD_SETTINGS_LEN: usize = 1024;

/// Must fit the largest serialized record plus its key and item header.
const DATA_BUFFER_LEN: usize = MAX_THREAD_SETTINGS_LEN + 32;

/// Gate position and wind-lock latch, persisted so a power loss doesn't lose
/// track of where the leaves were or whether the wind lock was engaged.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct GateState {
    pub leaf_a_position: u8,
    pub leaf_b_position: u8,
    pub wind_locked: bool,
}

impl sequential_storage::map::PostcardValue<'_> for GateState {}

/// The real travel times the gate learned from the motor current (see
/// `gate_core::Gate::travel_times`), in ms. A record of its own, so the
/// gate state's format stays as it was; erasing the config keeps it (it
/// describes the gate, not the network).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct LearnedTravelTimes {
    pub a_open_ms: Option<u32>,
    pub a_close_ms: Option<u32>,
    pub b_open_ms: Option<u32>,
    pub b_close_ms: Option<u32>,
}

impl sequential_storage::map::PostcardValue<'_> for LearnedTravelTimes {}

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

    /// `None` if no config was ever saved (or it was erased).
    pub async fn load_config(&mut self) -> Result<Option<AppConfig>, Error<S::Error>> {
        self.map.fetch_item(&mut self.buffer, &CONFIG_KEY).await
    }

    /// A new config also forgets the Thread network joined before - first, so
    /// that a power loss in between can't combine the two.
    pub async fn save_config(&mut self, config: &AppConfig) -> Result<(), Error<S::Error>> {
        if !self.load_thread_settings().await?.0.is_empty() {
            self.save_thread_settings(&ThreadSettings::default())
                .await?;
        }
        self.map
            .store_item(&mut self.buffer, &CONFIG_KEY, config)
            .await
    }

    /// `None` if the gate state was never saved.
    pub async fn load_gate_state(&mut self) -> Result<Option<GateState>, Error<S::Error>> {
        self.map.fetch_item(&mut self.buffer, &GATE_STATE_KEY).await
    }

    pub async fn save_gate_state(&mut self, state: &GateState) -> Result<(), Error<S::Error>> {
        self.map
            .store_item(&mut self.buffer, &GATE_STATE_KEY, state)
            .await
    }

    /// `None` if no travel time was ever learned.
    pub async fn load_travel_times(
        &mut self,
    ) -> Result<Option<LearnedTravelTimes>, Error<S::Error>> {
        self.map
            .fetch_item(&mut self.buffer, &TRAVEL_TIMES_KEY)
            .await
    }

    pub async fn save_travel_times(
        &mut self,
        times: &LearnedTravelTimes,
    ) -> Result<(), Error<S::Error>> {
        self.map
            .store_item(&mut self.buffer, &TRAVEL_TIMES_KEY, times)
            .await
    }

    /// Empty if none were ever saved.
    pub async fn load_thread_settings(&mut self) -> Result<ThreadSettings, Error<S::Error>> {
        Ok(self
            .map
            .fetch_item(&mut self.buffer, &THREAD_SETTINGS_KEY)
            .await?
            .unwrap_or_default())
    }

    pub async fn save_thread_settings(
        &mut self,
        settings: &ThreadSettings,
    ) -> Result<(), Error<S::Error>> {
        self.map
            .store_item(&mut self.buffer, &THREAD_SETTINGS_KEY, settings)
            .await
    }

    /// Hands the flash back, e.g. to simulate a reboot with a fresh `Store`.
    #[cfg(test)]
    fn into_flash(self) -> S {
        self.map.destroy().0
    }
}

impl<S: MultiwriteNorFlash> Store<S> {
    /// Removes the config and the Thread settings (so the next boot provisions
    /// again), keeping the gate state.
    pub async fn erase_config(&mut self) -> Result<(), Error<S::Error>> {
        self.map
            .remove_item(&mut self.buffer, &THREAD_SETTINGS_KEY)
            .await?;
        self.map.remove_item(&mut self.buffer, &CONFIG_KEY).await
    }
}

#[cfg(test)]
mod tests;
