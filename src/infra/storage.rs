//! Persists `AppConfig` and `GateState` in the dedicated flash data partition
//! (`app_cfg`, see `partitions.csv`). The record format (a `sequential-storage`
//! log-structured map with wear-leveling and power-loss safety) lives in
//! `app_core::storage`, where it's tested; this module only finds the
//! partition.
//!
//! `esp_storage::FlashStorage::new` panics if constructed more than once, so callers
//! must create exactly one `FlashStorage` at boot (see `src/bin/main.rs`, where it's
//! wrapped in a [`SharedFlash`] mutex) and pass a `&mut` reference into
//! these functions rather than each function constructing its own.

use app_core::config::AppConfig;
use app_core::storage::{GateState, LearnedTravelTimes, Store};
use app_core::thread::ThreadSettings;
use embassy_embedded_hal::adapter::BlockingAsync;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use esp_bootloader_esp_idf::partitions::{
    self, DataPartitionSubType, FlashRegion, NorFlashRegion, PartitionType,
};
use esp_storage::FlashStorage;

/// The one `FlashStorage` instance, shared between whoever needs flash at
/// runtime (the gate task persisting its state, provisioning saving config).
pub type SharedFlash = Mutex<CriticalSectionRawMutex, FlashStorage<'static>>;

/// Large enough to cover our whole (4-entry) partition table; doesn't need to reach
/// `partitions::PARTITION_TABLE_MAX_LEN` since our entries are all near the start.
const PARTITION_TABLE_SCRATCH_LEN: usize = 512;

#[derive(Debug)]
pub enum StorageError {
    Partition(partitions::Error),
    PartitionNotFound,
    Storage(sequential_storage::Error<partitions::Error>),
}

impl From<sequential_storage::Error<partitions::Error>> for StorageError {
    fn from(e: sequential_storage::Error<partitions::Error>) -> Self {
        StorageError::Storage(e)
    }
}

type AppCfgStore<'r, 'a, 'f> = Store<BlockingAsync<NorFlashRegion<'r, 'a, 'f>>>;

/// Finds the `app_cfg` partition.
fn partition<'a, 'f>(flash: &'a mut FlashStorage<'f>) -> Result<FlashRegion<'a, 'f>, StorageError> {
    let mut scratch = [0u8; PARTITION_TABLE_SCRATCH_LEN];
    let entry = partitions::read_partition_table(flash, &mut scratch)
        .map_err(StorageError::Partition)?
        .find_partition(PartitionType::Data(DataPartitionSubType::Undefined))
        .map_err(StorageError::Partition)?
        .ok_or(StorageError::PartitionNotFound)?;
    Ok(entry.as_flash_region(flash))
}

fn open<'r, 'a, 'f>(
    partition: &'r mut FlashRegion<'a, 'f>,
) -> Result<AppCfgStore<'r, 'a, 'f>, StorageError> {
    let flash = partition.as_nor_flash().map_err(StorageError::Partition)?;
    Ok(Store::new(BlockingAsync::new(flash)))
}

/// Loads the stored config, if any. Missing partition data, a missing item, or a
/// deserialization error are all treated the same way: "nothing is configured yet",
/// which is what tells `main()` to fall into provisioning mode.
pub async fn load(flash: &mut FlashStorage<'_>) -> Option<AppConfig> {
    let mut partition = partition(flash)
        .inspect_err(|err| log::warn!("app_cfg partition lookup failed: {err:?}"))
        .ok()?;
    let mut store = open(&mut partition)
        .inspect_err(|err| log::warn!("Opening app_cfg failed: {err:?}"))
        .ok()?;
    store
        .load_config()
        .await
        .inspect_err(|err| log::warn!("Reading stored config failed: {err:?}"))
        .ok()
        .flatten()
}

pub async fn save(flash: &mut FlashStorage<'_>, cfg: &AppConfig) -> Result<(), StorageError> {
    open(&mut partition(flash)?)?.save_config(cfg).await?;
    Ok(())
}

/// Loads the persisted gate position/wind-lock state, if any. Missing data is
/// treated as "never saved", which is what tells the caller to fall back to
/// `GateState::default()` (closed, unlocked).
pub async fn load_gate_state(flash: &mut FlashStorage<'_>) -> Option<GateState> {
    let mut partition = partition(flash)
        .inspect_err(|err| log::warn!("app_cfg partition lookup failed: {err:?}"))
        .ok()?;
    let mut store = open(&mut partition)
        .inspect_err(|err| log::warn!("Opening app_cfg failed: {err:?}"))
        .ok()?;
    store
        .load_gate_state()
        .await
        .inspect_err(|err| log::warn!("Reading stored gate state failed: {err:?}"))
        .ok()
        .flatten()
}

pub async fn save_gate_state(
    flash: &mut FlashStorage<'_>,
    state: &GateState,
) -> Result<(), StorageError> {
    open(&mut partition(flash)?)?.save_gate_state(state).await?;
    Ok(())
}

/// Loads the travel times learned from the motor current, if any.
pub async fn load_travel_times(flash: &mut FlashStorage<'_>) -> Option<LearnedTravelTimes> {
    let mut partition = partition(flash)
        .inspect_err(|err| log::warn!("app_cfg partition lookup failed: {err:?}"))
        .ok()?;
    let mut store = open(&mut partition)
        .inspect_err(|err| log::warn!("Opening app_cfg failed: {err:?}"))
        .ok()?;
    store
        .load_travel_times()
        .await
        .inspect_err(|err| log::warn!("Reading learned travel times failed: {err:?}"))
        .ok()
        .flatten()
}

pub async fn save_travel_times(
    flash: &mut FlashStorage<'_>,
    times: &LearnedTravelTimes,
) -> Result<(), StorageError> {
    open(&mut partition(flash)?)?
        .save_travel_times(times)
        .await?;
    Ok(())
}

/// Loads what OpenThread saved, if anything (see `infra::thread`).
pub async fn load_thread_settings(flash: &mut FlashStorage<'_>) -> ThreadSettings {
    let load = async {
        let mut partition = partition(flash)?;
        Ok::<_, StorageError>(open(&mut partition)?.load_thread_settings().await?)
    };
    load.await
        .inspect_err(|err| log::warn!("Reading Thread settings failed: {err:?}"))
        .unwrap_or_default()
}

pub async fn save_thread_settings(
    flash: &mut FlashStorage<'_>,
    settings: &ThreadSettings,
) -> Result<(), StorageError> {
    open(&mut partition(flash)?)?
        .save_thread_settings(settings)
        .await?;
    Ok(())
}

/// Clears the stored config so the next boot falls into provisioning mode.
pub async fn erase(flash: &mut FlashStorage<'_>) -> Result<(), StorageError> {
    open(&mut partition(flash)?)?.erase_config().await?;
    Ok(())
}
