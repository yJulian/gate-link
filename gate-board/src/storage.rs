//! The flash: the records of the `app_cfg` partition, and raw access to
//! further partitions (see `partitions.csv`). The record format (a
//! `sequential-storage` log-structured map with wear-leveling and power-loss
//! safety) lives in [`gate_core::storage`], where it's tested; this module
//! only finds the partition.
//!
//! `esp_storage::FlashStorage::new` panics if constructed more than once, so a
//! firmware must create exactly one at boot ([`share`]) and pass it around.

use core::ops::Range;

use embassy_embedded_hal::adapter::BlockingAsync;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embedded_storage_async::nor_flash::{ErrorType, MultiwriteNorFlash, NorFlash, ReadNorFlash};
use esp_bootloader_esp_idf::partitions::{self, FlashRegion, NorFlashRegion};
use esp_hal::peripherals::FLASH;
use esp_storage::{FlashStorage, FlashStorageError};
use gate_core::storage::{Record, Store};

/// The one `FlashStorage` instance, shared between whoever needs flash at
/// runtime (the gate task persisting its state, the network configuration).
pub type SharedFlash = Mutex<CriticalSectionRawMutex, FlashStorage<'static>>;

/// Where all [`Record`]s are.
const RECORDS_PARTITION: &str = "app_cfg";

/// Large enough to cover our whole partition table; doesn't need to reach
/// `partitions::PARTITION_TABLE_MAX_LEN` since our entries are all near the start.
const PARTITION_TABLE_SCRATCH_LEN: usize = 512;

#[derive(Debug)]
pub enum StorageError {
    Partition(partitions::Error),
    PartitionNotFound,
    Flash(FlashStorageError),
    Storage(sequential_storage::Error<partitions::Error>),
}

impl From<sequential_storage::Error<partitions::Error>> for StorageError {
    fn from(e: sequential_storage::Error<partitions::Error>) -> Self {
        StorageError::Storage(e)
    }
}

/// Wraps the flash for sharing. Once per boot (see the module docs).
pub fn share(flash: FLASH<'static>) -> &'static SharedFlash {
    crate::mk_static!(SharedFlash, Mutex::new(FlashStorage::new(flash)))
}

/// Finds the partition labelled `label`.
fn find<'a, 'f>(
    flash: &'a mut FlashStorage<'f>,
    label: &str,
) -> Result<(FlashRegion<'a, 'f>, u32), StorageError> {
    let mut scratch = [0u8; PARTITION_TABLE_SCRATCH_LEN];
    let entry = partitions::read_partition_table(flash, &mut scratch)
        .map_err(StorageError::Partition)?
        .iter()
        .find(|entry| entry.label_as_str() == label)
        .ok_or(StorageError::PartitionNotFound)?;
    let offset = entry.offset();
    Ok((entry.as_flash_region(flash), offset))
}

type RecordStore<'r, 'a, 'f> = Store<BlockingAsync<NorFlashRegion<'r, 'a, 'f>>>;

fn records<'a, 'f>(flash: &'a mut FlashStorage<'f>) -> Result<FlashRegion<'a, 'f>, StorageError> {
    Ok(find(flash, RECORDS_PARTITION)?.0)
}

fn open<'r, 'a, 'f>(
    partition: &'r mut FlashRegion<'a, 'f>,
) -> Result<RecordStore<'r, 'a, 'f>, StorageError> {
    let flash = partition.as_nor_flash().map_err(StorageError::Partition)?;
    Ok(Store::new(BlockingAsync::new(flash)))
}

async fn try_load<R: Record>(flash: &mut FlashStorage<'_>) -> Result<Option<R>, StorageError> {
    Ok(open(&mut records(flash)?)?.load().await?)
}

/// Loads a record. Anything that can't be read counts as never saved.
pub async fn load<R: Record>(flash: &mut FlashStorage<'_>) -> Option<R> {
    try_load(flash)
        .await
        .inspect_err(|err| log::warn!("Reading record {} failed: {err:?}", R::KEY))
        .ok()
        .flatten()
}

pub async fn save<R: Record>(flash: &mut FlashStorage<'_>, record: &R) -> Result<(), StorageError> {
    Ok(open(&mut records(flash)?)?.save(record).await?)
}

/// Removes a record, so it's as if it was never saved.
pub async fn remove<R: Record>(flash: &mut FlashStorage<'_>) -> Result<(), StorageError> {
    Ok(open(&mut records(flash)?)?.remove::<R>().await?)
}

/// A whole partition as async NOR flash of its own, for a library that
/// keeps its flash for good. Takes the shared flash only for the duration
/// of each operation.
pub struct Partition {
    flash: &'static SharedFlash,
    offset: u32,
    len: u32,
}

impl Partition {
    pub async fn find(flash: &'static SharedFlash, label: &str) -> Result<Self, StorageError> {
        let mut guard = flash.lock().await;
        let (region, offset) = find(&mut guard, label)?;
        let len = region.partition_size() as u32;
        Ok(Partition { flash, offset, len })
    }

    /// All of it.
    pub fn range(&self) -> Range<u32> {
        0..self.len
    }

    pub async fn erase_all(&mut self) -> Result<(), StorageError> {
        NorFlash::erase(self, 0, self.len)
            .await
            .map_err(StorageError::Flash)
    }

    /// The absolute address of `offset..offset + len`, if it's all inside.
    fn address(&self, offset: u32, len: usize) -> Result<u32, FlashStorageError> {
        match offset.checked_add(len as u32) {
            Some(end) if end <= self.len => Ok(self.offset + offset),
            _ => Err(FlashStorageError::OutOfBounds),
        }
    }
}

impl ErrorType for Partition {
    type Error = FlashStorageError;
}

impl ReadNorFlash for Partition {
    const READ_SIZE: usize =
        <FlashStorage<'static> as embedded_storage::nor_flash::ReadNorFlash>::READ_SIZE;

    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        let address = self.address(offset, bytes.len())?;
        self.flash.lock().await.read(address, bytes)
    }

    fn capacity(&self) -> usize {
        self.len as usize
    }
}

impl NorFlash for Partition {
    const WRITE_SIZE: usize =
        <FlashStorage<'static> as embedded_storage::nor_flash::NorFlash>::WRITE_SIZE;
    const ERASE_SIZE: usize =
        <FlashStorage<'static> as embedded_storage::nor_flash::NorFlash>::ERASE_SIZE;

    async fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        let start = self.address(from, to.saturating_sub(from) as usize)?;
        self.flash
            .lock()
            .await
            .erase(start, start + to.saturating_sub(from))
    }

    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        let address = self.address(offset, bytes.len())?;
        self.flash.lock().await.write(address, bytes)
    }
}

impl MultiwriteNorFlash for Partition {}
