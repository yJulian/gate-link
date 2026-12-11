//! The 802.15.4 radio for a firmware that runs in esp-emu - never on a chip.
//!
//! The emulator doesn't model the radio's registers, which esp-radio drives.
//! What it has instead (`--thread-sim`) is a replacement for ESP-IDF's C
//! driver: it finds the driver's functions by name in the ELF file and does
//! their work itself. So this is that driver's interface with nothing behind
//! it, used like the real one. Everything above it - OpenThread, Matter, the
//! gate - is what runs on the chip (`emu/test_matter_thread.py`).

use core::ffi::c_void;
use core::hint::black_box;
use core::ptr::null_mut;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use esp_hal::peripherals::BT;
use esp_radio_rtos_driver::task_create;
use esp_rtos::CurrentThreadHandle;
use openthread::{
    Capabilities, Config, PsduRxInfo, PsduTxInfo, Radio, RadioCaps, RadioErrorKind, RadioEvent,
    SrcMatchConfig,
};
use rs_matter_embassy::matter::crypto::CryptoRng;
use rs_matter_embassy::matter::error::Error;
use rs_matter_embassy::matter::persist::KvBlobStoreAccess;
use rs_matter_embassy::ot::OtNetCtl;
use rs_matter_embassy::stack::wireless::{
    GattDriver, GattTask, ThreadCoexDriver, ThreadCoexTask, ThreadDriver, ThreadTask,
};
use rs_matter_embassy::wireless::OtThreadRunner;
use rs_matter_embassy::wireless::esp::EspGattPeripheral;

/// What `EmbassyThread` with an `EspThreadRadio` is on the chip: Thread over
/// [`EmuRadio`], Bluetooth as ever.
pub struct EmuThread<'a, K, C> {
    pub runner: OtThreadRunner<'a, K, C>,
    pub bt: BT<'static>,
}

impl<K: KvBlobStoreAccess, C: CryptoRng + Copy> ThreadDriver for EmuThread<'_, K, C> {
    type NetCtl<'t>
        = &'t OtNetCtl<'t>
    where
        Self: 't;

    async fn run<A: ThreadTask>(&mut self, task: A) -> Result<(), Error> {
        self.runner.run(EmuRadio::new(), task).await
    }
}

impl<K: KvBlobStoreAccess, C: CryptoRng + Copy> ThreadCoexDriver for EmuThread<'_, K, C> {
    async fn run<A: ThreadCoexTask>(&mut self, task: A) -> Result<(), Error> {
        let gatt = EspGattPeripheral::new(
            self.bt.reborrow(),
            self.runner.ble_rand(),
            self.runner.ble_context(),
        );
        self.runner.run_coex(EmuRadio::new(), gatt, task).await
    }
}

impl<K, C: CryptoRng + Copy> GattDriver for EmuThread<'_, K, C> {
    async fn run<A: GattTask>(&mut self, mut task: A) -> Result<(), Error> {
        task.run(EspGattPeripheral::new(
            self.bt.reborrow(),
            self.runner.ble_rand(),
            self.runner.ble_context(),
        ))
        .await
    }
}

/// Length byte and PSDU, as the driver has them.
type Frame = [u8; 128];

static RECEIVED: Channel<CriticalSectionRawMutex, Frame, 16> = Channel::new();
static SENT: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// ESP-IDF driver functions, for the emulator to replace.
macro_rules! replaced_by_the_emulator {
    ($($name:ident($($arg:ident: $ty:ty),*);)*) => {$(
        #[unsafe(no_mangle)]
        #[inline(never)]
        extern "C" fn $name($($arg: $ty),*) -> i32 {
            $(black_box($arg);)*
            // Or the linker makes one of all functions that look the same.
            black_box(stringify!($name).as_ptr());
            black_box(-1)
        }
    )*};
}

replaced_by_the_emulator! {
    esp_ieee802154_enable();
    esp_ieee802154_set_channel(channel: u8);
    esp_ieee802154_set_panid(pan_id: u16);
    esp_ieee802154_set_short_address(addr: u16);
    esp_ieee802154_set_extended_address(addr: *const u8);
    esp_ieee802154_set_rx_when_idle(on: bool);
    esp_ieee802154_receive();
    esp_ieee802154_transmit(frame: *const u8, cca: bool);
}

/// Called by the emulator, as by the driver's interrupt handler.
#[unsafe(no_mangle)]
extern "C" fn ieee802154_inner_receive_done(frame: *mut u8, _info: *mut u8) {
    let mut copy: Frame = [0; 128];
    // SAFETY: the emulator passes a frame: its length, then as many bytes.
    unsafe {
        let len = (*frame & 0x7f) as usize + 1;
        copy[..len].copy_from_slice(core::slice::from_raw_parts(frame, len));
    }
    // Full: lost, as over the air.
    let _ = RECEIVED.try_send(copy);
}

#[unsafe(no_mangle)]
extern "C" fn ieee802154_inner_transmit_done(_frame: *const u8, _ack: *const u8, _info: *mut u8) {
    SENT.signal(true);
}

#[unsafe(no_mangle)]
extern "C" fn esp_ieee802154_transmit_failed(_frame: *const u8, _error: i32) {
    SENT.signal(false);
}

/// The emulator makes its calls out of a `wfi` instruction, and waits for one
/// to return before it makes the next. From esp-rtos' idle loop they wouldn't:
/// that has no context of its own, and starts over after every interrupt. So
/// this thread stands in for it, below everything else: it is only paused.
extern "C" fn wait_for_calls(_: *mut c_void) {
    loop {
        esp_hal::interrupt::wait_for_interrupt();
    }
}

pub struct EmuRadio {
    channel: u8,
    /// What the emulator reads the frame to send from.
    out: Frame,
}

impl EmuRadio {
    pub fn new() -> Self {
        log::warn!("This firmware has no radio: it only works in the emulator");
        CurrentThreadHandle::get().set_priority(1);
        // SAFETY: it takes no parameter.
        unsafe { task_create("emu-radio", wait_for_calls, null_mut(), 0, None, 4096) };
        black_box(ieee802154_inner_receive_done as *const ());
        black_box(ieee802154_inner_transmit_done as *const ());
        black_box(esp_ieee802154_transmit_failed as *const ());
        EmuRadio {
            channel: 0,
            out: [0; 128],
        }
    }

    fn tune(&mut self, channel: u8) {
        if self.channel != channel {
            self.channel = channel;
            esp_ieee802154_set_channel(channel);
        }
    }
}

impl Default for EmuRadio {
    fn default() -> Self {
        Self::new()
    }
}

impl Radio for EmuRadio {
    type Error = RadioErrorKind;

    async fn init(&mut self) -> Result<RadioCaps, Self::Error> {
        if esp_ieee802154_enable() != 0 {
            return Err(RadioErrorKind::Other);
        }
        esp_ieee802154_set_rx_when_idle(true);
        // The same as the real one's.
        let mut caps = RadioCaps::new();
        caps.phy = Capabilities::ACK_TIMEOUT.union(Capabilities::CSMA_BACKOFF);
        Ok(caps)
    }

    async fn set_config(&mut self, config: &Config) -> Result<(), Self::Error> {
        if let Some(pan_id) = config.pan_id {
            esp_ieee802154_set_panid(pan_id);
        }
        if let Some(addr) = config.short_addr {
            esp_ieee802154_set_short_address(addr);
        }
        if let Some(addr) = config.ext_addr {
            esp_ieee802154_set_extended_address(addr.to_le_bytes().as_ptr());
        }
        Ok(())
    }

    async fn set_src_match_config(&mut self, _config: &SrcMatchConfig) -> Result<(), Self::Error> {
        Ok(())
    }

    async fn set_receive(&mut self, channel: u8) -> Result<(), Self::Error> {
        self.tune(channel);
        esp_ieee802154_receive();
        Ok(())
    }

    async fn set_sleep(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }

    async fn transmit(
        &mut self,
        psdu: &mut [u8],
        _psdu_tx: &mut PsduTxInfo,
        channel: u8,
        _power: i8,
        cca_threshold: Option<i8>,
        _ack_psdu_buf: &mut [u8],
    ) -> Result<Option<PsduRxInfo>, Self::Error> {
        self.tune(channel);
        self.out[0] = psdu.len() as u8;
        self.out[1..=psdu.len()].copy_from_slice(psdu);
        SENT.reset();
        esp_ieee802154_transmit(self.out.as_ptr(), cca_threshold.is_some());
        match SENT.wait().await {
            true => Ok(None),
            false => Err(RadioErrorKind::ChannelAccessFailure),
        }
    }

    async fn next_event(&mut self, psdu_buf: &mut [u8]) -> Result<RadioEvent, Self::Error> {
        let frame = RECEIVED.receive().await;
        let len = frame[0] as usize;
        let psdu = frame.get(1..=len).ok_or(RadioErrorKind::Other)?;
        psdu_buf
            .get_mut(..len)
            .ok_or(RadioErrorKind::Other)?
            .copy_from_slice(psdu);
        let mut info = PsduRxInfo::new(len, self.channel);
        info.rssi = Some(-40);
        Ok(RadioEvent::Rx(info))
    }
}
