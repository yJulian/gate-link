//! The Matter firmware: the local gate control of the `gate-board` crate,
//! controlled over Matter (`matter-core`) - on Wi-Fi or on Thread.
//!
//! Which of the two is decided when the device is added to a Matter network
//! ("commissioned", over Bluetooth). It can only ask for one at a time:
//! Wi-Fi at first, and a press of the BOOT button changes that. From then on
//! the network it was given decides. BOOT held for 5 s at boot forgets it.

#![no_std]
#![no_main]
#![recursion_limit = "256"]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

extern crate alloc;

#[cfg(feature = "emu-radio")]
mod emu_radio;

use alloc::boxed::Box;
use core::convert::Infallible;
use core::pin::pin;

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer};
use esp_hal::clock::CpuClock;
use esp_hal::gpio::Input;
use esp_hal::peripherals::{ADC1, BT, IEEE802154, RNG, WIFI};
use esp_hal::rng::{Trng, TrngSource};
use esp_hal::timer::timg::TimerGroup;
use gate_board::storage::{self, Partition, SharedFlash, StorageError};
use gate_board::{BoardPins, Hooks, board, boot_button, gate, mk_static, outputs};
use gate_core::Output;
use log::{error, info, warn};
use matter_core::setup::Setup;
use matter_core::{Gate, Outputs, node};
use rs_matter_embassy::enet::net::StaticPool;
use rs_matter_embassy::matter::crypto::{Crypto, default_crypto};
use rs_matter_embassy::matter::dm::clusters::net_comm::NetworkType;
use rs_matter_embassy::matter::dm::devices::test::{DAC_PRIVKEY, TEST_DEV_ATT};
use rs_matter_embassy::matter::dm::endpoints::ROOT_ENDPOINT_ID;
use rs_matter_embassy::matter::dm::{Async, EmptyHandler};
use rs_matter_embassy::matter::error::Error;
use rs_matter_embassy::matter::persist::KV_BUF_SIZE;
use rs_matter_embassy::matter::utils::init::InitMaybeUninit;
use rs_matter_embassy::persist::SeqMapKvBlobStore;
use rs_matter_embassy::rand::ChaCha20Rng;
use rs_matter_embassy::rand::rand_core::SeedableRng;
use rs_matter_embassy::stack::MatterStack;
use rs_matter_embassy::stack::any::AnyNetDriver;
use rs_matter_embassy::stack::eth::NoEthernet;
use rs_matter_embassy::stack::wireless::BTP_BUMP_SIZE;
#[cfg(not(feature = "emu-radio"))]
use rs_matter_embassy::wireless::EmbassyThread;
#[cfg(feature = "emu-radio")]
use rs_matter_embassy::wireless::OtThreadRunner;
use rs_matter_embassy::wireless::esp::{EspThreadRadio, EspWifiRadio};
use rs_matter_embassy::wireless::{EmbassyAnyNetwork, EmbassyWifi, select_net_type};
use tinyrlibc as _;

esp_bootloader_esp_idf::esp_app_desc!();

/// Memory the Matter stack runs its futures in. The firmware reboots with
/// "Out of bump memory" if it's too little.
const BUMP_SIZE: usize = 30_000 + BTP_BUMP_SIZE;

type Stack = MatterStack<'static, BUMP_SIZE, EmbassyAnyNetwork>;

/// Where Matter keeps its fabrics, networks and so on (`partitions.csv`).
const MATTER_PARTITION: &str = "matter";

/// After Matter failed for good, before it is tried again with a reboot.
const RESTART_AFTER: Duration = Duration::from_secs(60);

static GATE_CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

const HOOKS: Hooks = Hooks {
    state_changed: || GATE_CHANGED.signal(()),
    currents_measured: || GATE_CHANGED.signal(()),
};

struct BoardOutputs;

impl Outputs for BoardOutputs {
    fn set(&self, output: Output, on: bool) {
        outputs::set(output, on);
    }

    fn states(&self) -> [bool; 3] {
        outputs::states()
    }
}

#[panic_handler]
fn panic(panic_info: &core::panic::PanicInfo) -> ! {
    error!("{}", panic_info);
    // Every relay and triac off - the output expander isn't reset with the
    // chip - then reboot rather than hang: a hung controller ignores the
    // push button and the light barriers until someone power-cycles it.
    board::release_all_outputs();
    esp_hal::system::software_reset()
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let mut peripherals = esp_hal::init(config);

    // First of all every relay and triac off: the output expander keeps its
    // state across a reset of the chip.
    gate_board::take_over_outputs(peripherals.I2C0, peripherals.GPIO8, peripherals.GPIO10);

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 64 * 1024);
    esp_alloc::heap_allocator!(size: 72 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    info!("Embassy initialized!");

    // Before the ADC goes to the current sensors.
    let rng = seeded_rng(peripherals.RNG, peripherals.ADC1.reborrow());

    let flash = storage::share(peripherals.FLASH);

    // Before - and working without - any networking.
    let pins = BoardPins {
        input_interrupt: peripherals.GPIO3,
        current_a: peripherals.GPIO0,
        current_b: peripherals.GPIO1,
        adc: peripherals.ADC1,
    };
    gate_board::start(pins, flash, HOOKS);

    let button = boot_button::button(peripherals.GPIO9);
    if boot_button::held_for(&button, boot_button::RESET_HOLD).await {
        warn!("BOOT button held - forgetting every Matter network");
        if let Err(err) = forget_networks(flash).await {
            error!("Failed to erase the Matter partition: {err:?}");
        }
    }

    let radios = Radios {
        wifi: peripherals.WIFI,
        ieee802154: peripherals.IEEE802154,
        bt: peripherals.BT,
    };
    match run_matter(spawner, flash, rng, radios, button).await {
        Ok(never) => match never {},
        Err(err) => error!("Matter failed: {err:?} - local control only"),
    }

    // Local control goes on; try again once the gate isn't in use.
    loop {
        Timer::after(RESTART_AFTER).await;
        if !gate::controls().warning_light_active() {
            esp_hal::system::software_reset();
        }
    }
}

struct Radios {
    wifi: WIFI<'static>,
    #[cfg_attr(feature = "emu-radio", expect(dead_code))]
    ieee802154: IEEE802154<'static>,
    bt: BT<'static>,
}

#[derive(Debug)]
#[expect(dead_code, reason = "only printed")]
enum MatterError {
    Flash(StorageError),
    Matter(Error),
    Stopped,
}

impl From<StorageError> for MatterError {
    fn from(err: StorageError) -> Self {
        MatterError::Flash(err)
    }
}

impl From<Error> for MatterError {
    fn from(err: Error) -> Self {
        MatterError::Matter(err)
    }
}

/// Runs Matter for good; returns only if that fails.
#[allow(
    clippy::large_stack_frames,
    reason = "one large future, held by main for good"
)]
async fn run_matter(
    spawner: Spawner,
    flash: &'static SharedFlash,
    mut rng: ChaCha20Rng,
    radios: Radios,
    button: Input<'static>,
) -> Result<Infallible, MatterError> {
    // Not in the match itself, which would hold the lock while saving.
    let saved = storage::load::<Setup>(&mut *flash.lock().await).await;
    let setup = match saved {
        Some(setup) => setup,
        None => {
            let setup = Setup::new(&mut rng);
            storage::save(&mut *flash.lock().await, &setup).await?;
            setup
        }
    };
    let crypto = default_crypto(rng, DAC_PRIVKEY);
    let mut weak_rand = crypto.weak_rand()?;

    let partition = Partition::find(flash, MATTER_PARTITION).await?;
    let range = partition.range();
    let mut store = SeqMapKvBlobStore::new(partition, range);

    // Initialized in place: it's too large for the stack.
    let stack = {
        static STACK: gate_board::static_cell::StaticCell<Stack> =
            gate_board::static_cell::StaticCell::new();
        STACK.uninit().init_with(Stack::init(
            &node::BASIC_INFO,
            setup.comm_data().into(),
            &TEST_DEV_ATT,
        ))
    };
    let network = {
        // This reads all of the store, so any record must fit. On the heap
        // only for now, as Wi-Fi and Bluetooth need that later.
        let mut buf = alloc::vec![0; KV_BUF_SIZE];
        select_net_type(stack, &mut store, &mut buf, setup.network.into()).await?
    };
    let stack: &'static Stack = stack;
    info!("Matter over {network:?}");

    let gate = Gate {
        controls: gate::controls(),
        outputs: &BoardOutputs,
        changed: &GATE_CHANGED,
    };
    let root = EmptyHandler.chain(
        |e, _| e == ROOT_ENDPOINT_ID,
        Async(MatterStack::<0, EmbassyAnyNetwork>::root_handler(
            stack.matter(),
            &(),
            &mut weak_rand,
        )),
    );
    let handler = node::handler(gate, &mut weak_rand, root);

    stack.startup(&crypto, &mut store).await?;
    if !stack.matter().has_fabrics() {
        info!(
            "Add the gate with the code above, to a network of the kind {:?}. \
             Press BOOT to change to {:?}.",
            setup.network,
            setup.network.other()
        );
    }
    spawner.spawn(network_button(button, stack, flash, setup).unwrap());

    let kv = stack.matter().kv(store);
    let driver: AnyNetDriver<NoEthernet, _, _> = match network {
        NetworkType::Thread => {
            let ot = stack
                .context()
                .net_context()
                .ot()
                .ok_or(MatterError::Stopped)?;
            let (rand, ble) = (crypto.rand()?, stack.context().ble_context());
            let eui64 = EspThreadRadio::ieee_eui64();
            #[cfg(not(feature = "emu-radio"))]
            let thread = EmbassyThread::wrap(
                EspThreadRadio::new(radios.ieee802154, radios.bt),
                rand,
                eui64,
                &kv,
                ot,
                ble,
                true,
            );
            #[cfg(feature = "emu-radio")]
            let thread = emu_radio::EmuThread {
                runner: OtThreadRunner::new(rand, eui64, &kv, ot, ble, true),
                bt: radios.bt,
            };
            AnyNetDriver::Thread(thread)
        }
        _ => AnyNetDriver::Wifi(EmbassyWifi::wrap(
            EspWifiRadio::new(radios.wifi, radios.bt),
            mk_static!(StaticPool, StaticPool::new()),
            weak_rand,
            true,
            stack
                .context()
                .net_context()
                .enet()
                .ok_or(MatterError::Stopped)?,
            stack.context().ble_context(),
        )),
    };
    let handler = (node::node(network), handler);
    // Bluetooth stops before the network starts: the emulator can't do both
    // at once.
    #[cfg(feature = "emu-radio")]
    pin!(stack.run_no_coex(driver, &crypto, handler, &kv, ())).await?;
    #[cfg(not(feature = "emu-radio"))]
    pin!(stack.run(driver, &crypto, handler, &kv, ())).await?;
    Err(MatterError::Stopped)
}

/// A press of BOOT changes which kind of network to ask for - as long as the
/// device isn't in one.
#[embassy_executor::task]
#[allow(
    clippy::large_stack_frames,
    reason = "only to save the choice, right before the reboot"
)]
async fn network_button(
    mut button: Input<'static>,
    stack: &'static Stack,
    flash: &'static SharedFlash,
    mut setup: Setup,
) {
    // Still held from the reset at boot?
    button.wait_for_high().await;
    loop {
        button.wait_for_low().await;
        Timer::after(Duration::from_millis(50)).await;
        if button.is_high() {
            continue;
        }
        // Not before it's released: BOOT held during a reset starts the ROM
        // download mode instead of the firmware.
        button.wait_for_high().await;
        if stack.matter().has_fabrics() {
            info!("BOOT ignored: the gate is in a Matter network");
            continue;
        }
        setup.network = setup.network.other();
        match Box::pin(storage::save(&mut *flash.lock().await, &setup)).await {
            Ok(()) => info!("Changing to {:?}", setup.network),
            Err(err) => {
                error!("Failed to save the network kind: {err:?}");
                continue;
            }
        }
        // A movement would be cut off by the reboot.
        while gate::controls().warning_light_active() {
            Timer::after(Duration::from_millis(100)).await;
        }
        Timer::after(Duration::from_millis(100)).await;
        esp_hal::system::software_reset();
    }
}

/// Erases everything Matter saved: as if it had never been in a network. The
/// passcode, the gate's position and its travel times stay.
async fn forget_networks(flash: &'static SharedFlash) -> Result<(), StorageError> {
    Partition::find(flash, MATTER_PARTITION)
        .await?
        .erase_all()
        .await
}

/// The random numbers for all keys.
///
/// The chip's true random numbers need ADC1 as their noise source, which the
/// motor current sensors use all the time. So they only seed a cryptographic
/// generator, and the ADC is free again when this returns.
fn seeded_rng(rng: RNG<'_>, adc: ADC1<'_>) -> ChaCha20Rng {
    let mut seed = [0u8; 32];
    let _source = TrngSource::new(rng, adc);
    let trng = Trng::try_new().expect("its source was just enabled");
    trng.read(&mut seed);
    drop(trng);
    ChaCha20Rng::from_seed(seed)
}
