//! The Matter firmware: the local gate control of the `gate-board` crate,
//! controlled over Matter (`matter-core`) - on Wi-Fi (`--features wifi`) or
//! on Thread (`--features thread`), chosen when building.
//!
//! It's added to a Matter network ("commissioned") over Bluetooth. BOOT held
//! for 5 s at boot forgets every network it was added to.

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

#[cfg(not(any(feature = "wifi", feature = "thread")))]
compile_error!("Choose the network: `--features wifi` or `--features thread`.");
#[cfg(all(feature = "wifi", feature = "thread"))]
compile_error!("Only one network: `--features wifi` or `--features thread`, not both.");

#[cfg(feature = "emu-radio")]
mod emu_radio;

use core::convert::Infallible;
use core::pin::pin;

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer};
use esp_hal::clock::CpuClock;
#[cfg(all(feature = "thread", not(feature = "emu-radio")))]
use esp_hal::peripherals::IEEE802154;
#[cfg(feature = "wifi")]
use esp_hal::peripherals::WIFI;
use esp_hal::peripherals::{ADC1, BT, RNG};
use esp_hal::rng::{Trng, TrngSource};
use esp_hal::timer::timg::TimerGroup;
use gate_board::storage::{self, Partition, SharedFlash, StorageError};
use gate_board::{BoardPins, Hooks, board, boot_button, gate, mk_static, outputs};
use gate_core::Output;
use log::{error, info, warn};
use matter_core::node::{self, Clusters, Scenes};
use matter_core::setup::Setup;
use matter_core::{Gate, Outputs};
#[cfg(feature = "wifi")]
use rs_matter_embassy::enet::net::StaticPool;
use rs_matter_embassy::matter::crypto::{Crypto, default_crypto};
use rs_matter_embassy::matter::dm::clusters::net_comm::NetworkType;
use rs_matter_embassy::matter::dm::devices::test::{DAC_PRIVKEY, TEST_DEV_ATT};
use rs_matter_embassy::matter::dm::endpoints::ROOT_ENDPOINT_ID;
use rs_matter_embassy::matter::dm::{Async, EmptyHandler};
use rs_matter_embassy::matter::error::Error;
use rs_matter_embassy::matter::utils::init::InitMaybeUninit;
use rs_matter_embassy::persist::SeqMapKvBlobStore;
use rs_matter_embassy::rand::ChaCha20Rng;
use rs_matter_embassy::rand::rand_core::SeedableRng;
use rs_matter_embassy::stack::MatterStack;
use rs_matter_embassy::stack::wireless::BTP_BUMP_SIZE;
#[cfg(all(feature = "thread", not(feature = "emu-radio")))]
use rs_matter_embassy::wireless::EmbassyThread;
#[cfg(feature = "thread")]
use rs_matter_embassy::wireless::EmbassyThreadNetwork as Network;
#[cfg(feature = "emu-radio")]
use rs_matter_embassy::wireless::OtThreadRunner;
#[cfg(feature = "thread")]
use rs_matter_embassy::wireless::esp::EspThreadRadio;
#[cfg(feature = "wifi")]
use rs_matter_embassy::wireless::esp::EspWifiRadio;
#[cfg(feature = "wifi")]
use rs_matter_embassy::wireless::{EmbassyWifi, EmbassyWifiNetwork as Network};
use tinyrlibc as _;

esp_bootloader_esp_idf::esp_app_desc!();

/// Memory the Matter stack runs its futures in. The firmware reboots with
/// "Out of bump memory" if it's too little.
const BUMP_SIZE: usize = 30_000 + BTP_BUMP_SIZE;

type Stack = MatterStack<'static, BUMP_SIZE, Network>;

#[cfg(feature = "wifi")]
const NETWORK: NetworkType = NetworkType::Wifi;
#[cfg(feature = "thread")]
const NETWORK: NetworkType = NetworkType::Thread;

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
async fn main(_spawner: Spawner) -> ! {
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
        #[cfg(feature = "wifi")]
        wifi: peripherals.WIFI,
        #[cfg(all(feature = "thread", not(feature = "emu-radio")))]
        ieee802154: peripherals.IEEE802154,
        bt: peripherals.BT,
    };
    match run_matter(flash, rng, radios).await {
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
    #[cfg(feature = "wifi")]
    wifi: WIFI<'static>,
    #[cfg(all(feature = "thread", not(feature = "emu-radio")))]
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
    flash: &'static SharedFlash,
    mut rng: ChaCha20Rng,
    radios: Radios,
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
    let stack: &'static Stack = {
        static STACK: gate_board::static_cell::StaticCell<Stack> =
            gate_board::static_cell::StaticCell::new();
        STACK.uninit().init_with(Stack::init(
            &node::BASIC_INFO,
            setup.comm_data().into(),
            &TEST_DEV_ATT,
        ))
    };
    info!("Matter over {NETWORK:?}");

    let gate = Gate {
        controls: gate::controls(),
        outputs: &BoardOutputs,
        changed: &GATE_CHANGED,
    };
    let scenes = mk_static!(Scenes, Scenes::new());
    let clusters = mk_static!(
        Clusters<'static>,
        Clusters::new(gate, scenes, &mut weak_rand)
    );
    let root = EmptyHandler.chain(
        |e, _| e == ROOT_ENDPOINT_ID,
        Async(MatterStack::<0, Network>::root_handler(
            stack.matter(),
            &(),
            &mut weak_rand,
        )),
    );
    let handler = clusters.handler(stack.matter(), &mut weak_rand, root);
    let handler = (node::node(NETWORK), handler);

    stack.startup(&crypto, &mut store).await?;
    if !stack.matter().has_fabrics() {
        info!("Add the gate to a {NETWORK:?} network with the code above.");
    }

    let kv = stack.matter().kv(store);

    #[cfg(feature = "wifi")]
    pin!(stack.run_wifi(
        EmbassyWifi::new(
            EspWifiRadio::new(radios.wifi, radios.bt),
            mk_static!(StaticPool, StaticPool::new()),
            weak_rand,
            true,
            stack,
        ),
        &crypto,
        handler,
        &kv,
        (),
    ))
    .await?;

    #[cfg(all(feature = "thread", not(feature = "emu-radio")))]
    pin!(stack.run_thread(
        EmbassyThread::new(
            EspThreadRadio::new(radios.ieee802154, radios.bt),
            crypto.rand()?,
            EspThreadRadio::ieee_eui64(),
            &kv,
            stack,
            true,
        ),
        &crypto,
        handler,
        &kv,
        (),
    ))
    .await?;

    // Bluetooth stops before Thread starts: the emulator can't do both at
    // once.
    #[cfg(feature = "emu-radio")]
    pin!(stack.run_thread_no_coex(
        emu_radio::EmuThread {
            runner: OtThreadRunner::new(
                crypto.rand()?,
                EspThreadRadio::ieee_eui64(),
                &kv,
                stack.context().net_context(),
                stack.context().ble_context(),
                true,
            ),
            bt: radios.bt,
        },
        &crypto,
        handler,
        &kv,
        (),
    ))
    .await?;

    Err(MatterError::Stopped)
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
