#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use app_core::config::{AppConfig, Network};
use embassy_executor::Spawner;
use embassy_net::{Stack, StackResources};
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Timer};
use esp_hal::analog::adc::{Adc, AdcCalCurve, AdcConfig, Attenuation};
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{AnyPin, Input, InputConfig, Pin, Pull};
use esp_hal::i2c::master::{Config as I2cConfig, I2c, SoftwareTimeout};
use esp_hal::peripherals::{IEEE802154, WIFI};
use esp_hal::time::Rate;
use esp_hal::timer::timg::TimerGroup;
use esp_radio::wifi::{Interface, WifiController};
use esp_storage::FlashStorage;
use gate_core::PowerDirection;
use log::{error, info};
use mqtt_gate::app::{discovery, mqtt_handler};
use mqtt_gate::infra::mqtt_client::Resolver;
use mqtt_gate::infra::storage::SharedFlash;
use mqtt_gate::infra::{
    dhcp_server, mqtt_client, provisioning_http, reset_button, storage, thread, wifi_ap, wifi_sta,
};
use mqtt_gate::mk_static;
use mqtt_gate::physical::{self, board, gate_config};
use picoserve::AppBuilder as _;
use rand_chacha::ChaCha20Rng;

#[panic_handler]
fn panic(panic_info: &core::panic::PanicInfo) -> ! {
    error!("{}", panic_info);
    // Every relay and triac off - the output expander isn't reset with the
    // chip - then reboot rather than hang: a hung controller ignores the
    // push button and the light barriers until someone power-cycles it.
    board::release_all_outputs();
    esp_hal::system::software_reset()
}

extern crate alloc;

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

/// Drives the embassy-net stack for either the station or the access-point
/// interface (both are the same concrete `Interface` type from esp-radio).
#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static, Interface>) -> ! {
    runner.run().await
}

fn pulled_up_input(pin: AnyPin<'static>) -> Input<'static> {
    Input::new(pin, InputConfig::default().with_pull(Pull::Up))
}

/// Keeps a mode function alive (and with it whatever it owns, e.g. the Wi-Fi
/// controller) once all its work has been handed off to spawned tasks.
async fn idle_forever() -> ! {
    loop {
        Timer::after(Duration::from_secs(3600)).await;
    }
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // generator version: 1.3.0
    // generator parameters: --chip esp32c6 -o alloc -o unstable-hal -o wifi -o embassy -o ble-trouble -o log -o vscode -o zed -o ci

    esp_println::logger::init_logger_from_env();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let mut peripherals = esp_hal::init(config);

    // --- The gate-link board's wiring: see `physical::board`. Timing (run
    // times, per-leaf initial delays) lives in `physical::gate_config`. ---
    //
    // Every relay and triac sits behind the output expander, which keeps its
    // state across a reset of the chip: it is taken over first, before
    // anything else, so the motors are off as early as possible after reset.
    // Without it there is no local control at all, so this keeps trying.
    let i2c = I2c::new(
        peripherals.I2C0,
        I2cConfig::default()
            .with_frequency(Rate::from_khz(400))
            .with_software_timeout(SoftwareTimeout::Transaction(
                esp_hal::time::Duration::from_millis(10),
            )),
    )
    .expect("I2C config")
    .with_sda(peripherals.GPIO8)
    .with_scl(peripherals.GPIO10);
    board::install_bus(i2c);
    while let Err(err) = board::OUTPUTS.init() {
        error!("Output expander unreachable: {err:?} - retrying");
        let start = esp_hal::time::Instant::now();
        while start.elapsed() < esp_hal::time::Duration::from_millis(100) {}
    }

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 64 * 1024);
    esp_alloc::heap_allocator!(size: 64 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    info!("Embassy initialized!");

    // `FlashStorage::new` panics if called more than once, so this is the one and
    // only instance for the whole program's lifetime, shared behind a mutex - the
    // gate task persists position/wind-lock state through it while provisioning
    // may concurrently need it to save the submitted config.
    let flash = mk_static!(
        SharedFlash,
        Mutex::new(FlashStorage::new(peripherals.FLASH))
    );

    // GPIO9 = the board's BOOT button (SW2). Held for 5s at boot, this clears
    // the stored config and drops the device back into provisioning mode.
    let mut boot_button = pulled_up_input(peripherals.GPIO9.degrade());
    reset_button::check_and_maybe_erase(&mut boot_button, &mut *flash.lock().await).await;

    let app_config = storage::load(&mut *flash.lock().await).await;
    let gate_state = storage::load_gate_state(&mut *flash.lock().await)
        .await
        .unwrap_or_default();

    // Local gate control is started before - and independently of - any
    // networking: push button, radio remote, wind guard and light barriers
    // keep working without Wi-Fi/MQTT and even in provisioning mode.
    let relays = |power, direction| {
        PowerDirection::new(
            board::OUTPUTS.pin(power),
            board::OUTPUTS.pin(direction),
            gate_config::DIRECTION_RELAY_ENERGIZED_FOR,
            gate_config::RELAY_SETTLE,
        )
    };
    let leaf_a = physical::gate::MotorSettings {
        relays: relays(board::M1_PWR, board::M1_DIR),
        timing: gate_config::LEAF_A,
        initial_position: gate_state.leaf_a_position,
    };
    let leaf_b = physical::gate::MotorSettings {
        relays: relays(board::M2_PWR, board::M2_DIR),
        timing: gate_config::LEAF_B,
        initial_position: gate_state.leaf_b_position,
    };
    spawner.spawn(physical::gate::task(leaf_a, leaf_b, flash, gate_state.wind_locked).unwrap());
    spawner.spawn(physical::gate::warning_light_task(board::OUTPUTS.pin(board::SSR1)).unwrap());
    // INT_IN has its own pull-up on the board.
    let input_interrupt = Input::new(peripherals.GPIO3, InputConfig::default());
    spawner.spawn(physical::inputs::task(input_interrupt).unwrap());

    // Before the ADC goes to the current sensors (see `seeded_rng`).
    let thread_rng = matches!(
        app_config,
        Some(AppConfig {
            network: Network::Thread { .. },
            ..
        })
    )
    .then(|| thread::seeded_rng(peripherals.RNG, peripherals.ADC1.reborrow()));

    // Motor current sensors on ADC1 (11 dB: 0..~2.5 V, curve-calibrated to mV).
    let mut adc_config = AdcConfig::new();
    let sensor_a =
        adc_config.enable_pin_with_cal::<_, AdcCalCurve<_>>(peripherals.GPIO0, Attenuation::_11dB);
    let sensor_b =
        adc_config.enable_pin_with_cal::<_, AdcCalCurve<_>>(peripherals.GPIO1, Attenuation::_11dB);
    let adc = Adc::new(peripherals.ADC1, adc_config);
    spawner.spawn(physical::current::task(adc, sensor_a, sensor_b).unwrap());

    // The radio does one or the other, until the next reset (see Cargo.toml
    // on esp-radio): provisioning always takes Wi-Fi.
    match app_config {
        Some(cfg) => match cfg.network.clone() {
            Network::Wifi { ssid, password } => {
                let (controller, seed) = start_wifi(peripherals.WIFI).await;
                run_station_mode(spawner, controller, &ssid, &password, cfg, seed).await
            }
            Network::Thread { dataset } => {
                let rng = thread_rng.expect("made above for this network");
                run_thread_mode(spawner, peripherals.IEEE802154, rng, &dataset, cfg, flash).await
            }
        },
        None => {
            let (controller, seed) = start_wifi(peripherals.WIFI).await;
            run_provisioning_mode(spawner, controller, flash, seed).await
        }
    }
}

/// The Wi-Fi controller, and a random seed for the network stack.
async fn start_wifi(wifi: WIFI<'static>) -> (WifiController<'static>, u64) {
    match WifiController::new(wifi, Default::default()) {
        Ok(controller) => {
            let rng = esp_hal::rng::Rng::new();
            let seed = (rng.random() as u64) << 32 | rng.random() as u64;
            (controller, seed)
        }
        Err(err) => {
            error!("Failed to initialize Wi-Fi controller: {err:?} - local control only");
            idle_forever().await
        }
    }
}

#[allow(
    clippy::large_stack_frames,
    reason = "thread::start builds OpenThread's resources on the stack before mk_static! moves them into a StaticCell, once"
)]
async fn run_thread_mode(
    spawner: Spawner,
    radio: IEEE802154<'static>,
    rng: ChaCha20Rng,
    dataset: &[u8],
    cfg: AppConfig,
    flash: &'static SharedFlash,
) -> ! {
    info!("Joining the Thread network");
    match thread::start(spawner, radio, rng, dataset, flash).await {
        Ok((stack, ot)) => start_mqtt(spawner, stack, Resolver::Thread(ot), cfg),
        Err(err) => error!("Failed to start Thread: {err:?} - local control only"),
    }
    idle_forever().await
}

/// Starts everything that talks to the broker, on whatever network. None of
/// it blocks anything local: the network (re)connects in the background, and
/// the MQTT client waits for it on its own.
fn start_mqtt(spawner: Spawner, stack: Stack<'static>, resolver: Resolver, cfg: AppConfig) {
    spawner.spawn(mqtt_client::task(stack, resolver, cfg).unwrap());
    spawner.spawn(mqtt_handler::task().unwrap());
    spawner.spawn(discovery::task().unwrap());
}

#[allow(
    clippy::large_stack_frames,
    reason = "constructing StackResources<4> briefly puts it on the stack before mk_static! moves it into a StaticCell"
)]
async fn run_provisioning_mode(
    spawner: Spawner,
    mut controller: WifiController<'static>,
    flash: &'static SharedFlash,
    seed: u64,
) -> ! {
    info!(
        "No Wi-Fi configured - starting provisioning hotspot {:?}",
        wifi_ap::AP_SSID
    );

    if let Err(err) = wifi_ap::configure(&mut controller) {
        error!("Failed to configure Wi-Fi access point: {err:?} - local control only");
        idle_forever().await;
    }

    let (stack, runner) = embassy_net::new(
        Interface::access_point(),
        wifi_ap::net_config(),
        mk_static!(StackResources<4>, StackResources::<4>::new()),
        seed,
    );

    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(dhcp_server::task(stack).unwrap());

    let app = mk_static!(
        picoserve::AppRouter<provisioning_http::AppProps>,
        provisioning_http::AppProps.build_app()
    );
    let http_config = mk_static!(
        picoserve::Config,
        picoserve::Config::new(picoserve::Timeouts::default())
    );
    spawner.spawn(provisioning_http::task(0, stack, app, http_config).unwrap());

    let cfg = provisioning_http::CONFIG_SUBMITTED.wait().await;

    match storage::save(&mut *flash.lock().await, &cfg).await {
        Ok(()) => info!("Config saved - rebooting to join the network"),
        Err(err) => error!("Failed to save config: {err:?}"),
    }

    // Give the "saved, rebooting" HTTP response time to flush before resetting.
    Timer::after(Duration::from_millis(500)).await;
    esp_hal::system::software_reset();
}

#[allow(
    clippy::large_stack_frames,
    reason = "constructing StackResources<4> briefly puts it on the stack before mk_static! moves it into a StaticCell"
)]
async fn run_station_mode(
    spawner: Spawner,
    mut controller: WifiController<'static>,
    ssid: &str,
    password: &str,
    cfg: AppConfig,
    seed: u64,
) -> ! {
    info!("Joining Wi-Fi network {ssid:?}");

    if let Err(err) = wifi_sta::configure(&mut controller, ssid, password) {
        error!("Failed to configure Wi-Fi station: {err:?} - local control only");
        idle_forever().await;
    }

    let (stack, runner) = embassy_net::new(
        Interface::station(),
        wifi_sta::net_config(),
        mk_static!(StackResources<4>, StackResources::<4>::new()),
        seed,
    );

    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(wifi_sta::connection_task(controller).unwrap());
    start_mqtt(spawner, stack, Resolver::Dns, cfg);

    idle_forever().await
}
