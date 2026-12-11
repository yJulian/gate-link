#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use app_core::config::AppConfig;
use embassy_executor::Spawner;
use embassy_net::StackResources;
use embassy_time::{Duration, Timer};
use esp_hal::clock::CpuClock;
use esp_hal::timer::timg::TimerGroup;
use esp_radio::wifi::{Interface, WifiController};
use gate_board::storage::{self, SharedFlash};
use gate_board::{BoardPins, board, boot_button, mk_static};
use log::{error, info, warn};
use mqtt_gate::app::{discovery, gate, mqtt_handler};
use mqtt_gate::infra::{dhcp_server, mqtt_client, provisioning_http, wifi_ap, wifi_sta};
use picoserve::AppBuilder as _;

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
    let peripherals = esp_hal::init(config);

    // First of all every relay and triac off: the output expander keeps its
    // state across a reset of the chip.
    gate_board::take_over_outputs(peripherals.I2C0, peripherals.GPIO8, peripherals.GPIO10);

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 64 * 1024);
    esp_alloc::heap_allocator!(size: 64 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    info!("Embassy initialized!");

    let flash = storage::share(peripherals.FLASH);

    // The BOOT button held for 5s at boot clears the stored config and drops
    // the device back into provisioning mode.
    let button = boot_button::button(peripherals.GPIO9);
    if boot_button::held_for(&button, boot_button::RESET_HOLD).await {
        warn!("Reset button held - erasing stored config");
        if let Err(err) = storage::remove::<AppConfig>(&mut *flash.lock().await).await {
            error!("Failed to erase the stored config: {err:?}");
        }
    }
    let app_config = storage::load::<AppConfig>(&mut *flash.lock().await).await;

    // Local gate control is started before - and independently of - any
    // networking: push button, radio remote, wind guard and light barriers
    // keep working without Wi-Fi/MQTT and even in provisioning mode.
    let pins = BoardPins {
        input_interrupt: peripherals.GPIO3,
        current_a: peripherals.GPIO0,
        current_b: peripherals.GPIO1,
        adc: peripherals.ADC1,
    };
    gate_board::start(spawner, pins, flash, gate::HOOKS).await;

    let wifi_controller = match WifiController::new(peripherals.WIFI, Default::default()) {
        Ok(controller) => controller,
        Err(err) => {
            error!("Failed to initialize Wi-Fi controller: {err:?} - local control only");
            idle_forever().await
        }
    };

    let rng = esp_hal::rng::Rng::new();
    let seed = (rng.random() as u64) << 32 | rng.random() as u64;

    match app_config {
        Some(cfg) if !cfg.wifi_ssid.is_empty() => {
            run_station_mode(spawner, wifi_controller, Interface::station(), cfg, seed).await
        }
        _ => {
            run_provisioning_mode(
                spawner,
                wifi_controller,
                Interface::access_point(),
                flash,
                seed,
            )
            .await
        }
    }
}

#[allow(
    clippy::large_stack_frames,
    reason = "constructing StackResources<4> briefly puts it on the stack before mk_static! moves it into a StaticCell"
)]
async fn run_provisioning_mode(
    spawner: Spawner,
    mut controller: WifiController<'static>,
    interface: Interface,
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
        interface,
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
        Ok(()) => info!("Config saved - rebooting into station mode"),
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
    interface: Interface,
    cfg: AppConfig,
    seed: u64,
) -> ! {
    info!("Joining Wi-Fi network {:?}", cfg.wifi_ssid);

    if let Err(err) = wifi_sta::configure(&mut controller, &cfg) {
        error!("Failed to configure Wi-Fi station: {err:?} - local control only");
        idle_forever().await;
    }

    let (stack, runner) = embassy_net::new(
        interface,
        wifi_sta::net_config(),
        mk_static!(StackResources<4>, StackResources::<4>::new()),
        seed,
    );

    // None of these block anything local: Wi-Fi (re)connects in the
    // background, and the MQTT client waits for the network on its own.
    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(wifi_sta::connection_task(controller).unwrap());
    spawner.spawn(mqtt_client::task(stack, cfg).unwrap());
    spawner.spawn(mqtt_handler::task().unwrap());
    spawner.spawn(discovery::task().unwrap());

    idle_forever().await
}
