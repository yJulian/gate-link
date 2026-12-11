//! Thread instead of Wi-Fi: joins the mesh from the persisted `AppConfig` as
//! an end device, through OpenThread on the ESP32-C6's 802.15.4 radio, and
//! makes it an `embassy_net::Stack` - so everything above (the MQTT client)
//! is the same as on Wi-Fi.
//!
//! The mesh is IPv6 only. The broker is reached through a border router (see
//! [`resolve`]); what doesn't need OpenThread or the radio for that is in
//! `app_core::thread`.
//!
//! The radio does either Wi-Fi or Thread, so Wi-Fi is never started in this
//! mode. As with Wi-Fi, nothing local waits on any of this.

use alloc::vec::Vec;
use core::future::poll_fn;
use core::net::IpAddr;

use app_core::storage::MAX_THREAD_SETTINGS_LEN;
use app_core::thread::{Broker, ThreadSettings, routable_address};
use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_net::{Config, ConfigV6, Ipv6Cidr, Stack, StackResources, StaticConfigV6};
use embassy_net_driver_channel::driver::{HardwareAddress, LinkState};
use embassy_net_driver_channel::{self as channel, Device, Runner, StateRunner};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::{Duration, Timer};
use esp_hal::efuse;
use esp_hal::peripherals::{ADC1, IEEE802154, RNG};
use esp_hal::rng::{Trng, TrngSource};
use openthread::{
    DnsResponse, OpenThread, OtError, OtResources, Radio, RadioErrorKind, RamSettings,
    RamSettingsChange, SharedRamSettings,
};
use rand_chacha::ChaCha20Rng;
use rand_chacha::rand_core::{Rng as _, SeedableRng};
// Provides the C string functions the OpenThread library needs.
use tinyrlibc as _;

use crate::infra::storage::{self, SharedFlash};

/// The IPv6 minimum, which is also all Thread carries.
const MTU: usize = 1280;
/// How long the settings must stay unchanged before they are written to
/// flash: joining changes several at once.
const SETTINGS_QUIET: Duration = Duration::from_secs(1);

type NetDevice = Device<'static, MTU>;
type Settings = SharedRamSettings<'static, CriticalSectionRawMutex, fn(RamSettingsChange) -> bool>;

#[derive(Debug)]
pub enum ThreadError {
    Radio(RadioErrorKind),
    OpenThread(OtError),
}

impl From<OtError> for ThreadError {
    fn from(err: OtError) -> Self {
        ThreadError::OpenThread(err)
    }
}

/// The random numbers for OpenThread's keys and for the network stack.
///
/// The chip's true random numbers need ADC1 as their noise source, which the
/// motor current sensors use all the time. So they only seed a cryptographic
/// generator, and the ADC is free again when this returns.
pub fn seeded_rng(rng: RNG<'_>, adc: ADC1<'_>) -> ChaCha20Rng {
    let mut seed = [0u8; 32];
    let _source = TrngSource::new(rng, adc);
    let trng = Trng::try_new().expect("its source was just enabled");
    trng.read(&mut seed);
    drop(trng);
    ChaCha20Rng::from_seed(seed)
}

/// Joins the Thread network of `dataset` in the background. Returns the
/// network stack - which comes up once the node has an address the broker
/// can answer to - and OpenThread, for [`resolve`].
pub async fn start(
    spawner: Spawner,
    radio: IEEE802154<'static>,
    mut rng: ChaCha20Rng,
    dataset: &[u8],
    flash: &'static SharedFlash,
) -> Result<(Stack<'static>, OpenThread<'static>), ThreadError> {
    let seed = rng.next_u64();
    let stored = storage::load_thread_settings(&mut *flash.lock().await).await;

    let settings: &'static Settings = mk_static!(
        Settings,
        SharedRamSettings::new(RamSettings::new_with_signal_change(
            mk_static!([u8; MAX_THREAD_SETTINGS_LEN], [0; MAX_THREAD_SETTINGS_LEN]),
            |_| true,
        ))
    );
    settings.with(|ram| {
        for (key, value) in &stored.0 {
            if ram.add(*key, value).is_err() {
                log::warn!("Stored Thread setting {key} doesn't fit");
            }
        }
        // What was just loaded needs no saving.
        ram.changed_signal().reset();
    });

    let mut radio = new_radio(radio);
    let caps = radio.init().await.map_err(ThreadError::Radio)?;
    let ot = OpenThread::new(
        eui64(),
        &caps,
        mk_static!(ChaCha20Rng, rng),
        mk_static!(&'static Settings, settings),
        mk_static!(OtResources, OtResources::new()),
    )?;

    // The stored dataset is the one from the config, as the network has
    // updated it since (new key, other channel).
    if !ot.is_commissioned() {
        ot.set_active_dataset_tlv(dataset)?;
    }
    // Nothing is registered over SRP, but this is how OpenThread's DNS client
    // finds the border router's server.
    ot.srp_autostart()?;
    ot.enable_ipv6(true)?;
    ot.enable_thread(true)?;

    let (runner, device) = channel::new(
        mk_static!(channel::State<MTU, 4, 4>, channel::State::new()),
        HardwareAddress::Ip,
    );
    let (stack, net_runner) = embassy_net::new(
        device,
        Config::default(),
        mk_static!(StackResources<4>, StackResources::<4>::new()),
        seed,
    );

    let link = runner.state_runner();
    spawner.spawn(radio_task(ot.clone(), radio, runner).unwrap());
    spawner.spawn(net_task(net_runner).unwrap());
    spawner.spawn(address_task(ot.clone(), stack, link).unwrap());
    spawner.spawn(settings_task(settings, stored, flash).unwrap());
    Ok((stack, ot))
}

#[cfg(not(feature = "emu-radio"))]
type ThreadRadio = openthread_driver_esp::EspRadio<'static>;
#[cfg(feature = "emu-radio")]
type ThreadRadio = crate::infra::emu_radio::EmuRadio;

#[cfg(not(feature = "emu-radio"))]
fn new_radio(radio: IEEE802154<'static>) -> ThreadRadio {
    ThreadRadio::new(esp_radio::ieee802154::Ieee802154::new(radio))
}

#[cfg(feature = "emu-radio")]
fn new_radio(_radio: IEEE802154<'static>) -> ThreadRadio {
    ThreadRadio::new()
}

/// The node's factory-assigned EUI-64, from the chip's MAC address.
fn eui64() -> [u8; 8] {
    let mac = efuse::base_mac_address();
    let &[a, b, c, d, e, f] = mac.as_bytes() else {
        unreachable!("a MAC address has 6 bytes")
    };
    [a, b, c, 0xff, 0xfe, d, e, f]
}

/// Runs OpenThread on the radio and carries the IPv6 packets between it and
/// the network stack.
///
/// The `openthread` crate has an `embassy-net` driver too, but that one
/// panics - which here means: reboots - when OpenThread turns a packet down,
/// as it does while the node isn't attached. A lost packet is TCP's business.
#[embassy_executor::task]
async fn radio_task(ot: OpenThread<'static>, radio: ThreadRadio, runner: Runner<'static, MTU>) {
    let (_, mut rx, mut tx) = runner.split();
    ot.enable_ipv6_rx(true);
    join3(
        ot.run(radio),
        async {
            loop {
                let buf = rx.rx_buf().await;
                match ot.rx(buf).await {
                    Ok(len) => rx.rx_done(len),
                    Err(err) => log::warn!("Thread receive failed: {err:?}"),
                }
            }
        },
        async {
            loop {
                let packet = tx.tx_buf().await;
                if let Err(err) = ot.tx(packet) {
                    log::debug!("Thread packet dropped: {err:?}");
                }
                tx.tx_done();
            }
        },
    )
    .await;
}

#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static, NetDevice>) -> ! {
    runner.run().await
}

/// Follows the node's role and addresses, and gives the network stack the
/// one to use.
#[embassy_executor::task]
async fn address_task(ot: OpenThread<'static>, stack: Stack<'static>, link: StateRunner<'static>) {
    let mut role = None;
    let mut current = None;
    loop {
        let new_role = ot.net_status().role;
        if role.replace(new_role) != Some(new_role) {
            log::info!("Thread role: {new_role:?}");
        }

        let mut addresses = Vec::new();
        let _ = ot.ipv6_addrs(|addr| {
            addresses.extend(addr);
            Ok(())
        });
        let address =
            routable_address(addresses, ot.mesh_local_prefix()).filter(|_| new_role.is_connected());
        if address != current {
            current = address;
            match address {
                Some((addr, prefix)) => {
                    log::info!("Thread connected, address {addr}");
                    stack.set_config_v6(ConfigV6::Static(StaticConfigV6 {
                        address: Ipv6Cidr::new(addr, prefix),
                        // OpenThread does the routing: this only has to say
                        // that everything goes to it.
                        gateway: Some(addr),
                        dns_servers: Default::default(),
                    }));
                    link.set_link_state(LinkState::Up);
                }
                None => {
                    log::warn!("Thread connection lost");
                    link.set_link_state(LinkState::Down);
                    stack.set_config_v6(ConfigV6::None);
                }
            }
        }
        ot.wait_changed().await;
    }
}

/// Writes OpenThread's settings to flash when they have changed.
#[embassy_executor::task]
async fn settings_task(
    settings: &'static Settings,
    mut stored: ThreadSettings,
    flash: &'static SharedFlash,
) {
    loop {
        poll_fn(|cx| settings.poll_changed(cx)).await;
        Timer::after(SETTINGS_QUIET).await;
        let now = settings.with(|ram| {
            ram.changed_signal().reset();
            ThreadSettings(ram.iter().map(|(key, value)| (key, value.into())).collect())
        });
        if now == stored {
            continue;
        }
        match storage::save_thread_settings(&mut *flash.lock().await, &now).await {
            Ok(()) => stored = now,
            Err(err) => log::error!("Failed to save Thread settings: {err:?}"),
        }
    }
}

/// The address of the MQTT broker `host` on the IPv6-only mesh: an IPv4
/// address needs the border router's NAT64, a name its DNS server (which
/// also knows the `.local` names of the network behind it).
pub async fn resolve(ot: &OpenThread<'static>, host: &str) -> Option<IpAddr> {
    let result = match Broker::new(host) {
        Broker::V6(addr) => Ok(Some(addr)),
        Broker::V4(addr) => ot.nat64_synthesize_ipv6(&addr).map(Some),
        Broker::Name(name) => {
            let mut found = None;
            ot.dns_resolve_address(&name, None, |response| {
                if let DnsResponse::Address(response) = response
                    && let Ok(Some((addr, _ttl))) = response.address(0)
                {
                    found = Some(addr);
                }
            })
            .await
            .map(|()| found)
        }
    };
    match result {
        Ok(Some(addr)) => return Some(addr.into()),
        Ok(None) => log::warn!("No address for MQTT host {host:?}"),
        Err(err) => log::warn!("Failed to resolve MQTT host {host:?} over Thread: {err:?}"),
    }
    None
}
