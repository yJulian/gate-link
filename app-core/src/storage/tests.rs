//! Flash records on a simulated NOR flash (sequential-storage's own mock,
//! which rejects writing a word twice without erasing and can cut the power
//! after any number of written bytes).

use embassy_futures::block_on;
use sequential_storage::mock_flash::{MockFlashBase, WriteCountCheck};

use super::*;
use crate::config::Network;

/// Same geometry as the ESP32's `app_cfg` partition: 4-byte words, 4 KiB
/// erase pages, 64 KiB.
type PartitionFlash = MockFlashBase<16, 4, 1024>;
/// A small flash (4 x 1 KiB pages), so page reuse happens after a few
/// hundred writes.
type SmallFlash = MockFlashBase<4, 4, 256>;

fn config() -> AppConfig {
    AppConfig {
        network: Network::Wifi {
            ssid: "Home".into(),
            password: "wifi-secret".into(),
        },
        mqtt_host: "192.168.1.10".into(),
        mqtt_port: 1883,
        mqtt_username: Some("ha".into()),
        mqtt_password: Some("mqtt-secret".into()),
    }
}

fn largest_config() -> AppConfig {
    use crate::config::{MAX_CRED_LEN, MAX_HOST_LEN};
    AppConfig {
        network: Network::Thread {
            dataset: vec![0xff; crate::thread::MAX_DATASET_LEN],
        },
        mqtt_host: "h".repeat(MAX_HOST_LEN),
        mqtt_port: u16::MAX,
        mqtt_username: Some("u".repeat(MAX_CRED_LEN)),
        mqtt_password: Some("w".repeat(MAX_CRED_LEN)),
    }
}

fn state(n: u32) -> GateState {
    GateState {
        leaf_a_position: n as u8,
        leaf_b_position: (n / 256) as u8,
        wind_locked: n % 3 == 0,
    }
}

fn partition() -> PartitionFlash {
    MockFlashBase::new(WriteCountCheck::OnceOnly, None, true)
}

#[test]
fn blank_flash_has_nothing_stored() {
    let mut flash = partition();
    let mut store = Store::new(&mut flash);
    block_on(async {
        assert_eq!(store.load_config().await.unwrap(), None);
        assert_eq!(store.load_gate_state().await.unwrap(), None);
    });
}

#[test]
fn records_survive_a_reboot() {
    let mut flash = partition();
    block_on(async {
        let mut store = Store::new(&mut flash);
        store.save_config(&config()).await.unwrap();
        store.save_gate_state(&state(42)).await.unwrap();
    });
    // A fresh `Store` re-reads everything from flash, like after a reset.
    block_on(async {
        let mut store = Store::new(&mut flash);
        assert_eq!(store.load_config().await.unwrap(), Some(config()));
        assert_eq!(store.load_gate_state().await.unwrap(), Some(state(42)));
    });
}

fn travel_times() -> LearnedTravelTimes {
    LearnedTravelTimes {
        a_open_ms: Some(11_950),
        a_close_ms: Some(14_020),
        b_open_ms: None,
        b_close_ms: Some(u32::MAX),
    }
}

#[test]
fn travel_times_are_a_record_of_their_own() {
    let mut flash = partition();
    block_on(async {
        let mut store = Store::new(&mut flash);
        assert_eq!(store.load_travel_times().await.unwrap(), None);
        store.save_gate_state(&state(42)).await.unwrap();
        store.save_travel_times(&travel_times()).await.unwrap();
    });
    block_on(async {
        let mut store = Store::new(&mut flash);
        assert_eq!(
            store.load_travel_times().await.unwrap(),
            Some(travel_times())
        );
        // The gate state is untouched, in its old format.
        assert_eq!(store.load_gate_state().await.unwrap(), Some(state(42)));
    });
}

#[test]
fn travel_times_convert_to_and_from_the_gate() {
    let gate: TravelTimes = travel_times().into();
    assert_eq!(gate.a_open, Some(Duration::from_millis(11_950)));
    assert_eq!(gate.b_open, None);
    assert_eq!(LearnedTravelTimes::from(gate), travel_times());
}

#[test]
fn largest_valid_config_fits() {
    let mut flash = partition();
    block_on(async {
        let mut store = Store::new(&mut flash);
        store.save_config(&largest_config()).await.unwrap();
        assert_eq!(store.load_config().await.unwrap(), Some(largest_config()));
    });
}

#[test]
fn erasing_the_config_keeps_the_gate_state() {
    // Erasing overwrites already-written words, like the ESP32 flash allows.
    let flash = MockFlashBase::<16, 4, 1024>::new(WriteCountCheck::Twice, None, true);
    let flash = block_on(async {
        let mut store = Store::new(flash);
        store.save_config(&config()).await.unwrap();
        store.save_gate_state(&state(7)).await.unwrap();
        store.save_travel_times(&travel_times()).await.unwrap();
        store.erase_config().await.unwrap();
        store.into_flash()
    });
    block_on(async {
        let mut store = Store::new(flash);
        assert_eq!(store.load_config().await.unwrap(), None);
        assert_eq!(store.load_gate_state().await.unwrap(), Some(state(7)));
        assert_eq!(
            store.load_travel_times().await.unwrap(),
            Some(travel_times())
        );
    });
}

#[test]
fn config_survives_years_of_gate_state_writes() {
    // The gate state is saved after every movement; the log wraps around the
    // partition many times. The config, written once, must never get lost.
    let mut flash = partition();
    block_on(async {
        let mut store = Store::new(&mut flash);
        store.save_config(&config()).await.unwrap();
        for n in 0..10_000 {
            store.save_gate_state(&state(n)).await.unwrap();
        }
    });
    block_on(async {
        let mut store = Store::new(&mut flash);
        assert_eq!(store.load_config().await.unwrap(), Some(config()));
        assert_eq!(store.load_gate_state().await.unwrap(), Some(state(9_999)));
    });
}

#[test]
fn power_loss_while_saving_never_loses_or_corrupts_data() {
    // Cut the power after every possible number of written bytes, during a
    // run of saves long enough to include page reuse, then reboot.
    let mut cut = 0;
    loop {
        let mut flash = SmallFlash::new(WriteCountCheck::OnceOnly, None, true);
        block_on(async {
            let mut store = Store::new(&mut flash);
            store.save_config(&config()).await.unwrap();
            store.save_gate_state(&state(0)).await.unwrap();
        });

        flash.bytes_until_shutoff = Some(cut);
        let mut saved = 0;
        let mut power_lost = false;
        block_on(async {
            let mut store = Store::new(&mut flash);
            for n in 1..400 {
                if store.save_gate_state(&state(n)).await.is_err() {
                    power_lost = true;
                    return;
                }
                saved = n;
            }
        });
        if !power_lost {
            break; // `cut` is beyond everything the run writes
        }

        flash.bytes_until_shutoff = None;
        block_on(async {
            let mut store = Store::new(&mut flash);
            assert_eq!(
                store.load_config().await.unwrap(),
                Some(config()),
                "config lost (cut after {cut} bytes)"
            );
            let gate_state = store.load_gate_state().await.unwrap();
            assert!(
                gate_state == Some(state(saved)) || gate_state == Some(state(saved + 1)),
                "cut after {cut} bytes: got {gate_state:?}, last saved {saved}"
            );
            // And the store keeps working afterwards.
            store.save_gate_state(&state(1000)).await.unwrap();
            assert_eq!(store.load_gate_state().await.unwrap(), Some(state(1000)));
        });
        cut += 7;
    }
    assert!(cut > 1000, "the run should write more than a few pages");
}

fn times(n: u32) -> LearnedTravelTimes {
    LearnedTravelTimes {
        a_open_ms: Some(10_000 + n),
        a_close_ms: Some(11_000 + n),
        b_open_ms: (n % 2 == 0).then_some(12_000 + n),
        b_close_ms: Some(13_000 + n),
    }
}

#[test]
fn power_loss_while_saving_travel_times_never_loses_or_corrupts_data() {
    // As the firmware does after a movement: the gate state, then - every
    // few movements, when a travel was learned - the travel times. Cut the
    // power after every possible number of written bytes, then reboot.
    let mut cut = 0;
    loop {
        let mut flash = SmallFlash::new(WriteCountCheck::OnceOnly, None, true);
        block_on(async {
            let mut store = Store::new(&mut flash);
            store.save_config(&config()).await.unwrap();
            store.save_gate_state(&state(0)).await.unwrap();
            store.save_travel_times(&times(0)).await.unwrap();
        });

        flash.bytes_until_shutoff = Some(cut);
        let (mut saved_state, mut saved_times) = (0, 0);
        // What was being written when the power went: either may survive.
        let (mut writing_state, mut writing_times) = (0, 0);
        let mut power_lost = false;
        block_on(async {
            let mut store = Store::new(&mut flash);
            for n in 1..300 {
                writing_state = n;
                if store.save_gate_state(&state(n)).await.is_err() {
                    power_lost = true;
                    return;
                }
                saved_state = n;
                if n % 3 == 0 {
                    writing_times = n;
                    if store.save_travel_times(&times(n)).await.is_err() {
                        power_lost = true;
                        return;
                    }
                    saved_times = n;
                }
            }
        });
        if !power_lost {
            break;
        }

        flash.bytes_until_shutoff = None;
        block_on(async {
            let mut store = Store::new(&mut flash);
            assert_eq!(
                store.load_config().await.unwrap(),
                Some(config()),
                "config lost (cut after {cut} bytes)"
            );
            let gate_state = store.load_gate_state().await.unwrap();
            assert!(
                gate_state == Some(state(saved_state)) || gate_state == Some(state(writing_state)),
                "cut after {cut} bytes: gate state {gate_state:?}, last saved {saved_state}"
            );
            let travel = store.load_travel_times().await.unwrap();
            assert!(
                travel == Some(times(saved_times)) || travel == Some(times(writing_times)),
                "cut after {cut} bytes: travel times {travel:?}, last saved {saved_times}"
            );
            store.save_travel_times(&times(1000)).await.unwrap();
            assert_eq!(store.load_travel_times().await.unwrap(), Some(times(1000)));
        });
        cut += 7;
    }
    assert!(cut > 1000, "the run should write more than a few pages");
}

fn thread_settings() -> ThreadSettings {
    ThreadSettings(vec![(1, vec![0xff; 254]), (3, vec![7; 40]), (4, vec![])])
}

#[test]
fn thread_settings_survive_a_reboot_but_not_a_new_config() {
    let mut flash = partition();
    block_on(async {
        let mut store = Store::new(&mut flash);
        assert_eq!(
            store.load_thread_settings().await.unwrap(),
            ThreadSettings::default()
        );
        store.save_config(&config()).await.unwrap();
        store
            .save_thread_settings(&thread_settings())
            .await
            .unwrap();
    });
    block_on(async {
        let mut store = Store::new(&mut flash);
        assert_eq!(
            store.load_thread_settings().await.unwrap(),
            thread_settings()
        );
        // Another network: nothing of the old one may be left.
        store.save_config(&largest_config()).await.unwrap();
        assert_eq!(
            store.load_thread_settings().await.unwrap(),
            ThreadSettings::default()
        );
    });
}

#[test]
fn erasing_the_config_erases_the_thread_settings() {
    let flash = MockFlashBase::<16, 4, 1024>::new(WriteCountCheck::Twice, None, true);
    block_on(async {
        let mut store = Store::new(flash);
        store.save_config(&largest_config()).await.unwrap();
        store
            .save_thread_settings(&thread_settings())
            .await
            .unwrap();
        store.erase_config().await.unwrap();
        assert_eq!(store.load_config().await.unwrap(), None);
        assert_eq!(
            store.load_thread_settings().await.unwrap(),
            ThreadSettings::default()
        );
    });
}

#[test]
fn the_largest_thread_settings_fit() {
    // What fills OpenThread's RAM buffer (4 bytes of header per entry), in
    // one big or many small entries.
    for len in [0, 1, 12, 252, 1020] {
        let count = MAX_THREAD_SETTINGS_LEN / (len + 4);
        let settings = ThreadSettings(vec![(u16::MAX, vec![0xff; len]); count]);
        let mut flash = partition();
        block_on(async {
            let mut store = Store::new(&mut flash);
            store.save_thread_settings(&settings).await.unwrap();
            assert_eq!(store.load_thread_settings().await.unwrap(), settings);
        });
    }
}
