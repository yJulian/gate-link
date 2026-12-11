use embassy_futures::block_on;
use gate_core::storage::{GateState, Store};
use rs_matter::crypto::{Crypto, test_only_crypto};
use sequential_storage::mock_flash::{MockFlashBase, WriteCountCheck};

use super::*;

#[test]
fn passcodes_the_spec_rules_out() {
    for invalid in [
        0,
        11_111_111,
        22_222_222,
        33_333_333,
        44_444_444,
        55_555_555,
        66_666_666,
        77_777_777,
        88_888_888,
        99_999_999,
        12_345_678,
        87_654_321,
        100_000_000,
        u32::MAX,
    ] {
        assert!(!is_valid_passcode(invalid), "{invalid}");
    }
    for valid in [1, 20_202_021, 11_111_112, MAX_PASSCODE] {
        assert!(is_valid_passcode(valid), "{valid}");
    }
}

#[test]
fn every_device_makes_up_its_own() {
    let crypto = test_only_crypto();
    let mut rand = crypto.weak_rand().unwrap();
    let setups: Vec<Setup> = (0..1000).map(|_| Setup::new(&mut rand)).collect();
    assert!(setups.iter().all(|setup| is_valid_passcode(setup.passcode)));
    assert!(setups.iter().all(|setup| setup.discriminator <= 0xFFF));
    // The whole range is used, not only what 24 or 26 bits can hold.
    assert!(setups.iter().any(|setup| setup.passcode > 1 << 26));
    let mut passcodes: Vec<u32> = setups.iter().map(|setup| setup.passcode).collect();
    passcodes.sort();
    passcodes.dedup();
    assert!(passcodes.len() > 990);
}

#[test]
fn the_setup_is_a_flash_record_of_its_own() {
    let setup = Setup {
        passcode: 34_970_112,
        discriminator: 0xABC,
        network: Network::Wifi.other(),
    };
    let state = GateState {
        leaf_a_position: 255,
        leaf_b_position: 7,
        wind_locked: true,
    };
    let mut flash = MockFlashBase::<16, 4, 1024>::new(WriteCountCheck::OnceOnly, None, true);
    block_on(async {
        let mut store = Store::new(&mut flash);
        store.save(&state).await.unwrap();
        assert_eq!(store.load::<Setup>().await.unwrap(), None);
        store.save(&setup).await.unwrap();
        assert_eq!(store.load().await.unwrap(), Some(setup));
        assert_eq!(store.load().await.unwrap(), Some(state));
    });
}

#[test]
fn commissioning_data_carries_the_passcode() {
    let setup = Setup {
        passcode: 34_970_112,
        discriminator: 0xABC,
        network: Network::Wifi,
    };
    let data = setup.comm_data();
    assert_eq!(data.password.access(), &34_970_112_u32.to_le_bytes());
    assert_eq!(data.discriminator, 0xABC);
}
