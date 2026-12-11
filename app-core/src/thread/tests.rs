use super::*;

/// A dataset as `ot-ctl dataset active -x` prints it.
pub(crate) const DATASET: &str = "0e080000000000010000000300001235060004001fffe00208dead00beef00cafe\
    0708fddead00beef0000051000112233445566778899aabbccddeeff030e4f70656e54687265616444656d6f\
    0102123404103810afe73dbac2bbc8e0c1b5a0a0d1ce0c0402a0f7f8";

fn tlv(kind: u8, value: &[u8]) -> String {
    let mut hex = format!("{kind:02x}{:02x}", value.len());
    for b in value {
        hex += &format!("{b:02x}");
    }
    hex
}

#[test]
fn a_real_dataset_is_decoded() {
    let tlvs = parse_dataset(DATASET).unwrap();
    assert_eq!(tlvs.len() * 2, DATASET.len());
    assert_eq!(tlvs[..10], [0x0e, 8, 0, 0, 0, 0, 0, 1, 0, 0]);
}

#[test]
fn case_and_copied_whitespace_do_not_matter() {
    let (a, b) = DATASET.split_at(33);
    let copied = format!("  {}\r\n{}\n", a.to_uppercase(), b);
    assert_eq!(parse_dataset(&copied), parse_dataset(DATASET));
}

#[test]
fn garbage_is_rejected() {
    assert!(parse_dataset("").is_err());
    assert!(parse_dataset("hello world!").is_err());
    assert!(parse_dataset(&DATASET[1..]).is_err());
    // Cut off in the middle, at any digit.
    for len in 0..DATASET.len() {
        // The last two TLVs (PSKc, security policy) aren't needed to join.
        let cut_between_optional_tlvs = len == DATASET.len() - 12 || len == DATASET.len() - 48;
        assert_eq!(
            parse_dataset(&DATASET[..len]).is_ok(),
            cut_between_optional_tlvs,
            "{len}"
        );
    }
}

#[test]
fn every_required_part_must_be_there() {
    let parts: Vec<String> = REQUIRED_TLVS
        .iter()
        .map(|&(kind, len)| tlv(kind, &vec![1; if len == 0 { 4 } else { len as usize }]))
        .collect();
    assert!(parse_dataset(&parts.concat()).is_ok());
    for missing in 0..parts.len() {
        let mut rest = parts.clone();
        rest.remove(missing);
        assert_eq!(
            parse_dataset(&rest.concat()),
            Err("Thread dataset is incomplete")
        );
    }
    // A network key of the wrong length.
    let short_key = parts.concat().replace(&parts[4], &tlv(5, &[1; 15]));
    assert_eq!(parse_dataset(&short_key), Err("Thread dataset is invalid"));
}

#[test]
fn the_dataset_length_is_limited() {
    let fill = |n: usize| format!("{DATASET}{}", tlv(74, &vec![0; n]));
    let room = MAX_DATASET_LEN - DATASET.len() / 2 - 2;
    assert!(parse_dataset(&fill(room)).is_ok());
    assert_eq!(
        parse_dataset(&fill(room + 1)),
        Err("Thread dataset is too long")
    );
}

#[test]
fn the_broker_is_reached_by_what_kind_of_host_it_is() {
    assert_eq!(
        Broker::new("fd00::1:2"),
        Broker::V6("fd00::1:2".parse().unwrap())
    );
    assert_eq!(
        Broker::new("192.168.1.10"),
        Broker::V4([192, 168, 1, 10].into())
    );
    let name = |host: &str| match Broker::new(host) {
        Broker::Name(name) => name,
        other => panic!("{other:?}"),
    };
    assert_eq!(name("broker.example.com"), "broker.example.com");
    assert_eq!(
        name("homeassistant.local"),
        "homeassistant.default.service.arpa"
    );
    assert_eq!(
        name("HomeAssistant.Local."),
        "HomeAssistant.default.service.arpa"
    );
    // Not mDNS names.
    for host in ["local", ".local", "mylocal", "ü", "a.local.lan", "küche"] {
        assert_eq!(name(host), host);
    }
}

#[test]
fn only_an_address_from_the_border_router_is_routable() {
    let mesh_local = [0xfd, 0xde, 0xad, 0, 0xbe, 0xef, 0, 0];
    let addr = |s: &str| (s.parse::<Ipv6Addr>().unwrap(), 64);
    let inside = [
        addr("fe80::1234"),
        addr("fdde:ad00:beef:0:1:2:3:4"),
        addr("fdde:ad00:beef::ff:fe00:c001"),
    ];
    assert_eq!(routable_address(inside, mesh_local), None);
    assert_eq!(routable_address([], mesh_local), None);

    let given_out = addr("fd11:22:33:44:5:6:7:8");
    let all = inside.into_iter().chain([given_out]);
    assert_eq!(routable_address(all, mesh_local), Some(given_out));
}
