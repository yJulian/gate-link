//! The node's description: what a controller builds its entities from.

use super::*;

fn each_node() -> [Node<'static>; 2] {
    [node(NetworkType::Wifi), node(NetworkType::Thread)]
}

#[test]
fn endpoints_are_numbered_in_order() {
    for node in each_node() {
        for (i, endpoint) in node.endpoints.iter().enumerate() {
            assert_eq!(endpoint.id as usize, i);
        }
    }
}

#[test]
fn wifi_and_thread_only_differ_in_the_root_endpoint() {
    let [wifi, thread] = each_node();
    assert_eq!(wifi.endpoints.len(), thread.endpoints.len());
    for (a, b) in wifi.endpoints.iter().zip(thread.endpoints).skip(1) {
        assert_eq!(a.id, b.id);
        assert_eq!(a.semantic_tags, b.semantic_tags);
        let ids = |e: &Endpoint<'_>| e.clusters.iter().map(|c| c.id).collect::<Vec<_>>();
        assert_eq!(ids(a), ids(b));
    }
}

/// Siblings of one device type must be told apart by their tags, and Home
/// Assistant takes their names from the label.
#[test]
fn siblings_have_distinct_names() {
    let node = node(NetworkType::Wifi);
    for device_type in [DEV_TYPE_ON_OFF_PLUG_IN_UNIT, DEV_TYPE_ELECTRICAL_SENSOR] {
        let mut labels: Vec<&str> = node
            .endpoints
            .iter()
            .filter(|e| e.device_types.iter().any(|d| d.dtype == device_type.dtype))
            .map(|e| {
                assert_eq!(e.semantic_tags[0].mfg_code, Some(TEST_VID));
                e.semantic_tags[0].label.unwrap()
            })
            .collect();
        let count = labels.len();
        assert!(count >= 2);
        labels.sort();
        labels.dedup();
        assert_eq!(labels.len(), count);
    }
}

#[test]
fn every_switch_has_its_endpoint() {
    let node = node(NetworkType::Wifi);
    for switch in Switch::ALL {
        let endpoint = node.endpoint(switch.endpoint()).unwrap();
        assert_eq!(
            endpoint.device_types[0].dtype,
            DEV_TYPE_ON_OFF_PLUG_IN_UNIT.dtype
        );
        assert!(endpoint.clusters.iter().any(|c| c.id == ON_OFF_CLUSTER.id));
    }
}

#[test]
fn the_closure_only_offers_what_it_can_do() {
    let commands: Vec<_> = CLOSURE_CLUSTER.commands().map(|c| c.id).collect();
    assert_eq!(
        commands,
        [
            closure_control::CommandId::Stop as u32,
            closure_control::CommandId::MoveTo as u32
        ]
    );
    assert_eq!(CLOSURE_CLUSTER.events().count(), 3);
}

#[test]
fn texts_fit_their_attributes() {
    assert!(BASIC_INFO.vendor_name.len() <= 32);
    assert!(BASIC_INFO.product_name.len() <= 32);
    for node in each_node() {
        for endpoint in node.endpoints {
            for tag in endpoint.semantic_tags {
                assert!(tag.label.is_none_or(|label| label.len() <= 64));
            }
        }
    }
}
