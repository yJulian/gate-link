//! The Matter node: its endpoints, and the handlers of their clusters.
//!
//! | endpoint | |
//! |---|---|
//! | 0 | root (the stack's) |
//! | 1 | the gate: a closure, tagged as a gate |
//! | 2..=4 | spare outputs SSR2..SSR4 |
//! | 5 | light barrier bypass |
//! | 6 | wind lock |
//! | 7, 8 | motor current of leaf A, B |

use gate_core::Leaf;
use rs_matter::crypto::Rng;
use rs_matter::dm::clusters::app::elec_pwr_meas::{self, ElecPwrMeasHandler};
use rs_matter::dm::clusters::basic_info::BasicInfoConfig;
use rs_matter::dm::clusters::decl::{closure_control, electrical_power_measurement, on_off};
use rs_matter::dm::clusters::desc::{self, DescHandler};
use rs_matter::dm::clusters::net_comm::NetworkType;
use rs_matter::dm::devices::test::{TEST_DEV_DET, TEST_VID};
use rs_matter::dm::devices::{DEV_TYPE_ELECTRICAL_SENSOR, DEV_TYPE_ON_OFF_PLUG_IN_UNIT};
use rs_matter::dm::{
    Async, AsyncHandler, ChainedHandler, Cluster, Dataver, DeviceType, Endpoint, EndptId, Node,
    SemanticTag,
};
use rs_matter::{clusters, devices, root_endpoint, with};

use crate::Gate;
use crate::closure::ClosureHandler;
use crate::current::MotorCurrent;
use crate::switch::{Switch, SwitchHandler};

/// Who we are. Vendor and product ID are the official test ones, which the
/// test attestation certificate is for - controllers therefore show an
/// uncertified device.
pub const BASIC_INFO: BasicInfoConfig<'static> = BasicInfoConfig {
    vendor_name: "gate-link",
    product_name: "Gate",
    device_name: "Gate",
    hw_ver: 11,
    hw_ver_str: "v1.1",
    sw_ver_str: env!("CARGO_PKG_VERSION"),
    serial_no: "",
    sai: Some(500),
    ..TEST_DEV_DET
};

/// Matter's Closure device type (Device Library 1.5).
pub const DEV_TYPE_CLOSURE: DeviceType = DeviceType {
    dtype: 0x0230,
    drev: 1,
};

pub const CLOSURE_ENDPOINT: EndptId = 1;
/// Leaf A, leaf B.
pub const CURRENT_ENDPOINTS: [EndptId; 2] = [7, 8];

pub const CLOSURE_CLUSTER: Cluster<'static> = {
    use closure_control::{CommandId, FULL_CLUSTER, Feature};
    FULL_CLUSTER
        .with_features(Feature::POSITIONING.bits() | Feature::PROTECTION.bits())
        .with_attrs(with!(required))
        .with_cmds(with!(CommandId::Stop | CommandId::MoveTo))
        .with_events(|event, _, _| {
            use closure_control::EventId;
            event.id == EventId::OperationalError as u32
                || event.id == EventId::MovementCompleted as u32
                || event.id == EventId::SecureStateChanged as u32
        })
};

pub const ON_OFF_CLUSTER: Cluster<'static> = {
    use on_off::{CommandId, FULL_CLUSTER};
    FULL_CLUSTER
        .with_features(0)
        .with_attrs(with!(required))
        .with_cmds(with!(CommandId::Off | CommandId::On | CommandId::Toggle))
};

pub const CURRENT_CLUSTER: Cluster<'static> = {
    use electrical_power_measurement::{AttributeId, FULL_CLUSTER, Feature};
    FULL_CLUSTER
        .with_revision(3)
        .with_features(Feature::ALTERNATING_CURRENT.bits())
        .with_attrs(with!(required; AttributeId::ActiveCurrent))
        .with_cmds(with!())
        .with_events(with!())
};

/// Standard namespace Closure (0x44), tag Gate: what kind of closure it is.
const GATE_TAG: SemanticTag<'static> = SemanticTag::new(0x44, 4);

/// Names an endpoint among its siblings: a tag of our own namespace, whose
/// label Home Assistant shows.
const fn name(tag: u8, label: &'static str) -> SemanticTag<'static> {
    SemanticTag {
        mfg_code: Some(TEST_VID),
        namespace_id: 0,
        tag,
        label: Some(label),
    }
}

type Tags = &'static [SemanticTag<'static>];

const OUTPUT_2: Tags = &[name(2, "Output 2")];
const OUTPUT_3: Tags = &[name(3, "Output 3")];
const OUTPUT_4: Tags = &[name(4, "Output 4")];
const BARRIER_BYPASS: Tags = &[name(5, "Light Barrier Bypass")];
const WIND_LOCK: Tags = &[name(6, "Wind Lock")];
const LEAF_A: Tags = &[name(7, "Motor Leaf A")];
const LEAF_B: Tags = &[name(8, "Motor Leaf B")];

const fn switch(switch: Switch, tags: Tags) -> Endpoint<'static> {
    Endpoint::new(
        switch.endpoint(),
        devices!(DEV_TYPE_ON_OFF_PLUG_IN_UNIT),
        clusters!(desc::CLUSTER_TAG_LIST, ON_OFF_CLUSTER),
    )
    .with_tags(tags)
}

const fn current(id: EndptId, tags: Tags) -> Endpoint<'static> {
    Endpoint::new(
        id,
        devices!(DEV_TYPE_ELECTRICAL_SENSOR),
        clusters!(desc::CLUSTER_TAG_LIST, CURRENT_CLUSTER),
    )
    .with_tags(tags)
}

const fn endpoints(root: Endpoint<'static>) -> [Endpoint<'static>; 9] {
    use gate_core::Output::{Ssr2, Ssr3, Ssr4};
    [
        root,
        Endpoint::new(
            CLOSURE_ENDPOINT,
            devices!(DEV_TYPE_CLOSURE),
            clusters!(desc::CLUSTER_TAG_LIST, CLOSURE_CLUSTER),
        )
        .with_tags(&[GATE_TAG]),
        switch(Switch::Output(Ssr2), OUTPUT_2),
        switch(Switch::Output(Ssr3), OUTPUT_3),
        switch(Switch::Output(Ssr4), OUTPUT_4),
        switch(Switch::BarrierBypass, BARRIER_BYPASS),
        switch(Switch::WindLock, WIND_LOCK),
        current(CURRENT_ENDPOINTS[0], LEAF_A),
        current(CURRENT_ENDPOINTS[1], LEAF_B),
    ]
}

const WIFI_NODE: Node<'static> = Node {
    endpoints: &endpoints(root_endpoint!(wifi)),
};

const THREAD_NODE: Node<'static> = Node {
    endpoints: &endpoints(root_endpoint!(
        thread,
        thread_diag(
            mle_counts,
            mac_counts,
            active_timestamp,
            pending_timestamp,
            delay
        )
    )),
};

/// The node as it looks on that network: the root endpoint has the clusters
/// of the network's own kind.
pub fn node(network: NetworkType) -> Node<'static> {
    match network {
        NetworkType::Thread => THREAD_NODE,
        _ => WIFI_NODE,
    }
}

/// The handlers of every cluster but the root endpoint's, on top of `next`.
pub fn handler<'a, H: AsyncHandler + 'a>(
    gate: Gate<'a>,
    rand: &mut impl Rng,
    next: H,
) -> impl AsyncHandler + 'a {
    let mut dataver = || Dataver::new_rand(rand);
    macro_rules! on_off {
        ($next:expr, $i:literal) => {
            ChainedHandler::new(
                |e, c| e == Switch::ALL[$i].endpoint() && c == ON_OFF_CLUSTER.id,
                Async(SwitchHandler::new(dataver(), Switch::ALL[$i], gate).adapt()),
                $next,
            )
        };
    }
    macro_rules! current {
        ($next:expr, $i:literal, $leaf:expr) => {
            ChainedHandler::new(
                |e, c| e == CURRENT_ENDPOINTS[$i] && c == CURRENT_CLUSTER.id,
                Async(elec_pwr_meas::HandlerAdaptor(ElecPwrMeasHandler::new(
                    dataver(),
                    CURRENT_ENDPOINTS[$i],
                    MotorCurrent {
                        controls: gate.controls,
                        leaf: $leaf,
                    },
                ))),
                $next,
            )
        };
    }
    macro_rules! descriptor {
        ($next:expr, $endpoint:literal) => {
            ChainedHandler::new(
                |e, c| e == $endpoint && c == desc::CLUSTER_TAG_LIST.id,
                Async(DescHandler::new(dataver()).adapt()),
                $next,
            )
        };
    }

    let chain = descriptor!(next, 1);
    let chain = descriptor!(chain, 2);
    let chain = descriptor!(chain, 3);
    let chain = descriptor!(chain, 4);
    let chain = descriptor!(chain, 5);
    let chain = descriptor!(chain, 6);
    let chain = descriptor!(chain, 7);
    let chain = descriptor!(chain, 8);
    let chain = current!(chain, 0, Leaf::A);
    let chain = current!(chain, 1, Leaf::B);
    let chain = on_off!(chain, 0);
    let chain = on_off!(chain, 1);
    let chain = on_off!(chain, 2);
    let chain = on_off!(chain, 3);
    let chain = on_off!(chain, 4);
    ChainedHandler::new(
        |e, c| e == CLOSURE_ENDPOINT && c == CLOSURE_CLUSTER.id,
        Async(ClosureHandler::new(dataver(), gate).adapt()),
        chain,
    )
}

#[cfg(test)]
mod tests;
