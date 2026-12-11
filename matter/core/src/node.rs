//! The Matter node: its endpoints, and the handlers of their clusters.
//!
//! | endpoint | | clusters (besides Descriptor) |
//! |---|---|---|
//! | 0 | root (the stack's) | |
//! | 1 | the gate: a closure, tagged as a gate | Identify, Groups, Closure Control |
//! | 2..=4 | spare outputs SSR2..SSR4 | Identify, Groups, Scenes, On/Off |
//! | 5 | light barrier bypass | the same |
//! | 6 | wind lock | the same |
//! | 7 | the motors, both together | Power Topology, Electrical Power Measurement |
//!
//! Identify blinks the warning light ([`crate::identify`]); which switches a
//! scene sets is in [`crate::switch`].

use rs_matter::Matter;
use rs_matter::crypto::Rng;
use rs_matter::dm::clusters::app::elec_pwr_meas::{self, ElecPwrMeasHandler};
use rs_matter::dm::clusters::app::power_topology::{self, PowerTopologyHandler};
use rs_matter::dm::clusters::basic_info::BasicInfoConfig;
use rs_matter::dm::clusters::decl::{closure_control, electrical_power_measurement, on_off};
use rs_matter::dm::clusters::desc::{self, DescHandler};
use rs_matter::dm::clusters::groups::{self, GroupsHandler};
use rs_matter::dm::clusters::identify;
use rs_matter::dm::clusters::net_comm::NetworkType;
use rs_matter::dm::clusters::scenes::{self, ScenesHandler, ScenesState};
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
use crate::identify::{Identify, WarningLight};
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
/// Both motors.
pub const CURRENT_ENDPOINT: EndptId = 7;
/// The endpoints with an Identify cluster: the closure and the switches.
pub const IDENTIFY_ENDPOINTS: core::ops::RangeInclusive<EndptId> = 1..=6;

/// How many scenes the device keeps, for all fabrics and endpoints together.
pub const SCENES: usize = 16;
/// The scene table. The firmware keeps it for good; Matter stores it in
/// its own flash partition.
pub type Scenes = ScenesState<SCENES>;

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

pub const IDENTIFY_CLUSTER: Cluster<'static> = identify::CLUSTER;
pub const GROUPS_CLUSTER: Cluster<'static> =
    <GroupsHandler<'static> as groups::ClusterHandler>::CLUSTER;
pub const SCENES_CLUSTER: Cluster<'static> =
    <ScenesHandler<'static, SCENES> as scenes::ClusterAsyncHandler>::CLUSTER;
pub const POWER_TOPOLOGY_CLUSTER: Cluster<'static> = power_topology::CLUSTER;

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
const MOTORS: Tags = &[name(7, "Motors")];

const fn switch(switch: Switch, tags: Tags) -> Endpoint<'static> {
    Endpoint::new(
        switch.endpoint(),
        devices!(DEV_TYPE_ON_OFF_PLUG_IN_UNIT),
        clusters!(
            desc::CLUSTER_TAG_LIST,
            IDENTIFY_CLUSTER,
            GROUPS_CLUSTER,
            SCENES_CLUSTER,
            ON_OFF_CLUSTER
        ),
    )
    .with_tags(tags)
}

const fn endpoints(root: Endpoint<'static>) -> [Endpoint<'static>; 8] {
    use gate_core::Output::{Ssr2, Ssr3, Ssr4};
    [
        root,
        Endpoint::new(
            CLOSURE_ENDPOINT,
            devices!(DEV_TYPE_CLOSURE),
            clusters!(
                desc::CLUSTER_TAG_LIST,
                IDENTIFY_CLUSTER,
                GROUPS_CLUSTER,
                CLOSURE_CLUSTER
            ),
        )
        .with_tags(&[GATE_TAG]),
        switch(Switch::Output(Ssr2), OUTPUT_2),
        switch(Switch::Output(Ssr3), OUTPUT_3),
        switch(Switch::Output(Ssr4), OUTPUT_4),
        switch(Switch::BarrierBypass, BARRIER_BYPASS),
        switch(Switch::WindLock, WIND_LOCK),
        Endpoint::new(
            CURRENT_ENDPOINT,
            devices!(DEV_TYPE_ELECTRICAL_SENSOR),
            clusters!(
                desc::CLUSTER_TAG_LIST,
                POWER_TOPOLOGY_CLUSTER,
                CURRENT_CLUSTER
            ),
        )
        .with_tags(MOTORS),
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

/// The cluster handlers that others refer to: each Groups handler to the
/// Identify handler of its endpoint, the Scenes handlers to the outputs.
/// The firmware keeps them for good, and [`Clusters::handler`] chains them
/// with all the others.
pub struct Clusters<'a> {
    gate: Gate<'a>,
    scenes: &'a Scenes,
    /// Of the endpoints in [`IDENTIFY_ENDPOINTS`].
    identify: [Identify<'a>; 6],
    /// In [`Switch::ALL`] order.
    switches: [SwitchHandler<'a>; Switch::ALL.len()],
}

impl<'a> Clusters<'a> {
    pub fn new(gate: Gate<'a>, scenes: &'a Scenes, rand: &mut impl Rng) -> Self {
        Clusters {
            gate,
            scenes,
            identify: core::array::from_fn(|_| {
                Identify::new_with(Dataver::new_rand(rand), WarningLight(gate.controls))
            }),
            switches: Switch::ALL
                .map(|switch| SwitchHandler::new(Dataver::new_rand(rand), switch, gate, scenes)),
        }
    }

    fn identify(&self, endpoint: EndptId) -> &Identify<'a> {
        &self.identify[usize::from(endpoint - IDENTIFY_ENDPOINTS.start())]
    }

    /// The handlers of every cluster but the root endpoint's, on top of
    /// `next`.
    pub fn handler<H: AsyncHandler + 'a>(
        &'a self,
        matter: &'a Matter<'a>,
        rand: &mut impl Rng,
        next: H,
    ) -> impl AsyncHandler + 'a {
        let mut dataver = || Dataver::new_rand(rand);
        macro_rules! on {
            // `$endpoint` is a constant: the matcher is a plain `fn`.
            ($next:expr, $endpoint:expr, $cluster:expr, $handler:expr) => {
                ChainedHandler::new(|e, c| e == $endpoint && c == $cluster.id, $handler, $next)
            };
        }
        // The outputs: what a scene sets.
        let [a, b, c, ..] = &self.switches;
        let scenable = (a, (b, (c, ())));
        debug_assert!(scenable_outputs(&self.switches));

        let chain = on!(
            next,
            CURRENT_ENDPOINT,
            CURRENT_CLUSTER,
            Async(elec_pwr_meas::HandlerAdaptor(ElecPwrMeasHandler::new(
                dataver(),
                CURRENT_ENDPOINT,
                MotorCurrent {
                    controls: self.gate.controls,
                },
            )))
        );
        let chain = on!(
            chain,
            CURRENT_ENDPOINT,
            POWER_TOPOLOGY_CLUSTER,
            Async(PowerTopologyHandler::new(dataver()).adapt())
        );
        let chain = on!(
            chain,
            CURRENT_ENDPOINT,
            desc::CLUSTER_TAG_LIST,
            Async(DescHandler::new(dataver()).adapt())
        );
        // What the closure and the switches have alike.
        macro_rules! common {
            ($next:expr, $endpoint:expr) => {{
                let identify = self.identify($endpoint);
                let chain = on!(
                    $next,
                    $endpoint,
                    GROUPS_CLUSTER,
                    Async(GroupsHandler::new_with_identify(dataver(), matter, identify).adapt())
                );
                let chain = on!(
                    chain,
                    $endpoint,
                    IDENTIFY_CLUSTER,
                    Async(identify::HandlerAdaptor(identify))
                );
                on!(
                    chain,
                    $endpoint,
                    desc::CLUSTER_TAG_LIST,
                    Async(DescHandler::new(dataver()).adapt())
                )
            }};
        }
        macro_rules! switch {
            ($next:expr, $i:literal) => {{
                let chain = on!(
                    $next,
                    Switch::ALL[$i].endpoint(),
                    ON_OFF_CLUSTER,
                    Async(on_off::HandlerAdaptor(&self.switches[$i]))
                );
                let chain = on!(
                    chain,
                    Switch::ALL[$i].endpoint(),
                    SCENES_CLUSTER,
                    ScenesHandler::new(dataver(), matter, self.scenes, scenable).adapt()
                );
                common!(chain, Switch::ALL[$i].endpoint())
            }};
        }
        let chain = switch!(chain, 0);
        let chain = switch!(chain, 1);
        let chain = switch!(chain, 2);
        let chain = switch!(chain, 3);
        let chain = switch!(chain, 4);
        let chain = on!(
            chain,
            CLOSURE_ENDPOINT,
            CLOSURE_CLUSTER,
            Async(ClosureHandler::new(dataver(), self.gate).adapt())
        );
        common!(chain, CLOSURE_ENDPOINT)
    }
}

/// The first three switches are the outputs, and only they.
fn scenable_outputs(switches: &[SwitchHandler<'_>]) -> bool {
    switches
        .iter()
        .enumerate()
        .all(|(i, handler)| handler.switch().scenable() == (i < 3))
}

#[cfg(test)]
mod tests;
