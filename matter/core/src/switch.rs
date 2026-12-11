//! Everything that is simply on or off, each an On/Off Plug-in Unit: the
//! spare outputs, the light barrier bypass and the wind lock.
//!
//! None of them is persisted here: the outputs are off after every boot, the
//! bypass is one-shot, and the wind lock is the gate's to remember. (That's
//! why this isn't rs-matter's own `OnOffHandler`, which restores its state.)
//!
//! Scenes: only the outputs are part of one ([`Switch::scenable`]). Every
//! switch has the Scenes Management cluster (the device type wants it), but a
//! scene doesn't arm the barrier bypass or touch the wind lock.

use gate_core::{Controls, Output};
use rs_matter::dm::clusters::decl::on_off::{AttributeId, FULL_CLUSTER};
use rs_matter::dm::clusters::decl::on_off::{
    ClusterHandler, HandlerAdaptor, OffWithEffectRequest, OnWithTimedOffRequest,
};
use rs_matter::dm::clusters::scenes::{
    AttributeValuePairPush as _, AttributeValuePairStruct, AttributeValuePairStructArrayBuilder,
    SceneClusterHandler, SceneInvalidator,
};
use rs_matter::dm::{
    AttrId, Cluster, ClusterId, Dataver, EndptId, HandlerContext, InvokeContext, ReadContext,
};
use rs_matter::error::{Error, ErrorCode};
use rs_matter::tlv::{TLVArray, TLVBuilderParent};

use crate::Gate;
use crate::node::ON_OFF_CLUSTER;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Switch {
    Output(Output),
    /// On: the next movement ignores the light barriers.
    BarrierBypass,
    /// On while the wind guard holds the gate open. Switching it off resets
    /// it; only the wind guard switches it on.
    WindLock,
}

impl Switch {
    pub const ALL: [Switch; 5] = [
        Switch::Output(Output::Ssr2),
        Switch::Output(Output::Ssr3),
        Switch::Output(Output::Ssr4),
        Switch::BarrierBypass,
        Switch::WindLock,
    ];

    /// Never to be renumbered: controllers tell the switches apart by it.
    pub const fn endpoint(self) -> EndptId {
        match self {
            Switch::Output(Output::Ssr2) => 2,
            Switch::Output(Output::Ssr3) => 3,
            Switch::Output(Output::Ssr4) => 4,
            Switch::BarrierBypass => 5,
            Switch::WindLock => 6,
        }
    }

    /// Whether a scene sets it: only a spare output.
    pub const fn scenable(self) -> bool {
        matches!(self, Switch::Output(_))
    }

    pub fn is_on(self, gate: &Gate<'_>) -> bool {
        match self {
            Switch::Output(output) => gate.outputs.states()[output.index()],
            Switch::BarrierBypass => gate.controls.barrier_bypass(),
            Switch::WindLock => gate.controls.wind_locked(),
        }
    }

    pub fn set(self, gate: &Gate<'_>, on: bool) -> Result<(), ErrorCode> {
        let controls: &Controls = gate.controls;
        match self {
            Switch::Output(output) => gate.outputs.set(output, on),
            Switch::BarrierBypass => controls.set_barrier_bypass(on),
            Switch::WindLock if !on => controls.reset_wind_lock(),
            Switch::WindLock if controls.wind_locked() => {}
            Switch::WindLock => return Err(ErrorCode::InvalidInState),
        }
        gate.changed.signal(());
        Ok(())
    }
}

pub struct SwitchHandler<'a> {
    dataver: Dataver,
    switch: Switch,
    gate: Gate<'a>,
    /// Told when a command changes the switch: the scene it was in may not
    /// be what it is any more.
    scenes: &'a dyn SceneInvalidator,
}

impl<'a> SwitchHandler<'a> {
    pub const fn new(
        dataver: Dataver,
        switch: Switch,
        gate: Gate<'a>,
        scenes: &'a dyn SceneInvalidator,
    ) -> Self {
        SwitchHandler {
            dataver,
            switch,
            gate,
            scenes,
        }
    }

    pub const fn adapt(self) -> HandlerAdaptor<Self> {
        HandlerAdaptor(self)
    }

    pub const fn switch(&self) -> Switch {
        self.switch
    }

    /// For a command (not a scene).
    fn set(&self, on: bool) -> Result<(), Error> {
        self.switch.set(&self.gate, on)?;
        if self.switch.scenable() {
            self.scenes
                .scenable_attribute_changed(self.switch.endpoint());
        }
        Ok(())
    }
}

/// Registered with the Scenes Management clusters for the outputs only (see
/// the module docs).
impl SceneClusterHandler for SwitchHandler<'_> {
    const CLUSTER_ID: ClusterId = FULL_CLUSTER.id;

    fn endpoint_id(&self) -> EndptId {
        self.switch.endpoint()
    }

    fn is_scenable_attribute(attribute_id: AttrId) -> bool {
        attribute_id == AttributeId::OnOff as AttrId
    }

    fn capture<P: TLVBuilderParent>(
        &self,
        avp_array: AttributeValuePairStructArrayBuilder<P>,
    ) -> Result<AttributeValuePairStructArrayBuilder<P>, Error> {
        let on = self.switch.is_on(&self.gate);
        avp_array.push_u8(AttributeId::OnOff as AttrId, on.into())
    }

    async fn apply<C: HandlerContext>(
        &self,
        _ctx: &C,
        avp_list: &TLVArray<'_, AttributeValuePairStruct<'_>>,
        _transition_time_ms: u32,
    ) -> Result<(), Error> {
        for avp in avp_list.iter() {
            let avp = avp?;
            if avp.attribute_id()? == AttributeId::OnOff as AttrId
                && let Some(value) = avp.value_unsigned_8()?
            {
                // Reported like any other change, by `ClosureHandler::run`.
                self.switch.set(&self.gate, value != 0)?;
            }
        }
        Ok(())
    }
}

impl ClusterHandler for SwitchHandler<'_> {
    const CLUSTER: Cluster<'static> = ON_OFF_CLUSTER;

    fn dataver(&self) -> u32 {
        self.dataver.get()
    }

    fn dataver_changed(&self) {
        self.dataver.changed();
    }

    fn on_off(&self, _ctx: impl ReadContext) -> Result<bool, Error> {
        Ok(self.switch.is_on(&self.gate))
    }

    fn handle_off(&self, _ctx: impl InvokeContext) -> Result<(), Error> {
        self.set(false)
    }

    fn handle_on(&self, _ctx: impl InvokeContext) -> Result<(), Error> {
        self.set(true)
    }

    fn handle_toggle(&self, _ctx: impl InvokeContext) -> Result<(), Error> {
        self.set(!self.switch.is_on(&self.gate))
    }

    fn handle_off_with_effect(
        &self,
        _ctx: impl InvokeContext,
        _request: OffWithEffectRequest<'_>,
    ) -> Result<(), Error> {
        Err(ErrorCode::CommandNotFound.into())
    }

    fn handle_on_with_recall_global_scene(&self, _ctx: impl InvokeContext) -> Result<(), Error> {
        Err(ErrorCode::CommandNotFound.into())
    }

    fn handle_on_with_timed_off(
        &self,
        _ctx: impl InvokeContext,
        _request: OnWithTimedOffRequest<'_>,
    ) -> Result<(), Error> {
        Err(ErrorCode::CommandNotFound.into())
    }
}
