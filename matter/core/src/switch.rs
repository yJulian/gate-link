//! Everything that is simply on or off, each an On/Off Plug-in Unit: the
//! spare outputs, the light barrier bypass and the wind lock.
//!
//! None of them is persisted here: the outputs are off after every boot, the
//! bypass is one-shot, and the wind lock is the gate's to remember. (That's
//! why this isn't rs-matter's own `OnOffHandler`, which restores its state.)

use gate_core::{Controls, Output};
use rs_matter::dm::clusters::decl::on_off::{
    ClusterHandler, HandlerAdaptor, OffWithEffectRequest, OnWithTimedOffRequest,
};
use rs_matter::dm::{Cluster, Dataver, EndptId, InvokeContext, ReadContext};
use rs_matter::error::{Error, ErrorCode};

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
}

impl<'a> SwitchHandler<'a> {
    pub const fn new(dataver: Dataver, switch: Switch, gate: Gate<'a>) -> Self {
        SwitchHandler {
            dataver,
            switch,
            gate,
        }
    }

    pub const fn adapt(self) -> HandlerAdaptor<Self> {
        HandlerAdaptor(self)
    }

    fn set(&self, on: bool) -> Result<(), Error> {
        Ok(self.switch.set(&self.gate, on)?)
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
