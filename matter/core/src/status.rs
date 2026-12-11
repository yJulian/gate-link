//! The gate's state in Matter's terms ([`Status`], taken from
//! [`gate_core::Controls`]), and what changed between two of them: which
//! attributes to report and which events to emit.

use gate_core::{CoverState, Leaf};
use rs_matter::dm::clusters::decl::closure_control::{
    AttributeId as Closure, ClosureErrorEnum, CurrentPositionEnum, MainStateEnum,
    TargetPositionEnum,
};
use rs_matter::dm::clusters::decl::electrical_power_measurement::AttributeId as Electrical;
use rs_matter::dm::clusters::decl::on_off::AttributeId as OnOff;
use rs_matter::dm::{AttrId, ClusterId, EndptId};

use crate::Gate;
use crate::node::{
    CLOSURE_CLUSTER, CLOSURE_ENDPOINT, CURRENT_CLUSTER, CURRENT_ENDPOINTS, ON_OFF_CLUSTER,
};
use crate::switch::Switch;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Status {
    pub main_state: MainStateEnum,
    pub position: CurrentPositionEnum,
    /// Where the gate is going; `None` unless it moves.
    pub target: Option<TargetPositionEnum>,
    /// Why the last movement ended early. Not a [`MainStateEnum::VError`]:
    /// the gate is ready to move again (in that state, a controller wouldn't
    /// be allowed to even try).
    pub error: Option<ClosureErrorEnum>,
    /// In [`Switch::ALL`] order.
    pub switches: [bool; Switch::ALL.len()],
    /// Per leaf, in mA.
    pub currents: [u16; 2],
}

impl Status {
    pub fn of(gate: &Gate<'_>) -> Self {
        let controls = gate.controls;
        let target = match controls.cover_state() {
            CoverState::Opening => Some(TargetPositionEnum::MoveToFullyOpen),
            CoverState::Closing => Some(TargetPositionEnum::MoveToFullyClosed),
            CoverState::Open | CoverState::Closed => None,
        };
        Status {
            main_state: if target.is_some() {
                MainStateEnum::Moving
            } else if controls.wind_locked() {
                MainStateEnum::Protected
            } else {
                MainStateEnum::Stopped
            },
            position: match controls.at_end() {
                Some(true) if target.is_none() => CurrentPositionEnum::FullyOpened,
                Some(false) if target.is_none() => CurrentPositionEnum::FullyClosed,
                _ => CurrentPositionEnum::PartiallyOpened,
            },
            target,
            error: if controls.obstacle() {
                Some(ClosureErrorEnum::PhysicallyBlocked)
            } else if controls.barrier_stop() {
                Some(ClosureErrorEnum::BlockedBySensor)
            } else {
                None
            },
            switches: Switch::ALL.map(|switch| switch.is_on(gate)),
            currents: [Leaf::A, Leaf::B].map(|leaf| controls.current_ma(leaf)),
        }
    }

    /// Nobody can get through: what Matter calls the secure state.
    pub fn secure(&self) -> bool {
        self.position == CurrentPositionEnum::FullyClosed
    }

    /// The attributes that differ from `old`, to report to subscribers.
    pub fn changed_attributes(
        &self,
        old: &Status,
    ) -> impl Iterator<Item = (EndptId, ClusterId, AttrId)> {
        let closure = |changed: bool, attribute: Closure| {
            changed.then_some((CLOSURE_ENDPOINT, CLOSURE_CLUSTER.id, attribute as AttrId))
        };
        let closure = [
            closure(self.main_state != old.main_state, Closure::MainState),
            closure(self.error != old.error, Closure::CurrentErrorList),
            closure(self.position != old.position, Closure::OverallCurrentState),
            closure(self.target != old.target, Closure::OverallTargetState),
        ];
        let (switches, old_switches) = (self.switches, old.switches);
        let switches = Switch::ALL
            .into_iter()
            .enumerate()
            .filter(move |(i, _)| switches[*i] != old_switches[*i])
            .map(|(_, switch)| (switch.endpoint(), ON_OFF_CLUSTER.id, OnOff::OnOff as AttrId));
        let (currents, old_currents) = (self.currents, old.currents);
        let currents = CURRENT_ENDPOINTS
            .into_iter()
            .enumerate()
            .filter(move |(i, _)| currents[*i] != old_currents[*i])
            .map(|(_, endpoint)| {
                (
                    endpoint,
                    CURRENT_CLUSTER.id,
                    Electrical::ActiveCurrent as AttrId,
                )
            });
        closure
            .into_iter()
            .flatten()
            .chain(switches)
            .chain(currents)
    }

    /// The closure's events since `old`.
    pub fn events(&self, old: &Status) -> impl Iterator<Item = ClosureEvent> {
        let stopped = old.target.is_some() && self.target.is_none();
        [
            (self.error != old.error)
                .then_some(self.error)
                .flatten()
                .map(ClosureEvent::OperationalError),
            stopped.then_some(ClosureEvent::MovementCompleted),
            (self.secure() != old.secure())
                .then(|| ClosureEvent::SecureStateChanged(self.secure())),
        ]
        .into_iter()
        .flatten()
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ClosureEvent {
    OperationalError(ClosureErrorEnum),
    MovementCompleted,
    SecureStateChanged(bool),
}

#[cfg(test)]
mod tests;
