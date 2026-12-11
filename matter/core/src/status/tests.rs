//! A real gate on a simulated clock, seen through Matter.

use core::sync::atomic::{AtomicU8, Ordering};

use embassy_sync::signal::Signal;
use gate_core::{Controls, Leaf, Output};
use rs_matter::error::ErrorCode;

use super::*;
use crate::closure::move_to;
use crate::node::CLOSURE_ENDPOINT;
use crate::test_gate::TestGate;
use crate::{Gate, Outputs};

struct TestOutputs(AtomicU8);

impl Outputs for TestOutputs {
    fn set(&self, output: Output, on: bool) {
        let bit = 1 << output.index();
        if on {
            self.0.fetch_or(bit, Ordering::Relaxed);
        } else {
            self.0.fetch_and(!bit, Ordering::Relaxed);
        }
    }

    fn states(&self) -> [bool; 3] {
        Output::ALL.map(|o| self.0.load(Ordering::Relaxed) & 1 << o.index() != 0)
    }
}

/// Runs `test` with a closed gate, and everything Matter sees of it.
fn with_gate(test: impl FnOnce(&Gate<'_>, &mut TestGate<'_>)) {
    let controls = Controls::new();
    let outputs = TestOutputs(AtomicU8::new(0));
    let changed = Signal::new();
    let gate = Gate {
        controls: &controls,
        outputs: &outputs,
        changed: &changed,
    };
    test(&gate, &mut TestGate::new(&controls));
}

const OPEN: Option<TargetPositionEnum> = Some(TargetPositionEnum::MoveToFullyOpen);
const CLOSE: Option<TargetPositionEnum> = Some(TargetPositionEnum::MoveToFullyClosed);

fn closure_attributes(new: &Status, old: &Status) -> Vec<AttrId> {
    new.changed_attributes(old)
        .filter(|(endpoint, _, _)| *endpoint == CLOSURE_ENDPOINT)
        .map(|(_, _, attribute)| attribute)
        .collect()
}

#[test]
fn opening_and_closing_over_matter() {
    with_gate(|gate, motors| {
        let closed = Status::of(gate);
        assert_eq!(closed.main_state, MainStateEnum::Stopped);
        assert_eq!(closed.position, CurrentPositionEnum::FullyClosed);
        assert!(closed.secure());

        move_to(gate.controls, OPEN).unwrap();
        motors.run_secs(1);
        let opening = Status::of(gate);
        assert_eq!(opening.main_state, MainStateEnum::Moving);
        assert_eq!(opening.target, OPEN);
        // Not closed any more from the moment it moves.
        assert_eq!(opening.position, CurrentPositionEnum::PartiallyOpened);
        assert_eq!(
            closure_attributes(&opening, &closed),
            [
                Closure::MainState as AttrId,
                Closure::OverallCurrentState as AttrId,
                Closure::OverallTargetState as AttrId,
            ]
        );
        assert_eq!(
            opening.events(&closed).collect::<Vec<_>>(),
            [ClosureEvent::SecureStateChanged(false)]
        );

        motors.run_secs(60);
        let open = Status::of(gate);
        assert_eq!(open.main_state, MainStateEnum::Stopped);
        assert_eq!(open.position, CurrentPositionEnum::FullyOpened);
        assert_eq!(open.target, None);
        assert_eq!(
            open.events(&opening).collect::<Vec<_>>(),
            [ClosureEvent::MovementCompleted]
        );

        move_to(gate.controls, CLOSE).unwrap();
        motors.run_secs(1);
        assert_eq!(Status::of(gate).target, CLOSE);
        motors.run_secs(60);
        assert_eq!(Status::of(gate), closed);
        assert_eq!(
            closed.events(&open).collect::<Vec<_>>(),
            [ClosureEvent::SecureStateChanged(true)]
        );
    });
}

#[test]
fn nothing_to_report_when_nothing_changed() {
    with_gate(|gate, _| {
        let status = Status::of(gate);
        assert_eq!(status.changed_attributes(&status).count(), 0);
        assert_eq!(status.events(&status).count(), 0);
    });
}

#[test]
fn a_light_barrier_is_reported_as_the_reason_until_the_next_movement() {
    with_gate(|gate, motors| {
        let before = Status::of(gate);
        gate.controls.barrier1_set(true);
        // Not the command's fault: the gate just doesn't move.
        move_to(gate.controls, OPEN).unwrap();
        motors.run_secs(1);
        let blocked = Status::of(gate);
        assert_eq!(blocked.error, Some(ClosureErrorEnum::BlockedBySensor));
        // Still free to try again.
        assert_eq!(blocked.main_state, MainStateEnum::Stopped);
        assert_eq!(
            closure_attributes(&blocked, &before),
            [Closure::CurrentErrorList as AttrId]
        );
        assert_eq!(
            blocked.events(&before).collect::<Vec<_>>(),
            [ClosureEvent::OperationalError(
                ClosureErrorEnum::BlockedBySensor
            )]
        );

        gate.controls.barrier1_set(false);
        move_to(gate.controls, OPEN).unwrap();
        motors.run_secs(1);
        let moving = Status::of(gate);
        assert_eq!(moving.error, None);
        // The error going away is no event.
        assert!(
            !moving
                .events(&blocked)
                .any(|event| matches!(event, ClosureEvent::OperationalError(_)))
        );
    });
}

#[test]
fn the_wind_lock_protects_the_gate_from_matter_too() {
    with_gate(|gate, motors| {
        assert_eq!(
            Switch::WindLock.set(gate, true),
            Err(ErrorCode::InvalidInState)
        );

        gate.controls.wind_trigger();
        motors.run_secs(1);
        // It's being opened...
        assert_eq!(Status::of(gate).main_state, MainStateEnum::Moving);
        motors.run_secs(60);
        // ...and held open.
        let locked = Status::of(gate);
        assert_eq!(locked.main_state, MainStateEnum::Protected);
        assert_eq!(locked.position, CurrentPositionEnum::FullyOpened);
        assert_eq!(
            move_to(gate.controls, CLOSE),
            Err(ErrorCode::InvalidInState)
        );
        motors.run_secs(60);
        assert_eq!(Status::of(gate), locked);

        // Already on: fine.
        Switch::WindLock.set(gate, true).unwrap();
        Switch::WindLock.set(gate, false).unwrap();
        assert!(gate.changed.signaled());
        let unlocked = Status::of(gate);
        assert_eq!(unlocked.main_state, MainStateEnum::Stopped);
        assert!(unlocked.changed_attributes(&locked).any(|changed| changed
            == (
                Switch::WindLock.endpoint(),
                ON_OFF_CLUSTER.id,
                OnOff::OnOff as AttrId
            )));
        move_to(gate.controls, CLOSE).unwrap();
        motors.run_secs(60);
        assert!(Status::of(gate).secure());
    });
}

#[test]
fn positions_the_gate_does_not_have_are_refused() {
    with_gate(|gate, motors| {
        for position in [
            TargetPositionEnum::MoveToPedestrianPosition,
            TargetPositionEnum::MoveToVentilationPosition,
            TargetPositionEnum::MoveToSignaturePosition,
        ] {
            assert_eq!(
                move_to(gate.controls, Some(position)),
                Err(ErrorCode::ConstraintError)
            );
        }
        // Only a latch or a speed: nothing to do.
        move_to(gate.controls, None).unwrap();
        motors.run_secs(1);
        assert_eq!(Status::of(gate).main_state, MainStateEnum::Stopped);
    });
}

#[test]
fn each_switch_switches_its_own_thing() {
    with_gate(|gate, _| {
        for (i, switch) in Switch::ALL.into_iter().enumerate() {
            if switch == Switch::WindLock {
                continue;
            }
            let before = Status::of(gate);
            switch.set(gate, true).unwrap();
            let after = Status::of(gate);
            assert!(after.switches[i]);
            assert_eq!(
                after.changed_attributes(&before).collect::<Vec<_>>(),
                [(switch.endpoint(), ON_OFF_CLUSTER.id, OnOff::OnOff as AttrId)]
            );
            switch.set(gate, false).unwrap();
            assert_eq!(Status::of(gate), before);
        }
    });
}

#[test]
fn both_motor_currents_and_their_power_are_reported_together() {
    with_gate(|gate, _| {
        let before = Status::of(gate);
        gate.controls.current_sample(Leaf::A, 900);
        gate.controls.current_sample(Leaf::B, 1250);
        let after = Status::of(gate);
        assert_eq!(after.current, 2150);
        // At the mains voltage: 494.5 W.
        assert_eq!(crate::current::power_mw(after.current), 494_500);
        assert_eq!(
            after.changed_attributes(&before).collect::<Vec<_>>(),
            [
                (
                    CURRENT_ENDPOINT,
                    CURRENT_CLUSTER.id,
                    Electrical::ActiveCurrent as AttrId
                ),
                (
                    CURRENT_ENDPOINT,
                    CURRENT_CLUSTER.id,
                    Electrical::ActivePower as AttrId
                ),
            ]
        );
    });
}
