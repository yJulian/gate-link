//! The gate as a Matter closure (Closure Control cluster): open, close and
//! stop, its position, and why it stopped.
//!
//! Commands go to [`gate_core::Controls`] like those of any other input, so
//! light barriers and the wind lock stay the gate's own business.

use gate_core::Controls;
use log::{info, warn};
use rs_matter::dm::clusters::decl::closure_control::{
    ClosureErrorEnum, ClusterHandler, HandlerAdaptor, MainStateEnum, MoveToRequest,
    MovementCompleted, OperationalError, OverallCurrentStateStructBuilder,
    OverallTargetStateStructBuilder, SecureStateChanged, TargetPositionEnum,
};
use rs_matter::dm::{
    ArrayAttributeRead, Cluster, Dataver, HandlerContext, InvokeContext, ReadContext,
};
use rs_matter::error::{Error, ErrorCode};
use rs_matter::tlv::{
    Nullable, NullableBuilder, TLVBuilderParent, ToTLVArrayBuilder, ToTLVBuilder,
};

use crate::Gate;
use crate::node::{CLOSURE_CLUSTER, CLOSURE_ENDPOINT};
use crate::status::{ClosureEvent, Status};

pub struct ClosureHandler<'a> {
    dataver: Dataver,
    gate: Gate<'a>,
}

impl<'a> ClosureHandler<'a> {
    pub const fn new(dataver: Dataver, gate: Gate<'a>) -> Self {
        ClosureHandler { dataver, gate }
    }

    pub const fn adapt(self) -> HandlerAdaptor<Self> {
        HandlerAdaptor(self)
    }

    fn status(&self) -> Status {
        Status::of(&self.gate)
    }
}

/// Executes a MoveTo command. Like the spec asks, it's refused while the
/// closure is in a protective state (the wind lock). A light barrier in the
/// way is only known to the gate itself: it then doesn't move and reports
/// why ([`Status::error`]).
pub fn move_to(controls: &Controls, position: Option<TargetPositionEnum>) -> Result<(), ErrorCode> {
    if controls.wind_locked() {
        warn!("Gate locked by wind guard - refusing MoveTo");
        return Err(ErrorCode::InvalidInState);
    }
    match position {
        Some(TargetPositionEnum::MoveToFullyOpen) => controls.open(),
        Some(TargetPositionEnum::MoveToFullyClosed) => controls.close(),
        // Only latch or speed given, neither of which the gate has.
        None => {}
        // Pedestrian/ventilation/signature positions: not supported.
        Some(_) => return Err(ErrorCode::ConstraintError),
    }
    Ok(())
}

impl ClusterHandler for ClosureHandler<'_> {
    const CLUSTER: Cluster<'static> = CLOSURE_CLUSTER;

    fn dataver(&self) -> u32 {
        self.dataver.get()
    }

    fn dataver_changed(&self) {
        self.dataver.changed();
    }

    /// Reports every change of the gate - the whole node's, not only this
    /// cluster's, so there is one place that watches the gate.
    async fn run(&self, ctx: impl HandlerContext) -> Result<(), Error> {
        let mut reported = self.status();
        loop {
            self.gate.changed.wait().await;
            let status = self.status();
            for (endpoint, cluster, attribute) in status.changed_attributes(&reported) {
                ctx.notify_attr_changed(endpoint, cluster, attribute);
            }
            for event in status.events(&reported) {
                info!("Closure event: {event:?}");
                if let Err(err) = emit(&ctx, event) {
                    warn!("Failed to emit {event:?}: {err:?}");
                }
            }
            reported = status;
        }
    }

    fn main_state(&self, _ctx: impl ReadContext) -> Result<MainStateEnum, Error> {
        Ok(self.status().main_state)
    }

    fn current_error_list<P: TLVBuilderParent>(
        &self,
        _ctx: impl ReadContext,
        builder: ArrayAttributeRead<
            ToTLVArrayBuilder<P, ClosureErrorEnum>,
            ToTLVBuilder<P, ClosureErrorEnum>,
        >,
    ) -> Result<P, Error> {
        let error = self.status().error;
        match builder {
            ArrayAttributeRead::ReadAll(mut array) => {
                if let Some(error) = error {
                    array = array.push(&error)?;
                }
                Ok(array.end()?)
            }
            ArrayAttributeRead::ReadOne(0, item) if let Some(error) = error => {
                Ok(item.set(&error)?)
            }
            ArrayAttributeRead::ReadOne(..) => Err(ErrorCode::ConstraintError.into()),
            ArrayAttributeRead::ReadNone(array) => Ok(array.end()?),
        }
    }

    fn overall_current_state<P: TLVBuilderParent>(
        &self,
        _ctx: impl ReadContext,
        builder: NullableBuilder<P, OverallCurrentStateStructBuilder<P>>,
    ) -> Result<P, Error> {
        let status = self.status();
        builder
            .non_null()?
            .position(Some(Nullable::some(status.position)))?
            .latch(None)?
            .speed(None)?
            .secure_state(Nullable::some(status.secure()))?
            .end()
    }

    fn overall_target_state<P: TLVBuilderParent>(
        &self,
        _ctx: impl ReadContext,
        builder: NullableBuilder<P, OverallTargetStateStructBuilder<P>>,
    ) -> Result<P, Error> {
        builder
            .non_null()?
            .position(Some(Nullable::new(self.status().target)))?
            .latch(None)?
            .speed(None)?
            .end()
    }

    fn handle_stop(&self, _ctx: impl InvokeContext) -> Result<(), Error> {
        // Always a success, but without effect unless the gate moves.
        if self.status().main_state == MainStateEnum::Moving {
            self.gate.controls.stop();
        }
        Ok(())
    }

    fn handle_move_to(
        &self,
        _ctx: impl InvokeContext,
        request: MoveToRequest<'_>,
    ) -> Result<(), Error> {
        let position = request.position()?;
        if position.is_none() && request.latch()?.is_none() && request.speed()?.is_none() {
            return Err(ErrorCode::InvalidCommand.into());
        }
        Ok(move_to(self.gate.controls, position)?)
    }

    fn handle_calibrate(&self, _ctx: impl InvokeContext) -> Result<(), Error> {
        Err(ErrorCode::CommandNotFound.into())
    }
}

fn emit(ctx: impl HandlerContext, event: ClosureEvent) -> Result<(), Error> {
    match event {
        ClosureEvent::OperationalError(error) => {
            OperationalError::emit_for(ctx, CLOSURE_ENDPOINT, |event| {
                event.error_state()?.push(&error)?.end()?.end()
            })
        }
        ClosureEvent::MovementCompleted => {
            MovementCompleted::emit_for(ctx, CLOSURE_ENDPOINT, |event| event.end())
        }
        ClosureEvent::SecureStateChanged(secure) => {
            SecureStateChanged::emit_for(ctx, CLOSURE_ENDPOINT, |event| {
                event.secure_value(secure)?.end()
            })
        }
    }
    .map(|_| ())
}
