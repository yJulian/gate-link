//! The motor currents, one Electrical Sensor per leaf.

use gate_core::{Controls, Leaf};
use rs_matter::dm::Cluster;
use rs_matter::dm::clusters::app::elec_pwr_meas::{
    ElecPwrMeasHooks, OutOfBandMessage, PowerModeEnum,
};
use rs_matter::dm::clusters::app::measurement::{MeasurementAccuracy, MeasurementAccuracyRange};
use rs_matter::dm::clusters::decl::globals::MeasurementTypeEnum;
use rs_matter::im::{AmperageMilliA, PowerMilliW};

use crate::node::CURRENT_CLUSTER;

/// The ACS724-20AB, in mA.
const MAX_MA: i64 = 20_000;

pub struct MotorCurrent<'a> {
    pub controls: &'a Controls,
    pub leaf: Leaf,
}

impl ElecPwrMeasHooks for MotorCurrent<'_> {
    const CLUSTER: Cluster<'static> = CURRENT_CLUSTER;
    const POWER_MODE: PowerModeEnum = PowerModeEnum::AC;
    const ACCURACY: &'static [MeasurementAccuracy] = &[
        // Mandatory in the cluster, but the board doesn't measure the mains
        // voltage: always null.
        MeasurementAccuracy::new(
            MeasurementTypeEnum::ActivePower,
            0,
            0,
            &[MeasurementAccuracyRange::percent(0, 0, 10_000)],
        ),
        MeasurementAccuracy::new(
            MeasurementTypeEnum::ActiveCurrent,
            0,
            MAX_MA,
            &[MeasurementAccuracyRange::percent(0, MAX_MA, 500)],
        ),
    ];

    fn active_power(&self) -> Option<PowerMilliW> {
        None
    }

    fn active_current(&self) -> Option<AmperageMilliA> {
        Some(self.controls.current_ma(self.leaf) as AmperageMilliA)
    }

    async fn run<F: Fn(OutOfBandMessage)>(&self, _notify: F) {
        // `ClosureHandler::run` reports the changes of the whole node.
        core::future::pending().await
    }
}
