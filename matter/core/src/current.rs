//! What the motors draw, as one Electrical Sensor for the whole gate: the
//! current of both leaves together, and the power that makes at the mains
//! voltage.
//!
//! The board measures the current only (one ACS724 per motor), not the
//! voltage. The power is the current times [`MAINS_VOLTAGE_V`], which is
//! really the apparent power: the motors' power factor, below 1, isn't known.
//! So it reads somewhat high, and its accuracy says so.

use gate_core::{Controls, Leaf};
use rs_matter::dm::Cluster;
use rs_matter::dm::clusters::app::elec_pwr_meas::{
    ElecPwrMeasHooks, OutOfBandMessage, PowerModeEnum,
};
use rs_matter::dm::clusters::app::measurement::{MeasurementAccuracy, MeasurementAccuracyRange};
use rs_matter::dm::clusters::decl::globals::MeasurementTypeEnum;
use rs_matter::im::{AmperageMilliA, PowerMilliW};

use crate::node::CURRENT_CLUSTER;

/// The motors' supply: the mains, nominally.
pub const MAINS_VOLTAGE_V: i64 = 230;

/// Two ACS724-20AB, in mA.
const MAX_MA: i64 = 2 * 20_000;
const MAX_MW: i64 = MAX_MA * MAINS_VOLTAGE_V;

/// Both motors together, in mA.
pub fn total_ma(controls: &Controls) -> u32 {
    [Leaf::A, Leaf::B]
        .map(|leaf| u32::from(controls.current_ma(leaf)))
        .iter()
        .sum()
}

/// What they draw at [`MAINS_VOLTAGE_V`], in mW.
pub fn power_mw(total_ma: u32) -> PowerMilliW {
    i64::from(total_ma) * MAINS_VOLTAGE_V
}

pub struct MotorCurrent<'a> {
    pub controls: &'a Controls,
}

impl ElecPwrMeasHooks for MotorCurrent<'_> {
    const CLUSTER: Cluster<'static> = CURRENT_CLUSTER;
    const POWER_MODE: PowerModeEnum = PowerModeEnum::AC;
    const ACCURACY: &'static [MeasurementAccuracy] = &[
        // The current's 5 %, the mains voltage's 10 %, and the power factor.
        MeasurementAccuracy::new(
            MeasurementTypeEnum::ActivePower,
            0,
            MAX_MW,
            &[MeasurementAccuracyRange::percent(0, MAX_MW, 3_000)],
        ),
        MeasurementAccuracy::new(
            MeasurementTypeEnum::ActiveCurrent,
            0,
            MAX_MA,
            &[MeasurementAccuracyRange::percent(0, MAX_MA, 500)],
        ),
    ];

    fn active_power(&self) -> Option<PowerMilliW> {
        Some(power_mw(total_ma(self.controls)))
    }

    fn active_current(&self) -> Option<AmperageMilliA> {
        Some(total_ma(self.controls).into())
    }

    async fn run<F: Fn(OutOfBandMessage)>(&self, _notify: F) {
        // `ClosureHandler::run` reports the changes of the whole node.
        core::future::pending().await
    }
}
