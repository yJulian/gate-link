//! Identify: a controller asks "which one is it?", and the warning light
//! blinks. The gate doesn't move for it.
//!
//! The closure and the switches each have their own Identify cluster (and
//! countdown), but there is one light: the latest request decides.

use embassy_time::Duration;
use gate_core::Controls;
use rs_matter::dm::clusters::identify::{
    EffectIdentifierEnum, IdentifyAction, IdentifyHandler, IdentifyHooks, IdentifyTypeEnum,
};

/// The Identify handler of one endpoint.
pub type Identify<'a> = IdentifyHandler<WarningLight<'a>>;

#[derive(Clone, Copy)]
pub struct WarningLight<'a>(pub &'a Controls);

impl IdentifyHooks for WarningLight<'_> {
    fn identify_type(&self) -> IdentifyTypeEnum {
        IdentifyTypeEnum::VisibleIndicator
    }

    fn identify(&self, action: IdentifyAction) {
        self.0.identify(blink_for(action));
    }
}

/// How long the warning light blinks for `action`, from now on;
/// [`Duration::MIN`] is not at all.
pub fn blink_for(action: IdentifyAction) -> Duration {
    match action {
        IdentifyAction::Time(seconds) => Duration::from_secs(seconds.into()),
        IdentifyAction::Cancel => Duration::MIN,
        // The light only knows blinking: each effect is some of it, about
        // as long as the spec has the effect last.
        IdentifyAction::Effect(effect, _) => match effect {
            EffectIdentifierEnum::Blink => Duration::from_secs(1),
            EffectIdentifierEnum::Okay => Duration::from_secs(2),
            EffectIdentifierEnum::ChannelChange => Duration::from_secs(8),
            EffectIdentifierEnum::Breathe => Duration::from_secs(15),
            EffectIdentifierEnum::FinishEffect | EffectIdentifierEnum::StopEffect => Duration::MIN,
        },
    }
}

#[cfg(test)]
mod tests {
    use rs_matter::dm::clusters::identify::EffectVariantEnum;

    use super::*;

    #[test]
    fn blinks_as_long_as_asked() {
        assert_eq!(blink_for(IdentifyAction::Time(15)), Duration::from_secs(15));
        assert_eq!(blink_for(IdentifyAction::Cancel), Duration::MIN);
        let effect = |e| IdentifyAction::Effect(e, EffectVariantEnum::Default);
        assert_eq!(
            blink_for(effect(EffectIdentifierEnum::Blink)),
            Duration::from_secs(1)
        );
        assert_eq!(
            blink_for(effect(EffectIdentifierEnum::StopEffect)),
            Duration::MIN
        );
    }

    #[test]
    fn identifying_blinks_the_warning_light_and_cancelling_stops_it() {
        let controls = Controls::new();
        let light = WarningLight(&controls);
        light.identify(IdentifyAction::Time(60));
        assert!(controls.identifying());
        assert!(controls.warning_light_active());
        light.identify(IdentifyAction::Cancel);
        assert!(!controls.warning_light_active());
    }
}
