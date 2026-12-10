//! How a leaf's motor is switched: the [`MotorRelays`] a [`Motor`](crate::Motor)
//! drives, and the two ways a board can wire them.
//!
//! - [`PowerDirection`] (the gate-link board): a power relay feeds mains to
//!   a changeover direction relay, which picks the motor winding. The
//!   changeover is a hardware interlock (both windings can never be fed at
//!   once), but the direction relay must never switch under load: it only
//!   switches while the power relay is off and has been for `settle`, and
//!   the power relay only closes once the direction relay has settled.
//! - [`OpenClose`]: one relay per direction, both switched directly.

use core::convert::Infallible;

use embassy_time::{Duration, Instant};
use embedded_hal::digital::OutputPin;

use crate::motor::Direction;

/// The relays of one leaf's motor.
pub trait MotorRelays {
    /// Energizes the motor in `direction`, if the relays allow it right now.
    /// Otherwise they get ready for it (as far as they may yet) and say when
    /// to try again: `Err(at)`. Only called while the motor is off.
    fn try_run(&mut self, direction: Direction, now: Instant) -> Result<(), Instant>;

    /// De-energizes the motor, right away.
    fn off(&mut self, now: Instant);

    /// When [`tidy`](Self::tidy) has something to do while the motor is
    /// idle (e.g. release a direction relay that is no longer needed).
    fn tidy_at(&self) -> Option<Instant>;

    /// Does what is due at [`tidy_at`](Self::tidy_at). Never energizes the
    /// motor.
    fn tidy(&mut self, now: Instant);
}

/// One relay for each direction. Starting releases the other one first.
pub struct OpenClose<P> {
    open: P,
    close: P,
}

impl<P: OutputPin<Error = Infallible>> OpenClose<P> {
    /// Takes over both relays and releases them.
    pub fn new(mut open: P, mut close: P) -> Self {
        let Ok(()) = open.set_low();
        let Ok(()) = close.set_low();
        OpenClose { open, close }
    }
}

impl<P: OutputPin<Error = Infallible>> MotorRelays for OpenClose<P> {
    fn try_run(&mut self, direction: Direction, _now: Instant) -> Result<(), Instant> {
        let (on, off) = match direction {
            Direction::Opening => (&mut self.open, &mut self.close),
            Direction::Closing => (&mut self.close, &mut self.open),
        };
        let Ok(()) = off.set_low();
        let Ok(()) = on.set_high();
        Ok(())
    }

    fn off(&mut self, _now: Instant) {
        let Ok(()) = self.open.set_low();
        let Ok(()) = self.close.set_low();
    }

    fn tidy_at(&self) -> Option<Instant> {
        None
    }

    fn tidy(&mut self, _now: Instant) {}
}

/// A power relay and a changeover direction relay behind it.
///
/// The direction relay is energized only for its direction
/// (`energized_for`), and released again once the motor is idle, so its
/// coil isn't powered while the gate stands still.
pub struct PowerDirection<P> {
    power: P,
    direction: P,
    /// The direction the energized direction relay drives the motor in.
    energized_for: Direction,
    /// How long a relay takes to have certainly switched (operate or
    /// release time, contact bounce, the arc dying at the next zero
    /// crossing): the gap between switching one relay and the other.
    settle: Duration,
    powered: bool,
    direction_energized: bool,
    /// When the power relay was last released, and the direction relay last
    /// switched.
    power_off_at: Instant,
    direction_switched_at: Instant,
}

impl<P: OutputPin<Error = Infallible>> PowerDirection<P> {
    /// Takes over both relays and releases them (the power relay first).
    /// Either may have been energized until now (a reset doesn't
    /// necessarily release them), so neither switches again for `settle`.
    pub fn new(mut power: P, mut direction: P, energized_for: Direction, settle: Duration) -> Self {
        let Ok(()) = power.set_low();
        let Ok(()) = direction.set_low();
        let now = Instant::now();
        PowerDirection {
            power,
            direction,
            energized_for,
            settle,
            powered: false,
            direction_energized: false,
            power_off_at: now,
            direction_switched_at: now,
        }
    }

    fn switch_direction(&mut self, energized: bool, now: Instant) {
        let Ok(()) = self.direction.set_state(energized.into());
        self.direction_energized = energized;
        self.direction_switched_at = now;
    }
}

impl<P: OutputPin<Error = Infallible>> MotorRelays for PowerDirection<P> {
    fn try_run(&mut self, direction: Direction, now: Instant) -> Result<(), Instant> {
        let energize = direction == self.energized_for;
        if self.powered {
            if self.direction_energized == energize {
                return Ok(());
            }
            // Never switch the direction under load: off first.
            self.off(now);
        }
        if self.direction_energized != energize {
            let may_switch_at = self.power_off_at + self.settle;
            if now < may_switch_at {
                return Err(may_switch_at);
            }
            self.switch_direction(energize, now);
        }
        let may_power_at = self.direction_switched_at + self.settle;
        if now < may_power_at {
            return Err(may_power_at);
        }
        let Ok(()) = self.power.set_high();
        self.powered = true;
        Ok(())
    }

    fn off(&mut self, now: Instant) {
        let Ok(()) = self.power.set_low();
        if self.powered {
            self.powered = false;
            self.power_off_at = now;
        }
    }

    fn tidy_at(&self) -> Option<Instant> {
        (!self.powered && self.direction_energized).then(|| {
            (self.power_off_at + self.settle).max(self.direction_switched_at + self.settle)
        })
    }

    fn tidy(&mut self, now: Instant) {
        if let Some(at) = self.tidy_at()
            && now >= at
        {
            self.switch_direction(false, now);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{self, Clock, MockPin, PinLog, off, on};

    const SETTLE: Duration = Duration::from_millis(100);

    /// Relays that energize the direction relay for closing, taken over at
    /// t = 0 and settled by t = 100.
    fn relays(clock: &Clock, log: &PinLog) -> PowerDirection<MockPin> {
        let r = PowerDirection::new(log.pin("pwr"), log.pin("dir"), Direction::Closing, SETTLE);
        clock.advance(SETTLE);
        r
    }

    fn ms(ms: u64) -> Duration {
        Duration::from_millis(ms)
    }

    fn at(ms: u64) -> Instant {
        Instant::from_millis(ms)
    }

    #[test]
    fn nothing_switches_until_the_relays_taken_over_have_settled() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut r = PowerDirection::new(log.pin("pwr"), log.pin("dir"), Direction::Closing, SETTLE);
        clock.advance(ms(50));
        assert_eq!(r.try_run(Direction::Opening, Instant::now()), Err(at(100)));
        assert_eq!(r.try_run(Direction::Closing, Instant::now()), Err(at(100)));
        assert!(!log.any_high());
    }

    #[test]
    fn the_unenergized_direction_powers_up_at_once() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut r = relays(&clock, &log);
        assert_eq!(r.try_run(Direction::Opening, Instant::now()), Ok(()));
        assert_eq!(log.take(), [on(100, "pwr")]);
        assert_eq!(r.tidy_at(), None);
    }

    #[test]
    fn the_direction_relay_settles_before_the_power_relay_closes() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut r = relays(&clock, &log);
        assert_eq!(r.try_run(Direction::Closing, Instant::now()), Err(at(200)));
        clock.advance(ms(99));
        assert_eq!(r.try_run(Direction::Closing, Instant::now()), Err(at(200)));
        clock.advance(ms(1));
        assert_eq!(r.try_run(Direction::Closing, Instant::now()), Ok(()));
        assert_eq!(log.take(), [on(100, "dir"), on(200, "pwr")]);
    }

    #[test]
    fn the_direction_relay_only_switches_once_the_power_relay_is_open() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut r = relays(&clock, &log);
        r.try_run(Direction::Opening, Instant::now()).unwrap();
        clock.advance(ms(1000));
        r.off(Instant::now()); // off at 1100

        // Reversing right away: nothing switches until 1200.
        clock.advance(ms(20));
        assert_eq!(r.try_run(Direction::Closing, Instant::now()), Err(at(1200)));
        clock.advance(ms(80));
        assert_eq!(r.try_run(Direction::Closing, Instant::now()), Err(at(1300)));
        clock.advance(ms(100));
        assert_eq!(r.try_run(Direction::Closing, Instant::now()), Ok(()));
        assert_eq!(
            log.take(),
            [
                on(100, "pwr"),
                off(1100, "pwr"),
                on(1200, "dir"),
                on(1300, "pwr")
            ]
        );
    }

    #[test]
    fn running_the_other_way_while_powered_cuts_the_power_first() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut r = relays(&clock, &log);
        r.try_run(Direction::Opening, Instant::now()).unwrap();
        clock.advance(ms(500));
        assert_eq!(r.try_run(Direction::Closing, Instant::now()), Err(at(700)));
        assert_eq!(log.take(), [on(100, "pwr"), off(600, "pwr")]);
        assert!(!log.is_high("dir"));
    }

    #[test]
    fn an_idle_direction_relay_is_released_once_the_power_relay_is_open() {
        let clock = sim::reset_clock();
        let log = PinLog::new();
        let mut r = relays(&clock, &log);
        let _ = r.try_run(Direction::Closing, Instant::now());
        clock.advance(SETTLE);
        r.try_run(Direction::Closing, Instant::now()).unwrap();
        assert_eq!(r.tidy_at(), None); // running
        clock.advance(ms(5000));
        r.off(Instant::now()); // off at 5200
        assert_eq!(r.tidy_at(), Some(at(5300)));
        clock.advance(ms(50));
        r.tidy(Instant::now());
        assert!(log.is_high("dir"));
        clock.advance(ms(50));
        r.tidy(Instant::now());
        assert_eq!(r.tidy_at(), None);
        assert_eq!(
            log.take(),
            [
                on(100, "dir"),
                on(200, "pwr"),
                off(5200, "pwr"),
                off(5300, "dir")
            ]
        );
    }

    #[test]
    fn open_close_switches_directly_and_exclusively() {
        let _clock = sim::reset_clock();
        let log = PinLog::new();
        let mut r = OpenClose::new(log.pin("open"), log.pin("close"));
        r.try_run(Direction::Opening, Instant::now()).unwrap();
        r.try_run(Direction::Closing, Instant::now()).unwrap();
        assert_eq!(log.take(), [on(0, "open"), off(0, "open"), on(0, "close")]);
        r.off(Instant::now());
        assert!(!log.any_high());
        assert_eq!(r.tidy_at(), None);
    }
}
