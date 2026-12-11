//! A real gate without hardware, on a clock that only moves by hand.

use core::convert::Infallible;
use core::future::Future;
use core::pin::{Pin, pin};
use core::task::{Context, Poll, Waker};
use std::boxed::Box;

use embassy_time::{Duration, MockDriver};
use embedded_hal::digital::{ErrorType, OutputPin};
use gate_core::{Controls, Gate, LeafTiming, Motor, OpenClose};

struct NoPin;

impl ErrorType for NoPin {
    type Error = Infallible;
}

impl OutputPin for NoPin {
    fn set_low(&mut self) -> Result<(), Infallible> {
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

/// The running gate task of a closed gate, 10 s from end to end.
pub struct TestGate<'a> {
    task: Pin<Box<dyn Future<Output = ()> + 'a>>,
    _clock: std::sync::MutexGuard<'static, ()>,
}

/// The mock clock is one per process, so only one gate at a time uses it.
static CLOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

impl<'a> TestGate<'a> {
    pub fn new(controls: &'a Controls) -> Self {
        let clock = CLOCK
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        MockDriver::get().reset();
        let motor = || {
            let travel = Duration::from_secs(10);
            Motor::new(
                OpenClose::new(NoPin, NoPin),
                LeafTiming {
                    open_initial_delay: Duration::from_secs(0),
                    open_duration: travel,
                    close_initial_delay: Duration::from_secs(0),
                    close_duration: travel,
                },
                Duration::from_secs(1),
                Duration::from_secs(1),
                0,
            )
        };
        let mut gate = Gate::new(controls, motor(), motor(), false, || {});
        TestGate {
            task: Box::pin(async move {
                loop {
                    gate.step().await;
                }
            }),
            _clock: clock,
        }
    }

    pub fn run_secs(&mut self, secs: u64) {
        for _ in 0..secs * 10 {
            self.poll();
            MockDriver::get().advance(Duration::from_millis(100));
        }
        self.poll();
    }

    fn poll(&mut self) {
        let mut context = Context::from_waker(Waker::noop());
        // A wake-up in the middle of a poll isn't seen by this poll.
        for _ in 0..3 {
            let task = pin!(&mut self.task);
            assert_eq!(task.poll(&mut context), Poll::Pending);
        }
    }
}
