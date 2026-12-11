//! The BOOT button (SW2, GPIO9, active-low). What holding or pressing it
//! does is each firmware's own.

use embassy_time::{Duration, Instant, Timer};
use esp_hal::gpio::{Input, InputConfig, Pull};
use esp_hal::peripherals::GPIO9;

const POLL_INTERVAL: Duration = Duration::from_millis(50);

/// How long the button is held at boot to reset the network configuration.
pub const RESET_HOLD: Duration = Duration::from_secs(5);

pub fn button(pin: GPIO9<'static>) -> Input<'static> {
    Input::new(pin, InputConfig::default().with_pull(Pull::Up))
}

/// Whether `button` is held right now and stays so for `hold`. Returns as
/// soon as it isn't.
pub async fn held_for(button: &Input<'_>, hold: Duration) -> bool {
    let start = Instant::now();
    while button.is_low() {
        if start.elapsed() >= hold {
            return true;
        }
        Timer::after(POLL_INTERVAL).await;
    }
    false
}
