//! Generic Stepper motor runner (2-PWM / 4-PWM), driven by `crate::bsp`.

use embassy_executor::Spawner;
use embassy_time::{Duration, Ticker};
use rtt_target::{rprintln, rtt_init_print};

pub async fn run(_spawner: Spawner) {
    let mut p = embassy_stm32::init(embassy_stm32::Config::default());
    crate::bsp::embassy_bsp::apply_initial_pins!(p);
    rtt_init_print!();
    rprintln!(
        "{} BareFOC Stepper runner starting ({} motors, {} Hz)...",
        crate::bsp::BOARD_NAME,
        crate::bsp::N_MOTORS,
        crate::bsp::SYSTEM_CLOCK_HZ
    );

    let _gd = crate::bsp::embassy_bsp::take_stepper_driver_peripherals!(p);
    let leds = crate::bsp::embassy_bsp::take_status_led_peripherals!(p);
    let (mut universal_led, mut power_led, _comm_led) =
        crate::bsp::embassy_bsp::take_status_indicators!(leds);
    if let Some(ref mut pled) = power_led {
        pled.set_on();
    }

    let mut ticker = Ticker::every(Duration::from_millis(500));
    loop {
        ticker.next().await;
        if let Some(ref mut uled) = universal_led {
            uled.toggle();
        }
    }
}
