//! Unified hybrid multi-topology supervisor (FOC / hybrid tier).
//!
//! Upstream reference: source/Arduino-FOC/src/BLDCMotor.cpp and
//! source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp.
//!
//! Execution tiers (REQ-3):
//!   * 1 kHz supervisor: command handling, safety, telemetry, and
//!     MotorControl::move_motor for every channel.
//!   * high-rate FOC tier: MotorControl::loop_foc is run at the PWM rate
//!     between supervisor ticks, so BLDC channels update their modulation
//!     much faster than the 1 kHz DC/H-bridge channels.

use embassy_executor::Spawner;
use rtt_target::{rprintln, rtt_init_print};

/// Runs the unified hybrid supervisor.
pub async fn run(_spawner: Spawner) {
    rtt_init_print!();
    rprintln!(
        "{} BareFOC hybrid starting ({} Hz)...",
        crate::bsp::BOARD_NAME,
        crate::bsp::SYSTEM_CLOCK_HZ
    );

    #[cfg(mcu_stm32h503cb)]
    let mut p = {
        let mut config = embassy_stm32::Config::default();
        config.rcc.hsi = Some(embassy_stm32::rcc::HSIPrescaler::Div1);
        config.rcc.sys = embassy_stm32::rcc::Sysclk::Hsi;
        config.rcc.voltage_scale = embassy_stm32::rcc::VoltageScale::Scale3;
        embassy_stm32::init(config)
    };
    #[cfg(mcu_stm32g431cb)]
    let mut p = embassy_stm32::init(embassy_stm32::Config::default());

    crate::bsp::embassy_bsp::apply_initial_pins!(p);

    let pwm_hz = crate::bsp::DRIVER_SLOT_METAS[0].pwm_frequency_hz;
    crate::bsp::embassy_bsp::build_motor_channels!(p, pwm_hz);
}