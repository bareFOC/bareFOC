//! Per-channel motor abstraction for the hybrid multi-topology runner.
//!
//! Every `[motor_driver <name>]` slot from `barefoc.cfg` is mapped onto one
//! [`MotorChannel`] variant. The concrete STM32 Embassy bring-up bodies live
//! in `barefoc_stm32::runner_macros` so this wrapper stays thin while
//! preserving exact generated code and bench-measured constants.

#[allow(unused_imports)]
pub use barefoc_core::kinematics::MotorChannel;
#[allow(unused_imports)]
pub use barefoc_core::sensors::SharedSpiDevice;

#[cfg(all(has_bldc_3pwm, has_spi_sensors, not(has_dc)))]
macro_rules! assemble_motor_channels {
    ($p:expr, $freq_hz:expr) => {
        barefoc_stm32::stm32_assemble_bldc_3pwm_mt6701!($p, $freq_hz)
    };
}
#[cfg(all(has_bldc_3pwm, has_spi_sensors, not(has_dc)))]
pub(crate) use assemble_motor_channels;

#[cfg(all(has_bldc_6pwm, drv_drv8316, not(has_dc)))]
macro_rules! assemble_motor_channels {
    ($p:expr, $freq_hz:expr) => {
        barefoc_stm32::stm32_assemble_bldc_6pwm_drv8316!($p, $freq_hz)
    };
}
#[cfg(all(has_bldc_6pwm, drv_drv8316, not(has_dc)))]
pub(crate) use assemble_motor_channels;

#[cfg(all(has_dc, has_bldc_3pwm))]
macro_rules! assemble_motor_channels {
    ($p:expr, $freq_hz:expr) => {
        barefoc_stm32::stm32_assemble_hybrid_dc_bldc!($p, $freq_hz)
    };
}
#[cfg(all(has_dc, has_bldc_3pwm))]
pub(crate) use assemble_motor_channels;

/// Borrow-ready channel views over the DC-only motor array.
#[cfg(all(has_dc, not(has_foc)))]
pub fn dc_channel_views<const N: usize>(
    motors: [&mut crate::runners::board::DCMotorType; N],
) -> [MotorChannel<&mut crate::runners::board::DCMotorType, ()>; N] {
    motors.map(MotorChannel::Dc)
}
