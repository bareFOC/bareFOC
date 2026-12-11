//! Sensor factory re-exports and async acquisition helpers.
//!
//! The portable [`barefoc_drivers::universal_sensor`] dispatcher lives in
//! `barefoc-drivers` so library consumers and board runners share one sensor
//! factory; this module keeps the historical `crate::runners::sensor::*`
//! paths working for the firmware binary.
//!
//! Compile-time pruning: `bareFOC/build.rs` emits transport-presence cfgs
//! (`has_i2c_sensors`, `has_spi_sensors`, `has_ssi_sensors`,
//! `has_qei_sensors`) from the board slots' `supported_mask` union for
//! this crate, and the `barefoc-drivers` build script emits the same
//! cfgs for the dispatcher crate from the same `BAREFOC_BOARD` config
//! (custom cfgs do not propagate from a binary crate into its
//! dependencies). `UniversalSensor` variants/builders for transports the
//! PCB does not support are therefore compiled out of the image; the
//! corresponding runtime `SensorType`s fall back to the dummy sensor.

pub use barefoc_drivers::universal_sensor::*;

use barefoc_core::common::time::Clock;
use barefoc_core::traits::sensor::{SensorAsync, SensorBusControl, SensorError};
use embassy_time::{with_timeout, Duration};

/// Default bound for one async sensor sample. A 6-byte burst at 400 kHz is
/// ~0.2 ms, so 500 µs leaves margin while still bounding a wedged bus.
pub const SENSOR_READ_TIMEOUT_US: u64 = 500;

/// Consecutive failures before the bus is actively recovered.
pub const SENSOR_RECOVER_THRESHOLD: u8 = 3;

/// Result of one timeout-guarded async sensor acquisition.
#[derive(Clone, Copy, Debug)]
pub struct AsyncSample {
    /// Last valid angle (held on error; never a discontinuous value).
    pub angle: f32,
    /// `None` on success, otherwise the timeout/bus/invalid cause.
    pub error: Option<SensorError>,
}

/// Acquire one sample from an async sensor, bounded by `timeout_us`.
///
/// On timeout or bus error the last valid angle is held, the consecutive
/// error counter is incremented, and once it reaches
/// [`SENSOR_RECOVER_THRESHOLD`] the caller's `bus` is recovered via
/// [`SensorBusControl::recover_bus`]. This never blocks the executor: the
/// await is aborted by `embassy_time::with_timeout`.
pub async fn read_sensor_async<S, B, C>(
    sensor: &mut S,
    bus: &mut B,
    clock: &C,
    timeout_us: u64,
    consecutive_errors: &mut u8,
) -> AsyncSample
where
    S: SensorAsync<C>,
    B: SensorBusControl,
    C: Clock,
{
    let error =
        match with_timeout(Duration::from_micros(timeout_us), sensor.update_async(clock)).await {
            Ok(Ok(())) => {
                *consecutive_errors = 0;
                None
            }
            Ok(Err(err)) => {
                *consecutive_errors = consecutive_errors.saturating_add(1);
                Some(err)
            }
            Err(_) => {
                *consecutive_errors = consecutive_errors.saturating_add(1);
                Some(SensorError::Timeout)
            }
        };

    if error.is_some() && *consecutive_errors >= SENSOR_RECOVER_THRESHOLD {
        if bus.recover_bus().is_ok() {
            *consecutive_errors = 0;
        }
    }

    AsyncSample {
        angle: sensor.cached_angle(),
        error,
    }
}
