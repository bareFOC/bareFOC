//! Sensor factory re-exports and thin Embassy timeout wrapper.
//!
//! Both [`UniversalSensor`] and [`UniversalSensorAsync`] (plus [`NoSpiAsync`])
//! now live in `barefoc_drivers::universal_sensor`. This module keeps the
//! historical `crate::runners::sensor::*` paths working for the firmware binary
//! and provides the Embassy-specific `with_timeout` acquisition helper.

pub use barefoc_drivers::universal_sensor::*;

#[cfg(has_sensor_dma)]
use barefoc_core::common::time::Clock;
#[cfg(has_sensor_dma)]
use barefoc_core::traits::sensor::{SensorAsync, SensorBusControl, SensorError};
#[cfg(has_sensor_dma)]
use embassy_time::{with_timeout, Duration};

#[cfg(has_sensor_dma)]
pub use barefoc_core::common::sensor_recovery::{
    sensor_read_timeout_us, SensorErrorTracker, SENSOR_READ_TIMEOUT_US, SENSOR_RECOVER_THRESHOLD,
};

/// Result of one timeout-guarded async sensor acquisition.
#[cfg(has_sensor_dma)]
#[derive(Clone, Copy, Debug)]
pub struct AsyncSample {
    /// Last valid angle (held on error; never a discontinuous value).
    pub angle: f32,
    /// `None` on success, otherwise the timeout/bus/invalid cause.
    pub error: Option<SensorError>,
    /// `true` when `bus.recover_bus()` ran and succeeded during this sample.
    pub recovered: bool,
}

/// Acquire one sample from an async sensor, bounded by `timeout_us`.
#[cfg(has_sensor_dma)]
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
    let mut tracker = SensorErrorTracker::new(SENSOR_RECOVER_THRESHOLD);
    for _ in 0..*consecutive_errors {
        let _ = tracker.record_err();
    }
    let (error, should_recover) =
        match with_timeout(Duration::from_micros(timeout_us), sensor.update_async(clock)).await {
            Ok(Ok(())) => {
                tracker.record_ok();
                (None, false)
            }
            Ok(Err(err)) => (Some(err), tracker.record_err()),
            Err(_) => (Some(SensorError::Timeout), tracker.record_err()),
        };

    let recovered = if should_recover && bus.recover_bus().is_ok() {
        tracker.reset();
        true
    } else {
        false
    };
    *consecutive_errors = tracker.consecutive_errors();

    AsyncSample {
        angle: sensor.cached_angle(),
        error,
        recovered,
    }
}
