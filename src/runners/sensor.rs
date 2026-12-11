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

// ---------------------------------------------------------------------------
// Async universal sensor (DMA boards only)
// ---------------------------------------------------------------------------

#[cfg(has_sensor_dma)]
use barefoc_core::control_table::{ControlTable, SensorType};
#[cfg(has_sensor_dma)]
use barefoc_core::motor::dc::DummySensor;
#[cfg(has_sensor_dma)]
use barefoc_core::traits::sensor::{
    Sensor, SensorBase, SensorConfig, SensorConfigError, SensorRuntimeConfig, SensorStatus,
};
#[cfg(has_sensor_dma)]
use tmag_rs::{
    AngleEnable, ConversionAverage, DeviceVariant, GainChannel, I2cReadMode, MagneticChannel,
    MagneticTempCoefficient, OperatingMode, PowerNoiseMode, Range, Tmag5273,
};

/// Zero-sized SPI placeholder for the async universal sensor on I2C-only
/// boards (the foreign `NoSpi` cannot gain an async impl outside its crate).
#[cfg(has_sensor_dma)]
pub struct NoSpiAsync;

#[cfg(has_sensor_dma)]
impl embedded_hal::spi::ErrorType for NoSpiAsync {
    type Error = barefoc_drivers::universal_sensor::NoBusError;
}

#[cfg(has_sensor_dma)]
impl embedded_hal_async::spi::SpiDevice<u8> for NoSpiAsync {
    async fn transaction(
        &mut self,
        _operations: &mut [embedded_hal::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        Err(barefoc_drivers::universal_sensor::NoBusError)
    }
}

/// Async-capable counterpart of [`UniversalSensor`] for DMA sensor buses.
///
/// Only the drivers with an async path are represented; other `SensorType`s
/// fall back to the dummy sensor.
#[cfg(has_sensor_dma)]
pub enum UniversalSensorAsync<I2C, SPI, C: Clock> {
    /// TI TMAG5273 3D Hall-effect sensor (async I2C).
    Tmag(tmag_rs::barefoc::Tmag5273SensorAsync<I2C>),
    /// MagnTek MT6701 14-bit magnetic encoder (async SPI/SSI).
    Mt6701(mt6xxx_rs::Mt6701SensorAsync<SPI>),
    /// Fallback dummy sensor when no async-capable sensor is detected.
    Fallback(DummySensor<C>),
}

#[cfg(has_sensor_dma)]
impl<I2C, SPI, C: Clock> UniversalSensorAsync<I2C, SPI, C> {
    /// Construct a fallback dummy sensor.
    pub const fn fallback() -> Self {
        Self::Fallback(DummySensor::new())
    }
}

#[cfg(has_sensor_dma)]
impl<I2C: embedded_hal_async::i2c::I2c, SPI: embedded_hal_async::spi::SpiDevice<u8>, C: Clock>
    UniversalSensorAsync<I2C, SPI, C>
{
    /// Await the device configuration and construct one sensor for `slot`.
    pub async fn build_from_control_table_async(
        slot: usize,
        table: &ControlTable,
        i2c: Option<I2C>,
        spi: Option<SPI>,
    ) -> Self {
        let sensor_type = table.sensor_type(slot);
        let bus_addr = table.sensor_bus_addr(slot);
        let cfg = table.sensor_config();
        match sensor_type {
            SensorType::Tmag5273 => match i2c {
                Some(bus) => {
                    let addr = if bus_addr == 0 { 0x35 } else { bus_addr };
                    Self::build_tmag5273_async(bus, addr, DeviceVariant::B2, cfg)
                        .await
                        .unwrap_or_else(|_| Self::fallback())
                }
                None => Self::fallback(),
            },
            SensorType::Mt6701 => match spi {
                Some(dev) => Self::Mt6701(mt6xxx_rs::Mt6701SensorAsync::new(
                    mt6xxx_rs::Mt6701Async::new(dev),
                )),
                None => Self::fallback(),
            },
            _ => Self::fallback(),
        }
    }

    /// Build and configure a TMAG5273 over the async bus (awaits the writes).
    pub async fn build_tmag5273_async(
        i2c: I2C,
        addr: u8,
        variant: DeviceVariant,
        cfg: SensorConfig,
    ) -> Result<Self, tmag_rs::Error<I2C::Error>> {
        let range = if cfg.range == 0 {
            Range::Low
        } else {
            Range::High
        };
        let avg = ConversionAverage::try_from(cfg.averaging).unwrap_or(ConversionAverage::Avg1x);
        let power_noise = if cfg.power_mode == 1 {
            PowerNoiseMode::LowPower
        } else {
            PowerNoiseMode::LowNoise
        };
        let tempco =
            MagneticTempCoefficient::try_from(cfg.tempco).unwrap_or(MagneticTempCoefficient::None);
        let read_mode = I2cReadMode::try_from(cfg.read_mode).unwrap_or(I2cReadMode::Standard);
        let gain_channel = GainChannel::try_from(cfg.gain_channel).unwrap_or(GainChannel::None);

        let dev = Tmag5273::builder(i2c, addr)
            .variant(variant)
            .operating_mode(OperatingMode::ContinuousMeasure)
            .channels(MagneticChannel::XYZ)
            .angle_enabled(AngleEnable::XY)
            .xy_range(range)
            .z_range(range)
            .averaging(avg)
            .power_noise(power_noise)
            .glitch_filter(cfg.glitch_filter)
            .crc_enabled(cfg.crc_enabled)
            .mag_tempco(tempco)
            .read_mode(read_mode)
            .gain_channel(gain_channel)
            .mag_gain_config(cfg.gain)
            .mag_offset_1(cfg.offset_1)
            .mag_offset_2(cfg.offset_2)
            .build_async()
            .await?;
        Ok(Self::Tmag(tmag_rs::barefoc::Tmag5273SensorAsync::new(dev)))
    }

    /// Consecutive read errors (0 for sensors without a debounce counter).
    pub fn consecutive_errors(&self) -> u8 {
        match self {
            Self::Tmag(s) => s.consecutive_errors(),
            _ => 0,
        }
    }

    /// Recover a wedged sensor. Async configuration writes cannot run from
    /// this sync method, so only the bus-level recovery in the runner applies.
    pub fn recover(&self) -> bool {
        false
    }

    /// Cached 3D magnetic flux `(x, y, z, ||B||)` for a TMAG5273 slot.
    pub fn read_magnetic_xyz(&self) -> Option<[f32; 4]> {
        match self {
            Self::Tmag(s) => {
                let mag = s.last_magnetic();
                Some([mag.x, mag.y, mag.z, mag.magnitude()])
            }
            _ => None,
        }
    }
}

#[cfg(has_sensor_dma)]
impl<I2C: embedded_hal_async::i2c::I2c, SPI: embedded_hal_async::spi::SpiDevice<u8>, C: Clock>
    Sensor<C> for UniversalSensorAsync<I2C, SPI, C>
{
    fn base(&self) -> &SensorBase {
        match self {
            Self::Tmag(s) => <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as Sensor<C>>::base(s),
            Self::Mt6701(s) => <mt6xxx_rs::Mt6701SensorAsync<SPI> as Sensor<C>>::base(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::base(s),
        }
    }

    fn base_mut(&mut self) -> &mut SensorBase {
        match self {
            Self::Tmag(s) => <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as Sensor<C>>::base_mut(s),
            Self::Mt6701(s) => <mt6xxx_rs::Mt6701SensorAsync<SPI> as Sensor<C>>::base_mut(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::base_mut(s),
        }
    }

    fn get_sensor_angle(&self) -> f32 {
        match self {
            Self::Tmag(s) => {
                <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as Sensor<C>>::get_sensor_angle(s)
            }
            Self::Mt6701(s) => {
                <mt6xxx_rs::Mt6701SensorAsync<SPI> as Sensor<C>>::get_sensor_angle(s)
            }
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::get_sensor_angle(s),
        }
    }

    fn status(&self) -> SensorStatus {
        match self {
            Self::Tmag(s) => <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as Sensor<C>>::status(s),
            Self::Mt6701(s) => <mt6xxx_rs::Mt6701SensorAsync<SPI> as Sensor<C>>::status(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::status(s),
        }
    }
}

#[cfg(has_sensor_dma)]
impl<I2C: embedded_hal_async::i2c::I2c, SPI: embedded_hal_async::spi::SpiDevice<u8>, C: Clock>
    SensorAsync<C> for UniversalSensorAsync<I2C, SPI, C>
{
    async fn update_async(&mut self, clock: &C) -> Result<(), SensorError> {
        match self {
            Self::Tmag(s) => {
                <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as SensorAsync<C>>::update_async(s, clock)
                    .await
            }
            Self::Mt6701(s) => {
                <mt6xxx_rs::Mt6701SensorAsync<SPI> as SensorAsync<C>>::update_async(s, clock).await
            }
            Self::Fallback(_) => Ok(()),
        }
    }

    fn cached_angle(&self) -> f32 {
        match self {
            Self::Tmag(s) => {
                <tmag_rs::barefoc::Tmag5273SensorAsync<I2C> as SensorAsync<C>>::cached_angle(s)
            }
            Self::Mt6701(s) => {
                <mt6xxx_rs::Mt6701SensorAsync<SPI> as SensorAsync<C>>::cached_angle(s)
            }
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::get_sensor_angle(s),
        }
    }
}

#[cfg(has_sensor_dma)]
impl<I2C: embedded_hal_async::i2c::I2c, SPI: embedded_hal_async::spi::SpiDevice<u8>, C: Clock>
    SensorRuntimeConfig for UniversalSensorAsync<I2C, SPI, C>
{
    fn sensor_config(&self) -> SensorConfig {
        match self {
            Self::Tmag(s) => {
                let cfg = s.driver().config();
                SensorConfig {
                    range: cfg.xy_range as u8,
                    averaging: cfg.averaging as u8,
                    power_mode: match cfg.power_noise {
                        PowerNoiseMode::LowNoise => 0,
                        PowerNoiseMode::LowPower => 1,
                    },
                    crc_enabled: cfg.crc_enabled,
                    glitch_filter: cfg.glitch_filter,
                    tempco: cfg.mag_tempco as u8,
                    read_mode: cfg.read_mode as u8,
                    gain_channel: cfg.gain_channel as u8,
                    gain: cfg.mag_gain_config,
                    offset_1: cfg.mag_offset_1,
                    offset_2: cfg.mag_offset_2,
                }
            }
            _ => SensorConfig::default(),
        }
    }

    fn apply_sensor_config(&mut self, _cfg: SensorConfig) -> Result<(), SensorConfigError> {
        // Configuration writes are async; they are applied by the runner's
        // async path, not from this synchronous trait method.
        Err(SensorConfigError::Unsupported)
    }
}
