//! Runner-agnostic sensor factory and [`UniversalSensor`] wrapper.
//!
//! Decouples motor/actuator runners (`dc`, `bldc_foc_3pwm`, `bldc_foc_6pwm`,
//! `stepper`) from concrete sensor drivers (`Tmag5273Sensor`, `Mt6701`,
//! `DummySensor`) via [`Sensor`] and [`SensorRuntimeConfig`].

#![allow(dead_code)]

use barefoc_core::common::time::Clock;
use barefoc_core::control_table::{ControlTable, SensorType};
use barefoc_core::motor::dc::DummySensor;
use barefoc_core::traits::sensor::{
    Sensor, SensorBase, SensorConfig, SensorConfigError, SensorRuntimeConfig, SensorStatus,
};
use barefoc_drivers::encoders::{As5047p, As5048a, As5600, GenericSsi};
use mt6xxx_rs::{Config as Mt6701Config, Mt6701, SpiMode};
use tmag_rs::barefoc::Tmag5273Sensor;
use tmag_rs::{
    AngleEnable, ConversionAverage, DeviceVariant, GainChannel, I2cReadMode, MagneticChannel,
    MagneticTempCoefficient, OperatingMode, PowerNoiseMode, Range, Tmag5273,
};

/// Zero-sized placeholder error for unused bus types in [`UniversalSensor`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NoBusError;

impl embedded_hal::i2c::Error for NoBusError {
    fn kind(&self) -> embedded_hal::i2c::ErrorKind {
        embedded_hal::i2c::ErrorKind::Other
    }
}

impl embedded_hal::spi::Error for NoBusError {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        embedded_hal::spi::ErrorKind::Other
    }
}

/// Zero-sized placeholder I2C bus for SPI-only runners.
pub struct NoI2c;

impl embedded_hal::i2c::ErrorType for NoI2c {
    type Error = NoBusError;
}

impl embedded_hal::i2c::I2c for NoI2c {
    fn transaction(
        &mut self,
        _address: u8,
        _operations: &mut [embedded_hal::i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        Err(NoBusError)
    }
}

/// Zero-sized placeholder SPI device for I2C-only runners.
pub struct NoSpi;

impl embedded_hal::spi::ErrorType for NoSpi {
    type Error = NoBusError;
}

impl embedded_hal::spi::SpiDevice for NoSpi {
    fn transaction(
        &mut self,
        _operations: &mut [embedded_hal::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        Err(NoBusError)
    }
}

/// Runner-agnostic sensor wrapper implementing [`Sensor`] and [`SensorRuntimeConfig`].
pub enum UniversalSensor<I2C, SPI, C: Clock> {
    /// TI TMAG5273 3D Hall-effect sensor (I2C).
    Tmag(Tmag5273Sensor<I2C>),
    /// MagnTek MT6701 14-bit magnetic encoder (SPI/SSI).
    Mt6701(Mt6701<SPI>),
    /// ams AS5048A 14-bit magnetic encoder (SPI).
    As5048a(As5048a<SPI>),
    /// ams AS5047P 14-bit magnetic encoder (SPI).
    As5047p(As5047p<SPI>),
    /// ams AS5600 12-bit magnetic encoder (I2C).
    As5600(As5600<I2C>),
    /// Generic binary/Gray-code SSI encoder (SPI/SSI).
    GenericSsi(GenericSsi<SPI>),
    /// Fallback dummy sensor when no physical sensor is detected.
    Fallback(DummySensor<C>),
}

impl<I2C, SPI, C: Clock> UniversalSensor<I2C, SPI, C> {
    /// Construct a fallback dummy sensor.
    pub const fn fallback() -> Self {
        Self::Fallback(DummySensor::new())
    }

    /// Return the consecutive read error count (0 for sensors without debounce counters).
    pub fn consecutive_errors(&self) -> u8 {
        match self {
            Self::Tmag(s) => s.consecutive_errors(),
            Self::Mt6701(_)
            | Self::As5048a(_)
            | Self::As5047p(_)
            | Self::As5600(_)
            | Self::GenericSsi(_)
            | Self::Fallback(_) => 0,
        }
    }
}

impl<I2C: embedded_hal::i2c::I2c, SPI, C: Clock> UniversalSensor<I2C, SPI, C> {
    /// Build and initialize a [`Tmag5273Sensor`] from a portable [`SensorConfig`].
    pub fn build_tmag5273(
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
            .build()?;
        Ok(Self::Tmag(Tmag5273Sensor::new(dev)))
    }

    /// Build an [`As5600`] I2C magnetic encoder wrapped in [`UniversalSensor`].
    pub fn build_as5600(i2c: I2C, addr: u8) -> Self {
        let dev = if addr == 0 {
            As5600::new(i2c)
        } else {
            As5600::new_with_address(i2c, addr)
        };
        Self::As5600(dev)
    }

    /// Read live 3D magnetic flux `(x, y, z, ||B||)` in mT if this slot holds a TMAG5273.
    pub fn read_magnetic_xyz(&self) -> Option<[f32; 4]> {
        match self {
            Self::Tmag(s) => s
                .read_magnetic_cached()
                .map(|mag| [mag.x, mag.y, mag.z, mag.magnitude()]),
            _ => None,
        }
    }
}

impl<I2C, SPI: embedded_hal::spi::SpiDevice, C: Clock> UniversalSensor<I2C, SPI, C> {
    /// Build an [`Mt6701`] SPI/SSI encoder wrapped in [`UniversalSensor`].
    pub fn build_mt6701(spi: SPI, spi_mode: SpiMode, max_retries: u8) -> Self {
        Self::Mt6701(Mt6701::with_config(
            spi,
            Mt6701Config {
                spi_mode,
                crc_init: 0,
                max_retries,
            },
        ))
    }

    /// Build an [`As5048a`] SPI encoder wrapped in [`UniversalSensor`].
    pub fn build_as5048a(spi: SPI) -> Self {
        Self::As5048a(As5048a::new(spi))
    }

    /// Build an [`As5047p`] SPI encoder wrapped in [`UniversalSensor`].
    pub fn build_as5047p(spi: SPI) -> Self {
        Self::As5047p(As5047p::new(spi))
    }

    /// Build a [`GenericSsi`] encoder wrapped in [`UniversalSensor`].
    pub fn build_generic_ssi(spi: SPI, resolution_bits: u8) -> Self {
        match GenericSsi::new(spi, resolution_bits) {
            Ok(dev) => Self::GenericSsi(dev),
            Err(_) => Self::fallback(),
        }
    }
}

impl<I2C: embedded_hal::i2c::I2c, SPI: embedded_hal::spi::SpiDevice, C: Clock>
    UniversalSensor<I2C, SPI, C>
{
    /// Instantiate a sensor for `slot` (`0..4`) at runtime from [`ControlTable`]
    /// on the board's compile-time bus peripherals (`i2c` / `spi`), board-agnostically.
    pub fn build_from_control_table(
        slot: usize,
        table: &ControlTable,
        i2c: Option<I2C>,
        spi: Option<SPI>,
    ) -> Self {
        let sensor_type = table.sensor_type(slot);
        let bus_addr = table.sensor_bus_addr(slot);
        let cfg = table.sensor_config();
        match sensor_type {
            SensorType::None
            | SensorType::Virtual
            | SensorType::Qei
            | SensorType::Hall
            | SensorType::SensorlessBemf
            | SensorType::SensorlessOrtega
            | SensorType::SensorlessHfi => {
                Self::fallback()
            }
            SensorType::Tmag5273 => match i2c {
                Some(bus) => {
                    let addr = if bus_addr == 0 { 0x35 } else { bus_addr };
                    Self::build_tmag5273(bus, addr, DeviceVariant::B2, cfg)
                        .unwrap_or_else(|_| Self::fallback())
                }
                None => Self::fallback(),
            },
            SensorType::As5600 | SensorType::As5048b => match i2c {
                Some(bus) => Self::build_as5600(bus, bus_addr),
                None => Self::fallback(),
            },
            SensorType::Mt6701 => match spi {
                Some(dev) => Self::build_mt6701(dev, SpiMode::Mode1, 3),
                None => Self::fallback(),
            },
            SensorType::As5048a => match spi {
                Some(dev) => Self::build_as5048a(dev),
                None => Self::fallback(),
            },
            SensorType::As5047p | SensorType::Ma730 => match spi {
                Some(dev) => Self::build_as5047p(dev),
                None => Self::fallback(),
            },
            SensorType::GenericSsi => match spi {
                Some(dev) => Self::build_generic_ssi(dev, 14),
                None => Self::fallback(),
            },
        }
    }
}

impl<I2C: embedded_hal::i2c::I2c, SPI: embedded_hal::spi::SpiDevice, C: Clock> Sensor<C>
    for UniversalSensor<I2C, SPI, C>
{
    fn base(&self) -> &SensorBase {
        match self {
            Self::Tmag(s) => <Tmag5273Sensor<I2C> as Sensor<C>>::base(s),
            Self::Mt6701(s) => <Mt6701<SPI> as Sensor<C>>::base(s),
            Self::As5048a(s) => <As5048a<SPI> as Sensor<C>>::base(s),
            Self::As5047p(s) => <As5047p<SPI> as Sensor<C>>::base(s),
            Self::As5600(s) => <As5600<I2C> as Sensor<C>>::base(s),
            Self::GenericSsi(s) => <GenericSsi<SPI> as Sensor<C>>::base(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::base(s),
        }
    }

    fn base_mut(&mut self) -> &mut SensorBase {
        match self {
            Self::Tmag(s) => <Tmag5273Sensor<I2C> as Sensor<C>>::base_mut(s),
            Self::Mt6701(s) => <Mt6701<SPI> as Sensor<C>>::base_mut(s),
            Self::As5048a(s) => <As5048a<SPI> as Sensor<C>>::base_mut(s),
            Self::As5047p(s) => <As5047p<SPI> as Sensor<C>>::base_mut(s),
            Self::As5600(s) => <As5600<I2C> as Sensor<C>>::base_mut(s),
            Self::GenericSsi(s) => <GenericSsi<SPI> as Sensor<C>>::base_mut(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::base_mut(s),
        }
    }

    fn get_sensor_angle(&self) -> f32 {
        match self {
            Self::Tmag(s) => <Tmag5273Sensor<I2C> as Sensor<C>>::get_sensor_angle(s),
            Self::Mt6701(s) => <Mt6701<SPI> as Sensor<C>>::get_sensor_angle(s),
            Self::As5048a(s) => <As5048a<SPI> as Sensor<C>>::get_sensor_angle(s),
            Self::As5047p(s) => <As5047p<SPI> as Sensor<C>>::get_sensor_angle(s),
            Self::As5600(s) => <As5600<I2C> as Sensor<C>>::get_sensor_angle(s),
            Self::GenericSsi(s) => <GenericSsi<SPI> as Sensor<C>>::get_sensor_angle(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::get_sensor_angle(s),
        }
    }

    fn status(&self) -> SensorStatus {
        match self {
            Self::Tmag(s) => <Tmag5273Sensor<I2C> as Sensor<C>>::status(s),
            Self::Mt6701(s) => <Mt6701<SPI> as Sensor<C>>::status(s),
            Self::As5048a(s) => <As5048a<SPI> as Sensor<C>>::status(s),
            Self::As5047p(s) => <As5047p<SPI> as Sensor<C>>::status(s),
            Self::As5600(s) => <As5600<I2C> as Sensor<C>>::status(s),
            Self::GenericSsi(s) => <GenericSsi<SPI> as Sensor<C>>::status(s),
            Self::Fallback(s) => <DummySensor<C> as Sensor<C>>::status(s),
        }
    }
}

impl<I2C: embedded_hal::i2c::I2c, SPI: embedded_hal::spi::SpiDevice, C: Clock> SensorRuntimeConfig
    for UniversalSensor<I2C, SPI, C>
{
    fn sensor_config(&self) -> SensorConfig {
        match self {
            Self::Tmag(s) => s.sensor_config(),
            Self::Mt6701(s) => s.sensor_config(),
            Self::As5048a(s) => s.sensor_config(),
            Self::As5047p(s) => s.sensor_config(),
            Self::As5600(s) => s.sensor_config(),
            Self::GenericSsi(s) => s.sensor_config(),
            Self::Fallback(_) => SensorConfig::default(),
        }
    }

    fn apply_sensor_config(&mut self, cfg: SensorConfig) -> Result<(), SensorConfigError> {
        match self {
            Self::Tmag(s) => s.apply_sensor_config(cfg),
            Self::Mt6701(s) => s.apply_sensor_config(cfg),
            Self::As5048a(s) => s.apply_sensor_config(cfg),
            Self::As5047p(s) => s.apply_sensor_config(cfg),
            Self::As5600(s) => s.apply_sensor_config(cfg),
            Self::GenericSsi(s) => s.apply_sensor_config(cfg),
            Self::Fallback(_) => Err(SensorConfigError::Unsupported),
        }
    }
}
