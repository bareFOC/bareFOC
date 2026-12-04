//! Per-channel motor abstraction for the hybrid multi-topology runner.
//!
//! Every [motor_driver <name>] slot from barefoc.toml is mapped onto one
//! MotorChannel variant. The variant set is selected additively by the
//! #[cfg(has_dc)] / #[cfg(has_bldc_3pwm)] / #[cfg(has_bldc_6pwm)]
//! / #[cfg(has_stepper)] capability flags emitted by barefoc-build
//! (see bare-bsp/src/codegen.rs, emit_per_slot_bindings).
//!
//! Upstream reference: source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp
//! and source/Arduino-FOC/src/BLDCMotor.cpp.

use core::cell::RefCell;

use barefoc_core::common::time::Clock;
use barefoc_core::kinematics::MotorControl;
use embedded_hal::digital::OutputPin;
use embedded_hal::spi::{Operation, SpiBus, SpiDevice};

use crate::hal::EmbassyClock;

/// Shared SPI bus adapter: asserts one CS, runs the transaction, releases it.
///
/// Port of the shared-SPI arbitration used by the SimpleFOC drivers'
/// SPIWrapper (see source/Arduino-FOC-drivers/src/encoders/SPIWrapper.cpp).
pub struct SharedSpiDevice<'a, BUS, CS> {
    bus: &'a RefCell<BUS>,
    cs: CS,
}

impl<'a, BUS: SpiBus, CS: OutputPin> SharedSpiDevice<'a, BUS, CS> {
    /// Creates a shared device handle for one chip-select line.
    pub fn new(bus: &'a RefCell<BUS>, mut cs: CS) -> Self {
        let _ = cs.set_high();
        Self { bus, cs }
    }
}

impl<BUS: SpiBus, CS: OutputPin> embedded_hal::spi::ErrorType for SharedSpiDevice<'_, BUS, CS> {
    type Error = BUS::Error;
}

impl<BUS: SpiBus, CS: OutputPin> SpiDevice for SharedSpiDevice<'_, BUS, CS> {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
        let mut bus = self.bus.borrow_mut();
        let _ = self.cs.set_low();
        let result = (|| {
            for op in operations {
                match op {
                    Operation::Read(buf) => bus.read(buf)?,
                    Operation::Write(buf) => bus.write(buf)?,
                    Operation::Transfer(r, w) => bus.transfer(r, w)?,
                    Operation::TransferInPlace(buf) => bus.transfer_in_place(buf)?,
                    Operation::DelayNs(_) => {}
                }
            }
            Ok(())
        })();
        let _ = self.cs.set_high();
        result
    }
}

/// One motor channel backed by a concrete topology driver.
///
/// D is the DC motor type (() when the board has no DC slot) and F the
/// FOC motor type (() when the board has no BLDC/stepper slot).
pub enum MotorChannel<D = (), F = ()> {
    /// DC / H-bridge channel (1 kHz supervisor tier).
    Dc(D),
    /// BLDC 3-PWM / 6-PWM (or stepper) channel (high-rate FOC tier).
    Foc(F),
}

impl<C: Clock, D: MotorControl<C>, F: MotorControl<C>> MotorControl<C> for MotorChannel<D, F> {
    fn shaft_angle(&self) -> f32 {
        match self {
            Self::Dc(m) => m.shaft_angle(),
            Self::Foc(m) => m.shaft_angle(),
        }
    }

    fn shaft_velocity(&mut self) -> f32 {
        match self {
            Self::Dc(m) => m.shaft_velocity(),
            Self::Foc(m) => m.shaft_velocity(),
        }
    }

    fn velocity_limit(&self) -> f32 {
        match self {
            Self::Dc(m) => m.velocity_limit(),
            Self::Foc(m) => m.velocity_limit(),
        }
    }

    fn move_motor(&mut self, target: f32, clock: &C) {
        match self {
            Self::Dc(m) => m.move_motor(target, clock),
            Self::Foc(m) => m.move_motor(target, clock),
        }
    }

    fn loop_foc(&mut self, clock: &C) {
        match self {
            Self::Dc(m) => m.loop_foc(clock),
            Self::Foc(m) => m.loop_foc(clock),
        }
    }
}

/// No-op channel used for the unused half of a single-topology MotorChannel.
impl MotorControl<EmbassyClock> for () {
    fn shaft_angle(&self) -> f32 {
        0.0
    }

    fn shaft_velocity(&mut self) -> f32 {
        0.0
    }

    fn velocity_limit(&self) -> f32 {
        0.0
    }

    fn move_motor(&mut self, _target: f32, _clock: &EmbassyClock) {}

    fn loop_foc(&mut self, _clock: &EmbassyClock) {}
}

/// DC channel adapter: exposes the core DC motor through MotorControl.
#[cfg(all(has_foc, has_dc, mcu_stm32h503cb))]
pub struct DcChannel(pub crate::runners::board::DCMotorType);

#[cfg(all(has_foc, has_dc, mcu_stm32h503cb))]
impl MotorControl<EmbassyClock> for DcChannel {
    fn shaft_angle(&self) -> f32 {
        self.0.shaft_angle()
    }

    fn shaft_velocity(&mut self) -> f32 {
        self.0.shaft_velocity()
    }

    fn velocity_limit(&self) -> f32 {
        self.0.velocity_limit
    }

    fn move_motor(&mut self, target: f32, _clock: &EmbassyClock) {
        let sign = if self.0.voltage.q < -0.01 {
            -1.0
        } else if self.0.voltage.q > 0.01 {
            1.0
        } else if target < 0.0 {
            -1.0
        } else {
            1.0
        };
        if let Some(cs) = self.0.current_sense_mut() {
            cs.set_sign(sign);
        }
        self.0.move_motor(target);
    }

    fn loop_foc(&mut self, _clock: &EmbassyClock) {}
}

/// BLDC 3-PWM constructor with the MT6701 encoder on a shared SPI bus.
///
/// Upstream reference: source/Arduino-FOC/src/BLDCMotor.cpp plus the
/// DRV8311 gate-driver bring-up in
/// source/Arduino-FOC-drivers/src/drivers/drv8311/.
#[cfg(all(has_bldc_3pwm, has_spi_sensors, not(has_dc)))]
macro_rules! assemble_motor_channels {
    ($p:expr, $freq_hz:expr) => {{
        async fn __barefoc_run(mut p: embassy_stm32::Peripherals, freq_hz: u32) {
            use barefoc_core::motor::base::FOCMotor as _;
            use barefoc_core::motor::bldc::BLDCMotor;
            use barefoc_core::motor::enums::{
                FOCModulationType, MotionControlType, TorqueControlType,
            };
            use barefoc_core::traits::driver::{BLDCDriver as _, FOCDriver as _};
            use core::cell::RefCell;
            use drv83xx_rs::{Drv8311CsaGain, Drv8311HDriver3PWM};
            use embassy_stm32::gpio::{Level, Output, OutputType, Speed};
            use embassy_stm32::spi::{Config as SpiConfig, Spi, MODE_1};
            use embassy_stm32::timer::low_level::CountingMode;
            use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
            use embassy_time::{Duration, Ticker};
            use mt6xxx_rs::SpiMode;
            use rtt_target::rprintln;

            let board = $crate::bsp::embassy_bsp::take_board_peripherals!(p);
            let shared_cs = $crate::bsp::embassy_bsp::init_shared_spi_cs_inactive_high!(p);
            let slot = board.slots.0;
            let sens = board.spi_sensor_buses.0;

            let mut spi_cfg = SpiConfig::default();
            spi_cfg.frequency = embassy_stm32::time::mhz(8);
            spi_cfg.mode = MODE_1;
            let spi = Spi::new_blocking_rxonly(sens.bus, sens.sck, sens.miso, spi_cfg);
            let spi_bus = RefCell::new(spi);
            let encoder = $crate::runners::sensor::UniversalSensor::<
                $crate::runners::sensor::NoI2c,
                _,
                $crate::hal::EmbassyClock,
            >::build_mt6701(
                $crate::runners::motor_channel::SharedSpiDevice::new(&spi_bus, shared_cs.motor),
                SpiMode::Mode1,
                3,
            );

            let ch1 = PwmPin::new(slot.inh_c, OutputType::PushPull);
            let ch2 = PwmPin::new(slot.inh_b, OutputType::PushPull);
            let ch3 = PwmPin::new(slot.inh_a, OutputType::PushPull);
            let pwm = SimplePwm::new(
                slot.timer,
                Some(ch1),
                Some(ch2),
                Some(ch3),
                None,
                embassy_stm32::time::hz(freq_hz),
                CountingMode::CenterAlignedBothInterrupts,
            );
            let mut channels = pwm.split();
            channels.ch1.enable();
            channels.ch2.enable();
            channels.ch3.enable();

            let en_a = Output::new(slot.en_a, Level::Low, Speed::High);
            let en_b = Output::new(slot.en_b, Level::Low, Speed::High);
            let en_c = Output::new(slot.en_c, Level::Low, Speed::High);
            let drv_sleep = Output::new(slot.sleep, Level::High, Speed::Low);
            let bldc_pwm = barefoc_core::drivers::bldc_3pwm::BLDCDriver3PWM::new(
                channels.ch3,
                channels.ch2,
                channels.ch1,
                Some(en_a),
                Some(en_b),
                Some(en_c),
            );
            let mut driver = Drv8311HDriver3PWM::new(bldc_pwm)
                .with_sleep_pin(drv_sleep)
                .with_csa_gain(Drv8311CsaGain::Gain0V25);
            driver.params_mut().voltage_power_supply = 5.0;
            driver.params_mut().voltage_limit = 1.5;
            let _ = driver.init();
            driver.disable();

            let clock = &$crate::hal::CLOCK;
            let mut motor: BLDCMotor<
                '_,
                _,
                _,
                barefoc_core::current_sense::generic::GenericCurrentSense<
                    fn() -> barefoc_core::math::PhaseCurrent,
                    $crate::hal::EmbassyClock,
                >,
                $crate::hal::EmbassyClock,
            > = BLDCMotor::new(
                $crate::bsp::POLE_PAIRS as i32,
                0.5,
                100.0,
                0.0,
                0.0,
                clock,
            );
            motor.link_driver(driver);
            motor.link_sensor(encoder);
            motor.config.foc_modulation = FOCModulationType::SpaceVectorPWM;
            motor.config.torque_controller = TorqueControlType::voltage;
            motor.config.controller = MotionControlType::velocity;
            motor.config.voltage_limit = 1.5;
            motor.config.voltage_sensor_align = 2.0;
            motor.config.PID_velocity.set_p(0.25);
            motor.config.PID_velocity.set_i(3.5);
            motor.config.PID_velocity.set_d(0.001);
            motor.config.PID_velocity.set_output_ramp(100.0);
            motor.config.LPF_velocity.set_tf(0.015);
            let _ = motor.init();
            let _ = motor.init_foc(clock);

            let mut ticker = Ticker::every(Duration::from_millis(1));
            let mut loop_count: u32 = 0;
            loop {
                ticker.next().await;
                loop_count = loop_count.wrapping_add(1);
                let target = motor.shaft_angle();
                motor.move_motor(target, clock);
                motor.loop_foc(clock);
                if loop_count % 1000 == 0 {
                    rprintln!(
                        "ang={} vel={}",
                        (motor.shaft_angle() * 1000.0) as i32,
                        (motor.shaft_velocity() * 1000.0) as i32
                    );
                }
            }
        }
        __barefoc_run($p, $freq_hz).await
    }};
}

#[cfg(all(has_bldc_3pwm, has_spi_sensors, not(has_dc)))]
pub(crate) use assemble_motor_channels;

/// BLDC 6-PWM constructor (DRV8316 + MT6701 on the gate-driver SPI bus).
///
/// Upstream reference: source/Arduino-FOC/src/BLDCMotor.cpp plus the
/// DRV8316 bring-up in source/Arduino-FOC-drivers/src/drivers/drv8316/.
#[cfg(all(has_bldc_6pwm, drv_drv8316, not(has_dc)))]
macro_rules! assemble_motor_channels {
    ($p:expr, $freq_hz:expr) => {{
        async fn __barefoc_run(mut p: embassy_stm32::Peripherals, freq_hz: u32) {
            use barefoc_core::motor::base::FOCMotor as _;
            use barefoc_core::motor::bldc::BLDCMotor;
            use barefoc_core::motor::enums::{
                FOCModulationType, MotionControlType, TorqueControlType,
            };
            use barefoc_core::traits::driver::{BLDCDriver as _, FOCDriver as _};
            use drv83xx_rs::{
                Drv8316CsaGain, Drv8316Driver6PWM, Drv8316PwmMode, Drv8316S, Drv8316SlewRate,
            };
            use embassy_stm32::gpio::{Level, Output, Speed};
            use embassy_stm32::spi::{Config as SpiConfig, Spi, MODE_1};
            use embassy_stm32::time::Hertz;
            use embassy_time::{Duration, Ticker};
            use mt6xxx_rs::SpiMode;
            use rtt_target::rprintln;

            let board = $crate::bsp::embassy_bsp::take_board_peripherals!(p);
            let slot = board.slots.0;
            let sens = board.spi_sensor_buses.0;

            let clock = &$crate::hal::CLOCK;
            let foc_cfg = barefoc_stm32::stm32g4::FocConfig::new()
                .pwm_frequency(freq_hz)
                .dead_time_ns(500)
                .voltage_power_supply(12.0)
                .voltage_limit(6.0);

            let mut spi_cfg = SpiConfig::default();
            spi_cfg.frequency = Hertz(1_000_000);
            spi_cfg.mode = MODE_1;
            let spi3 = Spi::new_blocking(
                slot.spi_bus,
                slot.spi_sck,
                slot.spi_mosi,
                slot.spi_miso,
                spi_cfg,
            );
            let drv_cs = Output::new(slot.cs, Level::High, Speed::High);
            let drv_spi_dev = $crate::hal::ExclusiveSpiDevice::new(spi3, drv_cs);
            let drv8316 = Drv8316S::new(drv_spi_dev)
                .with_pwm_mode(Drv8316PwmMode::Pwm6)
                .with_csa_gain(Drv8316CsaGain::Gain0V15)
                .with_slew_rate(Drv8316SlewRate::Slew150Vus);
            let pwm_driver = foc_cfg.build_6pwm_driver(
                slot.timer,
                slot.inh_c,
                slot.inl_c,
                slot.inh_b,
                slot.inl_b,
                slot.inh_a,
                slot.inl_a,
            );
            let driver = Drv8316Driver6PWM::new(drv8316, pwm_driver);

            let mut enc_cfg = SpiConfig::default();
            enc_cfg.frequency = Hertz(8_000_000);
            enc_cfg.mode = MODE_1;
            let spi1 = Spi::new_blocking(sens.bus, sens.sck, sens.mosi, sens.miso, enc_cfg);
            let enc_cs = Output::new(sens.cs, Level::High, Speed::High);
            let enc_spi_dev = $crate::hal::ExclusiveSpiDevice::new(spi1, enc_cs);
            let encoder = $crate::runners::sensor::UniversalSensor::<
                $crate::runners::sensor::NoI2c,
                _,
                $crate::hal::EmbassyClock,
            >::build_mt6701(enc_spi_dev, SpiMode::Mode1, 3);

            let mut motor: BLDCMotor<
                '_,
                _,
                _,
                barefoc_core::current_sense::generic::GenericCurrentSense<
                    fn() -> barefoc_core::math::PhaseCurrent,
                    $crate::hal::EmbassyClock,
                >,
                $crate::hal::EmbassyClock,
            > = BLDCMotor::new(
                $crate::bsp::POLE_PAIRS as i32,
                0.5,
                100.0,
                0.0,
                0.0,
                clock,
            );
            motor.link_driver(driver);
            motor.link_sensor(encoder);
            motor.config.foc_modulation = FOCModulationType::SpaceVectorPWM;
            motor.config.torque_controller = TorqueControlType::voltage;
            motor.config.controller = MotionControlType::velocity;
            motor.config.voltage_limit = 6.0;
            motor.config.voltage_sensor_align = 2.0;
            motor.config.PID_velocity.set_p(0.25);
            motor.config.PID_velocity.set_i(3.5);
            motor.config.PID_velocity.set_d(0.001);
            motor.config.PID_velocity.set_output_ramp(100.0);
            motor.config.LPF_velocity.set_tf(0.015);
            let _ = motor.init();
            let _ = motor.init_foc(clock);

            let mut ticker = Ticker::every(Duration::from_millis(1));
            let mut loop_count: u32 = 0;
            loop {
                ticker.next().await;
                loop_count = loop_count.wrapping_add(1);
                let target = motor.shaft_angle();
                motor.move_motor(target, clock);
                motor.loop_foc(clock);
                if loop_count % 1000 == 0 {
                    rprintln!(
                        "ang={} vel={}",
                        (motor.shaft_angle() * 1000.0) as i32,
                        (motor.shaft_velocity() * 1000.0) as i32
                    );
                }
            }
        }
        __barefoc_run($p, $freq_hz).await
    }};
}

#[cfg(all(has_bldc_6pwm, drv_drv8316, not(has_dc)))]
pub(crate) use assemble_motor_channels;
/// Hybrid DC + BLDC-3PWM constructor: one H-bridge DC channel at the 1 kHz
/// supervisor tier and one 3-PWM BLDC channel at the high-rate FOC tier.
///
/// Upstream reference: source/Arduino-FOC/src/BLDCMotor.cpp,
/// source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp and
/// source/Arduino-FOC-drivers/src/drivers/drv8311/.
#[cfg(all(has_dc, has_bldc_3pwm))]
macro_rules! assemble_motor_channels {
    ($p:expr, $freq_hz:expr) => {{
        async fn __barefoc_run(mut p: embassy_stm32::Peripherals, freq_hz: u32) {
            use barefoc_core::motor::base::FOCMotor as _;
            use barefoc_core::motor::bldc::BLDCMotor;
            use barefoc_core::motor::dc::{DCMotor, DummyCurrentSense};
            use barefoc_core::motor::enums::{
                FOCModulationType, MotionControlType, TorqueControlType,
            };
            use barefoc_core::traits::driver::{BLDCDriver as _, DCDriver as _, FOCDriver as _};
            use barefoc_core::traits::sensor::Sensor as _;
            use core::cell::RefCell;
            use drv83xx_rs::{Drv8311CsaGain, Drv8311HDriver3PWM};
            use embassy_stm32::gpio::{Level, Output, OutputType, Speed};
            use embassy_stm32::i2c::{Config as I2cConfig, I2c, Master};
            use embassy_stm32::mode::Blocking;
            use embassy_stm32::time::Hertz;
            use embassy_stm32::timer::low_level::CountingMode;
            use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
            use embassy_time::{Duration, Ticker};
            use rtt_target::rprintln;

            // High-rate FOC sub-steps per 1 kHz supervisor tick (REQ-3).
            const FOC_SUBSTEPS: u32 = 2;

            let board = $crate::bsp::embassy_bsp::take_board_peripherals!(p);
            let shared = board.shared;
            let dc_slot = board.slots.0;
            let bldc_slot = board.slots.1;
            let sbus = board.i2c_sensor_buses.0;
            let clock = &$crate::hal::CLOCK;

            // DC / H-bridge channel (1 kHz tier).
            let pwm_a = SimplePwm::new(
                dc_slot.tim0,
                Some(PwmPin::new(dc_slot.ch0_in1, OutputType::PushPull)),
                None,
                None,
                None,
                embassy_stm32::time::hz(freq_hz),
                CountingMode::EdgeAlignedUp,
            );
            let mut chs_a = pwm_a.split();
            chs_a.ch1.enable();
            let pwm_b = SimplePwm::new(
                dc_slot.tim1,
                Some(PwmPin::new(dc_slot.ch0_in2, OutputType::PushPull)),
                None,
                None,
                None,
                embassy_stm32::time::hz(freq_hz),
                CountingMode::EdgeAlignedUp,
            );
            let mut chs_b = pwm_b.split();
            chs_b.ch1.enable();
            let mut dc_driver = barefoc_core::drivers::dc_2pwm::DCDriver2PWM::without_enable(
                chs_a.ch1,
                chs_b.ch1,
            );
            dc_driver.params_mut().voltage_power_supply = 12.0;
            dc_driver.params_mut().voltage_limit = 6.0;
            dc_driver.params_mut().pwm_frequency = freq_hz;
            let _ = dc_driver.init();
            let mut i2c_cfg = I2cConfig::default();
            i2c_cfg.frequency = Hertz(400_000);
            let i2c = I2c::new_blocking(sbus.bus, sbus.scl, sbus.sda, i2c_cfg);
            static mut SENSOR_I2C_BUS: core::mem::MaybeUninit<
                RefCell<I2c<'static, Blocking, Master>>,
            > = core::mem::MaybeUninit::uninit();
            // SAFETY: the static is written exactly once, before any shared
            // device borrows it, and lives for the program duration.
            let shared_i2c: &'static RefCell<I2c<'static, Blocking, Master>> =
                unsafe {
                    let ptr = (*core::ptr::addr_of_mut!(SENSOR_I2C_BUS)).as_mut_ptr();
                    ptr.write(RefCell::new(i2c));
                    &*ptr
                };
            let table = barefoc_core::ControlTable::new();
            let dc_sensor = $crate::runners::sensor::UniversalSensor::<
                $crate::hal::SharedI2cDevice<'static, I2c<'static, Blocking, Master>>,
                $crate::runners::sensor::NoSpi,
                $crate::hal::EmbassyClock,
            >::build_from_control_table(
                0,
                &table,
                Some($crate::hal::SharedI2cDevice::new(shared_i2c)),
                None,
            );
            let mut dc: DCMotor<
                'static,
                _,
                _,
                DummyCurrentSense,
                $crate::hal::EmbassyClock,
            > = DCMotor::new(clock);
            dc.link_driver(dc_driver);
            dc.link_sensor(dc_sensor);
            dc.link_current_sense(DummyCurrentSense::new());
            dc.voltage_limit = 6.0;
            dc.controller = MotionControlType::velocity;
            dc.torque_controller = TorqueControlType::voltage;
            let _ = dc.init();
            dc.disable();

            // BLDC 3-PWM channel (high-rate FOC tier). The third phase sits on
            // timer channel 4 for this board, so it is passed in ch4 position.
            let ch1 = PwmPin::new(bldc_slot.inh_a, OutputType::PushPull);
            let ch2 = PwmPin::new(bldc_slot.inh_b, OutputType::PushPull);
            let ch3 = PwmPin::new(bldc_slot.inh_c, OutputType::PushPull);
            let pwm = SimplePwm::new(
                bldc_slot.timer,
                Some(ch1),
                Some(ch2),
                Some(ch3),
                None,
                embassy_stm32::time::hz(freq_hz),
                CountingMode::CenterAlignedBothInterrupts,
            );
            let mut channels = pwm.split();
            channels.ch1.enable();
            channels.ch2.enable();
            channels.ch3.enable();
            let mut drv_sleep = Output::new(shared.sleep_0, Level::High, Speed::Low);
            let _ = drv_sleep.set_high();
            let bldc_pwm = barefoc_core::drivers::bldc_3pwm::BLDCDriver3PWM::new(
                channels.ch1,
                channels.ch2,
                channels.ch3,
                Some(barefoc_core::traits::driver::NoPin),
                Some(barefoc_core::traits::driver::NoPin),
                Some(barefoc_core::traits::driver::NoPin),
            );
            let mut driver =
                Drv8311HDriver3PWM::new(bldc_pwm).with_csa_gain(Drv8311CsaGain::Gain0V25);
            driver.params_mut().voltage_power_supply = 5.0;
            driver.params_mut().voltage_limit = 1.5;
            let _ = driver.init();
            driver.disable();

            let encoder = $crate::runners::sensor::UniversalSensor::<
                $crate::runners::sensor::NoI2c,
                $crate::runners::sensor::NoSpi,
                $crate::hal::EmbassyClock,
            >::fallback();
            let mut bldc: BLDCMotor<
                '_,
                _,
                _,
                barefoc_core::current_sense::generic::GenericCurrentSense<
                    fn() -> barefoc_core::math::PhaseCurrent,
                    $crate::hal::EmbassyClock,
                >,
                $crate::hal::EmbassyClock,
            > = BLDCMotor::new(
                $crate::bsp::POLE_PAIRS as i32,
                0.5,
                100.0,
                0.0,
                0.0,
                clock,
            );
            bldc.link_driver(driver);
            bldc.link_sensor(encoder);
            bldc.config.foc_modulation = FOCModulationType::SpaceVectorPWM;
            bldc.config.torque_controller = TorqueControlType::voltage;
            bldc.config.controller = MotionControlType::velocity;
            bldc.config.voltage_limit = 1.5;
            bldc.config.voltage_sensor_align = 2.0;
            bldc.config.PID_velocity.set_p(0.25);
            bldc.config.PID_velocity.set_i(3.5);
            bldc.config.PID_velocity.set_d(0.001);
            bldc.config.PID_velocity.set_output_ramp(100.0);
            bldc.config.LPF_velocity.set_tf(0.015);
            let _ = bldc.init();
            let _ = bldc.init_foc(clock);

            let mut ticker = Ticker::every(Duration::from_millis(1));
            let mut loop_count: u32 = 0;
            loop {
                ticker.next().await;
                loop_count = loop_count.wrapping_add(1);

                // 1 kHz supervisor tier.
                let dc_target = dc.shaft_angle();
                dc.move_motor(dc_target);
                let bldc_target = bldc.shaft_angle();
                bldc.move_motor(bldc_target, clock);

                // High-rate FOC tier.
                for _ in 0..FOC_SUBSTEPS {
                    bldc.loop_foc(clock);
                }

                if loop_count % 1000 == 0 {
                    rprintln!(
                        "dc_ang={} bldc_vel={}",
                        (dc.shaft_angle() * 1000.0) as i32,
                        (bldc.shaft_velocity() * 1000.0) as i32
                    );
                }
            }
        }
        __barefoc_run($p, $freq_hz).await
    }};
}

#[cfg(all(has_dc, has_bldc_3pwm))]
pub(crate) use assemble_motor_channels;