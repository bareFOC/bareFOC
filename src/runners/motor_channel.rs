//! Per-channel motor abstraction for the hybrid multi-topology runner.
//!
//! Every [motor_driver <name>] slot from barefoc.toml is mapped onto one
//! [`MotorChannel`] variant. The variant set is selected additively by the
//! #[cfg(has_dc)] / #[cfg(has_bldc_3pwm)] / #[cfg(has_bldc_6pwm)]
//! / #[cfg(has_stepper)] capability flags emitted by barefoc-build
//! (see bare-bsp/src/codegen.rs, emit_per_slot_bindings).
//!
//! The channel type itself lives in `barefoc_core::kinematics`; this module
//! keeps the board constructors and re-exports the library type.
//!
//! Upstream reference: source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp
//! and source/Arduino-FOC/src/BLDCMotor.cpp.

#[allow(unused_imports)]
pub use barefoc_core::kinematics::MotorChannel;
#[allow(unused_imports)]
pub use barefoc_core::sensors::SharedSpiDevice;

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
            use $crate::log::rprintln;

            let board = $crate::bsp::embassy_bsp::take_board_peripherals!(p);
            let shared_cs = $crate::bsp::embassy_bsp::init_shared_spi_cs_inactive_high!(p);
            let slot = board.slots.0;
            let sens = board.spi_sensor_buses.0;

            let mut spi_cfg = SpiConfig::default();
            spi_cfg.frequency = embassy_stm32::time::mhz(1);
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
                // Bench-verified 2026-12-09: Miniata GAIN pin floats (Hi-Z)
                // -> hardware strap 1.0 V/A. fw 0.25 read currents 4x high
                // (the 0.12 ohm R_fit anomaly + I/f pull-in failures).
                .with_csa_gain(Drv8311CsaGain::Gain1V0);
            driver.params_mut().voltage_power_supply = 5.0;
            driver.params_mut().voltage_limit = 1.5;
            let _ = driver.init();
            driver.disable();

            // Ensure PA4/PA5/PA6 analog mode is enabled for LowSideFocAdc.
            #[cfg(mcu_stm32h503cb)]
            {
                barefoc_stm32::stm32h5::platform::configure_pa4_pa5_pa6_analog();
            }

            let mut encoder = encoder;
            let clock = &$crate::hal::CLOCK;
            embassy_time::Timer::after_millis(20).await;
            {
                use barefoc_core::traits::sensor::Sensor as _;
                encoder.init(clock);
            }
            let mut low_side_adc = barefoc_stm32::foc_adc::Stm32LowSideFocAdc::new(
                barefoc_stm32::foc_adc::LowSideFocConfig {
                    csa_channels: [18, 19, 3], // PA4=INP18, PA5=INP19, PA6=INP3
                    vbus_or_phx_channel: 0,    // PA0=INP0
                    ph_channels: [1, 14, 15],  // PA1=INP1, PA2=INP14, PA3=INP15
                    // Must match the DRV8311H hardware GAIN strap: floating
                    // pin = 1.0 V/A (verified 2026-12-09 via J DC step +
                    // PSU anchor: fw ia 6.41A @0.25 vs PSU-implied true
                    // 1.69A, factor ~4). The earlier 0.50 value halved
                    // currents the other way (8 Dec audit) — both wrong
                    // because the strap was assumed, never measured.
                    csa_gain_v_per_a: 1.0,
                    // Bench-measured 2026-12-08: default 11.0 over-reads by ~2.9x
                    // (13.7 V reported @5 V bus, 25.5 V @9 V); ~3.73 fits both.
                    vbus_scale: 3.73,
                    // Sample regular PH_x frame mid-active-vector (OC5 @ ARR/2):
                    // the only instant a tri-stated phase shows its BEMF.
                    regular_trigger_oc5_mid: true,
                    // Coherent pair capture (OC5 [COMMON, PH_aim]) implemented
                    // in HAL but DISABLED: poll-model two-stage capture misses
                    // the SQ1 EOC window systematically (frame stale on bench);
                    // needs IRQ/DMA capture — see report S9.11. TRGO2 rotation
                    // feed restored below.
                    regular_bemf_pair: false,
                    ..Default::default()
                },
                barefoc_stm32::foc_adc::SampleProfile::LowSideFoc,
            );
            let mut sensorless = barefoc_core::motor::UniversalSensorless::new(
                barefoc_core::motor::SensorlessConfig::default(),
                barefoc_core::motor::OrtegaConfig {
                    // Bench-measured 2026-12-09 (two-point Z @9V after CSA
                    // strap fix to 1.0 V/A): slope 0.612 ohm, intercept 31 mV.
                    r_eff_ohm: 0.61,
                    l_q_h: 18e-6,
                    lambda_m_wb: 0.00022,
                    v_dead_v: 0.031,
                    gamma: 3.0e9,
                    dc_offset_gain: 0.0,
                    pll_kp: 250.0,
                    pll_ki: 10_000.0,
                    min_lock_elec_vel_rad_s: 25.0,
                    rs_adapt_enabled: false,
                    ..Default::default()
                },
                barefoc_core::motor::HfiConfig::default(),
            );
            sensorless.id_if_amps = 0.8;
            sensorless.iq_if_amps = 1.4;
            sensorless.ramp_accel_elec_rad_s2 = 4.0;

            rprintln!("Miniata Ortega FOC ready (DISARMED). Cmds: E<rad/s>[,<sec>] s I<iq> D<id> C<accel> V<vlim> U<vbus> R<r_eff> G<gamma> L<min_lock> P<pll_kp> K<pll_ki>");

            use barefoc_core::common::diagnostics::{FlightRec, TraceRec};
            use barefoc_core::motor::sensorless_bench::{
                arm_cmd_e, run_cmd_a, run_cmd_f, run_cmd_h, run_cmd_j, run_cmd_p, run_cmd_t,
                run_cmd_z, step_armed_ortega, BenchAdcSample, BenchRuntimeState,
                RegularTriggerDiag, SensorlessBenchIo,
            };
            const FLIGHT_SIZE: usize = core::mem::size_of::<FlightRec>();
            #[link_section = ".uninit"]
            static mut FLIGHT_REC_MEM: core::mem::MaybeUninit<[u8; FLIGHT_SIZE]> =
                core::mem::MaybeUninit::uninit();
            const TRACE_SIZE: usize = core::mem::size_of::<TraceRec>();
            #[link_section = ".uninit"]
            static mut TRACE_REC_MEM: core::mem::MaybeUninit<[u8; TRACE_SIZE]> =
                core::mem::MaybeUninit::uninit();
            // SAFETY: Single-threaded Embassy main task owns TRACE_REC_MEM and FLIGHT_REC_MEM in .uninit SRAM.
            let trace_rec = unsafe { &mut *(core::ptr::addr_of_mut!(TRACE_REC_MEM) as *mut TraceRec) };
            let flight = unsafe { &mut *(core::ptr::addr_of_mut!(FLIGHT_REC_MEM) as *mut FlightRec) };
            if let Some(entries) = flight.valid_entries() {
                rprintln!("[FLIGHT] dumping {} samples from previous run:", entries.len());
                for (idx, s) in entries.iter().enumerate() {
                    rprintln!(
                        "[FLIGHT {}] est_el={} mt_el={} | ol_rpm={} est_rpm={} mt_rpm={} | iq={}mA uq={}mV conf={}",
                        idx, s.est_el, s.mt_el, s.ol_rpm, s.est_rpm, s.mt_rpm, s.iq_ma, s.uq_mv, s.conf
                    );
                }
                flight.clear();
            }
            if let Some(entries) = trace_rec.valid_entries() {
                rprintln!("[TRACE] dumping {} samples from previous run:", entries.len());
                for (idx, s) in entries.iter().enumerate() {
                    rprintln!(
                        "[TRACE {}] fsec={} phf={} cm={} df={} df2={} expR={} arm={} fired={} mt_el={}",
                        idx, s.fsec, s.phf_mv, s.cm_mv, s.df_mv, s.df2_mv, s.exp_r, s.arm, s.fired, s.mt_el_deg
                    );
                }
                trace_rec.clear();
            }

            struct Stm32BenchIo<'a> {
                adc: &'a mut barefoc_stm32::foc_adc::Stm32LowSideFocAdc,
            }
            impl SensorlessBenchIo for Stm32BenchIo<'_> {
                fn adc_init(&mut self) { self.adc.init(); }
                fn adc_calibrate(&mut self, samples: u32) { self.adc.calibrate_zero_offsets(samples); }
                fn adc_wait_sample(&mut self, timeout_cycles: u32) -> Option<BenchAdcSample> {
                    self.adc.wait_sample(timeout_cycles).map(|s| BenchAdcSample {
                        i_ab: s.i_ab,
                        i_abc: s.i_abc,
                        ph_v: s.ph_v,
                        ph_float_v: s.ph_float_v,
                        common_v: s.common_v,
                        i_float_a: s.i_float_a,
                        v_bus: s.v_bus,
                    })
                }
                fn diag_regular_trigger(&mut self, periods: u32) -> RegularTriggerDiag {
                    let (eos, eoc, ovf, mms, mms2, oc5m, ccr5, arr, exten, extsel, cc5e) =
                        self.adc.diag_regular_trigger(periods);
                    RegularTriggerDiag {
                        eos,
                        eoc,
                        periods: ovf,
                        mms: mms.into(),
                        mms2: mms2.into(),
                        oc5m: oc5m.into(),
                        ccr5,
                        arr,
                        exten: exten.into(),
                        extsel: extsel.into(),
                        cc5e: cc5e.into(),
                    }
                }
                fn set_injected_phx(&mut self, phase_idx: u8) { self.adc.set_injected_phx(phase_idx); }
                fn delay_ms(&mut self, ms: u32) {
                    embassy_time::block_for(embassy_time::Duration::from_millis(ms as u64));
                }
                fn log(&mut self, args: core::fmt::Arguments<'_>) {
                    rprintln!("{}", args);
                }
            }

            let mut io = Stm32BenchIo { adc: &mut low_side_adc };
            let mut state = BenchRuntimeState::new($crate::bsp::POLE_PAIRS as f32, 5.0, 1.5);
            let mut cmd_buf = [0u8; 64];
            let mut cmd_len: usize = 0;

            let parse_pair = |s: &str, d0: f32, d1: f32| -> (f32, f32) {
                match s.find(',') {
                    Some(idx) => (
                        barefoc_commander::parse_f32(&s[..idx]).unwrap_or(d0),
                        barefoc_commander::parse_f32(&s[idx + 1..]).unwrap_or(d1),
                    ),
                    None => (barefoc_commander::parse_f32(s).unwrap_or(d0), d1),
                }
            };

            loop {
                state.tick = state.tick.wrapping_add(1);
                $crate::runners::foc::RTT_DOWN.lock(|c| {
                    if let Some(down) = c.borrow_mut().as_mut() {
                        let space = cmd_buf.len().saturating_sub(cmd_len);
                        if space > 0 {
                            cmd_len += down.read(&mut cmd_buf[cmd_len..]);
                        }
                    }
                });

                while let Some(pos) = cmd_buf[..cmd_len]
                    .iter()
                    .position(|&b| b == b'\n' || b == b'\r')
                {
                    if let Ok(line) = core::str::from_utf8(&cmd_buf[..pos]) {
                        if let Some(parsed) = barefoc_commander::sensorless::parse_sensorless_cmd(line.trim()) {
                            use barefoc_commander::sensorless::{
                                apply_sensorless_cmd, SensorlessCmdAction, SensorlessRunnerParams,
                            };
                            let mut params = SensorlessRunnerParams {
                                armed: state.armed,
                                voltage_limit: state.voltage_limit,
                                supply_voltage: state.supply_voltage,
                                dir_sign: state.dir_sign,
                                dir_sign_auto: state.dir_sign_auto,
                                enc_zero_el: state.enc_zero_el,
                            };
                            let action = apply_sensorless_cmd(parsed, &mut sensorless, &mut params);
                            state.armed = params.armed;
                            state.voltage_limit = params.voltage_limit;
                            state.supply_voltage = params.supply_voltage;
                            state.dir_sign = params.dir_sign;
                            state.dir_sign_auto = params.dir_sign_auto;
                            state.enc_zero_el = params.enc_zero_el;
                            driver.params_mut().voltage_limit = state.voltage_limit;
                            driver.params_mut().voltage_power_supply = state.supply_voltage;
                            match action {
                                SensorlessCmdAction::Disarm => {
                                    driver.disable();
                                    rprintln!("[CMD] disarmed");
                                }
                                SensorlessCmdAction::DirAuto => rprintln!("[CMD] dir=auto (encoder diagnostic)"),
                                SensorlessCmdAction::Applied { label, value } => rprintln!("[CMD] {}={}", label, value),
                                SensorlessCmdAction::Other { code: b'J', .. } => run_cmd_j(&mut driver, clock, &mut io),
                                SensorlessCmdAction::Other { code: b'Z', .. } => run_cmd_z(&mut driver, &mut sensorless, &mut state, &mut io),
                                SensorlessCmdAction::Other { code: b'H', arg } => {
                                    let (tgt, coast_s) = parse_pair(arg, 800.0, 0.05);
                                    run_cmd_h(&mut driver, &mut sensorless, &mut state, clock, &mut io, tgt, coast_s);
                                }
                                SensorlessCmdAction::Other { code: b'F', arg } => {
                                    let (vel, dur_s) = parse_pair(arg, 10.0, 3.0);
                                    run_cmd_f(&mut driver, &mut encoder, &mut sensorless, &state, flight, clock, &mut io, vel, dur_s);
                                }
                                SensorlessCmdAction::Other { code: b'T', .. } => run_cmd_t(&mut driver, &mut encoder, &state, clock, &mut io),
                                SensorlessCmdAction::Other { code: b'p', arg } => {
                                    let (mut d0, mut d1, mut dur) = (120.0f32, 120.0f32, 5.0f32);
                                    if let Some(i1) = arg.find(',') {
                                        if let Ok(v) = barefoc_commander::parse_f32(&arg[..i1]) { d0 = v; d1 = v; }
                                        let rest = &arg[i1 + 1..];
                                        if let Some(i2) = rest.find(',') {
                                            if let Ok(v) = barefoc_commander::parse_f32(&rest[..i2]) { d1 = v; }
                                            if let Ok(v) = barefoc_commander::parse_f32(&rest[i2 + 1..]) { dur = v; }
                                        } else if let Ok(v) = barefoc_commander::parse_f32(rest) { dur = v; }
                                    } else if let Ok(v) = barefoc_commander::parse_f32(arg) { d0 = v; d1 = v; }
                                    run_cmd_p(&mut driver, &mut encoder, &mut sensorless, &state, flight, clock, &mut io, d0, d1, dur);
                                }
                                SensorlessCmdAction::Other { code: b'A', arg } => {
                                    let (vel, dur_s) = parse_pair(arg, 70.0, 20.0);
                                    run_cmd_a(&mut driver, &mut encoder, &state, trace_rec, clock, &mut io, vel, dur_s);
                                }
                                SensorlessCmdAction::Other { code: b'E', arg } => {
                                    let (vel_s, dur_s) = match arg.find(',') {
                                        Some(idx) => (&arg[..idx], barefoc_commander::parse_f32(&arg[idx + 1..]).unwrap_or(0.0)),
                                        None => (arg, 0.0),
                                    };
                                    if let Ok(vel_mech) = barefoc_commander::parse_f32(vel_s) {
                                        arm_cmd_e(&mut driver, &mut encoder, &mut sensorless, &mut state, flight, clock, &mut io, vel_mech, dur_s);
                                    }
                                }
                                SensorlessCmdAction::Other { .. } => {}
                            }
                        }
                    }
                    let consume = pos + 1;
                    cmd_buf.copy_within(consume..cmd_len, 0);
                    cmd_len -= consume;
                }

                if state.armed {
                    step_armed_ortega(&mut driver, &mut encoder, &mut sensorless, &mut state, flight, clock, &mut io);
                } else {
                    embassy_time::Timer::after_millis(10).await;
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
            use $crate::log::rprintln;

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
            let drv_spi_dev =
                barefoc_core::sensors::ExclusiveSpiDevice::new(spi3, drv_cs, embassy_time::Delay);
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
            let enc_spi_dev =
                barefoc_core::sensors::ExclusiveSpiDevice::new(spi1, enc_cs, embassy_time::Delay);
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
            use $crate::log::rprintln;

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
/// Borrow-ready channel views over the DC-only motor array.
///
/// The unified supervisor steps these views through
/// [`barefoc_core::kinematics::ActuatorAssembly`], so DC-only boards share the
/// same [`MotorChannel`] path as hybrid boards.
///
/// Upstream reference: source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp.
#[cfg(all(has_dc, not(has_foc)))]
pub fn dc_channel_views<const N: usize>(
    motors: [&mut crate::runners::board::DCMotorType; N],
) -> [MotorChannel<&mut crate::runners::board::DCMotorType, ()>; N] {
    motors.map(MotorChannel::Dc)
}
