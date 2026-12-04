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
            use rtt_target::rprintln;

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
                .with_csa_gain(Drv8311CsaGain::Gain0V25);
            driver.params_mut().voltage_power_supply = 5.0;
            driver.params_mut().voltage_limit = 1.5;
            let _ = driver.init();
            driver.disable();

            // Ensure PA4/PA5/PA6 analog mode is enabled for LowSideFocAdc.
            #[cfg(mcu_stm32h503cb)]
            {
                use embassy_stm32::pac;
                pac::GPIOA.moder().modify(|w| {
                    w.set_moder(4, pac::gpio::vals::Moder::Analog);
                    w.set_moder(5, pac::gpio::vals::Moder::Analog);
                    w.set_moder(6, pac::gpio::vals::Moder::Analog);
                });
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
                    csa_gain_v_per_a: 0.50,
                    ..Default::default()
                },
                barefoc_stm32::foc_adc::SampleProfile::LowSideFoc,
            );
            let mut sensorless = barefoc_core::motor::UniversalSensorless::new(
                barefoc_core::motor::SensorlessConfig::default(),
                barefoc_core::motor::OrtegaConfig {
                    r_eff_ohm: 0.50,
                    l_q_h: 18e-6,
                    lambda_m_wb: 0.00022,
                    v_dead_v: 0.0,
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
            sensorless.iq_if_amps = 1.2;
            sensorless.ramp_accel_elec_rad_s2 = 5.0;

            rprintln!("Miniata Ortega FOC ready (DISARMED). Cmds: E<rad/s>[,<sec>] s I<iq> D<id> C<accel> V<vlim> U<vbus>");

            #[repr(C)]
            #[derive(Clone, Copy)]
            struct OrtegaSnap {
                est_el: i16,
                mt_el: i16,
                ol_rpm: i16,
                est_rpm: i16,
                mt_rpm: i16,
                iq_ma: i16,
                uq_mv: i16,
                conf: i16,
            }
            #[repr(C)]
            struct FlightRec {
                magic: u32,
                count: u32,
                entries: [OrtegaSnap; 24],
            }
            const FLIGHT_SIZE: usize = core::mem::size_of::<FlightRec>();
            #[link_section = ".uninit"]
            static mut FLIGHT_REC_MEM: core::mem::MaybeUninit<[u8; FLIGHT_SIZE]> =
                core::mem::MaybeUninit::uninit();
            // SAFETY: Single-threaded Embassy main task owns FLIGHT_REC_MEM in .uninit SRAM.
            let flight = unsafe { &mut *(core::ptr::addr_of_mut!(FLIGHT_REC_MEM) as *mut FlightRec) };
            if flight.magic == 0x4F52_5447 && flight.count > 0 && flight.count <= 24 {
                let n = flight.count as usize;
                rprintln!("[FLIGHT] dumping {} samples from previous run:", n);
                for idx in 0..n {
                    let s = flight.entries[idx];
                    rprintln!(
                        "[FLIGHT {}] est_el={} mt_el={} | ol_rpm={} est_rpm={} mt_rpm={} | iq={}mA uq={}mV conf={}",
                        idx, s.est_el, s.mt_el, s.ol_rpm, s.est_rpm, s.mt_rpm, s.iq_ma, s.uq_mv, s.conf
                    );
                }
                flight.magic = 0;
            }

            let mut armed = false;
            let mut target_elec_vel = 0.0f32;
            let mut supply_voltage = 5.0f32;
            let mut voltage_limit = 1.5f32;
            let mut tick: u32 = 0;
            let mut end_tick: u32 = 0;
            let mut prev_mot_pos = 0.0f32;
            let mut mot_vel = 0.0f32;
            let mut last_i_ab = (0.0f32, 0.0f32);
            let mut last_i_abc = (0.0f32, 0.0f32, 0.0f32);
            let mut cmd_buf = [0u8; 64];
            let mut cmd_len: usize = 0;
            let pole_pairs = $crate::bsp::POLE_PAIRS as f32;

            loop {
                tick = tick.wrapping_add(1);

                // Drain RTT down channel for commands.
                $crate::runners::foc::RTT_DOWN.lock(|c| {
                    if let Some(down) = c.borrow_mut().as_mut() {
                        let space = cmd_buf.len().saturating_sub(cmd_len);
                        if space > 0 {
                            let n = down.read(&mut cmd_buf[cmd_len..]);
                            cmd_len += n;
                        }
                    }
                });

                while let Some(pos) = cmd_buf[..cmd_len]
                    .iter()
                    .position(|&b| b == b'\n' || b == b'\r')
                {
                    if let Ok(line) = core::str::from_utf8(&cmd_buf[..pos]) {
                        let t = line.trim();
                        if !t.is_empty() {
                            let b0 = t.as_bytes()[0];
                            let arg = t[1..].trim();
                            match b0 {
                                b's' | b'S' => {
                                    armed = false;
                                    driver.disable();
                                    rprintln!("[CMD] disarmed");
                                }
                                b'I' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.iq_if_amps = v.clamp(0.0, 3.5);
                                        rprintln!("[CMD] iq_if={}mA", (sensorless.iq_if_amps * 1000.0) as i32);
                                    }
                                }
                                b'D' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.id_if_amps = v.clamp(0.0, 2.5);
                                        rprintln!("[CMD] id_if={}mA", (sensorless.id_if_amps * 1000.0) as i32);
                                    }
                                }
                                b'C' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ramp_accel_elec_rad_s2 = v.clamp(0.5, 500.0);
                                        rprintln!("[CMD] accel={}rad/s2", sensorless.ramp_accel_elec_rad_s2 as i32);
                                    }
                                }
                                b'V' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        voltage_limit = v.clamp(0.2, 12.0);
                                        driver.params_mut().voltage_limit = voltage_limit;
                                        rprintln!("[CMD] vlim={}mV", (voltage_limit * 1000.0) as i32);
                                    }
                                }
                                b'U' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        supply_voltage = v.clamp(3.0, 24.0);
                                        driver.params_mut().voltage_power_supply = supply_voltage;
                                        rprintln!("[CMD] vbus={}mV", (supply_voltage * 1000.0) as i32);
                                    }
                                }
                                b'F' => {
                                    let (vel_s, dur_s) = match arg.find(',') {
                                        Some(idx) => (&arg[..idx], barefoc_commander::parse_f32(&arg[idx + 1..]).unwrap_or(3.0)),
                                        None => (arg, 3.0),
                                    };
                                    let target_vel = barefoc_commander::parse_f32(vel_s).unwrap_or(10.0);
                                    driver.enable();
                                    use barefoc_core::traits::sensor::Sensor as _;
                                    let va = (voltage_limit * 0.5).min(1.0);
                                    barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, va, 0.0);
                                    embassy_time::Timer::after_millis(400).await;
                                    encoder.update(clock);
                                    let a0 = encoder.get_angle();
                                    barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, 0.0, va);
                                    embassy_time::Timer::after_millis(400).await;
                                    encoder.update(clock);
                                    let a1 = encoder.get_angle();
                                    let mut da = a1 - a0;
                                    if da > core::f32::consts::PI { da -= core::f32::consts::TAU; }
                                    if da < -core::f32::consts::PI { da += core::f32::consts::TAU; }
                                    let sdir = if da >= 0.0 { 1.0f32 } else { -1.0f32 };
                                    let zero_el = barefoc_core::math::normalize_angle(a0 * pole_pairs * sdir);
                                    rprintln!("[SFOC] a0={} a1={} da={} sdir={} zero_el={}", (a0.to_degrees()) as i32, (a1.to_degrees()) as i32, (da.to_degrees()) as i32, sdir as i32, (zero_el.to_degrees()) as i32);

                                    let mut integ = 0.0f32;
                                    let mut prev_a = a1;
                                    let mut f_vel = 0.0f32;
                                    let ticks = ((dur_s * 1000.0) as u32).max(100);
                                    let v_max = (voltage_limit * 0.5).min(1.8);
                                    for t in 0..ticks {
                                        encoder.update(clock);
                                        let a = encoder.get_angle();
                                        let mut d = a - prev_a;
                                        if d > core::f32::consts::PI { d -= core::f32::consts::TAU; }
                                        if d < -core::f32::consts::PI { d += core::f32::consts::TAU; }
                                        prev_a = a;
                                        f_vel = f_vel * 0.95 + (d / 0.001) * 0.05;
                                        let err = target_vel - f_vel;
                                        integ = (integ + 0.5 * err * 0.001).clamp(-v_max, v_max);
                                        let uq = (0.08 * err + integ).clamp(-v_max, v_max);
                                        let ea = barefoc_core::math::normalize_angle(a * pole_pairs * sdir - zero_el);
                                        let (se, ce) = barefoc_core::math::sincos(ea);
                                        barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, -se * uq, ce * uq);
                                        if t % 200 == 0 {
                                            rprintln!("[SFOC] deg={} rpm={} uq={}mV", (a.to_degrees()) as i32, (f_vel * 30.0 / core::f32::consts::PI) as i32, (uq * 1000.0) as i32);
                                        }
                                        embassy_time::Timer::after_micros(1000).await;
                                    }
                                    driver.disable();
                                    rprintln!("[SFOC] done");
                                }
                                b'T' => {
                                    driver.enable();
                                    use barefoc_core::traits::sensor::Sensor as _;
                                    let v = (voltage_limit * 0.5).min(1.6);
                                    for step in 0..13u32 {
                                        let ea = (step as f32) * (core::f32::consts::TAU / 12.0);
                                        let (se, ce) = barefoc_core::math::sincos(ea);
                                        barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, ce * v, se * v);
                                        embassy_time::Timer::after_millis(120).await;
                                        encoder.update(clock);
                                        let mdeg = (encoder.get_angle().to_degrees() * 10.0) as i32;
                                        let mel = barefoc_core::math::normalize_angle(encoder.get_angle() * pole_pairs).to_degrees() as i32;
                                        rprintln!("[STEP] ea={} mt_deg={}.{} mt_el={}", (ea.to_degrees()) as i32, mdeg / 10, (mdeg % 10).abs(), mel);
                                    }
                                    driver.disable();
                                }
                                b'E' => {
                                    let (vel_s, dur_s) = match arg.find(',') {
                                        Some(idx) => (&arg[..idx], barefoc_commander::parse_f32(&arg[idx + 1..]).unwrap_or(0.0)),
                                        None => (arg, 0.0),
                                    };
                                    if let Ok(vel_mech) = barefoc_commander::parse_f32(vel_s) {
                                        end_tick = if dur_s > 0.0 {
                                            tick.saturating_add((dur_s * 1000.0) as u32)
                                        } else {
                                            0
                                        };
                                        if !armed {
                                            driver.enable();
                                            driver.set_pwm(0.0, 0.0, 0.0);
                                            low_side_adc.init();
                                            low_side_adc.calibrate_zero_offsets(16);
                                            sensorless.reset();
                                            flight.magic = 0x4F52_5447;
                                            flight.count = 0;
                                            armed = true;
                                        }
                                        target_elec_vel = vel_mech * pole_pairs;
                                        {
                                            use barefoc_core::traits::sensor::Sensor as _;
                                            encoder.update(clock);
                                            rprintln!("[CMD] E target={}mrad/s dur={}ms mt_deg={}", (vel_mech * 1000.0) as i32, (dur_s * 1000.0) as i32, encoder.get_angle().to_degrees() as i32);
                                        }
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                    let consume = pos + 1;
                    cmd_buf.copy_within(consume..cmd_len, 0);
                    cmd_len -= consume;
                }

                if armed {
                    if end_tick != 0 && tick >= end_tick {
                        armed = false;
                        driver.disable();
                        use barefoc_core::traits::sensor::Sensor as _;
                        encoder.update(clock);
                        let mt_deg = encoder.get_angle().to_degrees() as i32;
                        rprintln!("[ORTEGA] timed run done | mt_deg={}", mt_deg);
                        continue;
                    }

                    let v_phase_max = (voltage_limit * 0.5).min(2.50);
                    let mut last_est = barefoc_core::motor::EstimatorOutput {
                        electrical_angle: 0.0,
                        electrical_velocity: 0.0,
                        lock_confidence: 0.0,
                        u_dq_injection: (0.0, 0.0),
                        fi_id_bias: 0.0,
                    };
                    for _ in 0..20u32 {
                        if let Some(s) = low_side_adc.wait_sample(20_000) {
                            last_i_ab = s.i_ab;
                            last_i_abc = s.i_abc;
                        }
                        last_est = sensorless.step_ortega_if(
                            &mut driver,
                            target_elec_vel,
                            v_phase_max,
                            last_i_ab,
                            supply_voltage,
                            50e-6,
                        );
                    }

                    if tick % 200 == 0 {
                        use barefoc_core::traits::sensor::Sensor as _;
                        encoder.update(clock);
                        let mot_pos = encoder.get_angle();
                        let mut dpos = mot_pos - prev_mot_pos;
                        if dpos > core::f32::consts::PI {
                            dpos -= core::f32::consts::TAU;
                        } else if dpos < -core::f32::consts::PI {
                            dpos += core::f32::consts::TAU;
                        }
                        prev_mot_pos = mot_pos;
                        mot_vel = mot_vel * 0.5 + (dpos / 0.2) * 0.5;
                        let mt_el_deg = barefoc_core::math::normalize_angle(mot_pos * pole_pairs).to_degrees() as i32;
                        let est_el_deg = barefoc_core::math::normalize_angle(last_est.electrical_angle).to_degrees() as i32;
                        let rpm_k = 30.0 / core::f32::consts::PI;
                        let ol_rpm_i = ((sensorless.ol_vel / pole_pairs) * rpm_k) as i32;
                        let est_rpm_i = ((last_est.electrical_velocity / pole_pairs) * rpm_k) as i32;
                        let mt_rpm_i = (mot_vel * rpm_k) as i32;
                        let iq_ma_i = (sensorless.last_iq * 1000.0) as i32;
                        let uq_mv_i = (sensorless.last_uq * 1000.0) as i32;
                        let conf_i = (last_est.lock_confidence * 100.0) as i32;
                        if (flight.count as usize) < 24 {
                            let idx = flight.count as usize;
                            flight.entries[idx] = OrtegaSnap {
                                est_el: est_el_deg as i16,
                                mt_el: mt_el_deg as i16,
                                ol_rpm: ol_rpm_i as i16,
                                est_rpm: est_rpm_i as i16,
                                mt_rpm: mt_rpm_i as i16,
                                iq_ma: iq_ma_i as i16,
                                uq_mv: uq_mv_i as i16,
                                conf: conf_i as i16,
                            };
                            flight.count += 1;
                        }
                        rprintln!(
                            "[ORTEGA] est_el={} mt_el={} | ol_rpm={} est_rpm={} mt_rpm={} | i=({},{},{})mA id={} iq={} uq={}mV conf={}",
                            est_el_deg,
                            mt_el_deg,
                            ol_rpm_i,
                            est_rpm_i,
                            mt_rpm_i,
                            (last_i_abc.0 * 1000.0) as i32,
                            (last_i_abc.1 * 1000.0) as i32,
                            (last_i_abc.2 * 1000.0) as i32,
                            (sensorless.last_id * 1000.0) as i32,
                            iq_ma_i,
                            uq_mv_i,
                            conf_i,
                        );
                    }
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
