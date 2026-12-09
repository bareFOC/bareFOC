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
                act_mag_uwb: i16,
                mag_conf: i16,
                vel_conf: i16,
                resid_mv: i16,
                est_err: i16,
                vbus_cv: i16,
            }
            #[repr(C)]
            struct FlightRec {
                magic: u32,
                count: u32,
                entries: [OrtegaSnap; 64],
            }
            const FLIGHT_SIZE: usize = core::mem::size_of::<FlightRec>();
            #[link_section = ".uninit"]
            static mut FLIGHT_REC_MEM: core::mem::MaybeUninit<[u8; FLIGHT_SIZE]> =
                core::mem::MaybeUninit::uninit();
            // Open-loop BEMF trace recorder (reviewer §4): 64 samples captured
            // in .uninit SRAM so RTT ring wrap cannot drop them; read back
            // over SWD after the run (symbol TRACE_REC_MEM).
            #[repr(C)]
            struct TraceSnap {
                fsec: i16,
                phf_mv: i16,
                cm_mv: i16,
                df_mv: i16,
                df2_mv: i16,
                exp_r: i16,
                arm: i16,
                fired: i16,
                mt_el_deg: i16,
            }
            #[repr(C)]
            struct TraceRec {
                magic: u32,
                count: u32,
                entries: [TraceSnap; 64],
            }
            const TRACE_SIZE: usize = core::mem::size_of::<TraceRec>();
            #[link_section = ".uninit"]
            static mut TRACE_REC_MEM: core::mem::MaybeUninit<[u8; TRACE_SIZE]> =
                core::mem::MaybeUninit::uninit();
            // SAFETY: Single-threaded Embassy main task owns TRACE_REC_MEM in .uninit SRAM.
            let trace_rec = unsafe { &mut *(core::ptr::addr_of_mut!(TRACE_REC_MEM) as *mut TraceRec) };
            // SAFETY: Single-threaded Embassy main task owns FLIGHT_REC_MEM in .uninit SRAM.
            let flight = unsafe { &mut *(core::ptr::addr_of_mut!(FLIGHT_REC_MEM) as *mut FlightRec) };
            if flight.magic == 0x4F52_5447 && flight.count > 0 && flight.count <= 64 {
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
            if trace_rec.magic == 0x5452_4143 && trace_rec.count > 0 && trace_rec.count <= 64 {
                let n = trace_rec.count as usize;
                rprintln!("[TRACE] dumping {} samples from previous run:", n);
                for idx in 0..n {
                    let s = &trace_rec.entries[idx];
                    rprintln!(
                        "[TRACE {}] fsec={} phf={} cm={} df={} df2={} expR={} arm={} fired={} mt_el={}",
                        idx, s.fsec, s.phf_mv, s.cm_mv, s.df_mv, s.df2_mv, s.exp_r, s.arm, s.fired, s.mt_el_deg
                    );
                }
                trace_rec.magic = 0;
            }

            let mut armed = false;
            let mut dir_sign = 1.0f32;
            let mut dir_sign_auto = true;
            let mut enc_zero_el = 0.0f32;
            let mut target_elec_vel = 0.0f32;
            let mut supply_voltage = 5.0f32;
            let mut voltage_limit = 1.5f32;
            let mut tick: u32 = 0;
            let mut end_tick: u32 = 0;
            let mut prev_mot_pos = 0.0f32;
            let mut mot_vel = 0.0f32;
            let mut enc_prev_us: u32 = 0;
            let mut wait_misses: u32 = 0;
            let mut last_i_ab = (0.0f32, 0.0f32);
            let mut last_i_abc = (0.0f32, 0.0f32, 0.0f32);
            let mut last_bemf = (0.0f32, 0.0f32, 0.0f32);
            let mut last_ph_v = [0.0f32; 3];
            let mut last_vbus = supply_voltage;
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
                                b'R' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.set_r_eff(v);
                                        rprintln!("[CMD] r_eff={}mOhm", (sensorless.ortega.config().r_eff_ohm * 1000.0) as i32);
                                    }
                                }
                                b'G' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.gamma = v;
                                        rprintln!("[CMD] gamma={}", sensorless.ortega.config().gamma as i32);
                                    }
                                }
                                b'L' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.min_lock_elec_vel_rad_s = v.max(0.0);
                                        rprintln!("[CMD] min_lock={}rad/s", sensorless.ortega.config().min_lock_elec_vel_rad_s as i32);
                                    }
                                }
                                b'P' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.pll_kp = v;
                                        rprintln!("[CMD] pll_kp={}", sensorless.ortega.config().pll_kp as i32);
                                    }
                                }
                                b'K' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.pll_ki = v;
                                        rprintln!("[CMD] pll_ki={}", sensorless.ortega.config().pll_ki as i32);
                                    }
                                }
                                b'Q' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.l_q_h = (v * 1.0e-6).max(0.0);
                                        rprintln!("[CMD] l_q={}uH", (sensorless.ortega.config.l_q_h * 1.0e6) as i32);
                                    }
                                }
                                b'M' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.lambda_m_wb = (v * 1.0e-3).max(1.0e-6);
                                        rprintln!("[CMD] lambda_m={}uWb", (sensorless.ortega.config.lambda_m_wb * 1.0e6) as i32);
                                    }
                                }
                                b'W' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        if v == 0.0 {
                                            dir_sign_auto = true;
                                            rprintln!("[CMD] dir=auto (encoder diagnostic)");
                                        } else {
                                            dir_sign_auto = false;
                                            sensorless.set_direction_sign(v);
                                            dir_sign = sensorless.direction_sign;
                                            rprintln!("[CMD] dir_sign={}", dir_sign as i32);
                                        }
                                    }
                                }
                                b'B' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.bemf_crosscheck_enabled = v > 0.5;
                                        rprintln!("[CMD] bemf_crosscheck={}", sensorless.ortega.config.bemf_crosscheck_enabled as i32);
                                    }
                                }
                                b'b' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.bemf_pll_gain = v.max(0.0);
                                        rprintln!("[CMD] bemf_pll_gain={}", sensorless.ortega.config.bemf_pll_gain as i32);
                                    }
                                }
                                b'Y' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.bemf_svpwm_enabled = v > 0.5;
                                        rprintln!("[CMD] bemf_svpwm_feed={}", sensorless.ortega.config.bemf_svpwm_enabled as i32);
                                    }
                                }
                                b'v' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.bemf_vel_fusion_gain = v.max(0.0);
                                        rprintln!("[CMD] bemf_vel_fusion_gain={}", sensorless.ortega.config.bemf_vel_fusion_gain as i32);
                                    }
                                }
                                b'x' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        sensorless.ortega.config.v_dead_v = v.clamp(0.0, 1.0);
                                        rprintln!("[CMD] v_dead={}mV", (sensorless.ortega.config.v_dead_v * 1000.0) as i32);
                                    }
                                }
                                b'o' => {
                                    if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        enc_zero_el = barefoc_core::math::normalize_angle(v.to_radians());
                                        rprintln!("[CMD] enc_zero_el={}", enc_zero_el.to_degrees() as i32);
                                    }
                                }
                                b'J' => {
                                    // Onboard ADC diagnostic (no scope/meter):
                                    // 1) OC5 hardware-trigger activity: count regular
                                    //    EOS/EOC edges over 2000 TIM1 periods with no
                                    //    software ADSTART kicks (init does one kick).
                                    //    ~2000 edges @20kHz = HW trigger alive; ~0 = dead.
                                    // 2) DC step anchor for CSA gain: 300 ms alpha
                                    //    vector 1.2 V; read PSU average amps during the
                                    //    pulse -> true phase current via duty weighting,
                                    //    compare with firmware i_abc to extract gain x.
                                    driver.disable();
                                    low_side_adc.init();
                                    let (eos, eoc, ovf, mms, mms2, oc5m, ccr5, arr, exten, extsel, cc5e) =
                                        low_side_adc.diag_regular_trigger(2000);
                                    rprintln!("[J] trig eos={} eoc={} periods={} mms={} mms2={} oc5m={} cc5e={} ccr5={} arr={} exten={} extsel={}",
                                        eos, eoc, ovf, mms, mms2, oc5m, cc5e, ccr5, arr, exten, extsel);
                                    driver.enable();
                                    low_side_adc.calibrate_zero_offsets(16);
                                    barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, 1.2, 0.0);
                                    let mut acc = (0.0f32, 0.0f32, 0.0f32);
                                    let mut n = 0u32;
                                    let j_start = barefoc_core::common::time::Clock::now_us(clock);
                                    while barefoc_core::common::time::Clock::now_us(clock).saturating_sub(j_start) < 300_000 {
                                        if let Some(s) = low_side_adc.wait_sample(20_000) {
                                            acc.0 += s.i_abc.0;
                                            acc.1 += s.i_abc.1;
                                            acc.2 += s.i_abc.2;
                                            n += 1;
                                        }
                                    }
                                    driver.disable();
                                    if n > 0 {
                                        rprintln!("[J] dc ia={}mA ib={}mA ic={}mA (fw gain 1.0) -- read PSU amps now-ish",
                                            (acc.0 / n as f32 * 1000.0) as i32,
                                            (acc.1 / n as f32 * 1000.0) as i32,
                                            (acc.2 / n as f32 * 1000.0) as i32);
                                    }
                                }
                                b'Z' => {
                                    // Two-point DC resistance: apply the configured D<id>
                                    // for ~300 ms and report (id, ud). Run twice with
                                    // different D to solve R_eff and V_dead.
                                    driver.enable();
                                    driver.set_pwm(0.0, 0.0, 0.0);
                                    low_side_adc.init();
                                    low_side_adc.calibrate_zero_offsets(16);
                                    sensorless.reset();
                                    sensorless.align_ticks = 20_000; // 1 s align: let id PI settle
                                    let vmax = (voltage_limit * 0.5).min(2.5);
                                    let mut id_sum = 0.0f32;
                                    let mut ud_sum = 0.0f32;
                                    let mut avg_n = 0u32;
                                    for zi in 0..20_000u32 {
                                        if let Some(s) = low_side_adc.wait_sample(20_000) {
                                            last_i_ab = s.i_ab;
                                        }
                                        sensorless.step_ortega_if(
                                            &mut driver, 0.0, vmax, last_i_ab, supply_voltage, 50e-6,
                                        );
                                        if zi >= 18_000 {
                                            id_sum += sensorless.last_id;
                                            ud_sum += sensorless.last_ud;
                                            avg_n += 1;
                                        }
                                    }
                                    driver.disable();
                                    let id_avg = if avg_n > 0 { id_sum / avg_n as f32 } else { sensorless.last_id };
                                    let ud_avg = if avg_n > 0 { ud_sum / avg_n as f32 } else { sensorless.last_ud };
                                    rprintln!(
                                        "[Z] id={}mA ud={}mV",
                                        (id_avg * 1000.0) as i32,
                                        (ud_avg * 1000.0) as i32
                                    );
                                }
                                b'H' => {
                                    // All-Hi-Z coast-down lambda_m: spin up in I/f,
                                    // float all phases, measure BEMF peak and period.
                                    let (vel_s, coast_s) = match arg.find(',') {
                                        Some(idx) => (&arg[..idx], barefoc_commander::parse_f32(&arg[idx + 1..]).unwrap_or(0.05)),
                                        None => (arg, 0.05),
                                    };
                                    let tgt = barefoc_commander::parse_f32(vel_s).unwrap_or(800.0);
                                    driver.enable();
                                    driver.set_pwm(0.0, 0.0, 0.0);
                                    low_side_adc.init();
                                    low_side_adc.calibrate_zero_offsets(16);
                                    sensorless.reset();
                                    let vmax = (voltage_limit * 0.5).min(2.5);
                                    for _ in 0..30_000u32 {
                                        if let Some(s) = low_side_adc.wait_sample(20_000) {
                                            last_i_ab = s.i_ab;
                                        }
                                        sensorless.step_ortega_if(
                                            &mut driver, tgt, vmax, last_i_ab, supply_voltage, 50e-6,
                                        );
                                    }
                                    driver.set_phase_state(
                                        barefoc_core::traits::driver::PhaseState::PHASE_OFF,
                                        barefoc_core::traits::driver::PhaseState::PHASE_OFF,
                                        barefoc_core::traits::driver::PhaseState::PHASE_OFF,
                                    );
                                    let n = (coast_s * 20_000.0) as u32;
                                    let mut peak = 0.0f32;
                                    let mut prev_sign = 0i32;
                                    let mut last_cross_us = 0u64;
                                    let mut half_period_us = 0u32;
                                    let mut have_period = false;
                                    for _ in 0..n {
                                        if let Some(s) = low_side_adc.wait_sample(20_000) {
                                            let e = s.ph_v[0] - s.common_v;
                                            if e.abs() > peak {
                                                peak = e.abs();
                                            }
                                            let sign = if e >= 0.0 { 1 } else { -1 };
                                            if prev_sign != 0 && sign != prev_sign {
                                                let now = barefoc_core::common::time::Clock::now_us(clock) as u64;
                                                if last_cross_us != 0 {
                                                    half_period_us = now.saturating_sub(last_cross_us) as u32;
                                                    have_period = true;
                                                }
                                                last_cross_us = now;
                                            }
                                            prev_sign = sign;
                                        }
                                    }
                                    driver.disable();
                                    let lambda_uwb = if have_period && half_period_us > 0 {
                                        let t_e = 2.0 * half_period_us as f32 * 1.0e-6;
                                        peak * t_e / core::f32::consts::TAU * 1.0e6
                                    } else {
                                        0.0
                                    };
                                    rprintln!(
                                        "[H] peak={}mV half_period={}us lambda={}uWb",
                                        (peak * 1000.0) as i32,
                                        half_period_us,
                                        lambda_uwb as i32
                                    );
                                }
                                b'F' => {
                                    let (vel_s, dur_s) = match arg.find(',') {
                                        Some(idx) => (&arg[..idx], barefoc_commander::parse_f32(&arg[idx + 1..]).unwrap_or(3.0)),
                                        None => (arg, 3.0),
                                    };
                                    let target_vel = barefoc_commander::parse_f32(vel_s).unwrap_or(10.0);
                                    driver.enable();
                                    use barefoc_core::traits::sensor::Sensor as _;
                                    use barefoc_core::motor::RotorEstimator as _;
                                    // Alignment pulses with retry: a single weak pulse
                                    // against a cogging detent can leave da~=0, which
                                    // silently poisons zero_el/sdir for the whole run.
                                    let mut va = (voltage_limit * 0.5).min(1.6);
                                    let mut a0 = 0.0f32;
                                    let mut a1 = 0.0f32;
                                    let mut da = 0.0f32;
                                    let mut aligned = false;
                                    for _attempt in 0..3u32 {
                                        barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, va, 0.0);
                                        embassy_time::Timer::after_millis(400).await;
                                        encoder.update(clock);
                                        a0 = encoder.get_angle();
                                        barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, 0.0, va);
                                        embassy_time::Timer::after_millis(400).await;
                                        encoder.update(clock);
                                        a1 = encoder.get_angle();
                                        da = a1 - a0;
                                        if da > core::f32::consts::PI { da -= core::f32::consts::TAU; }
                                        if da < -core::f32::consts::PI { da += core::f32::consts::TAU; }
                                        if da.abs() > 0.03 { aligned = true; break; }
                                        va = (va * 1.4).min(2.2);
                                    }
                                    if !aligned {
                                        rprintln!("[SFOC] align weak da={}deg (continuing)", da.to_degrees() as i32);
                                    }
                                    let sdir = if da >= 0.0 { 1.0f32 } else { -1.0f32 };
                                    let zero_el = barefoc_core::math::normalize_angle(a0 * pole_pairs * sdir);
                                    rprintln!("[SFOC] a0={} a1={} da={} sdir={} zero_el={}", (a0.to_degrees()) as i32, (a1.to_degrees()) as i32, (da.to_degrees()) as i32, sdir as i32, (zero_el.to_degrees()) as i32);

                                    // Shadow Ortega (diagnostic only): spin sensored,
                                    // run the observer on measured currents + applied
                                    // voltage, log wrap(est - ea) vs speed.
                                    low_side_adc.init();
                                    low_side_adc.calibrate_zero_offsets(16);
                                    sensorless.reset();
                                    let ea0 = barefoc_core::math::normalize_angle(a1 * pole_pairs * sdir - zero_el);
                                    sensorless.ortega.reset(ea0, 0.0);
                                    flight.magic = 0x4F52_5447;
                                    flight.count = 0;
                                    let mut shadow_i_ab = (0.0f32, 0.0f32);
                                    let mut shadow_est = sensorless.ortega.diagnostics();
                                    let mut f_est_out = barefoc_core::motor::EstimatorOutput {
                                        electrical_angle: ea0,
                                        electrical_velocity: 0.0,
                                        lock_confidence: 0.0,
                                        u_dq_injection: (0.0, 0.0),
                                        fi_id_bias: 0.0,
                                    };
                                    let mut f_uq_last = 0.0f32;
                                    let mut f_ea_last = ea0;

                                    let mut integ = 0.0f32;
                                    let mut prev_a = a1;
                                    let mut f_vel = 0.0f32;
                                    let mut prev_us = barefoc_core::common::time::Clock::now_us(clock);
                                    let mut vel_cmd = 0.0f32;
                                    let ticks = ((dur_s * 1000.0) as u32).max(100);
                                    let v_max = (voltage_limit * 0.5).min(1.8);
                                    for t in 0..ticks {
                                        encoder.update(clock);
                                        let a = encoder.get_angle();
                                        let mut d = a - prev_a;
                                        if d > core::f32::consts::PI { d -= core::f32::consts::TAU; }
                                        if d < -core::f32::consts::PI { d += core::f32::consts::TAU; }
                                        prev_a = a;
                                        // Real loop dt (wait_sample substeps stretch the
                                        // period well past 1 ms; assuming 1 ms made the
                                        // velocity estimate rock +-700 rpm).
                                        let now_us = barefoc_core::common::time::Clock::now_us(clock);
                                        let dt_s = ((now_us - prev_us) as f32 * 1.0e-6).max(1.0e-4);
                                        prev_us = now_us;
                                        f_vel = f_vel * 0.92 + (d / dt_s) * 0.08;
                                        vel_cmd += (target_vel - vel_cmd).clamp(-30.0 * dt_s, 30.0 * dt_s);
                                        let err = vel_cmd - f_vel;
                                        integ = (integ + 0.15 * err * dt_s).clamp(-v_max, v_max);
                                        let uq = (0.03 * err + integ).clamp(-v_max, v_max);
                                        let ea = barefoc_core::math::normalize_angle(a * pole_pairs * sdir - zero_el);
                                        let (se, ce) = barefoc_core::math::sincos(ea);
                                        barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, -se * uq, ce * uq);
                                        // Shadow observer substeps at 20 kHz (replaces 1 ms timer).
                                        let mut est_out = barefoc_core::motor::EstimatorOutput {
                                            electrical_angle: ea,
                                            electrical_velocity: 0.0,
                                            lock_confidence: 0.0,
                                            u_dq_injection: (0.0, 0.0),
                                            fi_id_bias: 0.0,
                                        };
                                        for _ in 0..20u32 {
                                            if let Some(s) = low_side_adc.wait_sample(20_000) {
                                                shadow_i_ab = s.i_ab;
                                            }
                                            est_out = sensorless.ortega.update(
                                                (-se * uq, ce * uq),
                                                shadow_i_ab,
                                                supply_voltage,
                                                50e-6,
                                            );
                                        }
                                        shadow_est = sensorless.ortega.diagnostics();
                                        f_est_out = est_out;
                                        f_uq_last = uq;
                                        f_ea_last = ea;
                                        if t % 200 == 0 {
                                            let mut sh_err = est_out.electrical_angle - ea;
                                            if sh_err > core::f32::consts::PI { sh_err -= core::f32::consts::TAU; }
                                            if sh_err < -core::f32::consts::PI { sh_err += core::f32::consts::TAU; }
                                            let est_rpm = (est_out.electrical_velocity / (pole_pairs * sdir)) * 30.0 / core::f32::consts::PI;
                                            rprintln!("[SFOC] deg={} rpm={} uq={}mV", (a.to_degrees()) as i32, (f_vel * 30.0 / core::f32::consts::PI) as i32, (uq * 1000.0) as i32);
                                            rprintln!("[SHADOW] ea={} est={} err={} conf={} est_rpm={} act={}uWb res={}mV",
                                                ea.to_degrees() as i32,
                                                est_out.electrical_angle.to_degrees() as i32,
                                                sh_err.to_degrees() as i32,
                                                (est_out.lock_confidence * 100.0) as i32,
                                                est_rpm as i32,
                                                (shadow_est.active_flux_magnitude_wb * 1.0e6) as i32,
                                                (shadow_est.voltage_residual_v * 1000.0) as i32);
                                            if (flight.count as usize) < 64 {
                                                let idx = flight.count as usize;
                                                let iq_sh = -se * shadow_i_ab.0 + ce * shadow_i_ab.1;
                                                let f_rpm = (f_vel * 30.0 / core::f32::consts::PI) as i32;
                                                flight.entries[idx] = OrtegaSnap {
                                                    est_el: est_out.electrical_angle.to_degrees() as i16,
                                                    mt_el: ea.to_degrees() as i16,
                                                    ol_rpm: f_rpm as i16,
                                                    est_rpm: est_rpm as i16,
                                                    mt_rpm: f_rpm as i16,
                                                    iq_ma: (iq_sh * 1000.0) as i16,
                                                    uq_mv: (uq * 1000.0) as i16,
                                                    conf: (est_out.lock_confidence * 100.0) as i16,
                                                    act_mag_uwb: (shadow_est.active_flux_magnitude_wb * 1.0e6) as i16,
                                                    mag_conf: (shadow_est.mag_confidence * 1000.0) as i16,
                                                    vel_conf: (shadow_est.vel_confidence * 1000.0) as i16,
                                                    resid_mv: (shadow_est.voltage_residual_v * 1000.0) as i16,
                                                    est_err: sh_err.to_degrees() as i16,
                                                    vbus_cv: 0,
                                                };
                                                flight.count += 1;
                                            }
                                        }
                                    }
                                    // Diagnostic handover: seed locked Ortega from the
                                    // shadow observer (already spun up sensored) and run
                                    // closed-loop. Characterizes observer lock at speed.
                                    {
                                        sensorless.ol_angle = f_est_out.electrical_angle;
                                        sensorless.ol_vel = f_est_out.electrical_velocity;
                                        sensorless.locked = true;
                                        sensorless.vel_integ = f_uq_last;
                                        sensorless.iq_integ = f_uq_last;
                                        sensorless.ud_seed = 0.0;
                                        sensorless.align_ticks = 0;
                                        let mut herr = f_est_out.electrical_angle - f_ea_last;
                                        if herr > core::f32::consts::PI { herr -= core::f32::consts::TAU; }
                                        if herr < -core::f32::consts::PI { herr += core::f32::consts::TAU; }
                                        rprintln!("[FHAND] theta={} omega={} uq={}mV conf={} err={} tgt={}",
                                            f_est_out.electrical_angle.to_degrees() as i32,
                                            f_est_out.electrical_velocity as i32,
                                            (f_uq_last * 1000.0) as i32,
                                            (f_est_out.lock_confidence * 100.0) as i32,
                                            herr.to_degrees() as i32,
                                            target_vel as i32);
                                        if (flight.count as usize) < 64 {
                                            let idx = flight.count as usize;
                                            flight.entries[idx] = OrtegaSnap {
                                                est_el: f_est_out.electrical_angle.to_degrees() as i16,
                                                mt_el: f_ea_last.to_degrees() as i16,
                                                ol_rpm: (target_vel * 30.0 / core::f32::consts::PI) as i16,
                                                est_rpm: ((f_est_out.electrical_velocity / (pole_pairs * sdir)) * 30.0 / core::f32::consts::PI) as i16,
                                                mt_rpm: (f_vel * 30.0 / core::f32::consts::PI) as i16,
                                                iq_ma: 0,
                                                uq_mv: (f_uq_last * 1000.0) as i16,
                                                conf: (f_est_out.lock_confidence * 100.0) as i16,
                                                act_mag_uwb: (shadow_est.active_flux_magnitude_wb * 1.0e6) as i16,
                                                mag_conf: (shadow_est.mag_confidence * 1000.0) as i16,
                                                vel_conf: (shadow_est.vel_confidence * 1000.0) as i16,
                                                resid_mv: (shadow_est.voltage_residual_v * 1000.0) as i16,
                                                est_err: herr.to_degrees() as i16,
                                                vbus_cv: 0,
                                            };
                                            flight.count += 1;
                                        }
                                        let vmax_c = (voltage_limit * 0.5).min(2.5);
                                        let mut c_i_ab = shadow_i_ab;
                                        let mut c_est = f_est_out;
                                        let mut c_prev_pos = prev_a;
                                        let mut c_prev_us = barefoc_core::common::time::Clock::now_us(clock);
                                        for block in 0..4000u32 {
                                            for _ in 0..20u32 {
                                                if let Some(s) = low_side_adc.wait_sample(20_000) {
                                                    c_i_ab = s.i_ab;
                                                }
                                                c_est = sensorless.step_ortega_if(
                                                    &mut driver,
                                                    target_vel * pole_pairs,
                                                    vmax_c,
                                                    c_i_ab,
                                                    supply_voltage,
                                                    50e-6,
                                                );
                                            }
                                            encoder.update(clock);
                                            let pos_c = encoder.get_angle();
                                            let now_c = barefoc_core::common::time::Clock::now_us(clock);
                                            let dt_c = ((now_c - c_prev_us) as f32 * 1.0e-6).max(1.0e-4);
                                            let mut dpos_c = pos_c - c_prev_pos;
                                            if dpos_c > core::f32::consts::PI { dpos_c -= core::f32::consts::TAU; }
                                            if dpos_c < -core::f32::consts::PI { dpos_c += core::f32::consts::TAU; }
                                            let mt_rpm_c = (dpos_c / dt_c) * 30.0 / core::f32::consts::PI;
                                            c_prev_pos = pos_c;
                                            c_prev_us = now_c;
                                            if block % 200 == 0 {
                                                let mt_el_c = barefoc_core::math::normalize_angle(pos_c * pole_pairs * sdir - zero_el).to_degrees() as i32;
                                                let mut e_err_c = c_est.electrical_angle - f_ea_last;
                                                let ea_c = barefoc_core::math::normalize_angle(pos_c * pole_pairs * sdir - zero_el);
                                                e_err_c = c_est.electrical_angle - ea_c;
                                                if e_err_c > core::f32::consts::PI { e_err_c -= core::f32::consts::TAU; }
                                                if e_err_c < -core::f32::consts::PI { e_err_c += core::f32::consts::TAU; }
                                                let diag_c = sensorless.ortega.diagnostics();
                                                let ol_rpm_c = ((sensorless.ol_vel / pole_pairs) * dir_sign * 30.0 / core::f32::consts::PI) as i32;
                                                let est_rpm_c = ((c_est.electrical_velocity / pole_pairs) * dir_sign * 30.0 / core::f32::consts::PI) as i32;
                                                rprintln!("[CLOSED] ol={} est={} mt={} err={} conf={} act={}uWb res={}mV iq={}mA uq={}mV locked={}",
                                                    ol_rpm_c, est_rpm_c, mt_rpm_c as i32, e_err_c.to_degrees() as i32,
                                                    (c_est.lock_confidence * 100.0) as i32,
                                                    (diag_c.active_flux_magnitude_wb * 1.0e6) as i32,
                                                    (diag_c.voltage_residual_v * 1000.0) as i32,
                                                    (sensorless.last_iq * 1000.0) as i32,
                                                    (sensorless.last_uq * 1000.0) as i32,
                                                    sensorless.locked as i32);
                                                let _ = mt_el_c;
                                                if (flight.count as usize) < 64 {
                                                    let idx = flight.count as usize;
                                                    flight.entries[idx] = OrtegaSnap {
                                                        est_el: c_est.electrical_angle.to_degrees() as i16,
                                                        mt_el: ea_c.to_degrees() as i16,
                                                        ol_rpm: ol_rpm_c as i16,
                                                        est_rpm: est_rpm_c as i16,
                                                        mt_rpm: mt_rpm_c as i16,
                                                        iq_ma: (sensorless.last_iq * 1000.0) as i16,
                                                        uq_mv: (sensorless.last_uq * 1000.0) as i16,
                                                        conf: (c_est.lock_confidence * 100.0) as i16,
                                                        act_mag_uwb: (diag_c.active_flux_magnitude_wb * 1.0e6) as i16,
                                                        mag_conf: (diag_c.mag_confidence * 1000.0) as i16,
                                                        vel_conf: (diag_c.vel_confidence * 1000.0) as i16,
                                                        resid_mv: (diag_c.voltage_residual_v * 1000.0) as i16,
                                                        est_err: e_err_c.to_degrees() as i16,
                                                        vbus_cv: 0,
                                                    };
                                                    flight.count += 1;
                                                }
                                            }
                                        }
                                        rprintln!("[FHAND] done locked={} conf={}", sensorless.locked as i32, (c_est.lock_confidence * 100.0) as i32);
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
                                b'p' => {
                                    // Stepped-field start (diagnostic): rotate the voltage
                                    // vector in -30deg elec steps (positive mech with
                                    // dir_sign=-1) with controllable dwell, observer in
                                    // shadow. Usage: P<dwell_ms>,<dur_s>
                                    // Usage: p<dwell0_ms>,<dwell1_ms>,<dur_s> (dwell ramps
                                    // linearly in time) or legacy p<dwell_ms>,<dur_s>.
                                    let mut dwell0_ms = 120.0f32;
                                    let mut dwell1_ms = 120.0f32;
                                    let mut dur_s = 5.0f32;
                                    if let Some(i1) = arg.find(',') {
                                        if let Ok(v) = barefoc_commander::parse_f32(&arg[..i1]) {
                                            dwell0_ms = v;
                                            dwell1_ms = v;
                                        }
                                        let rest = &arg[i1 + 1..];
                                        if let Some(i2) = rest.find(',') {
                                            if let Ok(v) = barefoc_commander::parse_f32(&rest[..i2]) {
                                                dwell1_ms = v;
                                            }
                                            if let Ok(v) = barefoc_commander::parse_f32(&rest[i2 + 1..]) {
                                                dur_s = v;
                                            }
                                        } else if let Ok(v) = barefoc_commander::parse_f32(rest) {
                                            dur_s = v;
                                        }
                                    } else if let Ok(v) = barefoc_commander::parse_f32(arg) {
                                        dwell0_ms = v;
                                        dwell1_ms = v;
                                    }
                                    dwell0_ms = dwell0_ms.clamp(2.0, 1000.0);
                                    dwell1_ms = dwell1_ms.clamp(2.0, 1000.0);
                                    dur_s = dur_s.clamp(0.5, 60.0);
                                    driver.enable();
                                    use barefoc_core::traits::sensor::Sensor as _;
                                    use barefoc_core::motor::RotorEstimator as _;
                                    low_side_adc.init();
                                    low_side_adc.calibrate_zero_offsets(16);
                                    sensorless.reset();
                                    flight.magic = 0x4F52_5447;
                                    flight.count = 0;
                                    let v = (voltage_limit * 0.5).min(0.6).max(0.2);
                                    let mut shadow_i = (0.0f32, 0.0f32);
                                    encoder.update(clock);
                                    let mut prev_pos = encoder.get_angle();
                                    let mut prev_us = barefoc_core::common::time::Clock::now_us(clock);
                                    let t_start_us = prev_us;
                                    rprintln!("[PSTEP] dwell={}..{}ms dur={}s v={}mV", dwell0_ms as i32, dwell1_ms as i32, dur_s as i32, (v * 1000.0) as i32);
                                    let mut ea_last = 0.0f32;
                                    let mut est_out = barefoc_core::motor::EstimatorOutput {
                                        electrical_angle: 0.0,
                                        electrical_velocity: 0.0,
                                        lock_confidence: 0.0,
                                        u_dq_injection: (0.0, 0.0),
                                        fi_id_bias: 0.0,
                                    };
                                    let mut step: u32 = 0;
                                    loop {
                                        let elapsed_s = barefoc_core::common::time::Clock::now_us(clock).saturating_sub(t_start_us) as f32 * 1.0e-6;
                                        if elapsed_s > dur_s || step > 4096 {
                                            break;
                                        }
                                        let frac = (elapsed_s / dur_s).clamp(0.0, 1.0);
                                        let dwell_cur = dwell0_ms + (dwell1_ms - dwell0_ms) * frac;
                                        let substeps = ((dwell_cur * 20.0) as u32).max(20);
                                        let ea = barefoc_core::math::normalize_angle(-(step as f32) * (core::f32::consts::TAU / 12.0));
                                        ea_last = ea;
                                        let (se, ce) = barefoc_core::math::sincos(ea);
                                        barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, ce * v, se * v);
                                        est_out.electrical_angle = ea;
                                        for _ in 0..substeps {
                                            let mut bemf_feed = None;
                                            if let Some(s) = low_side_adc.wait_sample(20_000) {
                                                shadow_i = s.i_ab;
                                                bemf_feed = Some((s.ph_float_v, s.common_v, s.i_float_a));
                                            }
                                            est_out = sensorless.ortega.update((ce * v, se * v), shadow_i, supply_voltage, 50e-6);
                                            // BEMF ZC feed (bench A/B, mirrors E-loop): gated by
                                            // bemf_svpwm_enabled; no-op unless cross-check enabled.
                                            if sensorless.ortega.config.bemf_svpwm_enabled {
                                                if let Some((pf, cv, ia)) = bemf_feed {
                                                    sensorless.ortega.step_bemf(
                                                        barefoc_core::common::time::Clock::now_us(clock) as u64,
                                                        pf, cv, ia,
                                                    );
                                                }
                                            }
                                        }
                                        if step % 8 == 0 {
                                            encoder.update(clock);
                                            let pos = encoder.get_angle();
                                            let now = barefoc_core::common::time::Clock::now_us(clock);
                                            let dt_s = ((now - prev_us) as f32 * 1.0e-6).max(1.0e-4);
                                            let mut dpos = pos - prev_pos;
                                            if dpos > core::f32::consts::PI { dpos -= core::f32::consts::TAU; }
                                            if dpos < -core::f32::consts::PI { dpos += core::f32::consts::TAU; }
                                            let mt_rpm = (dpos / dt_s) * 30.0 / core::f32::consts::PI;
                                            prev_pos = pos;
                                            prev_us = now;
                                            let mt_el = barefoc_core::math::normalize_angle(pos * pole_pairs).to_degrees() as i32;
                                            let est_mech = barefoc_core::math::normalize_angle(dir_sign * est_out.electrical_angle).to_degrees() as i32;
                                            let mut e_err = est_mech - mt_el;
                                            if e_err > 180 { e_err -= 360; }
                                            if e_err < -180 { e_err += 360; }
                                            let diag = sensorless.ortega.diagnostics();
                                            let est_rpm = (est_out.electrical_velocity * dir_sign / pole_pairs) * 30.0 / core::f32::consts::PI;
                                            let iq_sh = -se * shadow_i.0 + ce * shadow_i.1;
                                            let elec_vel_cur = (core::f32::consts::TAU / 12.0) / (dwell_cur * 1.0e-3);
                                            let ol_rpm_t = (elec_vel_cur / pole_pairs * 30.0 / core::f32::consts::PI) as i32;
                                            rprintln!("[PSTEP] step={} mt_el={} est_mech={} err={} mt_rpm={} est_rpm={} conf={} act={}uWb res={}mV iq={}mA bsec={} zc={} berr={} gate={}",
                                                step, mt_el, est_mech, e_err, mt_rpm as i32, est_rpm as i32,
                                                (est_out.lock_confidence * 100.0) as i32,
                                                (diag.active_flux_magnitude_wb * 1.0e6) as i32,
                                                (diag.voltage_residual_v * 1000.0) as i32,
                                                (iq_sh * 1000.0) as i32,
                                                diag.bemf_sector_angle_rad.to_degrees() as i32,
                                                diag.bemf_zc_count as i32,
                                                diag.bemf_angle_error_rad.to_degrees() as i32,
                                                diag.bemf_gate_ok as i32);
                                            if (flight.count as usize) < 64 {
                                                let idx = flight.count as usize;
                                                flight.entries[idx] = OrtegaSnap {
                                                    est_el: est_out.electrical_angle.to_degrees() as i16,
                                                    mt_el: mt_el as i16,
                                                    ol_rpm: ol_rpm_t as i16,
                                                    est_rpm: est_rpm as i16,
                                                    mt_rpm: mt_rpm as i16,
                                                    iq_ma: (iq_sh * 1000.0) as i16,
                                                    uq_mv: (v * 1000.0) as i16,
                                                    conf: (est_out.lock_confidence * 100.0) as i16,
                                                    act_mag_uwb: (diag.active_flux_magnitude_wb * 1.0e6) as i16,
                                                    mag_conf: (diag.mag_confidence * 1000.0) as i16,
                                                    vel_conf: (diag.vel_confidence * 1000.0) as i16,
                                                    resid_mv: (diag.voltage_residual_v * 1000.0) as i16,
                                                    est_err: e_err as i16,
                                                    vbus_cv: 0,
                                                };
                                                flight.count += 1;
                                            }
                                        }
                                        step += 1;
                                    }
                                    // I/f acceleration phase: rotor is already turning
                                    // (stepped breakaway done); accelerate the field to
                                    // E100 (700 elec rad/s) where BEMF is observable,
                                    // observer running in shadow via step_ortega_if.
                                    {
                                        let elec_vel_end = (core::f32::consts::TAU / 12.0) / (dwell1_ms * 1.0e-3);
                                        sensorless.ol_angle = ea_last;
                                        sensorless.ol_vel = elec_vel_end * dir_sign;
                                        sensorless.locked = false;
                                        sensorless.align_ticks = 0;
                                        // ramp_accel set via C command before `p` (default 50).
                                        let vmax_if = (voltage_limit * 0.5).min(2.5);
                                        let mut c_i_if = shadow_i;
                                        for block in 0..0u32 {
                                            for _ in 0..20u32 {
                                                if let Some(s) = low_side_adc.wait_sample(20_000) {
                                                    c_i_if = s.i_ab;
                                                }
                                                est_out = sensorless.step_ortega_if(
                                                    &mut driver,
                                                    100.0 * pole_pairs,
                                                    vmax_if,
                                                    c_i_if,
                                                    supply_voltage,
                                                    50e-6,
                                                );
                                            }
                                            if block % 200 == 0 {
                                                encoder.update(clock);
                                                let pos = encoder.get_angle();
                                                let now = barefoc_core::common::time::Clock::now_us(clock);
                                                let dt_s = ((now - prev_us) as f32 * 1.0e-6).max(1.0e-4);
                                                let mut dpos = pos - prev_pos;
                                                if dpos > core::f32::consts::PI { dpos -= core::f32::consts::TAU; }
                                                if dpos < -core::f32::consts::PI { dpos += core::f32::consts::TAU; }
                                                let mt_rpm_if = (dpos / dt_s) * 30.0 / core::f32::consts::PI;
                                                prev_pos = pos;
                                                prev_us = now;
                                                let mt_el_if = barefoc_core::math::normalize_angle(pos * pole_pairs).to_degrees() as i32;
                                                let est_mech_if = barefoc_core::math::normalize_angle(dir_sign * est_out.electrical_angle).to_degrees() as i32;
                                                let mut e_err_if = est_mech_if - mt_el_if;
                                                if e_err_if > 180 { e_err_if -= 360; }
                                                if e_err_if < -180 { e_err_if += 360; }
                                                let diag_if = sensorless.ortega.diagnostics();
                                                let ol_rpm_if = ((sensorless.ol_vel / pole_pairs) * dir_sign * 30.0 / core::f32::consts::PI) as i32;
                                                let est_rpm_if = ((est_out.electrical_velocity / pole_pairs) * dir_sign * 30.0 / core::f32::consts::PI) as i32;
                                                rprintln!("[IF] ol={} est={} mt={} err={} conf={} act={}uWb res={}mV iq={}mA uq={}mV",
                                                    ol_rpm_if, est_rpm_if, mt_rpm_if as i32, e_err_if,
                                                    (est_out.lock_confidence * 100.0) as i32,
                                                    (diag_if.active_flux_magnitude_wb * 1.0e6) as i32,
                                                    (diag_if.voltage_residual_v * 1000.0) as i32,
                                                    (sensorless.last_iq * 1000.0) as i32,
                                                    (sensorless.last_uq * 1000.0) as i32);
                                                if (flight.count as usize) < 64 {
                                                    let idx = flight.count as usize;
                                                    flight.entries[idx] = OrtegaSnap {
                                                        est_el: sensorless.ol_angle.to_degrees() as i16,
                                                        mt_el: mt_el_if as i16,
                                                        ol_rpm: ol_rpm_if as i16,
                                                        est_rpm: est_rpm_if as i16,
                                                        mt_rpm: mt_rpm_if as i16,
                                                        iq_ma: (sensorless.last_iq * 1000.0) as i16,
                                                        uq_mv: (sensorless.last_uq * 1000.0) as i16,
                                                        conf: (est_out.lock_confidence * 100.0) as i16,
                                                        act_mag_uwb: (diag_if.active_flux_magnitude_wb * 1.0e6) as i16,
                                                        mag_conf: (diag_if.mag_confidence * 1000.0) as i16,
                                                        vel_conf: (diag_if.vel_confidence * 1000.0) as i16,
                                                        resid_mv: (diag_if.voltage_residual_v * 1000.0) as i16,
                                                        est_err: e_err_if as i16,
                                                        vbus_cv: 0,
                                                    };
                                                    flight.count += 1;
                                                }
                                            }
                                        }
                                    }
                                    // Handover: seed locked Ortega from shadow estimate and
                                    // run closed-loop (diagnostic). vel_integ seeded with the
                                    // stepped voltage's q-component in the estimated frame.
                                    {
                                        let elec_vel_end = (core::f32::consts::TAU / 12.0) / (dwell1_ms * 1.0e-3);
                                        let mech_target = elec_vel_end / pole_pairs;
                                        encoder.update(clock);
                                        let a_now = encoder.get_angle();
                                        let theta_seed = barefoc_core::math::normalize_angle(
                                            a_now * pole_pairs * dir_sign - enc_zero_el,
                                        );
                                        // Seed velocity from the encoder delta over the last
                                        // PSTEP telemetry window: the shadow estimate's velocity
                                        // can be poisoned by BEMF correction under stepped-mode
                                        // sampling conditions (observed 2026-12-08: est_rpm swings
                                        // to -400), which corrupts the handover seed.
                                        let omega_seed = {
                                            let now_h = barefoc_core::common::time::Clock::now_us(clock);
                                            let dt_h = ((now_h - prev_us) as f32 * 1.0e-6).max(1.0e-3);
                                            let mut dpos_h = a_now - prev_pos;
                                            if dpos_h > core::f32::consts::PI { dpos_h -= core::f32::consts::TAU; }
                                            if dpos_h < -core::f32::consts::PI { dpos_h += core::f32::consts::TAU; }
                                            dir_sign * pole_pairs * (dpos_h / dt_h)
                                        };
                                        let ea_handover = barefoc_core::math::normalize_angle(
                                            theta_seed + dir_sign * 1.047_197_6,
                                        );
                                        let (se_ea, ce_ea) = barefoc_core::math::sincos(ea_handover);
                                        let (se_est, ce_est) = barefoc_core::math::sincos(theta_seed);
                                        let ua = ce_ea * v;
                                        let ub = se_ea * v;
                                        let uq_equiv = -se_est * ua + ce_est * ub;
                                        let ud_equiv = ce_est * ua + se_est * ub;
                                        sensorless.ortega.reset(theta_seed, omega_seed);
                                        sensorless.ol_angle = theta_seed;
                                        sensorless.ol_vel = omega_seed;
                                        sensorless.locked = true;
                                        sensorless.vel_integ = uq_equiv;
                                        sensorless.iq_integ = uq_equiv;
                                        sensorless.ud_seed = ud_equiv;
                                        sensorless.align_ticks = 0;
                                        rprintln!("[HANDOVER] theta={} omega={} uq_eq={}mV ud_eq={}mV ea_last={} enc_el={} conf={} mech_tgt={}mrad/s",
                                            theta_seed.to_degrees() as i32,
                                            omega_seed as i32,
                                            (uq_equiv * 1000.0) as i32,
                                            (ud_equiv * 1000.0) as i32,
                                            ea_handover.to_degrees() as i32,
                                            barefoc_core::math::normalize_angle(a_now * pole_pairs).to_degrees() as i32,
                                            (est_out.lock_confidence * 100.0) as i32,
                                            (mech_target * 1000.0) as i32);
                                        if (flight.count as usize) < 64 {
                                            let idx = flight.count as usize;
                                            flight.entries[idx] = OrtegaSnap {
                                                est_el: ea_handover.to_degrees() as i16,
                                                mt_el: theta_seed.to_degrees() as i16,
                                                ol_rpm: omega_seed as i16,
                                                est_rpm: barefoc_core::math::normalize_angle(a_now * pole_pairs).to_degrees() as i16,
                                                mt_rpm: 0,
                                                iq_ma: (ud_equiv * 1000.0) as i16,
                                                uq_mv: (uq_equiv * 1000.0) as i16,
                                                conf: (est_out.lock_confidence * 100.0) as i16,
                                                act_mag_uwb: 0,
                                                mag_conf: 0,
                                                vel_conf: 0,
                                                resid_mv: 0,
                                                est_err: 0,
                                                vbus_cv: 0,
                                            };
                                            flight.count += 1;
                                        }
                                        let vmax = (voltage_limit * 0.5).min(2.5);
                                        let mut c_i_ab = shadow_i;
                                        for block in 0..4000u32 {
                                            for _ in 0..20u32 {
                                                let mut bemf_feed = None;
                                                if let Some(s) = low_side_adc.wait_sample(20_000) {
                                                    c_i_ab = s.i_ab;
                                                    bemf_feed = Some((s.ph_float_v, s.common_v, s.i_float_a));
                                                }
                                                est_out = sensorless.step_ortega_if(
                                                    &mut driver,
                                                    mech_target * pole_pairs,
                                                    vmax,
                                                    c_i_ab,
                                                    supply_voltage,
                                                    50e-6,
                                                );
                                                if sensorless.ortega.config.bemf_svpwm_enabled {
                                                    if let Some((pf, cv, ia)) = bemf_feed {
                                                        sensorless.ortega.step_bemf(
                                                            barefoc_core::common::time::Clock::now_us(clock) as u64,
                                                            pf, cv, ia,
                                                        );
                                                    }
                                                }
                                            }
                                            if block % 200 == 0 {
                                                encoder.update(clock);
                                                let pos = encoder.get_angle();
                                                let now = barefoc_core::common::time::Clock::now_us(clock);
                                                let dt_s = ((now - prev_us) as f32 * 1.0e-6).max(1.0e-4);
                                                let mut dpos = pos - prev_pos;
                                                if dpos > core::f32::consts::PI { dpos -= core::f32::consts::TAU; }
                                                if dpos < -core::f32::consts::PI { dpos += core::f32::consts::TAU; }
                                                let mt_rpm_c = (dpos / dt_s) * 30.0 / core::f32::consts::PI;
                                                prev_pos = pos;
                                                prev_us = now;
                                                let mt_el_c = barefoc_core::math::normalize_angle(pos * pole_pairs).to_degrees() as i32;
                                                let est_mech_c = barefoc_core::math::normalize_angle(dir_sign * est_out.electrical_angle).to_degrees() as i32;
                                                let mut e_err_c = est_mech_c - mt_el_c;
                                                if e_err_c > 180 { e_err_c -= 360; }
                                                if e_err_c < -180 { e_err_c += 360; }
                                                let diag_c = sensorless.ortega.diagnostics();
                                                let ol_rpm_c = ((sensorless.ol_vel / pole_pairs) * dir_sign * 30.0 / core::f32::consts::PI) as i32;
                                                let est_rpm_c = ((est_out.electrical_velocity / pole_pairs) * dir_sign * 30.0 / core::f32::consts::PI) as i32;
                                                rprintln!("[CLOSED] ol={} est={} mt={} err={} conf={} act={}uWb res={}mV iq={}mA uq={}mV locked={} bsec={} zc={} berr={} gate={}",
                                                    ol_rpm_c, est_rpm_c, mt_rpm_c as i32, e_err_c,
                                                    (est_out.lock_confidence * 100.0) as i32,
                                                    (diag_c.active_flux_magnitude_wb * 1.0e6) as i32,
                                                    (diag_c.voltage_residual_v * 1000.0) as i32,
                                                    (sensorless.last_iq * 1000.0) as i32,
                                                    (sensorless.last_uq * 1000.0) as i32,
                                                    sensorless.locked as i32,
                                                    diag_c.bemf_sector_angle_rad.to_degrees() as i32,
                                                    diag_c.bemf_zc_count as i32,
                                                    diag_c.bemf_angle_error_rad.to_degrees() as i32,
                                                    diag_c.bemf_gate_ok as i32);
                                                if (flight.count as usize) < 64 {
                                                    let idx = flight.count as usize;
                                                    flight.entries[idx] = OrtegaSnap {
                                                        est_el: est_out.electrical_angle.to_degrees() as i16,
                                                        mt_el: mt_el_c as i16,
                                                        ol_rpm: ol_rpm_c as i16,
                                                        est_rpm: est_rpm_c as i16,
                                                        mt_rpm: mt_rpm_c as i16,
                                                        iq_ma: (sensorless.last_iq * 1000.0) as i16,
                                                        uq_mv: (sensorless.last_uq * 1000.0) as i16,
                                                        conf: (est_out.lock_confidence * 100.0) as i16,
                                                        act_mag_uwb: (diag_c.active_flux_magnitude_wb * 1.0e6) as i16,
                                                        mag_conf: (diag_c.mag_confidence * 1000.0) as i16,
                                                        vel_conf: (diag_c.vel_confidence * 1000.0) as i16,
                                                        resid_mv: (diag_c.voltage_residual_v * 1000.0) as i16,
                                                        est_err: e_err_c as i16,
                                                        vbus_cv: 0,
                                                    };
                                                    flight.count += 1;
                                                }
                                            }
                                        }
                                        rprintln!("[CLOSED] done locked={} conf={}", sensorless.locked as i32, (est_out.lock_confidence * 100.0) as i32);
                                    }
                                    driver.disable();
                                    rprintln!("[PSTEP] done");
                                }
                                b'A' => {
                                    // AM32-style sensorless commutation: sine slow-start
                                    // (CurrentIf) -> Trapezoid_120 BEMF zero-crossing
                                    // closed loop with EN-pin phase tri-state.
                                    // Usage: A<mech_rad_s>[,<dur_s>]. Encoder is
                                    // ground-truth instrumentation only.
                                    let (vel_s, dur_s) = match arg.find(',') {
                                        Some(idx) => (&arg[..idx], barefoc_commander::parse_f32(&arg[idx + 1..]).unwrap_or(20.0)),
                                        None => (arg, 20.0),
                                    };
                                    let vel_mech = barefoc_commander::parse_f32(vel_s).unwrap_or(70.0);
                                    let dur_s = dur_s.clamp(2.0, 120.0);
                                    trace_rec.count = 0;
                                    trace_rec.magic = 0x5452_4143;
                                    driver.enable();
                                    low_side_adc.init();
                                    low_side_adc.calibrate_zero_offsets(16);
                                    // Direction measure (alpha/beta pulses with retry:
                                    // a weak pulse against a detent leaves da~=0 and
                                    // silently flips the sign for the whole run).
                                    let sdir = {
                                        use barefoc_core::traits::sensor::Sensor as _;
                                        let mut va = (voltage_limit * 0.5).min(0.8);
                                        let mut sd = -1.0f32;
                                        let mut da = 0.0f32;
                                        for _attempt in 0..3u32 {
                                            barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, va, 0.0);
                                            embassy_time::Timer::after_millis(250).await;
                                            encoder.update(clock);
                                            let a0 = encoder.get_angle();
                                            barefoc_core::motor::drive_alpha_beta_voltage(&mut driver, 0.0, va);
                                            embassy_time::Timer::after_millis(250).await;
                                            encoder.update(clock);
                                            let a1 = encoder.get_angle();
                                            da = a1 - a0;
                                            if da > core::f32::consts::PI { da -= core::f32::consts::TAU; }
                                            if da < -core::f32::consts::PI { da += core::f32::consts::TAU; }
                                            if da.abs() > 0.03 {
                                                sd = if da >= 0.0 { 1.0f32 } else { -1.0f32 };
                                                break;
                                            }
                                            va = (va * 1.4).min(1.6);
                                        }
                                        rprintln!("[AM32] dir_sign={} da={}deg", sd as i32, da.to_degrees() as i32);
                                        sd
                                    };
                                    // Phase 1: stepped breakaway (proven on the geared
                                    // rotor): rotating fixed vector, dwell 120ms -> 10ms.
                                    // Phase 2: trapezoidal BEMF closed loop; detector
                                    // seeded from the known stepped field sector/interval,
                                    // then pure zero-crossing timing (AM32-style).
                                    let target_elec = sdir * vel_mech * pole_pairs;
                                    let dir_step = if target_elec >= 0.0 { 1.0f32 } else { -1.0f32 };
                                    let t_start = barefoc_core::common::time::Clock::now_us(clock);
                                    let ramp_s = (dur_s * 0.75).clamp(4.0, 20.0);
                                    let v_step = (voltage_limit * 0.5).min(0.6).max(0.2);
                                    let mut ea_last = 0.0f32;
                                    let mut step_i = 0u32;
                                    loop {
                                        let now_us = barefoc_core::common::time::Clock::now_us(clock);
                                        let elapsed = now_us.saturating_sub(t_start) as f32 * 1.0e-6;
                                        if elapsed >= ramp_s { break; }
                                        let frac = (elapsed / ramp_s).clamp(0.0, 1.0);
                                        let dwell_ms = 120.0 + (10.0 - 120.0) * frac;
                                        let ea = barefoc_core::math::normalize_angle(
                                            dir_step * (step_i as f32) * core::f32::consts::FRAC_PI_6,
                                        );
                                        ea_last = ea;
                                        let (se, ce) = barefoc_core::math::sincos(ea);
                                        barefoc_core::motor::drive_alpha_beta_voltage(
                                            &mut driver, ce * v_step, se * v_step,
                                        );
                                        let substeps = ((dwell_ms * 20.0) as u32).max(20);
                                        for _ in 0..substeps {
                                            let _ = low_side_adc.wait_sample(20_000);
                                        }
                                        if step_i % 32 == 0 {
                                            use barefoc_core::traits::sensor::Sensor as _;
                                            encoder.update(clock);
                                            let ph = low_side_adc.wait_sample(20_000).map(|s| s.ph_v).unwrap_or([0.0; 3]);
                                            rprintln!("[AM32] step ea={}deg mt={}deg dwell={}ms ph={}mV,{}mV,{}mV",
                                                ea.to_degrees() as i32,
                                                encoder.get_angle().to_degrees() as i32,
                                                dwell_ms as i32,
                                                (ph[0] * 1000.0) as i32, (ph[1] * 1000.0) as i32, (ph[2] * 1000.0) as i32);
                                        }
                                        step_i += 1;
                                    }
                                    // Seed detector from stepped field state.
                                    let mut det_cfg = barefoc_core::motor::BemfConfig::default();
                                    det_cfg.timing_advance_deg = 25.0;
                                    // Handover at ~500+ elec rad/s after the open-loop
                                    // trap ramp: BEMF diff peaks at >90 mV there, well
                                    // above quantization/hysteresis. Default 20 mV
                                    // hysteresis never triggers at stepped-phase speeds.
                                    det_cfg.hysteresis_v = 0.003;
                                    det_cfg.bemf_timeout_us = 80_000;
                                    det_cfg.filter_samples = 10;
                                    det_cfg.blanking_fraction = 0.5;
                                    det_cfg.csa_demag_arming_enabled = false;
                                    let mut det = barefoc_core::motor::BemfZeroCrossDetector::new(det_cfg);
                                    // Seed sector from the stepped field angle (known
                                    // exactly; rotor lag is a fraction of a sector while
                                    // tracking). Encoder seeding would need the unknown
                                    // magnet alignment offset and mis-seeds randomly.
                                    let sector0 = (((ea_last / core::f32::consts::FRAC_PI_3) + 0.5) as i32)
                                        .rem_euclid(6) as u8;
                                    // Phase 2: open-loop trapezoidal ramp (AM32-style
                                    // pre-BEMF acceleration) with encoder-gated sector
                                    // advance (development aid): the field clock advances
                                    // only once the measured rotor has followed the
                                    // previous sector (30 ms timeout per sector), so the
                                    // rotor is guaranteed aligned with the field sector
                                    // at every advance and at handover. The interval
                                    // between gated advances ramps 20 ms -> 2.2 ms as
                                    // tracking is confirmed over 10-sector windows.
                                    // Detector runs in shadow throughout (trap drive
                                    // really floats the phase) and is NOT re-seeded.
                                    let oo_start = barefoc_core::common::time::Clock::now_us(clock);
                                    det.reset(sector0, dir_step > 0.0, oo_start as u64, 20_000);
                                    let oo_dur = (dur_s * 0.35).clamp(3.0, 15.0);
                                    let mut oo_count: i32 = sector0 as i32;
                                    let mut oo_interval_us: u64 = 20_000;
                                    let mut oo_next_us: u64 = oo_start as u64 + oo_interval_us;
                                    let mut frac_oo = 0.0f32;
                                    let mut oo_last_enc_pos = {
                                        use barefoc_core::traits::sensor::Sensor as _;
                                        encoder.update(clock);
                                        encoder.get_angle()
                                    };
                                    let mut oo_last_enc_us: u32 = barefoc_core::common::time::Clock::now_us(clock);
                                    let mut oo_rotor_sum = 0.0f32;
                                    let mut oo_prev_zc = 0u32;
                                    // Open-loop BEMF trace at ramp top (reviewer §4):
                                    // 64 samples, then stop before BEMF loop entry.
                                    let mut trace_n = 0u32;
                                    let mut trace_tick = 0u32;
                                    let mut trace_prev_zc = 0u32;
                                    let mut skip_bemf = false;
                                    let mut oo_anchor_pos = oo_last_enc_pos;
                                    let mut oo_anchor_count: i32 = oo_count;
                                    loop {
                                        let now_us = barefoc_core::common::time::Clock::now_us(clock);
                                        let el = now_us.saturating_sub(oo_start) as f32 * 1.0e-6;
                                        if el >= oo_dur * 2.0 || frac_oo >= 1.0 { break; }
                                        // Accumulate unwrapped rotor motion (elec, field dir).
                                        if now_us.saturating_sub(oo_last_enc_us) >= 1_000 {
                                            use barefoc_core::traits::sensor::Sensor as _;
                                            encoder.update(clock);
                                            let pos = encoder.get_angle();
                                            let mut dpos = pos - oo_last_enc_pos;
                                            while dpos > core::f32::consts::PI { dpos -= core::f32::consts::TAU; }
                                            while dpos < -core::f32::consts::PI { dpos += core::f32::consts::TAU; }
                                            // Positive when tracking: dpos sign = vel sign,
                                            // dir_step = sdir*vel sign -> multiply by sdir.
                                            oo_rotor_sum += dpos * pole_pairs * dir_step * sdir;
                                            oo_last_enc_pos = pos;
                                            oo_last_enc_us = now_us;
                                        }
                                        let gate_open = oo_rotor_sum > 0.8 * core::f32::consts::FRAC_PI_3;
                                        let timed_out = now_us as u64 >= oo_next_us + 30_000;
                                        if now_us as u64 >= oo_next_us && (gate_open || timed_out) {
                                            oo_count += if dir_step > 0.0 { 1 } else { -1 };
                                            oo_rotor_sum = 0.0;
                                            oo_interval_us = (20_000.0 + (2_200.0 - 20_000.0) * frac_oo) as u64;
                                            oo_next_us = now_us as u64 + oo_interval_us;
                                            if (oo_count - oo_anchor_count).abs() >= 10 {
                                                use barefoc_core::traits::sensor::Sensor as _;
                                                encoder.update(clock);
                                                let pos = encoder.get_angle();
                                                let mut dpos = pos - oo_anchor_pos;
                                                while dpos > core::f32::consts::PI { dpos -= core::f32::consts::TAU; }
                                                while dpos < -core::f32::consts::PI { dpos += core::f32::consts::TAU; }
                                                let rotor_elec_delta = dpos * pole_pairs * dir_step * sdir;
                                                let field_delta = 10.0 * core::f32::consts::FRAC_PI_3;
                                                if rotor_elec_delta > 0.6 * field_delta {
                                                    frac_oo = (frac_oo + 0.05).clamp(0.0, 1.0);
                                                }
                                                rprintln!("[AM32] oo frac={} field={} rotor_delta={} det_sec={} zc={} zc_d={}",
                                                    frac_oo,
                                                    (core::f32::consts::FRAC_PI_3 / (oo_interval_us as f32 * 1.0e-6)) as i32,
                                                    rotor_elec_delta as i32,
                                                    det.sector(),
                                                    det.zc_count(),
                                                    det.zc_count().saturating_sub(oo_prev_zc));
                                                oo_prev_zc = det.zc_count();
                                                oo_anchor_pos = pos;
                                                oo_anchor_count = oo_count;
                                            }
                                        }
                                        let oo_sector = oo_count.rem_euclid(6);
                                        let out = barefoc_core::motor::SensorlessOutput {
                                            state: barefoc_core::motor::SensorlessState::BemfClosedLoop,
                                            modulation: barefoc_core::motor::enums::FOCModulationType::Trapezoid_120,
                                            phases_enabled: true,
                                            electrical_angle: (oo_sector as f32) * core::f32::consts::FRAC_PI_3,
                                            uq: 1.2 * dir_step,
                                            ud: 0.0,
                                            sector: oo_sector as u8,
                                            estimated_elec_velocity_rad_s: dir_step * (core::f32::consts::FRAC_PI_3 / (oo_interval_us as f32 * 1.0e-6)),
                                        };
                                        barefoc_core::motor::drive_sensorless_output(&mut driver, &out);
                                        low_side_adc.set_injected_phx(
                                            [0usize, 2, 1, 0, 2, 1][(oo_sector % 6) as usize] as u8,
                                        );
                                        if let Some(s) = low_side_adc.wait_sample(20_000) {
                                            // Shadow-feed the detector with the FIELD's
                                            // floating phase (trap drive really floats it):
                                            // if the rotor tracks the field clock, ZCs land
                                            // in the expected sector/edge and the detector
                                            // stays aligned without any re-seeding.
                                            let fi = [0usize, 2, 1, 0, 2, 1][(oo_sector % 6) as usize];
                                            // Pair mode: s.common_v is the same-instant
                                            // COMMON paired with s.ph_v[fi].
                                            let common_v = s.common_v;
                                            let now_u = barefoc_core::common::time::Clock::now_us(clock);
                                            let _ = det.update_sample_with_current(now_u as u64, Some((s.ph_v[fi], common_v)), Some(s.i_float_a));
                                            trace_tick += 1;
                                            if frac_oo > 0.9 && trace_n < 64 && trace_tick % 15 == 0 {
                                                let fired = det.zc_count() > trace_prev_zc;
                                                trace_prev_zc = det.zc_count();
                                                let exp_rising = matches!(
                                                    barefoc_core::motor::sector_expected_edge(oo_sector as u8, dir_step > 0.0),
                                                    barefoc_core::motor::BemfEdge::Rising
                                                );
                                                let mt_el = barefoc_core::math::normalize_angle(
                                                    oo_last_enc_pos * pole_pairs,
                                                );
                                                rprintln!("[TRACE] n={} fsec={} phf={} cm={} df={} df2={} expR={} arm={} fired={} mt_el={}",
                                                    trace_n, oo_sector,
                                                    (s.ph_float_v * 1000.0) as i32,
                                                    (s.common_v * 1000.0) as i32,
                                                    ((s.ph_float_v - s.common_v) * 1000.0) as i32,
                                                    ((s.ph_float_v - common_v) * 1000.0) as i32,
                                                    exp_rising as i32, det.zc_armed() as i32, fired as i32,
                                                    mt_el.to_degrees() as i32);
                                                if (trace_rec.count as usize) < 64 {
                                                    let idx = trace_rec.count as usize;
                                                    trace_rec.entries[idx] = TraceSnap {
                                                        fsec: oo_sector as i16,
                                                        phf_mv: (s.ph_float_v * 1000.0) as i16,
                                                        cm_mv: (common_v * 1000.0) as i16,
                                                        df_mv: ((s.ph_float_v - s.common_v) * 1000.0) as i16,
                                                        df2_mv: ((s.ph_float_v - common_v) * 1000.0) as i16,
                                                        exp_r: exp_rising as i16,
                                                        arm: det.zc_armed() as i16,
                                                        fired: fired as i16,
                                                        mt_el_deg: mt_el.to_degrees() as i16,
                                                    };
                                                    trace_rec.count += 1;
                                                }
                                                trace_n += 1;
                                                if trace_n >= 64 {
                                                    skip_bemf = true;
                                                }
                                            }
                                        }
                                        if skip_bemf { break; }
                                    }
                                    // Fresh seed at ramp end: sector = field sector (rotor
                                    // encoder-gated into sync), interval = true field
                                    // interval. (Warm shadow transfer tried 2026-12-09:
                                    // shadow interval EMA was stale at 17.2 ms vs field
                                    // 3.09 ms — blanking lockout — so fresh seed wins.)
                                    det_cfg.bemf_timeout_us = (oo_interval_us as u32 * 7).max(25_000);
                                    let field_sector = oo_count.rem_euclid(6);
                                    let shadow_int = det.commutation_interval_us() as i32;
                                    let det_zc_at_handover = det.zc_count();
                                    let mut det = barefoc_core::motor::BemfZeroCrossDetector::new(det_cfg);
                                    let now_end = barefoc_core::common::time::Clock::now_us(clock) as u64;
                                    det.reset(field_sector as u8, dir_step > 0.0, now_end, oo_interval_us as u32);
                                    let sec_off = (det.sector() as i32 - field_sector).rem_euclid(6);
                                    rprintln!("[AM32] open-loop done count={} field_sec={} det_sec={} off={} interval={}us shadow_zc={} shadow_int={}us -> BEMF loop tgt={}",
                                        oo_count, field_sector, det.sector(), sec_off, oo_interval_us, det_zc_at_handover, shadow_int, target_elec as i32);
                                    if skip_bemf {
                                        rprintln!("[AM32] trace complete; stopping before BEMF loop");
                                    }
                                    if !skip_bemf {
                                    // Phase 2: BEMF zero-crossing commutation.
                                    // Bumpless entry: ramp drove uq=1.2*dir_step; match it
                                    // so tick 1 of the BEMF loop has no torque dip.
                                    let mut uq_pi = 1.2 * dir_step;
                                    let mut tick_a = 0u32;
                                    let mut enc_prev_us_a: u32 = 0;
                                    let mut enc_prev_pos_a = 0.0f32;
                                    let mut mt_vel_a = 0.0f32;
                                    let mut faulted = false;
                                    let mut n_ok = 0u32;
                                    let mut n_blind = 0u32;
                                    let mut last_ph_v_a = [0.0f32; 3];
                                    let mut last_common_a = 0.0f32;
                                    let mut last_ph_float_a = 0.0f32;
                                    loop {
                                        let now_us = barefoc_core::common::time::Clock::now_us(clock);
                                        if now_us.saturating_sub(t_start) as f32 * 1.0e-6 > dur_s { break; }
                                        let phys_sector = (det.sector() as i32 - sec_off).rem_euclid(6) as u8;
                                        let fi_aim = match barefoc_core::motor::sector_floating_phase(phys_sector) {
                                            barefoc_core::motor::FloatingPhase::PhaseA => 0u8,
                                            barefoc_core::motor::FloatingPhase::PhaseB => 1u8,
                                            _ => 2u8,
                                        };
                                        low_side_adc.set_injected_phx(fi_aim);
                                        if let Some(s) = low_side_adc.wait_sample(20_000) {
                                            last_ph_float_a = s.ph_float_v;
                                            // Voltage feed from the regular OC5 frame slot
                                            // (quiet mid-ramp instant; injected slot at the
                                            // TRGO peak sits on the switching edge and
                                            // self-triggers). i_float_a still comes from
                                            // the aimed injected slot for demag arming.
                                            let fi = fi_aim as usize;
                                            // Coherent pair feed (regular_bemf_pair):
                                            // s.ph_v[fi] and s.common_v were converted
                                            // back-to-back on the same OC5 (PWM_ON
                                            // center) trigger — mid-rail, no V0 clipping,
                                            // no rotated-frame COMMON spikes.
                                            let common_v = s.common_v;
                                            last_ph_v_a = s.ph_v;
                                            last_common_a = common_v;
                                            let ev = det.update_sample_with_current(now_us as u64, Some((s.ph_v[fi], common_v)), Some(s.i_float_a));
                                            match ev {
                                                barefoc_core::motor::BemfStepEvent::Commutated { zc_valid: true, .. } => { n_ok += 1; }
                                                barefoc_core::motor::BemfStepEvent::BlindCommutated { .. } => { n_blind += 1; }
                                                barefoc_core::motor::BemfStepEvent::Fault(_) => {
                                                    faulted = true;
                                                    break;
                                                }
                                                _ => {}
                                            }
                                            let est_vel = det.estimated_electrical_velocity();
                                            let est_clamped = est_vel.clamp(
                                                f32::min(0.0, target_elec * 1.3),
                                                f32::max(0.0, target_elec * 1.3),
                                            );
                                            let verr = target_elec - est_clamped;
                                            uq_pi = (uq_pi + 0.0005 * verr * 50e-6).clamp(-2.5, 2.5);
                                            let uq_cmd = (0.0003 * verr + uq_pi).clamp(-2.5, 2.5);
                                            let out = barefoc_core::motor::SensorlessOutput {
                                                state: barefoc_core::motor::SensorlessState::BemfClosedLoop,
                                                modulation: barefoc_core::motor::enums::FOCModulationType::Trapezoid_120,
                                                phases_enabled: true,
                                                electrical_angle: (phys_sector as f32) * core::f32::consts::FRAC_PI_3,
                                                uq: uq_cmd,
                                                ud: 0.0,
                                                sector: phys_sector,
                                                estimated_elec_velocity_rad_s: est_vel,
                                            };
                                            barefoc_core::motor::drive_sensorless_output(&mut driver, &out);
                                            // 1 ms-cadence encoder velocity (print-cadence
                                            // sampling aliases badly at these speeds).
                                            if now_us.saturating_sub(enc_prev_us_a) >= 1_000 {
                                                use barefoc_core::traits::sensor::Sensor as _;
                                                encoder.update(clock);
                                                let pos = encoder.get_angle();
                                                if enc_prev_us_a != 0 {
                                                    let dt_s = (now_us - enc_prev_us_a) as f32 * 1.0e-6;
                                                    let mut dpos = pos - enc_prev_pos_a;
                                                    if dpos > core::f32::consts::PI { dpos -= core::f32::consts::TAU; }
                                                    if dpos < -core::f32::consts::PI { dpos += core::f32::consts::TAU; }
                                                    mt_vel_a = mt_vel_a * 0.8 + (dpos / dt_s) * 0.2;
                                                }
                                                enc_prev_us_a = now_us;
                                                enc_prev_pos_a = pos;
                                            }
                                            tick_a += 1;
                                            if tick_a % 2000 == 0 || tick_a == 100 {
                                                use barefoc_core::traits::sensor::Sensor as _;
                                                encoder.update(clock);
                                                let pos = encoder.get_angle();
                                                if enc_prev_us_a != 0 && now_us > enc_prev_us_a {
                                                    let dt_s = (now_us - enc_prev_us_a) as f32 * 1.0e-6;
                                                    let mut dpos = pos - enc_prev_pos_a;
                                                    if dpos > core::f32::consts::PI { dpos -= core::f32::consts::TAU; }
                                                    if dpos < -core::f32::consts::PI { dpos += core::f32::consts::TAU; }
                                                    mt_vel_a = mt_vel_a * 0.92 + (dpos / dt_s) * 0.08;
                                                }
                                                enc_prev_us_a = now_us;
                                                enc_prev_pos_a = pos;
                                                let mt_el = barefoc_core::math::normalize_angle(pos * pole_pairs);
                                                let mut e_err = (sdir * out.electrical_angle) - mt_el;
                                                if e_err > core::f32::consts::PI { e_err -= core::f32::consts::TAU; }
                                                if e_err < -core::f32::consts::PI { e_err += core::f32::consts::TAU; }
                                                rprintln!("[AM32] sec={} west={} mt_rpm={} err={} uq={}mV zc={} ok={} blind={} ph={}cm={}df={}",
                                                    out.sector, est_vel as i32,
                                                    (mt_vel_a * 30.0 / core::f32::consts::PI) as i32,
                                                    e_err.to_degrees() as i32, (out.uq * 1000.0) as i32,
                                                    det.zc_count(), n_ok, n_blind,
                                                    (last_ph_float_a * 1000.0) as i32,
                                                    (last_common_a * 1000.0) as i32,
                                                    ((last_ph_float_a - last_common_a) * 1000.0) as i32);
                                            }
                                        }
                                    }
                                    if faulted {
                                        rprintln!("[AM32] BEMF desync fault ticks={} zc={} interval={}us sec={}",
                                            tick_a, det.zc_count(), det.commutation_interval_us() as i32, det.sector());
                                    }
                                    } // !skip_bemf
                                    driver.disable();
                                    rprintln!("[AM32] done");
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
                                            // Measure the sign between the drive's
                                            // alpha->beta rotation and the encoder's
                                            // mechanical direction. Swapped phases or
                                            // a reversed encoder otherwise make a
                                            // positive E<vel> drive the rotor backwards.
                                            if dir_sign_auto {
                                                use barefoc_core::traits::sensor::Sensor as _;
                                                let va = (voltage_limit * 0.5).min(0.8);
                                                barefoc_core::motor::drive_alpha_beta_voltage(
                                                    &mut driver, va, 0.0,
                                                );
                                                embassy_time::Timer::after_millis(250).await;
                                                encoder.update(clock);
                                                let a0 = encoder.get_angle();
                                                barefoc_core::motor::drive_alpha_beta_voltage(
                                                    &mut driver, 0.0, va,
                                                );
                                                embassy_time::Timer::after_millis(250).await;
                                                encoder.update(clock);
                                                let a1 = encoder.get_angle();
                                                let mut da = a1 - a0;
                                                if da > core::f32::consts::PI {
                                                    da -= core::f32::consts::TAU;
                                                } else if da < -core::f32::consts::PI {
                                                    da += core::f32::consts::TAU;
                                                }
                                                dir_sign = if da >= 0.0 { 1.0 } else { -1.0 };
                                                sensorless.set_direction_sign(dir_sign);
                                                rprintln!(
                                                    "[CMD] dir_sign={} da={}deg",
                                                    dir_sign as i32,
                                                    da.to_degrees() as i32
                                                );
                                            }
                                            sensorless.reset();
                                            sensorless.align_ticks = 40_000; // 2 s at 20 kHz: let a geared/cogging rotor settle onto the field
                                            wait_misses = 0;
                                            enc_prev_us = 0;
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
                    // Encoder update at 100 Hz: keeps full-rotation tracking and
                    // velocity valid at high mech speed without loading every
                    // FOC tick with an SPI transaction. Delta over ~10 ms at
                    // 100 rad/s mech is ~1 rad < pi, so no aliasing.
                    if tick % 10 == 0 {
                        use barefoc_core::traits::sensor::Sensor as _;
                        encoder.update(clock);
                        let now_us = barefoc_core::common::time::Clock::now_us(clock);
                        let pos = encoder.get_angle();
                        if enc_prev_us != 0 && now_us > enc_prev_us {
                            let dt_s = (now_us - enc_prev_us) as f32 * 1.0e-6;
                            let mut dpos = pos - prev_mot_pos;
                            if dpos > core::f32::consts::PI {
                                dpos -= core::f32::consts::TAU;
                            } else if dpos < -core::f32::consts::PI {
                                dpos += core::f32::consts::TAU;
                            }
                            mot_vel = mot_vel * 0.92 + (dpos / dt_s) * 0.08;
                        }
                        enc_prev_us = now_us;
                        prev_mot_pos = pos;
                    }
                    for _ in 0..20u32 {
                        if let Some(s) = low_side_adc.wait_sample(20_000) {
                            last_i_ab = s.i_ab;
                            last_i_abc = s.i_abc;
                            last_bemf = (s.ph_float_v, s.common_v, s.i_float_a);
                            last_ph_v = s.ph_v;
                            last_vbus = s.v_bus;
                        } else {
                            wait_misses += 1;
                        }
                        // NOTE: measured phase voltages are only valid once the regular
                        // frame is sampled during the active vector (not V7 all-high).
                        // Until then, drive the observer from the commanded u_ab.
                        let _ = last_ph_v;
                        last_est = sensorless.step_ortega_if(
                            &mut driver,
                            target_elec_vel,
                            v_phase_max,
                            last_i_ab,
                            supply_voltage,
                            50e-6,
                        );
                        // BEMF ZC is invalid inside SVPWM (no floating phase); only
                        // feed it when explicitly enabled for bench A/B testing.
                        if sensorless.ortega.config().bemf_svpwm_enabled {
                            sensorless.ortega.step_bemf(
                                barefoc_core::common::time::Clock::now_us(clock) as u64,
                                last_bemf.0,
                                last_bemf.1,
                                last_bemf.2,
                            );
                        }
                    }

                    if tick % 200 == 0 {
                        use barefoc_core::traits::sensor::Sensor as _;
                        // mot_pos/mot_vel already updated per-tick above.
                        let mot_pos = prev_mot_pos;
                        let mt_el_deg = barefoc_core::math::normalize_angle(mot_pos * pole_pairs).to_degrees() as i32;
                        let est_el_deg = barefoc_core::math::normalize_angle(last_est.electrical_angle).to_degrees() as i32;
                        let rpm_k = 30.0 / core::f32::consts::PI;
                        let ol_rpm_i = ((sensorless.ol_vel / pole_pairs) * dir_sign * rpm_k) as i32;
                        let est_rpm_i = ((last_est.electrical_velocity / pole_pairs) * dir_sign * rpm_k) as i32;
                        let mt_rpm_i = (mot_vel * rpm_k) as i32;
                        let iq_ma_i = (sensorless.last_iq * 1000.0) as i32;
                        let uq_mv_i = (sensorless.last_uq * 1000.0) as i32;
                        let conf_i = (last_est.lock_confidence * 100.0) as i32;
                        let diag = sensorless.ortega.diagnostics();
                        let act_mag_uwb_i = (diag.active_flux_magnitude_wb * 1.0e6) as i32;
                        let mag_conf_i = (diag.mag_confidence * 1000.0) as i32;
                        let vel_conf_i = (diag.vel_confidence * 1000.0) as i32;
                        let resid_mv_i = (diag.voltage_residual_v * 1000.0) as i32;
                        // Mechanical-equivalent estimated angle: observer works in
                        // the drive electrical frame (inverted when dir_sign=-1),
                        // encoder mt_el is mechanical-frame. Compare like-for-like.
                        let est_mech_deg = barefoc_core::math::normalize_angle(
                            dir_sign * last_est.electrical_angle,
                        )
                        .to_degrees() as i32;
                        let mut est_err_deg = est_mech_deg - mt_el_deg;
                        if est_err_deg > 180 {
                            est_err_deg -= 360;
                        } else if est_err_deg < -180 {
                            est_err_deg += 360;
                        }
                        if (flight.count as usize) < 64 {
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
                                act_mag_uwb: act_mag_uwb_i as i16,
                                mag_conf: mag_conf_i as i16,
                                vel_conf: vel_conf_i as i16,
                                resid_mv: resid_mv_i as i16,
                                est_err: est_err_deg as i16,
                                vbus_cv: (last_vbus * 100.0) as i16,
                            };
                            flight.count += 1;
                        }
                        rprintln!(
                            "[ORTEGA] est_el={} mt_el={} | ol_rpm={} est_rpm={} mt_rpm={} | i=({},{},{})mA id={} iq={} uq={}mV conf={} | act={}uWb mag={} vel={} res={}mV | bemf_sec={} zc={} err={} gate={} | est_err={} miss={} vbus={}mV",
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
                            act_mag_uwb_i,
                            mag_conf_i,
                            vel_conf_i,
                            resid_mv_i,
                            diag.bemf_sector_angle_rad.to_degrees() as i32,
                            diag.bemf_zc_count as i32,
                            diag.bemf_angle_error_rad.to_degrees() as i32,
                            diag.bemf_gate_ok as i32,
                            est_err_deg,
                            wait_misses as i32,
                            (last_vbus * 1000.0) as i32,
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
