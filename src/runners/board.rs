use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use barefoc_core::control_table::ControlTable;
pub use barefoc_core::current_sense::dc::DcCurrentSense;
use barefoc_core::kinematics::{
    CoupledDifferential, DynamicTransmission, EccentricCam, FourBarBranch, FourBarLinkage,
    KinematicsConfig, LinearGear, LutTransmission,
};
use barefoc_core::motor::dc::DCMotor;
use barefoc_core::traits::adc::AdcPin;
use barefoc_drivers::comms::registers::{RegisterError, RegisterId, RegisterValue};
use barefoc_drivers::comms::RegisterBridge;
use barefoc_stm32::stm32h5::flash_storage::MAX_FLASH_LUT_POINTS;
use barefoc_stm32::stm32h5::H5FlashStorage;
use embassy_stm32::adc::{Adc, SampleTime};
use embassy_stm32::i2c::{I2c, Master};
use embassy_stm32::mode::Blocking;
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::blocking_mutex::Mutex;

#[cfg(not(all(bus_i2c, feature = "stm32h5")))]
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::{Duration, Instant};

#[cfg(has_dc)]
use crate::bsp::embassy_bsp::DcChannelDriver;
#[cfg(has_dc)]
use crate::bsp::embassy_bsp::{BspAdcPin, VbusAdcPeripheral};
use crate::bsp::{N_JOINTS, N_MOTORS, N_SENSORS};

pub static TMAG_DETECTED: AtomicBool = AtomicBool::new(false);
pub static SAVE_CONFIG_REQUESTED: AtomicBool = AtomicBool::new(false);
pub static SCAN_SENSORS_REQUESTED: AtomicBool = AtomicBool::new(false);
pub static SCAN_RESULTS_DIRTY: AtomicBool = AtomicBool::new(false);
pub static SENSOR_PROXY_REQUESTED: AtomicBool = AtomicBool::new(false);
pub static SENSOR_PROXY_RESULT_DIRTY: AtomicBool = AtomicBool::new(false);
pub static I3C_TARGET_ALIVE: AtomicBool = AtomicBool::new(false);
pub static I3C2_BUS_HEALTHY: AtomicBool = AtomicBool::new(true);
pub static HOST_BUS_SEEN: AtomicBool = AtomicBool::new(false);
pub static HOST_BUS_LAST_MS: AtomicU32 = AtomicU32::new(0);
pub static BOOT_GUARD_CLEARED: AtomicBool = AtomicBool::new(false);
pub static RW_SYNC_NEEDED: AtomicBool = AtomicBool::new(false);
/// Set by an EXTI fault task when a gate-driver fault edge is observed.
pub static FAULT_LATCHED: AtomicBool = AtomicBool::new(false);

/// Lock-free hot-path setpoint/telemetry sample shared with interrupt readers.
///
/// Uses per-motor seqlocks (see `barefoc_core::common::hot_state`) so the FOC
/// loop can publish without entering a global critical section. Slow
/// configuration remains under [`SHARED_DC`] / [`SHARED_CONTROL_TABLE`].
pub use barefoc_core::common::hot_state::{HotSnapshot, HotState};
pub static HOT_STATE: HotState<N_MOTORS> = HotState::new();

pub static GLOBAL_STORAGE: Mutex<
    ThreadModeRawMutex,
    RefCell<Option<H5FlashStorage<embassy_stm32::flash::Flash<'static, Blocking>>>>,
> = Mutex::new(RefCell::new(None));

#[cfg(all(bus_i2c, feature = "stm32h5"))]
pub struct Basepri1RawMutex;

#[cfg(all(bus_i2c, feature = "stm32h5"))]
unsafe impl embassy_sync::blocking_mutex::raw::RawMutex for Basepri1RawMutex {
    const INIT: Self = Self;
    fn lock<R>(&self, f: impl FnOnce() -> R) -> R {
        let prev = cortex_m::register::basepri::read();
        // Mask P1+ (TIM7 service_once + TIM6) while leaving P0 (I2C2_EV/ER)
        // unmasked so NOSTRETCH byte pumping is never blocked.
        if prev == 0 || prev > 0x10 {
            unsafe { cortex_m::register::basepri::write(0x10) };
        }
        let out = f();
        unsafe { cortex_m::register::basepri::write(prev) };
        out
    }
}

#[cfg(all(bus_i2c, feature = "stm32h5"))]
pub type HostBusRawMutex = Basepri1RawMutex;
#[cfg(not(all(bus_i2c, feature = "stm32h5")))]
pub type HostBusRawMutex = CriticalSectionRawMutex;

pub static SHARED_CONTROL_TABLE: Mutex<HostBusRawMutex, RefCell<ControlTable>> =
    Mutex::new(RefCell::new(ControlTable::empty()));

pub const DEFAULT_COMM_ADDRESS: u8 = match crate::bsp::COMM_ADDRESS {
    Some(addr) => addr,
    None => crate::bsp::DEFAULT_NODE_ID,
};
pub static ACTIVE_NODE_ID: AtomicU8 = AtomicU8::new(DEFAULT_COMM_ADDRESS);

/// Clamps a runtime coupling mask to non-overlapping 2-DOF pairs for `N_MOTORS`.
pub(crate) const fn clamp_coupling_mask(mask: u8) -> u8 {
    barefoc_core::control_table::clamp_coupling_mask_for_motors(mask, N_MOTORS)
}

/// Default runtime [`MotorType`](barefoc_core::control_table::MotorType) for
/// a driver slot, derived from its BSP topology (falling back to the first
/// capable type in BLDC → DC → Stepper order).
fn driver_slot_default_motor_type(
    topology: &str,
    capable_motor_mask: u16,
) -> barefoc_core::control_table::MotorType {
    use barefoc_core::control_table::MotorType;
    let preferred = if topology.eq_ignore_ascii_case("stepper") {
        MotorType::Stepper
    } else if topology.eq_ignore_ascii_case("h_bridge") {
        MotorType::Dc
    } else {
        MotorType::Bldc
    };
    if capable_motor_mask & preferred.bit() != 0 {
        return preferred;
    }
    for ty in [MotorType::Bldc, MotorType::Dc, MotorType::Stepper] {
        if capable_motor_mask & ty.bit() != 0 {
            return ty;
        }
    }
    MotorType::None
}

/// Seed driver-slot capability metadata (capable-motor mask, lock state,
/// half-bridge count, default `MotorType`) from generated
/// `DRIVER_SLOT_METAS` into `table` — the driver-slot analogue of the
/// `SENSOR_SLOTS` seeding in `load_boot_config`. Hardware-only presets
/// (`drv8311h`, `drv8411a`, `generic_*`) arrive here as one shared generic
/// half-bridge stage; dedicated STEP/DIR silicon arrives locked.
pub fn seed_driver_slots(table: &mut ControlTable) {
    for (slot_idx, meta) in crate::bsp::DRIVER_SLOT_METAS.iter().take(4).enumerate() {
        let default_type = driver_slot_default_motor_type(meta.topology, meta.capable_motor_mask);
        table.configure_driver_slot(
            slot_idx,
            default_type,
            meta.capable_motor_mask,
            meta.runtime_configurable,
            meta.half_bridge_count,
        );
    }
}

/// Parses a decimal or `0x`-prefixed coupling mask argument from ASCII commands.
pub(crate) fn parse_coupling_mask_arg(raw: &str) -> Option<u8> {
    let trimmed = raw.trim();
    let value = trimmed
        .strip_prefix("0x")
        .or_else(|| trimmed.strip_prefix("0X"))
        .unwrap_or(trimmed);
    u8::from_str_radix(value, if trimmed.len() != value.len() { 16 } else { 10 }).ok()
}

// ---------------------------------------------------------------------------
// Soft-Reset Mailbox (0x2000_7FE0..0x2000_7FFF) & BareBoot Synchronization
// ---------------------------------------------------------------------------

#[allow(unused_imports)]
pub use barefoc_stm32::bootloader::{
    crc32_ieee as calculate_crc32, derive_uid_node_id, read_soft_reset_mailbox,
    write_soft_reset_mailbox, SoftResetMailbox, REQUEST_APP, REQUEST_BOOTLOADER, REQUEST_CANBOOT,
    REQUEST_START_APP,
};
#[allow(unused_imports)]
pub use barefoc_stm32::SOFT_RESET_MAILBOX_ADDR;

// ---------------------------------------------------------------------------
// System Clock (canonical definition lives in crate::hal)
// ---------------------------------------------------------------------------
pub use crate::hal::EmbassyClock;

pub static CLOCK: EmbassyClock = EmbassyClock;

// ---------------------------------------------------------------------------
// ADC1 Channel Multiplexer & AdcPin Adapter
// ---------------------------------------------------------------------------
#[cfg(has_dc)]
pub static GLOBAL_ADC: Mutex<
    embassy_sync::blocking_mutex::raw::ThreadModeRawMutex,
    RefCell<Option<Adc<'static, VbusAdcPeripheral, Blocking>>>,
> = Mutex::new(RefCell::new(None));

#[cfg(has_dc)]
pub struct Stm32AdcPin {
    pin: BspAdcPin,
    sample_time: SampleTime,
}

#[cfg(has_dc)]
impl Stm32AdcPin {
    pub fn new(pin: BspAdcPin, sample_time: SampleTime) -> Self {
        Self { pin, sample_time }
    }
}

#[cfg(has_dc)]
impl AdcPin for Stm32AdcPin {
    fn read(&mut self) -> u16 {
        let mut sum: u32 = 0;
        const SAMPLES: u32 = 8;
        GLOBAL_ADC.lock(|cell| {
            // Non-panicking borrow: a contention/corruption here must never
            // panic-reset the app during init (observed on hardware: plain
            // borrow_mut at first assign panicked -> failsafe -> bootloader
            // loop). Degrade to a zero reading instead.
            if let Ok(mut cell) = cell.try_borrow_mut() {
                if let Some(ref mut adc) = *cell {
                    for _ in 0..SAMPLES {
                        sum += self.pin.read_blocking(adc, self.sample_time) as u32;
                    }
                }
            }
        });
        (sum / SAMPLES) as u16
    }
}

#[cfg(has_dc)]
pub fn read_internal_temperature() -> f32 {
    let mut sum: u32 = 0;
    const SAMPLES: u32 = 4;
    GLOBAL_ADC.lock(|cell| {
        if let Ok(mut cell) = cell.try_borrow_mut() {
            if let Some(ref mut adc) = *cell {
                let mut temp_ch = adc.enable_temperature();
                for _ in 0..SAMPLES {
                    sum += adc.blocking_read(&mut temp_ch, SampleTime::Cycles65) as u32;
                }
            }
        }
    });
    let avg = (sum / SAMPLES) as f32;
    let v_sense = (avg * 3.3) / 4095.0;
    ((v_sense - 0.70) / 0.0025) + 25.0
}

// ---------------------------------------------------------------------------
// Shared Servo State & RegisterBridge
// ---------------------------------------------------------------------------
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct SharedServoState(pub barefoc_core::kinematics::SharedServoState);

impl core::ops::Deref for SharedServoState {
    type Target = barefoc_core::kinematics::SharedServoState;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl core::ops::DerefMut for SharedServoState {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

/// Board runtime defaults for the generic servo state.
pub const fn shared_servo_defaults() -> barefoc_core::kinematics::SharedServoDefaults {
    barefoc_core::kinematics::SharedServoDefaults {
        pid_angle_p: crate::bsp::RUNTIME_DEFAULTS.pid_angle_p,
        pid_velocity_p: crate::bsp::RUNTIME_DEFAULTS.pid_velocity_p,
        pid_velocity_i: crate::bsp::RUNTIME_DEFAULTS.pid_velocity_i,
        pid_velocity_d: crate::bsp::RUNTIME_DEFAULTS.pid_velocity_d,
        voltage_limit: crate::bsp::DEFAULT_VOLTAGE_LIMIT,
        current_limit: crate::bsp::DEFAULT_CURRENT_LIMIT,
        velocity_limit: crate::bsp::DEFAULT_VELOCITY_LIMIT,
    }
}

impl RegisterBridge for SharedServoState {
    fn read_reg(&self, id: RegisterId) -> Result<RegisterValue, RegisterError> {
        if let Ok(val) = barefoc_drivers::comms::bridge::read_servo_register(&self.0, id) {
            return Ok(val);
        }
        match id {
            RegisterId::NumMotors => Ok(RegisterValue::U8(N_MOTORS as u8)),
            RegisterId::MotorAddress => Ok(RegisterValue::U8(ACTIVE_NODE_ID.load(Ordering::Relaxed))),
            RegisterId::TransmissionType
            | RegisterId::GearRatio
            | RegisterId::BacklashDelta
            | RegisterId::OmegaThresh
            | RegisterId::TorsionalStiffness
            | RegisterId::JointOffsetAlpha
            | RegisterId::JointOffsetBeta
            | RegisterId::JointTargetAlpha
            | RegisterId::JointTargetBeta
            | RegisterId::JointAngleAlpha
            | RegisterId::JointAngleBeta
            | RegisterId::JointVelocityAlpha
            | RegisterId::JointVelocityBeta
            | RegisterId::OuterDownsample
            | RegisterId::OuterPidAlpha_P
            | RegisterId::OuterPidAlpha_I
            | RegisterId::OuterPidAlpha_D
            | RegisterId::OuterPidAlpha_Lim
            | RegisterId::OuterPidAlpha_Ramp
            | RegisterId::OuterPidBeta_P
            | RegisterId::OuterPidBeta_I
            | RegisterId::OuterPidBeta_D
            | RegisterId::OuterPidBeta_Lim
            | RegisterId::OuterPidBeta_Ramp
            | RegisterId::AdrcAlphaOmegaC
            | RegisterId::AdrcAlphaOmegaO
            | RegisterId::AdrcAlphaB0
            | RegisterId::AdrcAlphaLim
            | RegisterId::AdrcBetaOmegaC
            | RegisterId::AdrcBetaOmegaO
            | RegisterId::AdrcBetaB0
            | RegisterId::AdrcBetaLim
            | RegisterId::OuterControllerAlpha
            | RegisterId::OuterControllerBeta
            | RegisterId::DiffMatrix_T11
            | RegisterId::DiffMatrix_T12
            | RegisterId::DiffMatrix_T21
            | RegisterId::DiffMatrix_T22
            | RegisterId::LinkageL1
            | RegisterId::LinkageL2_L4
            | RegisterId::LutMotMin
            | RegisterId::LutMotMax
            | RegisterId::LutPoints
            | RegisterId::LutPointIndex
            | RegisterId::LutPointValue
            | RegisterId::LutStatus
            | RegisterId::BoundaryEnabled
            | RegisterId::HomingMode
            | RegisterId::BoundaryCenterAlpha
            | RegisterId::BoundaryCenterBeta
            | RegisterId::BoundaryMargin
            | RegisterId::BoundaryRayIndex
            | RegisterId::BoundaryRayRadius
            | RegisterId::Calib2DRayProgress
            | RegisterId::SensorProxyBus
            | RegisterId::SensorProxyTarget
            | RegisterId::SensorProxyTxLen
            | RegisterId::SensorProxyRxLen
            | RegisterId::SensorProxyData
            | RegisterId::SensorProxyCmd
            | RegisterId::SensorProxyStatus
            | RegisterId::SensorMagX
            | RegisterId::SensorMagY
            | RegisterId::SensorMagZ
            | RegisterId::SensorMagNorm => SHARED_DC.lock(|dc| {
                let s = dc.borrow();
                match id {
                    RegisterId::TransmissionType => Ok(RegisterValue::U8(s.kin.transmission_type)),
                    RegisterId::GearRatio => Ok(RegisterValue::Float(s.kin.gear_ratio)),
                    RegisterId::BacklashDelta => Ok(RegisterValue::Float(s.kin.backlash_delta)),
                    RegisterId::OmegaThresh => Ok(RegisterValue::Float(s.kin.omega_thresh)),
                    RegisterId::TorsionalStiffness => {
                        Ok(RegisterValue::Float(s.kin.torsional_stiffness))
                    }
                    RegisterId::JointOffsetAlpha => {
                        Ok(RegisterValue::Float(s.kin.joint_offset_alpha))
                    }
                    RegisterId::JointOffsetBeta => {
                        Ok(RegisterValue::Float(s.kin.joint_offset_beta))
                    }
                    RegisterId::JointTargetAlpha => Ok(RegisterValue::Float(
                        s.joint_targets.first().copied().unwrap_or(0.0) - s.kin.joint_offset_alpha,
                    )),
                    RegisterId::JointTargetBeta => Ok(RegisterValue::Float(
                        s.joint_targets.get(1).copied().unwrap_or(0.0) - s.kin.joint_offset_beta,
                    )),
                    RegisterId::JointAngleAlpha => Ok(RegisterValue::Float(
                        s.joint_angles.first().copied().unwrap_or(0.0) - s.kin.joint_offset_alpha,
                    )),
                    RegisterId::JointAngleBeta => Ok(RegisterValue::Float(
                        s.joint_angles.get(1).copied().unwrap_or(0.0) - s.kin.joint_offset_beta,
                    )),
                    RegisterId::JointVelocityAlpha => {
                        Ok(RegisterValue::Float(s.joint_velocities.first().copied().unwrap_or(0.0)))
                    }
                    RegisterId::JointVelocityBeta => {
                        Ok(RegisterValue::Float(s.joint_velocities.get(1).copied().unwrap_or(0.0)))
                    }
                    RegisterId::OuterDownsample => Ok(RegisterValue::U8(s.kin.outer_downsample)),
                    RegisterId::OuterPidAlpha_P => Ok(RegisterValue::Float(s.kin.outer_pid_alpha[0])),
                    RegisterId::OuterPidAlpha_I => Ok(RegisterValue::Float(s.kin.outer_pid_alpha[1])),
                    RegisterId::OuterPidAlpha_D => Ok(RegisterValue::Float(s.kin.outer_pid_alpha[2])),
                    RegisterId::OuterPidAlpha_Lim => {
                        Ok(RegisterValue::Float(s.kin.outer_pid_alpha[3]))
                    }
                    RegisterId::OuterPidAlpha_Ramp => {
                        Ok(RegisterValue::Float(s.kin.outer_pid_alpha[4]))
                    }
                    RegisterId::OuterPidBeta_P => Ok(RegisterValue::Float(s.kin.outer_pid_beta[0])),
                    RegisterId::OuterPidBeta_I => Ok(RegisterValue::Float(s.kin.outer_pid_beta[1])),
                    RegisterId::OuterPidBeta_D => Ok(RegisterValue::Float(s.kin.outer_pid_beta[2])),
                    RegisterId::OuterPidBeta_Lim => {
                        Ok(RegisterValue::Float(s.kin.outer_pid_beta[3]))
                    }
                    RegisterId::BoundaryEnabled => {
                        Ok(RegisterValue::U8(if s.kin.boundary_enabled { 1 } else { 0 }))
                    }
                    RegisterId::HomingMode => Ok(RegisterValue::U8(s.kin.homing_mode)),
                    RegisterId::BoundaryCenterAlpha => {
                        Ok(RegisterValue::Float(s.kin.boundary_center[0]))
                    }
                    RegisterId::BoundaryCenterBeta => {
                        Ok(RegisterValue::Float(s.kin.boundary_center[1]))
                    }
                    RegisterId::BoundaryMargin => Ok(RegisterValue::Float(s.kin.boundary_margin)),
                    RegisterId::BoundaryRayIndex => Ok(RegisterValue::U8(s.boundary_ray_index)),
                    RegisterId::BoundaryRayRadius => {
                        let idx = (s.boundary_ray_index as usize).min(MAX_FLASH_LUT_POINTS - 1);
                        Ok(RegisterValue::Float(s.kin.boundary_r_max[idx]))
                    }
                    RegisterId::Calib2DRayProgress => Ok(RegisterValue::U8(s.calib_2d_progress)),
                    RegisterId::OuterPidBeta_Ramp => {
                        Ok(RegisterValue::Float(s.kin.outer_pid_beta[4]))
                    }
                    RegisterId::AdrcAlphaOmegaC => Ok(RegisterValue::Float(s.kin.adrc_alpha[0])),
                    RegisterId::AdrcAlphaOmegaO => Ok(RegisterValue::Float(s.kin.adrc_alpha[1])),
                    RegisterId::AdrcAlphaB0 => Ok(RegisterValue::Float(s.kin.adrc_alpha[2])),
                    RegisterId::AdrcAlphaLim => Ok(RegisterValue::Float(s.kin.adrc_alpha[3])),
                    RegisterId::AdrcBetaOmegaC => Ok(RegisterValue::Float(s.kin.adrc_beta[0])),
                    RegisterId::AdrcBetaOmegaO => Ok(RegisterValue::Float(s.kin.adrc_beta[1])),
                    RegisterId::AdrcBetaB0 => Ok(RegisterValue::Float(s.kin.adrc_beta[2])),
                    RegisterId::AdrcBetaLim => Ok(RegisterValue::Float(s.kin.adrc_beta[3])),
                    RegisterId::OuterControllerAlpha => {
                        Ok(RegisterValue::U8(s.kin.outer_controller_alpha))
                    }
                    RegisterId::OuterControllerBeta => {
                        Ok(RegisterValue::U8(s.kin.outer_controller_beta))
                    }
                    RegisterId::DiffMatrix_T11 => Ok(RegisterValue::Float(s.kin.diff_matrix[0])),
                    RegisterId::DiffMatrix_T12 => Ok(RegisterValue::Float(s.kin.diff_matrix[1])),
                    RegisterId::DiffMatrix_T21 => Ok(RegisterValue::Float(s.kin.diff_matrix[2])),
                    RegisterId::DiffMatrix_T22 => Ok(RegisterValue::Float(s.kin.diff_matrix[3])),
                    RegisterId::LinkageL1 => Ok(RegisterValue::Float(s.kin.linkage_lengths[0])),
                    RegisterId::LinkageL2_L4 => Ok(RegisterValue::Float3([
                        s.kin.linkage_lengths[1],
                        s.kin.linkage_lengths[2],
                        s.kin.linkage_lengths[3],
                    ])),
                    RegisterId::LutMotMin => Ok(RegisterValue::Float(s.kin.lut_mot_min)),
                    RegisterId::LutMotMax => Ok(RegisterValue::Float(s.kin.lut_mot_max)),
                    RegisterId::LutPoints => Ok(RegisterValue::U16(s.kin.lut_points)),
                    RegisterId::LutPointIndex => Ok(RegisterValue::U16(s.lut_point_index)),
                    RegisterId::LutPointValue => {
                        let idx = (s.lut_point_index as usize).min(MAX_FLASH_LUT_POINTS - 1);
                        Ok(RegisterValue::Float(s.kin.lut_table[idx]))
                    }
                    RegisterId::LutStatus => Ok(RegisterValue::U8(0)),
                    RegisterId::SensorProxyBus => Ok(RegisterValue::U8(s.sensor_proxy.bus)),
                    RegisterId::SensorProxyTarget => Ok(RegisterValue::U8(s.sensor_proxy.target)),
                    RegisterId::SensorProxyTxLen => Ok(RegisterValue::U8(s.sensor_proxy.tx_len)),
                    RegisterId::SensorProxyRxLen => Ok(RegisterValue::U8(s.sensor_proxy.rx_len)),
                    RegisterId::SensorProxyData => {
                        Ok(RegisterValue::Bytes16(s.sensor_proxy.data))
                    }
                    RegisterId::SensorProxyCmd => Ok(RegisterValue::U8(s.sensor_proxy.cmd)),
                    RegisterId::SensorProxyStatus => Ok(RegisterValue::U8(s.sensor_proxy_status)),
                    RegisterId::SensorMagX => {
                        let sel = (s.selected_motor as usize).min(N_MOTORS.saturating_sub(1));
                        Ok(RegisterValue::Float(s.motors[sel].mag_x))
                    }
                    RegisterId::SensorMagY => {
                        let sel = (s.selected_motor as usize).min(N_MOTORS.saturating_sub(1));
                        Ok(RegisterValue::Float(s.motors[sel].mag_y))
                    }
                    RegisterId::SensorMagZ => {
                        let sel = (s.selected_motor as usize).min(N_MOTORS.saturating_sub(1));
                        Ok(RegisterValue::Float(s.motors[sel].mag_z))
                    }
                    RegisterId::SensorMagNorm => {
                        let sel = (s.selected_motor as usize).min(N_MOTORS.saturating_sub(1));
                        Ok(RegisterValue::Float(s.motors[sel].mag_norm))
                    }
                    _ => Err(RegisterError::InvalidPayload),
                }
            }),
            _ => Err(RegisterError::InvalidPayload),
        }
    }

    fn write_reg(&mut self, id: RegisterId, value: RegisterValue) -> Result<(), RegisterError> {
        if barefoc_drivers::comms::bridge::write_servo_register(&mut self.0, id, value.clone()).is_ok() {
            return Ok(());
        }
        match (id, value) {
            (RegisterId::MotorAddress, RegisterValue::U8(v)) => {
                if (0x08..=0x77).contains(&v) {
                    ACTIVE_NODE_ID.store(v, Ordering::Relaxed);
                }
                Ok(())
            }
            (id, value) => {
                SHARED_DC.lock(|dc| {
                    let mut s = dc.borrow_mut();
                    match (id, value) {
                        (RegisterId::TransmissionType, RegisterValue::U8(v)) => {
                            s.kin.transmission_type = v
                        }
                        (RegisterId::GearRatio, RegisterValue::Float(v)) => s.kin.gear_ratio = v,
                        (RegisterId::BacklashDelta, RegisterValue::Float(v)) => {
                            s.kin.backlash_delta = v
                        }
                        (RegisterId::OmegaThresh, RegisterValue::Float(v)) => {
                            s.kin.omega_thresh = v
                        }
                        (RegisterId::TorsionalStiffness, RegisterValue::Float(v)) => {
                            s.kin.torsional_stiffness = v
                        }
                        (RegisterId::JointOffsetAlpha, RegisterValue::Float(v)) => {
                            s.kin.joint_offset_alpha = v
                        }
                        (RegisterId::JointOffsetBeta, RegisterValue::Float(v)) => {
                            s.kin.joint_offset_beta = v
                        }
                        (RegisterId::JointTargetAlpha, RegisterValue::Float(v)) => {
                            let off = s.kin.joint_offset_alpha;
                            if let Some(t0) = s.joint_targets.get_mut(0) {
                                *t0 = v + off;
                            }
                        }
                        (RegisterId::JointTargetBeta, RegisterValue::Float(v)) => {
                            let off = s.kin.joint_offset_beta;
                            if let Some(t1) = s.joint_targets.get_mut(1) {
                                *t1 = v + off;
                            }
                        }
                        (RegisterId::OuterDownsample, RegisterValue::U8(v)) => {
                            s.kin.outer_downsample = v.max(1)
                        }
                        (RegisterId::OuterPidAlpha_P, RegisterValue::Float(v)) => {
                            s.kin.outer_pid_alpha[0] = v
                        }
                        (RegisterId::OuterPidAlpha_I, RegisterValue::Float(v)) => {
                            s.kin.outer_pid_alpha[1] = v
                        }
                        (RegisterId::OuterPidAlpha_D, RegisterValue::Float(v)) => {
                            s.kin.outer_pid_alpha[2] = v
                        }
                        (RegisterId::OuterPidAlpha_Lim, RegisterValue::Float(v)) => {
                            s.kin.outer_pid_alpha[3] = v
                        }
                        (RegisterId::OuterPidAlpha_Ramp, RegisterValue::Float(v)) => {
                            s.kin.outer_pid_alpha[4] = v
                        }
                        (RegisterId::OuterPidBeta_P, RegisterValue::Float(v)) => {
                            s.kin.outer_pid_beta[0] = v
                        }
                        (RegisterId::OuterPidBeta_I, RegisterValue::Float(v)) => {
                            s.kin.outer_pid_beta[1] = v
                        }
                        (RegisterId::OuterPidBeta_D, RegisterValue::Float(v)) => {
                            s.kin.outer_pid_beta[2] = v
                        }
                        (RegisterId::OuterPidBeta_Lim, RegisterValue::Float(v)) => {
                            s.kin.outer_pid_beta[3] = v
                        }
                        (RegisterId::OuterPidBeta_Ramp, RegisterValue::Float(v)) => {
                            s.kin.outer_pid_beta[4] = v
                        }
                        (RegisterId::AdrcAlphaOmegaC, RegisterValue::Float(v)) => {
                            s.kin.adrc_alpha[0] = v
                        }
                        (RegisterId::AdrcAlphaOmegaO, RegisterValue::Float(v)) => {
                            s.kin.adrc_alpha[1] = v
                        }
                        (RegisterId::AdrcAlphaB0, RegisterValue::Float(v)) => {
                            s.kin.adrc_alpha[2] = v
                        }
                        (RegisterId::AdrcAlphaLim, RegisterValue::Float(v)) => {
                            s.kin.adrc_alpha[3] = v
                        }
                        (RegisterId::AdrcBetaOmegaC, RegisterValue::Float(v)) => {
                            s.kin.adrc_beta[0] = v
                        }
                        (RegisterId::AdrcBetaOmegaO, RegisterValue::Float(v)) => {
                            s.kin.adrc_beta[1] = v
                        }
                        (RegisterId::AdrcBetaB0, RegisterValue::Float(v)) => {
                            s.kin.adrc_beta[2] = v
                        }
                        (RegisterId::AdrcBetaLim, RegisterValue::Float(v)) => {
                            s.kin.adrc_beta[3] = v
                        }
                        (RegisterId::OuterControllerAlpha, RegisterValue::U8(v)) => {
                            s.kin.outer_controller_alpha = v.min(1)
                        }
                        (RegisterId::OuterControllerBeta, RegisterValue::U8(v)) => {
                            s.kin.outer_controller_beta = v.min(1)
                        }
                        (RegisterId::DiffMatrix_T11, RegisterValue::Float(v)) => {
                            s.kin.diff_matrix[0] = v
                        }
                        (RegisterId::DiffMatrix_T12, RegisterValue::Float(v)) => {
                            s.kin.diff_matrix[1] = v
                        }
                        (RegisterId::DiffMatrix_T21, RegisterValue::Float(v)) => {
                            s.kin.diff_matrix[2] = v
                        }
                        (RegisterId::DiffMatrix_T22, RegisterValue::Float(v)) => {
                            s.kin.diff_matrix[3] = v
                        }
                        (RegisterId::BoundaryEnabled, RegisterValue::U8(v)) => {
                            s.kin.boundary_enabled = v != 0
                        }
                        (RegisterId::HomingMode, RegisterValue::U8(v)) => {
                            s.kin.homing_mode = v.min(1)
                        }
                        (RegisterId::BoundaryCenterAlpha, RegisterValue::Float(v)) => {
                            s.kin.boundary_center[0] = v
                        }
                        (RegisterId::BoundaryCenterBeta, RegisterValue::Float(v)) => {
                            s.kin.boundary_center[1] = v
                        }
                        (RegisterId::BoundaryMargin, RegisterValue::Float(v)) => {
                            s.kin.boundary_margin = v.max(0.0)
                        }
                        (RegisterId::BoundaryRayIndex, RegisterValue::U8(v)) => {
                            s.boundary_ray_index = v.min((MAX_FLASH_LUT_POINTS - 1) as u8)
                        }
                        (RegisterId::BoundaryRayRadius, RegisterValue::Float(v)) => {
                            let idx =
                                (s.boundary_ray_index as usize).min(MAX_FLASH_LUT_POINTS - 1);
                            s.kin.boundary_r_max[idx] = v.max(0.0);
                        }
                        (RegisterId::LinkageL1, RegisterValue::Float(v)) => {
                            s.kin.linkage_lengths[0] = v
                        }
                        (RegisterId::LinkageL2_L4, RegisterValue::Float3(v)) => {
                            s.kin.linkage_lengths[1] = v[0];
                            s.kin.linkage_lengths[2] = v[1];
                            s.kin.linkage_lengths[3] = v[2];
                        }
                        (RegisterId::LutMotMin, RegisterValue::Float(v)) => s.kin.lut_mot_min = v,
                        (RegisterId::LutMotMax, RegisterValue::Float(v)) => s.kin.lut_mot_max = v,
                        (RegisterId::LutPointIndex, RegisterValue::U16(v)) => {
                            s.lut_point_index = v.min((MAX_FLASH_LUT_POINTS - 1) as u16);
                        }
                        (RegisterId::LutPointValue, RegisterValue::Float(v)) => {
                            let idx = (s.lut_point_index as usize).min(MAX_FLASH_LUT_POINTS - 1);
                            s.kin.lut_table[idx] = v;
                            if (idx as u16) + 1 > s.kin.lut_points {
                                s.kin.lut_points = (idx as u16) + 1;
                            }
                        }
                        (RegisterId::SensorProxyBus, RegisterValue::U8(v)) => {
                            s.sensor_proxy.bus = v;
                        }
                        (RegisterId::SensorProxyTarget, RegisterValue::U8(v)) => {
                            s.sensor_proxy.target = v;
                        }
                        (RegisterId::SensorProxyTxLen, RegisterValue::U8(v)) => {
                            s.sensor_proxy.tx_len = v.min(barefoc_core::SENSOR_PROXY_MAX_LEN as u8);
                        }
                        (RegisterId::SensorProxyRxLen, RegisterValue::U8(v)) => {
                            s.sensor_proxy.rx_len = v.min(barefoc_core::SENSOR_PROXY_MAX_LEN as u8);
                        }
                        (RegisterId::SensorProxyData, RegisterValue::Bytes16(data)) => {
                            s.sensor_proxy.data = data;
                        }
                        (RegisterId::SensorProxyCmd, RegisterValue::U8(v)) => {
                            s.sensor_proxy.cmd = v;
                        }
                        _ => {}
                    }
                });
                Ok(())
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Generic N-Channel DC Runner Shared State
// ---------------------------------------------------------------------------
/// Canonical runner state stored under [`SHARED_DC`]; the board only adds the
/// [`SharedServoState`] newtype at the register-bridge boundary.
pub type DcRunnerState<const N: usize, const S: usize> =
    barefoc_core::kinematics::DcRunnerState<N, S, KinematicsConfig<MAX_FLASH_LUT_POINTS>>;

pub const fn new_dc_runner_state() -> DcRunnerState<N_MOTORS, N_SENSORS> {
    let mut sensor_map = [0u8; N_MOTORS];
    let mut i = 0;
    while i < N_MOTORS && i < 4 {
        sensor_map[i] = crate::bsp::KINEMATICS_SENSOR_MAP[i];
        i += 1;
    }
    let mut joint_names = [""; N_MOTORS];
    let mut j = 0;
    while j < N_MOTORS && j < N_JOINTS {
        joint_names[j] = crate::bsp::KINEMATICS_JOINTS[j].name;
        j += 1;
    }
    barefoc_core::kinematics::DcRunnerState::new_with_config(
        shared_servo_defaults(),
        clamp_coupling_mask(crate::bsp::KINEMATICS_COUPLING_MASK),
        sensor_map,
        joint_names,
        KinematicsConfig::<MAX_FLASH_LUT_POINTS>::default_const(),
    )
}

pub fn build_dynamic_transmission(
    kin: &KinematicsConfig<MAX_FLASH_LUT_POINTS>,
) -> DynamicTransmission<MAX_FLASH_LUT_POINTS> {
    barefoc_core::kinematics::build_dynamic_transmission(
        &barefoc_core::kinematics::DynamicTransmissionSpec {
            transmission_type: kin.transmission_type,
            gear_ratio: kin.gear_ratio,
            joint_offset_alpha: kin.joint_offset_alpha,
            backlash_delta: kin.backlash_delta,
            omega_thresh: kin.omega_thresh,
            diff_matrix: kin.diff_matrix,
            linkage_lengths: kin.linkage_lengths,
            lut_mot_min: kin.lut_mot_min,
            lut_mot_max: kin.lut_mot_max,
            lut_table: kin.lut_table,
        },
    )
}

pub static SHARED_DC: Mutex<HostBusRawMutex, RefCell<DcRunnerState<N_MOTORS, N_SENSORS>>> =
    Mutex::new(RefCell::new(new_dc_runner_state()));

// ---------------------------------------------------------------------------
// Unified Sensor & Current-Sense Enums
// ---------------------------------------------------------------------------
#[cfg(has_dc)]
#[allow(dead_code)]
#[cfg(not(has_sensor_dma))]
pub type DcSensor<I2C> =
    crate::runners::sensor::UniversalSensor<I2C, crate::runners::sensor::NoSpi, EmbassyClock>;

#[cfg(has_dc)]
#[allow(dead_code)]
#[cfg(has_sensor_dma)]
pub type DcSensor<I2C> = crate::runners::sensor::UniversalSensorAsync<
    I2C,
    crate::runners::sensor::NoSpiAsync,
    EmbassyClock,
>;

#[cfg(all(has_dc, has_sensor_dma))]
pub type SharedSensorI2c =
    crate::hal::SharedI2cDevice<'static, I2c<'static, embassy_stm32::mode::Async, Master>>;
#[cfg(all(has_dc, not(has_sensor_dma)))]
pub type SharedSensorI2c = crate::hal::SharedI2cDevice<'static, I2c<'static, Blocking, Master>>;
#[cfg(has_dc)]
pub type MotorSensorType = DcSensor<SharedSensorI2c>;
#[cfg(has_dc)]
pub type DCMotorType = DCMotor<
    'static,
    MotorSensorType,
    DcChannelDriver,
    DcCurrentSense<Stm32AdcPin, EmbassyClock>,
    EmbassyClock,
>;
