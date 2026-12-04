use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use barefoc_core::common::time::Clock;
use barefoc_core::control_table::ControlTable;
use barefoc_core::current_sense::current_mirror::CurrentMirrorSense;
use barefoc_core::kinematics::{
    CoupledDifferential, DynamicTransmission, EccentricCam, FourBarBranch, FourBarLinkage,
    LinearGear, LutTransmission, MotorControl,
};
use barefoc_core::motor::dc::DCMotor;
use barefoc_core::traits::adc::AdcPin;
use barefoc_core::traits::current_sense::CurrentSense;
use barefoc_drivers::comms::registers::{RegisterError, RegisterId, RegisterValue};
use barefoc_drivers::comms::RegisterBridge;
use barefoc_stm32::stm32h5::flash_storage::{KinematicsFlashConfig, MAX_FLASH_LUT_POINTS};
use barefoc_stm32::stm32h5::H5FlashStorage;
use embassy_stm32::adc::{Adc, SampleTime};
use embassy_stm32::i2c::{I2c, Master};
use embassy_stm32::mode::Blocking;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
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

pub static GLOBAL_STORAGE: Mutex<
    CriticalSectionRawMutex,
    RefCell<Option<H5FlashStorage<embassy_stm32::flash::Flash<'static, Blocking>>>>,
> = Mutex::new(RefCell::new(None));

pub static SHARED_CONTROL_TABLE: Mutex<CriticalSectionRawMutex, RefCell<ControlTable>> =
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

pub const SOFT_RESET_MAILBOX_ADDR: usize = 0x2000_7FE0;
pub const REQUEST_CANBOOT: u64 = 0x5984_E3FA_6CA1_589B;
pub const REQUEST_APP: u64 = 0x4649_5348_4150_5031;
pub const REQUEST_START_APP: u64 = 0x7B06_EC45_A9A8_243D;
pub const UID_BASE: *const u8 = 0x08FF_F800 as *const u8;

pub use barefoc_stm32::bootloader::{
    crc32_ieee as calculate_crc32, read_soft_reset_mailbox, write_soft_reset_mailbox,
    SoftResetMailbox,
};

/// Derive an I2C/I3C node ID from a 12-byte MCU UID via IEEE 802.3 CRC32.
pub fn derive_uid_node_id(uid: &[u8; 12]) -> u8 {
    let crc = calculate_crc32(uid);
    0x10 + (crc % 97) as u8
}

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
    CriticalSectionRawMutex,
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
            if let Some(ref mut adc) = *cell.borrow_mut() {
                for _ in 0..SAMPLES {
                    sum += self.pin.read_blocking(adc, self.sample_time) as u32;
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
        if let Some(ref mut adc) = *cell.borrow_mut() {
            let mut temp_ch = adc.enable_temperature();
            for _ in 0..SAMPLES {
                sum += adc.blocking_read(&mut temp_ch, SampleTime::Cycles65) as u32;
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

impl SharedServoState {
    pub const fn new() -> Self {
        Self(barefoc_core::kinematics::SharedServoState::new_with_defaults(
            barefoc_core::kinematics::SharedServoDefaults {
                pid_angle_p: crate::bsp::RUNTIME_DEFAULTS.pid_angle_p,
                pid_velocity_p: crate::bsp::RUNTIME_DEFAULTS.pid_velocity_p,
                pid_velocity_i: crate::bsp::RUNTIME_DEFAULTS.pid_velocity_i,
                pid_velocity_d: crate::bsp::RUNTIME_DEFAULTS.pid_velocity_d,
                voltage_limit: crate::bsp::DEFAULT_VOLTAGE_LIMIT,
                current_limit: crate::bsp::DEFAULT_CURRENT_LIMIT,
                velocity_limit: crate::bsp::DEFAULT_VELOCITY_LIMIT,
            },
        ))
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
#[derive(Clone, Copy)]
pub struct DcRunnerState<const N: usize, const S: usize> {
    pub motors: [SharedServoState; N],
    pub coupling_mask: u8,
    pub sensor_map: [u8; N],
    pub joint_names: [&'static str; N],
    pub kin: KinematicsFlashConfig,
    pub boundary_ray_index: u8,
    pub calib_2d_progress: u8,
    pub lut_point_index: u16,
    pub joint_targets: [f32; N],
    pub joint_angles: [f32; N],
    pub joint_velocities: [f32; N],
    pub selected_motor: u8,
    pub sensor_proxy: barefoc_core::SensorProxyRequest,
    pub sensor_proxy_status: u8,
}

impl<const N: usize, const S: usize> DcRunnerState<N, S> {
    pub const fn new() -> Self {
        let mut sensor_map = [0u8; N];
        let mut i = 0;
        while i < N && i < 4 {
            sensor_map[i] = crate::bsp::KINEMATICS_SENSOR_MAP[i];
            i += 1;
        }
        let mut joint_names = [""; N];
        let mut j = 0;
        while j < N && j < N_JOINTS {
            joint_names[j] = crate::bsp::KINEMATICS_JOINTS[j].name;
            j += 1;
        }
        Self {
            motors: [SharedServoState::new(); N],
            coupling_mask: clamp_coupling_mask(crate::bsp::KINEMATICS_COUPLING_MASK),
            sensor_map,
            joint_names,
            kin: KinematicsFlashConfig::default_const(),
            boundary_ray_index: 0,
            calib_2d_progress: 0,
            lut_point_index: 0,
            joint_targets: [0.0; N],
            joint_angles: [0.0; N],
            joint_velocities: [0.0; N],
            selected_motor: 0,
            sensor_proxy: barefoc_core::SensorProxyRequest {
                bus: 0,
                target: 0,
                tx_len: 0,
                rx_len: 0,
                cmd: 0,
                data: [0; barefoc_core::SENSOR_PROXY_MAX_LEN],
            },
            sensor_proxy_status: barefoc_core::SENSOR_PROXY_STATUS_OK,
        }
    }
}

pub fn build_dynamic_transmission(
    kin: &KinematicsFlashConfig,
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

pub static SHARED_DC: Mutex<CriticalSectionRawMutex, RefCell<DcRunnerState<N_MOTORS, N_SENSORS>>> =
    Mutex::new(RefCell::new(DcRunnerState::new()));

// ---------------------------------------------------------------------------
// Unified Sensor & Current-Sense Enums
// ---------------------------------------------------------------------------
#[cfg(has_dc)]
#[allow(dead_code)]
pub type DcSensor<I2C> =
    crate::runners::sensor::UniversalSensor<I2C, crate::runners::sensor::NoSpi, EmbassyClock>;

#[cfg(has_dc)]
pub enum DcCurrentSense {
    Mirror(CurrentMirrorSense<Stm32AdcPin, EmbassyClock>),
    Dummy(barefoc_core::motor::dc::DummyCurrentSense),
}

#[cfg(has_dc)]
impl DcCurrentSense {
    pub fn has_current_sense(&self) -> bool {
        !matches!(self, Self::Dummy(_))
    }

    pub fn set_sign(&mut self, sign: f32) {
        if let Self::Mirror(cs) = self {
            cs.set_sign(sign);
        }
    }

    pub fn get_current_magnitude(&mut self) -> f32 {
        match self {
            Self::Mirror(cs) => cs.get_current_magnitude(),
            Self::Dummy(_) => 0.0,
        }
    }
}

#[cfg(has_dc)]
impl CurrentSense for DcCurrentSense {
    type Error = ();

    fn base(&self) -> &barefoc_core::traits::current_sense::CurrentSenseBase {
        match self {
            Self::Mirror(cs) => cs.base(),
            Self::Dummy(cs) => cs.base(),
        }
    }

    fn base_mut(&mut self) -> &mut barefoc_core::traits::current_sense::CurrentSenseBase {
        match self {
            Self::Mirror(cs) => cs.base_mut(),
            Self::Dummy(cs) => cs.base_mut(),
        }
    }

    fn init(&mut self) -> Result<(), Self::Error> {
        match self {
            Self::Mirror(cs) => cs.init().map_err(|_| ()),
            Self::Dummy(cs) => cs.init().map_err(|_| ()),
        }
    }

    fn get_phase_currents(&mut self) -> barefoc_core::math::PhaseCurrent {
        match self {
            Self::Mirror(cs) => cs.get_phase_currents(),
            Self::Dummy(cs) => cs.get_phase_currents(),
        }
    }
}

#[cfg(has_dc)]
pub type SharedSensorI2c = crate::hal::SharedI2cDevice<'static, I2c<'static, Blocking, Master>>;
#[cfg(has_dc)]
pub type MotorSensorType = DcSensor<SharedSensorI2c>;
#[cfg(has_dc)]
pub type DCMotorType =
    DCMotor<'static, MotorSensorType, DcChannelDriver, DcCurrentSense, EmbassyClock>;

#[cfg(has_dc)]
pub struct AssemblyDCMotor<'a>(pub &'a mut DCMotorType);

#[cfg(has_dc)]
impl<'a> MotorControl<EmbassyClock> for AssemblyDCMotor<'a> {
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