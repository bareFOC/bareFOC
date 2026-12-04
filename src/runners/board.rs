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

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SoftResetMailbox {
    pub magic: u64,
    pub dynamic_node_id: u8,
    pub bus_type: u8,
    pub flags: u16,
    pub can_assigned_id: u32,
    pub reserved: [u8; 12],
    pub crc32: u32,
}

pub fn calculate_crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

pub fn derive_uid_node_id(uid: &[u8; 12]) -> u8 {
    let crc = calculate_crc32(uid);
    0x10 + (crc % 97) as u8
}

impl SoftResetMailbox {
    pub fn compute_crc(&self) -> u32 {
        let bytes: [u8; 32] = unsafe { core::mem::transmute_copy(self) };
        calculate_crc32(&bytes[..28])
    }

    pub fn is_valid(&self) -> bool {
        (self.magic == REQUEST_APP
            || self.magic == REQUEST_CANBOOT
            || self.magic == REQUEST_START_APP)
            && (0x08..=0x77).contains(&self.dynamic_node_id)
            && self.crc32 == self.compute_crc()
    }

    pub fn new(magic: u64, dynamic_node_id: u8, bus_type: u8) -> Self {
        let mut mb = Self {
            magic,
            dynamic_node_id,
            bus_type,
            flags: 0,
            can_assigned_id: 0,
            reserved: [0u8; 12],
            crc32: 0,
        };
        mb.crc32 = mb.compute_crc();
        mb
    }
}

pub unsafe fn read_soft_reset_mailbox() -> Option<SoftResetMailbox> {
    let ptr = SOFT_RESET_MAILBOX_ADDR as *const SoftResetMailbox;
    let mb = unsafe { core::ptr::read_volatile(ptr) };
    if mb.is_valid() {
        Some(mb)
    } else {
        None
    }
}

pub unsafe fn write_soft_reset_mailbox(mb: &SoftResetMailbox) {
    let ptr = SOFT_RESET_MAILBOX_ADDR as *mut SoftResetMailbox;
    unsafe { core::ptr::write_volatile(ptr, *mb) };
    core::sync::atomic::compiler_fence(Ordering::SeqCst);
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
pub struct SharedServoState {
    pub target: f32,
    pub current_angle: f32,
    pub current_velocity: f32,
    pub current_ma: f32,
    pub p_angle: f32,
    pub pid_vel_p: f32,
    pub pid_vel_i: f32,
    pub pid_vel_d: f32,
    pub voltage_limit: f32,
    pub current_limit: f32,
    pub velocity_limit: f32,
    pub min_position_limit: f32,
    pub max_position_limit: f32,
    pub stall_timeout_ms: u32,
    pub hardware_error_status: u16,
    pub bus_voltage: f32,
    pub temperature_c: f32,
    pub calib_cmd: u8,
    pub enabled: bool,
    pub status: u8,
    pub controller_mode: u8,
    pub sensor_bus_freq_hz: u32,
    pub sensor_range: u8,
    pub sensor_averaging: u8,
    pub sensor_crc_enable: u8,
    pub sensor_fault_status: u8,
    pub sensor_tempco: u8,
    pub sensor_read_mode: u8,
    pub sensor_gain_channel: u8,
    pub sensor_gain: u8,
    pub sensor_offset_1: i8,
    pub sensor_offset_2: i8,
    pub mag_x: f32,
    pub mag_y: f32,
    pub mag_z: f32,
    pub mag_norm: f32,
}

impl SharedServoState {
    pub const fn new() -> Self {
        Self {
            target: 0.0,
            current_angle: 0.0,
            current_velocity: 0.0,
            current_ma: 0.0,
            p_angle: crate::bsp::RUNTIME_DEFAULTS.pid_angle_p,
            pid_vel_p: crate::bsp::RUNTIME_DEFAULTS.pid_velocity_p,
            pid_vel_i: crate::bsp::RUNTIME_DEFAULTS.pid_velocity_i,
            pid_vel_d: crate::bsp::RUNTIME_DEFAULTS.pid_velocity_d,
            voltage_limit: crate::bsp::DEFAULT_VOLTAGE_LIMIT,
            current_limit: crate::bsp::DEFAULT_CURRENT_LIMIT,
            velocity_limit: crate::bsp::DEFAULT_VELOCITY_LIMIT,
            min_position_limit: 0.0,
            max_position_limit: 0.0,
            stall_timeout_ms: 200,
            hardware_error_status: 0,
            bus_voltage: crate::bsp::DEFAULT_VOLTAGE_LIMIT,
            temperature_c: 25.0,
            calib_cmd: 0,
            enabled: false,
            status: 1,
            controller_mode: 0,
            sensor_bus_freq_hz: 1_000_000,
            sensor_range: 1,
            sensor_averaging: 0,
            sensor_crc_enable: 0,
            sensor_fault_status: 0,
            sensor_tempco: 0,
            sensor_read_mode: 0,
            sensor_gain_channel: 0,
            sensor_gain: 0,
            sensor_offset_1: 0,
            sensor_offset_2: 0,
            mag_x: 0.0,
            mag_y: 0.0,
            mag_z: 0.0,
            mag_norm: 0.0,
        }
    }
}

impl RegisterBridge for SharedServoState {
    fn read_reg(&self, id: RegisterId) -> Result<RegisterValue, RegisterError> {
        match id {
            RegisterId::Status => Ok(RegisterValue::U8(self.status)),
            RegisterId::Target => Ok(RegisterValue::Float(self.target)),
            RegisterId::Enable => Ok(RegisterValue::U8(if self.enabled { 1 } else { 0 })),
            RegisterId::ControlMode => Ok(RegisterValue::U8(self.controller_mode)),
            RegisterId::Angle | RegisterId::SensorAngle => Ok(RegisterValue::Float(self.current_angle)),
            RegisterId::Velocity | RegisterId::SensorVelocity => {
                Ok(RegisterValue::Float(self.current_velocity))
            }
            RegisterId::CurrentQ | RegisterId::CurrentDC | RegisterId::CurrentA => {
                Ok(RegisterValue::Float(self.current_ma))
            }
            RegisterId::AngPidP => Ok(RegisterValue::Float(self.p_angle)),
            RegisterId::VelPidP => Ok(RegisterValue::Float(self.pid_vel_p)),
            RegisterId::VelPidI => Ok(RegisterValue::Float(self.pid_vel_i)),
            RegisterId::VelPidD => Ok(RegisterValue::Float(self.pid_vel_d)),
            RegisterId::VoltageLimit => Ok(RegisterValue::Float(self.voltage_limit)),
            RegisterId::CurrentLimit => Ok(RegisterValue::Float(self.current_limit)),
            RegisterId::VelocityLimit => Ok(RegisterValue::Float(self.velocity_limit)),
            RegisterId::MinPositionLimit => Ok(RegisterValue::Float(self.min_position_limit)),
            RegisterId::MaxPositionLimit => Ok(RegisterValue::Float(self.max_position_limit)),
            RegisterId::StallTimeoutMs => Ok(RegisterValue::U32(self.stall_timeout_ms)),
            RegisterId::HardwareErrorStatus => Ok(RegisterValue::U16(self.hardware_error_status)),
            RegisterId::PresentBusVoltage => Ok(RegisterValue::Float(self.bus_voltage)),
            RegisterId::PresentTemperature => Ok(RegisterValue::Float(self.temperature_c)),
            RegisterId::CalibCommand => Ok(RegisterValue::U8(self.calib_cmd)),
            RegisterId::SensorBusFreqHz => Ok(RegisterValue::U32(self.sensor_bus_freq_hz)),
            RegisterId::SensorRange => Ok(RegisterValue::U8(self.sensor_range)),
            RegisterId::SensorAveraging => Ok(RegisterValue::U8(self.sensor_averaging)),
            RegisterId::SensorCrcEnable => Ok(RegisterValue::U8(self.sensor_crc_enable)),
            RegisterId::SensorFaultStatus => Ok(RegisterValue::U8(self.sensor_fault_status)),
            RegisterId::SensorTempco => Ok(RegisterValue::U8(self.sensor_tempco)),
            RegisterId::SensorReadMode => Ok(RegisterValue::U8(self.sensor_read_mode)),
            RegisterId::SensorGainChannel => Ok(RegisterValue::U8(self.sensor_gain_channel)),
            RegisterId::SensorGain => Ok(RegisterValue::U8(self.sensor_gain)),
            RegisterId::SensorOffset1 => Ok(RegisterValue::U8(self.sensor_offset_1 as u8)),
            RegisterId::SensorOffset2 => Ok(RegisterValue::U8(self.sensor_offset_2 as u8)),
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
        match (id, value) {
            (RegisterId::Target, RegisterValue::Float(v)) => {
                self.target = v;
                Ok(())
            }
            (RegisterId::Enable, RegisterValue::U8(v)) => {
                self.enabled = v > 0;
                Ok(())
            }
            (RegisterId::ControlMode, RegisterValue::U8(v)) => {
                self.controller_mode = v;
                Ok(())
            }
            (RegisterId::AngPidP, RegisterValue::Float(v)) => {
                self.p_angle = v;
                Ok(())
            }
            (RegisterId::VelPidP, RegisterValue::Float(v)) => {
                self.pid_vel_p = v;
                Ok(())
            }
            (RegisterId::VelPidI, RegisterValue::Float(v)) => {
                self.pid_vel_i = v;
                Ok(())
            }
            (RegisterId::VelPidD, RegisterValue::Float(v)) => {
                self.pid_vel_d = v;
                Ok(())
            }
            (RegisterId::VoltageLimit, RegisterValue::Float(v)) => {
                self.voltage_limit = v;
                Ok(())
            }
            (RegisterId::CurrentLimit, RegisterValue::Float(v)) => {
                self.current_limit = v;
                Ok(())
            }
            (RegisterId::VelocityLimit, RegisterValue::Float(v)) => {
                self.velocity_limit = v;
                Ok(())
            }
            (RegisterId::MinPositionLimit, RegisterValue::Float(v)) => {
                self.min_position_limit = v;
                Ok(())
            }
            (RegisterId::MaxPositionLimit, RegisterValue::Float(v)) => {
                self.max_position_limit = v;
                Ok(())
            }
            (RegisterId::StallTimeoutMs, RegisterValue::U32(v)) => {
                self.stall_timeout_ms = v;
                Ok(())
            }
            (RegisterId::CalibCommand, RegisterValue::U8(v)) => {
                self.calib_cmd = v;
                Ok(())
            }
            (RegisterId::SensorBusFreqHz, RegisterValue::U32(v)) => {
                self.sensor_bus_freq_hz = v;
                Ok(())
            }
            (RegisterId::SensorRange, RegisterValue::U8(v)) => {
                self.sensor_range = v;
                Ok(())
            }
            (RegisterId::SensorAveraging, RegisterValue::U8(v)) => {
                self.sensor_averaging = v;
                Ok(())
            }
            (RegisterId::SensorCrcEnable, RegisterValue::U8(v)) => {
                self.sensor_crc_enable = v;
                Ok(())
            }
            (RegisterId::SensorTempco, RegisterValue::U8(v)) => {
                self.sensor_tempco = v;
                Ok(())
            }
            (RegisterId::SensorReadMode, RegisterValue::U8(v)) => {
                self.sensor_read_mode = v;
                Ok(())
            }
            (RegisterId::SensorGainChannel, RegisterValue::U8(v)) => {
                self.sensor_gain_channel = v;
                Ok(())
            }
            (RegisterId::SensorGain, RegisterValue::U8(v)) => {
                self.sensor_gain = v;
                Ok(())
            }
            (RegisterId::SensorOffset1, RegisterValue::U8(v)) => {
                self.sensor_offset_1 = v as i8;
                Ok(())
            }
            (RegisterId::SensorOffset2, RegisterValue::U8(v)) => {
                self.sensor_offset_2 = v as i8;
                Ok(())
            }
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
    match kin.transmission_type {
        1 => DynamicTransmission::Differential(CoupledDifferential::from_matrix([
            [kin.diff_matrix[0], kin.diff_matrix[1]],
            [kin.diff_matrix[2], kin.diff_matrix[3]],
        ])),
        2 => DynamicTransmission::Lut(LutTransmission::new(
            kin.lut_mot_min,
            kin.lut_mot_max,
            kin.lut_table,
        )),
        3 => DynamicTransmission::FourBar(FourBarLinkage::new(
            kin.linkage_lengths[0],
            kin.linkage_lengths[1],
            kin.linkage_lengths[2],
            kin.linkage_lengths[3],
            FourBarBranch::Open,
        )),
        4 => DynamicTransmission::Cam(EccentricCam::new(
            kin.linkage_lengths[0],
            kin.linkage_lengths[1],
        )),
        _ => DynamicTransmission::Linear(
            LinearGear::new(kin.gear_ratio)
                .with_zero_offset(kin.joint_offset_alpha)
                .with_backlash(kin.backlash_delta, kin.omega_thresh),
        ),
    }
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