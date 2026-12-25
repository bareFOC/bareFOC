use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use barefoc_core::control_table::ControlTable;
pub use barefoc_core::current_sense::dc::DcCurrentSense;
use barefoc_core::kinematics::{DynamicTransmission, KinematicsConfig};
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
#[cfg(all(has_fault_pin, any(mcu_stm32h503cb, mcu_stm32g431cb)))]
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
    barefoc_core::control_table::MotorType::default_for_topology(topology, capable_motor_mask)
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
    barefoc_stm32::temperature::nominal_stm32_temp_c(avg)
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
            _ => SHARED_DC.lock(|dc| {
                barefoc_drivers::comms::bridge::read_runner_register(&dc.borrow(), id)
            }),
        }
    }

    fn write_reg(&mut self, id: RegisterId, value: RegisterValue) -> Result<(), RegisterError> {
        if barefoc_drivers::comms::bridge::write_servo_register(&mut self.0, id, value.clone()).is_ok() {
            return Ok(());
        }
        match (id, value) {
            (RegisterId::MotorAddress, RegisterValue::U8(v)) => {
                if barefoc_core::is_valid_node_id(v) {
                    ACTIVE_NODE_ID.store(v, Ordering::Relaxed);
                }
                Ok(())
            }
            (id, value) => {
                let _ = SHARED_DC.lock(|dc| {
                    barefoc_drivers::comms::bridge::write_runner_register(
                        &mut dc.borrow_mut(),
                        id,
                        value,
                    )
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
