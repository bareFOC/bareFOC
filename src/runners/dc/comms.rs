use core::sync::atomic::Ordering;

use barefoc_core::control_table::CMD_SAVE_CONFIG;
use barefoc_drivers::comms::RegisterBridge;
use barefoc_multibus::profile::{
    multi_motor_profile, refresh_telemetry_multi, register_save_config_hook,
    register_sensor_map_hook, reg_offset, sync_rw_from_bridge_multi, MultiMotorState,
};
use barefoc_multibus::table::HookResult;
use barefoc_multibus::transport::RegServer;
use barefoc_multibus::{register_coupling_mask_hook, REG_COUPLING_MASK_OFFSET};
use barefoc_stm32::bus_target_i3c::{ServiceOutcome, Stm32I3cTarget};
use embassy_executor::InterruptExecutor;
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::InterruptExt;
use embassy_time::{Instant, Timer};
use rtt_target::rprintln;

use super::state::{
    clamp_coupling_mask, write_soft_reset_mailbox, SharedServoState, SoftResetMailbox,
    ACTIVE_NODE_ID, I3C2_BUS_HEALTHY, I3C_TARGET_ALIVE, REQUEST_CANBOOT, RW_SYNC_NEEDED,
    SAVE_CONFIG_REQUESTED, SHARED_CONTROL_TABLE, SHARED_DC,
};
use crate::bsp::N_MOTORS;

pub const REG_SAVE_CONFIG_MULTIBUS: u16 = barefoc_multibus::REG_SAVE_CONFIG;
pub const REG_SENSOR_MAP_MULTIBUS: u16 = barefoc_multibus::REG_SENSOR_MAP;

fn bootloader_write_hook(frame: &[u8]) {
    if frame.len() == 1 && frame[0] == 0xF0 {
        let active_node_id = {
            let id = SHARED_CONTROL_TABLE.lock(|ct| ct.borrow().node_id());
            if (0x08..=0x77).contains(&id) {
                id
            } else {
                ACTIVE_NODE_ID.load(Ordering::Relaxed)
            }
        };
        let mb = SoftResetMailbox::new(REQUEST_CANBOOT, active_node_id, 1);
        unsafe { write_soft_reset_mailbox(&mb) };
        barefoc_stm32::clear_boot_loop_guard();
        barefoc_stm32::bootloader::enter_bareboot(barefoc_stm32::bootloader::default_target());
    } else if (frame.len() >= 2
        && u16::from(frame[0]) == REG_SAVE_CONFIG_MULTIBUS
        && frame[1] == CMD_SAVE_CONFIG)
        || (frame.len() >= 2
            && frame[0] == (barefoc_core::control_table::REG_SAVE_CONFIG_CMD as u8)
            && frame[1] == CMD_SAVE_CONFIG)
    {
        SAVE_CONFIG_REQUESTED.store(true, Ordering::Relaxed);
    }
}

fn multibus_save_config_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if !bytes.is_empty() && bytes[0] == CMD_SAVE_CONFIG {
        SAVE_CONFIG_REQUESTED.store(true, Ordering::Relaxed);
        HookResult::SelfClear
    } else {
        HookResult::Applied
    }
}

fn coupling_mask_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if !bytes.is_empty() {
        let mask = clamp_coupling_mask(bytes[0]);
        SHARED_DC.lock(|s| {
            let mut s = s.borrow_mut();
            s.coupling_mask = mask;
            s.kin.coupling_mask = mask;
        });
        HookResult::Applied
    } else {
        HookResult::SelfClear
    }
}

fn sensor_map_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if bytes.len() >= 4 {
        let map4 = [bytes[0], bytes[1], bytes[2], bytes[3]];
        SHARED_DC.lock(|s| {
            let mut s = s.borrow_mut();
            for i in 0..N_MOTORS.min(4) {
                s.sensor_map[i] = map4[i];
            }
            s.kin.sensor_map = map4;
        });
        HookResult::Applied
    } else {
        HookResult::SelfClear
    }
}

pub static I2C_TARGET_EXECUTOR: InterruptExecutor = InterruptExecutor::new();
static I3C_TARGET_READY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

#[interrupt]
unsafe fn TIM6() {
    unsafe { I2C_TARGET_EXECUTOR.on_interrupt() }
}

unsafe fn service_i3c2_isr() {
    if !I3C_TARGET_READY.load(Ordering::Acquire) {
        return;
    }
    let target = unsafe { &mut *(&raw mut TARGET_STORE).cast::<TargetType>() };
    for _ in 0..16 {
        match target.service_once() {
            Ok(ServiceOutcome::Idle) => {
                if !target.irq_events_pending() {
                    break;
                }
            }
            Ok(ServiceOutcome::WritePhase { .. }) => {
                latch_write_phase_to_shared_dc(target);
            }
            Ok(ServiceOutcome::WriteRejected { .. }) | Ok(ServiceOutcome::ReadPhase { .. }) => {}
            Err(_) => break,
        }
    }
    target.unmask_irqs();
}

#[interrupt]
unsafe fn I3C2_EV() {
    unsafe { service_i3c2_isr() };
}

#[interrupt]
unsafe fn I3C2_ER() {
    unsafe { service_i3c2_isr() };
}

pub type TargetType = Stm32I3cTarget<'static, MultiMotorState<N_MOTORS, SharedServoState>, 768, 160>;
pub static mut TARGET_STORE: core::mem::MaybeUninit<TargetType> = core::mem::MaybeUninit::uninit();

fn with_i3c2_target<R>(f: impl FnOnce(&mut TargetType) -> R) -> R {
    interrupt::I3C2_EV.disable();
    interrupt::I3C2_ER.disable();
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    let target = unsafe { &mut *(&raw mut TARGET_STORE).cast::<TargetType>() };
    let res = f(target);
    unsafe {
        interrupt::I3C2_EV.enable();
        interrupt::I3C2_ER.enable();
    }
    res
}

fn latch_write_phase_to_shared_dc(target: &mut TargetType) {
    let handler = target.server_mut().map_mut().handler();
    let sel = handler.selected();
    let motors = handler.motors;
    SHARED_DC.lock(|s| {
        let mut s = s.borrow_mut();
        s.selected_motor = sel;
        for i in 0..N_MOTORS {
            s.motors[i].target = motors[i].target;
            s.motors[i].enabled = motors[i].enabled;
            s.motors[i].controller_mode = motors[i].controller_mode;
            s.motors[i].p_angle = motors[i].p_angle;
            s.motors[i].pid_vel_p = motors[i].pid_vel_p;
            s.motors[i].pid_vel_i = motors[i].pid_vel_i;
            s.motors[i].pid_vel_d = motors[i].pid_vel_d;
            s.motors[i].voltage_limit = motors[i].voltage_limit;
            s.motors[i].current_limit = motors[i].current_limit;
            s.motors[i].velocity_limit = motors[i].velocity_limit;
            s.motors[i].min_position_limit = motors[i].min_position_limit;
            s.motors[i].max_position_limit = motors[i].max_position_limit;
            s.motors[i].stall_timeout_ms = motors[i].stall_timeout_ms;
            s.motors[i].calib_cmd = motors[i].calib_cmd;
            s.motors[i].sensor_bus_freq_hz = motors[i].sensor_bus_freq_hz;
            s.motors[i].sensor_range = motors[i].sensor_range;
            s.motors[i].sensor_averaging = motors[i].sensor_averaging;
            s.motors[i].sensor_crc_enable = motors[i].sensor_crc_enable;
            s.motors[i].sensor_tempco = motors[i].sensor_tempco;
            s.motors[i].sensor_read_mode = motors[i].sensor_read_mode;
            s.motors[i].sensor_gain_channel = motors[i].sensor_gain_channel;
            s.motors[i].sensor_gain = motors[i].sensor_gain;
            s.motors[i].sensor_offset_1 = motors[i].sensor_offset_1;
            s.motors[i].sensor_offset_2 = motors[i].sensor_offset_2;
        }
    });
}

fn sync_telemetry_into_target(target: &mut TargetType) {
    let (selected, dc_motors, dc_coupling, dc_smap) = SHARED_DC.lock(|s| {
        let s = s.borrow();
        let mut smap4 = [0u8; 4];
        for i in 0..N_MOTORS.min(4) {
            smap4[i] = s.sensor_map[i];
        }
        (s.selected_motor, s.motors, s.coupling_mask, smap4)
    });
    let map = target.server_mut().map_mut();
    let _ = map.handler().set_selected(selected);
    for i in 0..N_MOTORS {
        map.handler().motors[i] = dc_motors[i];
    }
    if RW_SYNC_NEEDED.swap(false, Ordering::AcqRel) {
        sync_rw_from_bridge_multi(map);
        let _ = map.set(REG_COUPLING_MASK_OFFSET, &[dc_coupling]);
        let _ = map.set(REG_SENSOR_MAP_MULTIBUS, &dc_smap);
    }
    refresh_telemetry_multi(map);
}

#[inline(never)]
pub fn build_multibus_map(
    initial_motors: &[SharedServoState; N_MOTORS],
) -> barefoc_multibus::table::RegMap<MultiMotorState<N_MOTORS, SharedServoState>, 768, 160> {
    let mut multibus_map = multi_motor_profile(*initial_motors);

    let _ = multibus_map.set(
        reg_offset(barefoc_drivers::comms::registers::RegisterId::SensorBusFreqHz),
        &initial_motors[0].sensor_bus_freq_hz.to_le_bytes(),
    );
    let _ = multibus_map.set(
        reg_offset(barefoc_drivers::comms::registers::RegisterId::SensorRange),
        &[initial_motors[0].sensor_range],
    );
    let _ = multibus_map.set(
        reg_offset(barefoc_drivers::comms::registers::RegisterId::SensorAveraging),
        &[initial_motors[0].sensor_averaging],
    );
    let _ = multibus_map.set(
        reg_offset(barefoc_drivers::comms::registers::RegisterId::SensorCrcEnable),
        &[initial_motors[0].sensor_crc_enable],
    );
    let _ = multibus_map.set(
        reg_offset(barefoc_drivers::comms::registers::RegisterId::SensorTempco),
        &[initial_motors[0].sensor_tempco],
    );
    let _ = multibus_map.set(
        reg_offset(barefoc_drivers::comms::registers::RegisterId::SensorReadMode),
        &[initial_motors[0].sensor_read_mode],
    );
    let _ = multibus_map.set(
        reg_offset(barefoc_drivers::comms::registers::RegisterId::SensorGainChannel),
        &[initial_motors[0].sensor_gain_channel],
    );
    let _ = multibus_map.set(
        reg_offset(barefoc_drivers::comms::registers::RegisterId::SensorGain),
        &[initial_motors[0].sensor_gain],
    );
    let _ = multibus_map.set(
        reg_offset(barefoc_drivers::comms::registers::RegisterId::SensorOffset1),
        &[initial_motors[0].sensor_offset_1 as u8],
    );
    let _ = multibus_map.set(
        reg_offset(barefoc_drivers::comms::registers::RegisterId::SensorOffset2),
        &[initial_motors[0].sensor_offset_2 as u8],
    );

    register_save_config_hook(&mut multibus_map, multibus_save_config_hook)
        .expect("Failed to register SaveConfig hook");
    register_coupling_mask_hook(&mut multibus_map, coupling_mask_hook)
        .expect("Failed to register CouplingMask hook");

    let (boot_coupling, boot_smap) = SHARED_DC.lock(|dc| {
        let s = dc.borrow();
        let mut smap4 = [0u8; 4];
        for i in 0..N_MOTORS.min(4) {
            smap4[i] = s.sensor_map[i];
        }
        (s.coupling_mask, smap4)
    });
    let _ = multibus_map.set(REG_COUPLING_MASK_OFFSET, &[boot_coupling]);
    let _ = multibus_map.set(REG_SENSOR_MAP_MULTIBUS, &boot_smap);
    let mask_ids = [
        barefoc_drivers::comms::registers::RegisterId::Sensor0SupportedMask,
        barefoc_drivers::comms::registers::RegisterId::Sensor1SupportedMask,
        barefoc_drivers::comms::registers::RegisterId::Sensor2SupportedMask,
        barefoc_drivers::comms::registers::RegisterId::Sensor3SupportedMask,
    ];
    for (slot_idx, id) in mask_ids.iter().enumerate() {
        let encoded = if let Some(meta) = crate::bsp::SENSOR_SLOTS.get(slot_idx) {
            barefoc_core::control_table::encode_slot_supported_mask(
                meta.supported_mask,
                meta.runtime_configurable,
            )
        } else {
            barefoc_core::control_table::SENSOR_MASK_LOCKED_BIT
        };
        let _ = multibus_map.set(reg_offset(*id), &encoded.to_le_bytes());
    }
    register_sensor_map_hook(&mut multibus_map, sensor_map_hook)
        .expect("Failed to register SensorMap hook");

    multibus_map
}

#[inline(never)]
pub fn init_i3c_target(target_node_id: u8, initial_motors: [SharedServoState; N_MOTORS]) {
    let server = RegServer::new(build_multibus_map(&initial_motors));
    let mut target =
        Stm32I3cTarget::new(target_node_id, server).expect("I3C2 Target binding failed");
    target.enable_bootloader(barefoc_stm32::bootloader::default_target());
    target.set_write_frame_hook(Some(bootloader_write_hook));

    unsafe {
        (*core::ptr::addr_of_mut!(TARGET_STORE)).write(target);
    }
    I3C_TARGET_READY.store(true, Ordering::Release);
}

#[embassy_executor::task]
pub async fn i3c_target_task() {
    rprintln!("I3C2 Multi-Motor Multibus target server ready.");
    I3C_TARGET_ALIVE.store(true, Ordering::Relaxed);
    with_i3c2_target(|target| {
        sync_telemetry_into_target(target);
        target.refresh_read_buffer();
        target.unmask_irqs();
    });
    let mut sda_low_ms: u32 = 0;
    let mut last_sda_check = Instant::now();
    let mut last_telemetry_sync = Instant::now();

    loop {
        if I3C2_BUS_HEALTHY.load(Ordering::Relaxed) {
            barefoc_stm32::feed_iwdg();
        }
        let now = Instant::now();
        if now.checked_duration_since(last_sda_check).map(|d| d.as_millis()).unwrap_or(0) >= 1 {
            last_sda_check = now;
            let (recovered, still_wedged, sda_low) = with_i3c2_target(|target| {
                let (recovered, still_wedged) =
                    target.check_and_recover_stuck_sda(&mut sda_low_ms, 50);
                if recovered {
                    target.unmask_irqs();
                }
                let sda_low = target.is_sda_low();
                (recovered, still_wedged, sda_low)
            });
            if recovered {
                I3C2_BUS_HEALTHY.store(!still_wedged, Ordering::Relaxed);
                if still_wedged {
                    rprintln!("ERROR: I3C2 SDA stuck low after RCC_APB3RSTR; withholding IWDG feed.");
                } else {
                    rprintln!("WARN: I3C2 stuck-SDA (>50 ms) recovered via RCC_APB3RSTR.");
                }
            } else if !sda_low {
                I3C2_BUS_HEALTHY.store(true, Ordering::Relaxed);
            }
        }
        if now
            .checked_duration_since(last_telemetry_sync)
            .map(|d| d.as_millis())
            .unwrap_or(0)
            >= 1
        {
            let synced = with_i3c2_target(|target| {
                if target.is_frame_idle() {
                    sync_telemetry_into_target(target);
                    true
                } else {
                    false
                }
            });
            if synced {
                last_telemetry_sync = now;
            }
        }
        Timer::after_millis(1).await;
    }
}
