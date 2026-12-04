use core::sync::atomic::Ordering;

use barefoc_core::control_table::{
    CMD_SAVE_CONFIG, CMD_SCAN_SENSORS, REG_SCAN_SENSOR0, REG_SCAN_SENSOR1, REG_SCAN_SENSOR2,
    REG_SCAN_SENSOR3, REG_SCAN_SENSOR_COUNT, REG_SENSOR0_BUS_ADDR, REG_SENSOR0_TYPE,
    SCAN_SENSOR_RECORD_SIZE, SCAN_SENSOR_SLOTS,
};
use barefoc_drivers::comms::RegisterBridge;
use barefoc_multibus::profile::{
    multi_motor_profile, refresh_telemetry_multi, register_save_config_hook,
    register_sensor_map_hook, reg_offset, sync_rw_from_bridge_multi, MultiMotorState,
};
use barefoc_multibus::table::HookResult;
use barefoc_multibus::transport::RegServer;
use barefoc_multibus::{register_coupling_mask_hook, REG_COUPLING_MASK_OFFSET};
#[cfg(bus_i3c)]
use barefoc_stm32::bus_target_i3c::{ServiceOutcome, Stm32I3cTarget};
#[cfg(bus_i2c)]
use barefoc_stm32::bus_target_i2c::{ServiceOutcome, Stm32I2cTarget};
use embassy_executor::InterruptExecutor;
use embassy_stm32::interrupt;
#[cfg(bus_i3c)]
use embassy_stm32::interrupt::InterruptExt;
#[cfg(bus_i3c)]
use embassy_time::Instant;
use embassy_time::Timer;
#[cfg(bus_i3c)]
use rtt_target::rprintln;

use super::board::{
    clamp_coupling_mask, write_soft_reset_mailbox, SharedServoState, SoftResetMailbox,
    ACTIVE_NODE_ID, HOST_BUS_LAST_MS, HOST_BUS_SEEN, I3C2_BUS_HEALTHY, I3C_TARGET_ALIVE,
    REQUEST_CANBOOT, RW_SYNC_NEEDED, SAVE_CONFIG_REQUESTED, SCAN_RESULTS_DIRTY,
    SCAN_SENSORS_REQUESTED, SENSOR_PROXY_REQUESTED, SENSOR_PROXY_RESULT_DIRTY,
    SHARED_CONTROL_TABLE, SHARED_DC,
};
use crate::bsp::N_MOTORS;

#[inline(always)]
fn record_host_bus_activity() {
    HOST_BUS_LAST_MS.store(
        embassy_time::Instant::now().as_millis() as u32,
        Ordering::Relaxed,
    );
    HOST_BUS_SEEN.store(true, Ordering::Relaxed);
}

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
        crate::hal::watchdog_clear_boot_guard();
        #[cfg(has_bootloader)]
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

fn cmd_scan_sensors_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if !bytes.is_empty() && bytes[0] == CMD_SCAN_SENSORS {
        SCAN_SENSORS_REQUESTED.store(true, Ordering::Relaxed);
        HookResult::SelfClear
    } else {
        HookResult::Applied
    }
}

fn sensor_proxy_cmd_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&cmd) = bytes.first() {
        if cmd != barefoc_core::SENSOR_PROXY_CMD_NONE {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.sensor_proxy.cmd = cmd;
                s.sensor_proxy_status = barefoc_core::SENSOR_PROXY_STATUS_BUSY;
            });
            SENSOR_PROXY_REQUESTED.store(true, Ordering::Release);
            return HookResult::SelfClear;
        }
    }
    HookResult::Applied
}

fn sensor_slot_config_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    const OFF_T0: u16 = barefoc_drivers::comms::registers::RegisterId::Sensor0Type.aligned_offset();
    const OFF_A0: u16 = barefoc_drivers::comms::registers::RegisterId::Sensor0BusAddr.aligned_offset();
    if let Some(&val) = bytes.first() {
        let ct_reg = if offset >= OFF_T0 && offset < OFF_T0 + 16 {
            Some(REG_SENSOR0_TYPE + ((offset - OFF_T0) as usize / 4) * 0x20)
        } else if offset >= OFF_A0 && offset < OFF_A0 + 16 {
            Some(REG_SENSOR0_BUS_ADDR + ((offset - OFF_A0) as usize / 4))
        } else {
            None
        };
        if let Some(reg) = ct_reg {
            SHARED_CONTROL_TABLE.lock(|ct| ct.borrow_mut().write_u8(reg, val));
        }
    }
    HookResult::Applied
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
#[cfg(bus_i3c)]
static I3C_TARGET_READY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
#[cfg(bus_i3c)]
static I3C2_ISR_ACTIVITY: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
#[cfg(bus_i2c)]
static I2C_TARGET_READY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

#[interrupt]
unsafe fn TIM6() {
    unsafe { I2C_TARGET_EXECUTOR.on_interrupt() }
}

#[cfg(bus_i3c)]
unsafe fn service_i3c2_isr() {
    if !I3C_TARGET_READY.load(Ordering::Acquire) {
        return;
    }
    I3C2_ISR_ACTIVITY.fetch_add(1, Ordering::Relaxed);
    let target = unsafe { &mut *(&raw mut TARGET_STORE).cast::<TargetType>() };
    for _ in 0..16 {
        match target.service_once() {
            Ok(ServiceOutcome::Idle) => {
                if !target.irq_events_pending() {
                    break;
                }
            }
            Ok(ServiceOutcome::WritePhase { bytes }) => {
                record_host_bus_activity();
                if bytes > 2 {
                    latch_write_phase_to_shared_dc(target.server_mut().map_mut());
                }
            }
            Ok(ServiceOutcome::ReadPhase { .. }) => {
                record_host_bus_activity();
            }
            Ok(ServiceOutcome::WriteRejected { .. }) => {}
            Err(_) => break,
        }
    }
    target.unmask_irqs();
}

#[cfg(bus_i3c)]
#[interrupt]
unsafe fn I3C2_EV() {
    unsafe { service_i3c2_isr() };
}

#[cfg(bus_i3c)]
#[interrupt]
unsafe fn I3C2_ER() {
    unsafe { service_i3c2_isr() };
}

#[cfg(bus_i3c)]
pub type TargetType = Stm32I3cTarget<'static, MultiMotorState<N_MOTORS, SharedServoState>, 896, 192>;
#[cfg(bus_i3c)]
pub static mut TARGET_STORE: core::mem::MaybeUninit<TargetType> = core::mem::MaybeUninit::uninit();

#[cfg(bus_i2c)]
pub type I2cTargetType = Stm32I2cTarget<'static, MultiMotorState<N_MOTORS, SharedServoState>, 896, 192>;
#[cfg(bus_i2c)]
static mut I2C_TARGET_STORE: core::mem::MaybeUninit<I2cTargetType> = core::mem::MaybeUninit::uninit();

/// Register map shared by both target adapters; telemetry sync only needs this.
type TargetMap =
    barefoc_multibus::table::RegMap<MultiMotorState<N_MOTORS, SharedServoState>, 896, 192>;

#[cfg(bus_i3c)]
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

fn latch_write_phase_to_shared_dc(map: &mut TargetMap) {
    let handler = map.handler();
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

fn sync_telemetry_into_target(map: &mut TargetMap) {
    let (selected, dc_motors, dc_coupling, dc_smap) = SHARED_DC.lock(|s| {
        let s = s.borrow();
        let mut smap4 = [0u8; 4];
        for i in 0..N_MOTORS.min(4) {
            smap4[i] = s.sensor_map[i];
        }
        (s.selected_motor, s.motors, s.coupling_mask, smap4)
    });
    let _ = map.handler().set_selected(selected);
    for i in 0..N_MOTORS {
        map.handler().motors[i] = dc_motors[i];
    }
    if RW_SYNC_NEEDED.swap(false, Ordering::AcqRel) {
        sync_rw_from_bridge_multi(map);
        let _ = map.set(REG_COUPLING_MASK_OFFSET, &[dc_coupling]);
        let _ = map.set(REG_SENSOR_MAP_MULTIBUS, &dc_smap);
        let sel = (selected as usize).min(N_MOTORS - 1);
        let _ = map.set(
            barefoc_drivers::comms::registers::RegisterId::CalibCommand.aligned_offset(),
            &[dc_motors[sel].calib_cmd],
        );
    }
    if SCAN_RESULTS_DIRTY.swap(false, Ordering::AcqRel) {
        use barefoc_drivers::comms::registers::RegisterId;
        const OFF_COUNT: u16 = RegisterId::ScanSensorCount.aligned_offset();
        const OFF_S0: u16 = RegisterId::ScanSensor0.aligned_offset();
        let (count, records) = SHARED_CONTROL_TABLE.lock(|ct| {
            let table = ct.borrow();
            let count = table.read_u8(REG_SCAN_SENSOR_COUNT);
            let mut recs = [[0u8; 4]; SCAN_SENSOR_SLOTS];
            for (slot, &off) in [
                REG_SCAN_SENSOR0,
                REG_SCAN_SENSOR1,
                REG_SCAN_SENSOR2,
                REG_SCAN_SENSOR3,
            ]
            .iter()
            .enumerate()
            {
                for b in 0..SCAN_SENSOR_RECORD_SIZE {
                    recs[slot][b] = table.read_u8(off + b);
                }
            }
            (count, recs)
        });
        let _ = map.set(OFF_COUNT, &[count]);
        for (slot, rec) in records.iter().enumerate() {
            let _ = map.set(OFF_S0 + (slot as u16) * 4, rec);
        }
    }
    if SENSOR_PROXY_RESULT_DIRTY.swap(false, Ordering::AcqRel) {
        use barefoc_drivers::comms::registers::RegisterId;
        let (data, status) = SHARED_DC.lock(|s| {
            let s = s.borrow();
            (s.sensor_proxy.data, s.sensor_proxy_status)
        });
        let _ = map.set(RegisterId::SensorProxyData.aligned_offset(), &data);
        let _ = map.set(RegisterId::SensorProxyStatus.aligned_offset(), &[status]);
    }
    refresh_telemetry_multi(map);
}

#[inline(never)]
pub fn build_multibus_map(
    initial_motors: &[SharedServoState; N_MOTORS],
) -> barefoc_multibus::table::RegMap<MultiMotorState<N_MOTORS, SharedServoState>, 896, 192> {
    let mut multibus_map = multi_motor_profile(*initial_motors);

    use barefoc_drivers::comms::registers::RegisterId;
    let _ = multibus_map.set(
        RegisterId::SensorBusFreqHz.aligned_offset(),
        &initial_motors[0].sensor_bus_freq_hz.to_le_bytes(),
    );
    let m0 = &initial_motors[0];
    for (off, val) in [
        (RegisterId::SensorRange.aligned_offset(), m0.sensor_range),
        (RegisterId::SensorAveraging.aligned_offset(), m0.sensor_averaging),
        (RegisterId::SensorCrcEnable.aligned_offset(), m0.sensor_crc_enable),
        (RegisterId::SensorTempco.aligned_offset(), m0.sensor_tempco),
        (RegisterId::SensorReadMode.aligned_offset(), m0.sensor_read_mode),
        (RegisterId::SensorGainChannel.aligned_offset(), m0.sensor_gain_channel),
        (RegisterId::SensorGain.aligned_offset(), m0.sensor_gain),
        (RegisterId::SensorOffset1.aligned_offset(), m0.sensor_offset_1 as u8),
        (RegisterId::SensorOffset2.aligned_offset(), m0.sensor_offset_2 as u8),
    ] {
        let _ = multibus_map.set(off, &[val]);
    }

    let _ = register_save_config_hook(&mut multibus_map, multibus_save_config_hook);
    let _ = register_coupling_mask_hook(&mut multibus_map, coupling_mask_hook);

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
    let _ = register_sensor_map_hook(&mut multibus_map, sensor_map_hook);

    const OFF_CMD_SCAN: u16 = barefoc_drivers::comms::registers::RegisterId::CmdScanSensors.aligned_offset();
    const OFF_PROXY_CMD: u16 = barefoc_drivers::comms::registers::RegisterId::SensorProxyCmd.aligned_offset();
    const OFF_T0: u16 = barefoc_drivers::comms::registers::RegisterId::Sensor0Type.aligned_offset();
    const OFF_A0: u16 = barefoc_drivers::comms::registers::RegisterId::Sensor0BusAddr.aligned_offset();
    let _ = multibus_map.set_write_hook(OFF_CMD_SCAN, cmd_scan_sensors_hook);
    let _ = multibus_map.set_write_hook(OFF_PROXY_CMD, sensor_proxy_cmd_hook);
    SHARED_CONTROL_TABLE.lock(|ct| {
        let table = ct.borrow();
        for i in 0..4usize {
            let ot = OFF_T0 + (i as u16) * 4;
            let oa = OFF_A0 + (i as u16) * 4;
            let _ = multibus_map.set_write_hook(ot, sensor_slot_config_hook);
            let _ = multibus_map.set_write_hook(oa, sensor_slot_config_hook);
            let _ = multibus_map.set(ot, &[table.read_u8(REG_SENSOR0_TYPE + i * 0x20)]);
            let _ = multibus_map.set(oa, &[table.read_u8(REG_SENSOR0_BUS_ADDR + i)]);
        }
    });

    multibus_map
}

#[cfg(bus_i3c)]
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

#[cfg(bus_i3c)]
#[embassy_executor::task]
pub async fn i3c_target_task() {
    rprintln!("I3C2 Multi-Motor Multibus target server ready.");
    I3C_TARGET_ALIVE.store(true, Ordering::Relaxed);
    with_i3c2_target(|target| {
        sync_telemetry_into_target(target.server_mut().map_mut());
        target.refresh_read_buffer();
        target.unmask_irqs();
    });
    let mut sda_low_ms: u32 = 0;
    let mut last_sda_check = Instant::now();
    let mut last_telemetry_sync = Instant::now();
    let mut last_isr_seq = I3C2_ISR_ACTIVITY.load(Ordering::Relaxed);
    let mut last_isr_time = Instant::now();

    loop {
        if I3C2_BUS_HEALTHY.load(Ordering::Relaxed) {
            crate::hal::watchdog_feed();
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
                    sync_telemetry_into_target(target.server_mut().map_mut());
                    true
                } else {
                    false
                }
            });
            if synced {
                last_telemetry_sync = now;
            }
        }
        let isr_seq = I3C2_ISR_ACTIVITY.load(Ordering::Relaxed);
        if isr_seq != last_isr_seq {
            last_isr_seq = isr_seq;
            last_isr_time = now;
        } else if now
            .checked_duration_since(last_isr_time)
            .map(|d| d.as_millis())
            .unwrap_or(0)
            >= 150
        {
            last_isr_time = now;
            // After 150 ms with zero I3C2_EV/ER activity, no valid frame is in flight;
            // recover unconditionally (including wedged partial RX frames where write_len > 0).
            with_i3c2_target(|target| {
                target.soft_recover_preserve_addr();
            });
        }
        Timer::after_millis(1).await;
    }
}

// ---------------------------------------------------------------------------
// Native I2C target (`bus_i2c`) — static-address cold boot
// ---------------------------------------------------------------------------

#[cfg(bus_i2c)]
#[inline(always)]
fn arm_i2c2_irqs() {
    embassy_stm32::pac::I2C2.cr1().modify(|w| {
        w.set_addrie(true);
        w.set_errie(true);
    });
}

#[cfg(bus_i2c)]
#[inline(never)]
fn reset_i2c2(full_rcc_reset: bool) {
    let i2c = embassy_stm32::pac::I2C2;
    let oar1 = i2c.oar1().read();
    let timingr = i2c.timingr().read();
    i2c.cr1().modify(|w| w.set_pe(false));
    if full_rcc_reset {
        embassy_stm32::pac::RCC
            .apb1lrstr()
            .modify(|w| w.set_i2c2rst(true));
        embassy_stm32::pac::RCC
            .apb1lrstr()
            .modify(|w| w.set_i2c2rst(false));
        i2c.timingr().write_value(timingr);
        i2c.oar1().write_value(oar1);
    }
    i2c.icr().write(|w| w.0 = 0xFFFF_FFFF);
    i2c.cr1().modify(|w| w.set_pe(true));
    arm_i2c2_irqs();
}

#[cfg(bus_i2c)]
pub fn init_i2c_target(
    target_node_id: u8,
    i2c: embassy_stm32::i2c::I2c<'static, embassy_stm32::mode::Blocking, embassy_stm32::i2c::Master>,
    initial_motors: [SharedServoState; N_MOTORS],
) {
    let server = RegServer::new(build_multibus_map(&initial_motors));
    let Ok(mut target) = Stm32I2cTarget::new(i2c, target_node_id, server) else {
        return;
    };
    target.enable_bootloader(barefoc_stm32::bootloader::default_target());
    target.set_write_frame_hook(Some(bootloader_write_hook));
    sync_telemetry_into_target(target.server_mut().map_mut());

    // SAFETY: the store is written exactly once during cold boot, before the
    // I2C2_EV/ER and TIM6 interrupt handlers are enabled.
    unsafe {
        (*core::ptr::addr_of_mut!(I2C_TARGET_STORE)).write(target);
    }
    I2C_TARGET_READY.store(true, Ordering::Release);
    arm_i2c2_irqs();
}

/// Service I2C2 event/error activity from hardware ISR context (`I2C2_EV`/`I2C2_ER`).
#[cfg(bus_i2c)]
#[inline(never)]
unsafe fn service_i2c2_isr() {
    if !I2C_TARGET_READY.load(Ordering::Acquire) {
        return;
    }
    // SAFETY: initialized in `init_i2c_target` before interrupts are enabled.
    let target = unsafe { &mut *(&raw mut I2C_TARGET_STORE).cast::<I2cTargetType>() };
    for _ in 0..16 {
        match target.service_once::<embassy_stm32::peripherals::I2C2>() {
            Ok(ServiceOutcome::Idle) => break,
            Ok(ServiceOutcome::WritePhase { bytes }) => {
                record_host_bus_activity();
                if bytes > 2 {
                    latch_write_phase_to_shared_dc(target.server_mut().map_mut());
                }
            }
            Ok(ServiceOutcome::ReadPhase { .. }) => {
                record_host_bus_activity();
            }
            Ok(ServiceOutcome::WriteRejected { .. }) => {}
            Err(_) => {
                reset_i2c2(false);
                break;
            }
        }
    }
    arm_i2c2_irqs();
}

#[cfg(bus_i2c)]
#[interrupt]
unsafe fn I2C2_EV() {
    unsafe { service_i2c2_isr() };
}

#[cfg(bus_i2c)]
#[interrupt]
unsafe fn I2C2_ER() {
    unsafe { service_i2c2_isr() };
}

#[cfg(bus_i2c)]
fn with_i2c2_target<R>(f: impl FnOnce(&mut I2cTargetType) -> R) -> R {
    cortex_m::interrupt::free(|_| {
        // SAFETY: interrupts are masked; no other context touches I2C_TARGET_STORE.
        let target = unsafe { &mut *(&raw mut I2C_TARGET_STORE).cast::<I2cTargetType>() };
        f(target)
    })
}

#[cfg(bus_i2c)]
#[embassy_executor::task]
pub async fn i2c_target_task() {
    // Reuse the generic host-bus liveness/health flags (shared state module).
    I3C_TARGET_ALIVE.store(true, Ordering::Relaxed);
    let mut sda_low_ms: u32 = 0;
    loop {
        if I3C2_BUS_HEALTHY.load(Ordering::Relaxed) {
            crate::hal::watchdog_feed();
        }
        let sda_low =
            embassy_stm32::pac::GPIOB.idr().read().idr(4) == embassy_stm32::pac::gpio::vals::Idr::Low;
        let bus_busy = embassy_stm32::pac::I2C2.isr().read().busy();
        if !sda_low {
            sda_low_ms = 0;
            I3C2_BUS_HEALTHY.store(true, Ordering::Relaxed);
        } else if !bus_busy {
            sda_low_ms = sda_low_ms.saturating_add(1);
            if sda_low_ms >= 50 {
                I3C2_BUS_HEALTHY.store(false, Ordering::Relaxed);
                cortex_m::interrupt::free(|_| reset_i2c2(true));
                sda_low_ms = 0;
            }
        }
        with_i2c2_target(|target| sync_telemetry_into_target(target.server_mut().map_mut()));
        Timer::after_millis(1).await;
    }
}