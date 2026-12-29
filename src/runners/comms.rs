use core::sync::atomic::Ordering;

use barefoc_core::control_table::{
    CMD_SAVE_CONFIG, CMD_SCAN_SENSORS, REG_SCAN_SENSOR0, REG_SCAN_SENSOR1, REG_SCAN_SENSOR2,
    REG_SCAN_SENSOR3, REG_SCAN_SENSOR_COUNT, REG_SENSOR0_BUS_ADDR, REG_SENSOR0_TYPE,
    SCAN_SENSOR_RECORD_SIZE, SCAN_SENSOR_SLOTS,
};
use barefoc_drivers::comms::RegisterBridge;
use barefoc_multibus::profile::{
    multi_motor_profile_into, register_save_config_hook,
    register_sensor_map_hook, sync_rw_from_bridge_multi, MultiMotorState,
};
use barefoc_multibus::table::HookResult;
use barefoc_multibus::transport::RegServer;
use barefoc_multibus::{register_coupling_mask_hook, REG_COUPLING_MASK_OFFSET};
#[cfg(bus_i3c)]
use barefoc_stm32::bus_target_i3c::{ServiceOutcome, Stm32I3cTarget};
#[cfg(bus_i2c)]
use barefoc_stm32::bus_target_i2c::{ServiceOutcome, Stm32I2cTarget};
#[cfg(bus_uart_multibus)]
use barefoc_stm32::bus_target_uart_multibus::{
    MultibusServiceOutcome, Stm32UartMultibusTarget, UartMultibusPins,
};
#[cfg(bus_uart_multibus)]
use barefoc_core::traits::uid::HardwareUid;
use embassy_executor::InterruptExecutor;
use embassy_stm32::interrupt;
#[cfg(bus_i3c)]
use embassy_stm32::interrupt::InterruptExt;
#[cfg(bus_i3c)]
use embassy_time::Instant;
use embassy_time::Timer;
#[cfg(bus_i3c)]
use crate::log::rprintln;

use super::board::{
    clamp_coupling_mask, HostBusRawMutex, SharedServoState,
    ACTIVE_NODE_ID, HOST_BUS_LAST_MS, HOST_BUS_SEEN, I3C2_BUS_HEALTHY, I3C_TARGET_ALIVE,
    RW_SYNC_NEEDED, REBOOT_APP_REQUESTED, SAVE_CONFIG_REQUESTED, SCAN_RESULTS_DIRTY,
    SCAN_SENSORS_REQUESTED,
    SENSOR_PROXY_REQUESTED, SENSOR_PROXY_RESULT_DIRTY, SHARED_CONTROL_TABLE, SHARED_DC,
};
use crate::bsp::N_MOTORS;

use barefoc_multibus::{I2cProxyStaging, SensorLutStaging};

static SHARED_SENSOR_LUTS: embassy_sync::blocking_mutex::Mutex<
    HostBusRawMutex,
    core::cell::RefCell<SensorLutStaging>,
> = embassy_sync::blocking_mutex::Mutex::new(core::cell::RefCell::new(SensorLutStaging::new()));

/// Seed the boot-loaded per-motor `SensorLut1D<16>` array into the MultiBus bridge.
pub fn set_boot_sensor_luts(luts: [barefoc_core::sensors::lut::SensorLut1D<16>; 4]) {
    SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().set_boot_luts(luts));
}

/// Publish unlinearized raw shaft angles (before `SensorLut1D` & `zero_offset`).
pub fn publish_raw_angles(angles: &[f32]) {
    SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().publish_raw_angles(angles));
}

/// Apply any pending `REG_SENSOR_LUT_CTRL` command to `luts` from the 1 kHz motor task.
pub fn apply_pending_sensor_lut_cmd(
    luts: &mut [barefoc_core::sensors::lut::SensorLut1D<16>; 4],
) -> bool {
    SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().apply_pending_cmd(luts))
}

fn sensor_lut_ctrl_hook<const N: usize, B: RegisterBridge>(
    ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&cmd) = bytes.first() {
        let queued = SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().queue_ctrl(ctx.selected(), cmd));
        if queued {
            return HookResult::SelfClear;
        }
    }
    HookResult::Applied
}

fn sensor_lut_index_hook<const N: usize, B: RegisterBridge>(
    ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&raw_idx) = bytes.first() {
        SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().select_index(ctx.selected(), raw_idx));
    }
    HookResult::Applied
}

fn sensor_lut_raw_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().stage_raw_bytes(bytes));
    HookResult::Applied
}

fn sensor_lut_mech_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().stage_mech_bytes(bytes));
    HookResult::Applied
}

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
            if barefoc_core::is_valid_node_id(id) {
                id
            } else {
                ACTIVE_NODE_ID.load(Ordering::Relaxed)
            }
        };
        crate::hal::watchdog_clear_boot_guard();
        #[cfg(has_bootloader)]
        {
            // Transport-agnostic helper: records the active bus on the
            // handoff (mailbox written by enter_bareboot itself), then
            // disarms + resets. No pre-written mailbox here — the helper
            // is the single writer, with the protocol bus encoding.
            let mut helper = crate::hal::bareboot_helper();
            #[cfg(bus_uart_multibus)]
            helper.set_active_bus(bareboot_helper::BUS_TYPE_UART_MULTIBUS, active_node_id);
            #[cfg(not(bus_uart_multibus))]
            helper.set_active_bus(bareboot_helper::BUS_TYPE_I2C, active_node_id);
            #[cfg(mcu_stm32g431cb)]
            helper.enter(&mut barefoc_stm32::stm32g4::Stm32G4Bootloader::new());
            #[cfg(not(mcu_stm32g431cb))]
            helper.enter(&mut barefoc_stm32::stm32h5::Stm32H5Bootloader::new());
        }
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

fn reboot_app_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if bytes.first().copied() == Some(barefoc_multibus::profile::CMD_REBOOT_APP) {
        REBOOT_APP_REQUESTED.store(true, Ordering::Release);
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

static I2C_PROXY_STAGING: embassy_sync::blocking_mutex::Mutex<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    core::cell::RefCell<I2cProxyStaging>,
> = embassy_sync::blocking_mutex::Mutex::new(core::cell::RefCell::new(I2cProxyStaging::new()));

fn i2c_proxy_addr_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&addr) = bytes.first() {
        let addr7 = I2C_PROXY_STAGING.lock(|p| p.borrow_mut().set_addr(addr));
        SHARED_DC.lock(|dc| {
            let mut s = dc.borrow_mut();
            s.sensor_proxy.bus = barefoc_core::SENSOR_PROXY_BUS_I2C;
            s.sensor_proxy.target = addr7;
        });
    }
    HookResult::Applied
}

fn i2c_proxy_len_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&len) = bytes.first() {
        I2C_PROXY_STAGING.lock(|p| p.borrow_mut().set_len(len));
    }
    HookResult::Applied
}

fn i2c_proxy_reg_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&reg) = bytes.first() {
        I2C_PROXY_STAGING.lock(|p| p.borrow_mut().set_reg(reg));
    }
    HookResult::Applied
}

fn i2c_proxy_data_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    let start = offset
        .saturating_sub(barefoc_multibus::profile::REG_I2C_PROXY_DATA) as usize;
    I2C_PROXY_STAGING.lock(|p| p.borrow_mut().write_data(start, bytes));
    HookResult::Applied
}

fn i2c_proxy_cmd_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&cmd) = bytes.first() {
        if let Some(req) = I2C_PROXY_STAGING.lock(|p| p.borrow().build_request(cmd)) {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.sensor_proxy = req;
                s.sensor_proxy_status = barefoc_core::SENSOR_PROXY_STATUS_BUSY;
            });
            SENSOR_PROXY_REQUESTED.store(true, Ordering::Release);
            return HookResult::SelfClear;
        }
    }
    HookResult::Applied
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

fn name_write_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    let mut tmp = [0u8; 16];
    let n = bytes.len().min(tmp.len());
    tmp[..n].copy_from_slice(&bytes[..n]);
    let s = core::str::from_utf8(tmp.split(|&b| b == 0).next().unwrap_or(&[])).unwrap_or("");
    SHARED_CONTROL_TABLE.lock(|ct| {
        let mut table = ct.borrow_mut();
        match offset {
            barefoc_multibus::profile::REG_BOARD_NAME => table.set_board_name(s),
            barefoc_multibus::profile::REG_JOINT0_NAME => table.set_joint_name(0, s),
            barefoc_multibus::profile::REG_JOINT1_NAME => table.set_joint_name(1, s),
            barefoc_multibus::profile::REG_JOINT2_NAME => table.set_joint_name(2, s),
            barefoc_multibus::profile::REG_JOINT3_NAME => table.set_joint_name(3, s),
            _ => {}
        }
    });
    HookResult::Applied
}

static SENSOR_ANGLE_PLANE_DIRTY_MASK: core::sync::atomic::AtomicU8 =
    core::sync::atomic::AtomicU8::new(0);

/// Atomically drain the bitmask of sensor slots whose TMAG5273 angle plane was updated via MultiBus.
pub fn take_angle_plane_dirty_mask() -> u8 {
    SENSOR_ANGLE_PLANE_DIRTY_MASK.swap(0, Ordering::AcqRel)
}

fn sensor_angle_planes_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    let base = barefoc_multibus::profile::REG_SENSOR_ANGLE_PLANES;
    let start_slot = offset.saturating_sub(base) as usize;
    let mut dirty = 0u8;
    SHARED_CONTROL_TABLE.lock(|ct| {
        let mut table = ct.borrow_mut();
        for (i, &raw) in bytes.iter().enumerate() {
            let slot = start_slot + i;
            if slot < 4 {
                let plane = if raw <= 2 { raw } else { 0 };
                table.set_sensor_angle_plane(slot, plane);
                dirty |= 1u8 << slot;
            }
        }
    });
    if dirty != 0 {
        SENSOR_ANGLE_PLANE_DIRTY_MASK.fetch_or(dirty, Ordering::Release);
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
        if bytes[0] & !0x3F != 0 {
            return HookResult::SelfClear;
        }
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
pub type TargetType = Stm32I3cTarget<'static, MultiMotorState<N_MOTORS, SharedServoState>, 1008, 228>;
#[cfg(bus_i3c)]
pub static mut TARGET_STORE: core::mem::MaybeUninit<TargetType> = core::mem::MaybeUninit::uninit();

#[cfg(bus_i2c)]
pub type I2cTargetType = Stm32I2cTarget<'static, MultiMotorState<N_MOTORS, SharedServoState>, 1008, 228>;
#[cfg(bus_i2c)]
static mut I2C_TARGET_STORE: core::mem::MaybeUninit<I2cTargetType> = core::mem::MaybeUninit::uninit();

/// Register map shared by both target adapters; telemetry sync only needs this.
type TargetMap =
    barefoc_multibus::table::RegMap<MultiMotorState<N_MOTORS, SharedServoState>, 1008, 228>;

// ---------------------------------------------------------------------------
// UART Multibus / RS-485 target (`bus_uart_multibus`)
// ---------------------------------------------------------------------------

#[cfg(bus_uart_multibus)]
pub type UartMultibusTargetType =
    Stm32UartMultibusTarget<MultiMotorState<N_MOTORS, SharedServoState>, 1008, 228>;

#[cfg(bus_uart_multibus)]
static mut UART_MULTIBUS_TARGET_STORE: core::mem::MaybeUninit<UartMultibusTargetType> =
    core::mem::MaybeUninit::uninit();

#[cfg(bus_uart_multibus)]
fn parse_bsp_pin(meta: &crate::bsp::PinMeta) -> (char, u8) {
    let name = meta.name.trim();
    let mut chars = name.chars();
    let mut port = chars.next().unwrap_or('A').to_ascii_uppercase();
    if port == 'P' {
        port = chars.next().unwrap_or('A').to_ascii_uppercase();
    }
    let rest: String = chars.collect();
    let pin = rest.trim_start_matches('_').parse::<u8>().unwrap_or(0);
    (port, pin)
}

/// Map the generated `PIN_COMM_*` BSP constants onto the HAL's pin config.
#[cfg(bus_uart_multibus)]
fn uart_multibus_pins() -> UartMultibusPins {
    let mut pins = UartMultibusPins::default();
    if let Some(meta) = crate::bsp::PIN_COMM_TX_SCL.as_ref() {
        let (port, pin) = parse_bsp_pin(meta);
        pins.tx_port = port;
        pins.tx_pin = pin;
    }
    if let Some(meta) = crate::bsp::PIN_COMM_RX_SDA.as_ref() {
        let (port, pin) = parse_bsp_pin(meta);
        pins.rx_port = port;
        pins.rx_pin = pin;
    }
    pins.de = crate::bsp::PIN_COMM_DE.as_ref().map(|meta| {
        let (port, pin) = parse_bsp_pin(meta);
        (port, pin, meta.inverted)
    });
    pins
}

/// Build the multibus register server and initialize the polling UART
/// Multibus target (115200 boot tier; session baud adopted from the mailbox by
/// the caller through `dynamic_node_id`).
#[cfg(bus_uart_multibus)]
#[inline(never)]
pub fn init_uart_multibus_target(
    node_id: u8,
    initial_motors: [barefoc_core::kinematics::SharedServoState; N_MOTORS],
) {
    let mut map_store = core::mem::MaybeUninit::<TargetMap>::uninit();
    let map_ptr = map_store.as_mut_ptr();
    build_multibus_map_into(unsafe { &mut *map_ptr }, &initial_motors);
    let server = RegServer::new(unsafe { core::ptr::read(map_ptr) });

    let uid = barefoc_stm32::Stm32Uid::read().uid_bytes();
    let node_uid = barefoc_core::math::fasthash::fasthash64(
        &uid[..12],
        barefoc_core::math::fasthash::KATAPULT_SEED,
    );
    let mut target = Stm32UartMultibusTarget::new_with_mailbox_pins(
        server,
        node_id,
        crate::bsp::COMM_BITRATE,
        barefoc_stm32::bootloader::read_soft_reset_mailbox().as_ref(),
        node_uid,
        uart_multibus_pins(),
    );
    target.enable_bootloader(barefoc_stm32::bootloader::default_target());
    target.set_write_frame_hook(Some(bootloader_write_hook));

    // SAFETY: written once during cold boot before the task starts.
    unsafe {
        (*core::ptr::addr_of_mut!(UART_MULTIBUS_TARGET_STORE)).write(target);
    }
}

#[cfg(bus_uart_multibus)]
fn with_uart_multibus_target<R>(f: impl FnOnce(&mut UartMultibusTargetType) -> R) -> R {
    // SAFETY: initialized before the task starts; the task is the only owner.
    let target = unsafe { &mut *(&raw mut UART_MULTIBUS_TARGET_STORE).cast::<UartMultibusTargetType>() };
    f(target)
}

#[cfg(bus_uart_multibus)]
fn sync_telemetry_uart_multibus() {
    let (selected, motors) = SHARED_DC.lock(|s| {
        let s = s.borrow();
        (s.selected_motor, s.motors)
    });
    let rw_dirty = RW_SYNC_NEEDED.swap(false, Ordering::AcqRel);
    with_uart_multibus_target(|target| {
        let map = target.server_mut().map_mut();
        let _ = map.handler().set_selected(selected);
        for i in 0..N_MOTORS {
            map.handler().motors[i] = motors[i];
        }
        if rw_dirty || map.handler().rw_dirty {
            sync_rw_from_bridge_multi(map);
        }
    });
}

/// Poll the RS-485 target continuously (no interrupts), ticking the parser
/// and baud watchdog once per millisecond.
#[cfg(bus_uart_multibus)]
#[embassy_executor::task]
pub async fn uart_multibus_task() {
    let mut tick: u32 = 0;
    loop {
        let outcome = with_uart_multibus_target(|target| target.service_once());
        match outcome {
            MultibusServiceOutcome::Idle | MultibusServiceOutcome::Ignored { .. } => {}
            MultibusServiceOutcome::ControlHandled
            | MultibusServiceOutcome::RegisterWrite { .. }
            | MultibusServiceOutcome::RegisterRead { .. } => record_host_bus_activity(),
        }
        tick = tick.wrapping_add(1);
        if tick % 10 == 0 {
            with_uart_multibus_target(|target| target.tick_1ms());
        }
        if tick % 100 == 0 {
            sync_telemetry_uart_multibus();
        }
        Timer::after_micros(100).await;
    }
}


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

fn apply_shared_dc_latch(sel: u8, motors: [SharedServoState; N_MOTORS]) {
    SHARED_DC.lock(|s| {
        let mut s = s.borrow_mut();
        s.selected_motor = sel;
        for i in 0..N_MOTORS {
            s.motors[i].copy_rw_from(&motors[i].0);
        }
    });
}

#[cfg(bus_i3c)]
fn latch_write_phase_to_shared_dc(map: &mut TargetMap) {
    let handler = map.handler();
    let sel = handler.selected();
    let motors = handler.motors;
    apply_shared_dc_latch(sel, motors);
}

// Compile-time packed offsets for the sync path: `aligned_offset()` is a
// `const fn` linear search over `RegisterId::ALL`; binding these as `const`
// forces compile-time evaluation so the (interrupt-masked) sync window
// never pays the search. Canonical→packed translation cost is zero here.
const OFF_CALIB_CMD: u16 =
    barefoc_drivers::comms::registers::RegisterId::CalibCommand.aligned_offset();
const OFF_SENSOR_PROXY_DATA: u16 =
    barefoc_drivers::comms::registers::RegisterId::SensorProxyData.aligned_offset();
const OFF_SENSOR_PROXY_STATUS: u16 =
    barefoc_drivers::comms::registers::RegisterId::SensorProxyStatus.aligned_offset();
const OFF_SAMPLE_TS: u16 =
    barefoc_drivers::comms::registers::RegisterId::SampleTimestampUs.aligned_offset();
const OFF_SAMPLE_LOOP: u16 =
    barefoc_drivers::comms::registers::RegisterId::SampleLoopTimeUs.aligned_offset();
const OFF_RAW_ANGLE: u16 =
    barefoc_drivers::comms::registers::RegisterId::RawSensorAngle.aligned_offset();
const OFF_PHASE_CUR_A: u16 =
    barefoc_drivers::comms::registers::RegisterId::PhaseCurrentA.aligned_offset();
const OFF_PHASE_CUR_B: u16 =
    barefoc_drivers::comms::registers::RegisterId::PhaseCurrentB.aligned_offset();
const OFF_PHASE_CUR_C: u16 =
    barefoc_drivers::comms::registers::RegisterId::PhaseCurrentC.aligned_offset();

/// Incremental telemetry sync that yields `BASEPRI=0x10` between small batches
/// of registers so `TIM7` (`P1`) can service `ADDR`/`STOPF`/`prefill_read`
/// within tens of microseconds instead of being masked for ~3.5 ms.
#[cfg(bus_i2c)]
fn sync_telemetry_into_target_chunked() {
    use barefoc_drivers::comms::registers::RegisterId;
    use barefoc_multibus::profile::REG_MOTOR_SELECT;

    // 1. Copy shared state outside `BASEPRI=0x10` (or with short locks),
    //    then apply header + HIL telemetry in one short critical window.
    let (dc_motors, dc_coupling, dc_smap) = SHARED_DC.lock(|s| {
        let s = s.borrow();
        let mut smap4 = [0u8; 4];
        for i in 0..N_MOTORS.min(4) {
            smap4[i] = s.sensor_map[i];
        }
        (s.motors, s.coupling_mask, smap4)
    });
    let rw_dirty = RW_SYNC_NEEDED.swap(false, Ordering::AcqRel);
    let scan_dirty = SCAN_RESULTS_DIRTY.swap(false, Ordering::AcqRel);
    let proxy_dirty = SENSOR_PROXY_RESULT_DIRTY.swap(false, Ordering::AcqRel);
    let (ts, loop_us, raw_angle, ia, ib, ic) = SHARED_CONTROL_TABLE.lock(|ct| {
        let t = ct.borrow();
        (
            t.sample_timestamp_us(),
            t.sample_loop_time_us(),
            t.raw_sensor_angle(),
            t.phase_current_a(),
            t.phase_current_b(),
            t.phase_current_c(),
        )
    });

    let (live_selected, handler_rw_dirty) = with_i2c2_map(|target| {
        let map = target.server_mut().map_mut();
        // `map.handler().selected()` is authoritative for host MotorSelect
        // writes (updated in TIM7). Never revert it to a stale `SHARED_DC`
        // snapshot taken before a concurrent write.
        let sel = map.handler().selected();
        let dirty = map.handler().rw_dirty;
        (sel, dirty)
    });
    let write_pending = WRITE_FRAME_PENDING.load(Ordering::Acquire);
    for i in 0..N_MOTORS {
        with_i2c2_map(|target| {
            let dst = &mut target.server_mut().map_mut().handler().motors[i].0;
            if rw_dirty && !write_pending {
                // Firmware explicitly changed RW state (e.g. calib finish,
                // fault disarm, calib_cmd clear): push the full snapshot.
                *dst = dc_motors[i];
            } else {
                // Normal telemetry sync: only refresh runner-owned RO fields
                // so a concurrent TIM7 host write (`enabled`, `calib_cmd`,
                // `target`, `controller_mode`, ...) is never clobbered.
                dst.copy_ro_from(&dc_motors[i]);
            }
        });
    }
    if (rw_dirty || handler_rw_dirty) && !write_pending {
        with_i2c2_map(|target| {
            let map = target.server_mut().map_mut();
            sync_rw_from_bridge_multi(map);
            let _ = map.set(REG_COUPLING_MASK_OFFSET, &[dc_coupling]);
            let _ = map.set(REG_SENSOR_MAP_MULTIBUS, &dc_smap);
            if rw_dirty {
                let sel = (map.handler().selected() as usize).min(N_MOTORS - 1);
                let _ = map.set(OFF_CALIB_CMD, &[dc_motors[sel].calib_cmd]);
            }
        });
    } else if rw_dirty && write_pending {
        // Defer firmware RW push until TIM7 drains the pending host frame.
        RW_SYNC_NEEDED.store(true, Ordering::Release);
    }
    for (off, bytes) in [
        (OFF_SAMPLE_TS, &ts.to_le_bytes()[..]),
        (OFF_SAMPLE_LOOP, &loop_us.to_le_bytes()[..]),
        (OFF_RAW_ANGLE, &raw_angle.to_le_bytes()[..]),
        (OFF_PHASE_CUR_A, &ia.to_le_bytes()[..]),
        (OFF_PHASE_CUR_B, &ib.to_le_bytes()[..]),
        (OFF_PHASE_CUR_C, &ic.to_le_bytes()[..]),
    ] {
        with_i2c2_map(|target| {
            let _ = target.server_mut().map_mut().set(off, bytes);
        });
    }
    let mag_slots = [
        barefoc_multibus::profile::REG_MAG_SLOT0,
        barefoc_multibus::profile::REG_MAG_SLOT1,
        barefoc_multibus::profile::REG_MAG_SLOT2,
        barefoc_multibus::profile::REG_MAG_SLOT3,
    ];
    for (idx, &slot_off) in mag_slots.iter().enumerate() {
        let mut buf = [0u8; 16];
        if let Some(m) = dc_motors.get(idx) {
            buf[0..4].copy_from_slice(&m.mag_x.to_le_bytes());
            buf[4..8].copy_from_slice(&m.mag_y.to_le_bytes());
            buf[8..12].copy_from_slice(&m.mag_z.to_le_bytes());
            buf[12..16].copy_from_slice(&m.mag_norm.to_le_bytes());
        }
        with_i2c2_map(|target| {
            let _ = target.server_mut().map_mut().set(slot_off, &buf);
        });
    }

    if scan_dirty {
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
        const OFF_COUNT: u16 = RegisterId::ScanSensorCount.aligned_offset();
        const OFF_S0: u16 = RegisterId::ScanSensor0.aligned_offset();
        with_i2c2_map(|target| {
            let map = target.server_mut().map_mut();
            let _ = map.set(OFF_COUNT, &[count]);
            for (slot, rec) in records.iter().enumerate() {
                let _ = map.set(OFF_S0 + (slot as u16) * 4, rec);
            }
        });
    }

    if proxy_dirty {
        let (data, status) = SHARED_DC.lock(|s| {
            let s = s.borrow();
            (s.sensor_proxy.data, s.sensor_proxy_status)
        });
        with_i2c2_map(|target| {
            let map = target.server_mut().map_mut();
            let _ = map.set(OFF_SENSOR_PROXY_DATA, &data);
            let _ = map.set(OFF_SENSOR_PROXY_STATUS, &[status]);
            let _ = map.set(barefoc_multibus::profile::REG_I2C_PROXY_DATA, &data[..8]);
            let _ = map.set(barefoc_multibus::profile::REG_I2C_PROXY_STATUS, &[status]);
        });
    }

    // 2. Refresh read-only telemetry registers one at a time: format outside
    //    the critical section, then hold PRIMASK=1 only for the 4-byte copy.
    let sel = (live_selected as usize).min(N_MOTORS - 1);
    let (lut_flags, lut_len, lut_idx, lut_raw, lut_mech, lut_dirty, raw_angle_sel) =
        SHARED_SENSOR_LUTS.lock(|s| {
            let mut st = s.borrow_mut();
            let dirty = st.staged_dirty;
            st.staged_dirty = false;
            let lut = &st.luts[sel.min(3)];
            (
                lut.flags_byte(),
                lut.len,
                st.staged_index,
                st.staged_raw,
                st.staged_mech,
                dirty,
                st.raw_angles[sel.min(3)],
            )
        });
    with_i2c2_map(|target| {
        let map = target.server_mut().map_mut();
        let _ = map.set(barefoc_multibus::profile::REG_SENSOR_LUT_FLAGS, &[lut_flags]);
        let _ = map.set(barefoc_multibus::profile::REG_SENSOR_LUT_LEN, &[lut_len]);
        let _ = map.set(
            barefoc_multibus::profile::REG_RAW_ANGLE,
            &raw_angle_sel.to_le_bytes(),
        );
        if (lut_dirty || handler_rw_dirty) && !write_pending {
            let _ = map.set(barefoc_multibus::profile::REG_SENSOR_LUT_INDEX, &[lut_idx]);
            let _ = map.set(
                barefoc_multibus::profile::REG_SENSOR_LUT_RAW,
                &lut_raw.to_le_bytes(),
            );
            let _ = map.set(
                barefoc_multibus::profile::REG_SENSOR_LUT_MECH,
                &lut_mech.to_le_bytes(),
            );
        }
    });
    for id in RegisterId::ALL {
        let offset = id.aligned_offset();
        if id.is_read_only() && offset != REG_MOTOR_SELECT {
            let width = id.expected_size();
            let res = if (id as u8) <= 0x6C {
                SharedServoState(dc_motors[sel]).read_reg(id)
            } else {
                SharedServoState(dc_motors[0]).read_reg(id)
            };
            if let Ok(val) = res {
                let mut buf = [0u8; 16];
                if let Ok(n) = val.to_bytes(&mut buf) {
                    let len = width.min(n);
                    with_i2c2_map(|target| {
                        if !target.match_pending::<embassy_stm32::peripherals::I2C2>() {
                            let _ = target.server_mut().map_mut().set(offset, &buf[..len]);
                        }
                    });
                }
            }
        }
    }
}

/// Fill `multibus_map` in place (typically a static placement). The
/// by-value-returning form overflows small SRAM stacks: the multi-KiB
/// `RegMap` return copy in this call chain dipped below the Embassy task
/// pool and corrupted its claim state during cold boot.
#[inline(never)]
pub fn build_multibus_map_into(
    multibus_map: &mut barefoc_multibus::table::RegMap<MultiMotorState<N_MOTORS, SharedServoState>, 1008, 228>,
    initial_motors: &[barefoc_core::kinematics::SharedServoState; N_MOTORS],
) {
    let bridge_motors: [SharedServoState; N_MOTORS] =
        core::array::from_fn(|i| SharedServoState(initial_motors[i]));
    multi_motor_profile_into(multibus_map, bridge_motors);

    let _ = register_save_config_hook(multibus_map, multibus_save_config_hook);
    let _ = register_coupling_mask_hook(multibus_map, coupling_mask_hook);

    let (boot_coupling, boot_smap) = SHARED_DC.lock(|dc| {
        let s = dc.borrow();
        let mut smap4 = [0u8; 4];
        for i in 0..N_MOTORS.min(4) {
            smap4[i] = s.sensor_map[i];
        }
        (s.coupling_mask, smap4)
    });
    let mut slot_masks = if crate::bsp::SENSOR_SLOTS.is_empty() {
        SHARED_CONTROL_TABLE.lock(|ct| {
            let table = ct.borrow();
            core::array::from_fn(|i| table.sensor_supported_mask(i))
        })
    } else {
        [barefoc_core::control_table::SENSOR_MASK_LOCKED_BIT; 4]
    };
    if !crate::bsp::SENSOR_SLOTS.is_empty() {
        for (slot_idx, slot_mask) in slot_masks.iter_mut().enumerate() {
            if let Some(meta) = crate::bsp::SENSOR_SLOTS.get(slot_idx) {
                *slot_mask = barefoc_core::control_table::encode_slot_supported_mask(
                    meta.supported_mask,
                    meta.runtime_configurable,
                );
            }
        }
    }
    barefoc_multibus::seed_kinematics_boot_state(
        multibus_map,
        boot_coupling,
        &boot_smap,
        &slot_masks,
    );
    let _ = register_sensor_map_hook(multibus_map, sensor_map_hook);

    const OFF_CMD_SCAN: u16 = barefoc_drivers::comms::registers::RegisterId::CmdScanSensors.aligned_offset();
    const OFF_PROXY_CMD: u16 = barefoc_drivers::comms::registers::RegisterId::SensorProxyCmd.aligned_offset();
    const OFF_T0: u16 = barefoc_drivers::comms::registers::RegisterId::Sensor0Type.aligned_offset();
    const OFF_A0: u16 = barefoc_drivers::comms::registers::RegisterId::Sensor0BusAddr.aligned_offset();
    let _ = multibus_map.set_write_hook(OFF_CMD_SCAN, cmd_scan_sensors_hook);
    let _ = multibus_map.set_write_hook(OFF_PROXY_CMD, sensor_proxy_cmd_hook);
    let _ = multibus_map.set_write_hook(
        barefoc_multibus::profile::REG_SENSOR_LUT_CTRL,
        sensor_lut_ctrl_hook,
    );
    let _ = multibus_map.set_write_hook(
        barefoc_multibus::profile::REG_SENSOR_LUT_INDEX,
        sensor_lut_index_hook,
    );
    let _ = multibus_map.set_write_hook(
        barefoc_multibus::profile::REG_SENSOR_LUT_RAW,
        sensor_lut_raw_hook,
    );
    let _ = multibus_map.set_write_hook(
        barefoc_multibus::profile::REG_SENSOR_LUT_MECH,
        sensor_lut_mech_hook,
    );
    let _ = multibus_map.set(barefoc_multibus::profile::REG_REBOOT_APP, &[0]);
    let _ = multibus_map.set_write_hook(
        barefoc_multibus::profile::REG_REBOOT_APP,
        reboot_app_hook,
    );
    let _ = multibus_map.set(barefoc_multibus::profile::REG_I2C_PROXY_CMD, &[0]);
    let _ = multibus_map.set(barefoc_multibus::profile::REG_I2C_PROXY_STATUS, &[0]);
    let _ = multibus_map.set(barefoc_multibus::profile::REG_I2C_PROXY_ADDR, &[0]);
    let _ = multibus_map.set(barefoc_multibus::profile::REG_I2C_PROXY_LEN, &[0]);
    let _ = multibus_map.set(barefoc_multibus::profile::REG_I2C_PROXY_REG, &[0]);
    let _ = multibus_map.set(barefoc_multibus::profile::REG_I2C_PROXY_DATA, &[0u8; 8]);
    let _ = multibus_map.set_write_hook(
        barefoc_multibus::profile::REG_I2C_PROXY_CMD,
        i2c_proxy_cmd_hook,
    );
    let _ = multibus_map.set_write_hook(
        barefoc_multibus::profile::REG_I2C_PROXY_ADDR,
        i2c_proxy_addr_hook,
    );
    let _ = multibus_map.set_write_hook(
        barefoc_multibus::profile::REG_I2C_PROXY_LEN,
        i2c_proxy_len_hook,
    );
    let _ = multibus_map.set_write_hook(
        barefoc_multibus::profile::REG_I2C_PROXY_REG,
        i2c_proxy_reg_hook,
    );
    let _ = multibus_map.set_write_hook(
        barefoc_multibus::profile::REG_I2C_PROXY_DATA,
        i2c_proxy_data_hook,
    );
    SHARED_SENSOR_LUTS.lock(|s| {
        let st = s.borrow();
        let lut0 = &st.luts[0];
        let _ = multibus_map.set(barefoc_multibus::profile::REG_SENSOR_LUT_CTRL, &[0]);
        let _ = multibus_map.set(
            barefoc_multibus::profile::REG_SENSOR_LUT_FLAGS,
            &[lut0.flags_byte()],
        );
        let _ = multibus_map.set(barefoc_multibus::profile::REG_SENSOR_LUT_LEN, &[lut0.len]);
        let _ = multibus_map.set(
            barefoc_multibus::profile::REG_SENSOR_LUT_INDEX,
            &[st.staged_index],
        );
        let _ = multibus_map.set(
            barefoc_multibus::profile::REG_SENSOR_LUT_RAW,
            &st.staged_raw.to_le_bytes(),
        );
        let _ = multibus_map.set(
            barefoc_multibus::profile::REG_SENSOR_LUT_MECH,
            &st.staged_mech.to_le_bytes(),
        );
        let _ = multibus_map.set(
            barefoc_multibus::profile::REG_RAW_ANGLE,
            &st.raw_angles[0].to_le_bytes(),
        );
    });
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
        let planes = [
            table.sensor_angle_plane(0),
            table.sensor_angle_plane(1),
            table.sensor_angle_plane(2),
            table.sensor_angle_plane(3),
        ];
        let _ = multibus_map.set(barefoc_multibus::profile::REG_SENSOR_ANGLE_PLANES, &planes);
        let _ = multibus_map.set_write_hook(
            barefoc_multibus::profile::REG_SENSOR_ANGLE_PLANES,
            sensor_angle_planes_hook,
        );
        // Seed and hook human-readable board/node and joint names (mirrors `REG_BOARD_NAME` / `REG_JOINT0..3_NAME`).
        let mut bname_buf = [0u8; 16];
        let bname = table.board_name();
        let bn_len = bname.len().min(15);
        bname_buf[..bn_len].copy_from_slice(&bname.as_bytes()[..bn_len]);
        let _ = multibus_map.set(barefoc_multibus::profile::REG_BOARD_NAME, &bname_buf);
        let _ = multibus_map.set_write_hook(barefoc_multibus::profile::REG_BOARD_NAME, name_write_hook);
        let j_offs = [
            barefoc_multibus::profile::REG_JOINT0_NAME,
            barefoc_multibus::profile::REG_JOINT1_NAME,
            barefoc_multibus::profile::REG_JOINT2_NAME,
            barefoc_multibus::profile::REG_JOINT3_NAME,
        ];
        for (j_idx, &j_off) in j_offs.iter().enumerate() {
            let mut jbuf = [0u8; 12];
            let jname = table.joint_name(j_idx);
            let jn_len = jname.len().min(11);
            jbuf[..jn_len].copy_from_slice(&jname.as_bytes()[..jn_len]);
            let _ = multibus_map.set(j_off, &jbuf);
            let _ = multibus_map.set_write_hook(j_off, name_write_hook);
        }
    });
}

/// By-value wrapper kept for the I3C target path (`init_i3c_target`).
#[inline(never)]
#[cfg(bus_i3c)]
pub fn build_multibus_map(
    initial_motors: &[barefoc_core::kinematics::SharedServoState; N_MOTORS],
) -> barefoc_multibus::table::RegMap<MultiMotorState<N_MOTORS, SharedServoState>, 1008, 228> {
    let bridge_motors: [SharedServoState; N_MOTORS] =
        core::array::from_fn(|i| SharedServoState(initial_motors[i]));
    let mut map = barefoc_multibus::table::RegMap::new(MultiMotorState::new(bridge_motors));
    build_multibus_map_into(&mut map, initial_motors);
    map
}

#[cfg(bus_i3c)]
#[inline(never)]
pub fn init_i3c_target(
    target_node_id: u8,
    initial_motors: [barefoc_core::kinematics::SharedServoState; N_MOTORS],
) {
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
    barefoc_stm32::stm32h5::platform::arm_i2c2_irqs();
}

/// PAC-only I2C2 recovery (delegated to `barefoc_stm32::stm32h5::platform`).
#[cfg(bus_i2c)]
#[inline(never)]
fn reset_i2c2(full_rcc_reset: bool) {
    barefoc_stm32::stm32h5::platform::reset_i2c2(full_rcc_reset);
}

#[cfg(bus_i2c)]
#[inline(never)]
pub fn init_i2c_target(
    target_node_id: u8,
    i2c: embassy_stm32::i2c::I2c<'static, embassy_stm32::mode::Blocking, embassy_stm32::i2c::Master>,
    initial_motors: [barefoc_core::kinematics::SharedServoState; N_MOTORS],
) {
    // Build map + target in place in statics. The by-value RegMap chain
    // (build_multibus_map -> RegServer::new -> Stm32I2cTarget::new)
    // materialized multi-KiB stack temporaries whose copy loop dipped
    // below SP into .bss, corrupting the Embassy task pool (observed
    // spawn-claim panic during cold boot).
    // Build the map in a stack placement (single map-sized slot in this
    // shallow frame), then move it into the target below. A static
    // scratch copy would raise .bss by the map size and push the task
    // pool/statics into the init stack-dip zone.
    let mut map_store = core::mem::MaybeUninit::<TargetMap>::uninit();
    let map_ptr = map_store.as_mut_ptr();
    build_multibus_map_into(unsafe { &mut *map_ptr }, &initial_motors);

    finish_i2c_target_in_store(i2c, target_node_id, map_ptr);
    sync_telemetry_into_target_chunked();
    I2C_TARGET_READY.store(true, Ordering::Release);
    arm_i2c2_irqs();
}

/// Move the built map into an `I2cTargetType` and store it in
/// `I2C_TARGET_STORE`. Separate `#[inline(never)]` frame so its
/// map-sized temporary does not nest inside `init_i2c_target`'s frame
/// (nested multi-KiB temporaries dipped below SP into `.bss`).
#[cfg(bus_i2c)]
#[inline(never)]
fn finish_i2c_target_in_store(
    i2c: embassy_stm32::i2c::I2c<'static, embassy_stm32::mode::Blocking, embassy_stm32::i2c::Master>,
    target_node_id: u8,
    map_ptr: *mut TargetMap,
) {
    // SAFETY: map_ptr is initialized by the caller and not used afterwards.
    let server = RegServer::new(unsafe { core::ptr::read(map_ptr) });
    // Never fail silently: a dropped target leaves a dead bus with IRQs armed
    // (production lockout). Panic routes to failsafe recovery -> BareBoot.
    let mut target = Stm32I2cTarget::new::<embassy_stm32::peripherals::I2C2>(
        i2c,
        target_node_id,
        server,
    )
    .expect("I2C Target binding failed");
    target.enable_bootloader(barefoc_stm32::bootloader::default_target());
    target.set_write_frame_hook(Some(bootloader_write_hook));

    // SAFETY: the store is written exactly once during cold boot, before the
    // I2C2_EV/ER and TIM6 interrupt handlers are enabled.
    unsafe {
        (*core::ptr::addr_of_mut!(I2C_TARGET_STORE)).write(target);
    }
}

#[cfg(bus_i2c)]
static WRITE_FRAME_PENDING: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// Service I2C2 event/error activity from hardware ISR context (`I2C2_EV`/`I2C2_ER`).
#[cfg(bus_i2c)]
#[inline(never)]
unsafe fn service_i2c2_isr() {
    if !I2C_TARGET_READY.load(Ordering::Acquire) {
        return;
    }
    // SAFETY: initialized in `init_i2c_target` before interrupts are enabled.
    let target = unsafe { &mut *(&raw mut I2C_TARGET_STORE).cast::<I2cTargetType>() };
    // Run the byte pump at P0, and run `service_once()` at P0 for reads,
    // repeated-START pointer latches, and <=2-byte writes so NOSTRETCH byte 0
    // is preloaded into TXDR in <1 us. Multi-byte write frames (>2 bytes)
    // invoke RegMap write hooks (`SHARED_DC`/`SHARED_CONTROL_TABLE`, which use
    // Basepri1RawMutex), so those STOPF completions defer to TIM7 (P1).
    target.pump_isr::<embassy_stm32::peripherals::I2C2>();
    if target.stage_write_frame::<embassy_stm32::peripherals::I2C2>() {
        record_host_bus_activity();
        WRITE_FRAME_PENDING.store(true, Ordering::Release);
        cortex_m::peripheral::NVIC::pend(embassy_stm32::pac::Interrupt::TIM7);
    }
    for _ in 0..16 {
        match target.service_once::<embassy_stm32::peripherals::I2C2>() {
            Ok(ServiceOutcome::Idle) => break,
            Ok(ServiceOutcome::WritePhase { bytes }) => {
                record_host_bus_activity();
                if bytes > 2 {
                    WRITE_FRAME_PENDING.store(true, Ordering::Release);
                    cortex_m::peripheral::NVIC::pend(embassy_stm32::pac::Interrupt::TIM7);
                }
            }
            Ok(ServiceOutcome::ReadPhase { .. }) => {
                record_host_bus_activity();
            }
            Ok(ServiceOutcome::WriteRejected { .. }) => {}
            Err(_) => {
                reset_i2c2(false);
                target.rearm_pump::<embassy_stm32::peripherals::I2C2>();
                break;
            }
        }
    }
    target.speculative_prefill_from_rx2::<embassy_stm32::peripherals::I2C2>();
    arm_i2c2_irqs();
}

#[cfg(bus_i2c)]
#[interrupt]
unsafe fn TIM7() {
    if !I2C_TARGET_READY.load(Ordering::Acquire) {
        return;
    }
    if WRITE_FRAME_PENDING.swap(false, Ordering::AcqRel) {
        let (sel, motors) = with_i2c2_map(|target| {
            if let Some(res) = target.apply_staged_write_frame::<embassy_stm32::peripherals::I2C2>() {
                match res {
                    Ok(ServiceOutcome::WritePhase { .. })
                    | Ok(ServiceOutcome::ReadPhase { .. }) => {
                        record_host_bus_activity();
                    }
                    Ok(ServiceOutcome::WriteRejected { .. })
                    | Ok(ServiceOutcome::Idle) => {}
                    Err(_) => {
                        reset_i2c2(false);
                        target.rearm_pump::<embassy_stm32::peripherals::I2C2>();
                    }
                }
            }
            for _ in 0..16 {
                match target.service_once::<embassy_stm32::peripherals::I2C2>() {
                    Ok(ServiceOutcome::Idle) => break,
                    Ok(ServiceOutcome::WritePhase { .. }) => {
                        record_host_bus_activity();
                    }
                    Ok(ServiceOutcome::ReadPhase { .. }) => {
                        record_host_bus_activity();
                    }
                    Ok(ServiceOutcome::WriteRejected { .. }) => {}
                    Err(_) => {
                        reset_i2c2(false);
                        target.rearm_pump::<embassy_stm32::peripherals::I2C2>();
                        break;
                    }
                }
            }
            let handler = target.server_mut().map_mut().handler();
            let sel = handler.selected();
            let motors = handler.motors;
            arm_i2c2_irqs();
            (sel, motors)
        });
        apply_shared_dc_latch(sel, motors);
    }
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
fn with_i2c2_map<R>(f: impl FnOnce(&mut I2cTargetType) -> R) -> R {
    cortex_m::interrupt::free(|_| {
        let target = unsafe { &mut *(&raw mut I2C_TARGET_STORE).cast::<I2cTargetType>() };
        f(target)
    })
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
    let mut stuck_ms: u32 = 0;
    let mut tick: u32 = 0;
    loop {
        if I3C2_BUS_HEALTHY.load(Ordering::Relaxed) {
            crate::hal::watchdog_feed();
        }
        let (recovered, healthy) =
            barefoc_stm32::stm32h5::platform::check_and_recover_i2c2_stuck_bus(
                &mut stuck_ms,
                50,
                || {
                    I3C2_BUS_HEALTHY.store(false, Ordering::Relaxed);
                    with_i2c2_target(|target| {
                        reset_i2c2(true);
                        target.rearm_pump::<embassy_stm32::peripherals::I2C2>();
                    });
                },
            );
        if healthy {
            I3C2_BUS_HEALTHY.store(true, Ordering::Relaxed);
        }
        let _ = recovered;
        // Telemetry sync runs under `interrupt::free` (via
        // `with_i2c2_target`), i.e. with the pump ISR masked off: at 1 MHz
        // the RX FIFO budget is a few byte-times, so the sync is throttled
        // to every 10th 1 ms tick (freshness ≤10 ms) and its register
        // offsets are compile-time constants (see `sync_telemetry_into_target`).
        tick = tick.wrapping_add(1);
        if tick % 10 == 0 {
            sync_telemetry_into_target_chunked();
        }
        Timer::after_millis(1).await;
    }
}

#[cfg(bus_uart)]
static mut UART_TARGET_STORE: core::mem::MaybeUninit<barefoc_stm32::bus_target_uart::Stm32UartTarget> =
    core::mem::MaybeUninit::uninit();

#[cfg(bus_uart)]
pub fn init_uart_target(bitrate: u32) {
    let target = barefoc_stm32::bus_target_uart::Stm32UartTarget::new(bitrate);
    unsafe {
        (&raw mut UART_TARGET_STORE).write(core::mem::MaybeUninit::new(target));
    }
}

#[cfg(bus_uart)]
#[embassy_executor::task]
pub async fn uart_watchdog_task() {
    let mut tick_us: u32 = 0;
    let mut elapsed_ms: u32 = 0;
    let mut guard_cleared = false;
    loop {
        poll_uart_target();
        Timer::after_micros(150).await;
        tick_us = tick_us.saturating_add(150);
        if tick_us >= 50_000 {
            tick_us = 0;
            crate::hal::watchdog_feed();
            elapsed_ms = elapsed_ms.saturating_add(50);
            if !guard_cleared && elapsed_ms >= 200 {
                crate::hal::watchdog_clear_boot_guard();
                guard_cleared = true;
            }
        }
    }
}

#[cfg(bus_uart)]
pub fn poll_uart_target() {
    use barefoc_stm32::bus_target_uart::UartServiceOutcome;
    let target = unsafe { &mut *(&raw mut UART_TARGET_STORE).cast::<barefoc_stm32::bus_target_uart::Stm32UartTarget>() };
    match target.poll() {
        UartServiceOutcome::None => {}
        UartServiceOutcome::EnterBootloader => {
            record_host_bus_activity();
            crate::hal::watchdog_clear_boot_guard();
            #[cfg(has_bootloader)]
            {
                let mut helper = crate::hal::bareboot_helper();
                helper.set_active_bus(bareboot_helper::BUS_TYPE_UART, 0);
                helper.enter(&mut barefoc_stm32::stm32h5::Stm32H5Bootloader::new());
            }
        }
        UartServiceOutcome::Line(len) => {
            record_host_bus_activity();
            let mut cmd_buf = [0u8; 64];
            cmd_buf[..len].copy_from_slice(&target.line_buf()[..len]);
            let cmd = core::str::from_utf8(&cmd_buf[..len]).unwrap_or("").trim();
            if cmd.eq_ignore_ascii_case("ping") {
                target.write_bytes(b"pong\r\n");
            } else if cmd.eq_ignore_ascii_case("bootloader") || cmd.eq_ignore_ascii_case("boot") {
                target.write_bytes(b"ok\r\n");
                crate::hal::watchdog_clear_boot_guard();
                #[cfg(has_bootloader)]
                {
                    let mut helper = crate::hal::bareboot_helper();
                    helper.set_active_bus(bareboot_helper::BUS_TYPE_UART, 0);
                    helper.enter(&mut barefoc_stm32::stm32h5::Stm32H5Bootloader::new());
                }
            } else if cmd.eq_ignore_ascii_case("status") {
                target.write_bytes(b"barefoc-ok\r\n");
            }
        }
    }
}