//! Shared hardware abstraction helpers for TOML-driven BareFOC runners.

#![allow(dead_code)]

#[cfg(mcu_stm32h503cb)]
use bareboot_helper::BootloaderHandoff;
use barefoc_core::traits::Watchdog;
#[cfg(mcu_stm32h503cb)]
use barefoc_multibus::MultiBusTarget;
use embedded_hal::digital::OutputPin;
use embedded_hal::spi::{Operation, SpiBus, SpiDevice};

#[cfg(mcu_stm32g431cb)]
use panic_halt as _;

/// nRF52840 panic output follows the `.cfg` RTT gate: `panic-rtt-target`
/// only when `comm_rtt` is active (pair `protocol: rtt` with the `rtt`
/// cargo feature), otherwise `panic-halt`.
#[cfg(all(mcu_nrf52840, comm_rtt))]
use panic_rtt_target as _;

#[cfg(all(mcu_nrf52840, not(comm_rtt)))]
use panic_halt as _;

#[cfg(mcu_stm32h503cb)]
#[inline(never)]
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    // Bench hygiene (rtt builds): leave the panic location in the RTT ring
    // buffer before the failsafe reset, so a panic never masquerades as a
    // silent boot-loop. The ring survives in RAM across the reset until the
    // next app boot re-initializes it; the spin delay gives a live host
    // poller time to drain it.
    #[cfg(comm_rtt)]
    {
        rtt_target::rprintln!("[PANIC] {}", info);
        for _ in 0..2_000_000 {
            core::hint::spin_loop();
        }
    }
    barefoc_stm32::bootloader::barefoc_failsafe_recovery();
}

/// Any hard fault (including a debugger-induced DEBUGEVT) trips the failsafe
/// recovery trampoline: PWM disabled, DRV_SLEEP low, mailbox token written,
/// and system resets into the bootloader.
#[cfg(mcu_stm32h503cb)]
#[cortex_m_rt::exception]
unsafe fn HardFault(_ef: &cortex_m_rt::ExceptionFrame) -> ! {
    barefoc_stm32::bootloader::barefoc_failsafe_recovery();
}

/// Independent watchdog base address on STM32H5.
#[cfg(mcu_stm32h503cb)]
const IWDG_BASE: usize = 0x4000_3000;

/// Initialize the independent watchdog (~8 s timeout at 32 kHz LSI).
#[cfg(mcu_stm32h503cb)]
pub fn iwdg_init() {
    unsafe {
        let kr = IWDG_BASE as *mut u32;
        let pr = (IWDG_BASE + 0x04) as *mut u32;
        let rlr = (IWDG_BASE + 0x08) as *mut u32;
        core::ptr::write_volatile(kr, 0x5555); // unlock
        core::ptr::write_volatile(pr, 0x04); // /64
        core::ptr::write_volatile(rlr, 0x0FFF); // ~8 s at 32 kHz LSI
        core::ptr::write_volatile(kr, 0xAAAA); // initial reload
        core::ptr::write_volatile(kr, 0xCCCC); // start
    }
}

/// Feed the independent watchdog.
#[cfg(mcu_stm32h503cb)]
pub fn iwdg_feed() {
    unsafe {
        core::ptr::write_volatile(IWDG_BASE as *mut u32, 0xAAAA);
    }
}

/// Platform watchdog handle accessed through the hardware-agnostic [`Watchdog`]
/// trait instead of direct `barefoc_stm32::feed_iwdg` calls.
#[cfg(mcu_stm32h503cb)]
static PORTABILITY_WATCHDOG: barefoc_stm32::Stm32Watchdog = barefoc_stm32::Stm32Watchdog;

/// Feed the independent watchdog via the portable [`Watchdog`] trait.
#[cfg(mcu_stm32h503cb)]
pub fn watchdog_feed() {
    let mut wdg = PORTABILITY_WATCHDOG;
    wdg.feed();
}

/// Clear the BareBoot boot-loop guard via the portable [`Watchdog`] trait.
#[cfg(mcu_stm32h503cb)]
pub fn watchdog_clear_boot_guard() {
    let mut wdg = PORTABILITY_WATCHDOG;
    wdg.clear_boot_guard();
}

/// Record active bus metadata through the portable [`BootloaderHandoff`] trait.
#[cfg(mcu_stm32h503cb)]
pub fn bootloader_set_active_bus(bus_type: u8, node_id: u8) {
    let mut boot = barefoc_stm32::stm32h5::Stm32H5Bootloader::new();
    boot.set_active_bus(bus_type, node_id);
}

/// Transport-agnostic BareBoot helper configured for this board's
/// bootloader layout. Feed inbound frames from whichever transport the
/// app runs (I2C/I3C/UART/CAN/USB decoders are all on the helper), then
/// `helper.enter(&mut Stm32H5Bootloader::new())` to hand off.
#[cfg(mcu_stm32h503cb)]
pub fn bareboot_helper() -> bareboot_helper::BareBootHelper {
    bareboot_helper::BareBootHelper::new(barefoc_stm32::bootloader::default_target())
}

/// Poll a host bus target through the hardware-agnostic [`MultiBusTarget`]
/// trait. The concrete target owns its `RegServer` context; the scratch table
/// is only passed to satisfy the portable trait's signature.
#[cfg(mcu_stm32h503cb)]
pub fn poll_host_bus<T: MultiBusTarget>(target: &mut T) {
    let mut scratch = barefoc_core::ControlTable::new();
    let _ = target.poll_service(&mut scratch);
}

/// STM32G4 hardware CORDIC startup probe (OpenSpec
/// `optimize-foc-math-and-cordic`): constructs the
/// [`barefoc_stm32::Stm32Cordic`] backend, evaluates `sincos(0)`, and
/// returns `(sin, cos)` for the runner to log. Code-only enablement:
/// the probe proves the peripheral path links and runs on STM32G4
/// builds; dispatching the live FOC loop through
/// `barefoc_core::math::cordic::{park_with_cordic, inv_park_with_cordic}`
/// is pending a connected G4 board (Microspora) for on-silicon
/// timing/accuracy verification.
#[cfg(mcu_stm32g431cb)]
pub fn probe_g4_cordic(
    peri: embassy_stm32::Peri<'_, embassy_stm32::peripherals::CORDIC>,
) -> (f32, f32) {
    use barefoc_core::math::cordic::CordicTrig;
    let mut cordic = barefoc_stm32::Stm32Cordic::new(peri);
    cordic.sincos(0.0)
}

/// Configure STM32G431 clocks (HSI 16 MHz / 4 * 85 / 2 = 170 MHz SYSCLK).
#[cfg(mcu_stm32g431cb)]
pub fn configure_g4_clocks() -> embassy_stm32::Config {
    use embassy_stm32::rcc::{
        AHBPrescaler, APBPrescaler, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv, PllRDiv, PllSource,
        Sysclk,
    };

    let mut cfg = embassy_stm32::Config::default();
    cfg.rcc.hsi = true;
    cfg.rcc.pll = Some(Pll {
        source: PllSource::Hsi,
        prediv: PllPreDiv::Div4,
        mul: PllMul::Mul85,
        divp: Some(PllPDiv::Div2),
        divq: Some(PllQDiv::Div2),
        divr: Some(PllRDiv::Div2),
    });
    cfg.rcc.sys = Sysclk::Pll1R;
    cfg.rcc.ahb_pre = AHBPrescaler::Div1;
    cfg.rcc.apb1_pre = APBPrescaler::Div1;
    cfg.rcc.apb2_pre = APBPrescaler::Div1;
    cfg
}

/// Configure nRF52840 clocks: external 32 MHz HFXO as HFCLK source
/// (required for USB and accurate PWM), internal RC for LFCLK (RTC1 time
/// driver). Upstream reference: Nordic nRF52840 PS §CLOCK.
#[cfg(mcu_nrf52840)]
pub fn configure_nrf_clocks() -> embassy_nrf::config::Config {
    let mut cfg = embassy_nrf::config::Config::default();
    cfg.hfclk_source = embassy_nrf::config::HfclkSource::ExternalXtal;
    cfg.lfclk_source = embassy_nrf::config::LfclkSource::InternalRC;
    cfg
}

/// Enter BareBoot on nRF52840 via the GPREGRET + mailbox handoff
/// (`barefoc-nrf::bootloader::enter_bareboot`). Never returns.
#[cfg(mcu_nrf52840)]
pub fn enter_bareboot_nrf() -> ! {
    barefoc_nrf::enter_bareboot()
}

/// Exclusive SPI device wrapper asserting chip-select around each transaction.
/// System clock implementing [`barefoc_core::common::time::Clock`] via Embassy
/// [`embassy_time::Instant`].
///
/// Upstream reference: source/Arduino-FOC/src/common/FOCMotor.h (`_micros()`).
#[derive(Clone, Copy)]
pub struct EmbassyClock;

pub static CLOCK: EmbassyClock = EmbassyClock;

impl barefoc_core::common::time::Clock for EmbassyClock {
    fn now_us(&self) -> u32 {
        embassy_time::Instant::now().as_micros() as u32
    }

    fn delay_ms(&self, ms: u32) {
        embassy_time::block_for(embassy_time::Duration::from_millis(ms as u64));
    }
}

pub struct ExclusiveSpiDevice<BUS, CS> {
    bus: BUS,
    cs: CS,
}

impl<BUS: SpiBus, CS: OutputPin> ExclusiveSpiDevice<BUS, CS> {
    pub fn new(bus: BUS, mut cs: CS) -> Self {
        let _ = cs.set_high();
        Self { bus, cs }
    }
}

impl<BUS: SpiBus, CS: OutputPin> embedded_hal::spi::ErrorType for ExclusiveSpiDevice<BUS, CS> {
    type Error = BUS::Error;
}

impl<BUS: SpiBus, CS: OutputPin> SpiDevice for ExclusiveSpiDevice<BUS, CS> {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
        let sys_clk = crate::bsp::SYSTEM_CLOCK_HZ;
        let _ = self.cs.set_low();
        cortex_m::asm::delay(sys_clk / 1_000_000); // ~1 us CS setup

        let res = (|| {
            for op in operations {
                match op {
                    Operation::Read(buf) => self.bus.read(buf)?,
                    Operation::Write(buf) => self.bus.write(buf)?,
                    Operation::Transfer(r, w) => self.bus.transfer(r, w)?,
                    Operation::TransferInPlace(buf) => self.bus.transfer_in_place(buf)?,
                    Operation::DelayNs(ns) => {
                        let cycles = (*ns as u64 * sys_clk as u64 / 1_000_000_000) as u32;
                        cortex_m::asm::delay(cycles.max(1));
                    }
                }
            }
            Ok(())
        })();

        cortex_m::asm::delay(sys_clk / 1_000_000); // ~1 us CS hold
        let _ = self.cs.set_high();
        cortex_m::asm::delay(sys_clk / 1_000_000); // ~1 us bus release
        res
    }
}

/// Shared I2C device wrapper borrowing a `RefCell<BUS>` for multi-sensor I2C buses.
pub struct SharedI2cDevice<'a, BUS> {
    bus: &'a core::cell::RefCell<BUS>,
}

impl<'a, BUS> SharedI2cDevice<'a, BUS> {
    pub fn new(bus: &'a core::cell::RefCell<BUS>) -> Self {
        Self { bus }
    }
}

impl<'a, BUS: embedded_hal::i2c::ErrorType> embedded_hal::i2c::ErrorType for SharedI2cDevice<'a, BUS> {
    type Error = BUS::Error;
}

impl<'a, BUS: embedded_hal::i2c::I2c> embedded_hal::i2c::I2c for SharedI2cDevice<'a, BUS> {
    fn transaction(
        &mut self,
        address: u8,
        operations: &mut [embedded_hal::i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        self.bus.borrow_mut().transaction(address, operations)
    }
}

/// Async counterpart used by the DMA sensor path (`has_sensor_dma`). The bus
/// is a `RefCell`, so this is only sound on a single-threaded executor where
/// the awaited transaction is the only borrower.
#[cfg(has_sensor_dma)]
impl<'a, BUS: embedded_hal_async::i2c::I2c> embedded_hal_async::i2c::I2c
    for SharedI2cDevice<'a, BUS>
{
    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [embedded_hal::i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        self.bus.borrow_mut().transaction(address, operations).await
    }
}