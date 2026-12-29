//! Unified hybrid multi-topology supervisor (FOC / hybrid tier).
//!
//! Upstream reference: source/Arduino-FOC/src/BLDCMotor.cpp and
//! source/Arduino-FOC/src/common/base_classes/FOCMotor.cpp.
//!
//! Execution tiers (REQ-3):
//!   * 1 kHz supervisor: command handling, safety, telemetry, and
//!     MotorControl::move_motor for every channel.
//!   * high-rate FOC tier: MotorControl::loop_foc is run at the PWM rate
//!     between supervisor ticks, so BLDC channels update their modulation
//!     much faster than the 1 kHz DC/H-bridge channels.

use core::cell::RefCell;
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;

use crate::log::DownChannel;

#[cfg_attr(not(has_foc), allow(dead_code))]
pub static RTT_DOWN: Mutex<CriticalSectionRawMutex, RefCell<Option<DownChannel>>> =
    Mutex::new(RefCell::new(None));

/// Runs the unified supervisor for every board topology.
pub async fn run(spawner: Spawner) {
    #[cfg(all(has_dc, not(has_foc)))]
    dc_only::run_dc_only(spawner).await;
    #[cfg(has_foc)]
    run_foc(spawner).await;
}

/// Runs the FOC/hybrid supervisor (DC+BLDC or BLDC-only boards).
#[cfg(has_foc)]
async fn run_foc(_spawner: Spawner) {
    use crate::log::rprintln;
    // RTT terminal init is compiled out unless barefoc.cfg declares
    // `protocol: rtt` (comm_rtt); see crate::log.
    let down = crate::log::init();
    RTT_DOWN.lock(|c| *c.borrow_mut() = Some(down));
    rprintln!(
        "{} BareFOC hybrid starting ({} Hz)...",
        crate::bsp::BOARD_NAME,
        crate::bsp::SYSTEM_CLOCK_HZ
    );

    #[cfg(mcu_nrf52840)]
    {
        // nRF52840 platform bring-up (code-only scaffolding): initialize the
        // HAL with the external crystal clocking and park disarmed. The FOC
        // supervisor wiring for this platform lands with hardware bring-up;
        // PWM outputs must never energize from this stub.
        let _p = embassy_nrf::init(crate::hal::configure_nrf_clocks());
        let _clock = barefoc_nrf::NrfClock::new();
        rprintln!("BareFOC nRF52840 initialized (disarmed stub, hardware bring-up pending)");
        loop {
            embassy_time::Timer::after_millis(1000).await;
        }
    }

    #[cfg(not(mcu_nrf52840))]
    {
        #[cfg(mcu_stm32h503cb)]
        let mut p = {
            let mut config = embassy_stm32::Config::default();
            config.rcc.mux.spi2sel = embassy_stm32::pac::rcc::vals::Spisel::Per;
            embassy_stm32::init(config)
        };
        #[cfg(mcu_stm32g431cb)]
        let mut p = embassy_stm32::init(embassy_stm32::Config::default());

        // STM32G4 hardware CORDIC: enable the backend and probe it once
        // at startup (see `hal::probe_g4_cordic`; live-loop dispatch
        // pending G4 bench verification).
        #[cfg(mcu_stm32g431cb)]
        {
            let (_s0, _c0) = crate::hal::probe_g4_cordic(p.CORDIC.reborrow());
            rprintln!("CORDIC probe: sin(0)={} cos(0)={}", _s0, _c0);
        }

        crate::bsp::embassy_bsp::apply_initial_pins!(p);

        #[cfg(bus_uart)]
        {
            crate::hal::bootloader_set_active_bus(bareboot_helper::BUS_TYPE_UART, 0);
            crate::runners::comms::init_uart_target(crate::bsp::COMM_BITRATE);
            if let Ok(tok) = crate::runners::comms::uart_watchdog_task() {
                _spawner.spawn(tok);
            }
        }

        // Seed driver preset metadata (MotorType masks/locks/budget) into
        // the shared control table before channels come up (disarmed).
        // `runners::board` is compiled for STM32H5 FOC and DC-only boards.
        #[cfg(mcu_stm32h503cb)]
        crate::runners::board::SHARED_CONTROL_TABLE.lock(|ct| {
            crate::runners::board::seed_driver_slots(&mut ct.borrow_mut());
        });

        let pwm_hz = crate::bsp::DRIVER_SLOT_METAS[0].pwm_frequency_hz;
        crate::bsp::embassy_bsp::build_motor_channels!(p, pwm_hz);
    }
}

/// DC-only variant of the unified supervisor.
///
/// Upstream reference: source/Arduino-FOC-drivers/src/motors/dc/DCMotor.cpp.
#[cfg(all(has_dc, not(has_foc)))]
#[allow(clippy::too_many_arguments)]
mod dc_only {
    barefoc_stm32::stm32_define_dc_only_runner!();
}
