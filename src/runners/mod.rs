//! Capability-driven runner dispatch.
//!
//! Runner selection is driven purely by hardware capability --cfg flags
//! emitted from barefoc.cfg in build.rs, with zero per-board modules.
//! Shared board services and the runner-agnostic sensor factory allow
//! multiple motor topologies to run concurrently on hybrid boards.

#[cfg(any(all(has_foc, mcu_stm32h503cb), all(has_dc, not(has_foc))))]
pub mod board;
#[cfg(all(feature = "commander", any(all(has_foc, mcu_stm32h503cb), all(has_dc, not(has_foc)))))]
pub mod commands;
#[cfg(any(all(has_foc, mcu_stm32h503cb), all(has_dc, not(has_foc))))]
pub mod comms;
pub mod motor_channel;
pub mod sensor;

/// Unified supervisor for FOC, hybrid, and DC-only boards.
#[cfg(any(has_foc, has_dc))]
mod foc;

pub async fn run(spawner: embassy_executor::Spawner) {
    #[cfg(any(has_foc, has_dc))]
    {
        foc::run(spawner).await;
    }
    #[cfg(not(any(has_dc, has_foc)))]
    {
        let _ = spawner;
    }
}
