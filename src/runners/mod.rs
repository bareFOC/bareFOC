//! Capability-driven runner dispatch.
//!
//! Runner selection is driven purely by hardware capability --cfg flags
//! emitted from barefoc.cfg in build.rs, with zero per-board modules.
//! Shared board services and the runner-agnostic sensor factory allow
//! multiple motor topologies to run concurrently on hybrid boards.

#[cfg(any(all(has_foc, mcu_stm32h503cb), all(has_dc, not(has_foc))))]
pub mod board;
#[cfg(any(all(has_foc, mcu_stm32h503cb), all(has_dc, not(has_foc))))]
pub mod commands;
#[cfg(any(all(has_foc, mcu_stm32h503cb), all(has_dc, not(has_foc))))]
pub mod comms;
pub mod motor_channel;
pub mod sensor;

/// Legacy full-featured DC runner retained for DC-only boards until the
/// unified channel supervisor covers every DC supervisory feature.
#[cfg(all(has_dc, not(has_foc)))]
mod dc;

#[cfg(has_foc)]
mod foc;

pub async fn run(spawner: embassy_executor::Spawner) {
    #[cfg(all(has_dc, not(has_foc)))]
    {
        dc::run(spawner).await;
    }
    #[cfg(has_foc)]
    {
        foc::run(spawner).await;
    }
    #[cfg(not(any(has_dc, has_foc)))]
    {
        let _ = spawner;
    }
}