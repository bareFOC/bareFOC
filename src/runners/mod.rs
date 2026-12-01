//! Capability-driven runner dispatch.
//!
//! Runner selection is driven purely by hardware capability `--cfg` flags
//! emitted from `barefoc.cfg` in `build.rs`, with zero per-board modules.

#[cfg(topology_h_bridge)]
mod dc;

#[cfg(all(topology_half_bridge, drv_drv8311, not(topology_h_bridge)))]
mod bldc_foc_3pwm;

#[cfg(all(topology_half_bridge, drv_drv8316, not(topology_h_bridge)))]
mod bldc_foc_6pwm;

#[cfg(all(topology_stepper, not(topology_h_bridge), not(topology_half_bridge)))]
mod stepper;

pub async fn run(spawner: embassy_executor::Spawner) {
    #[cfg(topology_h_bridge)]
    dc::run(spawner).await;

    #[cfg(all(topology_half_bridge, drv_drv8311, not(topology_h_bridge)))]
    bldc_foc_3pwm::run(spawner).await;

    #[cfg(all(topology_half_bridge, drv_drv8316, not(topology_h_bridge)))]
    bldc_foc_6pwm::run(spawner).await;

    #[cfg(all(topology_stepper, not(topology_h_bridge), not(topology_half_bridge)))]
    stepper::run(spawner).await;
}
