//! Capability-driven runner dispatch.
//!
//! Runner selection is driven purely by hardware capability `--cfg` flags
//! emitted from `barefoc.cfg` in `build.rs`, with zero per-board modules.
//! Shared board services and the runner-agnostic [`sensor`] factory allow
//! multiple motor topologies to run concurrently on hybrid boards.

pub mod sensor;
#[cfg(topology_half_bridge)]
pub mod sensorless;

#[cfg(topology_h_bridge)]
mod dc;

#[cfg(all(topology_half_bridge, drv_drv8311))]
mod bldc_foc_3pwm;

#[cfg(all(topology_half_bridge, drv_drv8316))]
mod bldc_foc_6pwm;

#[cfg(topology_stepper)]
mod stepper;

pub async fn run(spawner: embassy_executor::Spawner) {
    let dc_fut = async {
        #[cfg(topology_h_bridge)]
        dc::run(spawner).await;
    };

    let bldc3_fut = async {
        #[cfg(all(topology_half_bridge, drv_drv8311))]
        bldc_foc_3pwm::run(spawner).await;
    };

    let bldc6_fut = async {
        #[cfg(all(topology_half_bridge, drv_drv8316))]
        bldc_foc_6pwm::run(spawner).await;
    };

    let stepper_fut = async {
        #[cfg(topology_stepper)]
        stepper::run(spawner).await;
    };

    embassy_futures::join::join4(dc_fut, bldc3_fut, bldc6_fut, stepper_fut).await;
}
