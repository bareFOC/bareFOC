//! Re-export of the portable [`barefoc_drivers::universal_sensor`] dispatcher.
//!
//! The implementation lives in `barefoc-drivers` so library consumers and
//! board runners share one sensor factory; this module keeps the historical
//! `crate::runners::sensor::*` paths working for the firmware binary.
//!
//! Compile-time pruning: `bareFOC/build.rs` emits transport-presence cfgs
//! (`has_i2c_sensors`, `has_spi_sensors`, `has_ssi_sensors`,
//! `has_qei_sensors`) from the board slots' `supported_mask` union for
//! this crate, and the `barefoc-drivers` build script emits the same
//! cfgs for the dispatcher crate from the same `BAREFOC_BOARD` config
//! (custom cfgs do not propagate from a binary crate into its
//! dependencies). `UniversalSensor` variants/builders for transports the
//! PCB does not support are therefore compiled out of the image; the
//! corresponding runtime `SensorType`s fall back to the dummy sensor.

pub use barefoc_drivers::universal_sensor::*;
