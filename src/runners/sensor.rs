//! Re-export of the portable [`barefoc_drivers::universal_sensor`] dispatcher.
//!
//! The implementation lives in `barefoc-drivers` so library consumers and
//! board runners share one sensor factory; this module keeps the historical
//! `crate::runners::sensor::*` paths working for the firmware binary.

pub use barefoc_drivers::universal_sensor::*;
