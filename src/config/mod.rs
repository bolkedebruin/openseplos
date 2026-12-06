pub mod types;
pub mod offsets;
pub mod switches;
pub mod status_bits;
pub mod flash;
pub mod secondary;
pub mod apply;
pub mod defaults;
pub mod write;
pub mod store;
#[cfg(feature = "hal")]
pub mod runtime;

/// Bumped after every runtime change of the config or the calibration
/// page (Modbus writes, `modbus::task`). Tasks that derive values from
/// them once (DVCC limits, protocol, gains) re-derive when it changes; C
/// reads the RAM copies directly every time.
pub static GENERATION: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
