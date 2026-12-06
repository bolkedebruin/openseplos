//! Measurement: cell voltages, current and temperatures, from the chips to the runtime struct.
//!
//! | Module | What |
//! |---|---|
//! | `afe` | cell voltages from the AFE (SH367309) over bit-bang I2C |
//! | `afe_task` | the AFE task: set-up, cell reads, balance mask (hardware only) |
//! | `ntc` | NTC reading to temperature (divider, C's table) |
//! | `adc_task` | NTCs and the output voltage from the MCU ADC (hardware only) |
//! | `current` | current-sense calibration, temperature compensation, filter, direction |
//! | `fuel_gauge_task` | the current-sense chip: current and voltage every 100 ms (hardware only) |
//! | `cell_filter` | cell voltage chain: average, calibrate, step-limit |
//! | `temp_filter` | temperature chain: average, summary, out-of-range map |

pub mod afe;
#[cfg(feature = "hal")]
pub mod afe_task;
pub mod ntc;
#[cfg(feature = "hal")]
pub mod adc_task;
pub mod current;
#[cfg(feature = "hal")]
pub mod fuel_gauge_task;
pub mod cell_filter;
pub mod temp_filter;
