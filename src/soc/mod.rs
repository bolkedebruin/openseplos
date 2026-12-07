//! State of charge, capacity and cycles.
//!
//! | Module | What |
//! |---|---|
//! | `ekf` | the EKF SOC estimator |
//! | `system` | the SOC task: EKF and capacity tracker together |
//! | `capacity` | capacity learning from OCV anchor points |
//! | `learn` | the standby drain learned at full charges, and the record that keeps it and the capacity anchor across restarts |
//! | `soh` | the SOH from the measured capacity (qualified estimates, median, bounded rate), before that a cycle model; its EEPROM record |
//! | `aging` | cycles (and C's SOH, no longer reported) from the total discharge, as C |
//! | `discharge_counter` | the total-discharge counter rt+0x08, as C |

pub mod ekf;
pub mod system;
pub mod capacity;
pub mod learn;
pub mod soh;
pub mod aging;
pub mod discharge_counter;
