//! State of charge, capacity and cycles.
//!
//! | Module | What |
//! |---|---|
//! | `ekf` | the EKF SOC estimator |
//! | `system` | the SOC task: EKF and capacity tracker together |
//! | `capacity` | capacity learning from OCV anchor points |
//! | `learn` | the standby drain learned at full charges, and the record that keeps it and the capacity anchor across restarts |
//! | `soh` | the SOH from the measured capacity (the plateau step's `Q_top` + `Q_low`, the anchor estimates' weighted median, bounded rate), before that the model (cycles and calendar); the confidence; its EEPROM records; the cycle count (equivalent full cycles, not C's) |
//! | `step` | the plateau step: the charge from a full charge to the graphite stage transition on the next discharge (`Q_top`) |
//! | `aging` | the calendar model (√ of a temperature- and SOC-weighted age) and the resistance growth per temperature band |
//! | `discharge_counter` | the total-discharge counter rt+0x08, as C |

pub mod ekf;
pub mod system;
pub mod capacity;
pub mod learn;
pub mod soh;
pub mod step;
pub mod aging;
pub mod discharge_counter;
