//! Charge and discharge limits for the inverter.
//!
//! | Module | What |
//! |---|---|
//! | `dvcc` | the CVL/CCL/DCL OpenSeplos sends (DVCC) |
//! | `dvcc_log` | DVCC's phase changes, for the firmware log and Modbus 0xA004/0xA005 |
//! | `derating` | C's charge current curve |
//! | `cells_full` | C's cells-full latch |
//! | `ccl` | what replaces C's charge curve: the curve on the voltage less I x R, the resistance believed or not (not in C) |

pub mod dvcc;
pub mod dvcc_log;
pub mod derating;
pub mod cells_full;
pub mod ccl;
#[cfg(test)]
mod ccl_scenarios;
