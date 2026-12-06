//! What the BMS drives.
//!
//! | Module | What |
//! |---|---|
//! | `mosfet_drive` | MOSFET pins and precharge |
//! | `balance` | cell balancing |
//! | `balance_learn` | learned per pack: relative and absolute (per temperature) resistance, knee lag, balance current, leakage (report-only) |
//! | `led` | LED bar |
//! | `alarm_outputs` | alarm outputs and buzzer |

pub mod mosfet_drive;
pub mod balance;
pub mod balance_learn;
pub mod led;
pub mod alarm_outputs;
