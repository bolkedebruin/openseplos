//! Inverter CAN (CAN2): the Pylon and Victron BMS protocols.
//!
//! | Module | What |
//! |---|---|
//! | `task` | the CAN task: runs the selected protocol, reads the inverter |
//! | `pylon` | Pylon protocol (C protocol 0, every index but 5) |
//! | `victron` | Victron protocol (C protocol 5), for a Victron GX |
//! | `frames` | frames both protocols send |
//! | `limits` | the 0x351 limits from DVCC, and the BMS's hard stops |
//! | `bank_link` | bank mode: the node's inputs from the pack, the master's frames from the bank, status for Modbus |
//! | `bank_task` | bank mode: the CAN task driving `bank::Node` (hardware only) |
//! | `bank_rs485` | bank mode's RS485 link on UART4, the default build's (hardware only) |
//! | `bank_can` | bank mode's CAN link on CAN2, with the Cargo feature `bank-can` (hardware only) |
//!
//! `attic/victron.rs` is an older port of protocol 16 (MUST, 100 kbit/s),
//! not the Victron protocol. `attic/xzh_lcd.rs` is an older, wrong reading
//! of the display: the display is a Modbus master on RS485-2.

#[cfg(all(feature = "hal", feature = "bank-can"))]
pub mod bank_can;
pub mod bank_link;
#[cfg(all(feature = "hal", not(feature = "bank-can")))]
pub mod bank_rs485;
#[cfg(feature = "hal")]
pub mod bank_task;
pub mod frames;
pub mod limits;
pub mod pylon;
pub mod task;
pub mod victron;
