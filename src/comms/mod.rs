//! Communication: inverter CAN, Modbus, BLE.
//!
//! | Module | What |
//! |---|---|
//! | `can` | inverter CAN (Pylon, Victron) |
//! | `modbus` | Modbus RTU slave (BMS-Studio, the display, BLE) |
//! | `ble` | BLE module (AT set-up, then Modbus) |
//! | `ble_task` | the BLE task on USART3 (hardware only) |
//! | `protocol` | the inverter protocol table's bus per entry |

pub mod can;
pub mod modbus;
pub mod ble;
#[cfg(feature = "hal")]
pub mod ble_task;
pub mod protocol;
