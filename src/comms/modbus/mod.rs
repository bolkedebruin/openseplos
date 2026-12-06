//! Modbus RTU slave: BMS-Studio and UpdateBMS on RS485-1, the display on
//! RS485-2, the BLE app.
//!
//! | Module | What |
//! |---|---|
//! | `map` | the register map by name: function codes, groups, registers |
//! | `rtu` | frames: parse a request, build a reply |
//! | `crc` | the Modbus CRC |
//! | `handler` | one request in, the reply and a write action out |
//! | `registers` | the register groups that copy RAM structs |
//! | `system` | the system snapshot and SOC state (0x2000, 0x2100, 0x2900) |
//! | `pcs` | the inverter protocol block and the display's protocol list |
//! | `openseplos` | OpenSeplos's own registers: settings and status (0xA000) |
//! | `bus` | UART4 shared by the PC and a bank's packs: the address in bank mode, the bus watch for the bank's RS485 link |
//! | `task` | the port task: frames in, replies out, write actions (hardware only) |
//!
//! The register map and C references: `REGISTERS.md`.

pub mod bus;
pub mod crc;
pub mod handler;
pub mod map;
pub mod openseplos;
pub mod pcs;
pub mod registers;
pub mod rtu;
pub mod system;

#[cfg(feature = "hal")]
pub mod task;

/// Slave address of the display bus (USART2) in C: the shared byte parser
/// 0x080136C8 accepts only 0xE0 on that port's context. The development pack's
/// LCD polls it (`handler` test `lcd_polling_cycle`).
pub const DISPLAY_BUS_ADDR: u8 = 0xE0;

pub use crc::modbus_crc16;
pub use handler::WriteAction;
pub use rtu::{ModbusRequest, RtuError};

#[cfg(feature = "hal")]
pub use task::modbus_task;
