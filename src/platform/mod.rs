//! Platform services: boot, crash handling, watchdog, log, bit-bang I2C.
//!
//! | Module | What |
//! |---|---|
//! | `boot` | hand-over to and from the Seplos bootloader, safe mode |
//! | `cadence` | a task loop's fixed period, with the catch-up after a stall bounded |
//! | `bl_update` | the Rust bootloader's inactive slot, updated over Modbus |
//! | `bl_update_task` | its task: session timeouts, the write (hardware only) |
//! | `flash` | the flash controller: unlock, erase a page, program a half-word (hardware only; the callers guard) |
//! | `flash_probe` | the clone flash checks on a scratch page, on command (run by `bl_update_task`) |
//! | `crash` | panic and fault handlers, the crash record |
//! | `watchdog` | task watchdog and the IWDG |
//! | `debug_log` | the log ring, readable over Modbus |
//! | `i2c_bitbang` | software I2C (hardware only) |
//! | `pins` | the board's GPIO pins by function, direct register access |

pub mod boot;
pub mod cadence;
pub mod bl_update;
#[cfg(feature = "hal")]
pub mod flash;
#[cfg(any(test, feature = "flash-probe"))]
pub mod flash_probe;
#[cfg(feature = "hal")]
pub mod bl_update_task;
pub mod crash;
pub mod watchdog;
pub mod debug_log;
pub mod pins;
#[cfg(feature = "hal")]
pub mod i2c_bitbang;
