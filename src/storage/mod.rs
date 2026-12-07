//! Records kept across restarts in the RTC chip and its EEPROM.
//!
//! | Module | What |
//! |---|---|
//! | `rtc` | real-time clock and its SRAM record |
//! | `history` | history log (BMS-Studio "History") |
//! | `full_charge` | time of the last full charge |
//! | `settings` | OpenSeplos settings (full-charge request days, bank mode), Modbus 0xA000 |
//! | `bank_store` | the bank protocol's address and system block, two slots |
//! | `copies` | two copies of the small records (settings, `soc::learn`, `soc::soh`, `outputs::balance_learn`, `charge::ccl`): sequence number and CRC, the newer valid one at start-up |
//! | `persist_task` | the task on the PE2/PE3 bus: time, history, saves (also `soc::learn`'s, `soc::soh`'s, `outputs::balance_learn`'s and `charge::ccl`'s records), watchdog feed (hardware only) |

pub mod rtc;
pub mod history;
pub mod full_charge;
pub mod settings;
pub mod bank_store;
pub mod copies;
#[cfg(feature = "hal")]
pub mod persist_task;

/// The check byte of the small EEPROM records (settings, the full-charge
/// time, balancing learned per pack): 0x5A XOR every byte.
pub fn check_byte(b: &[u8]) -> u8 {
    b.iter().fold(0x5A, |a, x| a ^ x)
}
