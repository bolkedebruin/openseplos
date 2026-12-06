#![cfg_attr(not(test), no_std)]

/// SYSCLK as C sets it (`rcc_system_clock_init`, V1.43l 0x0801408C; read
/// back on the real board: RCC_CFGR 0x0011040A, CFGR2 0x00010814) and as
/// `main.rs` `clock_config` sets it: 48 MHz. Busy-wait delays are in CPU
/// cycles, so they go through [`cycles_us`].
pub const SYSCLK_HZ: u32 = 48_000_000;

/// This firmware's version, major and minor, reported where C reports its
/// own: the GX's FirmwareVersion (0x35F bytes 2-3, C sends 0x0001) and the
/// first two characters of the serial in Modbus 0x1700 (C V1.5D writes its
/// "15" there at every start, 0x08014C7E). 2.0: the first Rust release on
/// the development pack. The exact build is in the log header (Modbus 0x8000).
pub const FW_VERSION: [u8; 2] = [2, 0];

/// The firmware's name: OpenSeplos (boot log, Home Assistant, docs; on the
/// GX "OpenSeplos v2.00" as Connection information, CAN 0x383/0x384,
/// `comms::can::victron::CONNECTION_INFO`).
pub const FW_NAME: &str = "OpenSeplos";

/// CPU cycles for `us` microseconds at [`SYSCLK_HZ`] (for
/// `cortex_m::asm::delay`).
pub const fn cycles_us(us: u32) -> u32 {
    us * (SYSCLK_HZ / 1_000_000)
}

#[cfg(test)]
extern crate std;

// By area; each folder's mod.rs lists its modules.
pub mod config;
pub mod shared;
pub mod measure;
pub mod alarms;
pub mod protection;
pub mod power;
pub mod outputs;
pub mod charge;
pub mod soc;
pub mod comms;
pub mod storage;
pub mod platform;
// The pack-to-pack protocol (the firmware's bank mode, off by default:
// `comms::can::bank_task`).
pub mod bank;
// The 100 ms pass and the 1 ms task.
pub mod bms_task;
#[cfg(feature = "hal")]
pub mod one_ms_task;
