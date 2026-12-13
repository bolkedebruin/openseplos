#![cfg_attr(not(test), no_std)]

/// SYSCLK as C sets it (`rcc_system_clock_init`, V1.43l 0x0801408C; read
/// back on the real board: RCC_CFGR 0x0011040A, CFGR2 0x00010814) and as
/// `main.rs` `clock_config` sets it: 48 MHz. Busy-wait delays are in CPU
/// cycles, so they go through [`cycles_us`].
pub const SYSCLK_HZ: u32 = 48_000_000;

/// This firmware's version, as Cargo has it: the `openseplos` package
/// version in `Cargo.toml`, the one source of truth (a release tag
/// `vX.Y.Z` must equal it, `.github/workflows/release.yml`). 2.0.0: the
/// first public release.
///
/// Where it goes: the boot log line carries this string; Modbus FC04
/// 0xA00C-0xA00F ([`fw_version_words`]) the numbers; the GX's
/// FirmwareVersion (0x35F) and the serial's first two characters (Modbus
/// 0x1700) only [`FW_VERSION`]. The exact build is the build id in the log
/// header (Modbus 0x8000, `build.rs`) and in the Victron connection
/// information (0x383/0x384, `comms::can::victron::CONNECTION_INFO`).
pub const FW_VERSION_STR: &str = env!("CARGO_PKG_VERSION");

/// Major and minor version, reported where C reports its own: the GX's
/// FirmwareVersion (0x35F bytes 2-3, C sends 0x0001) and the first two
/// characters of the serial in Modbus 0x1700 (C V1.5D writes its "15"
/// there at every start, 0x08014C7E). Both have room for major and minor
/// only, one digit each in 0x1700 (`config::secondary::SERIAL_PREFIX`
/// fails the build past 9.9).
pub const FW_VERSION: [u8; 2] = [
    parse_version_part(env!("CARGO_PKG_VERSION_MAJOR")),
    parse_version_part(env!("CARGO_PKG_VERSION_MINOR")),
];

/// The patch version (Modbus 0xA00E).
pub const FW_VERSION_PATCH: u8 = parse_version_part(env!("CARGO_PKG_VERSION_PATCH"));

/// A pre-release (`2.1.0-rc.1`): Cargo's pre-release part is not empty.
/// Modbus 0xA00F bit 0; the full text is in [`FW_VERSION_STR`].
pub const FW_PRERELEASE: bool = !env!("CARGO_PKG_VERSION_PRE").is_empty();

/// One decimal part of the Cargo version, at compile time: digits only,
/// at most 255. Anything else fails the build.
pub const fn parse_version_part(s: &str) -> u8 {
    let b = s.as_bytes();
    assert!(!b.is_empty(), "empty version part");
    let mut v: u32 = 0;
    let mut i = 0;
    while i < b.len() {
        assert!(b[i].is_ascii_digit(), "version part is not a number");
        v = v * 10 + (b[i] - b'0') as u32;
        assert!(v <= 255, "version part above 255");
        i += 1;
    }
    v as u8
}

/// Modbus FC04 0xA00C-0xA00F: major, minor, patch, flags ([`fw_flags`]). `src/comms/modbus/REGISTERS.md`.
pub const fn fw_version_words() -> [u16; 4] {
    [FW_VERSION[0] as u16, FW_VERSION[1] as u16, FW_VERSION_PATCH as u16, fw_flags()]
}

/// The version flags (Modbus 0xA00F): bit 0 a pre-release, bit 1 a V10
/// board's build, bit 2 a 48100 build: none 48200-v11, bit 1 48200-v10,
/// bit 2 48100-v11, both 48100-v10 (`board`).
pub const fn fw_flags() -> u16 {
    FW_PRERELEASE as u16 | (board::IS_V10 as u16) << 1 | (board::IS_48100 as u16) << 2
}

/// The firmware's name: OpenSeplos (boot log, Home Assistant, docs; on the
/// GX "OpenSeplos ab351", the name and the build id, as Connection
/// information, CAN 0x383/0x384, `comms::can::victron::CONNECTION_INFO`).
pub const FW_NAME: &str = "OpenSeplos";

/// CPU cycles for `us` microseconds at [`SYSCLK_HZ`] (for
/// `cortex_m::asm::delay`).
pub const fn cycles_us(us: u32) -> u32 {
    us * (SYSCLK_HZ / 1_000_000)
}

#[cfg(test)]
extern crate std;

// By area; each folder's mod.rs lists its modules.
pub mod board;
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

#[cfg(test)]
mod version_tests {
    use super::*;
    use std::format;

    #[test]
    fn parse_version_part_reads_decimal() {
        assert_eq!(parse_version_part("0"), 0);
        assert_eq!(parse_version_part("2"), 2);
        assert_eq!(parse_version_part("10"), 10);
        assert_eq!(parse_version_part("255"), 255);
    }

    #[test]
    #[should_panic]
    fn parse_version_part_refuses_256() {
        parse_version_part("256");
    }

    #[test]
    #[should_panic]
    fn parse_version_part_refuses_text() {
        parse_version_part("1a");
    }

    /// The numbers are the string's: one source (Cargo.toml).
    #[test]
    fn version_matches_cargo() {
        let [major, minor] = FW_VERSION;
        let core = format!("{major}.{minor}.{FW_VERSION_PATCH}");
        assert!(FW_VERSION_STR == core || FW_VERSION_STR.starts_with(&format!("{core}-")), "{FW_VERSION_STR}");
        assert_eq!(FW_PRERELEASE, FW_VERSION_STR.contains('-'));
        assert_eq!(fw_version_words(), [major as u16, minor as u16, FW_VERSION_PATCH as u16, fw_flags()]);
    }
}
