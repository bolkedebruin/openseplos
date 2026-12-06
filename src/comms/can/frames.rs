//! Frames that both CAN protocols send, with the same layout.
//!
//! | ID | Content | Pylon | Victron |
//! |---|---|---|---|
//! | 0x351 | charge voltage, charge current, discharge current, discharge voltage limits | yes | yes |
//! | 0x355 | SOC, SOH | SOC 0.01 % left out | with SOC 0.01 % |
//! | 0x356 | pack voltage, current, temperature | yes | yes |
//! | 0x372 | number of modules | yes | yes |
//! | 0x373 | lowest and highest cell voltage and temperature | temperatures rounded | truncated |
//! | 0x374-0x377 | module of each extreme | "0101" | "Pack-01#" |
//! | 0x379 | installed capacity | yes | yes |
//!
//! Multi-byte values are little endian. The C references are V1.43l: the
//! CAN telemetry snapshot 0x0800C16C and the frame builders of protocols 0
//! (Pylon, 0x080168AC) and 5 (Victron, 0x0801CCDC).

use crate::config::types::{BmsConfig, BmsRuntimeState};

/// A CAN frame ready to send: 11-bit ID and up to 8 data bytes.
pub struct CanFrame {
    pub id: u16,
    pub dlc: u8,
    pub data: [u8; 8],
}

/// CAN IDs.
pub mod id {
    pub const LIMITS: u16 = 0x351;
    pub const SOC_SOH: u16 = 0x355;
    pub const MEASUREMENTS: u16 = 0x356;
    pub const MODULES: u16 = 0x372;
    pub const CELL_EXTREMES: u16 = 0x373;
    pub const MIN_CELL_VOLTAGE_ID: u16 = 0x374;
    pub const MAX_CELL_VOLTAGE_ID: u16 = 0x375;
    pub const MIN_CELL_TEMPERATURE_ID: u16 = 0x376;
    pub const MAX_CELL_TEMPERATURE_ID: u16 = 0x377;
    pub const CAPACITY: u16 = 0x379;
}

/// An 8-byte frame.
pub const fn frame(id: u16, data: [u8; 8]) -> CanFrame {
    CanFrame { id, dlc: 8, data }
}

/// 10 mV to 0.1 V, rounding as C does: (v + 5) / 10.
pub fn pack_10mv_to_dv(v: u16) -> u16 {
    ((v as u32 + 5) / 10) as u16
}

/// A to 0.1 A, at most 65000, as C's 0x351 builder (0x08016AB0).
pub fn amps_to_da(a: u16) -> u16 {
    (a as u32 * 10).min(65000) as u16
}

/// Rated capacity in Ah (`config+0xB0` is Ah × 100).
pub fn capacity_ah(cfg: &BmsConfig) -> u16 {
    (cfg.rated_capacity_ah100 / 100) as u16
}

/// The remaining capacity in whole Ah, rounded (runtime+0x04, Ah × 100):
/// Victron 0x35F's available capacity.
pub fn remaining_ah(rt: &BmsRuntimeState) -> u16 {
    ((rt.remaining_capacity_ah100 as u32 + 50) / 100) as u16
}

/// 0x351 with the C firmware's limits: charge voltage limit (runtime+0xDA),
/// charge and discharge current limits (runtime+0x20, +0x1E), and
/// `dvl_pack_10mv` as the discharge voltage limit (C: config+0x0E, the pack
/// low-voltage alarm). Sent with `--features c-limits`; the default build
/// sends DVCC's limits (`limits.rs`).
pub fn build_limits_frame(runtime: &BmsRuntimeState, dvl_pack_10mv: u16) -> CanFrame {
    let cvl = pack_10mv_to_dv(runtime.charge_voltage_limit_10mv);
    let dvl = pack_10mv_to_dv(dvl_pack_10mv);
    let ccl = amps_to_da(runtime.charge_current_limit);
    // C reads the signed field as u16 (ldrh); a negative value clamps to 65000.
    let dcl = amps_to_da(runtime.discharge_current_limit as u16);
    build_limits_frame_values(cvl, ccl, dcl, dvl)
}

/// 0x351: charge voltage limit (0.1 V), charge current limit (0.1 A),
/// discharge current limit (0.1 A), discharge voltage limit (0.1 V).
pub fn build_limits_frame_values(cvl: u16, ccl: u16, dcl: u16, dvl: u16) -> CanFrame {
    let mut d = [0u8; 8];
    d[0..2].copy_from_slice(&cvl.to_le_bytes());
    d[2..4].copy_from_slice(&ccl.to_le_bytes());
    d[4..6].copy_from_slice(&dcl.to_le_bytes());
    d[6..8].copy_from_slice(&dvl.to_le_bytes());
    frame(id::LIMITS, d)
}

/// 0x355: SOC in % (bytes 0-1), SOH in % (bytes 2-3, rounded as C
/// 0x08016B06), and with `hires` (Victron) SOC in 0.01 % (bytes 4-5).
pub fn build_soc_frame(runtime: &BmsRuntimeState, hires: bool) -> CanFrame {
    // soc_permille is signed; a filter transient can take it outside 0..1000.
    let soc_permille = (runtime.soc_permille as i32).clamp(0, 1000) as u32;
    let soc_percent = (soc_permille / 10) as u16;
    let soc_hires = if hires { (soc_permille * 10) as u16 } else { 0 };
    let soh_percent = ((runtime.soh_permille as u32 + 5) / 10) as u16;
    let mut d = [0u8; 8];
    d[0..2].copy_from_slice(&soc_percent.to_le_bytes());
    d[2..4].copy_from_slice(&soh_percent.to_le_bytes());
    d[4..6].copy_from_slice(&soc_hires.to_le_bytes());
    frame(id::SOC_SOH, d)
}

/// 0x356: pack voltage in 0.01 V, current in 0.1 A (positive = charge,
/// C 0x0800C35C), average cell temperature in 0.1 °C (C 0x0800C246). All
/// three signed.
pub fn build_measurements_frame(runtime: &BmsRuntimeState) -> CanFrame {
    let voltage = runtime.pack_voltage as i16; // 10 mV = 0.01 V
    let current = runtime.pack_current / 10; // 10 mA -> 0.1 A
    let temperature = (runtime.avg_temperature as i16).wrapping_sub(2731); // 0.1 K -> 0.1 °C
    let mut d = [0u8; 8];
    d[0..2].copy_from_slice(&voltage.to_le_bytes());
    d[2..4].copy_from_slice(&current.to_le_bytes());
    d[4..6].copy_from_slice(&temperature.to_le_bytes());
    frame(id::MEASUREMENTS, d)
}

/// 0x372: modules online, modules blocking charge, modules blocking
/// discharge, modules offline. Always 1, 0, 0, 0: one pack, which never
/// reports itself as blocking (C: snapshot+0x2C).
pub fn build_modules_frame() -> CanFrame {
    frame(id::MODULES, [1, 0, 0, 0, 0, 0, 0, 0])
}

/// 0x379: installed capacity in Ah.
pub fn build_capacity_frame(cfg: &BmsConfig) -> CanFrame {
    let c = capacity_ah(cfg).to_le_bytes();
    frame(id::CAPACITY, [c[0], c[1], 0, 0, 0, 0, 0, 0])
}

/// 0.1 K to K, truncating, as C protocol 5 (Victron) does (0x0801D0F2).
fn k10_to_k(t: u16) -> u16 {
    ((t.wrapping_sub(2731) as i16 as i32 + 2731) / 10) as u16
}

/// 0.1 K to K, rounding, as C protocol 0 (Pylon) does (0x08016C0A).
fn k10_to_k_rounded(t: u16) -> u16 {
    ((t.wrapping_sub(2731).wrapping_add(2731) as i16 as i32 + 5) / 10) as u16
}

/// 0x373: lowest cell mV, highest cell mV, lowest temperature K, highest
/// temperature K. `rounded`: Pylon rounds the temperatures, Victron
/// truncates them.
pub fn build_cell_extremes_frame(rt: &BmsRuntimeState, rounded: bool) -> CanFrame {
    let k = if rounded { k10_to_k_rounded } else { k10_to_k };
    let mut d = [0u8; 8];
    d[0..2].copy_from_slice(&rt.min_cell_voltage.to_le_bytes());
    d[2..4].copy_from_slice(&rt.max_cell_voltage.to_le_bytes());
    d[4..6].copy_from_slice(&k(rt.min_temperature).to_le_bytes());
    d[6..8].copy_from_slice(&k(rt.max_temperature).to_le_bytes());
    frame(id::CELL_EXTREMES, d)
}

/// Index of the first highest and the first lowest value, as C's snapshot
/// loops (0x0800C1E0, 0x0800C26E). 0 if nothing is above 0 or below 0xFFFF.
pub fn extreme_indices(v: impl Iterator<Item = u16>) -> (u16, u16) {
    let (mut max, mut min, mut imax, mut imin) = (0u16, 0xFFFFu16, 0u16, 0u16);
    for (i, x) in v.enumerate() {
        if x > max {
            max = x;
            imax = i as u16;
        }
        if x < min {
            min = x;
            imin = i as u16;
        }
    }
    (imax, imin)
}

/// How 0x374-0x377 write the module number. Both protocols report the
/// module (`cell index / 16 + 1`), not the cell, so a single pack always
/// reports module 1.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum CellIdStyle {
    /// Victron: "Pack-01#" (C sprintf "Pack-%02x#", 0x0801D13E).
    Victron,
    /// Pylon: "0101" and four NUL bytes ('0', '1', two upper-case hex
    /// digits; C 0x080191C0, 0x08016C5E).
    Pylon,
}

pub(crate) fn pack_id(id: u16, index: u16, style: CellIdStyle) -> CanFrame {
    let n = ((index >> 4) + 1) as u8;
    match style {
        CellIdStyle::Victron => {
            let hex = |x: u8| if x < 10 { b'0' + x } else { b'a' + x - 10 };
            frame(id, [b'P', b'a', b'c', b'k', b'-', hex(n >> 4), hex(n & 0xF), b'#'])
        }
        CellIdStyle::Pylon => {
            let hex = |x: u8| if x < 10 { b'0' + x } else { b'A' + x - 10 };
            frame(id, [b'0', b'1', hex(n >> 4), hex(n & 0xF), 0, 0, 0, 0])
        }
    }
}

/// 0x374-0x377: the module with the lowest cell voltage (`which` 0), the
/// highest cell voltage (1), the lowest temperature (2) and the highest
/// temperature (3).
pub fn build_cell_id_frame(
    rt: &BmsRuntimeState,
    cfg: &BmsConfig,
    which: u8,
    style: CellIdStyle,
) -> CanFrame {
    let cells = rt.cell_voltages;
    let temps = rt.cell_temperatures;
    let n_cells = (cfg.cells_in_series as usize).min(cells.len());
    let n_temps = (cfg.temp_sensor_count as usize).min(temps.len());
    let (vmax, vmin) = extreme_indices(cells[..n_cells].iter().copied());
    let (tmax, tmin) = extreme_indices(temps[..n_temps].iter().copied());
    match which {
        0 => pack_id(id::MIN_CELL_VOLTAGE_ID, vmin, style),
        1 => pack_id(id::MAX_CELL_VOLTAGE_ID, vmax, style),
        2 => pack_id(id::MIN_CELL_TEMPERATURE_ID, tmin, style),
        _ => pack_id(id::MAX_CELL_TEMPERATURE_ID, tmax, style),
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// The runtime of the C V1.43l emulator's default pack (seplos_emu.py,
    /// 200 Ah) that produced the C frame captures in the protocol tests.
    pub(crate) fn c_runtime() -> BmsRuntimeState {
        let mut rt: BmsRuntimeState = crate::shared::zeroed();
        rt.pack_voltage = 5309;
        rt.soc_permille = 750;
        rt.remaining_capacity_ah100 = 15000; // 75 % of 200 Ah
        rt.soh_permille = 1000;
        rt.avg_temperature = 2982;
        rt.max_temperature = 2984;
        rt.min_temperature = 2980;
        rt.max_cell_voltage = 3325;
        rt.min_cell_voltage = 3310;
        rt.charge_current_limit = 80;
        rt.discharge_current_limit = 80;
        rt.charge_voltage_limit_10mv = 5760;
        rt.cell_voltages = [
            3320, 3317, 3321, 3315, 3325, 3310, 3318, 3320, 3316, 3322, 3311, 3325, 3313, 3320,
            3315, 3323,
        ];
        rt.cell_temperatures = [2981, 2984, 2980, 2983, 2731, 2731, 2731, 2731];
        rt.total_discharge_10ah = 40;
        rt
    }

    /// The C factory config with the emulator's 4 sensors and 200 Ah.
    pub(crate) fn c_config() -> BmsConfig {
        let mut cfg = BmsConfig::c_factory_default();
        cfg.temp_sensor_count = 4;
        cfg.rated_capacity_ah100 = 20000;
        cfg
    }

    /// 16 hex digits to 8 bytes.
    pub(crate) fn hex(s: &str) -> [u8; 8] {
        let mut d = [0u8; 8];
        for i in 0..8 {
            d[i] = u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap();
        }
        d
    }

    #[test]
    fn limits_soc_measurements_match_c_firmware() {
        let rt = c_runtime();
        assert_eq!(build_limits_frame(&rt, 4640).data, hex("400220032003d001"));
        assert_eq!(build_soc_frame(&rt, false).data, hex("4b00640000000000"));
        assert_eq!(build_soc_frame(&rt, true).data, hex("4b0064004c1d0000"));
        assert_eq!(build_measurements_frame(&rt).data, hex("bd140000fb000000"));
    }

    #[test]
    fn current_limits_clamp_like_c() {
        let mut rt = c_runtime();
        rt.charge_current_limit = 7000; // 70000 × 0.1 A -> 65000
        rt.discharge_current_limit = -80; // read as 0xFFB0 -> 65000
        let f = build_limits_frame(&rt, 4640);
        assert_eq!(u16::from_le_bytes([f.data[2], f.data[3]]), 65000);
        assert_eq!(u16::from_le_bytes([f.data[4], f.data[5]]), 65000);
    }

    #[test]
    fn pack_ids() {
        let v = CellIdStyle::Victron;
        assert_eq!(&pack_id(0x374, 15, v).data, b"Pack-01#");
        assert_eq!(&pack_id(0x374, 16, v).data, b"Pack-02#");
        assert_eq!(&pack_id(0x374, 0xF0, v).data, b"Pack-10#");
        assert_eq!(&pack_id(0x374, 0x90, CellIdStyle::Pylon).data, b"010A\0\0\0\0");
    }

    #[test]
    fn temperature_kelvin_like_c() {
        assert_eq!(k10_to_k(2989), 298);
        assert_eq!(k10_to_k(2731), 273);
        assert_eq!(k10_to_k(2630), 263); // -10.1 °C
        assert_eq!(k10_to_k_rounded(2985), 299);
        assert_eq!(k10_to_k_rounded(2984), 298);
    }
}
