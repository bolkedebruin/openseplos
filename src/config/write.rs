//! Modbus parameter writes into the config blocks, as C V1.43l / V1.5D
//! (same code, RAM addresses +0x620 in V1.5D). Pure logic: which bytes a
//! request changes and the flash page C would write. The flash writes
//! themselves are in [`super::store`], the runtime side in `modbus::task`.
//!
//! | Request | C (V1.43l) | Effect |
//! |---|---|---|
//! | FC10 0x1300+n | 0x0801235A | big-endian words into cfg (0x801224C, max 0x6A words), cfg+0xB4 clamped to cfg+0xB2, flash save 0x08014690 unless n == 1, capacity record +4/+6 = cfg+0xB2/0xB4, apply_config_changes 0x0801448C. Exception 06 while rt+0xDC bit3 is set. A bad range answers 02 and still clamps/saves/applies (OpenSeplos: changes nothing, IMPROVEMENTS.md 18). |
//! | FC0F 0x1400+n | 0x080121D0 | coil bits into cfg+0xD4..0xDD (0x0801210C, max 0x50 bits). n == 1: apply only. n > 1: cfg+0xD9 bit5 kept, flash save, apply, RTC record written. |
//! | FC10 0x1700+n | 0x0801299A | little-endian (raw byte order) words into secondary+0x28 (0x080122B2, max 0x33 words), secondary page saved (0x0800A634) even after exception 02. |
//! | FC10 0x1800 n=1 | 0x080129B0 | the word into the PCS block +0, cfg+0xD0 = it, flash save. 0x1823 n=1: PCS block +0x46. Other: exception 03. |
//! | FC10 0x150D | 0x0800A714 | zero-current calibration, see [`super::secondary::zero_current`]. |
//! | FC10 0x150E | 0x0800A6C4 | current gain calibration. |
//! | FC10 0x150F | 0x0800A774 | cell voltage calibration. |
//! | FC10 0x151B = 0x55AA | 0x080128DE -> 0x08014614 | factory defaults ([`factory_reset`]), flash save, RTC record defaults, rt+0xDC bit3. |
//!
//! Deliberate difference (IMPROVEMENTS.md 28): C takes every value. Here
//! the config a 0x1300, 0x1400 or 0x151B write would produce goes through
//! [`check`] first; one that breaks a [`Rule`] the current config keeps
//! (a protection switched off, beyond its bound or on the wrong side of
//! its alarm, a release on the wrong side, a cell count the AFE does not
//! show) answers exception 03 and changes nothing.

use super::flash::{compute_checksum, PRIMARY_CONFIG_WORDS, PRIMARY_DATA_WORDS};
use super::offsets::cfg;
use super::switches::lock::ZERO_CALIBRATED;
use super::types::BmsConfig;

/// Bytes of [`BmsConfig`] (the page holds them plus the checksum word).
pub const CONFIG_BYTES: usize = 0xE0;
/// FC10 0x1300: highest word count C accepts (offset + count <= 0x6A).
pub const CONFIG_REG_WORDS: usize = 0x6A;
/// FC0F 0x1400: coil bits over cfg+0xD4..0xDD.
pub const CONFIG_COIL_BITS: usize = 0x50;
/// Offset of the switch bytes FC0F 0x1400 writes.
pub const CONFIG_COIL_OFFSET: usize = 0xD4;

const _: () = assert!(core::mem::size_of::<BmsConfig>() == CONFIG_BYTES);

/// The config as bytes (memory order, as the flash page holds it).
pub fn config_bytes(cfg: &BmsConfig) -> [u8; CONFIG_BYTES] {
    crate::shared::from_bytes(crate::shared::bytes(cfg))
}

/// The config from bytes.
pub fn config_from_bytes(b: &[u8; CONFIG_BYTES]) -> BmsConfig {
    crate::shared::from_bytes(b)
}

fn data_byte(data: &[u8], i: usize) -> u8 {
    // `rtu::parse_request` drops frames whose byte count is short of the
    // count (C reads its receive buffer past it); this pad is a fallback.
    data.get(i).copied().unwrap_or(0)
}

/// C 0x0801224C: `count` big-endian words from `data` into `dst` at word
/// `offset` (the register address' low byte). False (exception 02, nothing
/// written) if `offset + count > max_words` or `count == 0`.
pub fn write_words_be(dst: &mut [u8], max_words: usize, offset: u8, count: u16, data: &[u8]) -> bool {
    write_words(dst, max_words, offset, count, data, true)
}

/// C 0x080122B2: the same in raw byte order (the first data byte to the
/// lower address), for the little-endian blocks (0x1500 time, 0x1700).
pub fn write_words_le(dst: &mut [u8], max_words: usize, offset: u8, count: u16, data: &[u8]) -> bool {
    write_words(dst, max_words, offset, count, data, false)
}

fn write_words(dst: &mut [u8], max_words: usize, offset: u8, count: u16, data: &[u8], be: bool) -> bool {
    let (off, n) = (offset as usize, count as usize);
    if off + n > max_words || n == 0 || (off + n) * 2 > dst.len() {
        return false;
    }
    for k in 0..n {
        let (a, b) = (data_byte(data, 2 * k), data_byte(data, 2 * k + 1));
        let (lo, hi) = if be { (b, a) } else { (a, b) };
        dst[2 * (off + k)] = lo;
        dst[2 * (off + k) + 1] = hi;
    }
    true
}

/// C 0x0801210C: FC0F coil bits into `dst`, bit `addr & 0xFF` on (byte
/// `bit / 8`, bit `bit % 8`), data bits LSB first as Modbus sends them.
/// False (exception 02) if `(addr & 0xFF) + count > max_bits` or
/// `count == 0`. Bits outside the range keep their value.
pub fn write_coils(dst: &mut [u8], max_bits: usize, addr: u16, count: u16, data: &[u8]) -> bool {
    let (start, n) = ((addr & 0xFF) as usize, count as usize);
    if start + n > max_bits || n == 0 || (start + n + 7) / 8 > dst.len() {
        return false;
    }
    for k in 0..n {
        let bit = data_byte(data, k / 8) >> (k % 8) & 1;
        let (byte, mask) = ((start + k) / 8, 1u8 << ((start + k) % 8));
        if bit != 0 {
            dst[byte] |= mask;
        } else {
            dst[byte] &= !mask;
        }
    }
    true
}

/// The 57-word page C's config save 0x08014690 (V1.5D 0x08014E10)
/// programs at 0x0803E000: the 56 config words (little-endian) and the
/// checksum 0x0801C6D0 over them.
pub fn primary_page(cfg: &[u8; CONFIG_BYTES]) -> [u32; PRIMARY_CONFIG_WORDS] {
    let mut w = [0u32; PRIMARY_CONFIG_WORDS];
    for (i, word) in w.iter_mut().take(PRIMARY_DATA_WORDS).enumerate() {
        *word = u32::from_le_bytes([cfg[4 * i], cfg[4 * i + 1], cfg[4 * i + 2], cfg[4 * i + 3]]);
    }
    w[PRIMARY_DATA_WORDS] = compute_checksum(&w[..PRIMARY_DATA_WORDS]);
    w
}


/// C 0x08014614 "Parameter Reset": the factory defaults (0x0801E5D4, for
/// the build's board: [`super::defaults::FACTORY_PRIMARY`]) with cfg+0xD9
/// bit5 kept.
pub fn factory_reset(old: &[u8; CONFIG_BYTES]) -> [u8; CONFIG_BYTES] {
    let mut c = super::defaults::FACTORY_PRIMARY;
    let at = cfg::LOCK_SWITCHES;
    c[at] = (c[at] & !ZERO_CALIBRATED) | (old[at] & ZERO_CALIBRATED);
    c
}

/// The capacity record (RTC SRAM, C 0x200033B4) after a factory reset:
/// C 0x0801E6B8, 12 bytes: history ring empty, 200.00 / 100.00 Ah, no
/// cycles, magic 0xA5.
pub const FACTORY_RTC_RECORD: [u8; 12] = [0, 0, 0, 0, 0x20, 0x4E, 0x10, 0x27, 0, 0, 0, 0xA5];

/// cfg+0xB2 / +0xB4: full and remaining capacity (Ah x 100).
pub fn capacities(c: &[u8; CONFIG_BYTES]) -> (u16, u16) {
    let word = |at: usize| u16::from_le_bytes([c[at], c[at + 1]]);
    (word(cfg::CHARGE_CAPACITY), word(cfg::REMAINING_CAPACITY))
}

/// Set cfg+0xB2 / +0xB4.
pub fn set_capacities(c: &mut [u8; CONFIG_BYTES], full: u16, remaining: u16) {
    c[cfg::CHARGE_CAPACITY..cfg::CHARGE_CAPACITY + 2].copy_from_slice(&full.to_le_bytes());
    c[cfg::REMAINING_CAPACITY..cfg::REMAINING_CAPACITY + 2].copy_from_slice(&remaining.to_le_bytes());
}

/// The RAM config as C holds it: cfg+0xB2/+0xB4 are the live full and
/// remaining capacity (rt+0x04/0x06; C refreshes them from the capacity
/// record at boot and on every 0x1300 read), so a page written from it
/// has them too.
pub fn live_config_bytes(config: &BmsConfig, runtime: &crate::config::types::BmsRuntimeState) -> [u8; CONFIG_BYTES] {
    let mut c = config_bytes(config);
    set_capacities(&mut c, runtime.full_capacity_ah100, runtime.remaining_capacity_ah100);
    c
}

/// FC10 0x1300 (C 0x0801235A) on the config `base`. Returns the new
/// config and whether the request was in range (else exception 02, with
/// the clamp still applied, as C).
///
/// `base` should hold the live capacities at +0xB2/+0xB4: C refreshes
/// them from the capacity record at boot (0x0800A8A6) and on every 0x1300
/// read (0x08012022), so they are current whenever BMS-Studio wrote after
/// reading. (C without a read in between would write back the values of
/// the last read; Rust uses the live ones.)
pub fn write_config_registers(base: &[u8; CONFIG_BYTES], addr: u16, count: u16, data: &[u8]) -> ([u8; CONFIG_BYTES], bool) {
    let mut c = *base;
    let ok = write_words_be(&mut c, CONFIG_REG_WORDS, addr as u8, count, data);
    let (full, rem) = capacities(&c);
    if rem > full {
        set_capacities(&mut c, full, full);
    }
    (c, ok)
}

/// FC0F 0x1400 (C 0x080121D0) on `base`: the new config and whether the
/// request was in range. Writes of more than one coil keep cfg+0xD9 bit5.
pub fn write_config_coils(base: &[u8; CONFIG_BYTES], addr: u16, count: u16, data: &[u8]) -> ([u8; CONFIG_BYTES], bool) {
    let mut c = *base;
    let ok = write_coils(&mut c[CONFIG_COIL_OFFSET..], CONFIG_COIL_BITS, addr, count, data);
    if count != 1 {
        let at = cfg::LOCK_SWITCHES;
        c[at] = (c[at] & !ZERO_CALIBRATED) | (base[at] & ZERO_CALIBRATED);
    }
    (c, ok)
}

/// The bounds of [`check`]'s rules.
pub mod bounds {
    /// The board's rated current (A, `board::RATED_CURRENT_A`, from its
    /// file in boards/): the configured discharge request current
    /// (cfg+0xCE, what DVCC asks the inverter for at most) stays within it.
    pub const BOARD_RATED_A: u16 = crate::board::RATED_CURRENT_A;
    /// The most the board may be charged with (A,
    /// `board::MAX_CHARGE_CURRENT_A`): the configured charge request
    /// current (cfg+0xCC) stays within it.
    pub const BOARD_CHARGE_A: u16 = crate::board::MAX_CHARGE_CURRENT_A;

    /// LFP (cell OV protection below 4100 mV, `charge::derating::is_li_ion`):
    /// the highest cell OV protection. LFP cells end their charge at
    /// 3.60-3.65 V; real pack 3600, C's defaults 3650.
    pub const LFP_CELL_OV_MAX_MV: u16 = 3800;
    /// Li-ion: the cell high-voltage alarm at least this (no LFP config has
    /// its alarm there), and the cell OV protection at most [`LI_ION_CELL_OV_MAX_MV`].
    pub const LI_ION_CELL_HIGH_ALARM_MIN_MV: u16 = 3800;
    pub const LI_ION_CELL_OV_MAX_MV: u16 = 4300;
    /// The lowest cell UV protection.
    pub const CELL_UV_MIN_MV: u16 = 2000;
    /// The lowest cell UV failure limit (cfg+0x24; it ends the forced
    /// output, `alarms::voltage`): 0 would let a forced output drain the
    /// cells to nothing.
    pub const CELL_UV_FAILURE_MIN_MV: u16 = 1500;
    /// The pack OV protection at most `cells x (cell OV protection + this)`,
    /// the pack UV protection at least `cells x (cell UV protection - this)`.
    pub const PACK_PER_CELL_MARGIN_MV: u32 = 100;
    /// The highest over-current protection, A: the current reads at most
    /// +-320 A (rt+0x98), a higher one never trips.
    pub const OC_MAX_A: i16 = 320;
    /// The highest over-temperature protection of the cells and the
    /// ambient sensor (80 °C) and of the MOSFETs (120 °C), the lowest
    /// under-temperature protection (-40 °C), 0.1 K.
    pub const CELL_OT_MAX_K10: u16 = 3531;
    pub const MOSFET_OT_MAX_K10: u16 = 3931;
    pub const UT_MIN_K10: u16 = 2331;
    /// A change of the cell count needs the AFE's raw readings to agree:
    /// the cells counted at least this, the others at most [`CELL_ABSENT_MV`].
    pub const CELL_PRESENT_MV: u16 = 1000;
    pub const CELL_ABSENT_MV: u16 = 500;
}

/// What [`check`] refuses a config write for (exception 03).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "hal", derive(defmt::Format))]
pub enum Rule {
    /// cfg+0x02, 1..=16.
    CellCount,
    /// A new cell count the AFE's raw cells do not show.
    CellCountMeasured,
    /// Cell high side: alarm release < alarm <= OV protection, OV release <
    /// OV protection.
    CellHigh,
    /// Cell low side: alarm release > alarm >= UV protection, UV release >
    /// UV protection, UV protection at least [`bounds::CELL_UV_MIN_MV`].
    CellLow,
    /// The chemistry the cell OV protection selects (4100 mV): LFP at most
    /// [`bounds::LFP_CELL_OV_MAX_MV`]; Li-ion only with a Li-ion high alarm.
    Chemistry,
    /// Cell UV failure (cfg+0x24) at least [`bounds::CELL_UV_FAILURE_MIN_MV`]
    /// and below the UV protection.
    CellUvFailure,
    /// Pack high side, as [`Rule::CellHigh`], and the OV protection no
    /// higher than the cells' ([`bounds::PACK_PER_CELL_MARGIN_MV`]).
    PackHigh,
    /// Pack low side, as [`Rule::CellLow`], and the UV protection no lower
    /// than the cells'.
    PackLow,
    /// Charge: 0 < alarm release < alarm <= OC <= secondary OC, OC at most
    /// [`bounds::OC_MAX_A`].
    ChargeCurrent,
    /// Discharge: the same, negative.
    DischargeCurrent,
    /// Each temperature group: high alarm release < high alarm <= OT, OT
    /// release < OT <= its maximum; low alarm release > low alarm >= UT, UT
    /// release > UT >= [`bounds::UT_MIN_K10`].
    ChargeTemperature,
    DischargeTemperature,
    AmbientTemperature,
    /// High side only, at most [`bounds::MOSFET_OT_MAX_K10`].
    MosfetTemperature,
    /// SOC (permille): low alarm release > low alarm >= low protection, its
    /// release > it, all at most 1000.
    Soc,
    /// Cell difference: failure release < failure, alarm release < alarm.
    CellDiff,
    /// Float lock release < float lock.
    Float,
    /// cfg+0xD4 bits 1, 5, 3: the cell OV, pack OV and cell UV protections
    /// may not be switched off.
    CellOvSwitch,
    PackOvSwitch,
    CellUvSwitch,
    /// cfg+0xCC / +0xCE: the charge and discharge request currents at most
    /// [`bounds::BOARD_RATED_A`] (the discharge one is stored negative).
    RequestCurrent,
}

type Check = fn(&BmsConfig) -> bool;

/// High side: release < alarm <= protection, protection release <
/// protection <= max.
fn high_side(alarm_release: u16, alarm: u16, release: u16, protection: u16, max: u16) -> bool {
    alarm_release < alarm && alarm <= protection && release < protection && protection <= max
}

/// Low side: release > alarm >= protection, protection release >
/// protection >= min.
fn low_side(alarm_release: u16, alarm: u16, release: u16, protection: u16, min: u16) -> bool {
    alarm_release > alarm && alarm >= protection && release > protection && protection >= min
}

fn temperatures(c: &[u16; 8], ot_max: u16) -> bool {
    high_side(c[0], c[1], c[2], c[3], ot_max) && low_side(c[4], c[5], c[6], c[7], bounds::UT_MIN_K10)
}

/// The rules, each true when the config keeps it.
const RULES: [(Rule, Check); 20] = {
    use super::switches::voltage as sw;
    use bounds::*;
    [
        (Rule::CellCount, |c| (1..=16).contains(&{ c.cells_in_series })),
        (Rule::RequestCurrent, |c| {
            let (chg, dsg) = (c.charge_request_current_a, c.discharge_request_current_a as i16);
            chg <= BOARD_CHARGE_A && dsg.unsigned_abs() <= BOARD_RATED_A
        }),
        (Rule::CellHigh, |c| {
            high_side(c.cell_high_alarm_release_mv, c.cell_high_alarm_mv, c.cell_ov_protection_release_mv, c.cell_ov_protection_mv, u16::MAX)
        }),
        (Rule::CellLow, |c| {
            low_side(c.cell_low_alarm_release_mv, c.cell_low_alarm_mv, c.cell_uv_protection_release_mv, c.cell_uv_protection_mv, CELL_UV_MIN_MV)
        }),
        (Rule::Chemistry, |c| {
            let ov = c.cell_ov_protection_mv;
            if crate::charge::derating::is_li_ion(ov) {
                c.cell_high_alarm_mv >= LI_ION_CELL_HIGH_ALARM_MIN_MV && ov <= LI_ION_CELL_OV_MAX_MV
            } else {
                ov <= LFP_CELL_OV_MAX_MV
            }
        }),
        (Rule::CellUvFailure, |c| (CELL_UV_FAILURE_MIN_MV..c.cell_uv_protection_mv).contains(&{ c.cell_uv_failure_mv })),
        (Rule::PackHigh, |c| {
            let n = c.cells_in_series as u32;
            high_side(c.pack_high_alarm_release_10mv, c.pack_high_alarm_10mv, c.pack_ov_protection_release_10mv, c.pack_ov_protection_10mv, u16::MAX)
                && c.pack_ov_protection_10mv as u32 * 10 <= n * (c.cell_ov_protection_mv as u32 + PACK_PER_CELL_MARGIN_MV)
        }),
        (Rule::PackLow, |c| {
            let n = c.cells_in_series as u32;
            low_side(c.pack_low_alarm_release_10mv, c.pack_low_alarm_10mv, c.pack_uv_protection_release_10mv, c.pack_uv_protection_10mv, 0)
                && c.pack_uv_protection_10mv as u32 * 10 >= n * (c.cell_uv_protection_mv as u32).saturating_sub(PACK_PER_CELL_MARGIN_MV)
        }),
        (Rule::ChargeCurrent, |c| {
            let (r, a, oc, oc2) = (c.charge_current_alarm_release_a, c.charge_current_alarm_a, c.charge_oc_a, c.secondary_charge_oc_a);
            0 < r && r < a && a <= oc && oc <= oc2 && oc <= OC_MAX_A
        }),
        (Rule::DischargeCurrent, |c| {
            let (r, a, oc, oc2) = (c.discharge_current_alarm_release_a, c.discharge_current_alarm_a, c.discharge_oc_a, c.secondary_discharge_oc_a);
            0 > r && r > a && a >= oc && oc >= oc2 && oc >= -OC_MAX_A
        }),
        (Rule::ChargeTemperature, |c| {
            temperatures(
                &[
                    c.charge_temp_high_alarm_release, c.charge_temp_high_alarm, c.charge_ot_protection_release, c.charge_ot_protection,
                    c.charge_temp_low_alarm_release, c.charge_temp_low_alarm, c.charge_ut_protection_release, c.charge_ut_protection,
                ],
                CELL_OT_MAX_K10,
            )
        }),
        (Rule::DischargeTemperature, |c| {
            temperatures(
                &[
                    c.discharge_temp_high_alarm_release, c.discharge_temp_high_alarm, c.discharge_ot_protection_release, c.discharge_ot_protection,
                    c.discharge_temp_low_alarm_release, c.discharge_temp_low_alarm, c.discharge_ut_protection_release, c.discharge_ut_protection,
                ],
                CELL_OT_MAX_K10,
            )
        }),
        (Rule::AmbientTemperature, |c| {
            temperatures(
                &[
                    c.ambient_temp_high_alarm_release, c.ambient_temp_high_alarm, c.ambient_ot_protection_release, c.ambient_ot_protection,
                    c.ambient_temp_low_alarm_release, c.ambient_temp_low_alarm, c.ambient_ut_protection_release, c.ambient_ut_protection,
                ],
                CELL_OT_MAX_K10,
            )
        }),
        (Rule::MosfetTemperature, |c| {
            high_side(c.mosfet_temp_high_alarm_release, c.mosfet_temp_high_alarm, c.mosfet_ot_protection_release, c.mosfet_ot_protection, MOSFET_OT_MAX_K10)
        }),
        (Rule::Soc, |c| {
            low_side(c.soc_low_alarm_release, c.soc_low_alarm, c.soc_low_protection_release, c.soc_low_protection, 0)
                && c.soc_low_alarm_release <= 1000
                && c.soc_low_protection_release <= 1000
                && c.full_release_soc <= 1000
        }),
        (Rule::CellDiff, |c| c.cell_diff_failure_release_mv < c.cell_diff_failure_mv && c.cell_diff_alarm_release_mv < c.cell_diff_alarm_mv),
        (Rule::Float, |c| c.float_release_mv < c.float_lock_mv),
        (Rule::CellOvSwitch, |c| c.voltage_switches & sw::CELL_OVER_VOLTAGE != 0),
        (Rule::PackOvSwitch, |c| c.voltage_switches & sw::PACK_OVER_VOLTAGE != 0),
        (Rule::CellUvSwitch, |c| c.voltage_switches & sw::CELL_UNDER_VOLTAGE != 0),
    ]
};

/// The range check of a config write (OpenSeplos; C 0x0801235A,
/// 0x080121D0, 0x080129B0 and 0x08014614 take every value, IMPROVEMENTS.md
/// 28): `new` is what a 0x1300, 0x1400, 0x1800 or 0x151B write would put
/// into RAM (and flash), `old` the config it replaces, `raw_cells` the
/// AFE's raw cell readings (rt+0x9E, mV). Err: refused, nothing changes.
///
/// A write may not break a [`Rule`] that `old` keeps: a config that
/// already breaks one (an old C-era page) can still be written, the rule
/// is only enforced once it holds. BMS-Studio writes whole pages, so a
/// consistent page passes whatever order its fields are in. The cell count
/// may change only to what the AFE measures (`Rule::CellCountMeasured`:
/// the cells counted read at least 1 V, the rest at most 0.5 V; an AFE that
/// reads nothing refuses any change).
pub fn check(old: &[u8; CONFIG_BYTES], new: &[u8; CONFIG_BYTES], raw_cells: &[u16; 16]) -> Result<(), Rule> {
    let (o, n) = (config_from_bytes(old), config_from_bytes(new));
    for (rule, keeps) in RULES {
        if keeps(&o) && !keeps(&n) {
            return Err(rule);
        }
    }
    let cells = n.cells_in_series;
    if cells != o.cells_in_series {
        let k = (cells as usize).min(raw_cells.len());
        let (counted, rest) = raw_cells.split_at(k);
        if !counted.iter().all(|&v| v >= bounds::CELL_PRESENT_MV) || !rest.iter().all(|&v| v <= bounds::CELL_ABSENT_MV) {
            return Err(Rule::CellCountMeasured);
        }
    }
    Ok(())
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::config::switches;
    use crate::config::defaults::C_FACTORY_PRIMARY;

    fn hex(s: &str) -> Vec<u8> {
        let s: String = s.split_whitespace().collect();
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    #[test]
    fn be_words_and_range() {
        let mut c = C_FACTORY_PRIMARY;
        // 0x130A n=2: cfg+0x14 = 3450, +0x16 = 3550 (BMS-Studio sends BE)
        assert!(write_words_be(&mut c, CONFIG_REG_WORDS, 0x0A, 2, &[0x0D, 0x7A, 0x0D, 0xDE]));
        assert_eq!(&c[0x14..0x18], &[0x7A, 0x0D, 0xDE, 0x0D]);
        assert_eq!(&c[..0x14], &C_FACTORY_PRIMARY[..0x14]);
        assert_eq!(&c[0x18..], &C_FACTORY_PRIMARY[0x18..]);
        // the last word 0x1369, and one past it
        assert!(write_words_be(&mut c, CONFIG_REG_WORDS, 0x69, 1, &[1, 2]));
        assert_eq!(&c[0xD2..0xD4], &[2, 1]);
        let before = c;
        assert!(!write_words_be(&mut c, CONFIG_REG_WORDS, 0x69, 2, &[0; 4]));
        assert!(!write_words_be(&mut c, CONFIG_REG_WORDS, 0, 0, &[]));
        assert_eq!(c, before);
    }

    #[test]
    fn le_words_keep_byte_order() {
        let mut blk = [0u8; 0x66];
        assert!(write_words_le(&mut blk, 0x33, 0x01, 2, b"ABCD"));
        assert_eq!(&blk[2..6], b"ABCD");
        assert!(!write_words_le(&mut blk, 0x33, 0x32, 2, b"ABCD"));
    }

    #[test]
    fn coils_like_c() {
        // 0x1400 n=0x50: all ten bytes
        let mut d = [0u8; 10];
        let data: Vec<u8> = (1..=10).collect();
        assert!(write_coils(&mut d, 0x50, 0x1400, 0x50, &data));
        assert_eq!(&d[..], &data[..]);
        // 0x1403 n=7 (bits 3..9): unaligned, both ends keep their bits
        let mut d = [0xFFu8, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0];
        assert!(write_coils(&mut d, 0x50, 0x1403, 7, &[0b0101_0010]));
        assert_eq!(d[0], 0b1001_0111); // bits 0-2 kept, 3..7 = 0,1,0,0,1
        assert_eq!(d[1], 0b1111_1110); // bits 8,9 = 0,1; 10.. kept
        // one coil
        let mut d = [0u8; 10];
        assert!(write_coils(&mut d, 0x50, 0x144F, 1, &[1]));
        assert_eq!(d[9], 0x80);
        assert!(!write_coils(&mut d, 0x50, 0x144F, 2, &[3]));
        assert!(!write_coils(&mut d, 0x50, 0x1400, 0, &[]));
    }

    /// C V1.43l in the emulator (factory config page, 0x130A n=2 = 3450 /
    /// 3550): the page it programmed at 0x0803E000, checksum included.
    #[test]
    fn page_of_a_write_is_c_byte_for_byte() {
        let (c, ok) = write_config_registers(&C_FACTORY_PRIMARY, 0x130A, 2, &[0x0D, 0x7A, 0x0D, 0xDE]);
        assert!(ok);
        let page = primary_page(&c);
        let mut bytes = Vec::new();
        for w in page {
            bytes.extend_from_slice(&w.to_le_bytes());
        }
        assert_eq!(&bytes[..0xE0], &c[..]);
        let sum = compute_checksum(&page[..PRIMARY_DATA_WORDS]);
        assert_eq!(page[PRIMARY_DATA_WORDS], sum);
        assert!(crate::config::flash::verify_primary_config(&page));
    }

    /// The emulator's config page before and after C V1.43l served the
    /// writes of the parity run (2026-11-25, live capacity 102.40 / 76.80
    /// Ah): 0x130A n=2 = 3450/3550, 0x1301 n=1 = 16, 0x1369 n=2 (exception
    /// 02, saved anyway), FC0F 0x1400 n=80 (bit 0 flipped), FC0F 0x1407 n=1
    /// = 0 (RAM only, saved by the next save), 0x1800 = 5. The same steps
    /// here give C's page byte for byte, checksum included.
    #[test]
    fn c_page_after_the_parity_writes() {
        let boot = hex("040010004015e01540158016c0122012c012e010480dac0d480d420e1c0c540b1c0cc409d007c8006400670010276e006400c800102799ff97ff92ff640006ff2c01d4fe6a0058020500b80b64000a00ac0d480ddc05e8032003c8001e00810c9f0c9f0cd10cdd0abf0aab0a470a9f0cd10cd10c030dc90a470aab0a150a810c9f0cd10c030dc90aab0aab0a470afd0d2f0efd0df70e0f0bab0a9f0cab0a0a00480d32001e00c0039600640046003200204e204e102730003c00f0000a00070000000d000000f4012c0180165000b0ff00000800ffff3f017b239b0f0300000053a72323");
        let c_page = hex("040010004015e01540158016c0122012c012e0107a0dde0d480d420e1c0c540b1c0cc409d007c8006400670010276e006400c800102799ff97ff92ff640006ff2c01d4fe6a0058020500b80b64000a00ac0d480ddc05e8032003c8001e00810c9f0c9f0cd10cdd0abf0aab0a470a9f0cd10cd10c030dc90a470aab0a150a810c9f0cd10c030dc90aab0aab0a470afd0d2f0efd0df70e0f0bab0a9f0cab0a0a00480d32001e00c0039600640046003200204e0028001e30003c00f0000a00070000000d000000f4012c0180165000b0ff050008007eff3f017b239b0f03000000adb01149");
        let mut c: [u8; CONFIG_BYTES] = boot[..CONFIG_BYTES].try_into().unwrap();
        let mut rt: crate::config::types::BmsRuntimeState = crate::shared::zeroed();
        // What modbus::task does: the live capacities, the write, apply.
        let mut step = |c: &mut [u8; CONFIG_BYTES], f: &dyn Fn(&[u8; CONFIG_BYTES]) -> [u8; CONFIG_BYTES]| {
            set_capacities(c, 10240, 7680);
            *c = f(c);
            let mut cfg = config_from_bytes(c);
            crate::config::apply::apply_config_changes(&mut cfg, &mut rt);
            *c = config_bytes(&cfg);
        };
        step(&mut c, &|b| write_config_registers(b, 0x130A, 2, &[0x0D, 0x7A, 0x0D, 0xDE]).0);
        step(&mut c, &|b| write_config_registers(b, 0x1301, 1, &[0, 16]).0);
        step(&mut c, &|b| write_config_registers(b, 0x1369, 2, &[0, 1, 0, 2]).0);
        let mut bits = [0u8; 10];
        bits.copy_from_slice(&c[cfg::VOLTAGE_SWITCHES..cfg::VOLTAGE_SWITCHES + 10]);
        bits[0] ^= 1;
        step(&mut c, &|b| write_config_coils(b, 0x1400, 0x50, &bits).0);
        step(&mut c, &|b| write_config_coils(b, 0x1407, 1, &[0]).0);
        step(&mut c, &|b| {
            let mut x = *b;
            x[cfg::PROTOCOL_INDEX..cfg::PROTOCOL_INDEX + 2].copy_from_slice(&5u16.to_le_bytes());
            x
        });
        set_capacities(&mut c, 10240, 7680);
        let page: Vec<u8> = primary_page(&c).iter().flat_map(|w| w.to_le_bytes()).collect();
        assert_eq!(page, c_page);
    }

    /// The development pack's config page (`testdata/pack_config_page.bin`:
    /// its flash 0x0803E000, 2026-11-25, checksum included).
    pub fn real_pack_page() -> [u8; CONFIG_BYTES] {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/pack_config_page.bin");
        let flash = std::fs::read(path).unwrap();
        let page = &flash[..4 * crate::config::flash::PRIMARY_CONFIG_WORDS];
        let mut words = [0u32; crate::config::flash::PRIMARY_CONFIG_WORDS];
        for (i, w) in words.iter_mut().enumerate() {
            *w = u32::from_le_bytes(page[4 * i..4 * i + 4].try_into().unwrap());
        }
        assert!(crate::config::flash::verify_primary_config(&words), "the dump's page checksum");
        page[..CONFIG_BYTES].try_into().unwrap()
    }

    const CELLS_16: [u16; 16] = [3300; 16];

    /// The config as FC10 0x1300 n=0x6A data (big-endian words), as
    /// BMS-Studio writes a page.
    fn as_request(c: &[u8; CONFIG_BYTES]) -> Vec<u8> {
        (0..CONFIG_REG_WORDS).flat_map(|i| [c[2 * i + 1], c[2 * i]]).collect()
    }

    fn with(base: &[u8; CONFIG_BYTES], f: impl FnOnce(&mut BmsConfig)) -> [u8; CONFIG_BYTES] {
        let mut c = config_from_bytes(base);
        f(&mut c);
        config_bytes(&c)
    }

    /// The development pack's page and C's defaults keep every rule, and either
    /// may be written over the other (BMS-Studio, 0x151B).
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn real_page_and_c_defaults_pass() {
        let real = real_pack_page();
        for c in [&real, &C_FACTORY_PRIMARY] {
            let cfg = config_from_bytes(c);
            for (rule, keeps) in RULES {
                assert!(keeps(&cfg), "{rule:?}");
            }
        }
        for (old, new) in [(&real, &real), (&real, &C_FACTORY_PRIMARY), (&C_FACTORY_PRIMARY, &real)] {
            assert_eq!(check(old, new, &CELLS_16), Ok(()));
            // As BMS-Studio sends it: the whole page in one request.
            // (0x1300 reaches cfg+0x00..0xD3; the switches go by FC0F.)
            let (c, ok) = write_config_registers(old, 0x1300, CONFIG_REG_WORDS as u16, &as_request(new));
            assert!(ok);
            assert_eq!(c[..2 * CONFIG_REG_WORDS], new[..2 * CONFIG_REG_WORDS]);
            assert_eq!(check(old, &c, &CELLS_16), Ok(()));
            let (c, ok) = write_config_coils(&c, 0x1400, CONFIG_COIL_BITS as u16, &new[CONFIG_COIL_OFFSET..CONFIG_COIL_OFFSET + 10]);
            assert!(ok);
            assert_eq!(check(old, &c, &CELLS_16), Ok(()));
        }
        assert_eq!(check(&real, &factory_reset(&real), &CELLS_16), Ok(()));
    }

    /// The red-team writes, each on the development pack's page: refused.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn writes_that_weaken_a_protection_are_refused() {
        let real = real_pack_page();
        let refused = |f: &dyn Fn(&mut BmsConfig), want: Rule| {
            let new = with(&real, |c| f(c));
            assert_eq!(check(&real, &new, &CELLS_16), Err(want));
            // As BMS-Studio's whole page (0x1300 or 0x1400).
            let (c, ok) = if new[..CONFIG_COIL_OFFSET] == real[..CONFIG_COIL_OFFSET] {
                write_config_coils(&real, 0x1400, CONFIG_COIL_BITS as u16, &new[CONFIG_COIL_OFFSET..CONFIG_COIL_OFFSET + 10])
            } else {
                write_config_registers(&real, 0x1300, CONFIG_REG_WORDS as u16, &as_request(&new))
            };
            assert!(ok);
            assert_eq!(check(&real, &c, &CELLS_16), Err(want));
        };
        // Cell OV protection: Li-ion on an LFP page, above LFP's bound,
        // off, below its alarm; the alarm raised above it.
        refused(&|c| c.cell_ov_protection_mv = 4150, Rule::Chemistry);
        refused(&|c| c.cell_ov_protection_mv = 3900, Rule::Chemistry);
        refused(&|c| c.cell_ov_protection_mv = 65535, Rule::Chemistry);
        refused(&|c| c.cell_ov_protection_mv = 3500, Rule::CellHigh);
        refused(&|c| c.cell_high_alarm_mv = 3700, Rule::CellHigh);
        refused(&|c| c.cell_ov_protection_release_mv = 3650, Rule::CellHigh);
        // Cell UV: off, below its floor, release under it, failure 0.
        refused(&|c| c.cell_uv_protection_mv = 0, Rule::CellLow);
        refused(&|c| { c.cell_uv_protection_mv = 1900; c.cell_uv_failure_mv = 1500 }, Rule::CellLow);
        refused(&|c| c.cell_uv_protection_release_mv = 2600, Rule::CellLow);
        refused(&|c| c.cell_uv_failure_mv = 0, Rule::CellUvFailure);
        refused(&|c| c.cell_uv_failure_mv = 2700, Rule::CellUvFailure);
        // Cell count: 0, 18 (CVL 63 V), 1 and 15 against the pack limits.
        refused(&|c| c.cells_in_series = 0, Rule::CellCount);
        refused(&|c| c.cells_in_series = 18, Rule::CellCount);
        refused(&|c| c.cells_in_series = 1, Rule::PackHigh);
        refused(&|c| c.cells_in_series = 15, Rule::PackHigh);
        // Pack OV / UV off.
        refused(&|c| c.pack_ov_protection_10mv = 65535, Rule::PackHigh);
        refused(&|c| c.pack_uv_protection_10mv = 0, Rule::PackLow);
        // Over-current and temperature protections off or out of order.
        refused(&|c| c.charge_oc_a = 32767, Rule::ChargeCurrent);
        refused(&|c| c.charge_request_current_a = 201, Rule::RequestCurrent);
        refused(&|c| c.discharge_request_current_a = (-250i16) as u16, Rule::RequestCurrent);
        refused(&|c| c.discharge_oc_a = -32768, Rule::DischargeCurrent);
        refused(&|c| c.charge_ot_protection = 65535, Rule::ChargeTemperature);
        refused(&|c| c.discharge_ut_protection = 0, Rule::DischargeTemperature);
        refused(&|c| c.ambient_ot_protection_release = 3400, Rule::AmbientTemperature);
        refused(&|c| c.mosfet_ot_protection = 4500, Rule::MosfetTemperature);
        refused(&|c| c.soc_low_protection = 200, Rule::Soc);
        refused(&|c| c.cell_diff_failure_release_mv = 1000, Rule::CellDiff);
        refused(&|c| c.float_release_mv = 3600, Rule::Float);
        // The cell OV, pack OV and cell UV protection switches.
        use switches::voltage::*;
        refused(&|c| c.voltage_switches &= !CELL_OVER_VOLTAGE, Rule::CellOvSwitch);
        refused(&|c| c.voltage_switches &= !PACK_OVER_VOLTAGE, Rule::PackOvSwitch);
        refused(&|c| c.voltage_switches &= !CELL_UNDER_VOLTAGE, Rule::CellUvSwitch);
        // Any other switch may go off (BMS-Studio's choice), the pack UV
        // and the alarms too.
        let off = with(&real, |c| {
            c.voltage_switches = CELL_OVER_VOLTAGE | PACK_OVER_VOLTAGE | CELL_UNDER_VOLTAGE;
            c.current_switches = 0;
            c.cell_temp_switches = 0;
        });
        assert_eq!(check(&real, &off, &CELLS_16), Ok(()));
    }

    /// Changes that keep the rules pass: tighter limits, a consistent
    /// Li-ion page, another cell count the AFE shows.
    #[test]
    fn consistent_changes_pass() {
        let real = real_pack_page();
        let ok = |new: [u8; CONFIG_BYTES], cells: &[u16; 16]| assert_eq!(check(&real, &new, cells), Ok(()));
        ok(with(&real, |c| { c.cell_ov_protection_mv = 3650; c.cell_high_alarm_mv = 3600 }), &CELLS_16);
        ok(with(&real, |c| c.cell_uv_protection_mv = 2800), &CELLS_16);
        ok(with(&real, |c| { c.charge_oc_a = 208; c.secondary_charge_oc_a = 250 }), &CELLS_16);
        // Li-ion, its alarms with it.
        ok(
            with(&real, |c| {
                c.cell_high_alarm_release_mv = 4050;
                c.cell_high_alarm_mv = 4150;
                c.cell_ov_protection_release_mv = 4100;
                c.cell_ov_protection_mv = 4200;
                c.pack_ov_protection_10mv = 6720;
            }),
            &CELLS_16,
        );
        // 15 cells with the pack limits for 15: only if the AFE shows 15.
        let fifteen = with(&real, |c| {
            c.cells_in_series = 15;
            c.pack_ov_protection_10mv = 5400;
            c.pack_high_alarm_10mv = 5325;
            c.pack_high_alarm_release_10mv = 5250;
            c.pack_ov_protection_release_10mv = 5250;
            c.pack_uv_protection_10mv = 4050;
        });
        assert_eq!(check(&real, &fifteen, &CELLS_16), Err(Rule::CellCountMeasured));
        let mut cells = CELLS_16;
        cells[15] = 2;
        ok(fifteen, &cells);
        assert_eq!(check(&real, &fifteen, &[0; 16]), Err(Rule::CellCountMeasured), "AFE reads nothing");
        // And back to 16 needs 16 cells.
        assert_eq!(check(&fifteen, &real, &cells), Err(Rule::CellCountMeasured));
        assert_eq!(check(&fifteen, &real, &CELLS_16), Ok(()));
    }

    /// A rule the old config already breaks is not enforced: such a page
    /// (C took any value) can still be written.
    #[test]
    fn a_rule_already_broken_does_not_block_other_writes() {
        let broken = with(&real_pack_page(), |c| c.charge_ot_protection = 3100);
        let new = with(&broken, |c| c.cell_ov_protection_mv = 3650);
        assert_eq!(check(&broken, &new, &CELLS_16), Ok(()));
        // Once fixed, it holds.
        let fixed = with(&new, |c| c.charge_ot_protection = 3281);
        assert_eq!(check(&new, &fixed, &CELLS_16), Ok(()));
        assert_eq!(check(&fixed, &new, &CELLS_16), Err(Rule::ChargeTemperature));
    }

    #[test]
    fn remaining_clamped_to_full() {
        let mut base = C_FACTORY_PRIMARY;
        set_capacities(&mut base, 20000, 15000);
        // 0x1359 n=2: full 100.00 Ah, remaining 150.00 Ah -> 100.00
        let (c, ok) = write_config_registers(&base, 0x1359, 2, &[0x27, 0x10, 0x3A, 0x98]);
        assert!(ok);
        assert_eq!(capacities(&c), (10000, 10000));
        // Out of range: exception, but the clamp happens anyway (C).
        set_capacities(&mut base, 100, 200);
        let (c, ok) = write_config_registers(&base, 0x1369, 2, &[0; 4]);
        assert!(!ok);
        assert_eq!(capacities(&c), (100, 100));
    }

    #[test]
    fn multi_coil_write_keeps_d9_bit5() {
        let base = C_FACTORY_PRIMARY; // D9 = 0x23
        let mut data = [0u8; 10];
        data.copy_from_slice(&base[cfg::VOLTAGE_SWITCHES..cfg::FAILURE_SWITCHES + 1]);
        data[5] = 0x00; // D9 all off
        let (c, ok) = write_config_coils(&base, 0x1400, 0x50, &data);
        assert!(ok);
        assert_eq!(c[cfg::LOCK_SWITCHES], switches::lock::ZERO_CALIBRATED);
        // A single coil may change it (bit 0x2D = D9 bit5).
        let (c, _) = write_config_coils(&base, 0x142D, 1, &[0]);
        assert_eq!(c[cfg::LOCK_SWITCHES], switches::lock::SHORT_CIRCUIT_LOCK | switches::lock::REVERSE_CURRENT);
    }

    #[test]
    fn factory_reset_keeps_d9_bit5() {
        let mut old = [0u8; CONFIG_BYTES];
        assert_eq!(factory_reset(&old)[0xD9], 0x03);
        old[0xD9] = 0x20;
        let f = factory_reset(&old);
        assert_eq!(f[0xD9], 0x23);
        assert_eq!(&f[..0xD9], &crate::config::defaults::FACTORY_PRIMARY[..0xD9]);
    }
}
