//! FC04 register groups that are a plain copy of a struct in RAM: the
//! struct's little-endian u16 words, sent big endian, as C's
//! `modbus_read_registers` does. The other groups (0x1500 clock, 0x1600
//! history, 0x1700 identity, 0x1800 protocol, 0x8000 log) are built in
//! `handler` and `task`.

use crate::comms::modbus::map;
use crate::config::types::{BmsConfig, BmsRuntimeState};

/// Which struct a group copies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    Runtime,
    Config,
}

/// A register group: `words` registers from byte `offset` of `source`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Group {
    pub addr: u16,
    pub source: Source,
    pub offset: usize,
    pub words: usize,
}

/// The plain groups. (0x2000, 0x2100, 0x2900 are computed: `system`.)
pub const GROUPS: [Group; 3] = [
    // Pack: voltage, current, capacities, SOC, SOH, cell and temperature
    // summary, current limits (BmsRuntimeState 0x00..0x23).
    Group { addr: map::group::TELEMETRY, source: Source::Runtime, offset: 0x00, words: 18 },
    // 16 cell voltages, 8 cell temperatures, ambient, MOSFET (0x24..0x57).
    Group { addr: map::group::CELLS, source: Source::Runtime, offset: 0x24, words: 26 },
    // The config, 0x6A words (0x00..0xD3); `handler` puts the live
    // capacities into 0x1359/0x135A.
    Group { addr: map::group::CONFIG, source: Source::Config, offset: 0x00, words: 0x6A },
];

/// The plain group `addr` is in.
pub fn group(addr: u16) -> Option<&'static Group> {
    GROUPS.iter().find(|g| g.addr == map::group_of(addr))
}

/// The bytes a group copies from.
pub fn source_bytes<'a>(source: Source, runtime: &'a BmsRuntimeState, config: &'a BmsConfig) -> &'a [u8] {
    match source {
        Source::Runtime => crate::shared::bytes(runtime),
        Source::Config => crate::shared::bytes(config),
    }
}

/// Registers `start..start + count` of group `g`, big endian, into `out`.
/// Returns the byte count, or None past the end of the group.
pub fn read_group(g: &Group, src: &[u8], start: usize, count: usize, out: &mut [u8]) -> Option<usize> {
    if start + count > g.words || out.len() < count * 2 {
        return None;
    }
    for i in 0..count {
        let at = g.offset + (start + i) * 2;
        let word = u16::from_le_bytes([*src.get(at)?, *src.get(at + 1)?]);
        out[i * 2..i * 2 + 2].copy_from_slice(&word.to_be_bytes());
    }
    Some(count * 2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shared::zeroed;

    fn read(addr: u16, count: usize, rt: &BmsRuntimeState, cfg: &BmsConfig) -> Option<Vec<u8>> {
        let g = group(addr)?;
        let mut out = [0u8; 256];
        let n = read_group(g, source_bytes(g.source, rt, cfg), (addr & 0xFF) as usize, count, &mut out)?;
        Some(out[..n].to_vec())
    }

    /// Golden test against the C firmware: the words C V1.43l returns for
    /// FC04 0x1000 in the emulator (RAM 0x200033C0 dump). Filling the struct
    /// *by field name* must reproduce them exactly, which pins every field to
    /// its C offset.
    #[test]
    fn basic_telemetry_matches_c_firmware() {
        let mut rt: BmsRuntimeState = zeroed();
        rt.pack_voltage = 5309;
        rt.pack_current = 0;
        rt.remaining_capacity_ah100 = 7680;
        rt.full_capacity_ah100 = 10240;
        rt.total_discharge_10ah = 42;
        rt.soc_permille = 750;
        rt.soh_permille = 1000;
        rt.cycles = 2;
        rt.avg_cell_voltage = 3318;
        rt.avg_temperature = 2982;
        rt.max_cell_voltage = 3325;
        rt.min_cell_voltage = 3310;
        rt.max_temperature = 2984;
        rt.min_temperature = 2980;
        rt.output_ratio_permille = 1000;
        let c_reply: [u8; 36] = [
            0x14, 0xbd, 0x00, 0x00, 0x1e, 0x00, 0x28, 0x00, 0x00, 0x2a, 0x02, 0xee,
            0x03, 0xe8, 0x00, 0x02, 0x0c, 0xf6, 0x0b, 0xa6, 0x0c, 0xfd, 0x0c, 0xee,
            0x0b, 0xa8, 0x0b, 0xa4, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0xe8,
        ];
        assert_eq!(read(0x1000, 18, &rt, &zeroed()).unwrap(), c_reply);
    }

    /// 0x1100 words 16..25 from the same C dump: cell NTCs 1-4, unused
    /// sensors 5-8 at 2731 (0 °C), then ambient and MOSFET (0.1 K).
    #[test]
    fn cell_data_temps_match_c_firmware() {
        let mut rt: BmsRuntimeState = zeroed();
        rt.cell_voltages[0] = 3400;
        rt.cell_temperatures = [2981, 2984, 2980, 2983, 2731, 2731, 2731, 2731];
        rt.avg_ambient_temp = 3011;
        rt.avg_power_temp = 2977;
        let d = read(0x1100, 26, &rt, &zeroed()).unwrap();
        let words: Vec<u16> = d.chunks(2).map(|w| u16::from_be_bytes([w[0], w[1]])).collect();
        assert_eq!(words[0], 3400);
        assert_eq!(&words[16..], &[2981, 2984, 2980, 2983, 2731, 2731, 2731, 2731, 3011, 2977]);
    }

    #[test]
    fn config_words() {
        let mut cfg: BmsConfig = zeroed();
        cfg.cells_in_series = 8; // cfg+0x02 = register 1
        assert_eq!(read(0x1301, 1, &zeroed(), &cfg).unwrap(), [0, 8]);
        assert_eq!(read(0x1300, 0x6A, &zeroed(), &cfg).unwrap().len(), 0xD4);
    }

    /// Memory order is little endian, the wire big endian; signed values as
    /// two's complement.
    #[test]
    fn byte_order_and_sign() {
        let mut rt: BmsRuntimeState = zeroed();
        rt.pack_voltage = 0x1234;
        rt.pack_current = -100;
        assert_eq!(read(0x1000, 1, &rt, &zeroed()).unwrap(), [0x12, 0x34]);
        assert_eq!(read(0x1001, 1, &rt, &zeroed()).unwrap(), [0xFF, 0x9C]);
    }

    #[test]
    fn ranges() {
        let (rt, cfg) = (zeroed(), zeroed());
        assert_eq!(read(0x100F, 3, &rt, &cfg).map(|d| d.len()), Some(6)); // up to the last word
        assert_eq!(read(0x100F, 4, &rt, &cfg), None); // one past
        for addr in [0x1500, 0x2000, 0x2100, 0x2900] {
            assert_eq!(read(addr, 1, &rt, &cfg), None, "{addr:#x}: not a plain group");
        }
        for g in &GROUPS {
            let len = match g.source {
                Source::Runtime => core::mem::size_of::<BmsRuntimeState>(),
                Source::Config => core::mem::size_of::<BmsConfig>(),
            };
            assert!(g.offset + g.words * 2 <= len, "{:#x} inside its struct", g.addr);
        }
    }
}
