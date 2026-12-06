//! FC04 0x2000, 0x2100, FC01 0x2200 (the system snapshot) and FC04 0x2900
//! (the SOC state), as C V1.43l / V1.5D answer them.
//!
//! **Snapshot.** C builds it in RAM (0x20003D4F; V1.5D 0x2000436F) from the
//! runtime struct and the config, about once a second (0x0800C16C, called
//! from the main loop through 0x08013510 when the pack is not a parallel
//! slave). It is the pack summary C's parallel mode would aggregate over all
//! packs (0x0800BA70, not ported); a single pack reports itself. Rust builds
//! it on each read, so its values can be up to 1 s fresher than C's.
//!
//! | Bytes | Group | Content |
//! |---|---|---|
//! | 0x00-0x33 | FC04 0x2000, 26 words | pack voltage, current, capacities, counters, limits, SOC |
//! | 0x34-0x5F | FC04 0x2100, 22 words | highest / lowest cell, pack voltage, temperatures, SOC |
//! | 0x60-0x69 | FC01 0x2200, 0x50 coils | the status bytes runtime+0x60..0x69 |
//!
//! u32 fields are in memory order like the rest: on the wire the low word
//! comes first (C's big-endian word reader 0x08011EB8 sends each
//! little-endian halfword high byte first).
//!
//! **SOC state** (0x2900, C RAM 0x200000A8; V1.5D 0x200000A4): C's coulomb
//! counter, live. Rust has its own SOC estimator (`soc_system`); the words
//! here are what C's would hold with the same inputs.

use crate::comms::can::frames::extreme_indices;
use crate::config::offsets::rt;
use crate::config::types::{BmsConfig, BmsRuntimeState};
use crate::config::status_bits::{ambient, current, current_flow, soc_balance, temperature, voltage};
use core::sync::atomic::{AtomicU16, Ordering};

/// Snapshot size (bytes 0x00..0x69).
pub const SNAPSHOT_BYTES: usize = 0x6A;
/// FC04 0x2000: snapshot words 0..25.
pub const SYSTEM_WORDS: usize = 26;
/// FC04 0x2100: snapshot bytes from 0x34, 22 words.
pub const EXTREMES_OFFSET: usize = 0x34;
pub const EXTREMES_WORDS: usize = 22;
/// FC01 0x2200: snapshot bytes from 0x60, 0x50 coils.
pub const STATUS_OFFSET: usize = 0x60;
pub const STATUS_COILS: usize = 0x50;
/// FC04 0x2900: 10 words.
pub const SOC_WORDS: usize = 10;

/// The average cell voltage last seen at rest (mV), for 0x2900 word 4. C
/// filters it at rest (0x080151C8, a 40-sample average) and keeps it while
/// current flows; the BMS task updates this every tick at rest (no filter:
/// at rest the cells barely move). 0 until the first rest, as C.
pub static REST_CELL_MV: AtomicU16 = AtomicU16::new(0);

/// The BMS task's tick: keep the average cell voltage (runtime+0x10) while
/// no current flows (runtime+0x8D bits 0-1 clear).
pub fn track_rest_voltage(flow: u8, avg_cell_mv: u16) {
    if flow & current_flow::ANY == 0 {
        REST_CELL_MV.store(avg_cell_mv, Ordering::Relaxed);
    }
}

fn put16(b: &mut [u8], at: usize, v: u16) {
    b[at..at + 2].copy_from_slice(&v.to_le_bytes());
}

fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}

/// 0.1 K to 0.1 °C, as C (u16 wrapping).
fn dc(k10: u16) -> u16 {
    crate::measure::ntc::k10_to_dc_wrapping(k10) as u16
}

/// runtime+0x64..0x65 as the snapshot holds it (C 0x0800C2EA): a
/// discharge-side protection also sets "discharge current high", a
/// charge-side one "charge current high".
pub fn current_flags(rt: &BmsRuntimeState) -> u16 {
    let mut f = rt.current_flags;
    if f & current::DISCHARGE_PROTECTIONS != 0 {
        f |= current::DISCHARGE_HIGH;
    }
    if f & current::CHARGE_PROTECTIONS != 0 {
        f |= current::CHARGE_HIGH;
    }
    f
}

/// Any protection active (snapshot +0x1C, C 0x0800C312..0x0800C35A): the
/// masks of the fault evaluation (`protection::faults::evaluate_fault_flags`),
/// without its state and start-up conditions.
fn any_protection(rt: &BmsRuntimeState, cur: u16) -> bool {
    let both_temp = ambient::AMBIENT_OVER_TEMPERATURE | ambient::AMBIENT_UNDER_TEMPERATURE | ambient::MOSFET_OVER_TEMPERATURE;
    let discharge = rt.voltage_flags & (voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE) != 0
        || rt.temperature_flags & (temperature::DISCHARGE_OVER_TEMPERATURE | temperature::DISCHARGE_UNDER_TEMPERATURE) != 0
        || rt.ambient_flags & both_temp != 0
        || cur & current::DISCHARGE_PROTECTIONS != 0
        || rt.soc_balance_flags & soc_balance::SOC_LOW_PROTECTION != 0;
    let charge = rt.voltage_flags & (voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE) != 0
        || rt.temperature_flags & (temperature::CHARGE_OVER_TEMPERATURE | temperature::CHARGE_UNDER_TEMPERATURE) != 0
        || rt.ambient_flags & both_temp != 0
        || cur & current::CHARGE_PROTECTIONS != 0;
    discharge || charge
}

/// The snapshot (C 0x0800C16C), in memory order.
pub fn snapshot(rt: &BmsRuntimeState, cfg: &BmsConfig) -> [u8; SNAPSHOT_BYTES] {
    let mut s = [0u8; SNAPSHOT_BYTES];
    let cur = current_flags(rt);
    // FC04 0x2000.
    put32(&mut s, 0x00, rt.pack_voltage as u32); // 10 mV
    put32(&mut s, 0x04, (rt.pack_current / 10) as i32 as u32); // 10 mA -> 0.1 A, toward 0
    put32(&mut s, 0x08, rt.remaining_capacity_ah100 as u32);
    put32(&mut s, 0x0C, rt.full_capacity_ah100 as u32);
    put32(&mut s, 0x10, rt.total_discharge_10ah as u32); // the discharge counter
    put32(&mut s, 0x14, cfg.rated_capacity_ah100 as u32);
    put32(&mut s, 0x18, 1); // always 1 for a single pack; meaning unknown
    put32(&mut s, 0x1C, any_protection(rt, cur) as u32);
    put32(&mut s, 0x20, rt.discharge_current_limit as u16 as u32 * 10); // A -> 0.1 A (ldrh)
    put32(&mut s, 0x24, rt.charge_current_limit as u32 * 10);
    put16(&mut s, 0x28, ((rt.charge_voltage_limit_10mv as u32 + 5) / 10) as u16); // 0.1 V
    put16(&mut s, 0x2A, ((cfg.pack_low_alarm_10mv as u32 + 5) / 10) as u16); // DVL, 0.1 V
    put16(&mut s, 0x2C, 1); // packs online
    put16(&mut s, 0x2E, rt.cycles); // "Cycle"
    put16(&mut s, 0x30, rt.soc_permille as u16);
    put16(&mut s, 0x32, rt.soh_permille);
    // FC04 0x2100: the system extremes, all from this pack.
    let cells = rt.cell_voltages;
    let temps = rt.cell_temperatures;
    let n_cells = (cfg.cells_in_series as usize).min(cells.len());
    let n_temps = (cfg.temp_sensor_count as usize).min(temps.len());
    let (cmax, cmin) = extreme_indices(cells[..n_cells].iter().copied());
    let (tmax, tmin) = extreme_indices(temps[..n_temps].iter().copied());
    let power = dc(rt.avg_power_temp);
    let words: [u16; EXTREMES_WORDS] = [
        rt.max_cell_voltage,
        rt.min_cell_voltage,
        cmax,
        cmin,
        rt.pack_voltage, // highest pack voltage
        rt.pack_voltage, // lowest pack voltage
        0,               // pack of the highest pack voltage
        0,               // pack of the lowest
        dc(rt.max_temperature),
        dc(rt.min_temperature),
        dc(rt.avg_temperature),
        tmax,
        tmin,
        rt.soc_permille as u16, // highest SOC
        rt.soc_permille as u16, // lowest SOC
        rt.cycles,
        rt.soh_permille,
        power, // highest, lowest, average power (MOSFET) temperature
        power,
        power,
        0, // pack of the highest power temperature
        0, // pack of the lowest
    ];
    for (i, w) in words.iter().enumerate() {
        put16(&mut s, EXTREMES_OFFSET + 2 * i, *w);
    }
    // FC01 0x2200: runtime+0x60..0x69, the current flags as above.
    let rtb = crate::shared::bytes(rt);
    s[STATUS_OFFSET..STATUS_OFFSET + 10].copy_from_slice(&rtb[rt::STATE..rt::FAILURE + 1]);
    put16(&mut s, 0x64, cur);
    s
}

/// FC04 0x2900 (C 0x200000A8), in memory order: the charge per 100 ms tick
/// (10 mA: the filtered current while current flows, the standby drain
/// otherwise; `discharge_counter`), average cell temperature, lowest and
/// highest cell, the rest cell voltage, 0, the temperature, current and
/// combined factors (all 1.0 in V1.5D's tables: 1000, 10000, 1000), SOC.
///
/// The standby drain is V1.5D's -5 (0x0800F45A); V1.43l uses -3.
pub fn soc_state(rt: &BmsRuntimeState) -> [u8; 2 * SOC_WORDS] {
    let tick = if rt.current_flow & current_flow::ANY != 0 {
        rt.filtered_current_10ma
    } else {
        crate::soc::discharge_counter::REST_TICK as i16
    };
    let words: [u16; SOC_WORDS] = [
        tick as u16,
        rt.avg_temperature,
        rt.min_cell_voltage,
        rt.max_cell_voltage,
        REST_CELL_MV.load(Ordering::Relaxed),
        0,
        1000,
        10000,
        1000,
        rt.soc_permille as u16,
    ];
    let mut b = [0u8; 2 * SOC_WORDS];
    for (i, w) in words.iter().enumerate() {
        put16(&mut b, 2 * i, *w);
    }
    b
}

/// Memory-order bytes as Modbus words (each halfword big endian), as C's
/// reader 0x08011EB8.
pub fn words_be(mem: &[u8], out: &mut [u8]) -> usize {
    for (i, w) in mem.chunks_exact(2).enumerate() {
        out[2 * i] = w[1];
        out[2 * i + 1] = w[0];
    }
    mem.len() / 2 * 2
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shared::zeroed;

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    /// The C V1.43l emulator pack at rest, whose replies are below.
    fn c_pack() -> (BmsRuntimeState, BmsConfig) {
        let mut rt: BmsRuntimeState = zeroed();
        rt.pack_voltage = 5309;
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
        rt.cell_voltages = [
            3320, 3317, 3321, 3315, 3325, 3310, 3318, 3320, 3316, 3322, 3311, 3325, 3313, 3320,
            3315, 3323,
        ];
        rt.cell_temperatures = [2981, 2984, 2980, 2983, 2731, 2731, 2731, 2731];
        rt.avg_power_temp = 2977;
        rt.charge_voltage_limit_10mv = 5760;
        rt.pack_state = 0x10;
        rt.mosfet_flags = 0x30;
        let mut cfg = BmsConfig::c_factory_default();
        cfg.temp_sensor_count = 4;
        cfg.rated_capacity_ah100 = 20000;
        cfg.pack_low_alarm_10mv = 4640;
        (rt, cfg)
    }

    fn reply(mem: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8; mem.len()];
        let n = words_be(mem, &mut out);
        out.truncate(n);
        out
    }

    /// C V1.43l's replies in the emulator (2026-11-26).
    #[test]
    fn snapshot_matches_c_firmware() {
        let (rt, cfg) = c_pack();
        let s = snapshot(&rt, &cfg);
        assert_eq!(
            reply(&s[..2 * SYSTEM_WORDS]),
            hex("14bd0000000000001e00000028000000002a00004e20000000010000000000000000000000000000024001d00001000202ee03e8")
        );
        assert_eq!(
            reply(&s[EXTREMES_OFFSET..EXTREMES_OFFSET + 2 * EXTREMES_WORDS]),
            hex("0cfd0cee0004000514bd14bd0000000000fd00f900fb0001000202ee02ee000203e800f600f600f600000000")
        );
        assert_eq!(&s[STATUS_OFFSET..], &hex("10000000000000300000")[..]);
    }

    /// C at rest: fffd 0ba6 0cee 0cfd 0cf6 0000 03e8 2710 03e8 02ee; the
    /// standby drain is V1.5D's -5 here (C V1.43l: -3).
    #[test]
    fn soc_state_like_c() {
        let _l = crate::shared::test_statics(); // REST_CELL_MV, which a BMS pass sets
        let (rt, _) = c_pack();
        REST_CELL_MV.store(0, Ordering::Relaxed);
        track_rest_voltage(rt.current_flow, rt.avg_cell_voltage);
        assert_eq!(reply(&soc_state(&rt)), hex("fffb0ba60cee0cfd0cf6000003e8271003e802ee"));
        // Discharging at 50 A: the tick is the current, the rest voltage held.
        let mut rt2 = rt;
        rt2.current_flow = 0x01;
        rt2.filtered_current_10ma = -5000;
        rt2.avg_cell_voltage = 3290;
        track_rest_voltage(rt2.current_flow, rt2.avg_cell_voltage);
        let w = reply(&soc_state(&rt2));
        assert_eq!((&w[..2], &w[8..10]), (&[0xEC, 0x78][..], &[0x0C, 0xF6][..]));
    }

    /// Current in 0.1 A toward zero, limits in 0.1 A, and a protection
    /// raises its warning bit and the "any protection" word.
    #[test]
    fn current_limits_and_protections() {
        let (mut rt, cfg) = c_pack();
        rt.pack_current = -5005; // -50.05 A
        rt.charge_current_limit = 180;
        rt.discharge_current_limit = 180;
        rt.current_flags = current::SHORT_CIRCUIT_LOCK;
        let s = snapshot(&rt, &cfg);
        let u32_at = |at: usize| u32::from_le_bytes([s[at], s[at + 1], s[at + 2], s[at + 3]]);
        assert_eq!(u32_at(0x04) as i32, -500);
        assert_eq!((u32_at(0x20), u32_at(0x24)), (1800, 1800));
        assert_eq!(u32_at(0x1C), 1);
        let f = u16::from_le_bytes([s[0x64], s[0x65]]);
        assert_eq!(f, current::SHORT_CIRCUIT_LOCK | current::DISCHARGE_HIGH);
        rt.current_flags = 0;
        assert_eq!(snapshot(&rt, &cfg)[0x1C], 0);
    }
}
