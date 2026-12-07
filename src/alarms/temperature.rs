//! Temperature alarms and protections, C V1.43l.
//!
//! Alarm pass (0x08015F94): 0x0800F334 is a single `b.w 0x0800E6C0`, so the
//! only temperature alarm there is the ambient alarm 0x0800E6C0.
//!
//! Protection pass 0x0800F3F8 (called from 0x0801B71E):
//! - state (rt+0x60) & 0x12 (charging / standby): charge temperature
//!   0x0800DD2C + 0x0800DFBC; then, if rt+0x6F bit1 (charge current seen),
//!   0x62 &= 0x0F (drop the discharge temperature bits).
//! - state & 0x11 (discharging / standby): discharge temperature
//!   0x0800E524 + 0x0800E62C; then, if rt+0x6F bit0 (discharge current
//!   seen), 0x62 &= 0xF0 (drop the charge temperature bits).
//! - always: heating 0x0800DE34, 0x0800E170 (rt+0x6B bit0), ambient
//!   protection 0x0800E750, power temperature 0x0800EE68 (tail call).
//!
//! When the state bits of a block are clear, C does not touch that block's
//! bits at all: they keep their last value.
//!
//! All temperatures are u16 in 0.1 K and all comparisons are unsigned
//! (`ldrh` + `bhs`/`bls`), as in C. The "set" threshold of a low alarm is
//! the *higher* config offset (e.g. charge low alarm sets below cfg+0x68,
//! releases above cfg+0x66); factory defaults at 0x0801E5D4 confirm this,
//! and the `BmsConfig` names follow it (`charge_temp_low_alarm` at 0x68,
//! `charge_temp_low_alarm_release` at 0x66).
//!
//! Only the heating logic (0x0800DE34) has delays; it runs every 100 ms.

use super::*;
use crate::config::switches;
use crate::config::status_bits::{ambient, cooling, direction, mosfet, state, temperature, voltage};

/// Heating counter limit, `cmp r0, #0x31` (49) in 0x0800DE34.
const HEAT_COUNT_LIMIT: i8 = 0x31;
/// Heating hold-off loaded after discharging, 0x0800DF72 `movw r0, #0x464f`:
/// 17999 ticks of 100 ms, about 30 min.
const HEAT_HOLDOFF: u16 = 0x464F;
/// Standby heating: from the battery only while the lowest cell is above
/// this, and it stops below the second (0x0800DED4, 0x0800DF2A).
const HEAT_STANDBY_START_MV: u16 = 3200;
const HEAT_STANDBY_KEEP_MV: u16 = 3100;

/// No charging below 0 °C (0.1 K): the charge low temperature protection
/// sets below this whatever the config ([`charge_temp_prot`]).
pub const CHARGE_FLOOR_K10: u16 = crate::measure::ntc::ZERO_C_K10 as u16;
/// ...and releases only above this (2 °C, where DVCC's CCL starts again on
/// the default configs' charge low temperature alarm; above the NTCs' noise
/// on the 40-sample mean).
pub const CHARGE_FLOOR_RELEASE_K10: u16 = CHARGE_FLOOR_K10 + 20;

/// Persistent state of the C temperature code. C keeps it in the block at
/// RAM 0x200000DC, at +2, +3 and +6; +0 and +1 belong to the temperature
/// averaging (0x0800F338), +4 to the current protections (0x0800E328).
pub struct TemperatureState {
    /// 0x200000DE (u8): heating requested (min temperature hysteresis).
    heat_request: u8,
    /// 0x200000DF (i8): heating delay counter; counts up while charging or
    /// in standby, down while discharging.
    heat_count: i8,
    /// 0x200000E2 (u16): standby hold-off timer, loaded after discharging.
    heat_timer: u16,
}

/// High-side hysteresis used by every function here, on the status byte
/// `flags`: enabled: `v > set` sets `mask`, `v < rel` clears it, otherwise
/// keep; disabled: clear.
fn high(flags: &mut u8, mask: u8, enabled: bool, v: u16, set: u16, rel: u16) {
    super::hysteresis(flags, mask, enabled, v > set, v < rel);
}

/// Low-side hysteresis: enabled: `v < set` sets `mask`, `v > rel` clears
/// it, otherwise keep; disabled: clear.
fn low(flags: &mut u8, mask: u8, enabled: bool, v: u16, set: u16, rel: u16) {
    super::hysteresis(flags, mask, enabled, v < set, v > rel);
}

impl TemperatureState {
    pub const fn new() -> Self {
        Self { heat_request: 0, heat_count: 0, heat_timer: 0 }
    }

    /// Alarm part, called from the C alarm pass 0x08015F94 (via 0x0800F334).
    pub fn alarms(&mut self, r: &mut Regs) {
        ambient_alarm(r);
    }

    /// Protection part, C 0x0800F3F8 (called from 0x0801B718).
    pub fn protections(&mut self, r: &mut Regs) {
        // 0x0800F3FC: charging or standby
        if r.rt.pack_state & (state::CHARGING | state::IDLE) != 0 {
            charge_temp_alarm(r);
            charge_temp_prot(r);
            // 0x0800F40E: charge current seen -> drop discharge temp bits
            if r.rt.direction_flags & direction::CHARGE != 0 {
                let v = r.rt.temperature_flags & temperature::CHARGE_SIDE;
                r.rt.temperature_flags = v;
            }
        }
        // 0x0800F424: discharging or standby
        if r.rt.pack_state & (state::DISCHARGING | state::IDLE) != 0 {
            discharge_temp_alarm(r);
            discharge_temp_prot(r);
            // 0x0800F436: discharge current seen -> drop charge temp bits
            if r.rt.direction_flags & direction::DISCHARGE != 0 {
                let v = r.rt.temperature_flags & temperature::DISCHARGE_SIDE;
                r.rt.temperature_flags = v;
            }
        }
        // 0x0800F44C..0x0800F45C
        self.heating(r);
        flag_6b(r);
        ambient_prot(r);
        power_temp(r);
    }

    /// C 0x0800DE34: "cell low temperature heating", rt+0x63 bit6, which
    /// switches the heater MOSFET (`outputs::mosfet_drive`).
    ///
    /// With cfg+0xD6 bit6 and no failure, the lowest cell temperature below
    /// cfg+0x98 requests heating and above cfg+0x96 releases it. While
    /// requested, by pack state:
    /// - charging: heating on after about 50 passes (5 s), and it stays on;
    /// - standby: from the battery, so only with the lowest cell above
    ///   3.2 V, the discharge MOSFET not forced off and the heater not on
    ///   yet; after the hold-off and about 50 passes it switches on, and it holds
    ///   until the lowest cell drops below 3.1 V;
    /// - discharging: off after about 50 passes, then a 30 min hold-off before
    ///   standby heating may start again;
    /// - off (0x20): off.
    fn heating(&mut self, r: &mut Regs) {
        // 0x0800DE40: enabled by cfg+0xD6 bit6 and no failure (rt+0x69 == 0)
        if r.cfg.ambient_temp_switches & switches::ambient_temp::HEATING != 0 && r.rt.failure_flags == 0 {
            // 0x0800DE98: min temp < cfg+0x98 requests, > cfg+0x96 releases
            let t = r.rt.min_temperature;
            if t < r.cfg.temp_regulate_on {
                self.heat_request = 1;
            } else if t > r.cfg.temp_regulate_off {
                self.heat_request = 0;
            }
        } else {
            // 0x0800DE54
            self.heat_request = 0;
        }

        // 0x0800DE62 -> 0x0800DF9C: no request: reset and clear bit6
        if self.heat_request == 0 {
            self.stop_heating(r);
            return;
        }

        let pack_state = r.rt.pack_state;
        let cnt = self.heat_count;
        if pack_state & state::CHARGING != 0 {
            // 0x0800DE8A: charging
            if cnt < 0 {
                self.heat_count = 0;
            } else if cnt < HEAT_COUNT_LIMIT {
                self.heat_count = cnt + 1;
            } else {
                // 0x0800DEC6: counter stays at the limit
                self.heat_timer = 0;
                r.rt.ambient_flags.set_bits(ambient::HEATING, true);
            }
        } else if pack_state & state::IDLE != 0 {
            // 0x0800DED4: standby
            let mosfet = r.rt.mosfet_flags;
            let min_mv = r.rt.min_cell_voltage;
            if mosfet & (mosfet::HEATER_FET | mosfet::DISCHARGE_FORCED_OFF) == 0 && min_mv > HEAT_STANDBY_START_MV {
                // 0x0800DEEE: wait out the hold-off timer first
                if self.heat_timer != 0 {
                    self.heat_timer -= 1;
                } else if cnt < 0 {
                    self.heat_count = 0;
                } else if cnt < HEAT_COUNT_LIMIT {
                    self.heat_count = cnt + 1;
                } else {
                    // 0x0800DF1C: unlike charging, the counter restarts
                    self.heat_count = 0;
                    r.rt.ambient_flags.set_bits(ambient::HEATING, true);
                }
            } else if min_mv >= HEAT_STANDBY_KEEP_MV && mosfet & mosfet::DISCHARGE_FORCED_OFF == 0 {
                // 0x0800DF2A: 3100 <= min V <= 3200 mV, or the heater FET
                // (0x67 bit3) already on: keep everything. Once heating runs
                // in standby, this is the path every tick: the request holds
                // until min V < 3100, 0x67 bit5, or the temperature releases.
            } else {
                // 0x0800DF38
                self.stop_heating(r);
            }
        } else if pack_state & state::DISCHARGING != 0 {
            // 0x0800DF4C: discharging
            if cnt > 0 {
                self.heat_count = 0;
            } else if cnt > -HEAT_COUNT_LIMIT {
                self.heat_count = cnt - 1;
            } else {
                // 0x0800DF72: counter stays at -49
                self.heat_timer = HEAT_HOLDOFF;
                r.rt.ambient_flags.set_bits(ambient::HEATING, false);
            }
        } else if pack_state & state::SHUTDOWN != 0 {
            // 0x0800DF84: off
            self.stop_heating(r);
        }
        // else 0x0800DF7E: nothing
    }

    /// Heating off, its count and hold-off reset.
    fn stop_heating(&mut self, r: &mut Regs) {
        self.heat_count = 0;
        self.heat_timer = 0;
        r.rt.ambient_flags.set_bits(ambient::HEATING, false);
    }
}

/// C 0x0800E6C0 (alarm pass): ambient low alarm 0x63 bit2 (cfg+0xD6 bit2,
/// set < cfg+0x88, release > cfg+0x86) and high alarm 0x63 bit0 (cfg+0xD6
/// bit0, set > cfg+0x80, release < cfg+0x7E), from rt+0x54.
fn ambient_alarm(r: &mut Regs) {
    let enabled = r.cfg.ambient_temp_switches;
    let t = r.rt.avg_ambient_temp;
    // 0x0800E6D4
    low(&mut r.rt.ambient_flags, ambient::AMBIENT_LOW, enabled & switches::ambient_temp::AMBIENT_LOW != 0, t, r.cfg.ambient_temp_low_alarm, r.cfg.ambient_temp_low_alarm_release);
    // 0x0800E702
    high(&mut r.rt.ambient_flags, ambient::AMBIENT_HIGH, enabled & switches::ambient_temp::AMBIENT_HIGH != 0, t, r.cfg.ambient_temp_high_alarm, r.cfg.ambient_temp_high_alarm_release);
}

/// C 0x0800E750: ambient low protection 0x63 bit3 (cfg+0xD6 bit3, set <
/// cfg+0x8C, release > cfg+0x8A) and high protection 0x63 bit1 (cfg+0xD6
/// bit1, set > cfg+0x84, release < cfg+0x82), from rt+0x54.
fn ambient_prot(r: &mut Regs) {
    let enabled = r.cfg.ambient_temp_switches;
    let t = r.rt.avg_ambient_temp;
    // 0x0800E764
    low(&mut r.rt.ambient_flags, ambient::AMBIENT_UNDER_TEMPERATURE, enabled & switches::ambient_temp::AMBIENT_UNDER_TEMPERATURE != 0, t, r.cfg.ambient_ut_protection, r.cfg.ambient_ut_protection_release);
    // 0x0800E792
    high(&mut r.rt.ambient_flags, ambient::AMBIENT_OVER_TEMPERATURE, enabled & switches::ambient_temp::AMBIENT_OVER_TEMPERATURE != 0, t, r.cfg.ambient_ot_protection, r.cfg.ambient_ot_protection_release);
}

/// C 0x0800EE68: power temperature alarm 0x63 bit4 (cfg+0xD6 bit4, set >
/// cfg+0x90, release < cfg+0x8E) and protection 0x63 bit5 (cfg+0xD6 bit5,
/// set > cfg+0x94, release < cfg+0x92), from rt+0x56.
fn power_temp(r: &mut Regs) {
    let enabled = r.cfg.ambient_temp_switches;
    let t = r.rt.avg_power_temp;
    // 0x0800EE7C
    high(&mut r.rt.ambient_flags, ambient::MOSFET_HIGH, enabled & switches::ambient_temp::MOSFET_HIGH != 0, t, r.cfg.mosfet_temp_high_alarm, r.cfg.mosfet_temp_high_alarm_release);
    // 0x0800EEAA
    high(&mut r.rt.ambient_flags, ambient::MOSFET_OVER_TEMPERATURE, enabled & switches::ambient_temp::MOSFET_OVER_TEMPERATURE != 0, t, r.cfg.mosfet_ot_protection, r.cfg.mosfet_ot_protection_release);
}

/// Per-sensor bitmaps written to rt+0x5C (low) / rt+0x5D (high), the loop
/// shared by 0x0800DDBA and 0x0800E5B2. `low_bit` / `high_bit` are the 0x62
/// summary bits that gate each map. The masks start at 0 on every call.
fn sensor_maps(r: &mut Regs, low_bit: u8, high_bit: u8, low_set: u16, low_rel: u16, high_set: u16, high_rel: u16) {
    let mut lo: u8 = 0;
    let mut hi: u8 = 0;
    // C loops `i < cfg+0x00` with a u8 index; for i >= 8 the bit `1 << i`
    // truncates to 0 and nothing changes, so 8 is an exact bound for counts
    // up to 255 (C would loop forever for counts >= 256: IMPROVEMENTS.md 20).
    let n = core::cmp::min(r.cfg.temp_sensor_count, 8) as usize;
    for i in 0..n {
        let flags = r.rt.temperature_flags; // re-read every iteration, as C
        let bit = 1u8 << i;
        if flags & (low_bit | high_bit) == 0 {
            continue;
        }
        let t = r.rt.cell_temperatures[i];
        if t < low_set {
            if flags & low_bit != 0 {
                lo |= bit;
            }
        } else if t > high_set && flags & high_bit != 0 {
            hi |= bit;
        }
        if lo & bit != 0 {
            if t > low_rel {
                lo &= !bit;
            }
        } else if hi & bit != 0 && t < high_rel {
            hi &= !bit;
        }
    }
    // 0x0800DE1E / 0x0800E616
    r.rt.low_temp_sensors = lo;
    r.rt.high_temp_sensors = hi;
}

/// C 0x0800DD2C: charge low temp alarm 0x62 bit2 (cfg+0xD5 bit2, min temp
/// < cfg+0x68 sets, > cfg+0x66 releases), charge high temp alarm 0x62 bit0
/// (cfg+0xD5 bit0, max temp > cfg+0x60 sets, < cfg+0x5E releases), then the
/// per-sensor maps.
fn charge_temp_alarm(r: &mut Regs) {
    let enabled = r.cfg.cell_temp_switches;
    let (lset, lrel, hset, hrel) = (r.cfg.charge_temp_low_alarm, r.cfg.charge_temp_low_alarm_release, r.cfg.charge_temp_high_alarm, r.cfg.charge_temp_high_alarm_release);
    // 0x0800DD4C
    let t = r.rt.min_temperature;
    low(&mut r.rt.temperature_flags, temperature::CHARGE_LOW, enabled & switches::cell_temp::CHARGE_LOW != 0, t, lset, lrel);
    // 0x0800DD78
    let t = r.rt.max_temperature;
    high(&mut r.rt.temperature_flags, temperature::CHARGE_HIGH, enabled & switches::cell_temp::CHARGE_HIGH != 0, t, hset, hrel);
    // 0x0800DDBA
    sensor_maps(r, temperature::CHARGE_LOW, temperature::CHARGE_HIGH, lset, lrel, hset, hrel);
}

/// C 0x0800DFBC: charge low temp protection 0x62 bit3 (cfg+0xD5 bit3, <
/// cfg+0x6C sets, > cfg+0x6A releases), charge high temp protection 0x62
/// bit1 (cfg+0xD5 bit1, > cfg+0x64 sets, < cfg+0x62 releases).
///
/// Deliberate difference (IMPROVEMENTS.md 50): the charge low temperature
/// protection sets below [`CHARGE_FLOOR_K10`] (0 °C) whatever cfg+0x6C and
/// the switch say, and then releases only above [`CHARGE_FLOOR_RELEASE_K10`]
/// (2 °C) or cfg+0x6A, whichever is higher. Both Seplos configs set -10 °C:
/// an inverter that ignores the CCL charged the cells below 0 °C, where
/// LFP plates lithium.
fn charge_temp_prot(r: &mut Regs) {
    let enabled = r.cfg.cell_temp_switches;
    // 0x0800DFCC
    let t = r.rt.min_temperature;
    let (set, rel) = if enabled & switches::cell_temp::CHARGE_UNDER_TEMPERATURE != 0 {
        (r.cfg.charge_ut_protection.max(CHARGE_FLOOR_K10), r.cfg.charge_ut_protection_release.max(CHARGE_FLOOR_RELEASE_K10))
    } else {
        (CHARGE_FLOOR_K10, CHARGE_FLOOR_RELEASE_K10)
    };
    low(&mut r.rt.temperature_flags, temperature::CHARGE_UNDER_TEMPERATURE, true, t, set, rel);
    // 0x0800DFFE
    let t = r.rt.max_temperature;
    high(&mut r.rt.temperature_flags, temperature::CHARGE_OVER_TEMPERATURE, enabled & switches::cell_temp::CHARGE_OVER_TEMPERATURE != 0, t, r.cfg.charge_ot_protection, r.cfg.charge_ot_protection_release);
}

/// C 0x0800E524: discharge low temp alarm 0x62 bit6 (cfg+0xD5 bit6, <
/// cfg+0x78 sets, > cfg+0x76 releases), discharge high temp alarm 0x62 bit4
/// (cfg+0xD5 bit4, > cfg+0x70 sets, < cfg+0x6E releases), then the
/// per-sensor maps (overwriting the charge maps when both run).
fn discharge_temp_alarm(r: &mut Regs) {
    let enabled = r.cfg.cell_temp_switches;
    let (lset, lrel, hset, hrel) = (r.cfg.discharge_temp_low_alarm, r.cfg.discharge_temp_low_alarm_release, r.cfg.discharge_temp_high_alarm, r.cfg.discharge_temp_high_alarm_release);
    // 0x0800E544
    let t = r.rt.min_temperature;
    low(&mut r.rt.temperature_flags, temperature::DISCHARGE_LOW, enabled & switches::cell_temp::DISCHARGE_LOW != 0, t, lset, lrel);
    // 0x0800E570
    let t = r.rt.max_temperature;
    high(&mut r.rt.temperature_flags, temperature::DISCHARGE_HIGH, enabled & switches::cell_temp::DISCHARGE_HIGH != 0, t, hset, hrel);
    // 0x0800E5B2
    sensor_maps(r, temperature::DISCHARGE_LOW, temperature::DISCHARGE_HIGH, lset, lrel, hset, hrel);
}

/// C 0x0800E62C: discharge low temp protection 0x62 bit7 (cfg+0xD5 bit7, <
/// cfg+0x7C sets, > cfg+0x7A releases), discharge high temp protection 0x62
/// bit5 (cfg+0xD5 bit5, > cfg+0x74 sets, < cfg+0x72 releases).
fn discharge_temp_prot(r: &mut Regs) {
    let enabled = r.cfg.cell_temp_switches;
    // 0x0800E63C
    let t = r.rt.min_temperature;
    low(&mut r.rt.temperature_flags, temperature::DISCHARGE_UNDER_TEMPERATURE, enabled & switches::cell_temp::DISCHARGE_UNDER_TEMPERATURE != 0, t, r.cfg.discharge_ut_protection, r.cfg.discharge_ut_protection_release);
    // 0x0800E66E
    let t = r.rt.max_temperature;
    high(&mut r.rt.temperature_flags, temperature::DISCHARGE_OVER_TEMPERATURE, enabled & switches::cell_temp::DISCHARGE_OVER_TEMPERATURE != 0, t, r.cfg.discharge_ot_protection, r.cfg.discharge_ot_protection_release);
}

/// C 0x0800E170: rt+0x6B bit0, one of the heater requests (0x0800EA58 turns
/// the heater FET, rt+0x67 bit3, on for it; `mosfet_drive`).
/// Enabled by cfg+0xD7 bit1 with no failure (rt+0x69 == 0); cleared while
/// rt+0x61 has a cell/pack low-voltage bit (0xCC). Max temp > cfg+0x98
/// sets, < cfg+0x96 clears. Note: these are the heating thresholds of
/// 0x0800DE34 applied to the *max* temperature in the opposite sense; that
/// is what C does (cfg+0xD7 bit1 is off in the factory defaults).
fn flag_6b(r: &mut Regs) {
    // 0x0800E180
    if r.cfg.extra_switches & switches::extra::HEAT_DISSIPATION == 0 || r.rt.failure_flags != 0 {
        r.rt.cooling_flags.set_bits(cooling::ON, false);
        return;
    }
    // 0x0800E198
    let low_voltage = voltage::CELL_LOW | voltage::CELL_UNDER_VOLTAGE | voltage::PACK_LOW | voltage::PACK_UNDER_VOLTAGE;
    if r.rt.voltage_flags & low_voltage != 0 {
        r.rt.cooling_flags.set_bits(cooling::ON, false);
        return;
    }
    // 0x0800E1AA
    let t = r.rt.max_temperature;
    high(&mut r.rt.cooling_flags, cooling::ON, true, t, r.cfg.temp_regulate_on, r.cfg.temp_regulate_off);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::status_bits::failure;
    use crate::alarms::test_util::structs;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    /// 0.1 K from °C.
    fn k(c: i32) -> u16 {
        (2731 + c * 10) as u16
    }

    /// Factory default thresholds (flash 0x0801E5D4 + 0x5E..0x98), 4
    /// sensors, all enables on.
    fn cfg() -> BmsConfig {
        let (_, mut c) = structs();
        c.temp_sensor_count = 4;
        c.charge_temp_high_alarm_release = k(47);
        c.charge_temp_high_alarm = k(50);
        c.charge_ot_protection_release = k(50);
        c.charge_ot_protection = k(55);
        c.charge_temp_low_alarm_release = k(5);
        c.charge_temp_low_alarm = k(2);
        c.charge_ut_protection_release = k(0);
        c.charge_ut_protection = k(-10);
        c.discharge_temp_high_alarm_release = k(50);
        c.discharge_temp_high_alarm = k(55);
        c.discharge_ot_protection_release = k(55);
        c.discharge_ot_protection = k(60);
        c.discharge_temp_low_alarm_release = k(3);
        c.discharge_temp_low_alarm = k(-10);
        c.discharge_ut_protection_release = k(0);
        c.discharge_ut_protection = k(-15);
        c.ambient_temp_high_alarm_release = k(47);
        c.ambient_temp_high_alarm = k(50);
        c.ambient_ot_protection_release = k(55);
        c.ambient_ot_protection = k(60);
        c.ambient_temp_low_alarm_release = k(3);
        c.ambient_temp_low_alarm = k(0);
        c.ambient_ut_protection_release = k(0);
        c.ambient_ut_protection = k(-10);
        c.mosfet_temp_high_alarm_release = k(85);
        c.mosfet_temp_high_alarm = k(90);
        c.mosfet_ot_protection_release = k(85);
        c.mosfet_ot_protection = k(110);
        c.temp_regulate_off = k(10);
        c.temp_regulate_on = k(0);
        c.cell_temp_switches = 0xFF;
        c.ambient_temp_switches = 0xFF;
        c.extra_switches = 0xFF;
        c
    }

    /// Runtime with all temperatures at `c` °C, min cell 3300 mV.
    fn rt(c: i32, state: u8) -> BmsRuntimeState {
        let (mut r, _) = structs();
        r.max_temperature = k(c);
        r.min_temperature = k(c);
        for i in 0..4 {
            r.cell_temperatures[i] = k(c);
        }
        r.avg_ambient_temp = k(c);
        r.avg_power_temp = k(c);
        r.min_cell_voltage = 3300;
        r.pack_state = state;
        r
    }

    fn set_temps(r: &mut BmsRuntimeState, min: i32, max: i32) {
        r.min_temperature = k(min);
        r.max_temperature = k(max);
    }

    fn prot(s: &mut TemperatureState, rt: &mut BmsRuntimeState, c: &BmsConfig) {
        s.protections(&mut Regs { rt, cfg: c });
    }

    fn alarm(s: &mut TemperatureState, rt: &mut BmsRuntimeState, c: &BmsConfig) {
        s.alarms(&mut Regs { rt, cfg: c });
    }

    #[test]
    fn charge_high_set_hysteresis_clear() {
        let c = cfg();
        let mut s = TemperatureState::new();
        let mut r = rt(25, 0x02);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, 0);
        set_temps(&mut r, 25, 56); // > 50 alarm, > 55 prot
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::CHARGE_HIGH | temperature::CHARGE_OVER_TEMPERATURE), temperature::CHARGE_HIGH | temperature::CHARGE_OVER_TEMPERATURE);
        set_temps(&mut r, 25, 50); // == thresholds: hold (strict compare)
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::CHARGE_HIGH | temperature::CHARGE_OVER_TEMPERATURE), temperature::CHARGE_HIGH | temperature::CHARGE_OVER_TEMPERATURE);
        set_temps(&mut r, 25, 49); // < 50 prot release, alarm still held (rel 47)
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::CHARGE_HIGH | temperature::CHARGE_OVER_TEMPERATURE), temperature::CHARGE_HIGH);
        set_temps(&mut r, 25, 46);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::CHARGE_HIGH | temperature::CHARGE_OVER_TEMPERATURE), 0x00);
    }

    #[test]
    fn charge_low_set_hysteresis_clear() {
        let c = cfg();
        let mut s = TemperatureState::new();
        let mut r = rt(-11, 0x02); // < 2 alarm, < -10 prot
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::CHARGE_LOW | temperature::CHARGE_UNDER_TEMPERATURE), temperature::CHARGE_LOW | temperature::CHARGE_UNDER_TEMPERATURE);
        set_temps(&mut r, 1, 1); // prot release > 0 in C; here > 2 °C (the floor's)
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::CHARGE_LOW | temperature::CHARGE_UNDER_TEMPERATURE), temperature::CHARGE_LOW | temperature::CHARGE_UNDER_TEMPERATURE);
        set_temps(&mut r, 3, 3); // released, alarm held (rel > 5)
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::CHARGE_LOW | temperature::CHARGE_UNDER_TEMPERATURE), temperature::CHARGE_LOW);
        set_temps(&mut r, 5, 5); // == release: hold
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::CHARGE_LOW | temperature::CHARGE_UNDER_TEMPERATURE), temperature::CHARGE_LOW);
        set_temps(&mut r, 6, 6);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::CHARGE_LOW | temperature::CHARGE_UNDER_TEMPERATURE), 0x00);
    }

    /// Not in C (IMPROVEMENTS.md 50): no charging below 0 °C whatever the
    /// config: the charge low temperature protection sets below 0 °C with a
    /// -10 °C config (both Seplos configs) or the switch off, and releases
    /// above 2 °C (or the config's release, if higher).
    #[test]
    fn charge_low_protection_floor_at_0_c() {
        for switch in [true, false] {
            let mut c = cfg(); // protection -10 °C, release 0 °C
            if !switch {
                c.cell_temp_switches &= !switches::cell_temp::CHARGE_UNDER_TEMPERATURE;
            }
            let mut s = TemperatureState::new();
            let mut r = rt(0, 0x02);
            prot(&mut s, &mut r, &c);
            assert_eq!(r.temperature_flags & temperature::CHARGE_UNDER_TEMPERATURE, 0, "0.0 °C: not below");
            r.min_temperature = CHARGE_FLOOR_K10 - 1;
            prot(&mut s, &mut r, &c);
            assert_ne!(r.temperature_flags & temperature::CHARGE_UNDER_TEMPERATURE, 0, "-0.1 °C");
            r.min_temperature = CHARGE_FLOOR_RELEASE_K10;
            prot(&mut s, &mut r, &c);
            assert_ne!(r.temperature_flags & temperature::CHARGE_UNDER_TEMPERATURE, 0, "2.0 °C: held");
            r.min_temperature = CHARGE_FLOOR_RELEASE_K10 + 1;
            prot(&mut s, &mut r, &c);
            assert_eq!(r.temperature_flags & temperature::CHARGE_UNDER_TEMPERATURE, 0, "2.1 °C: released");
        }
        // A config above the floor keeps its own thresholds.
        let mut c = cfg();
        c.charge_ut_protection = k(3);
        c.charge_ut_protection_release = k(8);
        let mut s = TemperatureState::new();
        let mut r = rt(2, 0x02);
        prot(&mut s, &mut r, &c);
        assert_ne!(r.temperature_flags & temperature::CHARGE_UNDER_TEMPERATURE, 0);
        set_temps(&mut r, 8, 8);
        prot(&mut s, &mut r, &c);
        assert_ne!(r.temperature_flags & temperature::CHARGE_UNDER_TEMPERATURE, 0);
        set_temps(&mut r, 9, 9);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & temperature::CHARGE_UNDER_TEMPERATURE, 0);
    }

    #[test]
    fn discharge_bits_and_state_gating() {
        let c = cfg();
        let mut s = TemperatureState::new();
        // charging only: discharge thresholds not evaluated
        let mut r = rt(61, 0x02);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, temperature::CHARGE_HIGH | temperature::CHARGE_OVER_TEMPERATURE);
        // discharging only: discharge bits set, charge bits keep old value
        r.pack_state = 0x01;
        set_temps(&mut r, 25, 61);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, 0x33);
        set_temps(&mut r, 25, 25);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, 0x03, "discharge cleared, charge latched");
        // low side
        set_temps(&mut r, -16, 25);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::DISCHARGE_LOW | temperature::DISCHARGE_UNDER_TEMPERATURE), temperature::DISCHARGE_LOW | temperature::DISCHARGE_UNDER_TEMPERATURE);
        set_temps(&mut r, 1, 25); // > 0 prot release, alarm needs > 3
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::DISCHARGE_LOW | temperature::DISCHARGE_UNDER_TEMPERATURE), temperature::DISCHARGE_LOW);
        // state 0x20 (off): nothing evaluated
        r.pack_state = 0x20;
        set_temps(&mut r, 25, 25);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, temperature::CHARGE_HIGH | temperature::CHARGE_OVER_TEMPERATURE | temperature::DISCHARGE_LOW);
        // standby 0x10 evaluates both
        r.pack_state = 0x10;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, 0x00);
    }

    #[test]
    fn current_direction_masks() {
        let c = cfg();
        let mut s = TemperatureState::new();
        // standby, everything hot; charge current seen (0x6F bit1): discharge
        // bits are dropped after the charge block, then re-set by the
        // discharge block (standby runs both).
        let mut r = rt(61, 0x10);
        r.direction_flags = direction::CHARGE;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, 0x33);
        // charging + charge current: discharge bits dropped
        r.pack_state = 0x02;
        r.temperature_flags = temperature::DISCHARGE_HIGH | temperature::DISCHARGE_OVER_TEMPERATURE;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, temperature::CHARGE_HIGH | temperature::CHARGE_OVER_TEMPERATURE);
        // discharging + discharge current (bit0): charge bits dropped
        r.pack_state = 0x01;
        r.direction_flags = direction::DISCHARGE;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, temperature::DISCHARGE_HIGH | temperature::DISCHARGE_OVER_TEMPERATURE);
        // charge current seen while discharging: no mask in the discharge block
        r.direction_flags = direction::CHARGE;
        r.temperature_flags = temperature::CHARGE_HIGH | temperature::CHARGE_OVER_TEMPERATURE;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, 0x33);
    }

    #[test]
    fn enable_switches_d5() {
        let mut c = cfg();
        let mut s = TemperatureState::new();
        let mut r = rt(61, 0x10);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, 0x33);
        // each D5 bit controls exactly the matching 0x62 bit; disabled clears
        c.cell_temp_switches = 0xFF & !0x01 & !0x20;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, temperature::CHARGE_OVER_TEMPERATURE | temperature::DISCHARGE_HIGH);
        c.cell_temp_switches = 0;
        set_temps(&mut r, -20, -20);
        prot(&mut s, &mut r, &c);
        // Not in C: the 0 °C floor of the charge low temperature protection
        // has no switch.
        assert_eq!(r.temperature_flags, temperature::CHARGE_UNDER_TEMPERATURE);
        c.cell_temp_switches = switches::cell_temp::CHARGE_LOW | 0x80;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags, temperature::CHARGE_LOW | temperature::CHARGE_UNDER_TEMPERATURE | temperature::DISCHARGE_UNDER_TEMPERATURE);
    }

    #[test]
    fn sensor_maps_5c_5d() {
        let c = cfg();
        let mut s = TemperatureState::new();
        let mut r = rt(25, 0x02);
        r.cell_temperatures[0] = k(-5); // sensor 0 cold
        r.cell_temperatures[2] = k(52); // sensor 2 hot
        set_temps(&mut r, -5, 52);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & (temperature::CHARGE_HIGH | temperature::CHARGE_LOW), temperature::CHARGE_HIGH | temperature::CHARGE_LOW);
        assert_eq!(r.low_temp_sensors, 0x01);
        assert_eq!(r.high_temp_sensors, 0x04);
        // sensor in hysteresis band is not flagged (maps restart at 0)
        r.cell_temperatures[2] = k(48);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.temperature_flags & temperature::CHARGE_HIGH, 0x01, "summary bit held (max 52)");
        assert_eq!(r.high_temp_sensors, 0x00);
        // sensor count limits the loop
        let mut c2 = c;
        c2.temp_sensor_count = 0;
        prot(&mut s, &mut r, &c2);
        assert_eq!((r.low_temp_sensors, r.high_temp_sensors), (0, 0));
        // summary bit off -> sensor not mapped
        let mut c3 = c;
        c3.cell_temp_switches &= !0x04;
        prot(&mut s, &mut r, &c3);
        assert_eq!(r.low_temp_sensors, 0);
    }

    #[test]
    fn ambient_alarm_and_prot() {
        let mut c = cfg();
        let mut s = TemperatureState::new();
        let mut r = rt(25, 0x20);
        r.avg_ambient_temp = k(61);
        alarm(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags, 0x01, "alarm pass sets only the alarm bit");
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags, ambient::AMBIENT_HIGH | ambient::AMBIENT_OVER_TEMPERATURE);
        r.avg_ambient_temp = k(54); // < 55 prot release, alarm rel 47
        alarm(&mut s, &mut r, &c);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags, ambient::AMBIENT_HIGH);
        r.avg_ambient_temp = k(46);
        alarm(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags, 0x00);
        // low side: alarm < 0, prot < -10; release > 3 / > 0
        r.avg_ambient_temp = k(-11);
        alarm(&mut s, &mut r, &c);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags, ambient::AMBIENT_LOW | ambient::AMBIENT_UNDER_TEMPERATURE);
        r.avg_ambient_temp = k(1);
        alarm(&mut s, &mut r, &c);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags, ambient::AMBIENT_LOW);
        // disabled clears
        c.ambient_temp_switches &= !switches::ambient_temp::AMBIENT_LOW;
        alarm(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags, 0x00);
    }

    #[test]
    fn power_temp_bits() {
        let mut c = cfg();
        let mut s = TemperatureState::new();
        let mut r = rt(25, 0x20);
        r.avg_power_temp = k(111);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags & (ambient::MOSFET_HIGH | ambient::MOSFET_OVER_TEMPERATURE), ambient::MOSFET_HIGH | ambient::MOSFET_OVER_TEMPERATURE);
        r.avg_power_temp = k(86); // prot rel < 85 not yet, alarm rel < 85
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags & (ambient::MOSFET_HIGH | ambient::MOSFET_OVER_TEMPERATURE), ambient::MOSFET_HIGH | ambient::MOSFET_OVER_TEMPERATURE);
        r.avg_power_temp = k(84);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags & (ambient::MOSFET_HIGH | ambient::MOSFET_OVER_TEMPERATURE), 0x00);
        r.avg_power_temp = k(95);
        c.ambient_temp_switches &= !switches::ambient_temp::MOSFET_HIGH;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags & (ambient::MOSFET_HIGH | ambient::MOSFET_OVER_TEMPERATURE), 0x00);
        // the ambient temperature (0x54) does not drive these bits
        r.avg_power_temp = k(25);
        r.avg_ambient_temp = k(120);
        c.ambient_temp_switches = switches::ambient_temp::MOSFET_HIGH | switches::ambient_temp::MOSFET_OVER_TEMPERATURE;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags & (ambient::MOSFET_HIGH | ambient::MOSFET_OVER_TEMPERATURE), 0x00);
    }

    fn heat_cfg() -> BmsConfig {
        let mut c = cfg();
        c.ambient_temp_switches = switches::ambient_temp::HEATING; // heating only
        c
    }

    #[test]
    fn heating_charging_delay() {
        let c = heat_cfg();
        let mut s = TemperatureState::new();
        let mut r = rt(-5, 0x02); // below 0 °C start
        for _ in 0..49 {
            prot(&mut s, &mut r, &c);
            assert_eq!(r.ambient_flags & ambient::HEATING, 0);
        }
        assert_eq!(s.heat_count, 49);
        prot(&mut s, &mut r, &c); // tick 50
        assert_eq!(r.ambient_flags & ambient::HEATING, ambient::HEATING);
        assert_eq!(s.heat_count, 49, "charging keeps the counter");
        // hysteresis: 5 °C keeps the request, > 10 °C drops it at once
        set_temps(&mut r, 5, 5);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags & ambient::HEATING, ambient::HEATING);
        set_temps(&mut r, 11, 11);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags & ambient::HEATING, 0);
        assert_eq!((s.heat_count, s.heat_timer), (0, 0));
    }

    #[test]
    fn heating_enable_and_failure() {
        let mut c = heat_cfg();
        let mut s = TemperatureState::new();
        let mut r = rt(-5, 0x02);
        for _ in 0..50 {
            prot(&mut s, &mut r, &c);
        }
        assert_eq!(r.ambient_flags & ambient::HEATING, ambient::HEATING);
        r.failure_flags = failure::NTC; // any failure drops the request
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags & ambient::HEATING, 0);
        r.failure_flags = 0;
        c.ambient_temp_switches = 0;
        for _ in 0..60 {
            prot(&mut s, &mut r, &c);
        }
        assert_eq!(r.ambient_flags & ambient::HEATING, 0, "disabled");
    }

    #[test]
    fn heating_discharge_holdoff_then_standby() {
        let c = heat_cfg();
        let mut s = TemperatureState::new();
        let mut r = rt(-5, 0x02);
        for _ in 0..50 {
            prot(&mut s, &mut r, &c);
        }
        assert_eq!(r.ambient_flags & ambient::HEATING, ambient::HEATING);
        // discharging: first tick resets a positive counter, bit kept
        r.pack_state = 0x01;
        prot(&mut s, &mut r, &c);
        assert_eq!((s.heat_count, r.ambient_flags & ambient::HEATING), (0, 0x40));
        for _ in 0..49 {
            prot(&mut s, &mut r, &c);
        }
        assert_eq!((s.heat_count, r.ambient_flags & ambient::HEATING), (-49, 0x40));
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags & ambient::HEATING, 0);
        assert_eq!(s.heat_timer, HEAT_HOLDOFF);
        // standby: wait out the timer, one tick to reset the negative count,
        // 49 ticks to count up, then set (and restart the counter)
        r.pack_state = 0x10;
        for _ in 0..HEAT_HOLDOFF as u32 + 1 + 49 {
            prot(&mut s, &mut r, &c);
            assert_eq!(r.ambient_flags & ambient::HEATING, 0);
        }
        assert_eq!((s.heat_timer, s.heat_count), (0, 49));
        prot(&mut s, &mut r, &c);
        assert_eq!(r.ambient_flags & ambient::HEATING, ambient::HEATING);
        assert_eq!(s.heat_count, 0);
    }

    #[test]
    fn heating_standby_conditions() {
        let c = heat_cfg();
        let mut s = TemperatureState::new();
        let mut r = rt(-5, 0x10);
        // min cell 3150 mV (3100..=3200): frozen, nothing counts
        r.min_cell_voltage = 3150;
        for _ in 0..60 {
            prot(&mut s, &mut r, &c);
        }
        assert_eq!((s.heat_count, r.ambient_flags & ambient::HEATING), (0, 0));
        // > 3200 mV: counts
        r.min_cell_voltage = 3201;
        for _ in 0..10 {
            prot(&mut s, &mut r, &c);
        }
        assert_eq!(s.heat_count, 10);
        // 0x67 bit3 with good voltage: frozen
        r.mosfet_flags = mosfet::HEATER_FET;
        prot(&mut s, &mut r, &c);
        assert_eq!(s.heat_count, 10);
        // 0x67 bit5: reset and clear
        r.mosfet_flags = mosfet::DISCHARGE_FORCED_OFF;
        r.ambient_flags |= ambient::HEATING;
        prot(&mut s, &mut r, &c);
        assert_eq!((s.heat_count, r.ambient_flags & ambient::HEATING), (0, 0));
        // < 3100 mV: reset and clear
        r.mosfet_flags = 0;
        r.min_cell_voltage = 3201;
        for _ in 0..5 {
            prot(&mut s, &mut r, &c);
        }
        r.min_cell_voltage = 3099;
        r.ambient_flags |= ambient::HEATING;
        prot(&mut s, &mut r, &c);
        assert_eq!((s.heat_count, r.ambient_flags & ambient::HEATING), (0, 0));
        // off (0x20): reset and clear; unknown state 0: untouched
        r.min_cell_voltage = 3300;
        for _ in 0..5 {
            prot(&mut s, &mut r, &c);
        }
        r.pack_state = 0x00;
        r.ambient_flags |= ambient::HEATING;
        prot(&mut s, &mut r, &c);
        assert_eq!((s.heat_count, r.ambient_flags & ambient::HEATING), (5, 0x40));
        r.pack_state = 0x20;
        prot(&mut s, &mut r, &c);
        assert_eq!((s.heat_count, r.ambient_flags & ambient::HEATING), (0, 0));
    }

    #[test]
    fn flag_6b_e170() {
        let mut c = cfg();
        c.cell_temp_switches = 0;
        c.ambient_temp_switches = 0;
        c.extra_switches = switches::extra::HEAT_DISSIPATION;
        let mut s = TemperatureState::new();
        let mut r = rt(1, 0x20); // max 1 °C > 0 °C (cfg+0x98)
        prot(&mut s, &mut r, &c);
        assert_eq!(r.cooling_flags & 1, 1);
        set_temps(&mut r, 1, 10); // not < 10: hold
        prot(&mut s, &mut r, &c);
        assert_eq!(r.cooling_flags & 1, 1);
        // < 10 but still > 0: the set test runs first and wins (with the
        // factory values set 0 °C < release 10 °C)
        set_temps(&mut r, 1, 9);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.cooling_flags & 1, 1);
        set_temps(&mut r, -1, -1);
        prot(&mut s, &mut r, &c);
        assert_eq!(r.cooling_flags & 1, 0);
        set_temps(&mut r, 1, 30);
        r.voltage_flags = voltage::CELL_LOW; // cell low-V alarm blocks it
        prot(&mut s, &mut r, &c);
        assert_eq!(r.cooling_flags & 1, 0);
        r.voltage_flags = 0x33; // other 0x61 bits do not
        prot(&mut s, &mut r, &c);
        assert_eq!(r.cooling_flags & 1, 1);
        r.failure_flags = failure::AFE;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.cooling_flags & 1, 0);
        r.failure_flags = 0;
        r.cooling_flags = 0xFF;
        c.extra_switches = 0;
        prot(&mut s, &mut r, &c);
        assert_eq!(r.cooling_flags, 0xFE, "only bit0 touched");
    }
}
