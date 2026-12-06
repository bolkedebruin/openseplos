//! Voltage alarms and protections, port of C V1.43l.
//!
//! Alarm pass 0x0800F640 = 0x0800DA5C (cell) + 0x0800EC2C (pack).
//! Protection pass 0x0800F64E = 0x0800DB8C (cell) + 0x0800ECB4 (pack) +
//! 0x0800E944 (UV-protection override windows) + 0x0800CDEC (high-voltage
//! latches into runtime+0xDD).
//!
//! C runs all of it every 100 ms (one call = one tick). The threshold
//! functions have **no delay counters**: a bit sets on the first tick past
//! the threshold and clears on the first tick past the release value. Their
//! compares are unsigned 16-bit and strict (`>` / `<`), as in C. (The UV
//! override windows 0x0800E944 compare the current signed.)
//!
//! Config threshold/release pairs as C uses them (factory default in
//! brackets; cell mV, pack 10 mV).
//!
//! | bit (rt+0x61) | enable cfg+0xD4 | set when | clear when |
//! |---|---|---|---|
//! | b0 cell high-V alarm | 0x01 | max > cfg+0x16 [3500] | max < cfg+0x14 [3400] |
//! | b1 cell OV prot      | 0x02 | max > cfg+0x1A [3650] | max < cfg+0x18 [3400] |
//! | b2 cell low-V alarm  | 0x04 | min < cfg+0x1E [2900] | min > cfg+0x1C [3100] |
//! | b3 cell UV prot      | 0x08 | min < cfg+0x22 [2700] | min > cfg+0x20 [3100], only if cfg+0xDC b4 |
//! | b4 pack high-V alarm | 0x10 | V > cfg+0x06 [5600]   | V < cfg+0x04 [5400] |
//! | b5 pack OV prot      | 0x20 | V > cfg+0x0A [5760]   | V < cfg+0x08 [5400] |
//! | b6 pack low-V alarm  | 0x40 | V < cfg+0x0E [4640]   | V > cfg+0x0C [4800] |
//! | b7 pack UV prot      | 0x80 | V < cfg+0x12 [4320]   | V > cfg+0x10 [4800], only if cfg+0xDC b4 |
//!
//! A disabled bit is cleared every tick. With cfg+0xDC bit4 clear (factory
//! 0xDC = 0x03) the UV protections latch; C releases them elsewhere
//! (0x0800F184, called from the SOC protection 0x0800D83C: runtime+0x6F
//! bit1 clears 0x61 bits 0x88, bit0 clears 0x61 bits 0x22).

use super::*;
use crate::config::switches;
use crate::config::status_bits::{direction, misc, mosfet, soc_balance, state, voltage};

/// Persistent state of the C code, with the C RAM addresses. The block at
/// 0x200000E4 is zero-initialised (.bss) in C.
pub struct VoltageState {
    /// 0x200000E7 (0x200000E4+3), 0x0800E944: "UV protection seen" edge flag.
    uv_seen: u8,
    /// 0x200000EC (0x200000E4+8), 0x0800E944: post-start-up UV override
    /// window counter (cfg+0xDC bit2).
    uv_override_ticks: u16,
    /// 0x200000E8 (0x200000E4+4), 0x0800CDEC: high-V alarm latch -> rt+0xDD b4.
    high_latch: u8,
    /// 0x200000E9 (0x200000E4+5), 0x0800CDEC: OV protection latch -> rt+0xDD b5.
    ov_latch: u8,
    /// 0x200000EA (0x200000E4+6), 0x0800CDEC: armed by rt+0x66 bit0 while both
    /// latches are set; its falling edge resets the latches.
    full_armed: u8,
    /// 0x200000EE (0x200000E4+0xA), 0x0800CDEC: high-V latch hold counter.
    high_ticks: u16,
    /// 0x200000F0 (0x200000E4+0xC), 0x0800CDEC: OV latch hold counter.
    ov_ticks: u16,
}

/// 0x0800CDEC: latch hold limit, 36000 ticks = 1 h at 100 ms (`movw r7, #0x8ca0`).
const LATCH_HOLD_TICKS: u16 = 36000;
/// 0x0800CE50: min cell (mV) below which the high-V alarm latch drops.
const HIGH_LATCH_MIN_CELL_MV: u16 = 0xCD0; // 3280
/// 0x0800CE92: min cell (mV) below which the OV protection latch drops.
const OV_LATCH_MIN_CELL_MV: u16 = 0xCF8; // 3320
/// 0x0800E9CA / 0x0800EA1A: `cmn r5, #0x12c`, filtered current -3.00 A (10 mA).
const OVERRIDE_MIN_CURRENT_10MA: i16 = -300;

impl VoltageState {
    pub const fn new() -> Self {
        Self {
            uv_seen: 0,
            uv_override_ticks: 0,
            high_latch: 0,
            ov_latch: 0,
            full_armed: 0,
            high_ticks: 0,
            ov_ticks: 0,
        }
    }

    /// Alarm part, called from the C alarm pass 0x08015F94 (0x0800F640).
    pub fn alarms(&mut self, r: &mut Regs) {
        cell_alarms(r); // 0x0800DA5C
        pack_alarms(r); // 0x0800EC2C
    }

    /// Protection part, called from the C protection pass 0x0801B718 (0x0800F64E).
    pub fn protections(&mut self, r: &mut Regs) {
        cell_protections(r); // 0x0800DB8C
        pack_protections(r); // 0x0800ECB4
        self.uv_override(r); // 0x0800E944
        self.high_voltage_latches(r); // 0x0800CDEC
    }

    /// 0x0800E944: UV-protection override windows. Two independent windows,
    /// both only after the start-up window (rt+0x67 bit6) and not in
    /// shutdown (rt+0x60 bit5). Both end early when the lowest cell drops
    /// below cfg+0x24 [2000 mV]; both end when the pack discharges harder
    /// than 3 A or the state is exactly "charging" (2), and zero rt+0x8E
    /// (the discharge window then counts itself as finished: rt+0x8E = 1).
    ///
    /// - cfg+0xDC bit3: rt+0x87 counts 0..cfg+0xB8 [60]. 0x08014720 does not
    ///   force the discharge MOSFET off for 0x61 bits 0x88 while rt+0x87 <
    ///   cfg+0xB8, so this is a discharge window. The power-state code
    ///   0x08014900 starts it by writing rt+0x87 = 0 (0x080149B2, 0x08014A08,
    ///   0x08014A4A, 0x08014A68). rt+0x8E counts completed windows up to
    ///   cfg+0xBC [10] and is zeroed at each new UV protection onset (seen
    ///   only while this window is enabled and outside start-up and
    ///   shutdown; the edge flag is not reset there, in C either).
    /// - cfg+0xDC bit2: for cfg+0xB8 ticks after start-up, clear 0x61 bits
    ///   0x88 (cell and pack UV protection) every tick.
    fn uv_override(&mut self, r: &mut Regs) {
        let forced_output_delay = r.cfg.forced_output_delay;
        // 0x0800E952..0x0800E974: inactive in the start-up window or shutdown.
        if r.rt.mosfet_flags & mosfet::STARTUP_COMPLETE == 0 || r.rt.pack_state & state::SHUTDOWN != 0 {
            r.rt.forced_output_ticks = forced_output_delay;
            self.uv_override_ticks = 0;
            return;
        }
        let pack_state = r.rt.pack_state; // 0x0800E964
        let system = r.cfg.system_switches;
        let voltage_flags = r.rt.voltage_flags;
        let min_cell = r.rt.min_cell_voltage;
        let min_ok = r.cfg.cell_uv_failure_mv;
        let current = r.rt.filtered_current_10ma; // filtered current, 10 mA
        let ok_to_count = current >= OVERRIDE_MIN_CURRENT_10MA && pack_state != state::CHARGING;

        // 0x0800E990: discharge window (rt+0x87, rt+0x8E).
        if system & switches::system::AUTO_FORCED_OUTPUT != 0 {
            // 0x0800E996..0x0800E9AA: UV protection onset resets rt+0x8E.
            if voltage_flags & (voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE) != 0 {
                if self.uv_seen == 0 {
                    self.uv_seen = 1;
                    r.rt.forced_output_count = 0;
                }
            } else {
                self.uv_seen = 0;
            }
            // 0x0800E9AC..0x0800E9BE
            let max_attempts = r.cfg.forced_output_max_count;
            if r.rt.forced_output_count < max_attempts && r.rt.forced_output_ticks < forced_output_delay {
                if min_cell < min_ok {
                    // 0x0800E9C4: lowest cell too low, end the window.
                    r.rt.forced_output_ticks = forced_output_delay;
                } else if ok_to_count {
                    // 0x0800E9D4
                    r.rt.forced_output_ticks = r.rt.forced_output_ticks.wrapping_add(1);
                } else {
                    // 0x0800E9F2: discharging > 3 A or charging.
                    r.rt.forced_output_ticks = forced_output_delay;
                    r.rt.forced_output_count = 0;
                }
                // 0x0800E9DA: a finished window counts one attempt.
                if r.rt.forced_output_ticks == forced_output_delay && r.rt.forced_output_count < max_attempts {
                    r.rt.forced_output_count += 1;
                }
            }
        } else {
            // 0x0800E9FC
            r.rt.forced_output_ticks = forced_output_delay;
            self.uv_seen = 0;
        }

        // 0x0800EA02: post-start-up window (0x200000EC).
        if system & switches::system::MANUAL_FORCED_OUTPUT != 0 {
            let n = self.uv_override_ticks;
            if forced_output_delay <= n {
                return; // 0x0800EA0C
            }
            if min_cell < min_ok {
                self.uv_override_ticks = forced_output_delay; // 0x0800EA12
            } else if ok_to_count {
                // 0x0800EA24: voltage_flags is the value read at 0x0800E982.
                r.rt.voltage_flags = voltage_flags & !(voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE);
                self.uv_override_ticks = n.wrapping_add(1);
            } else {
                // 0x0800EA36
                self.uv_override_ticks = forced_output_delay;
                r.rt.forced_output_count = 0;
            }
        } else {
            self.uv_override_ticks = 0; // 0x0800EA42
        }
    }

    /// 0x0800CDEC: high-voltage latches, written to rt+0xDD bit4 (cell or
    /// pack high-V alarm, 0x61 & 0x11) and bit5 (cell or pack OV
    /// protection, 0x61 & 0x22). A latch sets while its source is active and
    /// then holds for up to 36000 ticks (1 h) after the source clears, until
    /// rt+0x6F bit0 is set or the lowest cell drops below 3280 / 3320 mV.
    /// When rt+0x66 bit0 (set by the SOC code at 0x0800EFE2 when an OV
    /// protection sets SOC to 100 %) is set on a tick where both latches are
    /// already set (a level check, before this tick's latch update), and
    /// later clears, both latches reset.
    fn high_voltage_latches(&mut self, r: &mut Regs) {
        // 0x0800CDF4..0x0800CE1E
        let soc_balance_flags = r.rt.soc_balance_flags;
        if self.full_armed != 0 {
            if soc_balance_flags & soc_balance::SOC_FORCED_FULL == 0 {
                self.high_latch = 0;
                self.ov_latch = 0;
                self.full_armed = 0;
            }
        } else if soc_balance_flags & soc_balance::SOC_FORCED_FULL != 0 && self.high_latch != 0 && self.ov_latch != 0 {
            self.full_armed = 1;
        }

        let voltage_flags = r.rt.voltage_flags;
        let direction_flags = r.rt.direction_flags;
        let min_cell = r.rt.min_cell_voltage;

        // 0x0800CE30..0x0800CE70: high-V alarm latch.
        if voltage_flags & (voltage::CELL_HIGH | voltage::PACK_HIGH) != 0 {
            self.high_ticks = 0;
            self.high_latch = 1;
        } else if self.high_latch != 0 {
            if direction_flags & direction::DISCHARGE != 0 || min_cell < HIGH_LATCH_MIN_CELL_MV {
                self.high_latch = 0;
            } else if self.high_ticks < LATCH_HOLD_TICKS {
                self.high_ticks += 1;
            } else {
                self.high_latch = 0;
            }
        } else {
            self.high_ticks = 0;
        }

        // 0x0800CE72..0x0800CEAE: OV protection latch.
        if voltage_flags & (voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE) != 0 {
            self.ov_ticks = 0;
            self.ov_latch = 1;
        } else if self.ov_latch != 0 {
            if direction_flags & direction::DISCHARGE != 0 || min_cell < OV_LATCH_MIN_CELL_MV {
                self.ov_latch = 0;
            } else if self.ov_ticks < LATCH_HOLD_TICKS {
                self.ov_ticks += 1;
            } else {
                self.ov_latch = 0;
            }
        } else {
            self.ov_ticks = 0;
        }

        // 0x0800CEB0..0x0800CEC0: bfi into rt+0xDD bits 4 and 5.
        r.rt.misc_flags.set_bits(misc::HIGH_VOLTAGE_LATCH, self.high_latch & 1 != 0);
        r.rt.misc_flags.set_bits(misc::OVER_VOLTAGE_LATCH, self.ov_latch & 1 != 0);
    }
}

/// 0x0800DA5C: cell high/low voltage alarms (0x61 b0/b2), cell-difference
/// alarm (0x66 b4), per-cell bitmaps rt+0x58 (low) / rt+0x5A (high).
fn cell_alarms(r: &mut Regs) {
    let enabled = r.cfg.voltage_switches;
    let low_rel = r.cfg.cell_low_alarm_release_mv;
    let low_thr = r.cfg.cell_low_alarm_mv;
    let high_rel = r.cfg.cell_high_alarm_release_mv;
    let high_thr = r.cfg.cell_high_alarm_mv;

    // 0x0800DA78..0x0800DA9E: cell low-V alarm, 0x61 b2.
    let min = r.rt.min_cell_voltage;
    let on = enabled & switches::voltage::CELL_LOW != 0;
    hysteresis(&mut r.rt.voltage_flags, voltage::CELL_LOW, on, min < low_thr, min > low_rel);

    // 0x0800DAA4..0x0800DAE2: cell high-V alarm, 0x61 b0.
    let max = r.rt.max_cell_voltage;
    let on = enabled & switches::voltage::CELL_HIGH != 0;
    hysteresis(&mut r.rt.voltage_flags, voltage::CELL_HIGH, on, max > high_thr, max < high_rel);

    // 0x0800DAE6..0x0800DB0E: cell difference alarm, 0x66 b4. No enable
    // switch. rt+0x77 = max - min cell (mV), written at 0x0800D9A4.
    let diff = r.rt.cell_voltage_diff_mv;
    if diff > r.cfg.cell_diff_alarm_mv {
        r.rt.soc_balance_flags.set_bits(soc_balance::CELL_DIFFERENCE_HIGH, true);
    } else if diff < r.cfg.cell_diff_alarm_release_mv {
        r.rt.soc_balance_flags.set_bits(soc_balance::CELL_DIFFERENCE_HIGH, false);
    }

    // 0x0800DB12..0x0800DB7A: per-cell bitmaps, rebuilt from zero each tick
    // (r0 = low, r1 = high), gated by the alarm bits just computed. The
    // release checks can only clear a bit when release and threshold are
    // configured the wrong way round; ported as written.
    let mut low: u16 = 0;
    let mut high: u16 = 0;
    let voltage_flags = r.rt.voltage_flags; // read once before the loop
    let cells = r.cfg.cells_in_series;
    // C loops with a u8 index; bits >= 16 are 0 (uxth) and change nothing,
    // so stopping at 16 is equivalent for 1..255 cells and keeps the reads
    // in range. (A corrupt cfg+0x02 >= 256 makes C's loop endless, a
    // watchdog reset; Rust stops. IMPROVEMENTS.md 20.)
    let n = cells.min(16) as usize;
    for i in 0..n {
        let bit: u16 = 1 << i;
        if voltage_flags & (voltage::CELL_HIGH | voltage::CELL_LOW) == 0 {
            continue; // 0x0800DB34
        }
        let v = r.rt.cell_voltages[i];
        if v < low_thr {
            if voltage_flags & voltage::CELL_LOW != 0 {
                low |= bit;
            }
        } else if v > high_thr && voltage_flags & voltage::CELL_HIGH != 0 {
            high |= bit;
        }
        // 0x0800DB58
        if low & bit != 0 {
            if v > low_rel {
                low &= !bit;
            }
        } else if high & bit != 0 && v < high_rel {
            high &= !bit;
        }
    }
    r.rt.cell_low_map = low;
    r.rt.cell_high_map = high;
}

/// 0x0800EC2C: pack low/high voltage alarms (0x61 b6/b4). rt+0x00 is the
/// pack voltage in 10 mV.
fn pack_alarms(r: &mut Regs) {
    let enabled = r.cfg.voltage_switches;
    let v = r.rt.pack_voltage;

    // 0x0800EC40..0x0800EC66: pack low-V alarm, b6.
    let on = enabled & switches::voltage::PACK_LOW != 0;
    let (set, rel) = (v < r.cfg.pack_low_alarm_10mv, v > r.cfg.pack_low_alarm_release_10mv);
    hysteresis(&mut r.rt.voltage_flags, voltage::PACK_LOW, on, set, rel);

    // 0x0800EC6A..0x0800ECA4: pack high-V alarm, b4.
    let on = enabled & switches::voltage::PACK_HIGH != 0;
    let (set, rel) = (v > r.cfg.pack_high_alarm_10mv, v < r.cfg.pack_high_alarm_release_10mv);
    hysteresis(&mut r.rt.voltage_flags, voltage::PACK_HIGH, on, set, rel);
}

/// 0x0800DB8C: cell UV / OV protections (0x61 b3/b1).
fn cell_protections(r: &mut Regs) {
    let enabled = r.cfg.voltage_switches;
    let min = r.rt.min_cell_voltage;
    let max = r.rt.max_cell_voltage;

    // 0x0800DB9A..0x0800DBDE: cell UV protection, b3.
    // 0x0800DBC8: auto release only with cfg+0xDC bit4.
    let recover = r.cfg.system_switches & switches::system::UV_RECOVER != 0;
    let on = enabled & switches::voltage::CELL_UNDER_VOLTAGE != 0;
    let (set, rel) = (min < r.cfg.cell_uv_protection_mv, recover && min > r.cfg.cell_uv_protection_release_mv);
    hysteresis(&mut r.rt.voltage_flags, voltage::CELL_UNDER_VOLTAGE, on, set, rel);

    // 0x0800DBE2..0x0800DC1E: cell OV protection, b1.
    let on = enabled & switches::voltage::CELL_OVER_VOLTAGE != 0;
    let (set, rel) = (max > r.cfg.cell_ov_protection_mv, max < r.cfg.cell_ov_protection_release_mv);
    hysteresis(&mut r.rt.voltage_flags, voltage::CELL_OVER_VOLTAGE, on, set, rel);
}

/// 0x0800ECB4: pack UV / OV protections (0x61 b7/b5).
fn pack_protections(r: &mut Regs) {
    let enabled = r.cfg.voltage_switches;
    let v = r.rt.pack_voltage;

    // 0x0800ECC8..0x0800ED06: pack UV protection, b7.
    // 0x0800ECF0: auto release only with cfg+0xDC bit4.
    let recover = r.cfg.system_switches & switches::system::UV_RECOVER != 0;
    let on = enabled & switches::voltage::PACK_UNDER_VOLTAGE != 0;
    let (set, rel) = (v < r.cfg.pack_uv_protection_10mv, recover && v > r.cfg.pack_uv_protection_release_10mv);
    hysteresis(&mut r.rt.voltage_flags, voltage::PACK_UNDER_VOLTAGE, on, set, rel);

    // 0x0800ED0A..0x0800ED44: pack OV protection, b5.
    let on = enabled & switches::voltage::PACK_OVER_VOLTAGE != 0;
    let (set, rel) = (v > r.cfg.pack_ov_protection_10mv, v < r.cfg.pack_ov_protection_release_10mv);
    hysteresis(&mut r.rt.voltage_flags, voltage::PACK_OVER_VOLTAGE, on, set, rel);
}

#[cfg(test)]
mod tests {
    use super::super::test_util::structs;
    use super::*;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    /// Factory defaults from the C flash image (0x0801E5D4) for the fields
    /// this module reads.
    fn factory(cfg: &mut BmsConfig) {
        cfg.cells_in_series = 16;
        cfg.pack_high_alarm_release_10mv = 5400;
        cfg.pack_high_alarm_10mv = 5600;
        cfg.pack_ov_protection_release_10mv = 5400;
        cfg.pack_ov_protection_10mv = 5760;
        cfg.pack_low_alarm_release_10mv = 4800;
        cfg.pack_low_alarm_10mv = 4640;
        cfg.pack_uv_protection_release_10mv = 4800;
        cfg.pack_uv_protection_10mv = 4320;
        cfg.cell_high_alarm_release_mv = 3400;
        cfg.cell_high_alarm_mv = 3500;
        cfg.cell_ov_protection_release_mv = 3400;
        cfg.cell_ov_protection_mv = 3650;
        cfg.cell_low_alarm_release_mv = 3100;
        cfg.cell_low_alarm_mv = 2900;
        cfg.cell_uv_protection_release_mv = 3100;
        cfg.cell_uv_protection_mv = 2700;
        cfg.cell_uv_failure_mv = 2000;
        cfg.forced_output_delay = 60;
        cfg.forced_output_max_count = 10;
        cfg.cell_diff_alarm_mv = 500;
        cfg.cell_diff_alarm_release_mv = 300;
        cfg.voltage_switches = 0xFF;
        cfg.system_switches = switches::system::BUZZER | switches::system::LCD;
    }

    /// All 16 cells at `mv`, min/max/diff consistent, pack at 16 * mv.
    fn cells(rt: &mut BmsRuntimeState, mv: u16) {
        rt.cell_voltages = [mv; 16];
        rt.max_cell_voltage = mv;
        rt.min_cell_voltage = mv;
        rt.cell_voltage_diff_mv = 0;
        rt.pack_voltage = mv * 16 / 10;
    }

    fn alarms(s: &mut VoltageState, rt: &mut BmsRuntimeState, cfg: &BmsConfig) {
        s.alarms(&mut Regs { rt, cfg });
    }
    fn prots(s: &mut VoltageState, rt: &mut BmsRuntimeState, cfg: &BmsConfig) {
        s.protections(&mut Regs { rt, cfg });
    }

    #[test]
    fn cell_low_alarm_hysteresis_and_enable() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        let mut s = VoltageState::new();
        rt.max_cell_voltage = 3300;
        rt.min_cell_voltage = 2900; // not < 2900
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_LOW, 0);
        rt.min_cell_voltage = 2899; // first tick sets, no delay
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_LOW, voltage::CELL_LOW);
        rt.min_cell_voltage = 3100; // in band, not > 3100: hold
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_LOW, voltage::CELL_LOW);
        rt.min_cell_voltage = 3101;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_LOW, 0);
        // disabled: cleared even below threshold
        rt.min_cell_voltage = 2000;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_LOW, voltage::CELL_LOW);
        cfg.voltage_switches &= !switches::voltage::CELL_LOW;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_LOW, 0);
    }

    #[test]
    fn cell_high_alarm_hysteresis_and_enable() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        let mut s = VoltageState::new();
        rt.min_cell_voltage = 3300;
        rt.max_cell_voltage = 3500;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_HIGH, 0);
        rt.max_cell_voltage = 3501;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_HIGH, voltage::CELL_HIGH);
        rt.max_cell_voltage = 3400;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_HIGH, voltage::CELL_HIGH);
        rt.max_cell_voltage = 3399;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_HIGH, 0);
        rt.max_cell_voltage = 3600;
        cfg.voltage_switches &= !switches::voltage::CELL_HIGH;
        rt.voltage_flags = voltage::CELL_HIGH;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_HIGH, 0);
    }

    #[test]
    fn cell_diff_alarm_ignores_enable_switches() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        cfg.voltage_switches = 0;
        let mut s = VoltageState::new();
        cells(&mut rt, 3300);
        rt.cell_voltage_diff_mv = 501;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.soc_balance_flags & soc_balance::CELL_DIFFERENCE_HIGH, soc_balance::CELL_DIFFERENCE_HIGH);
        rt.cell_voltage_diff_mv = 300; // not < 300: hold
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.soc_balance_flags & soc_balance::CELL_DIFFERENCE_HIGH, soc_balance::CELL_DIFFERENCE_HIGH);
        rt.cell_voltage_diff_mv = 299;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.soc_balance_flags & soc_balance::CELL_DIFFERENCE_HIGH, 0);
        rt.cell_voltage_diff_mv = 500; // not > 500
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.soc_balance_flags & soc_balance::CELL_DIFFERENCE_HIGH, 0);
    }

    #[test]
    fn per_cell_bitmaps() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        let mut s = VoltageState::new();
        cells(&mut rt, 3300);
        rt.cell_voltages[3] = 2800; // cell 3 low
        rt.cell_voltages[15] = 3550; // cell 15 high
        rt.min_cell_voltage = 2800;
        rt.max_cell_voltage = 3550;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & (voltage::CELL_HIGH | voltage::CELL_LOW), voltage::CELL_HIGH | voltage::CELL_LOW);
        assert_eq!({ rt.cell_low_map }, 1 << 3);
        assert_eq!({ rt.cell_high_map }, 1 << 15);

        // Rebuilt from zero: a cell in the hysteresis band drops out of the
        // bitmap although the pack-level alarm bit holds.
        rt.cell_voltages[3] = 3000;
        rt.min_cell_voltage = 3000;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_LOW, voltage::CELL_LOW);
        assert_eq!({ rt.cell_low_map }, 0);

        // Only cells_in_series are scanned.
        cfg.cells_in_series = 8;
        rt.cell_voltages[3] = 2800;
        rt.min_cell_voltage = 2800;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.cell_low_map }, 1 << 3);
        assert_eq!({ rt.cell_high_map }, 0);

        // Gated by the alarm bits: with both disabled the maps are empty.
        cfg.voltage_switches &= !(switches::voltage::CELL_HIGH | switches::voltage::CELL_LOW);
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.cell_low_map }, 0);
        assert_eq!({ rt.cell_high_map }, 0);
    }

    #[test]
    fn per_cell_bitmap_release_with_swapped_config() {
        // Release below threshold (misconfigured): C clears the bit again
        // when the cell is above the release value.
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        cfg.cell_low_alarm_release_mv = 2800;
        let mut s = VoltageState::new();
        cells(&mut rt, 3300);
        rt.cell_voltages[0] = 2850; // < 2900 threshold, > 2800 release
        rt.min_cell_voltage = 2850;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_LOW, voltage::CELL_LOW);
        assert_eq!({ rt.cell_low_map }, 0);
    }

    #[test]
    fn pack_alarms_hysteresis_and_enable() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        let mut s = VoltageState::new();
        rt.pack_voltage = 4639;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & (voltage::PACK_HIGH | voltage::PACK_LOW), voltage::PACK_LOW);
        rt.pack_voltage = 4800;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_LOW, voltage::PACK_LOW);
        rt.pack_voltage = 4801;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_LOW, 0);

        rt.pack_voltage = 5601;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & (voltage::PACK_HIGH | voltage::PACK_LOW), voltage::PACK_HIGH);
        rt.pack_voltage = 5400;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_HIGH, voltage::PACK_HIGH);
        rt.pack_voltage = 5399;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_HIGH, 0);

        rt.pack_voltage = 6000;
        alarms(&mut s, &mut rt, &cfg);
        cfg.voltage_switches &= !switches::voltage::PACK_HIGH;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_HIGH, 0);
        rt.pack_voltage = 4000;
        alarms(&mut s, &mut rt, &cfg);
        cfg.voltage_switches &= !switches::voltage::PACK_LOW;
        alarms(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_LOW, 0);
    }

    #[test]
    fn cell_uv_prot_latches_unless_auto_release() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg); // 0xDC = 0x03: no auto release
        let mut s = VoltageState::new();
        cells(&mut rt, 3300);
        rt.min_cell_voltage = 2699;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);
        rt.min_cell_voltage = 3300;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, 0x08, "latched without cfg+0xDC bit4");

        cfg.system_switches |= switches::system::UV_RECOVER;
        rt.min_cell_voltage = 3100; // not > 3100
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);
        rt.min_cell_voltage = 3101;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, 0);

        rt.min_cell_voltage = 2000;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);
        cfg.voltage_switches &= !switches::voltage::CELL_UNDER_VOLTAGE;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, 0);
    }

    #[test]
    fn cell_ov_prot_hysteresis_and_enable() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        let mut s = VoltageState::new();
        cells(&mut rt, 3300);
        rt.max_cell_voltage = 3650;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_OVER_VOLTAGE, 0);
        rt.max_cell_voltage = 3651;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_OVER_VOLTAGE, voltage::CELL_OVER_VOLTAGE);
        rt.max_cell_voltage = 3400;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_OVER_VOLTAGE, voltage::CELL_OVER_VOLTAGE);
        rt.max_cell_voltage = 3399;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_OVER_VOLTAGE, 0);
        rt.max_cell_voltage = 3700;
        cfg.voltage_switches &= !switches::voltage::CELL_OVER_VOLTAGE;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_OVER_VOLTAGE, 0);
    }

    #[test]
    fn pack_prots() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        let mut s = VoltageState::new();
        cells(&mut rt, 3300);
        // UV: latched without cfg+0xDC bit4
        rt.pack_voltage = 4319;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & (voltage::PACK_OVER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE), voltage::PACK_UNDER_VOLTAGE);
        rt.pack_voltage = 5000;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_UNDER_VOLTAGE, voltage::PACK_UNDER_VOLTAGE);
        cfg.system_switches |= switches::system::UV_RECOVER;
        rt.pack_voltage = 4800;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_UNDER_VOLTAGE, voltage::PACK_UNDER_VOLTAGE);
        rt.pack_voltage = 4801;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_UNDER_VOLTAGE, 0);
        // OV
        rt.pack_voltage = 5761;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & (voltage::PACK_OVER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE), voltage::PACK_OVER_VOLTAGE);
        rt.pack_voltage = 5400;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_OVER_VOLTAGE, voltage::PACK_OVER_VOLTAGE);
        rt.pack_voltage = 5399;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_OVER_VOLTAGE, 0);
        // enables
        rt.pack_voltage = 6000;
        prots(&mut s, &mut rt, &cfg);
        cfg.voltage_switches &= !switches::voltage::PACK_OVER_VOLTAGE;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_OVER_VOLTAGE, 0);
        rt.pack_voltage = 4000;
        prots(&mut s, &mut rt, &cfg);
        cfg.voltage_switches &= !switches::voltage::PACK_UNDER_VOLTAGE;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::PACK_UNDER_VOLTAGE, 0);
    }

    #[test]
    fn uv_override_inactive_in_startup_or_shutdown() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        cfg.system_switches |= switches::system::MANUAL_FORCED_OUTPUT | switches::system::AUTO_FORCED_OUTPUT;
        let mut s = VoltageState::new();
        cells(&mut rt, 3300);
        rt.min_cell_voltage = 2600; // UV prot
        rt.forced_output_ticks = 0;
        // start-up window (rt+0x67 bit6 clear): rt+0x87 = cfg+0xB8, UV stays
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_ticks }, 60);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);
        // shutdown state (rt+0x60 bit5)
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        rt.pack_state = 0x20;
        rt.forced_output_ticks = 0;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_ticks }, 60);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);
    }

    #[test]
    fn uv_override_post_startup_window() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        cfg.system_switches |= switches::system::MANUAL_FORCED_OUTPUT;
        let mut s = VoltageState::new();
        cells(&mut rt, 3300);
        rt.min_cell_voltage = 2600; // below UV prot 2700, above cfg+0x24 2000
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        rt.pack_state = 0x10;
        // cfg+0xB8 = 60 ticks with the UV protection cleared every tick
        for _ in 0..60 {
            prots(&mut s, &mut rt, &cfg);
            assert_eq!(rt.voltage_flags & (voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE), 0);
        }
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, 0x08, "window over");
        // a new start-up window re-arms it
        rt.mosfet_flags = 0;
        prots(&mut s, &mut rt, &cfg);
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, 0);

        // cell below cfg+0x24 ends the window
        rt.min_cell_voltage = 1999;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);
        rt.min_cell_voltage = 2600;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);

        // discharge > 3 A ends it and zeroes rt+0x8E
        rt.mosfet_flags = 0;
        prots(&mut s, &mut rt, &cfg);
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        rt.forced_output_count = 5;
        rt.filtered_current_10ma = -301;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);
        assert_eq!({ rt.forced_output_count }, 0);
        // exactly -3 A is fine, but state 2 (charging) ends it
        rt.mosfet_flags = 0;
        prots(&mut s, &mut rt, &cfg);
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        rt.filtered_current_10ma = -300;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, 0);
        rt.pack_state = 0x02;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);
        rt.pack_state = 0x10;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);

        // switch off: counter held at 0, UV never cleared
        cfg.system_switches &= !switches::system::MANUAL_FORCED_OUTPUT;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);
        assert_eq!(s.uv_override_ticks, 0);
    }

    #[test]
    fn uv_override_discharge_window_counter() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        cfg.system_switches |= switches::system::AUTO_FORCED_OUTPUT;
        let mut s = VoltageState::new();
        cells(&mut rt, 3300);
        // start-up window: rt+0x87 = cfg+0xB8 (zeroed RAM would otherwise
        // open a window on the first tick after start-up)
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_ticks }, 60);
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        rt.pack_state = 0x10;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_ticks }, 60);
        assert_eq!({ rt.forced_output_count }, 0, "rt+0x87 == B8 alone does not count");

        // UV onset zeroes rt+0x8E once
        rt.forced_output_count = 7;
        rt.min_cell_voltage = 2600;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_count }, 0);
        rt.forced_output_count = 7;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_count }, 7, "only on the rising edge");
        rt.forced_output_count = 0;

        // a window started elsewhere (rt+0x87 = 0) counts up to B8; UV bits
        // are left alone (0x08014720 reads rt+0x87 instead)
        rt.forced_output_ticks = 0;
        for i in 1..60u16 {
            prots(&mut s, &mut rt, &cfg);
            assert_eq!({ rt.forced_output_ticks }, i);
            assert_eq!({ rt.forced_output_count }, 0);
            assert_eq!(rt.voltage_flags & voltage::CELL_UNDER_VOLTAGE, voltage::CELL_UNDER_VOLTAGE);
        }
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_ticks }, 60);
        assert_eq!({ rt.forced_output_count }, 1, "finished window counts");
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_count }, 1);

        // low cell ends the window and counts
        rt.forced_output_ticks = 10;
        rt.min_cell_voltage = 1999;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_ticks }, 60);
        assert_eq!({ rt.forced_output_count }, 2);
        rt.min_cell_voltage = 2600;

        // charging ends it, zeroes then counts one
        rt.forced_output_ticks = 10;
        rt.pack_state = 0x02;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_ticks }, 60);
        assert_eq!({ rt.forced_output_count }, 1);
        rt.pack_state = 0x10;

        // rt+0x8E at cfg+0xBC stops the counter
        rt.forced_output_count = 10;
        rt.forced_output_ticks = 10;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_ticks }, 10);

        // switch off: rt+0x87 forced to B8
        cfg.system_switches &= !switches::system::AUTO_FORCED_OUTPUT;
        prots(&mut s, &mut rt, &cfg);
        assert_eq!({ rt.forced_output_ticks }, 60);
    }

    #[test]
    fn high_voltage_latches_hold_one_hour() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        let mut s = VoltageState::new();
        cells(&mut rt, 3400);
        rt.voltage_flags = voltage::CELL_HIGH | 0x02; // set by the alarm/prot code below
        rt.max_cell_voltage = 3660;
        alarms(&mut s, &mut rt, &cfg);
        prots(&mut s, &mut rt, &cfg);
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH);
        // sources clear, cells stay >= 3320 mV
        rt.max_cell_voltage = 3390;
        alarms(&mut s, &mut rt, &cfg);
        prots(&mut s, &mut rt, &cfg); // tick 1 after clear
        assert_eq!(rt.voltage_flags & (voltage::CELL_HIGH | voltage::CELL_OVER_VOLTAGE), 0);
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH);
        for _ in 2..=36000 {
            prots(&mut s, &mut rt, &cfg);
        }
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH);
        prots(&mut s, &mut rt, &cfg); // tick 36001
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), 0);
    }

    #[test]
    fn high_voltage_latches_release_conditions() {
        let (mut rt, mut cfg) = structs();
        factory(&mut cfg);
        cfg.voltage_switches = 0; // drive rt+0x61 by hand
        let mut s = VoltageState::new();
        cells(&mut rt, 3300);
        // min 3300: high latch (>= 3280) holds, OV latch (< 3320) drops
        rt.voltage_flags = voltage::CELL_HIGH | voltage::PACK_HIGH;
        cfg.voltage_switches = 0;
        let set = |s: &mut VoltageState, rt: &mut BmsRuntimeState, f: u8| {
            rt.voltage_flags = f;
            s.high_voltage_latches(&mut Regs { rt, cfg: &cfg });
        };
        set(&mut s, &mut rt, 0x11);
        set(&mut s, &mut rt, 0x22);
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH);
        set(&mut s, &mut rt, 0);
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), misc::HIGH_VOLTAGE_LATCH);
        rt.min_cell_voltage = 3279;
        set(&mut s, &mut rt, 0);
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), 0);

        // rt+0x6F bit0 drops both
        rt.min_cell_voltage = 3400;
        set(&mut s, &mut rt, 0x33);
        rt.direction_flags = direction::DISCHARGE;
        set(&mut s, &mut rt, 0);
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), 0);
        rt.direction_flags = 0;

        // rt+0x66 bit0 armed with both latches set, then falling: reset
        set(&mut s, &mut rt, 0x33);
        rt.soc_balance_flags = soc_balance::SOC_FORCED_FULL;
        set(&mut s, &mut rt, 0);
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH);
        set(&mut s, &mut rt, 0);
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), 0x30, "held while bit0 stays set");
        rt.soc_balance_flags = 0;
        set(&mut s, &mut rt, 0);
        assert_eq!(rt.misc_flags & (misc::HIGH_VOLTAGE_LATCH | misc::OVER_VOLTAGE_LATCH), 0);

        // other rt+0xDD bits untouched
        rt.misc_flags = misc::BUS_LEVEL | misc::BUS_UPDATED;
        set(&mut s, &mut rt, 0x11);
        assert_eq!(rt.misc_flags, misc::HIGH_VOLTAGE_LATCH | misc::BUS_LEVEL | misc::BUS_UPDATED);
    }
}
