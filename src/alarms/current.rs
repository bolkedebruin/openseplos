//! Current alarms and protections, SOC alarm/protection and the failure
//! checks (C V1.43l). All of it runs in the 100 ms protection batch
//! 0x08014BB4, so every delay below counts 100 ms ticks.
//!
//! | Rust | C | What |
//! |---|---|---|
//! | [`CurrentState::alarms`] | 0x0800E1D8 | charge/discharge current alarm, runtime+0x65 bit4 |
//! | [`CurrentState::protections`] | 0x0800E328 | 0x0800E050, 0x0800E418, 0x08019D14, 0x08019DCC |
//! | [`CurrentState::soc`] | 0x0800D83C | only its SOC alarm/protection part, 0x0800F184 |
//! | [`CurrentState::failures`] | 0x0800D0E0 head | runtime+0x69 bits 0-4 |
//!
//! Some bits are set outside the batch and only consumed here:
//! - runtime+0x64 bit2/bit5 (secondary charge/discharge OC) are set by the
//!   fast current routine 0x0801189C (cfg+0x32/0x34, cfg+0x3E/0x40, raw ADC
//!   current runtime+0x98), which also clears them when their enable
//!   (cfg+0xD8 bit2 / bit5) is off; bit6 (short circuit) by
//!   0x0801064C/0x0800B944. Here they are only auto-released, counted and
//!   turned into locks.
//! - runtime+0x6F is set by 0x0800A9FC, called at the end of 0x08014720
//!   (`protection::faults::update_current_direction`): bit1 charge current above
//!   +1.00 A for 10 ticks (released below +0.80 A), bit0 discharge below
//!   -1.00 A for 10 ticks (released above -0.40 A); both clear while any
//!   failure (runtime+0x69) is active. A current in one direction releases
//!   the protections of the other direction.
//!
//! Not ported here from 0x0800D83C: 0x08015294 (min/max cell averaging),
//! 0x0800A95C (current averaging), 0x08010DE0 (SOC from OCV), 0x0800EEF8
//! (coulomb counter), 0x0800F464 (capacity learning), 0x08014364 (copies
//! into the coulomb state). They are SOC bookkeeping, not alarms; Rust has
//! its own SOC estimator (`soc_system`). The cell-difference alarm
//! (runtime+0x66 bit4) is in the voltage alarm 0x0800DA5C.
//!
//! **Not ported, deliberately: runtime+0x66 bit0.** C's coulomb counter
//! sets it when a cell or pack OV protection appears and forces the SOC to
//! 100 % (0x0800EFB4..0x0800EFEA); it clears it when a UV protection
//! appears (SOC to 0) or when it corrects a low SOC at rest (SOC to 20 %,
//! 0x0800F050 / 0x0800F08E). Rust does not make these SOC jumps, so nothing
//! sets bit0, and two uses of it never act: the release of a latched OV
//! protection below cfg+0xA6 SOC with cfg+0xDA bit1 ([`CurrentState::soc`],
//! C 0x0800F266) and the reset of the high-voltage latches
//! (`voltage::high_voltage_latches`). Setting bit0 without the jump to
//! 100 % would release an OV protection at once whenever the SOC estimate
//! is below cfg+0xA6, and the voltage alarm would set it again the next
//! tick. The cell OV protection still releases below cfg+0x18 and on a
//! discharge current (IMPROVEMENTS.md 21), the latter only below its
//! threshold (IMPROVEMENTS.md 48).

use super::*;
use crate::config::switches;
use crate::config::status_bits::{current, current_flow, direction, failure, mosfet, request, soc_balance, state, task, voltage};

/// `CurrentState::limit_flags` bit0 (C 0x200000F2): the limiter request
/// from this alarm; bit1 is `fast_oc::LIMIT_FROM_FAST_OC`.
pub const LIMIT_FROM_ALARM: u8 = 0x01;

/// The charge over-current protections (0x0006).
const CHARGE_OC_BITS: u16 = current::CHARGE_OVER_CURRENT | current::CHARGE_OVER_CURRENT_SECONDARY;
/// The discharge over-current protections and the short circuit (0x0070).
const DISCHARGE_OC_BITS: u16 =
    current::DISCHARGE_OVER_CURRENT | current::DISCHARGE_OVER_CURRENT_SECONDARY | current::SHORT_CIRCUIT;

/// Persistent counters (delays) of the C code, with their C RAM addresses.
pub struct CurrentState {
    /// C 0x200000F2: current-limit flags. bit0 is set here (0x0800E100,
    /// "limit charge current"); bit1 is the active limiter, set by the fast
    /// routine at 0x0801198A. 0x0800DC30 clears the byte while discharging
    /// or while charging is forced off (rt+0x67 bit4).
    pub limit_flags: u8,
    /// C 0x200000F5: delay of runtime+0x65 bit4 (0x0800E1D8).
    hv_delay: u8,
    /// C 0x200000F6: short-circuit releases since the last quiet period.
    sc_count: u16,
    /// C 0x200000F8: secondary discharge OC releases.
    sdoc_count: u16,
    /// C 0x200000FA: secondary charge OC releases.
    scoc_count: u16,
    /// C 0x200000FC: ticks without short circuit (forgets `sc_count`).
    sc_quiet: u16,
    /// C 0x200000FE: delay of the current-limit flag.
    limit_delay: u16,
    /// C 0x20000100: charge OC protection delay.
    coc_delay: u16,
    /// C 0x20000102: charge-side auto-release timer.
    chg_release: u16,
    /// C 0x20000108: discharge-side auto-release timer.
    dchg_release: u16,
    /// C 0x2000010A: discharge OC protection delay.
    doc_delay: u16,
    /// C 0x2000010C: ticks without secondary discharge OC.
    sdoc_quiet: u16,
    /// C 0x2000010E: ticks without secondary charge OC.
    scoc_quiet: u16,
    /// C 0x2000000B: cell-difference failure delay.
    diff_delay: u8,
    /// C 0x2000000C: NTC failure delay.
    ntc_delay: u8,
    /// C 0x2000000D: charge MOSFET failure delay.
    chg_mos_delay: u8,
    /// C 0x2000000E: discharge MOSFET failure delay.
    dchg_mos_delay: u8,
    /// C 0x2000000F: AFE failure delay.
    afe_delay: u8,
    /// C 0x20000010: cell difference above cfg+0x26 (hysteresis to cfg+0x28).
    diff_latch: bool,
    /// Not in C: passes left in which a new short circuit is released only
    /// by its own timer ([`SC_HOLD_TICKS`], [`CurrentState::protections`]).
    sc_hold: u8,
    /// Not in C: the short-circuit bit at the end of the last protection pass.
    sc_seen: bool,
    /// Not in C ([`CurrentState::failures`], bit5): each cell's raw reading
    /// at its last change, the median of the cells and the charge count
    /// then, the cells found frozen, the delay; the charge count (mA s,
    /// wrapping) and the passes since any cell's reading changed.
    stuck_mv: [u16; 16],
    stuck_median: [u16; 16],
    stuck_q: [i32; 16],
    stuck: u16,
    stuck_delay: u8,
    charge_mas: i32,
    quiet_passes: u8,
}

/// A raw cell reading that has not changed by a single mV while the median
/// of the cells moved this far (mV) is frozen (IMPROVEMENTS.md 49). Cells
/// in series carry the same current: a load change, a charge end, a
/// discharge moves every one of them. In the development pack's recordings
/// (2026-11-23..12-06, 1 s samples of the filtered cells, which move less
/// often than the raw ones) the median moved at most 8 mV while a cell
/// held its reading for 5 s or more.
pub const STUCK_MOVE_MV: u16 = 20;
/// ...or while this share (percent) of the rated capacity flowed one way:
/// at a constant charge current the other cells, on the plateau, move only
/// a few mV, and a frozen reading of a cell in the knee went on to 4-5 V
/// in pack_sim. In the same recordings at most 0.7 Ah (0.24 % of 290 Ah)
/// flowed while a cell held its reading.
pub const STUCK_CHARGE_PERCENT: i32 = 3;
/// The charge counts only above this current (10 mA, the filtered
/// current): far above a calibrated zero offset, which would add up at
/// rest, where the readings do not move.
pub const STUCK_MIN_CURRENT_10MA: i16 = 200;

/// Failure delays: C counts to 50 and acts on the next tick (5.1 s).
const FAIL_DELAY: u8 = 50;
/// 0x0800E2BA: delay of runtime+0x65 bit4.
const HV_DELAY: u8 = 50;
/// 0x08019D52 / 0x08019D96 / 0x08019E0E: quiet ticks (30 s) after which the
/// release counts are forgotten.
const QUIET_TICKS: u16 = 300;
/// Passes after a short circuit appears in which the other direction does
/// not release it (not in C): the 20 values of the current filter
/// (`measure::current::CurrentFilter`), plus up to 2 passes until the
/// current-sense task's next read after the MOSFET opened, plus margin. A
/// charge direction still set after it comes from current that flowed
/// after the short.
pub const SC_HOLD_TICKS: u8 = 25;

/// C's lock check (0x08019D14, 0x08019DCC), one per lock: enabled, `limit`
/// counted releases set `lock`; `source` active restarts the quiet time,
/// and after [`QUIET_TICKS`] without it the count is forgotten; disabled
/// clears the lock and both counters. (`counter`: count, quiet, limit.)
fn lock_check(flags: &mut u16, enabled: bool, counter: (&mut u16, &mut u16, u16), source: bool, lock: u16) {
    let (count, quiet, limit) = counter;
    if !enabled {
        *flags &= !lock;
        *count = 0;
        *quiet = 0;
        return;
    }
    if *count >= limit {
        *count = 0;
        *flags |= lock;
    }
    if source {
        *quiet = 0;
    } else if *quiet < QUIET_TICKS {
        *quiet += 1;
    } else {
        *count = 0;
    }
}

impl CurrentState {
    pub const fn new() -> Self {
        Self {
            limit_flags: 0,
            hv_delay: 0,
            sc_count: 0,
            sdoc_count: 0,
            scoc_count: 0,
            sc_quiet: 0,
            limit_delay: 0,
            coc_delay: 0,
            chg_release: 0,
            dchg_release: 0,
            doc_delay: 0,
            sdoc_quiet: 0,
            scoc_quiet: 0,
            diff_delay: 0,
            ntc_delay: 0,
            chg_mos_delay: 0,
            dchg_mos_delay: 0,
            afe_delay: 0,
            diff_latch: false,
            sc_hold: 0,
            sc_seen: false,
            stuck_mv: [0; 16],
            stuck_median: [0; 16],
            stuck_q: [0; 16],
            stuck: 0,
            stuck_delay: 0,
            charge_mas: 0,
            quiet_passes: 0,
        }
    }

    /// Alarm part, C 0x0800E1D8 (tail-called from the alarm pass 0x08015F94).
    pub fn alarms(&mut self, r: &mut Regs) {
        let enabled = r.cfg.current_switches;
        let current_a = r.rt.filtered_current_a; // filtered current, A

        // 0x0800E1EC..0x0800E21A: charge current alarm, 0x64 bit0 (cfg+0xD8 bit0).
        if enabled & switches::current::CHARGE_HIGH != 0 {
            if current_a >= r.cfg.charge_current_alarm_a {
                r.rt.current_flags |= current::CHARGE_HIGH;
            } else if current_a < r.cfg.charge_current_alarm_release_a {
                r.rt.current_flags &= !current::CHARGE_HIGH;
            }
        } else {
            r.rt.current_flags &= !current::CHARGE_HIGH;
        }

        // 0x0800E21A..0x0800E25A: discharge current alarm, 0x64 bit3 (cfg+0xD8 bit3).
        let dchg_alarm = r.cfg.discharge_current_alarm_a;
        if enabled & switches::current::DISCHARGE_HIGH != 0 {
            if current_a <= dchg_alarm {
                r.rt.current_flags |= current::DISCHARGE_HIGH;
            } else if current_a > r.cfg.discharge_current_alarm_release_a {
                r.rt.current_flags &= !current::DISCHARGE_HIGH;
            }
        } else {
            r.rt.current_flags &= !current::DISCHARGE_HIGH;
        }

        // 0x0800E25A..0x0800E316: runtime+0x65 bit4 (cfg+0xD9 bit4). In the
        // charging state, with pack V > cfg+0x50 x cells or max cell >
        // cfg+0x50, and the 10 mA current below the discharge alarm
        // threshold cfg+0x38 for 51 ticks. Released below cfg+0x52. Note:
        // C compares the 10 mA current rt+0x8B with cfg+0x38, which every
        // other check uses in amps against rt+0x85, so the threshold here
        // is 100 times smaller (0x0800E2B0): the default -105 means
        // -1.05 A, not -105 A. While the pack state is charging the current
        // is rarely that negative, so this lock practically never sets.
        // Ported as written.
        if r.cfg.lock_switches & switches::lock::FLOAT_LOCK == 0 || r.rt.pack_state & state::CHARGING == 0 {
            // 0x0800E30E / 0x0800E300
            self.hv_delay = 0;
            r.rt.current_flags &= !current::FLOAT_LOCK;
            return;
        }
        let cells = r.cfg.cells_in_series as u32;
        let set_mv = r.cfg.float_lock_mv;
        let rel_mv = r.cfg.float_release_mv;
        let set_pack = (set_mv as u32).wrapping_mul(cells) as u16; // uxth sb
        let rel_pack = (rel_mv as u32).wrapping_mul(cells) as u16; // uxth sl
        let pack = r.rt.pack_voltage;
        let max_cell = r.rt.max_cell_voltage;
        let active = r.rt.current_flags & current::FLOAT_LOCK != 0;
        // 0x0800E2A8..0x0800E2D8
        if !active && (pack > set_pack || max_cell > set_mv) && r.rt.filtered_current_10ma < dchg_alarm {
            if self.hv_delay < HV_DELAY {
                self.hv_delay += 1;
            } else {
                self.hv_delay = 0;
                r.rt.current_flags |= current::FLOAT_LOCK;
            }
            return;
        }
        // 0x0800E2DA..0x0800E2FE
        if active && pack < rel_pack && max_cell < rel_mv {
            r.rt.current_flags &= !current::FLOAT_LOCK;
        }
        self.hv_delay = 0;
    }

    /// Protection part, C 0x0801B718: current protections 0x0800E328, then
    /// the SOC part of 0x0800D83C.
    ///
    /// Deliberate difference: a short circuit (rt+0x64 bit6) that appears
    /// is held for [`SC_HOLD_TICKS`] passes. In C a charge direction
    /// (rt+0x6F bit1, 0x0800E4B4) or an active charge OC protection
    /// (0x0800E0A0) clears it, and the lock bit, in the next pass, without
    /// counting a release. Both come from before the short: the direction
    /// from the 2 s mean of the current, which stays above +0.8 A for up to
    /// 2 s after a short while charging. Cleared, the discharge FET is on
    /// again at once while charging (`mosfet_drive::control`, 0x0800E4DC),
    /// and the precharge, still at step 2 with the output ratio at 1000
    /// (0x0801066E leaves rt+0x89; 0x08008B98 gives 1000 with the FET bit
    /// clear), closes PA10 into the short: about every 400 ms, some 7
    /// times, until the state leaves charging, and the short-circuit lock
    /// never builds. While held, only the release timer (cfg+0x46, counted
    /// for the lock as C) clears it, and `mosfet_drive::control` keeps the
    /// discharge FET off while charging. A charge direction still set after
    /// the hold comes from current after the short, and releases it as C.
    pub fn protections(&mut self, r: &mut Regs) {
        let sc = r.rt.current_flags & current::SHORT_CIRCUIT != 0;
        if sc && !self.sc_seen {
            self.sc_hold = SC_HOLD_TICKS;
        } else {
            self.sc_hold = self.sc_hold.saturating_sub(1);
        }
        // 0x0800E328
        self.charge_oc(r); // 0x0800E050
        self.discharge_oc(r); // 0x0800E418
        self.sc_seen = r.rt.current_flags & current::SHORT_CIRCUIT != 0;
        self.secondary_oc_locks(r); // 0x08019D14
        self.short_circuit_lock(r); // 0x08019DCC
        // The SOC part (0x0800D83C -> 0x0800F184) is its own step,
        // `Alarms::soc`, after the cells-full checks and the discharge
        // counter, as in C.
    }

    /// A short circuit within its hold ([`CurrentState::protections`]).
    fn short_held(&self, flags: u16) -> bool {
        self.sc_hold != 0 && flags & current::SHORT_CIRCUIT != 0
    }

    /// C 0x0800E050: charge OC protection, charge-side auto-release and
    /// the current-limit flag.
    fn charge_oc(&mut self, r: &mut Regs) {
        let enabled = r.cfg.current_switches;
        let current_a = r.rt.filtered_current_a;

        // 0x0800E062..0x0800E0A0: charge OC protection, 0x64 bit1 (cfg+0xD8
        // bit1), after cfg+0x30 + 1 ticks at >= cfg+0x2E. Falling current does
        // not clear it: only the auto-release below does.
        if enabled & switches::current::CHARGE_OVER_CURRENT != 0 {
            if current_a >= r.cfg.charge_oc_a {
                if r.cfg.charge_oc_delay_ticks > self.coc_delay {
                    self.coc_delay += 1;
                } else {
                    self.coc_delay = 0;
                    r.rt.current_flags |= current::CHARGE_OVER_CURRENT;
                }
            } else {
                self.coc_delay = 0;
            }
        } else {
            r.rt.current_flags &= !current::CHARGE_OVER_CURRENT;
        }

        // 0x0800E0A0..0x0800E0E4: while a charge OC protection (0x64 bit1,
        // secondary bit2) is active, the discharge ones (bits 4-6) and their
        // release counts are cleared; after cfg+0x46 + 1 ticks bits 1/2 are
        // released, and a secondary charge OC release is counted.
        let p = r.rt.current_flags;
        if p & CHARGE_OC_BITS != 0 {
            // A held short stays, with its release count (not in C).
            let held = self.short_held(p);
            let keep = if held { current::SHORT_CIRCUIT } else { 0 };
            let p = p & !(DISCHARGE_OC_BITS & !keep);
            r.rt.current_flags = p;
            self.sdoc_count = 0;
            if !held {
                self.sc_count = 0;
            }
            if r.cfg.oc_release_delay_ticks > self.chg_release {
                self.chg_release += 1;
            } else {
                if p & current::CHARGE_OVER_CURRENT_SECONDARY != 0 {
                    self.scoc_count = self.scoc_count.wrapping_add(1);
                }
                self.chg_release = 0;
                r.rt.current_flags = p & !CHARGE_OC_BITS;
            }
        } else {
            self.chg_release = 0;
        }

        // 0x0800E0E4..0x0800E100: discharge current seen (runtime+0x6F bit0):
        // release charge OC, secondary charge OC and its lock (0x65 bit2).
        if r.rt.direction_flags & direction::DISCHARGE != 0 {
            self.chg_release = 0;
            r.rt.current_flags &= !(CHARGE_OC_BITS | current::CHARGE_OVER_CURRENT_SECONDARY_LOCK);
        }

        // 0x0800E100..0x0800E160: current-limit flag (0x200000F2 bit0), with
        // cfg+0xDA bit7, runtime+0x6A bit3 clear and charge not forced off
        // (runtime+0x67 bit4): after cfg+0x4E + 1 ticks at >= cfg+0x4C.
        // Falling current does not clear it.
        if r.cfg.function_switches & switches::function::PASSIVE_LIMITER != 0 && r.rt.request_flags & request::LIMITER_OFF == 0 && r.rt.mosfet_flags & mosfet::CHARGE_FORCED_OFF == 0 {
            if current_a >= r.cfg.limiter_current_a {
                if r.cfg.limiter_delay_ticks > self.limit_delay {
                    self.limit_delay += 1;
                } else {
                    self.limit_delay = 0;
                    self.limit_flags |= LIMIT_FROM_ALARM;
                }
            } else {
                self.limit_delay = 0;
            }
        } else {
            self.limit_flags &= !LIMIT_FROM_ALARM;
            self.limit_delay = 0;
        }
    }

    /// C 0x0800E418: discharge OC protection and discharge-side auto-release.
    fn discharge_oc(&mut self, r: &mut Regs) {
        // 0x0800E42A..0x0800E466: discharge OC protection, 0x64 bit4 (cfg+0xD8
        // bit4), after cfg+0x3C + 1 ticks at <= cfg+0x3A (negative).
        if r.cfg.current_switches & switches::current::DISCHARGE_OVER_CURRENT != 0 {
            if r.rt.filtered_current_a <= r.cfg.discharge_oc_a {
                if r.cfg.discharge_oc_delay_ticks > self.doc_delay {
                    self.doc_delay += 1;
                } else {
                    self.doc_delay = 0;
                    r.rt.current_flags |= current::DISCHARGE_OVER_CURRENT;
                }
            } else {
                self.doc_delay = 0;
            }
        } else {
            r.rt.current_flags &= !current::DISCHARGE_OVER_CURRENT;
        }

        // 0x0800E466..0x0800E4B4: while a discharge-side protection (0x64
        // bits 4-6) is active, the charge ones (bits 1/2) and the secondary
        // charge OC count are cleared; after cfg+0x46 + 1 ticks bits 4-6 are
        // released and short-circuit / secondary discharge OC releases counted.
        let p = r.rt.current_flags;
        if p & DISCHARGE_OC_BITS != 0 {
            let p = p & !CHARGE_OC_BITS;
            r.rt.current_flags = p;
            self.scoc_count = 0;
            if r.cfg.oc_release_delay_ticks > self.dchg_release {
                self.dchg_release += 1;
            } else {
                if p & current::SHORT_CIRCUIT != 0 {
                    self.sc_count = self.sc_count.wrapping_add(1);
                }
                if p & current::DISCHARGE_OVER_CURRENT_SECONDARY != 0 {
                    self.sdoc_count = self.sdoc_count.wrapping_add(1);
                }
                self.dchg_release = 0;
                r.rt.current_flags = p & !DISCHARGE_OC_BITS;
            }
        } else {
            self.dchg_release = 0;
        }

        // 0x0800E4B4..0x0800E4CC: charge current seen (runtime+0x6F bit1):
        // release bits 4-6 and the locks 0x65 bit0 (SC), bit1, bit3 (sec. dchg).
        // Not while a short is held (not in C, `protections`).
        if r.rt.direction_flags & direction::CHARGE != 0 && !self.short_held(r.rt.current_flags) {
            self.dchg_release = 0;
            r.rt.current_flags &= !current::DISCHARGE_PROTECTIONS;
        }
    }

    /// C 0x08019D14: secondary discharge / charge OC locks.
    fn secondary_oc_locks(&mut self, r: &mut Regs) {
        let d9 = r.cfg.lock_switches;
        let limit = r.cfg.oc_lock_count;
        let current_flags = r.rt.current_flags;
        let mut flags = current_flags; // (packed: no reference to the field)
        // 0x08019D2C..0x08019D6E: secondary discharge OC lock, 0x65 bit3
        // (cfg+0xD9 bit3), once cfg+0x48 releases were counted.
        lock_check(
            &mut flags,
            d9 & switches::lock::DISCHARGE_OVER_CURRENT_SECONDARY_LOCK != 0,
            (&mut self.sdoc_count, &mut self.sdoc_quiet, limit),
            current_flags & current::DISCHARGE_OVER_CURRENT_SECONDARY != 0,
            current::DISCHARGE_OVER_CURRENT_SECONDARY_LOCK,
        );
        // 0x08019D6E..0x08019DBC: secondary charge OC lock, 0x65 bit2
        // (cfg+0xD9 bit2).
        lock_check(
            &mut flags,
            d9 & switches::lock::CHARGE_OVER_CURRENT_SECONDARY_LOCK != 0,
            (&mut self.scoc_count, &mut self.scoc_quiet, limit),
            current_flags & current::CHARGE_OVER_CURRENT_SECONDARY != 0,
            current::CHARGE_OVER_CURRENT_SECONDARY_LOCK,
        );
        r.rt.current_flags = flags;
    }

    /// C 0x08019DCC: short-circuit lock, 0x65 bit0 (cfg+0xD9 bit0).
    fn short_circuit_lock(&mut self, r: &mut Regs) {
        // 0x08019DE8..0x08019E22
        let mut flags = r.rt.current_flags; // (packed: no reference to the field)
        let source = flags & current::SHORT_CIRCUIT != 0;
        lock_check(
            &mut flags,
            r.cfg.lock_switches & switches::lock::SHORT_CIRCUIT_LOCK != 0,
            (&mut self.sc_count, &mut self.sc_quiet, r.cfg.oc_lock_count),
            source,
            current::SHORT_CIRCUIT_LOCK,
        );
        r.rt.current_flags = flags;
    }

    /// C 0x0800F184 (from 0x0800D83C): SOC alarm/protection, the
    /// current-direction releases of the voltage protections, and
    /// runtime+0x66 bits 0/5.
    ///
    /// C reads the SOC from the coulomb state (0x200000BA) except in the last
    /// block (runtime+0x0A); 0x0800EEF8 copies one into the other
    /// (0x0800F14A) just before, so both are runtime+0x0A here.
    ///
    /// Deliberate difference (IMPROVEMENTS.md 52): the SOC alarm and
    /// protection count as switched off until `soc_known` (`soc::system::ESTIMATED`: the SOC
    /// came from the capacity record at start, or the SOC task wrote its
    /// first estimate). Without a record rt+0x0A reads 0 for the first
    /// second, and "Under SOC protect" tripped in the start-up window.
    ///
    /// Deliberate difference (IMPROVEMENTS.md 48): a discharge current
    /// releases the cell (pack) OV protection only once the highest cell
    /// (the pack voltage) is below its protection threshold. In C it
    /// releases them every pass, and a current reading offset toward
    /// discharge kept them released while a charge current went on.
    pub fn soc(&mut self, r: &mut Regs, soc_known: bool) {
        let da = r.cfg.function_switches;
        let charging = r.rt.current_flow & current_flow::CHARGING != 0;
        let soc = r.rt.soc_permille as u16;

        // 0x0800F19A..0x0800F1D4: SOC alarm, 0x66 bit2 (cfg+0xDA bit0).
        // Charging releases it first.
        let on = da & switches::function::SOC_LOW_ALARM != 0 && soc_known;
        let (set, rel) = (!charging && soc < r.cfg.soc_low_alarm, charging || soc > r.cfg.soc_low_alarm_release);
        super::hysteresis(&mut r.rt.soc_balance_flags, soc_balance::SOC_LOW, on, set, rel);

        // 0x0800F1D4..0x0800F226: SOC protection, 0x66 bit3 (cfg+0xDA bit5).
        let on = da & switches::function::SOC_LOW_PROTECTION != 0 && soc_known;
        let (set, rel) =
            (!charging && soc < r.cfg.soc_low_protection, charging || soc > r.cfg.soc_low_protection_release);
        super::hysteresis(&mut r.rt.soc_balance_flags, soc_balance::SOC_LOW_PROTECTION, on, set, rel);

        // 0x0800F226..0x0800F266: a charge current (runtime+0x6F bit1)
        // releases the UV protections (0x61 bits 3/7) and 0x66 bit1; else a
        // discharge current (bit0) releases the OV ones (0x61 bits 1/5;
        // here only below their thresholds) and 0x66 bit0.
        let dir = r.rt.direction_flags;
        if dir & direction::CHARGE != 0 {
            r.rt.voltage_flags.set_bits(voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE, false);
            r.rt.soc_balance_flags.set_bits(soc_balance::SOC_FORCED_EMPTY, false);
        } else if dir & direction::DISCHARGE != 0 {
            // Not in C: only once below the protection threshold (above).
            let mut ov = 0;
            if r.rt.max_cell_voltage < r.cfg.cell_ov_protection_mv {
                ov |= voltage::CELL_OVER_VOLTAGE;
            }
            if r.rt.pack_voltage < r.cfg.pack_ov_protection_10mv {
                ov |= voltage::PACK_OVER_VOLTAGE;
            }
            r.rt.voltage_flags.set_bits(ov, false);
            r.rt.soc_balance_flags.set_bits(soc_balance::SOC_FORCED_FULL, false);
        }

        // 0x0800F266..0x0800F294: 0x66 bit0 (set by 0x0800EEF8 at OV) drops
        // below SOC cfg+0xA6; with cfg+0xDA bit1 the OV protections go too.
        let soc_full = r.cfg.full_release_soc;
        if r.rt.soc_balance_flags & soc_balance::SOC_FORCED_FULL != 0 && soc < soc_full {
            r.rt.soc_balance_flags.set_bits(soc_balance::SOC_FORCED_FULL, false);
            if da & switches::function::INTERMITTENT_CHARGE != 0 {
                r.rt.voltage_flags.set_bits(voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE, false);
            }
        }

        // 0x0800F294..0x0800F2C4: 0x66 bit5 set by an OV protection, cleared
        // below SOC cfg+0xA6.
        if r.rt.soc_balance_flags & soc_balance::OVER_VOLTAGE_SEEN != 0 {
            if (r.rt.soc_permille as u16) < soc_full {
                r.rt.soc_balance_flags.set_bits(soc_balance::OVER_VOLTAGE_SEEN, false);
            }
        } else if r.rt.voltage_flags & (voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE) != 0 {
            r.rt.soc_balance_flags.set_bits(soc_balance::OVER_VOLTAGE_SEEN, true);
        }
    }

    /// Failure checks, head of C 0x0800D0E0 (0x0800D0E0..0x0800D2B8):
    /// runtime+0x69 bits 0-4, switched by cfg+0xDD. Each sets after 51
    /// ticks of its condition. C has no code for bit5 (break line) or bit6
    /// (key failure). Bit7 (aerosol) is the tail, `crate::protection::aerosol`.
    ///
    /// Not in C (IMPROVEMENTS.md 49): bit5, "break line", for a cell
    /// reading that is frozen ([`STUCK_MOVE_MV`]), with its switch
    /// (cfg+0xDD bit5, on in the factory and development configs) and the
    /// same delay. Like every failure it opens both MOSFETs and sets CCL and
    /// DCL to 0. It holds until that cell's reading changes.
    pub fn failures(&mut self, r: &mut Regs) {
        use crate::config::switches::failure as switch;
        let switches = r.cfg.failure_switches;
        let on = |s: u8| switches & s != 0;

        // Cell difference, bit4 (0x0800D0F2..0x0800D150): runtime+0x77 =
        // max - min cell (mV), latched above cfg+0x26, released below
        // cfg+0x28; the latch only moves while the switch is on.
        if on(switch::CELL_DIFFERENCE) {
            let diff = r.rt.cell_voltage_diff_mv;
            if diff > r.cfg.cell_diff_failure_mv {
                self.diff_latch = true;
            } else if diff < r.cfg.cell_diff_failure_release_mv {
                self.diff_latch = false;
            }
        }
        let latched = self.diff_latch;
        failure_check(r, &mut self.diff_delay, on(switch::CELL_DIFFERENCE), latched, true, failure::CELL_DIFFERENCE);

        // NTC, bit0 (0x0800D150..0x0800D1A2): any sensor in the
        // out-of-range bitmap runtime+0x75 (0x0800D9C0).
        let ntc = r.rt.ntc_fault_map != 0;
        failure_check(r, &mut self.ntc_delay, on(switch::NTC), ntc, true, failure::NTC);

        let mos = r.rt.mosfet_flags;
        let discharging = r.rt.pack_state & state::DISCHARGING != 0;
        let charging = r.rt.pack_state & state::CHARGING != 0;

        // Discharge MOSFET, bit3 (0x0800D1A2..0x0800D20A): discharging with
        // the discharge MOSFET (runtime+0x67 bit0) off, or the lowest cell
        // below cfg+0x24. Cleared only outside the discharging state.
        let fault = (mos & mosfet::DISCHARGE_FET == 0 && discharging)
            || r.rt.min_cell_voltage < r.cfg.cell_uv_failure_mv;
        failure_check(r, &mut self.dchg_mos_delay, on(switch::DISCHARGE_MOSFET), fault, !discharging, failure::DISCHARGE_MOSFET);

        // Charge MOSFET, bit2 (0x0800D20A..0x0800D26E): the charge MOSFET
        // (runtime+0x67 bit1, or bit2 through the limiter) off while charging
        // or with the highest cell above cfg+0x1A + 100 mV. Cleared only
        // outside the charging state.
        let fault = mos & (mosfet::CHARGE_FET | mosfet::LIMITER_FET) == 0
            && (charging || r.rt.max_cell_voltage as u32 > r.cfg.cell_ov_protection_mv as u32 + 100);
        failure_check(r, &mut self.chg_mos_delay, on(switch::CHARGE_MOSFET), fault, !charging, failure::CHARGE_MOSFET);

        // AFE, bit1 (0x0800D26E..0x0800D2B8): the AFE fault flag
        // runtime+0xDC bit4 (`measure::afe_task`).
        let afe = r.rt.task_flags & task::AFE_FAULT != 0;
        failure_check(r, &mut self.afe_delay, on(switch::AFE), afe, true, failure::AFE);

        // Break line, bit5 (not in C): a frozen cell reading.
        self.stuck_cells(r);
        let stuck = self.stuck != 0;
        failure_check(r, &mut self.stuck_delay, on(switch::WIRE_BREAK), stuck, true, failure::WIRE_BREAK);
    }

    /// The frozen-reading check ([`STUCK_MOVE_MV`], [`STUCK_CHARGE_PERCENT`])
    /// on the configured cells' raw readings (rt+0x9E). The charge counts
    /// only while some cell's reading changed in the last second: not while
    /// the AFE is not read (its own watch handles that).
    fn stuck_cells(&mut self, r: &Regs) {
        let raw = r.rt.raw_cell_voltages;
        let n = (r.cfg.cells_in_series as usize).min(raw.len());
        let changed = (0..n).any(|k| raw[k] != self.stuck_mv[k]);
        self.quiet_passes = if changed { 0 } else { self.quiet_passes.saturating_add(1) };
        let i = r.rt.filtered_current_10ma;
        if self.quiet_passes <= 10 && i.unsigned_abs() >= STUCK_MIN_CURRENT_10MA as u16 {
            // 10 mA for 100 ms = 1 mA s.
            self.charge_mas = self.charge_mas.wrapping_add(i as i32);
        }
        // Rated capacity (Ah x 100: 36 000 mA s each) x the percentage.
        let limit = r.cfg.rated_capacity_ah100 as i32 * 360 * STUCK_CHARGE_PERCENT;
        // The median (upper of the two middle values), insertion sort.
        let mut v = raw;
        for i in 1..n {
            let mut j = i;
            while j > 0 && v[j - 1] > v[j] {
                v.swap(j - 1, j);
                j -= 1;
            }
        }
        let median = v[n / 2];
        for k in 0..raw.len() {
            if k >= n || raw[k] != self.stuck_mv[k] {
                self.stuck_mv[k] = raw[k];
                self.stuck_median[k] = median;
                self.stuck_q[k] = self.charge_mas;
                self.stuck &= !(1 << k);
            } else if median.abs_diff(self.stuck_median[k]) >= STUCK_MOVE_MV
                || (limit > 0 && self.charge_mas.wrapping_sub(self.stuck_q[k]).unsigned_abs() >= limit as u32)
            {
                self.stuck |= 1 << k;
            }
        }
    }
}


/// One failure check of C 0x0800D0E0, the same for every failure bit:
/// with its switch on, `fault` true for more than FAIL_DELAY passes sets
/// `bit` in runtime+0x69 (and the count starts again); `fault` false resets
/// the count and clears the bit when `clear` allows; with the switch off,
/// count 0 and bit clear.
fn failure_check(r: &mut Regs, delay: &mut u8, switch_on: bool, fault: bool, clear: bool, bit: u8) {
    if !switch_on {
        *delay = 0;
        r.rt.failure_flags.set_bits(bit, false);
    } else if fault {
        if *delay < FAIL_DELAY {
            *delay += 1;
        } else {
            *delay = 0;
            r.rt.failure_flags.set_bits(bit, true);
        }
    } else {
        *delay = 0;
        if clear {
            r.rt.failure_flags.set_bits(bit, false);
        }
    }
}


#[cfg(test)]
mod tests {
    use super::super::test_util::structs;
    use super::*;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    fn alarms(s: &mut CurrentState, rt: &mut BmsRuntimeState, cfg: &BmsConfig, n: u32) {
        for _ in 0..n {
            s.alarms(&mut Regs { rt: &mut *rt, cfg });
        }
    }
    /// The protection pass: the current protections, then the SOC step.
    fn prot(s: &mut CurrentState, rt: &mut BmsRuntimeState, cfg: &BmsConfig, n: u32) {
        for _ in 0..n {
            s.protections(&mut Regs { rt: &mut *rt, cfg });
            s.soc(&mut Regs { rt: &mut *rt, cfg }, true);
        }
    }
    fn fail(s: &mut CurrentState, rt: &mut BmsRuntimeState, cfg: &BmsConfig, n: u32) {
        for _ in 0..n {
            s.failures(&mut Regs { rt: &mut *rt, cfg });
        }
    }

    // ---- 0x0800E1D8 -------------------------------------------------------

    #[test]
    fn charge_current_alarm_hysteresis_and_switch() {
        let (mut rt, mut cfg) = structs();
        cfg.current_switches = switches::current::CHARGE_HIGH;
        cfg.charge_current_alarm_a = 1000; // set at >= 1000 A (A; only the compare matters here)
        cfg.charge_current_alarm_release_a = 950; // clear below 950 A
        let mut s = CurrentState::new();
        rt.filtered_current_a = 999;
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_HIGH, 0);
        rt.filtered_current_a = 1000; // no delay
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_HIGH, current::CHARGE_HIGH);
        rt.filtered_current_a = 950; // in the band: kept
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_HIGH, current::CHARGE_HIGH);
        rt.filtered_current_a = 949;
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_HIGH, 0);
        rt.filtered_current_a = 2000;
        cfg.current_switches = 0; // disabled: cleared
        rt.current_flags = 0x00FF;
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & 0xFF, 0xFF & !0x09);
    }

    #[test]
    fn discharge_current_alarm_uses_signed_thresholds() {
        let (mut rt, mut cfg) = structs();
        cfg.current_switches = switches::current::DISCHARGE_HIGH;
        cfg.discharge_current_alarm_a = -1000;
        cfg.discharge_current_alarm_release_a = -950;
        let mut s = CurrentState::new();
        rt.filtered_current_a = -999;
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::DISCHARGE_HIGH, 0);
        rt.filtered_current_a = -1000;
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::DISCHARGE_HIGH, current::DISCHARGE_HIGH);
        rt.filtered_current_a = -950;
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::DISCHARGE_HIGH, current::DISCHARGE_HIGH);
        rt.filtered_current_a = -949;
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::DISCHARGE_HIGH, 0);
    }

    fn hv_setup() -> (BmsRuntimeState, BmsConfig) {
        let (mut rt, mut cfg) = structs();
        cfg.lock_switches = switches::lock::FLOAT_LOCK;
        cfg.cells_in_series = 16;
        cfg.float_lock_mv = 3600;
        cfg.float_release_mv = 3400;
        cfg.discharge_current_alarm_a = -500;
        rt.pack_state = 0x02; // charging state
        rt.pack_voltage = 5000;
        rt.max_cell_voltage = 3601;
        rt.filtered_current_10ma = -501;
        (rt, cfg)
    }

    #[test]
    fn hv_flag_needs_51_ticks_and_releases_below_cfg52() {
        let (mut rt, cfg) = hv_setup();
        let mut s = CurrentState::new();
        alarms(&mut s, &mut rt, &cfg, 50);
        assert_eq!(rt.current_flags & current::FLOAT_LOCK, 0);
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::FLOAT_LOCK, current::FLOAT_LOCK);
        // Max cell below cfg+0x52 but pack still above 16 x 3400: kept.
        rt.max_cell_voltage = 3399;
        rt.pack_voltage = 54400;
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::FLOAT_LOCK, current::FLOAT_LOCK);
        rt.pack_voltage = 54399;
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::FLOAT_LOCK, 0);
    }

    #[test]
    fn hv_flag_pack_condition_current_and_interruption() {
        let (mut rt, cfg) = hv_setup();
        let mut s = CurrentState::new();
        rt.max_cell_voltage = 3600; // max cell not above
        rt.pack_voltage = 57601; // pack above 16 x 3600
        alarms(&mut s, &mut rt, &cfg, 30);
        rt.filtered_current_10ma = -500; // current not below cfg+0x38: delay reset
        alarms(&mut s, &mut rt, &cfg, 1);
        rt.filtered_current_10ma = -501;
        alarms(&mut s, &mut rt, &cfg, 50);
        assert_eq!(rt.current_flags & current::FLOAT_LOCK, 0);
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::FLOAT_LOCK, current::FLOAT_LOCK);
    }

    #[test]
    fn hv_flag_cleared_outside_charging_state_or_disabled() {
        let (mut rt, mut cfg) = hv_setup();
        let mut s = CurrentState::new();
        alarms(&mut s, &mut rt, &cfg, 51);
        assert_eq!(rt.current_flags & current::FLOAT_LOCK, current::FLOAT_LOCK);
        rt.pack_state = 0x10; // idle
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::FLOAT_LOCK, 0);
        rt.pack_state = 0x02;
        alarms(&mut s, &mut rt, &cfg, 51);
        assert_eq!(rt.current_flags & current::FLOAT_LOCK, current::FLOAT_LOCK);
        cfg.lock_switches = 0;
        alarms(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::FLOAT_LOCK, 0);
    }

    // ---- 0x0800E050 / 0x0800E418 ------------------------------------------

    #[test]
    fn charge_oc_delay_then_auto_release() {
        let (mut rt, mut cfg) = structs();
        cfg.current_switches = switches::current::CHARGE_OVER_CURRENT;
        cfg.charge_oc_a = 1500;
        cfg.charge_oc_delay_ticks = 3; // trips on the 4th tick
        cfg.oc_release_delay_ticks = 5; // released on the 6th tick of protection
        let mut s = CurrentState::new();
        rt.filtered_current_a = 1500;
        prot(&mut s, &mut rt, &cfg, 3);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT, 0);
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT, current::CHARGE_OVER_CURRENT);
        rt.filtered_current_a = 0; // current gone: stays until the release timer
        prot(&mut s, &mut rt, &cfg, 4);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT, current::CHARGE_OVER_CURRENT);
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT, 0);
    }

    #[test]
    fn charge_oc_short_overcurrent_resets_delay_and_switch_clears() {
        let (mut rt, mut cfg) = structs();
        cfg.current_switches = switches::current::CHARGE_OVER_CURRENT;
        cfg.charge_oc_a = 1500;
        cfg.charge_oc_delay_ticks = 3;
        cfg.oc_release_delay_ticks = 100;
        let mut s = CurrentState::new();
        rt.filtered_current_a = 1500;
        prot(&mut s, &mut rt, &cfg, 3);
        rt.filtered_current_a = 1499;
        prot(&mut s, &mut rt, &cfg, 1);
        rt.filtered_current_a = 1500;
        prot(&mut s, &mut rt, &cfg, 3);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT, 0);
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT, current::CHARGE_OVER_CURRENT);
        cfg.current_switches = 0;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT, 0);
    }

    #[test]
    fn discharge_oc_delay_then_auto_release() {
        let (mut rt, mut cfg) = structs();
        cfg.current_switches = switches::current::DISCHARGE_OVER_CURRENT;
        cfg.discharge_oc_a = -2000;
        cfg.discharge_oc_delay_ticks = 2;
        cfg.oc_release_delay_ticks = 0; // released on the next tick
        let mut s = CurrentState::new();
        rt.filtered_current_a = -1999;
        prot(&mut s, &mut rt, &cfg, 10);
        assert_eq!(rt.current_flags & current::DISCHARGE_OVER_CURRENT, 0);
        rt.filtered_current_a = -2000;
        prot(&mut s, &mut rt, &cfg, 2);
        assert_eq!(rt.current_flags & current::DISCHARGE_OVER_CURRENT, 0);
        // 3rd tick: block A sets it, block B sees it with cfg+0x46 = 0
        // (0 > 0 is false) and releases it in the same pass.
        s.discharge_oc(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!(rt.current_flags & current::DISCHARGE_OVER_CURRENT, 0);
        assert_eq!(s.doc_delay, 0);
        assert_eq!(s.dchg_release, 0);
    }

    #[test]
    fn discharge_oc_holds_for_release_time() {
        let (mut rt, mut cfg) = structs();
        cfg.current_switches = switches::current::DISCHARGE_OVER_CURRENT;
        cfg.discharge_oc_a = -2000;
        cfg.discharge_oc_delay_ticks = 0;
        cfg.oc_release_delay_ticks = 2;
        let mut s = CurrentState::new();
        rt.filtered_current_a = -2000;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::DISCHARGE_OVER_CURRENT, current::DISCHARGE_OVER_CURRENT);
        rt.filtered_current_a = 0;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::DISCHARGE_OVER_CURRENT, current::DISCHARGE_OVER_CURRENT);
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::DISCHARGE_OVER_CURRENT, 0);
    }

    #[test]
    fn charge_and_discharge_protections_exclude_each_other() {
        let (mut rt, mut cfg) = structs();
        cfg.oc_release_delay_ticks = 100;
        let mut s = CurrentState::new();
        // Secondary charge OC (bit2: not cleared by the cfg+0xD8 switches)
        // plus the discharge-side bits 5/6.
        rt.current_flags = current::CHARGE_OVER_CURRENT_SECONDARY | 0x60;
        s.sc_seen = true; // a short past its hold: C's release
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & 0xFF, current::CHARGE_OVER_CURRENT_SECONDARY);
        rt.current_flags = current::DISCHARGE_OVER_CURRENT_SECONDARY | current::SHORT_CIRCUIT;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & 0xFF, current::DISCHARGE_OVER_CURRENT_SECONDARY | current::SHORT_CIRCUIT);
    }

    #[test]
    fn current_direction_releases_other_side() {
        let (mut rt, mut cfg) = structs();
        cfg.oc_release_delay_ticks = 100;
        cfg.lock_switches = switches::lock::SHORT_CIRCUIT_LOCK | switches::lock::CHARGE_OVER_CURRENT_SECONDARY_LOCK | switches::lock::DISCHARGE_OVER_CURRENT_SECONDARY_LOCK; // lock switches on, so they keep the lock bits ...
        cfg.oc_lock_count = 0xFFFF; // ... without setting new ones
        let mut s = CurrentState::new();
        // Discharge current seen: charge OC, secondary charge OC and its lock go.
        rt.current_flags = 0x0F00 | current::CHARGE_OVER_CURRENT | current::CHARGE_OVER_CURRENT_SECONDARY;
        rt.direction_flags = direction::DISCHARGE;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!({ rt.current_flags }, current::SHORT_CIRCUIT_LOCK | current::REVERSE_CURRENT | current::DISCHARGE_OVER_CURRENT_SECONDARY_LOCK);
        // Charge current seen: discharge-side bits and locks 0/1/3 go.
        rt.current_flags = 0x0F00 | current::DISCHARGE_OVER_CURRENT_SECONDARY | current::SHORT_CIRCUIT;
        rt.direction_flags = direction::CHARGE;
        s.sc_seen = true; // a short past its hold: C's release
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!({ rt.current_flags }, current::CHARGE_OVER_CURRENT_SECONDARY_LOCK);
    }

    /// Not in C: a short that appears while the charge direction (or a
    /// charge OC protection) is still set from before it is not released by
    /// them for SC_HOLD_TICKS passes; its own timer releases it and counts,
    /// so the lock builds. After the hold, a charge direction still set
    /// releases it as C.
    #[test]
    fn new_short_is_held_against_the_charge_side() {
        let (mut rt, mut cfg) = structs();
        cfg.oc_release_delay_ticks = 2;
        cfg.lock_switches = switches::lock::SHORT_CIRCUIT_LOCK;
        cfg.oc_lock_count = 3;
        let mut s = CurrentState::new();
        rt.direction_flags = direction::CHARGE; // the 2 s mean, from before
        for n in 1..=3 {
            rt.current_flags |= current::SHORT_CIRCUIT; // the precharge saw it
            prot(&mut s, &mut rt, &cfg, 1);
            assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, current::SHORT_CIRCUIT, "short {n} held");
            prot(&mut s, &mut rt, &cfg, 2);
            assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, 0, "short {n}: its timer released it");
        }
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT_LOCK, current::SHORT_CIRCUIT_LOCK, "third release: locked");
        // The lock is not a new short: the charge direction releases it (C).
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT_LOCK, 0);

        // A charge OC protection from before does not clear a new short either.
        let mut s = CurrentState::new();
        rt.direction_flags = 0;
        cfg.oc_release_delay_ticks = 100;
        rt.current_flags = current::CHARGE_OVER_CURRENT_SECONDARY | current::SHORT_CIRCUIT;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & 0xFF, current::SHORT_CIRCUIT, "held; the charge OC goes (C 0x0800E470)");

        // Still charging after the hold: current after the short, released.
        let mut s = CurrentState::new();
        rt.direction_flags = direction::CHARGE;
        rt.current_flags = current::SHORT_CIRCUIT;
        prot(&mut s, &mut rt, &cfg, SC_HOLD_TICKS as u32);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, current::SHORT_CIRCUIT);
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, 0, "released after the hold");
    }

    #[test]
    fn current_limit_flag_delay_latch_and_conditions() {
        let (mut rt, mut cfg) = structs();
        cfg.function_switches = switches::function::PASSIVE_LIMITER;
        cfg.limiter_current_a = 500;
        cfg.limiter_delay_ticks = 2;
        let mut s = CurrentState::new();
        rt.filtered_current_a = 500;
        prot(&mut s, &mut rt, &cfg, 2);
        assert_eq!(s.limit_flags & 1, 0);
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(s.limit_flags & 1, 1);
        rt.filtered_current_a = 0; // not cleared by a low current
        prot(&mut s, &mut rt, &cfg, 5);
        assert_eq!(s.limit_flags & 1, 1);
        rt.mosfet_flags = mosfet::CHARGE_FORCED_OFF; // charge forced off
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(s.limit_flags & 1, 0);
        rt.mosfet_flags = 0;
        rt.request_flags = request::LIMITER_OFF;
        rt.filtered_current_a = 500;
        prot(&mut s, &mut rt, &cfg, 10);
        assert_eq!(s.limit_flags & 1, 0);
    }

    // ---- 0x08019D14 / 0x08019DCC ------------------------------------------

    #[test]
    fn secondary_charge_oc_lock_after_cfg48_releases() {
        let (mut rt, mut cfg) = structs();
        cfg.lock_switches = switches::lock::CHARGE_OVER_CURRENT_SECONDARY_LOCK;
        cfg.oc_lock_count = 2;
        cfg.oc_release_delay_ticks = 0;
        let mut s = CurrentState::new();
        rt.current_flags = current::CHARGE_OVER_CURRENT_SECONDARY; // set by the fast routine
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT_SECONDARY, 0); // auto-released
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT_SECONDARY_LOCK, 0);
        prot(&mut s, &mut rt, &cfg, 299);
        rt.current_flags = current::CHARGE_OVER_CURRENT_SECONDARY;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT_SECONDARY_LOCK, current::CHARGE_OVER_CURRENT_SECONDARY_LOCK); // 2nd release: locked
        prot(&mut s, &mut rt, &cfg, 1000); // lock stays
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT_SECONDARY_LOCK, current::CHARGE_OVER_CURRENT_SECONDARY_LOCK);
        rt.direction_flags = direction::DISCHARGE; // released by a discharge current
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT_SECONDARY_LOCK, 0);
    }

    #[test]
    fn secondary_charge_oc_count_forgotten_after_30_s() {
        let (mut rt, mut cfg) = structs();
        cfg.lock_switches = switches::lock::CHARGE_OVER_CURRENT_SECONDARY_LOCK;
        cfg.oc_lock_count = 2;
        let mut s = CurrentState::new();
        rt.current_flags = current::CHARGE_OVER_CURRENT_SECONDARY;
        prot(&mut s, &mut rt, &cfg, 1);
        prot(&mut s, &mut rt, &cfg, 300);
        rt.current_flags = current::CHARGE_OVER_CURRENT_SECONDARY;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::CHARGE_OVER_CURRENT_SECONDARY_LOCK, 0);
    }

    #[test]
    fn secondary_discharge_oc_lock_and_switch() {
        let (mut rt, mut cfg) = structs();
        cfg.lock_switches = switches::lock::DISCHARGE_OVER_CURRENT_SECONDARY_LOCK;
        cfg.oc_lock_count = 1;
        let mut s = CurrentState::new();
        rt.current_flags = current::DISCHARGE_OVER_CURRENT_SECONDARY;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::DISCHARGE_OVER_CURRENT_SECONDARY, 0);
        assert_eq!(rt.current_flags & current::DISCHARGE_OVER_CURRENT_SECONDARY_LOCK, current::DISCHARGE_OVER_CURRENT_SECONDARY_LOCK);
        cfg.lock_switches = 0;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::DISCHARGE_OVER_CURRENT_SECONDARY_LOCK, 0);
    }

    #[test]
    fn short_circuit_lock_and_clear_by_charge_current() {
        let (mut rt, mut cfg) = structs();
        cfg.lock_switches = switches::lock::SHORT_CIRCUIT_LOCK;
        cfg.oc_lock_count = 2;
        cfg.oc_release_delay_ticks = 3;
        let mut s = CurrentState::new();
        rt.current_flags = current::SHORT_CIRCUIT;
        prot(&mut s, &mut rt, &cfg, 3);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, current::SHORT_CIRCUIT); // held for cfg+0x46 + 1 ticks
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, 0);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT_LOCK, 0);
        rt.current_flags = current::SHORT_CIRCUIT;
        prot(&mut s, &mut rt, &cfg, 4);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT_LOCK, current::SHORT_CIRCUIT_LOCK);
        rt.direction_flags = direction::CHARGE;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT_LOCK, 0);
    }

    #[test]
    fn charge_protection_resets_short_circuit_count() {
        let (mut rt, mut cfg) = structs();
        cfg.lock_switches = switches::lock::SHORT_CIRCUIT_LOCK;
        cfg.oc_lock_count = 2;
        let mut s = CurrentState::new();
        rt.current_flags = current::SHORT_CIRCUIT;
        prot(&mut s, &mut rt, &cfg, 1); // count 1
        rt.current_flags = current::CHARGE_OVER_CURRENT_SECONDARY; // secondary charge OC
        prot(&mut s, &mut rt, &cfg, 1); // E050 block B saw it: SC count 0
        rt.current_flags = current::SHORT_CIRCUIT;
        prot(&mut s, &mut rt, &cfg, 1); // count 1 again
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT_LOCK, 0);
    }

    // ---- 0x0800F184 -------------------------------------------------------

    #[test]
    fn soc_alarm_and_protection_hysteresis_charging_and_switches() {
        let (mut rt, mut cfg) = structs();
        cfg.function_switches = switches::function::SOC_LOW_ALARM | 0x20;
        cfg.soc_low_alarm = 200; // alarm below 20.0 %
        cfg.soc_low_alarm_release = 250; // cleared above 25.0 %
        cfg.soc_low_protection = 100;
        cfg.soc_low_protection_release = 150;
        let mut s = CurrentState::new();
        rt.soc_permille = 99;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.soc_balance_flags & (soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION), soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION);
        rt.soc_permille = 150; // prot kept at the release value, alarm kept
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.soc_balance_flags & (soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION), soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION);
        rt.soc_permille = 151;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.soc_balance_flags & (soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION), soc_balance::SOC_LOW);
        rt.soc_permille = 251;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.soc_balance_flags & (soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION), 0);
        // Charging clears both even at a low SOC.
        rt.soc_permille = 0;
        rt.current_flow = current_flow::CHARGING;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.soc_balance_flags & (soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION), 0);
        rt.current_flow = current_flow::DISCHARGING; // discharging: set again
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.soc_balance_flags & (soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION), soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION);
        cfg.function_switches = 0;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.soc_balance_flags & (soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION), 0);
    }

    #[test]
    fn current_direction_releases_voltage_protections() {
        let (mut rt, cfg) = structs();
        let mut s = CurrentState::new();
        rt.soc_permille = 1000;
        rt.voltage_flags = 0xFF;
        rt.soc_balance_flags = soc_balance::SOC_FORCED_FULL | soc_balance::SOC_FORCED_EMPTY;
        rt.direction_flags = direction::DISCHARGE | direction::CHARGE; // bit1 wins
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.voltage_flags, 0x77);
        assert_eq!(rt.soc_balance_flags & (soc_balance::SOC_FORCED_FULL | soc_balance::SOC_FORCED_EMPTY), soc_balance::SOC_FORCED_FULL);
        rt.voltage_flags = 0xFF;
        rt.direction_flags = direction::DISCHARGE;
        // Not in C (IMPROVEMENTS.md 48): the OV protections go only once
        // below their thresholds; the zeroed config's are 0, so first not.
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.voltage_flags, 0xFF);
        assert_eq!(rt.soc_balance_flags & soc_balance::SOC_FORCED_FULL, 0);
        let mut cfg = cfg;
        cfg.cell_ov_protection_mv = 3650;
        cfg.pack_ov_protection_10mv = 5760;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.voltage_flags, 0xDD);
    }

    /// A discharge current releases the cell OV protection only with the
    /// highest cell below the threshold, the pack OV one only with the pack
    /// below its own; a charge going on under a current reading offset
    /// toward discharge keeps both.
    #[test]
    fn discharge_releases_over_voltage_only_below_the_threshold() {
        let (mut rt, mut cfg) = structs();
        cfg.cell_ov_protection_mv = 3600;
        cfg.pack_ov_protection_10mv = 5760;
        let mut s = CurrentState::new();
        rt.direction_flags = direction::DISCHARGE;
        let both = voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE;
        for (max_mv, pack_10mv, left) in [
            (3600, 5760, both),
            (3599, 5760, voltage::PACK_OVER_VOLTAGE),
            (3600, 5759, voltage::CELL_OVER_VOLTAGE),
            (3599, 5759, 0),
        ] {
            rt.voltage_flags = both;
            rt.max_cell_voltage = max_mv;
            rt.pack_voltage = pack_10mv;
            prot(&mut s, &mut rt, &cfg, 1);
            assert_eq!(rt.voltage_flags, left, "{max_mv} mV, {pack_10mv} x 10 mV");
        }
    }

    /// The SOC alarm and protection wait for the first SOC estimate
    /// (`soc::system::ESTIMATED`): the SOC reads 0 until then.
    #[test]
    fn soc_alarms_wait_for_an_estimate() {
        let (mut rt, mut cfg) = structs();
        cfg.function_switches = switches::function::SOC_LOW_ALARM | switches::function::SOC_LOW_PROTECTION;
        cfg.soc_low_alarm = 100;
        cfg.soc_low_alarm_release = 150;
        cfg.soc_low_protection = 20;
        cfg.soc_low_protection_release = 50;
        let mut s = CurrentState::new();
        rt.soc_permille = 0;
        s.soc(&mut Regs { rt: &mut rt, cfg: &cfg }, false);
        assert_eq!(rt.soc_balance_flags & (soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION), 0);
        s.soc(&mut Regs { rt: &mut rt, cfg: &cfg }, true);
        assert_eq!(rt.soc_balance_flags & (soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION), soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION);
    }

    #[test]
    fn full_flags_bit0_and_bit5_follow_soc() {
        let (mut rt, mut cfg) = structs();
        cfg.full_release_soc = 950;
        let mut s = CurrentState::new();
        rt.soc_permille = 1000;
        rt.voltage_flags = voltage::CELL_OVER_VOLTAGE; // cell OV prot
        rt.soc_balance_flags = soc_balance::SOC_FORCED_FULL; // set by 0x0800EEF8
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.soc_balance_flags, soc_balance::SOC_FORCED_FULL | soc_balance::OVER_VOLTAGE_SEEN);
        rt.voltage_flags = 0;
        rt.soc_permille = 950; // not below cfg+0xA6
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.soc_balance_flags, soc_balance::SOC_FORCED_FULL | soc_balance::OVER_VOLTAGE_SEEN);
        rt.soc_permille = 949;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.soc_balance_flags, 0);
        // With cfg+0xDA bit1 the bit0 drop also releases the OV protections.
        cfg.function_switches = switches::function::INTERMITTENT_CHARGE;
        rt.voltage_flags = voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE;
        rt.soc_balance_flags = soc_balance::SOC_FORCED_FULL;
        prot(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.voltage_flags, 0);
        assert_eq!(rt.soc_balance_flags & soc_balance::SOC_FORCED_FULL, 0);
    }

    // ---- 0x0800D0E0 head --------------------------------------------------

    #[test]
    fn cell_diff_failure_latch_delay_and_release() {
        let (mut rt, mut cfg) = structs();
        cfg.failure_switches = switches::failure::CELL_DIFFERENCE;
        cfg.cell_diff_failure_mv = 500;
        cfg.cell_diff_failure_release_mv = 300;
        let mut s = CurrentState::new();
        rt.failure_flags = failure::AEROSOL; // aerosol bit untouched
        rt.cell_voltage_diff_mv = 501;
        fail(&mut s, &mut rt, &cfg, 50);
        assert_eq!(rt.failure_flags, failure::AEROSOL);
        rt.cell_voltage_diff_mv = 400; // in the band: latch holds, delay runs on
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, failure::CELL_DIFFERENCE | failure::AEROSOL);
        fail(&mut s, &mut rt, &cfg, 100);
        assert_eq!(rt.failure_flags, failure::CELL_DIFFERENCE | failure::AEROSOL);
        rt.cell_voltage_diff_mv = 299;
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, failure::AEROSOL);
        rt.cell_voltage_diff_mv = 600;
        fail(&mut s, &mut rt, &cfg, 51);
        assert_eq!(rt.failure_flags, failure::CELL_DIFFERENCE | failure::AEROSOL);
        cfg.failure_switches = 0;
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, failure::AEROSOL);
    }

    #[test]
    fn ntc_and_afe_failures() {
        let (mut rt, mut cfg) = structs();
        cfg.failure_switches = switches::failure::NTC | 0x02;
        let mut s = CurrentState::new();
        rt.ntc_fault_map = 0x0200; // ambient NTC out of range
        rt.task_flags = task::AFE_FAULT; // AFE error
        fail(&mut s, &mut rt, &cfg, 50);
        assert_eq!(rt.failure_flags, 0);
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, failure::NTC | failure::AFE);
        rt.ntc_fault_map = 0;
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, failure::AFE);
        rt.task_flags = 0;
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, 0);
        rt.task_flags = task::AFE_FAULT;
        cfg.failure_switches = switches::failure::NTC; // AFE check off
        fail(&mut s, &mut rt, &cfg, 100);
        assert_eq!(rt.failure_flags, 0);
    }

    #[test]
    fn discharge_mosfet_failure_clears_only_outside_discharging() {
        let (mut rt, mut cfg) = structs();
        cfg.failure_switches = switches::failure::DISCHARGE_MOSFET;
        cfg.cell_uv_failure_mv = 2500;
        rt.min_cell_voltage = 3200;
        let mut s = CurrentState::new();
        rt.pack_state = 0x01; // discharging ...
        rt.mosfet_flags = 0x00; // ... with the discharge MOSFET off
        fail(&mut s, &mut rt, &cfg, 50);
        assert_eq!(rt.failure_flags, 0);
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, failure::DISCHARGE_MOSFET);
        rt.mosfet_flags = mosfet::DISCHARGE_FET; // MOSFET on, still discharging: kept
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, failure::DISCHARGE_MOSFET);
        rt.pack_state = 0x10;
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, 0);
        // Min cell below cfg+0x24 counts too, in any state.
        rt.min_cell_voltage = 2499;
        fail(&mut s, &mut rt, &cfg, 51);
        assert_eq!(rt.failure_flags, failure::DISCHARGE_MOSFET);
    }

    #[test]
    fn charge_mosfet_failure() {
        let (mut rt, mut cfg) = structs();
        cfg.failure_switches = switches::failure::CHARGE_MOSFET;
        cfg.cell_ov_protection_mv = 3650;
        rt.max_cell_voltage = 3750; // = cfg+0x1A + 100: not above
        let mut s = CurrentState::new();
        rt.pack_state = 0x10;
        fail(&mut s, &mut rt, &cfg, 100);
        assert_eq!(rt.failure_flags, 0);
        rt.max_cell_voltage = 3751;
        fail(&mut s, &mut rt, &cfg, 51);
        assert_eq!(rt.failure_flags, failure::CHARGE_MOSFET);
        rt.max_cell_voltage = 3400;
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, 0);
        // Charging state with the charge MOSFET off; bit2 (limiter) counts as on.
        rt.pack_state = 0x02;
        rt.mosfet_flags = mosfet::LIMITER_FET;
        fail(&mut s, &mut rt, &cfg, 100);
        assert_eq!(rt.failure_flags, 0);
        rt.mosfet_flags = mosfet::DISCHARGE_FET;
        fail(&mut s, &mut rt, &cfg, 51);
        assert_eq!(rt.failure_flags, failure::CHARGE_MOSFET);
        rt.mosfet_flags = mosfet::CHARGE_FET; // on again, but still charging: kept
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, failure::CHARGE_MOSFET);
        cfg.failure_switches = 0;
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, 0);
    }

    /// Not in C (IMPROVEMENTS.md 49): a raw cell reading that stays to
    /// the mV while the median of the cells moves 20 mV sets the break-line
    /// failure after the failure delay; the reading moving again clears it.
    /// Cells that move together, cells at rest, and cells beyond the
    /// configured count never set it.
    #[test]
    fn frozen_cell_reading_is_a_break_line_failure() {
        let (mut rt, mut cfg) = structs();
        cfg.failure_switches = switches::failure::WIRE_BREAK;
        cfg.cells_in_series = 15; // cell 16 reads 0 throughout
        let mut s = CurrentState::new();
        let set = |rt: &mut BmsRuntimeState, mv: u16, stuck: Option<(usize, u16)>| {
            let mut c = [0u16; 16];
            for (k, x) in c.iter_mut().enumerate().take(15) {
                *x = mv + k as u16; // a spread, all moving together
            }
            if let Some((k, v)) = stuck {
                c[k] = v;
            }
            rt.raw_cell_voltages = c;
        };
        // At rest for a long time, then all cells moving 100 mV: nothing.
        for p in 0..600u16 {
            set(&mut rt, 3300 + if p > 300 { (p - 300) / 3 } else { 0 }, None);
            fail(&mut s, &mut rt, &cfg, 1);
            assert_eq!(rt.failure_flags, 0);
        }
        // Cell 5 frozen at 3432 while the others move: up to 19 mV nothing,
        // from 20 mV the failure after its delay (51 passes).
        let mut p = 0;
        let mut mv = 3400;
        while mv < 3419 {
            set(&mut rt, mv, Some((4, 3432)));
            fail(&mut s, &mut rt, &cfg, 1);
            mv += 1;
            p += 1;
        }
        fail(&mut s, &mut rt, &cfg, 100);
        assert_eq!(rt.failure_flags, 0, "{p} passes, 18 mV");
        set(&mut rt, 3420, Some((4, 3432)));
        fail(&mut s, &mut rt, &cfg, 50);
        assert_eq!(rt.failure_flags, 0, "the delay");
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, failure::WIRE_BREAK);
        // Held while the median comes back...
        set(&mut rt, 3400, Some((4, 3432)));
        fail(&mut s, &mut rt, &cfg, 10);
        assert_eq!(rt.failure_flags, failure::WIRE_BREAK);
        // ...cleared when the reading moves.
        set(&mut rt, 3400, Some((4, 3433)));
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.failure_flags, 0);
        // The switch off: never.
        cfg.failure_switches = 0;
        set(&mut rt, 3500, Some((4, 3433)));
        fail(&mut s, &mut rt, &cfg, 100);
        assert_eq!(rt.failure_flags, 0);
    }

    /// The other rule: a reading held while 3 % of the rated capacity
    /// flowed one way (here 3 Ah of 100 Ah at 50 A: 2160 passes), the other
    /// cells moving a mV now and then (the plateau). Not at rest, not below
    /// 2 A, not while no cell's reading changes (the AFE not read).
    #[test]
    fn frozen_cell_reading_during_a_steady_charge() {
        let (mut rt, mut cfg) = structs();
        cfg.failure_switches = switches::failure::WIRE_BREAK;
        cfg.cells_in_series = 16;
        cfg.rated_capacity_ah100 = 10_000;
        let mut s = CurrentState::new();
        let mut run = |rt: &mut BmsRuntimeState, s: &mut CurrentState, passes: u32, current_10ma: i16, wiggle: bool| {
            for p in 0..passes {
                let mut c = [3350u16; 16];
                for (k, x) in c.iter_mut().enumerate() {
                    *x += k as u16 + if wiggle { ((p + k as u32) / 7 % 2) as u16 } else { 0 };
                }
                c[4] = 3432;
                rt.raw_cell_voltages = c;
                rt.filtered_current_10ma = current_10ma;
                s.failures(&mut Regs { rt: &mut *rt, cfg: &cfg });
            }
        };
        // Below 2 A, or with no reading changing, the charge does not count.
        run(&mut rt, &mut s, 20_000, 199, true);
        run(&mut rt, &mut s, 20_000, 5000, false);
        assert_eq!(rt.failure_flags, 0);
        // 50 A: found 3 Ah after the reading's first pass (2160 passes
        // later), set after the failure delay (51 passes).
        let mut s = CurrentState::new();
        run(&mut rt, &mut s, 2160, 5000, true);
        assert_eq!(rt.failure_flags, 0);
        run(&mut rt, &mut s, 50, 5000, true);
        assert_eq!(rt.failure_flags, 0);
        run(&mut rt, &mut s, 1, 5000, true);
        assert_eq!(rt.failure_flags, failure::WIRE_BREAK);
    }

    #[test]
    fn zero_config_touches_nothing_but_own_bits() {
        let (mut rt, cfg) = structs();
        let mut s = CurrentState::new();
        rt.voltage_flags = 0x55;
        rt.temperature_flags = 0xFF;
        rt.ambient_flags = 0xFF;
        rt.failure_flags = failure::WIRE_BREAK | failure::KEY | failure::AEROSOL;
        alarms(&mut s, &mut rt, &cfg, 1);
        prot(&mut s, &mut rt, &cfg, 1);
        fail(&mut s, &mut rt, &cfg, 1);
        assert_eq!(rt.voltage_flags, 0x55);
        assert_eq!(rt.temperature_flags, 0xFF);
        assert_eq!(rt.ambient_flags, 0xFF);
        // Bit5 is OpenSeplos's frozen-reading check, switched off here.
        assert_eq!(rt.failure_flags, failure::KEY | failure::AEROSOL);
        assert_eq!({ rt.current_flags }, 0);
    }
}
