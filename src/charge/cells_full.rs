//! Cells-full latch, as C V1.43l does it: runtime+0xDE bit4.
//!
//! While the latch is set, the charge current limit is 0
//! (`derating::compute_charge_discharge_limits`, its `cells_full_latched`
//! input) and the charge voltage limit (runtime+0xDA, sent as CVL by the
//! `c-limits` build) is the pack voltage at the moment it was set. Without
//! it, the stateless derating curve gives the full current again as soon as
//! the cells relax after a full charge, and the inverter starts charging
//! again.
//!
//! **Set** ([`CellsFull::on_curve_zero`], C 0x08014B46, in the limit function
//! 0x08014AC8): when the derating curve itself gives 0 A (top cell at the
//! end of the curve, no fault forcing it), once: bit4 set, CVL = pack
//! voltage.
//!
//! **Set at rest** ([`CellsFull::rest_check`], C 0x0800CEE6..0x0800D03C,
//! every 100 ms in the SOC protection 0x0800D83C -> 0x0800EEF8): no current
//! flowing (runtime+0x8D bits 0-1 clear) and the cell sum (runtime+0x79)
//! above `cells x V` for 18000 ticks (30 min) sets the latch if the SOC is
//! below 100 %. `V` is 4000 mV for Li-ion (cfg+0x1A >= 4100), else the cell
//! high-voltage alarm cfg+0x16 when it lies in 3400..=3500 mV, else 3500 mV.
//!
//! **Release** ([`CellsFull::release_check`], every 100 ms): **as V1.5D**
//! (0x0800D40A, deliberately not V1.43l): when the top cell (runtime+0x14)
//! is below cfg+0x18 (cell OV recovery) **and** the SOC is below cfg+0xA6,
//! bit4 is cleared and CVL restored to cfg+0xCA.
//!
//! V1.43l (0x0800D03C) releases on any of: 2 min of discharge above 3 A,
//! lowest cell below 3320 mV without an OV/UV protection, or SOC below
//! cfg+0xA6. In a house with loads the first two fire within minutes, so
//! the pack charged back to the top over and over. The development pack runs
//! V1.5D since 2026-11-24, so this also keeps `c-limits` in parity with it.
//! Setting the latch is the same in V1.43l and V1.5D.
//!
//! **SOC:** C forces its coulomb SOC to 100 % when the curve gives 0
//! (0x08014B4A) and at rest to 98 % after 15 min / 100 % after 30 min
//! (0x0800CF5E, 0x0800CF8C). Rust syncs its EKF to 100 % when the latch
//! sets, by either path (`SocSystem::cells_full`, from `soc_task`); the
//! 98 % step at 15 min is not ported. Without the sync, an unbalanced pack
//! (top cell at the curve end, average below the EKF's taper anchor) kept
//! its SOC below cfg+0xA6 while latched, and 0x66 bit5 (0x0800F294)
//! flickered every tick. On 120 days of the development pack the EKF was already
//! at 100 % at 48 of 50 latch sets (99.3 % and 99.9 % at the others;
//! `cargo soc-replay`), so the sync rarely moves anything there.

use crate::config::status_bits::{current_flow, shutdown::CELLS_FULL, SetBits};
use crate::alarms::Regs;

const REST_TICKS: u16 = 18_000;


#[derive(Default)]
pub struct CellsFull {
    /// C 0x20000064 +0x1E: ticks at rest above the full voltage.
    rest_ticks: u16,
}

impl CellsFull {
    pub const fn new() -> Self {
        Self { rest_ticks: 0 }
    }

    /// C 0x08014B46: the curve gave 0 A on its own (`curve_zero`, the
    /// `cells_full` output of `compute_charge_discharge_limits`).
    pub fn on_curve_zero(&mut self, r: &mut Regs, curve_zero: bool) {
        if curve_zero {
            set_latch(r);
        }
    }

    /// C 0x0800CEE6..0x0800D03C: the latch after a long rest at full voltage.
    pub fn rest_check(&mut self, r: &mut Regs) {
        if r.rt.current_flow & current_flow::ANY != 0 {
            self.rest_ticks = 0;
            return;
        }
        let cells = r.cfg.cells_in_series as u32;
        let per_cell = if crate::charge::derating::is_li_ion(r.cfg.cell_ov_protection_mv) {
            4000
        } else {
            let alarm = r.cfg.cell_high_alarm_mv;
            if alarm.wrapping_sub(3400) <= 100 { alarm as u32 } else { 3500 }
        };
        let sum = r.rt.total_cell_voltage_mv;
        if sum <= cells * per_cell {
            self.rest_ticks = 0;
            return;
        }
        if self.rest_ticks < REST_TICKS {
            self.rest_ticks += 1; // (15 min mark: C raises SOC to 98 %, not ported)
            return;
        }
        self.rest_ticks = 0;
        if (r.rt.soc_permille as u16) < 1000 {
            set_latch(r); // (and C sets SOC to 100 %, not ported)
        }
    }

    /// V1.5D 0x0800D40A: release (see the module docs for V1.43l).
    pub fn release_check(&mut self, r: &mut Regs) {
        if r.rt.shutdown_flags & CELLS_FULL == 0 {
            return;
        }
        if r.rt.max_cell_voltage < r.cfg.cell_ov_protection_release_mv && (r.rt.soc_permille as u16) < r.cfg.full_release_soc {
            r.rt.charge_voltage_limit_10mv = r.cfg.charge_request_voltage_10mv;
            r.rt.shutdown_flags.set_bits(CELLS_FULL, false);
        }
    }
}

/// Set the latch once; CVL = pack voltage at that moment.
fn set_latch(r: &mut Regs) {
    if r.rt.shutdown_flags & CELLS_FULL == 0 {
        r.rt.shutdown_flags.set_bits(CELLS_FULL, true);
        r.rt.charge_voltage_limit_10mv = r.rt.pack_voltage;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::alarms::test_util::structs;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    /// 16S LFP, cell OV 3600 / recovery 3500, high alarm 3550, release SOC
    /// 96 %, CVL 57.6 V (the development pack's config).
    fn setup() -> (BmsRuntimeState, BmsConfig) {
        let (mut rt, mut cfg) = structs();
        cfg.cells_in_series = 16;
        cfg.cell_ov_protection_release_mv = 3500;
        cfg.cell_ov_protection_mv = 3600;
        cfg.cell_high_alarm_mv = 3550;
        cfg.full_release_soc = 960;
        cfg.charge_request_voltage_10mv = 5760;
        rt.pack_voltage = 5650;
        rt.charge_voltage_limit_10mv = 5760;
        rt.soc_permille = 990;
        rt.max_cell_voltage = 3540;
        rt.min_cell_voltage = 3500;
        (rt, cfg)
    }

    #[test]
    fn curve_zero_sets_once_and_freezes_cvl() {
        let (mut rt, cfg) = setup();
        let mut c = CellsFull::new();
        c.on_curve_zero(&mut Regs { rt: &mut rt, cfg: &cfg }, true);
        assert_eq!(rt.shutdown_flags & CELLS_FULL, CELLS_FULL);
        assert_eq!({ rt.charge_voltage_limit_10mv }, 5650);
        // A later call does not move the CVL again.
        rt.pack_voltage = 5400;
        c.on_curve_zero(&mut Regs { rt: &mut rt, cfg: &cfg }, true);
        assert_eq!({ rt.charge_voltage_limit_10mv }, 5650);
    }

    fn release(c: &mut CellsFull, rt: &mut BmsRuntimeState, cfg: &BmsConfig, ticks: u32) {
        for _ in 0..ticks {
            c.release_check(&mut Regs { rt: &mut *rt, cfg });
        }
    }

    #[test]
    fn release_needs_low_top_cell_and_low_soc() {
        let (mut rt, cfg) = setup();
        let mut c = CellsFull::new();
        c.on_curve_zero(&mut Regs { rt: &mut rt, cfg: &cfg }, true);
        // SOC below 96 % but the top cell still at 3540 mV: held.
        rt.soc_permille = 950;
        release(&mut c, &mut rt, &cfg, 10);
        assert_eq!(rt.shutdown_flags & CELLS_FULL, CELLS_FULL);
        // Top cell below 3500 mV but SOC 96.0 %: held.
        rt.max_cell_voltage = 3400;
        rt.soc_permille = 960;
        release(&mut c, &mut rt, &cfg, 10);
        assert_eq!(rt.shutdown_flags & CELLS_FULL, CELLS_FULL);
        // Both: released, CVL back to cfg+0xCA.
        rt.soc_permille = 959;
        release(&mut c, &mut rt, &cfg, 1);
        assert_eq!(rt.shutdown_flags & CELLS_FULL, 0);
        assert_eq!({ rt.charge_voltage_limit_10mv }, 5760);
    }

    #[test]
    fn discharge_and_low_cell_do_not_release() {
        // V1.43l released on these; V1.5D (and this port) do not.
        let (mut rt, cfg) = setup();
        let mut c = CellsFull::new();
        c.on_curve_zero(&mut Regs { rt: &mut rt, cfg: &cfg }, true);
        rt.max_cell_voltage = 3350;
        rt.min_cell_voltage = 3290;
        rt.current_flow = current_flow::DISCHARGING;
        rt.filtered_current_10ma = -4000; // 40 A
        release(&mut c, &mut rt, &cfg, 36_000); // an hour
        assert_eq!(rt.shutdown_flags & CELLS_FULL, CELLS_FULL);
    }

    #[test]
    fn rest_at_full_voltage_for_30_min_sets_it() {
        let (mut rt, cfg) = setup();
        let mut c = CellsFull::new();
        // Threshold: 16 x 3500 (the alarm 3550 is outside 3400..=3500).
        rt.total_cell_voltage_mv = 56_001;
        for _ in 0..18_000 {
            c.rest_check(&mut Regs { rt: &mut rt, cfg: &cfg });
        }
        assert_eq!(rt.shutdown_flags & CELLS_FULL, 0);
        c.rest_check(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!(rt.shutdown_flags & CELLS_FULL, CELLS_FULL);
        // Current flowing or a lower sum restarts the count.
        let (mut rt, cfg) = setup();
        rt.total_cell_voltage_mv = 56_001;
        for i in 0..20_000 {
            rt.current_flow = if i == 10_000 { 0x02 } else { 0 };
            c.rest_check(&mut Regs { rt: &mut rt, cfg: &cfg });
        }
        assert_eq!(rt.shutdown_flags & CELLS_FULL, 0);
    }
}
