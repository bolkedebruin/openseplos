//! Cell balancing, as C V1.43l does it.
//!
//! - **Sort** ([`sort_cells`], C 0x0800D910, measurement batch after the
//!   cell chain): cell indices by voltage (rt+0x24), highest first, stable
//!   bubble sort (C 0x20001062). Gives rt+0x14 (highest), rt+0x16 (lowest)
//!   and rt+0x77 (spread).
//! - **Candidates** ([`candidates`], C 0x0800D878): down the sorted list
//!   (first cells-1 entries), a cell qualifies while it is above cfg+0xA0
//!   (start voltage) and more than cfg+0xA4 above the lowest cell; the
//!   cells within two positions of a chosen one are skipped (C 0x20000044).
//! - **State** ([`Balance::tick`], C 0x08016008, protection batch after the
//!   alarms): rt+0x68
//!   - bit3: ambient (rt+0x54) outside cfg+0x9C..cfg+0x9A (0.1 K) with
//!     3 K hysteresis (cfg+0xDB bit3);
//!   - bit2: static balancing ran for rt+0x7D ticks (cfg+0x9E h, cfg+0xDB
//!     bit2), cleared when current flows again;
//!   - bit5: spread above cfg+0xA2 with candidates, held until there are
//!     none;
//!   - bit0: balancing (cfg+0xDB bit0, not off, none of bits 2/3, bit5,
//!     no failure 0x69 bit4; with cfg+0xDB bit1 unless discharging, else
//!     only while charging);
//!   - bit1: balancing while not charging.
//!
//!   rt+0x5E = the candidates while bit0, else 0. The AFE task writes it
//!   to the AFE (registers 0x42 low / 0x41 high byte, C 0x08008AD8) after a
//!   cell read when it changed or every 30 s, and waits 490 ms instead of
//!   90 ms before the next read while a mask is set.

use crate::config::switches;
use crate::alarms::Regs;
use crate::config::status_bits::{balance, failure, state, SetBits};

pub const CELLS: usize = 16;

/// C 0x0800D910: indices by voltage, highest first; writes rt+0x14/0x16/0x77.
pub fn sort_cells(r: &mut Regs) -> [u8; CELLS] {
    let n = (r.cfg.cells_in_series as usize).min(CELLS);
    let mut order = [0u8; CELLS];
    for (i, o) in order.iter_mut().enumerate().take(n) {
        *o = i as u8;
    }
    let v = |r: &Regs, c: u8| r.rt.cell_voltages[c as usize];
    if n >= 2 {
        for pass in 0..n - 1 {
            let mut swapped = false;
            for i in 0..n - 1 - pass {
                if v(r, order[i + 1]) > v(r, order[i]) {
                    order.swap(i, i + 1);
                    swapped = true;
                }
            }
            if !swapped {
                break;
            }
        }
    }
    let max = v(r, order[0]);
    // C reads entry cells-1 (0x20001061 + cells), entry 0 when cells is 0.
    let min = v(r, order[n.max(1) - 1]);
    r.rt.max_cell_voltage = max;
    r.rt.min_cell_voltage = min;
    r.rt.cell_voltage_diff_mv = max.wrapping_sub(min);
    order
}

/// C 0x0800D878: the cells that may balance now.
pub fn candidates(r: &Regs, order: &[u8; CELLS]) -> u16 {
    let n = r.cfg.cells_in_series as i32;
    let start = r.cfg.balance_start_mv;
    let margin = r.cfg.balance_stop_diff_mv as i32;
    let min = r.rt.min_cell_voltage as i32;
    let mut mask = 0u16;
    let mut skip = 0u16;
    for &c in order.iter().take((n - 1).max(0) as usize) {
        let bit = 1u16 << c;
        if skip & bit != 0 {
            continue;
        }
        let v = r.rt.cell_voltages[c as usize];
        if v <= start || v as i32 - min <= margin {
            break;
        }
        mask |= bit;
        // Its neighbours within two cells do not balance at the same time:
        // cells 1-2 for cell 0, 0 and 2-3 for cell 1, c-2..c+2 otherwise.
        skip |= match c {
            0 => 0x06,
            1 => 0x0D,
            _ => 0x1B << (c - 2),
        };
    }
    mask
}

#[derive(Default)]
pub struct Balance {
    order: [u8; CELLS],
    /// C 0x20000044.
    candidates: u16,
    /// C 0x20000048: static balancing ticks.
    static_ticks: u32,
}

impl Balance {
    pub const fn new() -> Self {
        Self { order: [0; CELLS], candidates: 0, static_ticks: 0 }
    }

    /// Measurement batch: the sort (rt+0x14/0x16/0x77).
    pub fn sort(&mut self, r: &mut Regs) {
        self.order = sort_cells(r);
    }

    /// Protection batch: C 0x08016008.
    pub fn tick(&mut self, r: &mut Regs) {
        let switch = r.cfg.balance_switches;
        // 0x0801600E: temperature window.
        if switch & switches::balance::TEMPERATURE_LIMIT != 0 {
            let t = r.rt.avg_ambient_temp as i32;
            let (hi, lo) = (r.cfg.balance_temp_high_k10 as i32, r.cfg.balance_temp_low_k10 as i32);
            if t > hi || t < lo {
                r.rt.balance_flags.set_bits(balance::TEMPERATURE_LIMIT, true);
            }
            if t < hi - 30 && t > lo + 30 {
                r.rt.balance_flags.set_bits(balance::TEMPERATURE_LIMIT, false);
            }
        } else {
            r.rt.balance_flags.set_bits(balance::TEMPERATURE_LIMIT, false);
        }
        // 0x08016060: static balancing time.
        if switch & switches::balance::STATIC_TIMEOUT != 0 {
            let s = r.rt.balance_flags;
            if s & balance::STATIC_TIMEOUT != 0 {
                if r.rt.pack_state & state::ACTIVE != 0 {
                    self.static_ticks = 0;
                    r.rt.balance_flags.set_bits(balance::STATIC_TIMEOUT, false);
                }
            } else if s & balance::STATIC != 0 {
                let limit = r.rt.static_balance_ticks;
                if limit > self.static_ticks {
                    self.static_ticks += 1;
                } else {
                    self.static_ticks = 0;
                    r.rt.balance_flags.set_bits(balance::STATIC_TIMEOUT, true);
                }
            } else {
                self.static_ticks = 0;
                r.rt.balance_flags.set_bits(balance::STATIC_TIMEOUT, false);
            }
        } else {
            r.rt.balance_flags.set_bits(balance::STATIC_TIMEOUT, false);
        }
        // 0x080160C6
        self.candidates = candidates(r, &self.order);
        if r.rt.balance_flags & balance::SPREAD_HIGH != 0 {
            if self.candidates == 0 {
                r.rt.balance_flags.set_bits(balance::SPREAD_HIGH, false);
            }
        } else if r.rt.cell_voltage_diff_mv > r.cfg.balance_open_diff_mv && self.candidates != 0 {
            r.rt.balance_flags.set_bits(balance::SPREAD_HIGH, true);
        }
        // 0x080160FC: bit1 from last tick's bit0.
        let pack_state = r.rt.pack_state;
        let static_bal = pack_state & state::CHARGING == 0 && r.rt.balance_flags & balance::BALANCING != 0;
        r.rt.balance_flags.set_bits(balance::STATIC, static_bal);
        // 0x08016126: bit0.
        let s = r.rt.balance_flags;
        let on = if switch & switches::balance::BALANCING == 0 || pack_state & state::SHUTDOWN != 0 {
            false
        } else if s & (balance::STATIC_TIMEOUT | balance::TEMPERATURE_LIMIT) != 0
            || s & balance::SPREAD_HIGH == 0
            || r.rt.failure_flags & failure::CELL_DIFFERENCE != 0
        {
            false
        } else if switch & switches::balance::STATIC != 0 {
            pack_state & state::DISCHARGING == 0
        } else {
            pack_state & state::CHARGING != 0
        };
        r.rt.balance_flags.set_bits(balance::BALANCING, on);
        r.rt.balance_mask = if on { self.candidates } else { 0 };
    }
}

/// AFE side (C 0x08008A96..0x08008AD6): write the mask after a good read
/// when it changed or 30 s passed since the last write.
#[derive(Default)]
pub struct AfeBalance {
    /// C +0x195: the mask last written.
    pub written: u16,
    /// C +0x1A2: ms since that write.
    since_ms: u32,
}

pub const REWRITE_MS: u32 = 30_000;

impl AfeBalance {
    pub const fn new() -> Self {
        Self { written: 0, since_ms: 0 }
    }

    /// `dt_ms` since the last call; `Some(mask)` = write it now.
    pub fn after_read(&mut self, dt_ms: u32, mask: u16) -> Option<u16> {
        self.since_ms = self.since_ms.saturating_add(dt_ms).min(0xFFFF);
        if mask != self.written || self.since_ms > REWRITE_MS {
            self.written = mask;
            self.since_ms = 0;
            Some(mask)
        } else {
            None
        }
    }

    /// C 0x08008924: wait before the next read, 490 ms while balancing.
    pub fn read_interval_ms(&self) -> u64 {
        if self.written != 0 { 490 } else { 90 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::alarms::test_util::structs;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    /// 16 cells, start 3400 mV, spread 50, margin 30, window 0..50 °C,
    /// balancing on while charging (cfg+0xDB bit0, bit3).
    fn setup(cells: &[u16; 16]) -> (BmsRuntimeState, BmsConfig) {
        let (mut rt, mut cfg) = structs();
        cfg.cells_in_series = 16;
        cfg.balance_temp_high_k10 = 3231;
        cfg.balance_temp_low_k10 = 2731;
        cfg.balance_start_mv = 3400;
        cfg.balance_open_diff_mv = 50;
        cfg.balance_stop_diff_mv = 30;
        cfg.balance_switches = switches::balance::BALANCING | switches::balance::TEMPERATURE_LIMIT;
        for (i, &v) in cells.iter().enumerate() {
            rt.cell_voltages[i] = v;
        }
        rt.avg_ambient_temp = 2981;
        rt.pack_state = 0x02;
        (rt, cfg)
    }

    #[test]
    fn sort_gives_max_min_spread() {
        let mut c = [3300u16; 16];
        c[4] = 3450;
        c[9] = 3250;
        let (mut rt, cfg) = setup(&c);
        let order = sort_cells(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!(order[0], 4);
        assert_eq!(order[15], 9);
        assert_eq!({ rt.cell_voltage_diff_mv }, 200);
        // Ties keep index order.
        assert_eq!(&order[1..4], &[0, 1, 2]);
    }

    #[test]
    fn candidates_skip_neighbours() {
        let mut c = [3380u16; 16];
        c[5] = 3500;
        c[6] = 3490; // next to 5: skipped
        c[8] = 3480; // two away from 6 but 6 was skipped, three from 5
        c[0] = 3470;
        let (mut rt, cfg) = setup(&c);
        let order = sort_cells(&mut Regs { rt: &mut rt, cfg: &cfg });
        let m = candidates(&Regs { rt: &mut rt, cfg: &cfg }, &order);
        assert_eq!(m, (1 << 5) | (1 << 8) | (1 << 0));
    }

    #[test]
    fn balances_while_charging_and_stops_at_rest() {
        let mut c = [3380u16; 16];
        c[3] = 3500;
        let (mut rt, cfg) = setup(&c);
        let mut b = Balance::new();
        let mut tick = |rt: &mut BmsRuntimeState| {
            let mut r = Regs { rt, cfg: &cfg };
            b.sort(&mut r);
            b.tick(&mut r);
        };
        tick(&mut rt);
        assert_eq!(rt.balance_flags, balance::BALANCING | balance::SPREAD_HIGH);
        assert_eq!({ rt.balance_mask }, 1 << 3);
        rt.pack_state = 0x10; // idle: no static balancing without cfg+0xDB bit1
        tick(&mut rt);
        assert_eq!(rt.balance_flags & balance::BALANCING, 0);
        assert_eq!({ rt.balance_mask }, 0);
    }

    #[test]
    fn temperature_window_with_hysteresis() {
        let mut c = [3380u16; 16];
        c[3] = 3500;
        let (mut rt, cfg) = setup(&c);
        let mut b = Balance::new();
        rt.avg_ambient_temp = 3240; // 50.9 °C
        let mut r = Regs { rt: &mut rt, cfg: &cfg };
        b.sort(&mut r);
        b.tick(&mut r);
        assert_eq!(r.rt.balance_flags & 0x09, 0x08);
        r.rt.avg_ambient_temp = 3210; // within 3 K: still out
        b.tick(&mut r);
        assert_eq!(r.rt.balance_flags & 0x08, 0x08);
        r.rt.avg_ambient_temp = 3200;
        b.tick(&mut r);
        assert_eq!(r.rt.balance_flags & 0x09, 0x01);
    }

    #[test]
    fn afe_rewrite_rules() {
        let mut a = AfeBalance::new();
        assert_eq!(a.after_read(100, 0), None);
        assert_eq!(a.after_read(100, 0x8), Some(0x8));
        assert_eq!(a.read_interval_ms(), 490);
        assert_eq!(a.after_read(29_900, 0x8), None);
        assert_eq!(a.after_read(200, 0x8), Some(0x8));
    }
}
