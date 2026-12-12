//! Cell voltage measurement chain, as C V1.43l 0x0800C510 (first step of
//! the 100 ms batch after the current calibration).
//!
//! Per cell, from the raw AFE value at rt+0x9E:
//! 1. **Average** of the last 20 samples (rounded), C 0x20000DC2.
//! 2. **Gain** from the calibration page (`secondary::cell_gain`, x / 5000).
//! 3. **Wire-drop compensation** at two sites: cell cfg+0xBE (one of 0..7)
//!    minus `I x cfg+0xC0 / 1000`, cell cfg+0xC2 (8..15) minus
//!    `I x cfg+0xC4 / 1000`, each clamped to +-300 mV (I = rt+0x8B, 10 mA).
//!    Above 5000 mV (or negative) -> 5000.
//! 4. **Step limit** once 20 samples are in, against the previous output
//!    (C 0x20001042): see [`step_limits`]. A move in the direction the
//!    current pushes (up while charging, rt+0x60 bit1; down otherwise) is
//!    limited to `fast` mV per tick, a move against it to `slow` mV per
//!    tick, or, below 1 mV, 1 mV every 10 / `slow` ticks. While the
//!    first 20 samples are collected the output is the compensated average.
//!
//! Then rt+0x24.. = the outputs, clamped to 4500 mV for the cfg+0x02 cells
//! in use and 0 above them; rt+0x79 = their sum (max 65000), rt+0x00 = sum
//! / 10 rounded (pack voltage, 10 mV), rt+0x10 = sum / cells.
//!
//! Deliberate differences from C (`IMPROVEMENTS.md` 17, fixed):
//! - the sub-mV accumulators are per cell; C has one byte for all 16
//!   (0x200000E5 / 0x200000E6), which any cell moving with the current
//!   clears, so a cell moving against it can stall while others move;
//! - the step-table interpolation uses 32-bit products; C truncates them to
//!   16 bits (250 A gives a fast step of 361.8 instead of 375 mV);
//! - at or above 300 A the last real row (400 mV / 0.1 mV) is used; C reads
//!   past the table into other constants.
//!
//! Only how fast the reported cell voltages follow changes; below 200 A
//! with one cell moving at a time the output is C's.

use crate::config::status_bits::{current_flow, state};
use crate::alarms::Regs;

/// Samples averaged per cell.
pub const SAMPLES: usize = 20;
pub const CELLS: usize = 16;
/// A compensated value above this (or below 0) is taken as this.
const RAW_MAX_MV: i32 = 5000;
/// Cells in use are reported at most this.
const REPORTED_MAX_MV: u16 = 4500;
/// Most the wire-drop compensation takes off or adds, mV.
const DROP_LIMIT_MV: i32 = 300;

/// C 0x0801DD56: |I| in 0.2 A, fast step (0.1 mV), slow step (0.1 mV).
/// (C reads on past the last row into other constants for |I| >= 300 A;
/// here the last row holds from there.)
const STEP_TABLE: [(u16, u16, u16); 7] = [
    (0, 50, 50),
    (50, 100, 20),
    (100, 300, 10),
    (200, 800, 5),
    (500, 2000, 2),
    (1000, 3500, 1),
    (1500, 4000, 1),
];

/// C 0x0800AE34: (fast, slow) in 0.1 mV per tick, from the filtered current
/// rt+0x8B (10 mA), its direction bits rt+0x8D and the state rt+0x60.
pub fn step_limits(current_10ma: i16, flow: u8, pack_state: u8) -> (u16, u16) {
    let i = current_10ma as i32;
    let mag = if i > 0 && flow & current_flow::CHARGING != 0 {
        i
    } else if i < 0 && flow & current_flow::DISCHARGING != 0 {
        -i
    } else {
        0
    };
    // C: / 200000 on the 48200 (rated 200 A), / 100000 on the 48100
    let x = (mag as u32 * 10_000) / (crate::board::RATED_CURRENT_A as u32 * 1000);
    if pack_state & state::ACTIVE == 0 {
        return (50, 50);
    }
    for hi in 1..STEP_TABLE.len() {
        let (k_hi, f_hi, s_hi) = STEP_TABLE[hi];
        if k_hi as u32 > x {
            let (k_lo, f_lo, s_lo) = STEP_TABLE[hi - 1];
            let span = (k_hi - k_lo) as u32;
            let dx = x - k_lo as u32;
            let fast = f_lo as u32 + dx * (f_hi - f_lo) as u32 / span;
            let slow = s_lo as u32 - dx * (s_lo - s_hi) as u32 / span;
            return (fast as u16, slow as u16);
        }
    }
    let (_, f, s) = STEP_TABLE[STEP_TABLE.len() - 1];
    (f, s)
}

pub struct CellFilter {
    /// C 0x20000DC2: 20 samples per cell, oldest first.
    hist: [[u16; SAMPLES]; CELLS],
    /// C 0x200000E4.
    count: u8,
    /// C 0x20001042: last output per cell.
    out: [u16; CELLS],
    /// C 0x200000E5 (one for all cells there): sub-mV steps up while not
    /// charging.
    acc_up: [u8; CELLS],
    /// C 0x200000E6 (one for all cells there): sub-mV steps down while
    /// charging.
    acc_down: [u8; CELLS],
}

impl Default for CellFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl CellFilter {
    pub const fn new() -> Self {
        Self { hist: [[0; SAMPLES]; CELLS], count: 0, out: [0; CELLS], acc_up: [0; CELLS], acc_down: [0; CELLS] }
    }

    /// One 100 ms tick; `gains` are the per-cell calibration gains.
    pub fn tick(&mut self, r: &mut Regs, gains: &[u16; CELLS]) {
        self.push_samples(r);
        let pass = PassSettings::read(r);
        for c in 0..CELLS {
            let v = self.compensated(c, gains[c], &pass);
            if (self.count as usize) < SAMPLES {
                // While the first 20 samples are collected: the average.
                self.out[c] = v as u16;
                r.rt.cell_voltages[c] = v as u16;
                continue;
            }
            if let Some(next) = self.step_limit(c, v, &pass) {
                self.out[c] = next as u16;
                r.rt.cell_voltages[c] = next as u16;
            }
        }
        publish(r);
    }

    /// 0x0800C51E: the raw AFE values (rt+0x9E) into the sample history.
    fn push_samples(&mut self, r: &Regs) {
        if self.count as usize >= SAMPLES {
            for c in 0..CELLS {
                self.hist[c].copy_within(1.., 0);
                self.hist[c][SAMPLES - 1] = r.rt.raw_cell_voltages[c];
            }
        } else {
            for c in 0..CELLS {
                self.hist[c][self.count as usize] = r.rt.raw_cell_voltages[c];
            }
            self.count += 1;
        }
    }

    /// Steps 1-3 of the module docs for cell `c`: the rounded average of its
    /// samples, the gain, the wire-drop compensation at its site; above
    /// RAW_MAX_MV (or negative) RAW_MAX_MV.
    fn compensated(&self, c: usize, gain: u16, pass: &PassSettings) -> i32 {
        let n = self.count as u32;
        let sum: u32 = self.hist[c][..n as usize].iter().map(|&v| v as u32).sum();
        let avg = (sum + n / 2) / n;
        let mut v = (avg * gain as u32 / 5000) as i32;
        if c < 8 && pass.site_lo == c {
            v -= pass.drop_lo;
        } else if c >= 8 && pass.site_hi == c {
            v -= pass.drop_hi;
        }
        if v as u32 > RAW_MAX_MV as u32 { RAW_MAX_MV } else { v }
    }

    /// Step 4 for cell `c`: the move from its last output to `v`, limited
    /// (0x0800C6B8 charging, 0x0800C738 otherwise): with the current `fast`
    /// mV, against it [`Self::step_against`]. `None`: no change.
    fn step_limit(&mut self, c: usize, v: i32, pass: &PassSettings) -> Option<i32> {
        let prev = self.out[c];
        let d = v.wrapping_sub(prev as i32) as i16 as i32;
        let (fast, slow, sub_mv) = (pass.fast, pass.slow, pass.sub_mv);
        if pass.charging {
            let next = if d > 0 {
                self.acc_down[c] = 0;
                Some(prev as i32 + d.min(fast as i32))
            } else if d < 0 {
                self.step_against(c, -d, slow, sub_mv, true).map(|s| prev as i32 - s)
            } else {
                None
            };
            self.acc_up[c] = 0;
            next
        } else {
            let next = if d < 0 {
                self.acc_up[c] = 0;
                Some(prev as i32 - (-d).min(fast as i32))
            } else if d > 0 {
                self.step_against(c, d, slow, sub_mv, false).map(|s| prev as i32 + s)
            } else {
                None
            };
            self.acc_down[c] = 0;
            next
        }
    }

    /// A move against the current direction: `slow` mV, or with `sub_mv`
    /// 1 mV once cell `c`'s accumulator reaches 10. `None`: no change.
    fn step_against(&mut self, c: usize, d: i32, slow: u32, sub_mv: bool, charging: bool) -> Option<i32> {
        let acc = if charging { &mut self.acc_down[c] } else { &mut self.acc_up[c] };
        if sub_mv {
            *acc = acc.wrapping_add(slow as u8);
            if *acc < 10 {
                return None;
            }
            *acc -= 10;
            Some(1)
        } else {
            *acc = 0;
            Some(d.min(slow as i32))
        }
    }
}


/// What one pass uses for every cell: the step limits for this current
/// ([`step_limits`], in mV; below 1 mV `slow` counts tenths, `sub_mv`) and
/// the wire drop at the two compensation sites (I x mOhm / 1000, clamped to
/// +-DROP_LIMIT_MV).
struct PassSettings {
    fast: u32,
    slow: u32,
    sub_mv: bool,
    charging: bool,
    drop_lo: i32,
    drop_hi: i32,
    site_lo: usize,
    site_hi: usize,
}

impl PassSettings {
    fn read(r: &Regs) -> Self {
        let i = r.rt.filtered_current_10ma as i32;
        let (fast, slow) = step_limits(i as i16, r.rt.current_flow, r.rt.pack_state);
        let sub_mv = slow < 10;
        let drop = |mohm: u16| (i * mohm as i32 / 1000).clamp(-DROP_LIMIT_MV, DROP_LIMIT_MV);
        Self {
            fast: (fast as u32 + 5) / 10,
            slow: if sub_mv { slow as u32 } else { (slow as u32 + 5) / 10 },
            sub_mv,
            charging: r.rt.pack_state & state::CHARGING != 0,
            drop_lo: drop(r.cfg.comp_res_lo_mohm),
            drop_hi: drop(r.cfg.comp_res_hi_mohm),
            site_lo: r.cfg.comp_cell_lo as usize,
            site_hi: r.cfg.comp_cell_hi as usize,
        }
    }
}

/// 0x0800C7C0: the reported cells clamped to REPORTED_MAX_MV, the cells
/// above cfg+0x02 zero; their sum rt+0x79 (max 65000), the pack voltage
/// rt+0x00 (10 mV, rounded), the mean cell rt+0x10.
fn publish(r: &mut Regs) {
    let cells = r.cfg.cells_in_series as usize;
    let mut sum = 0u32;
    for c in 0..cells.min(CELLS) {
        let v = r.rt.cell_voltages[c].min(REPORTED_MAX_MV);
        r.rt.cell_voltages[c] = v;
        sum += v as u32;
    }
    for c in cells.min(CELLS)..CELLS {
        r.rt.cell_voltages[c] = 0;
    }
    let sum = sum.min(65_000);
    r.rt.total_cell_voltage_mv = sum;
    r.rt.pack_voltage = ((sum + 5) / 10) as u16;
    r.rt.avg_cell_voltage = if cells == 0 { 0 } else { (sum / cells as u32) as u16 };
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::alarms::test_util::structs;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    const GAINS: [u16; CELLS] = [5000; CELLS];

    fn setup(mv: u16) -> (BmsRuntimeState, BmsConfig) {
        let (mut rt, mut cfg) = structs();
        cfg.cells_in_series = 16;
        for c in 0..CELLS {
            rt.raw_cell_voltages[c] = mv;
        }
        (rt, cfg)
    }

    fn run(f: &mut CellFilter, rt: &mut BmsRuntimeState, cfg: &BmsConfig, n: usize) {
        for _ in 0..n {
            f.tick(&mut Regs { rt: &mut *rt, cfg }, &GAINS);
        }
    }

    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn step_table_like_c() {
        assert_eq!(step_limits(0, 0, 0), (50, 50));
        let (charging, discharging) = (current_flow::CHARGING, current_flow::DISCHARGING);
        assert_eq!(step_limits(0, 0, state::CHARGING), (50, 50));
        // 10 A charging: x = 50 -> row 1.
        assert_eq!(step_limits(1000, charging, state::CHARGING), (100, 20));
        // 30 A: x = 150, between rows 2 and 3.
        assert_eq!(step_limits(3000, charging, state::CHARGING), (550, 8));
        // Direction bit missing: no current.
        assert_eq!(step_limits(3000, discharging, state::CHARGING), (50, 50));
        // 250 A: x = 1250, halfway between rows 5 and 6 (C truncates the
        // product to 16 bits and gets 3618).
        assert_eq!(step_limits(25_000, charging, state::CHARGING), (3750, 1));
        // 300 A and above: the last row (C reads past the table).
        assert_eq!(step_limits(30_000, charging, state::CHARGING), (4000, 1));
        assert_eq!(step_limits(32_000, charging, state::CHARGING), (4000, 1));
    }

    /// A cell falling against the current keeps its own sub-mV accumulator
    /// while another cell rises. C shares one, and every rise clears it, so
    /// there the falling cell would not move at all.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn sub_mv_steps_per_cell() {
        let (mut rt, cfg) = setup(3400);
        rt.pack_state = state::CHARGING;
        rt.current_flow = current_flow::CHARGING;
        rt.filtered_current_10ma = 10_000;
        let mut f = CellFilter::new();
        run(&mut f, &mut rt, &cfg, 20);
        rt.raw_cell_voltages[0] = 3200; // cell 1 falls
        rt.raw_cell_voltages[1] = 3600; // cell 2 rises 10 mV per tick
        run(&mut f, &mut rt, &cfg, 10);
        assert_eq!({ rt.cell_voltages[0] }, 3398, "2 steps of 1 mV in 10 ticks");
        assert_eq!({ rt.cell_voltages[1] }, 3500);
    }

    #[test]
    fn averages_then_sums_like_c() {
        let (mut rt, mut cfg) = setup(3300);
        cfg.cells_in_series = 15;
        let mut f = CellFilter::new();
        run(&mut f, &mut rt, &cfg, 1);
        assert_eq!({ rt.cell_voltages[0] }, 3300);
        assert_eq!({ rt.cell_voltages[15] }, 0, "cell 16 not in use");
        assert_eq!({ rt.total_cell_voltage_mv }, 15 * 3300);
        assert_eq!({ rt.pack_voltage }, 4950);
        assert_eq!({ rt.avg_cell_voltage }, 3300);
        // Average of 3300 and 3311 -> 3305.5 -> 3306 (rounded).
        rt.raw_cell_voltages[0] = 3311;
        run(&mut f, &mut rt, &cfg, 1);
        assert_eq!({ rt.cell_voltages[0] }, 3306);
    }

    #[test]
    fn gain_and_compensation() {
        let (mut rt, mut cfg) = setup(3300);
        // Site 1 at cell 3, 2 mOhm; 100 A charging -> 10000 x 2 / 1000 = 20 mV.
        cfg.comp_cell_lo = 3;
        cfg.comp_res_lo_mohm = 2;
        rt.filtered_current_10ma = 10_000;
        let mut gains = GAINS;
        gains[0] = 5050; // +1 %
        let mut f = CellFilter::new();
        f.tick(&mut Regs { rt: &mut rt, cfg: &cfg }, &gains);
        assert_eq!({ rt.cell_voltages[0] }, 3333);
        assert_eq!({ rt.cell_voltages[3] }, 3280);
        assert_eq!({ rt.cell_voltages[1] }, 3300);
    }

    #[test]
    fn step_limits_after_20_samples() {
        // Idle: 5 mV per tick both ways.
        let (mut rt, cfg) = setup(3300);
        let mut f = CellFilter::new();
        run(&mut f, &mut rt, &cfg, 20);
        for c in 0..CELLS {
            rt.raw_cell_voltages[c] = 3600;
        }
        run(&mut f, &mut rt, &cfg, 1);
        // The average moves 300/20 = 15 mV, the output 5.
        assert_eq!({ rt.cell_voltages[0] }, 3305);
        run(&mut f, &mut rt, &cfg, 1);
        assert_eq!({ rt.cell_voltages[0] }, 3310);
    }

    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn against_the_current_moves_slowly() {
        // Charging at 100 A (x = 500, slow 2 = 0.2 mV per tick): a falling
        // cell moves 1 mV every 5 ticks.
        let (mut rt, cfg) = setup(3400);
        rt.pack_state = state::CHARGING;
        rt.current_flow = current_flow::CHARGING;
        rt.filtered_current_10ma = 10_000;
        let mut f = CellFilter::new();
        run(&mut f, &mut rt, &cfg, 20);
        rt.raw_cell_voltages[0] = 3200; // only cell 1 drops
        run(&mut f, &mut rt, &cfg, 5);
        assert_eq!({ rt.cell_voltages[0] }, 3399);
        // Rising with the current: up to 200 mV per tick (2000 / 10), so the
        // output follows the average: (14 x 3400 + 5 x 3200 + 5000) / 20.
        rt.raw_cell_voltages[0] = 5000;
        run(&mut f, &mut rt, &cfg, 1);
        assert_eq!({ rt.cell_voltages[0] }, 3430);
    }
}
