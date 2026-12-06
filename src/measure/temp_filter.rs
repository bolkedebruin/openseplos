//! Temperature measurement chain, as C V1.43l.
//!
//! - **Average** (C 0x0800F338, measurement batch after the current filter):
//!   the last 40 samples (fewer right after start-up) of each of the ten
//!   raw channels rt+0xBE.. (cell NTCs 1-8, ambient, power; 0.1 K),
//!   truncated mean. Sensors 1..=cfg+0x00 go to rt+0x44.., the other cell
//!   sensors read 2731 (0 °C); ambient to rt+0x54, power to rt+0x56.
//! - **Summary and out-of-range bitmap** (C 0x0800D9C0, called at its end):
//!   rt+0x18 max, rt+0x1A min, rt+0x12 mean of the cfg+0x00 cell sensors;
//!   rt+0x75 bit i for a cell sensor, bit8 ambient, bit9 power, at or above
//!   3931 (120 °C) or at or below 2331 (-40 °C). The failure check
//!   (`alarms::current`, 0x69 bit0) reads it.
//!
//! C quirk kept: a cell sensor's bit tests the running max/min, not its own
//! value, so after one out-of-range sensor every later one is flagged too.

use crate::alarms::Regs;
use crate::config::types::BmsRuntimeState;
use crate::measure::ntc::ZERO_C_K10;

/// Samples averaged per channel.
pub const SAMPLES: usize = 40;
/// The raw channels rt+0xBE..0xD1: cell NTCs 1-8, then ambient, power.
pub const CHANNELS: usize = 10;
pub const CELL_CHANNELS: usize = 8;
const AMBIENT_CHANNEL: usize = 8;
const POWER_CHANNEL: usize = 9;
/// The board's cell NTC inputs (PA7..PA4, `adc_task`). The raw channels of
/// sensors 5-8 have no input; `config::apply` keeps cfg+0x00 at or below
/// this.
pub const CELL_NTCS: usize = 4;
/// rt+0x75 (`rt::NTC_FAULT_MAP`) bit8: the ambient NTC is out of range.
pub const AMBIENT_NTC_FAULT: u16 = 1 << 8;
/// rt+0x75 bit9: the power (MOSFET) NTC is out of range.
pub const POWER_NTC_FAULT: u16 = 1 << 9;
/// Out of range: at or above 120 °C, at or below -40 °C (0.1 K).
const OUT_OF_RANGE_HIGH_K10: u16 = 3931;
const OUT_OF_RANGE_LOW_K10: u16 = 2331;

/// Raw channel `ch` (0.1 K): rt+0xBE + 2 x `ch`, the cell NTCs 1-8, then
/// ambient (rt+0xCE) and power (rt+0xD0).
fn raw_channel(rt: &BmsRuntimeState, ch: usize) -> i16 {
    match ch {
        AMBIENT_CHANNEL => rt.raw_ambient_temp,
        POWER_CHANNEL => rt.raw_power_temp,
        c => rt.raw_cell_temperatures[c],
    }
}

pub struct TempFilter {
    /// C 0x20000AA2: 40 samples per channel.
    ring: [[i16; SAMPLES]; CHANNELS],
    /// C 0x200000DC: write position.
    pos: u8,
    /// C 0x200000DD: samples held (up to 40).
    count: u8,
}

impl Default for TempFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl TempFilter {
    pub const fn new() -> Self {
        Self { ring: [[0; SAMPLES]; CHANNELS], pos: 0, count: 0 }
    }

    /// One BMS tick (100 ms): a new sample per channel, the averages, then
    /// [`summary`].
    pub fn tick(&mut self, r: &mut Regs) {
        for ch in 0..CHANNELS {
            self.ring[ch][self.pos as usize] = raw_channel(r.rt, ch);
        }
        self.pos = if (self.pos as usize) < SAMPLES - 1 { self.pos + 1 } else { 0 };
        if (self.count as usize) < SAMPLES {
            self.count += 1;
        }
        let used = r.cfg.temp_sensor_count as usize;
        let n = self.count as i32;
        for ch in 0..CHANNELS {
            let sum: i32 = self.ring[ch][..self.count as usize].iter().map(|&v| v as i32).sum();
            let avg = (sum / n) as u16;
            match ch {
                c if c < used && c < CELL_CHANNELS => r.rt.cell_temperatures[c] = avg,
                c if c < CELL_CHANNELS => r.rt.cell_temperatures[c] = ZERO_C_K10 as u16,
                AMBIENT_CHANNEL => r.rt.avg_ambient_temp = avg,
                _ => r.rt.avg_power_temp = avg,
            }
        }
        summary(r);
    }
}

/// C 0x0800D9C0: max, min and mean of the cfg+0x00 cell sensors, and the
/// out-of-range map rt+0x75.
pub fn summary(r: &mut Regs) {
    let used = r.cfg.temp_sensor_count as usize;
    let out = |t: u16| t >= OUT_OF_RANGE_HIGH_K10 || t <= OUT_OF_RANGE_LOW_K10;
    let (mut max, mut min, mut sum, mut bits) = (0u16, u16::MAX, 0u32, 0u16);
    for i in 0..used.min(CELL_CHANNELS) {
        let t = r.rt.cell_temperatures[i];
        max = max.max(t);
        min = min.min(t);
        // C tests the running max/min (see the module docs).
        if max >= OUT_OF_RANGE_HIGH_K10 || min <= OUT_OF_RANGE_LOW_K10 {
            bits |= 1 << i;
        }
        sum += t as u32;
    }
    r.rt.max_temperature = max;
    r.rt.min_temperature = min;
    if out(r.rt.avg_ambient_temp) {
        bits |= AMBIENT_NTC_FAULT;
    }
    if out(r.rt.avg_power_temp) {
        bits |= POWER_NTC_FAULT;
    }
    r.rt.ntc_fault_map = bits;
    if used != 0 {
        r.rt.avg_temperature = (sum / used as u32) as u16;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::alarms::test_util::structs;

    #[test]
    fn averages_and_fills_unused() {
        let (mut rt, mut cfg) = structs();
        cfg.temp_sensor_count = 4;
        for ch in 0..4 {
            rt.raw_cell_temperatures[ch] = 2981;
        }
        rt.raw_ambient_temp = 2991;
        rt.raw_power_temp = 3031;
        let mut f = TempFilter::new();
        f.tick(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!({ rt.cell_temperatures[0] }, 2981);
        assert_eq!({ rt.cell_temperatures[4] }, 2731);
        assert_eq!(({ rt.avg_ambient_temp }, { rt.avg_power_temp }), (2991, 3031));
        // A step moves the mean by 1/count per tick.
        rt.raw_cell_temperatures[0] = 3021;
        f.tick(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!({ rt.cell_temperatures[0] }, 3001);
        for _ in 0..60 {
            f.tick(&mut Regs { rt: &mut rt, cfg: &cfg });
        }
        assert_eq!({ rt.cell_temperatures[0] }, 3021);
        assert_eq!(({ rt.max_temperature }, { rt.min_temperature }, { rt.avg_temperature }), (3021, 2981, 2991));
    }

    #[test]
    fn out_of_range_bits_like_c() {
        let (mut rt, mut cfg) = structs();
        cfg.temp_sensor_count = 4;
        for (i, t) in [2981u16, 2300, 2981, 2981].iter().enumerate() {
            rt.cell_temperatures[i] = *t;
        }
        rt.avg_ambient_temp = 2981;
        rt.avg_power_temp = 4000;
        summary(&mut Regs { rt: &mut rt, cfg: &cfg });
        // Sensor 2 below -40 °C, and (running min) 3 and 4 too; power hot.
        assert_eq!({ rt.ntc_fault_map }, 0b1110 | 0x200);
    }
}
