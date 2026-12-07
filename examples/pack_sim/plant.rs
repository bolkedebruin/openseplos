//! The plant: 16 LFP cells in series, their temperatures, the MOSFET
//! board's switches and the output bus, and the sensors the firmware reads
//! (the AFE's cell voltages, the current-sense chip, the NTCs, the voltage
//! across the discharge MOSFET).
//!
//! Cell model (per cell, all SI units):
//! - open-circuit voltage: the firmware's own LFP table
//!   (`soc::ekf::LIFEPO4_OCV_TABLE`, measured on the development pack) with
//!   the knees of `examples/dvcc_sim.rs` above 98.5 % (3.49 V at 100 %,
//!   3.60 V at 100.5 %) and below 3 % (0.4 V lower at 0 %), and the EKF's
//!   temperature coefficient (-0.7 mV/°C);
//! - hysteresis: up to ±8 mV, moving toward the sign of the current over
//!   2 % of throughput (the EKF's `HYSTERESIS_MAX_MV`, `HYST_SOC_PERMILLE`);
//! - ohmic R0 (0.48 mΩ at 290 Ah, 25 °C: the EKF's fit on the development pack,
//!   scaled with 1/capacity, ×exp(0.03 × (25 − T)) colder) and one RC pair
//!   (0.10 mΩ / 60 s, as `dvcc_sim`);
//! - self-discharge as a leak current;
//! - a lumped thermal mass per cell with I²R heating, the balancing bleed
//!   and a conductance to ambient;
//! - ageing: capacity fade and resistance growth, set per run and growing
//!   with the throughput.
//!
//! Switches (the 48200 board, as `outputs::mosfet_drive` drives them):
//! back-to-back charge (PA11) and discharge (PA10) MOSFETs with their body
//! diodes: charge current needs the charge MOSFET (or the current limiter,
//! PE13, which passes at most [`LIMITER_A`]); discharge current needs the
//! discharge MOSFET; the precharge MOSFET (PD0) charges the output bus
//! through [`R_PRE`]. An output short is a resistance on the bus; the
//! board's short-circuit comparator (PA9) trips above the configured
//! short-circuit current.

use crate::rng::Rng;
use openseplos::soc::ekf::LIFEPO4_OCV_TABLE;

/// Cells in series.
pub const CELLS: usize = 16;
/// The current limiter's path (PE13): at most this much charge current
/// (a model value; the board's limiter is a fixed-current circuit).
pub const LIMITER_A: f64 = 10.0;
/// Precharge resistor and the output bus capacitance (the inverter's DC
/// link): 0.16 s, so a precharge into an idle inverter is done in 0.3 s.
pub const R_PRE: f64 = 33.0;
pub const C_BUS: f64 = 0.0047;
/// Both MOSFETs in series and the shunt (Ω), for the MOSFET temperature.
pub const R_FET: f64 = 0.0008;
/// An output short (Ω).
pub const R_SHORT: f64 = 0.003;
/// OCV temperature coefficient (V/°C), as `soc::ekf`.
const OCV_TC: f64 = -0.0007;
/// Hysteresis half-swing (V) and the throughput (SOC fraction) over which
/// it moves ~63 % toward a new sign, as `soc::ekf`.
const HYST_V: f64 = 0.008;
const HYST_SOC: f64 = 0.02;

/// Open-circuit voltage (V) at `soc` (fraction, may leave 0..1) and
/// `temp_c`.
pub fn ocv(soc: f64, temp_c: f64) -> f64 {
    let p = (soc * 1000.0).clamp(0.0, 1000.0);
    let t = &LIFEPO4_OCV_TABLE;
    let mut v = t[t.len() - 1].1 as f64;
    for w in t.windows(2) {
        let ((s0, v0), (s1, v1)) = ((w[0].0 as f64, w[0].1 as f64), (w[1].0 as f64, w[1].1 as f64));
        if p <= s1 {
            v = v0 + (v1 - v0) * (p - s0) / (s1 - s0);
            break;
        }
    }
    let x = (soc - 0.985) / 0.015;
    let knee = if x > 0.0 { 0.142 * x * x } else { 0.0 };
    let y = (0.03 - soc) / 0.03;
    let empty = if y > 0.0 { 0.4 * y * y } else { 0.0 };
    v / 1000.0 + knee - empty + OCV_TC * (temp_c - 25.0)
}

#[derive(Clone, Debug)]
pub struct Cell {
    /// State of charge (fraction of this cell's capacity).
    pub soc: f64,
    /// Capacity (Ah), ageing included.
    pub cap_ah: f64,
    /// Ohmic resistance at 25 °C (Ω), ageing included.
    pub r0: f64,
    /// RC pair: resistance (Ω), time constant (s), voltage (V).
    pub r1: f64,
    pub tau: f64,
    pub vrc: f64,
    /// Hysteresis voltage (V).
    pub hyst: f64,
    /// Self-discharge (A).
    pub leak_a: f64,
    /// Temperature (°C), heat capacity (J/K), conductance to ambient (W/K).
    pub temp_c: f64,
    pub c_th: f64,
    pub g_th: f64,
}

impl Cell {
    /// R0 at the cell's temperature.
    pub fn r0_now(&self) -> f64 {
        self.r0 * (0.03 * (25.0 - self.temp_c)).exp().clamp(0.5, 8.0)
    }
    /// Voltage without the ohmic drop: OCV, hysteresis, RC.
    pub fn v_inner(&self) -> f64 {
        ocv(self.soc, self.temp_c) + self.hyst + self.vrc
    }
    /// Terminal voltage at `i` (A, + = charge).
    pub fn v_term(&self, i: f64) -> f64 {
        self.v_inner() + i * self.r0_now()
    }
}

/// What a run's cells look like.
#[derive(Clone, Debug)]
pub struct PackSpec {
    /// Nominal capacity (Ah): the config's rated capacity.
    pub nominal_ah: f64,
    /// Capacity spread (±, fraction) and R0 spread (±, fraction).
    pub cap_spread: f64,
    pub r_spread: f64,
    /// Start SOC and its spread (±).
    pub soc: f64,
    pub soc_spread: f64,
    /// Ageing at the start: capacity fade (fraction lost) and resistance
    /// growth (factor - 1); and per equivalent full cycle from here on.
    pub fade: f64,
    pub r_growth: f64,
    pub fade_per_cycle: f64,
    pub r_growth_per_cycle: f64,
    /// Self-discharge (fraction of capacity per 30 days) and its spread
    /// (factor range 1/x..x).
    pub leak_per_month: f64,
    pub leak_spread: f64,
    /// A weak cell: index, capacity factor, R factor, leak factor.
    pub weak: Option<(usize, f64, f64, f64)>,
    /// Start temperature of the cells and the ambient (°C); heat
    /// conductance factor (1 = still air).
    pub temp_c: f64,
    pub ambient_c: f64,
    pub cooling: f64,
}

impl PackSpec {
    pub fn healthy(nominal_ah: f64, soc: f64) -> Self {
        Self {
            nominal_ah,
            cap_spread: 0.01,
            r_spread: 0.05,
            soc,
            soc_spread: 0.003,
            fade: 0.0,
            r_growth: 0.0,
            fade_per_cycle: 0.0,
            r_growth_per_cycle: 0.0,
            leak_per_month: 0.03,
            leak_spread: 1.5,
            weak: None,
            temp_c: 25.0,
            ambient_c: 25.0,
            cooling: 1.0,
        }
    }
}

/// The pack, the MOSFET board and the output bus.
pub struct Pack {
    pub cells: Vec<Cell>,
    pub spec: PackSpec,
    pub ambient_c: f64,
    /// The MOSFET board's temperature (°C): the power NTC.
    pub fet_c: f64,
    /// The output bus voltage (V).
    pub bus_v: f64,
    /// An output short on the bus.
    pub short: bool,
    /// The current in the last millisecond (A, + = charge).
    pub i_now: f64,
    /// Charge throughput (Ah, both ways) for the ageing.
    pub throughput_ah: f64,
    /// Fade and growth applied so far.
    aged_fade: f64,
    aged_growth: f64,
    /// (Σ v_inner, Σ R0) for the millisecond steps.
    sums: (f64, f64),
    base_cap: Vec<f64>,
    base_r0: Vec<f64>,
    base_r1: Vec<f64>,
}

impl Pack {
    pub fn new(spec: &PackSpec, rng: &mut Rng) -> Self {
        let q = spec.nominal_ah;
        let scale = 290.0 / q;
        let mut cells = Vec::with_capacity(CELLS);
        let mut base_cap = Vec::new();
        let mut base_r0 = Vec::new();
        let mut base_r1 = Vec::new();
        for k in 0..CELLS {
            let mut cap = q * (1.0 + rng.uniform(-spec.cap_spread, spec.cap_spread));
            let mut r0 = 0.00048 * scale * (1.0 + rng.uniform(-spec.r_spread, spec.r_spread));
            let r1 = 0.00010 * scale * (1.0 + rng.uniform(-spec.r_spread, spec.r_spread));
            let leak_f = rng.uniform(1.0 / spec.leak_spread, spec.leak_spread);
            let mut leak = spec.leak_per_month * q / (30.0 * 24.0) * leak_f;
            if let Some((w, cf, rf, lf)) = spec.weak {
                if w == k {
                    cap *= cf;
                    r0 *= rf;
                    leak *= lf;
                }
            }
            base_cap.push(cap);
            base_r0.push(r0);
            base_r1.push(r1);
            // A 280 Ah prismatic LFP cell: ~5.4 kg, ~1000 J/(kg K).
            let mass = 5.4 * q / 290.0;
            cells.push(Cell {
                soc: (spec.soc + rng.uniform(-spec.soc_spread, spec.soc_spread)).clamp(-0.02, 1.02),
                cap_ah: cap,
                r0,
                r1,
                tau: 60.0 * rng.uniform(0.8, 1.2),
                vrc: 0.0,
                hyst: 0.0,
                leak_a: leak,
                temp_c: spec.temp_c + rng.uniform(-0.5, 0.5),
                c_th: 1000.0 * mass,
                g_th: 0.4 * (q / 290.0) * spec.cooling,
            });
        }
        let mut p = Self {
            cells,
            spec: spec.clone(),
            ambient_c: spec.ambient_c,
            fet_c: spec.ambient_c,
            bus_v: 0.0,
            short: false,
            i_now: 0.0,
            throughput_ah: 0.0,
            aged_fade: 0.0,
            aged_growth: 0.0,
            sums: (0.0, 0.0),
            base_cap,
            base_r0,
            base_r1,
        };
        p.age(spec.fade, spec.r_growth);
        p.update_sums();
        p
    }

    /// Set the ageing to `fade` / `growth` (from the base values).
    fn age(&mut self, fade: f64, growth: f64) {
        self.aged_fade = fade.clamp(0.0, 0.6);
        self.aged_growth = growth.max(0.0);
        for (k, c) in self.cells.iter_mut().enumerate() {
            c.cap_ah = self.base_cap[k] * (1.0 - self.aged_fade);
            c.r0 = self.base_r0[k] * (1.0 + self.aged_growth);
            c.r1 = self.base_r1[k] * (1.0 + self.aged_growth);
        }
    }

    /// The cells' voltage without the ohmic drop, summed (as of the last
    /// slow step).
    pub fn v_inner_sum(&self) -> f64 {
        self.sums.0
    }

    /// The cells' ohmic resistance, summed (as of the last slow step).
    pub fn r_sum(&self) -> f64 {
        self.sums.1
    }

    /// The pack's terminal voltage at `i`.
    pub fn v_term(&self, i: f64) -> f64 {
        self.sums.0 + i * self.sums.1
    }

    fn update_sums(&mut self) {
        self.sums = (self.cells.iter().map(|c| c.v_inner()).sum(), self.cells.iter().map(|c| c.r0_now()).sum());
    }

    /// One slow step of `dt` s with the mean current `i_mean`, the mean of
    /// its square `i2_mean` (both over the step) and the cells bleeding
    /// (`bleed_mask`, `bleed_a` each).
    pub fn step(&mut self, dt: f64, i_mean: f64, i2_mean: f64, bleed_mask: u16, bleed_a: f64) {
        for (k, c) in self.cells.iter_mut().enumerate() {
            let bleed = if bleed_mask >> k & 1 != 0 { bleed_a } else { 0.0 };
            let i_cell = i_mean - bleed - c.leak_a;
            c.soc += i_cell * dt / (c.cap_ah * 3600.0);
            c.soc = c.soc.clamp(-0.05, 1.05);
            let e = (-dt / c.tau).exp();
            c.vrc = c.vrc * e + c.r1 * i_mean * (1.0 - e);
            let dq = (i_mean * dt / (c.cap_ah * 3600.0)).abs();
            let target = HYST_V * i_mean.signum();
            if i_mean.abs() > 0.05 {
                c.hyst += (target - c.hyst) * (1.0 - (-dq / HYST_SOC).exp());
            }
            let r = c.r0_now();
            // The bleed resistor sits next to its cell.
            let heat = i2_mean * (r + c.r1) + bleed * 3.3;
            c.temp_c += (heat - c.g_th * (c.temp_c - self.ambient_c)) * dt / c.c_th;
        }
        // MOSFET board: 300 J/K, 1.0 W/K to the ambient.
        self.fet_c += (i2_mean * R_FET - 1.0 * (self.fet_c - self.ambient_c)) * dt / 300.0;
        self.throughput_ah += i_mean.abs() * dt / 3600.0;
        let cycles = self.throughput_ah / (2.0 * self.spec.nominal_ah);
        let fade = self.spec.fade + self.spec.fade_per_cycle * cycles;
        let growth = self.spec.r_growth + self.spec.r_growth_per_cycle * cycles;
        if (fade - self.aged_fade).abs() > 1e-4 || (growth - self.aged_growth).abs() > 1e-4 {
            self.age(fade, growth);
        }
        self.update_sums();
    }

    /// The bus for one millisecond: with the discharge MOSFET on (or charge
    /// current flowing) it is the pack's terminal; through the precharge it
    /// follows the pack with R_PRE × C_BUS; open it decays (the inverter's
    /// own draw, 2 s); a short holds it at 0.
    pub fn bus_step(&mut self, dsg: bool, pre: bool, i: f64) {
        let dt = 0.001;
        if self.short {
            self.bus_v = 0.0;
        } else if dsg || i > 0.0 {
            self.bus_v = self.v_term(i);
        } else if pre {
            let v = self.v_inner_sum();
            self.bus_v += (v - self.bus_v) * (1.0 - (-dt / (R_PRE * C_BUS)).exp());
        } else {
            self.bus_v *= (-dt / 2.0).exp();
        }
    }
}

/// How a cell's sense tap fails.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TapFault {
    /// The tap above the cell is open: the cell reads about 0, the cell
    /// above it reads both cells (the AFE's input filter divides the open
    /// node toward the lower one).
    Open,
    /// The reading is garbage (0..5000 mV, a new value each read).
    Garbage,
    /// The reading stays at its value when the fault started.
    Stuck,
    /// An offset (mV) on the reading.
    Offset(i32),
}

/// The AFE (SH367309) as the firmware reads it: per cell gain, offset,
/// noise, quantised to its 5/32 mV counts; tap faults; read failures.
pub struct Afe {
    pub gain: [f64; CELLS],
    pub offset_mv: [f64; CELLS],
    pub noise_mv: f64,
    pub tap: [Option<TapFault>; CELLS],
    stuck_at: [u16; CELLS],
    /// Reads fail (no answer, CRC) until this time (s).
    pub fail_until: f64,
    /// Each read fails with this probability (bursty noise on the bus).
    pub fail_p: f64,
    pub last: [u16; CELLS],
}

impl Afe {
    pub fn new(rng: &mut Rng, noise_mv: f64) -> Self {
        Self {
            gain: core::array::from_fn(|_| 1.0 + rng.uniform(-0.0005, 0.0005)),
            offset_mv: core::array::from_fn(|_| rng.uniform(-1.5, 1.5)),
            noise_mv,
            tap: [None; CELLS],
            stuck_at: [0; CELLS],
            fail_until: 0.0,
            fail_p: 0.0,
            last: [0; CELLS],
        }
    }

    /// A tap fault on `cell` from now on (None clears it).
    pub fn set_tap(&mut self, cell: usize, f: Option<TapFault>) {
        self.tap[cell] = f;
        self.stuck_at[cell] = self.last[cell];
    }

    /// The cell has a fault on its own reading or the one below it (an
    /// open tap shows on two cells).
    pub fn sense_ok(&self, cell: usize) -> bool {
        self.tap[cell].is_none() && !(cell > 0 && self.tap[cell - 1] == Some(TapFault::Open))
    }

    /// One read at time `t` (s) with the current `i` (A); None = it failed.
    pub fn read(&mut self, t: f64, pack: &Pack, i: f64, rng: &mut Rng) -> Option<[u16; CELLS]> {
        if t < self.fail_until || (self.fail_p > 0.0 && rng.chance(self.fail_p)) {
            return None;
        }
        let mut v = [0.0f64; CELLS];
        for (k, c) in pack.cells.iter().enumerate() {
            v[k] = c.v_term(i) * 1000.0;
        }
        let mut out = [0u16; CELLS];
        for k in 0..CELLS {
            let mut mv = v[k] * self.gain[k] + self.offset_mv[k] + rng.gauss() * self.noise_mv;
            match self.tap[k] {
                Some(TapFault::Open) => mv = rng.uniform(0.0, 8.0),
                Some(TapFault::Garbage) => mv = rng.uniform(0.0, 5000.0),
                Some(TapFault::Offset(o)) => mv += o as f64,
                _ => {}
            }
            if k > 0 && self.tap[k - 1] == Some(TapFault::Open) {
                mv += v[k - 1];
            }
            // The AFE's 5/32 mV counts (`measure::afe::counts_to_mv`).
            let counts = (mv.clamp(0.0, 10_000.0) * 32.0 / 5.0).round() as u32;
            out[k] = openseplos::measure::afe::counts_to_mv(counts.min(u16::MAX as u32) as u16);
            if self.tap[k] == Some(TapFault::Stuck) {
                out[k] = self.stuck_at[k];
            }
        }
        self.last = out;
        Some(out)
    }
}

/// The current-sense chip: offset, gain error, noise, a drift, read
/// failures; the firmware's calibrated value in 10 mA, clamped to ±320 A
/// as `measure::current::calibrate_current`.
pub struct Gauge {
    pub offset_a: f64,
    pub gain: f64,
    pub noise_a: f64,
    pub drift_a_per_h: f64,
    pub fail_until: f64,
}

impl Gauge {
    pub fn new(rng: &mut Rng) -> Self {
        Self { offset_a: rng.uniform(-0.05, 0.05), gain: 1.0 + rng.uniform(-0.002, 0.002), noise_a: 0.05, drift_a_per_h: 0.0, fail_until: 0.0 }
    }

    /// The offset now, the drift included.
    pub fn offset_at(&self, t: f64) -> f64 {
        self.offset_a + self.drift_a_per_h * t / 3600.0
    }

    /// The healthy reading's error bound (A) at `i`: what an invariant on
    /// the true current must allow for.
    pub fn error_a(&self, t: f64, i: f64) -> f64 {
        self.offset_at(t).abs() + (self.gain - 1.0).abs() * i.abs() + 3.0 * self.noise_a
    }

    /// One read of the mean current `i` (A); None = the read failed.
    pub fn read(&mut self, t: f64, i: f64, rng: &mut Rng) -> Option<i16> {
        if t < self.fail_until {
            return None;
        }
        let a = i * self.gain + self.offset_at(t) + rng.gauss() * self.noise_a;
        Some((a * 100.0).round().clamp(-32000.0, 32000.0) as i16)
    }
}

/// How an NTC fails.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NtcFault {
    /// Open: the ADC reads 4095.
    Open,
    /// Shorted: the ADC reads 0.
    Short,
    /// Off by this many °C.
    Offset(f64),
}

/// The NTC channels: four cell sensors (sensor j on cell 4j+1), ambient,
/// MOSFET board; 10 kΩ B3950 in a divider with 10 kΩ on the 12-bit ADC
/// (`measure::ntc`), 8 scans averaged.
pub struct Ntcs {
    pub offset_c: [f64; 6],
    pub fault: [Option<NtcFault>; 6],
    pub adc_noise: f64,
}

/// The cell each cell NTC sits on.
pub const NTC_CELL: [usize; 4] = [1, 5, 9, 13];
pub const NTC_AMBIENT: usize = 4;
pub const NTC_POWER: usize = 5;

impl Ntcs {
    pub fn new(rng: &mut Rng) -> Self {
        Self { offset_c: core::array::from_fn(|_| rng.uniform(-0.3, 0.3)), fault: [None; 6], adc_noise: 1.0 }
    }

    /// The true temperature at channel `ch` (°C).
    pub fn true_c(pack: &Pack, ch: usize) -> f64 {
        match ch {
            NTC_AMBIENT => pack.ambient_c + 1.0,
            NTC_POWER => pack.fet_c,
            j => pack.cells[NTC_CELL[j]].temp_c,
        }
    }

    pub fn healthy(&self, ch: usize) -> bool {
        self.fault[ch].is_none()
    }

    /// The ADC count for `temp_c` (the inverse of `ntc::adc_to_kelvin_x10`).
    fn adc_for(temp_c: f64) -> f64 {
        use openseplos::measure::ntc::NTC_TABLE;
        let x = (temp_c + 55.0).clamp(0.0, 180.0);
        let i = (x.floor() as usize).min(179);
        let f = x - i as f64;
        // Table units of 10 Ω; linear between entries.
        let r = (NTC_TABLE[i] as f64 * (1.0 - f) + NTC_TABLE[i + 1] as f64 * f) * 10.0;
        4095.0 * r / (r + 10_000.0)
    }

    /// Channel `ch` in 0.1 K, as the ADC task stores it.
    pub fn read(&self, pack: &Pack, ch: usize, rng: &mut Rng) -> i16 {
        let adc = match self.fault[ch] {
            Some(NtcFault::Open) => 4095.0,
            Some(NtcFault::Short) => 0.0,
            f => {
                let off = if let Some(NtcFault::Offset(o)) = f { o } else { 0.0 };
                Self::adc_for(Self::true_c(pack, ch) + self.offset_c[ch] + off) + rng.gauss() * self.adc_noise / 8f64.sqrt()
            }
        };
        openseplos::measure::ntc::adc_to_kelvin_x10(adc.round().clamp(0.0, 4095.0) as u16)
    }
}

/// The voltage across the discharge MOSFET (PB1) as the ADC count
/// (`outputs::mosfet_drive::across_fet_mv`: 0x108EA / 4096 mV a count).
pub fn across_adc(pack_v: f64, bus_v: f64) -> u16 {
    let mv = ((pack_v - bus_v) * 1000.0).max(0.0);
    (mv * 4096.0 / 0x108EA as f64).round().clamp(0.0, 4095.0) as u16
}
