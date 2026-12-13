//! DVCC: the charge voltage limit (CVL) and the charge and discharge
//! current limits (CCL, DCL) the BMS sends in 0x351, in both CAN protocols.
//!
//! The C firmware sends a fixed CVL (57.6 V) and only tapers CCL on the
//! highest cell. DVCC charges the way a charger with a BMS should:
//!
//! - **Absorption, then float.** CVL is the absorption voltage until the
//!   charge is done ([`FloatReason`]: cells balanced, tail current, a cell
//!   at the stop voltage, or the absorption time used up), then ramps down
//!   to float. Below `float_reset_soc` it goes back to absorption. This
//!   replaces C's cells-full latch (CCL 0 until SOC < 96 %, 0x08014B46 /
//!   0x0800D042), which switched the inverter off instead.
//! - **Top-cell regulation.** CVL is lowered so the highest cell settles
//!   below its alarm. With ESS solar chargers, which ignore CCL, this is
//!   the only control that works.
//! - **A full charge every `full_charge_interval_secs`**: a longer
//!   absorption, so the balancer can finish.
//! - **Current limits** from the cell voltages (near OVP / UVP), the
//!   temperatures, optionally the SOC, and the inverter's keepalive (half
//!   current when it stops). CCL never exceeds the charge curve on the
//!   highest cell (`derating::ChargeCurve`: the backstop, 1C of the rated
//!   capacity to 0 A at the cell stop; C's curve, 0x0801515E, in the
//!   `c-limits` build), or what replaces it when the cell's resistance is
//!   known (`charge::ccl`: the curve on the voltage less I x R, at most
//!   30 mV less).
//! - **Ramps.** CVL moves at `cvl_ramp_per_sec`; a current limit drops at
//!   once and rises at its ramp rate.
//!
//! `can::limits` builds the [`DvccConfig`] from the BMS config and applies
//! the BMS's hard stops on top. Design and closed-loop results:
//! `src/comms/can/VICTRON_CVL.md`.
//!
//! Units: CVL 0.1 V (564 = 56.4 V), CCL and DCL 0.1 A (500 = 50.0 A), cell
//! voltages mV, temperatures 0.1 °C.

use crate::config::types::InverterFeedback;

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

/// DVCC operating parameters. All voltages in mV, currents in 0.1A,
/// temperatures in 0.1°C (deci-Celsius).
#[derive(Clone, Copy)]
pub struct DvccConfig {
    /// Number of cells in series
    pub cells_in_series: u16,
    /// Maximum cell charge voltage in mV (e.g. 3650 for LiFePO4)
    pub max_cell_voltage_mv: u16,
    /// Float cell voltage in mV (e.g. 3375 for LiFePO4)
    pub float_cell_voltage_mv: u16,
    /// Time at max voltage before switching to float (seconds)
    pub float_transition_secs: u16,
    /// SOC threshold below which to exit float and return to absorption (permille)
    pub float_reset_soc: u16,
    /// Maximum charge current in 0.1A
    pub max_charge_current: u16,
    /// Maximum discharge current in 0.1A
    pub max_discharge_current: u16,
    /// Cell OVP threshold in mV (from BmsConfig)
    pub cell_ovp_mv: u16,
    /// Cell UVP threshold in mV (from BmsConfig)
    pub cell_uvp_mv: u16,
    /// Maximum ramp rate for CVL changes per second (0.1V units, 0 = instant)
    pub cvl_ramp_per_sec: u16,
    /// Maximum ramp rate for CCL changes per second (0.1A units, 0 = instant)
    pub ccl_ramp_per_sec: u16,
    /// After a CCL decrease, the CCL rises again only after this many
    /// seconds without another decrease (0 = at once). Near the top the
    /// target follows the highest cell, which moves a few mV every few
    /// seconds (and with the balancer's rotation): the CCL then holds the
    /// low points instead of jumping 50 <-> 72 A, which an inverter follows
    /// late and makes the current hunt (seen 2026-11-28).
    pub ccl_rise_hold_secs: u16,
    /// Maximum ramp rate for DCL changes per second (0.1A units, 0 = instant)
    pub dcl_ramp_per_sec: u16,
    /// Absorption only counts toward the float transition while the cell
    /// spread (max - min) is at most this many mV, so passive balancing can
    /// finish before CVL drops below the balancing start voltage.
    pub float_max_spread_mv: u16,
    /// Apply SOC-based CCL/DCL tapering (90-100 % / 0-10 %). Only sensible
    /// once the SOC estimate is trusted.
    pub soc_taper: bool,
    /// Longest time in the CV phase (the pack at the CVL sent, regulated,
    /// or the highest cell at `max_cell_voltage_mv`) before float, balanced
    /// or not (seconds), counted over one charge.
    pub max_absorption_secs: u16,
    /// Highest cell at or above this goes to float at once (mV). The
    /// charge curve reaches 0 A here (the backstop, `charge_curve`; C's
    /// curve at its own 0 A point, 3550 mV for LiFePO4, in parity runs).
    /// Because the curve holds a runaway cell just below it, the highest
    /// cell within `CELL_STOP_MARGIN_MV` of it for `cell_stop_hold_secs`
    /// also floats.
    pub cell_stop_mv: u16,
    /// See `cell_stop_mv` (seconds).
    pub cell_stop_hold_secs: u16,
    /// Top-cell regulation: in absorption, CVL is lowered so the highest
    /// cell settles here (mV); 0 disables it. Below `cell_stop_mv`, so the
    /// inverter's voltage loop holds a runaway cell instead of CCL on/off.
    pub top_cell_target_mv: u16,
    /// Charge end on tail current: float after `TAIL_SECS` at CVL with
    /// 0 < current < this (0.1 A, about C/20); 0 disables it.
    pub tail_current_da: u16,
    /// A full charge is due after this many seconds without one (a float
    /// that started Balanced or TailCurrent); 0 disables it.
    pub full_charge_interval_secs: u32,
    /// Ask the inverter for a full charge (Victron 0x360, Pylon 0x35C
    /// bit3) when the last one is this many seconds ago; it also makes the
    /// full charge due. 0 never asks. On a Victron ESS the charge most
    /// likely comes from the grid (`VICTRON_CVL.md`); set in days over
    /// Modbus 0xA000 (`storage::settings`).
    pub full_charge_request_secs: u32,
    /// The charge curve by the highest cell (`derating::ChargeCurve`): the
    /// backstop (0 A at `cell_stop_mv`, a C-rate of the rated capacity), or
    /// C's curve in the `c-limits` build; CCL never exceeds it on the raw
    /// highest cell. `None` disables the cap.
    pub charge_curve: Option<crate::charge::derating::ChargeCurve>,
    /// Temperatures (0.1 degC) where CCL reaches 0, cold and hot; the
    /// derating spans 10 degC inside them (see `temperature_charge_derating`,
    /// whose own zero points are 0 and 55 degC).
    pub charge_temp_zero_dc: (i16, i16),
    /// The same for DCL (`temperature_discharge_derating`: -20 and 65 degC).
    pub discharge_temp_zero_dc: (i16, i16),
    /// DCL reaches 0 at this SOC (permille) and tapers from
    /// [`DCL_SOC_TAPER_PERMILLE`] above it; 0 disables it. Set above the
    /// BMS's SOC low protection when that is on
    /// (`comms::can::limits::dvcc_config`), so the inverter stops before
    /// the discharge MOSFET opens.
    pub dcl_soc_zero_permille: u16,
}

/// Why DVCC last went to float.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FloatReason {
    None,
    /// Cells balanced at absorption voltage for `float_transition_secs`.
    Balanced,
    /// `max_absorption_secs` at absorption voltage.
    AbsorptionTime,
    /// Highest cell reached `cell_stop_mv`.
    CellStop,
    /// Tail current at CVL (`tail_current_da`).
    TailCurrent,
    /// Tail current while the top-cell regulation held CVL down: one cell
    /// limits the charge, the others are not full.
    TopCellTail,
}

impl FloatReason {
    /// Modbus 0xA005 (`dvcc_log`).
    pub fn code(self) -> u16 {
        match self {
            FloatReason::None => 0,
            FloatReason::Balanced => 1,
            FloatReason::AbsorptionTime => 2,
            FloatReason::CellStop => 3,
            FloatReason::TailCurrent => 4,
            FloatReason::TopCellTail => 5,
        }
    }

    /// For the firmware log.
    pub fn name(self) -> &'static str {
        match self {
            FloatReason::None => "none",
            FloatReason::Balanced => "balanced",
            FloatReason::AbsorptionTime => "absorption time",
            FloatReason::CellStop => "cell stop",
            FloatReason::TailCurrent => "tail current",
            FloatReason::TopCellTail => "top-cell tail",
        }
    }

    /// Whether this charge end means the whole pack was full (resets the
    /// full-charge interval). An absorption timeout or a runaway cell does not.
    pub fn is_full(self) -> bool {
        matches!(self, FloatReason::Balanced | FloatReason::TailCurrent)
    }
}

impl DvccConfig {
    /// Sensible defaults for a 16-cell LiFePO4 pack at 51.2V nominal.
    pub const fn default_lifepo4_16s() -> Self {
        Self {
            cells_in_series: 16,
            max_cell_voltage_mv: 3650,
            float_cell_voltage_mv: 3375,
            float_transition_secs: 300, // 5 minutes
            float_reset_soc: 900,       // 90%
            max_charge_current: 500,    // 50A
            max_discharge_current: 500, // 50A
            cell_ovp_mv: 3700,
            cell_uvp_mv: 2800,
            cvl_ramp_per_sec: 10,       // 1.0V/s
            ccl_ramp_per_sec: 50,       // 5.0A/s
            ccl_rise_hold_secs: 0,
            dcl_ramp_per_sec: 50,       // 5.0A/s
            float_max_spread_mv: 30,    // Seplos "equalization stop difference"
            soc_taper: true,
            max_absorption_secs: 7200,  // 2 h
            cell_stop_mv: 3700,         // = OVP here; the Seplos config uses 3550
            cell_stop_hold_secs: 600,   // 10 min
            charge_curve: None,
            top_cell_target_mv: 0,
            tail_current_da: 0,
            full_charge_interval_secs: 0,
            full_charge_request_secs: 0,
            charge_temp_zero_dc: (0, 550),
            discharge_temp_zero_dc: (-200, 650),
            dcl_soc_zero_permille: 0,
        }
    }
}

// ---------------------------------------------------------------------------
// DVCC state
// ---------------------------------------------------------------------------

/// Shortest float before a re-bulk (seconds).
pub const MIN_FLOAT_SECS: u16 = 600;
/// "Near the stop voltage" for `DvccConfig::cell_stop_hold_secs` (mV).
pub const CELL_STOP_MARGIN_MV: u16 = 10;
/// Seconds of tail current before float.
pub const TAIL_SECS: u16 = 120;
/// "At CVL" for the tail-current rule: pack within this of CVL (10 mV).
pub const TAIL_CVL_WINDOW_10MV: u16 = 20;
/// Top-cell regulation raises CVL again once the highest cell is this far
/// below the target (mV).
pub const TOP_CELL_DEADBAND_MV: u16 = 10;
/// It raises CVL by 0.1 V once per this many seconds (a MultiPlus reacts a
/// few seconds late, and the cells relax ~30 mV within ~10 s of a current
/// drop: at 0.1 V/s CVL was back at absorption before the cell had settled,
/// and the loop cycled every ~20 s, 2026-11-28).
pub const REG_RISE_SECS: u8 = 5;
/// After a step down, CVL rises again only after this long (s; the hold
/// dbus-serialbattery uses after a cut, 60 s).
pub const REG_RISE_HOLD_SECS: u8 = 60;
/// The start from the pack voltage (see `regulate_top_cell`) only when
/// CVL is more than this far above the pack (0.1 V): a charger that is
/// already near CVL reacts to the normal steps, and the jump to the pack
/// cut its current to a few A.
pub const REG_JUMP_ABOVE_PACK_DV: u16 = 5;
/// "Falling" for the regulation: the highest cell more than
/// `REG_SLOPE_NOISE_MV` below its value `REG_SLOPE_SECS` seconds ago.
pub const REG_SLOPE_SECS: usize = 3;
pub const REG_SLOPE_NOISE_MV: u16 = 2;
/// Down in proportion to the overshoot: 0.1 V of CVL per this many mV·s of
/// top-cell overshoot (10 mV over: 0.1 V per 5 s; 1 mV: per 50 s).
pub const REG_DOWN_MV_S: u32 = 50;
/// Fast steps instead when the cell is more than this over the target (mV;
/// the cell stop is 15 mV above it on the pack) ...
pub const REG_FAST_MV: u16 = 10;
/// ... or the pack is this far above the CVL sent (0.1 V): a charger that
/// does not follow CVL down (an ESS solar charger runs at CVL + 0.4 V). Not
/// 0.2 V: on the development pack the BMS's pack voltage read up to 0.21 V above
/// CVL in normal MultiPlus charging (53e7f7e, 2026-11-28 12:58), and that
/// set off fast steps and a 0 A dip.
pub const REG_ABOVE_CVL_DV: u16 = 4;
/// ... or the cell rose more than this in `REG_SLOPE_SECS` (mV).
pub const REG_FAST_RISE_MV: u16 = 5;
/// ... for this many seconds in a row above the target.
pub const REG_FAST_RISE_SECS: u8 = 3;
/// Lowest CVL the top-cell regulation goes to, per cell (mV): below the
/// rest voltage of any charged LFP cell, so it never asks for discharge
/// in practice (a Victron charger just stops charging below the pack).
pub const REG_FLOOR_CELL_MV: u16 = 3200;
/// Absorption -> float goes down at this rate (pack mV per second; 56.0 ->
/// 54.0 V in about 33 min), as dbus-serialbattery. A step far below the
/// pack voltage can make a Victron ESS discharge the battery into the grid
/// to reach CVL (diyBMS never sends a CVL below the pack for that reason).
pub const FLOAT_RAMP_MV_PER_S: u32 = 1;
/// Victron ESS with DC-coupled PV feed-in runs the solar chargers at CVL
/// + 0.4 V (48 V systems, GX manual DVCC 12.6) and does not apply CCL to
/// them: the top-cell regulation must be able to go that far below the
/// cells (0.1 V).
pub const REG_ESS_OFFSET_DV: u16 = 4;
/// "Balanced" holds its timer while the spread is at most this much above
/// the window, and the highest cell this close below absorption (mV): the
/// cell readings move a few mV (dbus-serialbattery: 10 mV, restart at 13).
pub const BALANCED_HYST_MV: u16 = 5;
/// Absorption limit while a full charge is due (s): a long balancing
/// absorption (Victron: 4-8 h a month on a heavily cycled ESS).
pub const LONG_ABSORPTION_SECS: u16 = 6 * 3600;

/// The CCL (0.1 A) for the rest of a due full charge's absorption once
/// the top-cell regulation was active: C/25, four fifths of the tail
/// current C/20 (`DvccConfig::tail_current_da`); no cap without a tail
/// current.
///
/// On the development pack (2026-12-13, a full-charge request, one cell
/// ahead) the regulation cut CVL to the pack voltage, the cell relaxed, CVL
/// rose again and the charger came back at 20-30 A (the CCL was 50-90 A):
/// four cycles of ~90 s, 0 <-> 30 A, the cell 3.536 V past its target, and
/// the charge ended on the cell stop after 16 min with the cells 60 mV
/// apart. The current never stayed below C/20 for the 3 min the SOC's full
/// sync needs (`soc::ekf::FULL_HOLD_MS`), so the SOC stayed at 99 %. At C/25
/// the cell's I x R and RC rise is a third of that at 30 A, the regulation
/// holds it, the balancer gets the long absorption, and the current sits
/// in the window of the SOC's full sync.
///
/// Only while a full charge is due: an everyday charge ends on the
/// regulated tail (`FloatReason::TopCellTail`) as before. The cap keeps a
/// due charge from ending on the tail current (its CCL is below C/20): it
/// ends balanced, on the absorption time or on a cell stop.
pub fn regulated_absorption_ccl(config: &DvccConfig) -> u16 {
    if config.tail_current_da == 0 {
        u16::MAX
    } else {
        (config.tail_current_da as u32 * 4 / 5).max(1) as u16
    }
}
/// Charge current (0.1 A) that ends the DCL hold at empty (`dcl_empty`).
pub const DCL_EMPTY_CHARGE_DA: i16 = 20;
/// The DCL taper above `DvccConfig::dcl_soc_zero_permille` (permille).
pub const DCL_SOC_TAPER_PERMILLE: u16 = 40;
/// Once the SOC reached the DCL zero point, DCL stays 0 until the SOC is
/// this far above it (permille) or the pack charges: the estimate creeps up
/// a few permille at rest as the cells recover.
pub const DCL_SOC_RELEASE_PERMILLE: u16 = 20;
/// SOC below which a due full charge re-bulks (permille).
pub const FULL_DUE_REBULK_SOC: u16 = 980;

/// A charge that stopped before float (sunset, a PV-limited day) ends
/// after this long discharging: its absorption time and the timers of
/// that charge start again from 0 at the next one. Before 2026-12-06 they
/// were kept until a float or a restart, so the next day's absorption
/// ended early on the time, and a due full charge could add up its long
/// absorption over several days.
pub const CHARGE_END_DISCHARGE_SECS: u16 = 1800;
/// Discharging for [`CHARGE_END_DISCHARGE_SECS`]: more than this (0.1 A).
pub const CHARGE_END_DISCHARGE_DA: i16 = 20;

/// DVCC runtime state. Call `update()` every second.
pub struct DvccState {
    /// Current output CVL in 0.1V
    pub cvl: u16,
    /// Current output CCL in 0.1A
    pub ccl: u16,
    /// Current output DCL in 0.1A
    pub dcl: u16,
    /// Seconds at absorption voltage with the cells balanced (resets when
    /// the spread opens or the highest cell drops below absorption)
    pub at_max_voltage_secs: u16,
    /// Seconds in the CV phase in this charge, balanced or not (resets on
    /// float, on re-bulk, and after [`CHARGE_END_DISCHARGE_SECS`]
    /// discharging)
    pub absorb_secs: u16,
    /// Seconds discharging in a row outside float
    /// ([`CHARGE_END_DISCHARGE_SECS`]).
    pub discharge_secs: u16,
    /// Whether we're in float mode (CVL reduced to float voltage)
    pub in_float: bool,
    /// Seconds in the current float
    pub float_secs: u16,
    /// Seconds with the highest cell near the stop voltage (this charge)
    pub near_stop_secs: u16,
    /// Seconds at CVL with tail current
    pub tail_secs: u16,
    /// Top-cell regulated CVL ceiling (0.1 V)
    pub cvl_reg: u16,
    /// Seconds since the last full charge (`FloatReason::is_full`)
    pub secs_since_full: u32,
    /// A full charge is due (`full_charge_interval_secs` passed)
    pub full_charge_due: bool,
    /// A full-charge manual trigger ([`Self::set_manual_request`]):
    /// asks the inverter now, until the full charge it asks for ends (any
    /// charge end, as for a due one) or it is stopped manually.
    pub manual_request: bool,
    /// Why the last float started.
    pub float_reason: FloatReason,
    /// DCL held at 0 after the lowest cell reached the DCL zero point,
    /// until it is back above the derating start or the pack charges.
    pub dcl_empty: bool,
    /// The same for the SOC zero point (`DvccConfig::dcl_soc_zero_permille`).
    pub dcl_soc_empty: bool,
    /// The phase CVL (absorption or float) in pack mV: it follows a
    /// re-bulk at once but goes down to float at `FLOAT_RAMP_MV_PER_S`.
    pub phase_cvl_mv: u32,
    /// The top-cell regulation held CVL below the phase CVL in the last
    /// step (for `dvcc_log`).
    pub regulating: bool,
    /// Seconds left before the CCL may rise again
    /// (`DvccConfig::ccl_rise_hold_secs`).
    pub ccl_hold_secs: u16,
    /// Seconds before the top-cell regulation may raise CVL again
    /// (`REG_RISE_SECS`).
    pub reg_rise_wait: u8,
    /// The highest cell in the last `REG_SLOPE_SECS` steps (oldest first).
    pub reg_mx_hist: [u16; REG_SLOPE_SECS],
    /// Top-cell overshoot not yet turned into a CVL step (mV·s).
    pub reg_acc: u32,
    /// Seconds in a row the highest cell rose fast above the target.
    pub reg_fast_secs: u8,
    /// The CCL limiters of the last step (0.1 A, [`ccl_part`] order; for
    /// Modbus 0xA060) and the one that set the target.
    pub ccl_parts: [u16; CCL_PARTS],
    pub ccl_binding: u8,
    /// The top-cell regulation was active in this absorption while a full
    /// charge is due: CCL at most [`regulated_absorption_ccl`] until the
    /// charge ends ([`ccl_part::REGULATED`]).
    pub reg_capped: bool,
}

/// The CCL limiters, in [`DvccState::ccl_parts`].
pub const CCL_PARTS: usize = 9;
pub mod ccl_part {
    /// The configured charge current (cfg+0xCC).
    pub const MAX: u8 = 0;
    /// Linear to 0 at the cell OVP, from 200 mV below it (raw highest cell).
    pub const OVP: u8 = 1;
    /// The temperature window (the config's charge alarms).
    pub const TEMPERATURE: u8 = 2;
    pub const SOC: u8 = 3;
    /// Half while the GX keepalive is lost.
    pub const COMM: u8 = 4;
    /// The charge curve (the backstop; C's with `c-limits`) on the raw
    /// highest cell, or `charge::ccl`'s on the compensated one
    /// (`DvccInputs::ccl_curve_da`).
    pub const CURVE: u8 = 5;
    /// The state-of-power limit (`DvccInputs::ccl_sop_da`).
    pub const SOP: u8 = 6;
    /// The cold C-rate limit (`DvccInputs::ccl_cold_da`).
    pub const COLD: u8 = 7;
    /// C/25 for the rest of a due full charge's absorption once the
    /// top-cell regulation was active ([`DvccState::reg_capped`]).
    pub const REGULATED: u8 = 8;
}

impl DvccState {
    pub const fn new() -> Self {
        Self {
            cvl: 0,
            ccl: 0,
            dcl: 0,
            at_max_voltage_secs: 0,
            absorb_secs: 0,
            discharge_secs: 0,
            in_float: false,
            float_secs: 0,
            near_stop_secs: 0,
            tail_secs: 0,
            cvl_reg: 0,
            secs_since_full: 0,
            full_charge_due: false,
            manual_request: false,
            float_reason: FloatReason::None,
            dcl_empty: false,
            dcl_soc_empty: false,
            phase_cvl_mv: 0,
            regulating: false,
            ccl_hold_secs: 0,
            reg_rise_wait: 0,
            reg_mx_hist: [0; REG_SLOPE_SECS],
            reg_acc: 0,
            reg_fast_secs: 0,
            ccl_parts: [0; CCL_PARTS],
            ccl_binding: 0,
            reg_capped: false,
        }
    }

    /// Resume the full-charge interval after a restart
    /// (`crate::storage::full_charge`): `secs` since the last full charge are added
    /// to what this run counted so far.
    pub fn restore_since_full(&mut self, secs: u32, config: &DvccConfig) {
        self.secs_since_full = self.secs_since_full.saturating_add(secs);
        self.check_full_charge_due(config);
    }

    /// Ask the inverter for a full charge now: the last one is
    /// `DvccConfig::full_charge_request_secs` ago, or a request was started
    /// manually (not in float: the request waits for the re-bulk, which a
    /// due full charge raises to `FULL_DUE_REBULK_SOC`).
    pub fn full_charge_request(&self, config: &DvccConfig) -> bool {
        (self.manual_request || Self::reached(self.secs_since_full, config.full_charge_request_secs)) && !self.in_float
    }

    /// Start (`true`) or stop a manual full-charge trigger (Modbus 0xA003,
    /// `storage::full_charge`). Started, a full charge is due at once (long
    /// absorption); stopped, it is due only if the interval says so.
    pub fn set_manual_request(&mut self, on: bool, config: &DvccConfig) {
        self.manual_request = on;
        self.full_charge_due = on;
        self.check_full_charge_due(config);
    }

    /// `secs` reached a threshold that is not 0 (0 = off).
    fn reached(secs: u32, threshold: u32) -> bool {
        threshold > 0 && secs >= threshold
    }

    /// Due after the interval, or once the request goes out.
    fn check_full_charge_due(&mut self, config: &DvccConfig) {
        if Self::reached(self.secs_since_full, config.full_charge_interval_secs)
            || Self::reached(self.secs_since_full, config.full_charge_request_secs)
        {
            self.full_charge_due = true;
        }
    }

    /// Initialize CVL/CCL/DCL to configured maximums (call once at startup).
    pub fn init(&mut self, config: &DvccConfig) {
        self.cvl = pack_voltage_from_cell(config.max_cell_voltage_mv, config.cells_in_series);
        self.ccl = config.max_charge_current;
        self.dcl = config.max_discharge_current;
        self.at_max_voltage_secs = 0;
        self.absorb_secs = 0;
        self.discharge_secs = 0;
        self.in_float = false;
        self.float_secs = 0;
        self.near_stop_secs = 0;
        self.tail_secs = 0;
        self.cvl_reg = self.cvl;
        self.secs_since_full = 0;
        self.full_charge_due = false;
        self.manual_request = false;
        self.float_reason = FloatReason::None;
        self.dcl_empty = false;
        self.dcl_soc_empty = false;
        self.phase_cvl_mv = self.cvl as u32 * 100;
        self.regulating = false;
        self.ccl_hold_secs = 0;
        self.reg_rise_wait = 0;
        self.reg_mx_hist = [0; REG_SLOPE_SECS];
        self.reg_acc = 0;
        self.reg_fast_secs = 0;
    }

    /// Main DVCC update — call once per second.
    ///
    /// Computes target CVL/CCL/DCL from cell/temperature/SOC state, then
    /// rate-limits the transition from current values.
    pub fn update(&mut self, config: &DvccConfig, inputs: &DvccInputs) {
        // --- Target CVL ---
        let target_cvl = self.compute_target_cvl(config, inputs);

        // --- Target CCL ---
        // A due full charge, once the top cell was regulated: C/25 until
        // the charge ends (`regulated_absorption_ccl`).
        if self.in_float || !self.full_charge_due {
            self.reg_capped = false;
        } else if self.regulating {
            self.reg_capped = true;
        }
        self.ccl_parts = Self::ccl_limits(config, inputs);
        if self.reg_capped {
            self.ccl_parts[ccl_part::REGULATED as usize] = regulated_absorption_ccl(config);
        }
        let (k, target_ccl) = self.ccl_parts.iter().copied().enumerate().min_by_key(|&(_, v)| v).unwrap_or((0, 0));
        self.ccl_binding = k as u8;

        // --- Target DCL ---
        let target_dcl = self.compute_target_dcl(config, inputs);

        // --- Rate-limited ramp ---
        // Current limits drop at once and only rise at the ramp rate, so a
        // limit is never above its target (the BMS protection side wins).
        self.cvl = ramp_toward(self.cvl, target_cvl, config.cvl_ramp_per_sec);
        self.ccl = self.step_ccl(target_ccl, config);
        self.dcl = ramp_up_only(self.dcl, target_dcl, config.dcl_ramp_per_sec);
    }

    /// The CCL: down at once; up only after `ccl_rise_hold_secs` without a
    /// decrease, then at `ccl_ramp_per_sec`.
    fn step_ccl(&mut self, target: u16, config: &DvccConfig) -> u16 {
        if target < self.ccl {
            self.ccl_hold_secs = config.ccl_rise_hold_secs;
            return target;
        }
        if self.ccl_hold_secs > 0 {
            self.ccl_hold_secs -= 1;
            return self.ccl;
        }
        ramp_up_only(self.ccl, target, config.ccl_ramp_per_sec)
    }

    /// Target CVL. One step per second, in this order:
    ///
    /// 1. count towards the next due full charge;
    /// 2. the absorption timers (near the stop voltage, balanced);
    /// 3. the phase CVL (absorption, or ramping down to float);
    /// 4. the top-cell regulation, which may hold CVL below the phase CVL;
    /// 5. the time in the constant-voltage phase, and at tail current;
    /// 6. charge done: go to float (and why);
    /// 7. re-bulk: back to absorption when SOC drops;
    /// 8. the CVL to send.
    fn compute_target_cvl(&mut self, config: &DvccConfig, inputs: &DvccInputs) -> u16 {
        let cells = config.cells_in_series;
        let absorption_cvl = pack_voltage_from_cell(config.max_cell_voltage_mv, cells);
        let float_cvl = pack_voltage_from_cell(config.float_cell_voltage_mv, cells);
        if self.cvl_reg == 0 {
            self.cvl_reg = absorption_cvl;
        }

        self.count_full_charge_interval(config);
        let at_absorption = self.update_absorption_timers(config, inputs);
        let phase_cvl = self.update_phase_cvl(if self.in_float { float_cvl } else { absorption_cvl });
        let regulating = self.regulate_top_cell(config, inputs, phase_cvl);
        self.regulating = regulating;
        self.update_cv_timers(config, inputs, at_absorption, regulating);
        self.check_charge_done(config, inputs, regulating, float_cvl);
        self.check_rebulk(config, inputs, at_absorption);

        if self.in_float {
            phase_cvl.min(self.cvl_reg)
        } else {
            // A cell above OVP: CVL down by the excess (cell mV / 100 ->
            // pack 0.1 V) to pull the pack back.
            let cvl = if inputs.max_cell_voltage_mv > config.cell_ovp_mv {
                let excess_mv = inputs.max_cell_voltage_mv - config.cell_ovp_mv;
                absorption_cvl.saturating_sub((excess_mv / 100).min(absorption_cvl))
            } else {
                absorption_cvl
            };
            cvl.min(self.cvl_reg)
        }
    }

    /// Step 1: a full charge is due `full_charge_interval_secs` after the
    /// last one (or when the request goes out, if that is earlier).
    fn count_full_charge_interval(&mut self, config: &DvccConfig) {
        self.secs_since_full = self.secs_since_full.saturating_add(1);
        self.check_full_charge_due(config);
    }

    /// Step 2: time with the highest cell near the stop voltage, and time
    /// near absorption with the cells balanced (so passive balancing can
    /// finish before float). Returns whether the highest cell is at
    /// absorption voltage.
    fn update_absorption_timers(&mut self, config: &DvccConfig, inputs: &DvccInputs) -> bool {
        let spread = inputs.max_cell_voltage_mv.saturating_sub(inputs.min_cell_voltage_mv);
        if !self.in_float {
            if inputs.max_cell_voltage_mv >= config.cell_stop_mv.saturating_sub(CELL_STOP_MARGIN_MV) {
                self.near_stop_secs = self.near_stop_secs.saturating_add(1);
            } else {
                self.near_stop_secs = 0;
            }
        }
        let near_absorption =
            inputs.max_cell_voltage_mv.saturating_add(BALANCED_HYST_MV) >= config.max_cell_voltage_mv;
        if near_absorption && spread <= config.float_max_spread_mv {
            self.at_max_voltage_secs = self.at_max_voltage_secs.saturating_add(1);
        } else if !(near_absorption && spread <= config.float_max_spread_mv + BALANCED_HYST_MV) {
            self.at_max_voltage_secs = 0;
        }
        inputs.max_cell_voltage_mv >= config.max_cell_voltage_mv
    }

    /// Step 3: the phase CVL (0.1 V) follows a rise at once and goes down
    /// at `FLOAT_RAMP_MV_PER_S`.
    fn update_phase_cvl(&mut self, target_cvl: u16) -> u16 {
        let target_mv = target_cvl as u32 * 100;
        if self.phase_cvl_mv == 0 || target_mv >= self.phase_cvl_mv {
            self.phase_cvl_mv = target_mv;
        } else {
            self.phase_cvl_mv = self.phase_cvl_mv.saturating_sub(FLOAT_RAMP_MV_PER_S).max(target_mv);
        }
        (self.phase_cvl_mv / 100) as u16
    }

    /// Step 4: top-cell regulation, in absorption **and** float. An
    /// integrator on the highest cell: CVL goes down by about half the
    /// pack-level overshoot (cells × error) per second, and up 0.1 V/s once
    /// the cell is `TOP_CELL_DEADBAND_MV` below the target, at most to the
    /// phase CVL. Returns whether it holds CVL below the phase CVL.
    ///
    /// In float too: with one cell a few % ahead, the others are still on
    /// the flat part of the curve when it reaches the knee, so even float
    /// voltage (54.0 V = 15 × 3.354 + 3.69 V) would push it to OVP, and
    /// only the charge curve (CCL on and off) would stop it.
    fn regulate_top_cell(&mut self, config: &DvccConfig, inputs: &DvccInputs, phase_cvl: u16) -> bool {
        let cells = config.cells_in_series;
        if config.top_cell_target_mv == 0 {
            self.cvl_reg = phase_cvl;
            return false;
        }
        // Anti-windup: going down stops at cells × the lowest cell minus
        // REG_ESS_OFFSET_DV (dbus-serialbattery clamps at cells × lowest
        // cell; the offset because an ESS solar charger holds the pack up
        // to 0.4 V above CVL), and at REG_FLOOR_CELL_MV, below the rest
        // voltage of any full pack. The floor only stops a decrease and
        // never raises CVL: with the pack held above CVL that would push
        // CVL up every second.
        let floor = pack_voltage_from_cell(REG_FLOOR_CELL_MV, cells)
            .max(pack_voltage_from_cell(inputs.min_cell_voltage_mv, cells).saturating_sub(REG_ESS_OFFSET_DV));
        let (mx, tgt) = (inputs.max_cell_voltage_mv, config.top_cell_target_mv);
        if mx > tgt {
            // Start from the pack, not from the phase CVL, when CVL is far
            // above it: a PV- or CCL-limited charger only reacts once CVL
            // comes down to it, which from 56.0 V at 0.1 V/s takes 10-20 s.
            let pack_dv = inputs.pack_voltage_10mv / 10;
            if inputs.pack_voltage_10mv > 0 && self.cvl_reg > pack_dv + REG_JUMP_ABOVE_PACK_DV {
                self.cvl_reg = pack_dv + 1;
            }
            // Down while the cell is not yet falling: about half the
            // pack-level overshoot per second, at least 0.1 V. Once it falls
            // (by more than the noise in `REG_SLOPE_SECS`), hold: the
            // charger is following, and going on down while it catches up
            // cut its current to a few A and made the loop cycle
            // (2026-11-28, a MultiPlus some seconds late). A charger that
            // does not follow (PV-limited, above CVL) keeps the cell rising,
            // so CVL keeps going down.
            let falling = mx.saturating_add(REG_SLOPE_NOISE_MV) < self.reg_mx_hist[0];
            // Fast (about half the pack-level overshoot per second, at least
            // 0.1 V) when the charger runs above CVL (an ESS solar charger at
            // CVL + 0.4 V: only CVL slows it) or the cell nears the stop;
            // else in proportion to the overshoot, integrated (10 mV over:
            // 0.1 V per 5 s). With a MultiPlus some seconds late, 0.1 V per
            // second for any overshoot took CVL 0.8 V down before the cell
            // turned and cut the charge to 0 A (12:09 2026-11-28, PV-limited
            // at ~19 A: a 70 s cycle 0 <-> 19 A, cell stop after 5 min).
            let pack_dv = inputs.pack_voltage_10mv / 10;
            let above_cvl = inputs.pack_voltage_10mv > 0 && pack_dv >= self.cvl.saturating_add(REG_ABOVE_CVL_DV);
            // ... or the cell still rises fast: a charger that does not
            // follow (PV-limited, above CVL); a MultiPlus slows it within
            // a few seconds.
            // Only once it lasts: a MultiPlus ramping to a PV-limited
            // current lifts the cell fast at the crossing too, but follows
            // the first steps within ~3 s.
            // (The history is 0 for the first seconds after a start: not
            // known, so not a fast rise.)
            if self.reg_mx_hist[0] != 0 && mx >= self.reg_mx_hist[0].saturating_add(REG_FAST_RISE_MV) {
                self.reg_fast_secs = self.reg_fast_secs.saturating_add(1);
            } else {
                self.reg_fast_secs = 0;
            }
            let rising_fast = self.reg_fast_secs >= REG_FAST_RISE_SECS;
            let urgent = above_cvl || rising_fast || mx > tgt + REG_FAST_MV;
            let step = if falling {
                0
            } else if urgent {
                // The full pack-level overshoot per second, at least 0.2 V:
                // this charger has not followed so far.
                self.reg_acc = 0;
                ((mx - tgt) as u32 * cells as u32 / 100).max(2) as u16
            } else {
                self.reg_acc = self.reg_acc.saturating_add((mx - tgt) as u32);
                let step = (self.reg_acc / REG_DOWN_MV_S) as u16;
                self.reg_acc %= REG_DOWN_MV_S;
                step
            };
            self.cvl_reg = self.cvl_reg.saturating_sub(step).max(floor.min(self.cvl_reg));
            if step > 0 {
                self.reg_rise_wait = REG_RISE_HOLD_SECS;
            }
        } else if mx.saturating_add(TOP_CELL_DEADBAND_MV) < tgt {
            self.reg_acc = 0;
            self.reg_fast_secs = 0;
            if self.reg_rise_wait > 0 {
                self.reg_rise_wait -= 1;
            } else {
                self.cvl_reg = self.cvl_reg.saturating_add(1);
                self.reg_rise_wait = REG_RISE_SECS - 1;
            }
        }
        self.reg_mx_hist.rotate_left(1);
        self.reg_mx_hist[REG_SLOPE_SECS - 1] = mx;
        self.cvl_reg = self.cvl_reg.min(phase_cvl);
        self.cvl_reg < phase_cvl
    }

    /// Step 5: time in the constant-voltage phase, and time there at tail
    /// current.
    ///
    /// The CV phase: the pack within `TAIL_CVL_WINDOW_10MV` of the CVL sent
    /// (absorption, or regulated down for a runaway cell), or the highest
    /// cell at absorption voltage. Counting "highest cell at absorption"
    /// alone never started while the regulation held the pack below it.
    ///
    /// Tail current: in the CV phase, charging below `tail_current_da`,
    /// while DVCC's own CCL is above it (a CCL derated by the curve or by
    /// temperature also gives a low current at CVL, with the pack not
    /// full).
    fn update_cv_timers(&mut self, config: &DvccConfig, inputs: &DvccInputs, at_absorption: bool, regulating: bool) {
        let pack_at_cvl = inputs.pack_voltage_10mv > 0
            && inputs.pack_voltage_10mv as u32 + TAIL_CVL_WINDOW_10MV as u32 >= self.cvl as u32 * 10;
        if !self.in_float && (pack_at_cvl || at_absorption || regulating) {
            self.absorb_secs = self.absorb_secs.saturating_add(1);
        }
        // A charge that stopped before float ends after a sustained
        // discharge (not at the CVL: an ESS at absorption can discharge
        // into a load for a while and still be charging the day after).
        if self.in_float || inputs.current_da >= 0 || pack_at_cvl {
            if inputs.current_da >= 0 {
                self.discharge_secs = 0;
            }
        } else if inputs.current_da < -CHARGE_END_DISCHARGE_DA {
            self.discharge_secs = self.discharge_secs.saturating_add(1);
            if self.discharge_secs == CHARGE_END_DISCHARGE_SECS {
                self.reg_capped = false;
                self.absorb_secs = 0;
                self.near_stop_secs = 0;
                self.at_max_voltage_secs = 0;
            }
        }
        // (The state-of-power limit holding the highest cell at its target
        // is the cell voltage limiting the current, as in the CV phase:
        // its CCL just above the current does not make it "derated".)
        let sop_binds = self.ccl_binding == ccl_part::SOP;
        if !self.in_float
            && config.tail_current_da > 0
            && (self.ccl > config.tail_current_da || sop_binds)
            && pack_at_cvl
            && inputs.current_da > 0
            && (inputs.current_da as u16) < config.tail_current_da
        {
            self.tail_secs = self.tail_secs.saturating_add(1);
        } else {
            self.tail_secs = 0;
        }
    }

    /// Step 6: the charge is done, go to float. In order: a cell at the
    /// stop voltage (at once), cells balanced, tail current (while the top
    /// cell is regulated it ends the charge, but not as a full one), the
    /// absorption time (so a pack that does not balance still floats).
    fn check_charge_done(&mut self, config: &DvccConfig, inputs: &DvccInputs, regulating: bool, float_cvl: u16) {
        if self.in_float {
            self.float_secs = self.float_secs.saturating_add(1);
            return;
        }
        let max_absorption = if self.full_charge_due {
            LONG_ABSORPTION_SECS.max(config.max_absorption_secs)
        } else {
            config.max_absorption_secs
        };
        let tail = self.tail_secs >= TAIL_SECS;
        let reason = if inputs.max_cell_voltage_mv >= config.cell_stop_mv
            || self.near_stop_secs >= config.cell_stop_hold_secs
        {
            FloatReason::CellStop
        } else if self.at_max_voltage_secs >= config.float_transition_secs {
            FloatReason::Balanced
        } else if tail && regulating && !self.full_charge_due {
            FloatReason::TopCellTail
        } else if tail && !regulating {
            // (While a full charge is due, a regulated tail does not end
            // the charge: the pack keeps absorbing, up to
            // LONG_ABSORPTION_SECS, to balance. Before 2026-11-28 it fell
            // through to here and ended as a full charge.)
            FloatReason::TailCurrent
        } else if self.absorb_secs >= max_absorption {
            FloatReason::AbsorptionTime
        } else {
            return;
        };
        self.in_float = true;
        if reason == FloatReason::CellStop && inputs.pack_voltage_10mv > 0 {
            // The regulation did not hold the cell: no more charge at once,
            // CVL from the pack voltage down the float ramp. Not a step to
            // float: CVL far below the pack makes an ESS discharge the
            // battery to reach it (2026-11-28: 56.0 -> 54.0 V at a cell
            // stop, ~8 A for minutes against a 141 W load). The top-cell
            // regulation still holds the cell in float.
            // max-then-min, not `clamp`: clamp panics (a reset) when the
            // float CVL is above the phase CVL; then the lower one wins.
            self.phase_cvl_mv = (inputs.pack_voltage_10mv as u32 * 10).max(float_cvl as u32 * 100).min(self.phase_cvl_mv);
            self.cvl_reg = self.cvl_reg.min((self.phase_cvl_mv / 100) as u16);
        } else if reason == FloatReason::CellStop {
            self.phase_cvl_mv = float_cvl as u32 * 100;
        }
        self.float_secs = 0;
        self.float_reason = reason;
        self.absorb_secs = 0;
        self.discharge_secs = 0;
        self.near_stop_secs = 0;
        self.tail_secs = 0;
        // A full charge resets the interval. While one is due, any charge
        // end completes the attempt: an unbalanced pack that hit the
        // absorption time, or a runaway cell, would not do better by
        // repeating it (and on a request, from the grid).
        if reason.is_full() || self.full_charge_due {
            self.secs_since_full = 0;
            self.full_charge_due = false;
            self.manual_request = false;
        }
    }

    /// Step 7: back to absorption once SOC is below `float_reset_soc`
    /// (higher while a full charge is due), after at least
    /// `MIN_FLOAT_SECS` in float and with no cell at absorption, so a low
    /// SOC estimate at full cannot make it hunt.
    fn check_rebulk(&mut self, config: &DvccConfig, inputs: &DvccInputs, at_absorption: bool) {
        let rebulk_soc = if self.full_charge_due {
            FULL_DUE_REBULK_SOC.max(config.float_reset_soc)
        } else {
            config.float_reset_soc
        };
        if inputs.soc_permille < rebulk_soc && self.in_float && self.float_secs >= MIN_FLOAT_SECS && !at_absorption {
            self.in_float = false;
            self.at_max_voltage_secs = 0;
            self.absorb_secs = 0;
        }
    }

    /// The CCL limiters ([`ccl_part`]): the configured maximum, the
    /// cell-voltage, temperature, SOC, comm-loss and charge-curve limits,
    /// and `charge::ccl`'s; the target is the lowest.
    fn ccl_limits(config: &DvccConfig, inputs: &DvccInputs) -> [u16; CCL_PARTS] {
        let max = config.max_charge_current;

        // Start with configured maximum, then take minimum of all derating sources

        // 1. Cell voltage derating: linear reduction from 100% to 0% as
        //    max cell approaches OVP
        //    On the highest cell less I x R when `charge::ccl` gives it
        //    (`ovp_taper_mv`: at most 30 mV less, none from the top-cell
        //    target up), as the charge curve. On the raw voltage it starts
        //    at 3400 mV on the development pack (OVP 3600) and held the charge at
        //    ~144 A of 180 A on the plateau (dvcc_sim).
        let ccl_voltage = cell_voltage_charge_derating(
            if inputs.ovp_taper_mv != 0 { inputs.ovp_taper_mv } else { inputs.max_cell_voltage_mv },
            config.cell_ovp_mv,
            max,
        );

        // 2. Temperature derating
        let (lo, hi) = config.charge_temp_zero_dc;
        let ccl_temp = temperature_charge_derating(
            inputs.min_temp_deci_c.saturating_sub(lo),
            inputs.max_temp_deci_c.saturating_add(550 - hi),
            max,
        );

        // 3. SOC tapering: reduce charge current above 90% SOC (linear to 0 at 100%)
        let ccl_soc = if !config.soc_taper {
            max
        } else {
            soc_charge_derating(inputs.soc_permille, max)
        };

        // 4. Comm loss derating: reduce to 50% if GX is offline
        let ccl_comm = if inputs.gx_comm_loss {
            max / 2
        } else {
            max
        };

        // 5. Never more than the charge curve on the highest cell: the
        //    backstop, 0 A at the cell stop (C's curve with `c-limits`, so
        //    DVCC is at least as strict as C there); or what `charge::ccl`
        //    puts in its place (the curve on the voltage less I x R), which
        //    is never more than the curve 30 mV lower and, from the top-cell
        //    target up, the curve itself.
        let ccl_c = match (config.charge_curve, inputs.ccl_curve_da) {
            (Some(_), v) if v != u16::MAX => v,
            (Some(curve), _) => curve.limit_da(inputs.max_cell_voltage_mv),
            (None, _) => max,
        };

        [max, ccl_voltage, ccl_temp, ccl_soc, ccl_comm, ccl_c, inputs.ccl_sop_da, inputs.ccl_cold_da, u16::MAX]
    }

    /// Target DCL from cell voltage, temperature and SOC.
    fn compute_target_dcl(&mut self, config: &DvccConfig, inputs: &DvccInputs) -> u16 {
        let max = config.max_discharge_current;

        // 1. Cell voltage derating: linear reduction as min cell approaches UVP
        let dcl_voltage = cell_voltage_discharge_derating(
            inputs.min_cell_voltage_mv,
            config.cell_uvp_mv,
            max,
        );
        // Hysteresis at empty: once the lowest cell reached the zero point,
        // DCL stays 0 until it is back above the derating start (200 mV
        // higher) or the pack charges. Without it the cells recover above
        // the zero point as soon as the load stops, DCL comes back, the load
        // pulls them down again: about 30 on/off cycles per discharge in
        // `dvcc_sim`.
        if dcl_voltage == 0 {
            self.dcl_empty = true;
        } else if inputs.min_cell_voltage_mv >= config.cell_uvp_mv.saturating_add(200)
            || inputs.current_da > DCL_EMPTY_CHARGE_DA
        {
            self.dcl_empty = false;
        }
        let dcl_voltage = if self.dcl_empty { 0 } else { dcl_voltage };

        // 2. Temperature derating
        let (lo, hi) = config.discharge_temp_zero_dc;
        let dcl_temp = temperature_discharge_derating(
            inputs.min_temp_deci_c.saturating_sub(lo + 200),
            inputs.max_temp_deci_c.saturating_add(650 - hi),
            max,
        );

        // 3. SOC tapering: reduce discharge current below 10% SOC (linear to 0 at 0%)
        let dcl_soc = if config.soc_taper {
            soc_discharge_derating(inputs.soc_permille, max)
        } else {
            max
        };

        // 4. Comm loss derating
        let dcl_comm = if inputs.gx_comm_loss {
            max / 2
        } else {
            max
        };

        // 5. Above the BMS's SOC low protection (when it is on): 0 at the
        // zero point, the full current DCL_SOC_TAPER_PERMILLE above it.
        let zero = config.dcl_soc_zero_permille;
        let dcl_soc_floor = if zero == 0 {
            max
        } else {
            let soc = inputs.soc_permille;
            if soc <= zero {
                self.dcl_soc_empty = true;
            } else if soc >= zero + DCL_SOC_RELEASE_PERMILLE || inputs.current_da > DCL_EMPTY_CHARGE_DA {
                self.dcl_soc_empty = false;
            }
            let above = soc.saturating_sub(zero).min(DCL_SOC_TAPER_PERMILLE) as u32;
            if self.dcl_soc_empty { 0 } else { (max as u32 * above / DCL_SOC_TAPER_PERMILLE as u32) as u16 }
        };

        dcl_voltage.min(dcl_temp).min(dcl_soc).min(dcl_comm).min(dcl_soc_floor).min(max)
    }
}

// ---------------------------------------------------------------------------
// DVCC inputs snapshot
// ---------------------------------------------------------------------------

/// Snapshot of BMS state needed for DVCC computation.
#[derive(Clone, Copy)]
pub struct DvccInputs {
    /// Highest cell voltage in mV
    pub max_cell_voltage_mv: u16,
    /// Lowest cell voltage in mV
    pub min_cell_voltage_mv: u16,
    /// Minimum temperature across all sensors (0.1°C, e.g. -50 = -5.0°C)
    pub min_temp_deci_c: i16,
    /// Maximum temperature across all sensors (0.1°C)
    pub max_temp_deci_c: i16,
    /// State of charge in permille (0-1000)
    pub soc_permille: u16,
    /// GX communication lost (keepalive timeout)
    pub gx_comm_loss: bool,
    /// Pack voltage (10 mV); 0 = unknown (disables the tail-current rule)
    pub pack_voltage_10mv: u16,
    /// Pack current (0.1 A, + = charge)
    pub current_da: i16,
    /// What replaces the charge curve on the raw voltage (0.1 A,
    /// `charge::ccl`); `u16::MAX`: the curve on `max_cell_voltage_mv`, here.
    pub ccl_curve_da: u16,
    /// The state-of-power limit (0.1 A, `charge::ccl`; `u16::MAX` none).
    pub ccl_sop_da: u16,
    /// The cold C-rate limit (0.1 A, `charge::ccl`; `u16::MAX` none).
    pub ccl_cold_da: u16,
    /// The highest cell less I x R (mV, `charge::ccl`) for the taper to
    /// the cell OVP; 0: `max_cell_voltage_mv`.
    pub ovp_taper_mv: u16,
}

impl DvccInputs {
    /// Build from runtime state and inverter feedback.
    pub fn from_feedback(
        max_cell_mv: u16,
        min_cell_mv: u16,
        min_temp: i16,
        max_temp: i16,
        soc_permille: u16,
        feedback: &InverterFeedback,
    ) -> Self {
        Self {
            max_cell_voltage_mv: max_cell_mv,
            min_cell_voltage_mv: min_cell_mv,
            min_temp_deci_c: min_temp,
            max_temp_deci_c: max_temp,
            soc_permille,
            gx_comm_loss: feedback.has_received_keepalive && !feedback.gx_alive,
            pack_voltage_10mv: 0,
            current_da: 0,
            ccl_curve_da: u16::MAX,
            ccl_sop_da: u16::MAX,
            ccl_cold_da: u16::MAX,
            ovp_taper_mv: 0,
        }
    }

    /// Add pack voltage (10 mV) and current (0.1 A, + = charge).
    pub fn with_pack(mut self, pack_voltage_10mv: u16, current_da: i16) -> Self {
        self.pack_voltage_10mv = pack_voltage_10mv;
        self.current_da = current_da;
        self
    }
}

// ---------------------------------------------------------------------------
// Derating functions
// ---------------------------------------------------------------------------

/// Convert cell voltage (mV) to pack voltage (0.1V units).
fn pack_voltage_from_cell(cell_mv: u16, cells: u16) -> u16 {
    // cell_mv * cells / 100 gives 0.1V units
    // e.g. 3650mV * 16 cells = 58400mV = 584 in 0.1V
    ((cell_mv as u32 * cells as u32) / 100) as u16
}

/// Linear CCL derating based on max cell voltage approaching OVP.
///
/// Returns max_current when cell is below start threshold,
/// linearly reduces to 0 at OVP.
///
/// Start threshold = OVP - 200mV (e.g. 3500mV for 3700mV OVP).
fn cell_voltage_charge_derating(max_cell_mv: u16, ovp_mv: u16, max_current: u16) -> u16 {
    let start = ovp_mv.saturating_sub(200); // Begin derating 200mV below OVP
    if max_cell_mv <= start {
        max_current
    } else if max_cell_mv >= ovp_mv {
        0
    } else {
        let range = (ovp_mv - start) as u32;
        let distance = (max_cell_mv - start) as u32;
        ((max_current as u32 * (range - distance)) / range) as u16
    }
}

/// Linear DCL derating based on min cell voltage approaching UVP.
///
/// Returns max_current when cell is above start threshold,
/// linearly reduces to 0 at UVP.
///
/// Start threshold = UVP + 200mV (e.g. 3000mV for 2800mV UVP).
fn cell_voltage_discharge_derating(min_cell_mv: u16, uvp_mv: u16, max_current: u16) -> u16 {
    let start = uvp_mv.saturating_add(200); // Begin derating 200mV above UVP
    if min_cell_mv >= start {
        max_current
    } else if min_cell_mv <= uvp_mv {
        0
    } else {
        let range = (start - uvp_mv) as u32;
        let distance = (min_cell_mv - uvp_mv) as u32;
        ((max_current as u32 * distance) / range) as u16
    }
}

/// Temperature-based charge current derating.
///
/// Limits:
/// - Below 0°C: no charging (most LiFePO4 spec)
/// - 0°C to 5°C: linear ramp from 0% to 50%
/// - 5°C to 10°C: linear ramp from 50% to 100%
/// - Above 45°C: linear ramp from 100% to 0% at 55°C
fn temperature_charge_derating(min_temp: i16, max_temp: i16, max_current: u16) -> u16 {
    // Cold limit (based on minimum temperature)
    let cold_factor = if min_temp <= 0 {
        0u32
    } else if min_temp < 50 {
        // 0°C to 5°C: 0% to 50%
        (min_temp as u32 * 500) / 50
    } else if min_temp < 100 {
        // 5°C to 10°C: 50% to 100%
        500 + ((min_temp as u32 - 50) * 500) / 50
    } else {
        1000
    };

    // Hot limit (based on maximum temperature)
    let hot_factor = if max_temp >= 550 {
        0u32
    } else if max_temp > 450 {
        // 45°C to 55°C: 100% to 0%
        ((550 - max_temp as u32) * 1000) / 100
    } else {
        1000
    };

    let factor = cold_factor.min(hot_factor);
    ((max_current as u32 * factor) / 1000) as u16
}

/// Temperature-based discharge current derating.
///
/// Limits:
/// - Below -20°C: no discharging
/// - -20°C to -10°C: linear ramp from 0% to 100%
/// - Above 55°C: linear ramp from 100% to 0% at 65°C
fn temperature_discharge_derating(min_temp: i16, max_temp: i16, max_current: u16) -> u16 {
    let cold_factor = if min_temp <= -200 {
        0u32
    } else if min_temp < -100 {
        ((min_temp as i32 + 200) as u32 * 1000) / 100
    } else {
        1000
    };

    let hot_factor = if max_temp >= 650 {
        0u32
    } else if max_temp > 550 {
        ((650 - max_temp as u32) * 1000) / 100
    } else {
        1000
    };

    let factor = cold_factor.min(hot_factor);
    ((max_current as u32 * factor) / 1000) as u16
}

/// SOC-based charge current tapering.
///
/// Above 90% SOC (900 permille), linearly reduce from 100% to 0% at 100% SOC.
fn soc_charge_derating(soc_permille: u16, max_current: u16) -> u16 {
    if soc_permille <= 900 {
        max_current
    } else if soc_permille >= 1000 {
        0
    } else {
        let remaining = (1000 - soc_permille) as u32; // 0..100
        ((max_current as u32 * remaining) / 100) as u16
    }
}

/// SOC-based discharge current tapering.
///
/// Below 10% SOC (100 permille), linearly reduce from 100% to 0% at 0% SOC.
fn soc_discharge_derating(soc_permille: u16, max_current: u16) -> u16 {
    if soc_permille >= 100 {
        max_current
    } else if soc_permille == 0 {
        0
    } else {
        ((max_current as u32 * soc_permille as u32) / 100) as u16
    }
}

/// Follow `target` at once when it is lower, otherwise ramp up by at most
/// `max_step` (0 = instant).
fn ramp_up_only(current: u16, target: u16, max_step: u16) -> u16 {
    if target <= current {
        target
    } else {
        ramp_toward(current, target, max_step)
    }
}

/// Rate-limited ramp: move `current` toward `target` by at most `max_step`.
/// If `max_step` is 0, jump immediately.
fn ramp_toward(current: u16, target: u16, max_step: u16) -> u16 {
    if max_step == 0 {
        return target;
    }
    if target > current {
        let delta = target - current;
        current + delta.min(max_step)
    } else if target < current {
        let delta = current - target;
        current - delta.min(max_step)
    } else {
        current
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    /// The interval resumes after a restart (`crate::storage::full_charge`).
    #[test]
    fn full_charge_interval_resumes() {
        let mut cfg = default_config();
        cfg.full_charge_interval_secs = 14 * 86_400;
        let mut st = DvccState::new();
        st.init(&cfg);
        st.restore_since_full(13 * 86_400, &cfg);
        assert!(!st.full_charge_due);
        st.restore_since_full(86_400, &cfg);
        assert!(st.full_charge_due);
        cfg.full_charge_interval_secs = 0;
        let mut st = DvccState::new();
        st.init(&cfg);
        st.restore_since_full(100 * 86_400, &cfg);
        assert!(!st.full_charge_due, "interval off");
    }

    fn default_config() -> DvccConfig {
        DvccConfig::default_lifepo4_16s()
    }

    fn default_inputs() -> DvccInputs {
        DvccInputs {
            max_cell_voltage_mv: 3300,
            min_cell_voltage_mv: 3300,
            min_temp_deci_c: 250, // 25°C
            max_temp_deci_c: 250,
            soc_permille: 500,
            gx_comm_loss: false,
            pack_voltage_10mv: 0,
            current_da: 0,
            ccl_curve_da: u16::MAX,
            ccl_sop_da: u16::MAX,
            ccl_cold_da: u16::MAX,
            ovp_taper_mv: 0,
        }
    }

    // --- pack_voltage_from_cell ---

    #[test]
    fn test_pack_voltage_16s_lifepo4() {
        // 3.650V * 16 = 58.4V → 584 in 0.1V
        assert_eq!(pack_voltage_from_cell(3650, 16), 584);
    }

    #[test]
    fn test_pack_voltage_16s_float() {
        // 3.375V * 16 = 54.0V → 540 in 0.1V
        assert_eq!(pack_voltage_from_cell(3375, 16), 540);
    }

    // --- ramp_toward ---

    #[test]
    fn test_ramp_up() {
        assert_eq!(ramp_toward(100, 200, 30), 130);
    }

    #[test]
    fn test_ramp_down() {
        assert_eq!(ramp_toward(200, 100, 30), 170);
    }

    #[test]
    fn test_ramp_at_target() {
        assert_eq!(ramp_toward(100, 100, 30), 100);
    }

    #[test]
    fn test_ramp_small_gap() {
        assert_eq!(ramp_toward(100, 110, 30), 110); // gap < step
    }

    #[test]
    fn test_ramp_instant() {
        assert_eq!(ramp_toward(100, 500, 0), 500);
    }

    // --- cell_voltage_charge_derating ---

    #[test]
    fn test_ccl_voltage_well_below() {
        // 3300mV, OVP=3700 → start=3500 → full current
        assert_eq!(cell_voltage_charge_derating(3300, 3700, 500), 500);
    }

    #[test]
    fn test_ccl_voltage_at_start() {
        assert_eq!(cell_voltage_charge_derating(3500, 3700, 500), 500);
    }

    #[test]
    fn test_ccl_voltage_midway() {
        // 3600 is halfway between 3500 and 3700 → 50%
        assert_eq!(cell_voltage_charge_derating(3600, 3700, 500), 250);
    }

    #[test]
    fn test_ccl_voltage_at_ovp() {
        assert_eq!(cell_voltage_charge_derating(3700, 3700, 500), 0);
    }

    #[test]
    fn test_ccl_voltage_above_ovp() {
        assert_eq!(cell_voltage_charge_derating(3800, 3700, 500), 0);
    }

    // --- cell_voltage_discharge_derating ---

    #[test]
    fn test_dcl_voltage_well_above() {
        // 3300mV, UVP=2800 → start=3000 → full current
        assert_eq!(cell_voltage_discharge_derating(3300, 2800, 500), 500);
    }

    #[test]
    fn test_dcl_voltage_at_start() {
        assert_eq!(cell_voltage_discharge_derating(3000, 2800, 500), 500);
    }

    #[test]
    fn test_dcl_voltage_midway() {
        // 2900 is halfway between 2800 and 3000 → 50%
        assert_eq!(cell_voltage_discharge_derating(2900, 2800, 500), 250);
    }

    #[test]
    fn test_dcl_voltage_at_uvp() {
        assert_eq!(cell_voltage_discharge_derating(2800, 2800, 500), 0);
    }

    #[test]
    fn test_dcl_voltage_below_uvp() {
        assert_eq!(cell_voltage_discharge_derating(2700, 2800, 500), 0);
    }

    // --- temperature_charge_derating ---

    #[test]
    fn test_charge_temp_freezing() {
        // Below 0°C: no charging
        assert_eq!(temperature_charge_derating(-10, 250, 500), 0);
    }

    #[test]
    fn test_charge_temp_cold() {
        // At 2.5°C (25 deci-C): should be 25% (midway of 0-5°C → 0-50% range)
        assert_eq!(temperature_charge_derating(25, 250, 500), 125);
    }

    #[test]
    fn test_charge_temp_normal() {
        // 25°C: full current
        assert_eq!(temperature_charge_derating(250, 250, 500), 500);
    }

    #[test]
    fn test_charge_temp_hot() {
        // 50°C max: halfway between 45-55°C → 50%
        assert_eq!(temperature_charge_derating(250, 500, 500), 250);
    }

    #[test]
    fn test_charge_temp_very_hot() {
        // 55°C max: no charging
        assert_eq!(temperature_charge_derating(250, 550, 500), 0);
    }

    // --- temperature_discharge_derating ---

    #[test]
    fn test_discharge_temp_very_cold() {
        assert_eq!(temperature_discharge_derating(-200, 250, 500), 0);
    }

    #[test]
    fn test_discharge_temp_cold() {
        // -15°C (=-150 deci-C): halfway between -20 and -10 → 50%
        assert_eq!(temperature_discharge_derating(-150, 250, 500), 250);
    }

    #[test]
    fn test_discharge_temp_normal() {
        assert_eq!(temperature_discharge_derating(250, 250, 500), 500);
    }

    #[test]
    fn test_discharge_temp_hot() {
        // max=60°C (600): halfway between 55-65°C → 50%
        assert_eq!(temperature_discharge_derating(250, 600, 500), 250);
    }

    // --- soc_charge_derating ---

    #[test]
    fn test_soc_charge_at_50() {
        assert_eq!(soc_charge_derating(500, 500), 500);
    }

    #[test]
    fn test_soc_charge_at_90() {
        assert_eq!(soc_charge_derating(900, 500), 500);
    }

    #[test]
    fn test_soc_charge_at_95() {
        // 95% → 50% remaining to full → 50% of max
        assert_eq!(soc_charge_derating(950, 500), 250);
    }

    #[test]
    fn test_soc_charge_at_100() {
        assert_eq!(soc_charge_derating(1000, 500), 0);
    }

    // --- soc_discharge_derating ---

    #[test]
    fn test_soc_discharge_at_50() {
        assert_eq!(soc_discharge_derating(500, 500), 500);
    }

    #[test]
    fn test_soc_discharge_at_10() {
        assert_eq!(soc_discharge_derating(100, 500), 500);
    }

    #[test]
    fn test_soc_discharge_at_5() {
        // 5% → 50% of max
        assert_eq!(soc_discharge_derating(50, 500), 250);
    }

    #[test]
    fn test_soc_discharge_at_0() {
        assert_eq!(soc_discharge_derating(0, 500), 0);
    }

    // --- DvccState full integration ---

    #[test]
    fn test_dvcc_init() {
        let config = default_config();
        let mut state = DvccState::new();
        state.init(&config);
        assert_eq!(state.cvl, 584); // 3650 * 16 / 100
        assert_eq!(state.ccl, 500);
        assert_eq!(state.dcl, 500);
        assert!(!state.in_float);
    }

    #[test]
    fn test_dvcc_normal_operation() {
        let config = default_config();
        let mut state = DvccState::new();
        state.init(&config);
        let inputs = default_inputs();

        state.update(&config, &inputs);

        // Mid-pack, 25°C, 50% SOC — everything at max (subject to ramp)
        assert!(state.ccl > 0);
        assert!(state.dcl > 0);
        assert!(state.cvl > 0);
    }

    #[test]
    fn test_dvcc_float_transition() {
        let config = default_config();
        let mut state = DvccState::new();
        state.init(&config);

        let mut inputs = default_inputs();
        inputs.max_cell_voltage_mv = 3650; // At max
        inputs.min_cell_voltage_mv = 3630; // Balanced (spread 20 mV)
        inputs.soc_permille = 950; // Above float_reset_soc (900)

        // Run for float_transition_secs
        for _ in 0..=config.float_transition_secs {
            state.update(&config, &inputs);
        }

        assert!(state.in_float);
        // CVL should be ramping toward float (540)
        assert!(state.cvl < 584);
    }

    #[test]
    fn test_dvcc_no_float_until_balanced() {
        let config = default_config();
        let mut state = DvccState::new();
        state.init(&config);

        let mut inputs = default_inputs();
        inputs.max_cell_voltage_mv = 3650;
        inputs.min_cell_voltage_mv = 3550; // 100 mV spread: still balancing
        inputs.soc_permille = 950;
        for _ in 0..=config.float_transition_secs * 2 {
            state.update(&config, &inputs);
        }
        assert!(!state.in_float);

        inputs.min_cell_voltage_mv = 3625; // spread 25 mV: balanced
        for _ in 0..=config.float_transition_secs {
            state.update(&config, &inputs);
        }
        assert!(state.in_float);
    }

    #[test]
    fn test_dvcc_soc_taper_can_be_disabled() {
        let mut config = default_config();
        config.soc_taper = false;
        config.ccl_ramp_per_sec = 0;
        config.dcl_ramp_per_sec = 0;
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.soc_permille = 990;
        state.update(&config, &inputs);
        assert_eq!(state.ccl, config.max_charge_current);
        inputs.soc_permille = 20;
        state.update(&config, &inputs);
        assert_eq!(state.dcl, config.max_discharge_current);
    }

    #[test]
    fn test_dvcc_float_reset_on_low_soc() {
        let config = default_config();
        let mut state = DvccState::new();
        state.init(&config);
        state.in_float = true;

        let mut inputs = default_inputs();
        inputs.soc_permille = 600; // Below float_reset_soc (900)

        // Not before MIN_FLOAT_SECS in float.
        state.update(&config, &inputs);
        assert!(state.in_float);
        state.float_secs = MIN_FLOAT_SECS;
        state.update(&config, &inputs);
        assert!(!state.in_float);
    }

    #[test]
    fn test_dvcc_comm_loss_derating() {
        let config = default_config();
        let mut state = DvccState::new();
        state.init(&config);

        let mut inputs = default_inputs();
        inputs.gx_comm_loss = true;

        for _ in 0..20 {
            state.update(&config, &inputs);
        }

        // Should settle at 50% of max
        assert_eq!(state.ccl, 250);
        assert_eq!(state.dcl, 250);
    }

    #[test]
    fn test_dvcc_low_soc_discharge_taper() {
        let config = default_config();
        let mut state = DvccState::new();
        state.init(&config);

        let mut inputs = default_inputs();
        inputs.soc_permille = 50; // 5%

        for _ in 0..20 {
            state.update(&config, &inputs);
        }

        // DCL should be 50% of max (250)
        assert_eq!(state.dcl, 250);
    }

    #[test]
    fn test_dvcc_high_soc_charge_taper() {
        let config = default_config();
        let mut state = DvccState::new();
        state.init(&config);

        let mut inputs = default_inputs();
        inputs.soc_permille = 950; // 95%

        for _ in 0..20 {
            state.update(&config, &inputs);
        }

        // CCL should be 50% of max (250)
        assert_eq!(state.ccl, 250);
    }

    #[test]
    fn test_dvcc_ramp_limits_transition() {
        let config = default_config(); // ccl_ramp_per_sec = 50
        let mut state = DvccState::new();
        state.init(&config); // ccl starts at 500

        let mut inputs = default_inputs();
        inputs.max_cell_voltage_mv = 3700; // at OVP: target CCL = 0

        // Limits drop at once...
        state.update(&config, &inputs);
        assert_eq!(state.ccl, 0);

        // ...and come back at the ramp rate (5.0 A/s).
        inputs.max_cell_voltage_mv = default_inputs().max_cell_voltage_mv;
        state.update(&config, &inputs);
        assert_eq!(state.ccl, 50);
        for _ in 0..9 {
            state.update(&config, &inputs);
        }
        assert_eq!(state.ccl, 500);
    }

    #[test]
    fn test_dvcc_cell_voltage_penalty() {
        let config = default_config();
        let mut state = DvccState::new();
        state.init(&config);

        let mut inputs = default_inputs();
        inputs.max_cell_voltage_mv = 3800; // 100mV above OVP

        for _ in 0..100 {
            state.update(&config, &inputs);
        }

        // A cell above the stop voltage ends the charge: float, not just
        // the 0.1 V absorption penalty.
        assert!(state.in_float);
        assert_eq!(state.float_reason, FloatReason::CellStop);
        assert_eq!(state.cvl, 540);
    }

    /// The Seplos LiFePO4 setup: absorption 3500, stop 3550, C curve cap
    /// (as the `c-limits` build; the default build's backstop:
    /// `test_dvcc_never_above_the_backstop`).
    fn seplos_config() -> DvccConfig {
        let mut c = default_config();
        c.max_cell_voltage_mv = 3500;
        c.cell_ovp_mv = 3650;
        c.max_charge_current = 1800;
        c.cell_stop_mv = 3550;
        c.charge_curve = Some(crate::charge::derating::ChargeCurve::C(&crate::charge::derating::DERATING_CURVE_LIFEPO4));
        c.soc_taper = false;
        c.ccl_ramp_per_sec = 0;
        c
    }

    /// Parity (the `c-limits` build's curve): CCL never exceeds the C curve
    /// (C: 100 A at 3450, 40 A at 3500, 0 at 3550).
    #[test]
    fn test_dvcc_never_above_c_curve() {
        let config = seplos_config();
        for mv in (3300..3600).step_by(5) {
            let mut state = DvccState::new();
            state.init(&config);
            let mut inputs = default_inputs();
            inputs.max_cell_voltage_mv = mv;
            inputs.min_cell_voltage_mv = mv - 40;
            state.update(&config, &inputs);
            let c = crate::charge::derating::interpolate_derating_curve(mv, &crate::charge::derating::DERATING_CURVE_LIFEPO4)
                .min(180) * 10;
            assert!(state.ccl <= c, "{} mV: DVCC {} > C {}", mv, state.ccl, c);
        }
    }

    /// The default build's backstop (stop 3535 mV, 180 A configured): CCL
    /// never above it on the raw highest cell, 0 from the stop up; on 100,
    /// 200 and 290 Ah the same taper as a C-rate (0.3C 50 mV below the
    /// stop).
    #[test]
    fn test_dvcc_never_above_the_backstop() {
        use crate::charge::derating::ChargeCurve;
        for ah100 in [10_000u16, 20_000, 29_000] {
            let mut config = seplos_config();
            config.cell_stop_mv = 3535;
            config.charge_curve = Some(ChargeCurve::backstop(3535, ah100, 1800));
            let curve = config.charge_curve.unwrap();
            for mv in (3300..3600).step_by(5) {
                let mut state = DvccState::new();
                state.init(&config);
                let mut inputs = default_inputs();
                inputs.max_cell_voltage_mv = mv;
                inputs.min_cell_voltage_mv = mv - 40;
                state.update(&config, &inputs);
                assert!(state.ccl <= curve.limit_da(mv), "{ah100}: {mv} mV: DVCC {} > {}", state.ccl, curve.limit_da(mv));
                if mv >= 3535 {
                    assert_eq!(state.ccl, 0, "{mv}");
                }
                if mv == 3485 {
                    assert_eq!(state.ccl_parts[ccl_part::CURVE as usize] as u32, ah100 as u32 * 3 / 100, "{ah100}");
                }
            }
        }
    }

    /// A cell stop with the phase CVL below the float CVL (a bank block or
    /// a config edge): no panic, the lower CVL wins.
    #[test]
    fn cell_stop_with_phase_below_float_does_not_panic() {
        let config = seplos_config();
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.pack_voltage_10mv = 5600;
        inputs.max_cell_voltage_mv = 3400;
        state.update(&config, &inputs);
        let float_mv = pack_voltage_from_cell(config.float_cell_voltage_mv, config.cells_in_series) as u32 * 100;
        state.phase_cvl_mv = float_mv - 1000;
        let before = state.phase_cvl_mv;
        inputs.max_cell_voltage_mv = config.cell_stop_mv;
        state.check_charge_done(&config, &inputs, false, (float_mv / 100) as u16);
        assert!(state.in_float);
        assert!(state.phase_cvl_mv <= before);
    }

    /// A charge that stops in the CV phase before float (sunset) does not
    /// carry its absorption time into the next day: after
    /// CHARGE_END_DISCHARGE_SECS discharging the next charge starts from 0.
    /// A shorter discharge (a load, a cloud) keeps it.
    #[test]
    fn absorption_time_ends_with_the_charge() {
        let config = seplos_config();
        let mut state = DvccState::new();
        state.init(&config);
        let mut absorbing = default_inputs();
        absorbing.soc_permille = 980;
        absorbing.max_cell_voltage_mv = 3510;
        absorbing.min_cell_voltage_mv = 3440; // unbalanced: only the time ends it
        let mut night = default_inputs();
        night.current_da = -50;
        night.pack_voltage_10mv = 5280;
        let half = config.max_absorption_secs / 2;
        for _ in 0..half {
            state.update(&config, &absorbing);
        }
        assert_eq!(crate::charge::dvcc_log::Phase::of(&state), crate::charge::dvcc_log::Phase::Absorption);
        // A short discharge keeps the time.
        for _ in 0..CHARGE_END_DISCHARGE_SECS - 1 {
            state.update(&config, &night);
        }
        assert_eq!(state.absorb_secs, half);
        state.update(&config, &absorbing);
        // A long one ends the charge.
        for _ in 0..CHARGE_END_DISCHARGE_SECS {
            state.update(&config, &night);
        }
        assert_eq!(state.absorb_secs, 0);
        assert_eq!(crate::charge::dvcc_log::Phase::of(&state), crate::charge::dvcc_log::Phase::Bulk);
        assert!(!state.in_float);
        // The next day absorbs the whole time again.
        for _ in 0..config.max_absorption_secs - 1 {
            state.update(&config, &absorbing);
        }
        assert!(!state.in_float, "ended early on yesterday's time");
        state.update(&config, &absorbing);
        assert_eq!((state.in_float, state.float_reason), (true, FloatReason::AbsorptionTime));
    }

    /// An unbalanced pack (spread > window) still floats after the
    /// absorption time, and a runaway cell floats at once.
    #[test]
    fn test_dvcc_float_without_balance() {
        let config = seplos_config();
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.soc_permille = 980;
        inputs.max_cell_voltage_mv = 3510;
        inputs.min_cell_voltage_mv = 3440; // 70 mV spread
        for _ in 0..config.max_absorption_secs - 1 {
            state.update(&config, &inputs);
        }
        assert!(!state.in_float);
        state.update(&config, &inputs);
        assert!(state.in_float);
        assert_eq!(state.float_reason, FloatReason::AbsorptionTime);

        let mut state = DvccState::new();
        state.init(&config);
        inputs.max_cell_voltage_mv = 3550;
        state.update(&config, &inputs);
        assert_eq!(state.float_reason, FloatReason::CellStop);
    }

    /// The C curve holds a runaway cell just below the stop voltage; it
    /// floats after cell_stop_hold_secs near it instead of 2 h absorption.
    #[test]
    fn test_dvcc_float_near_stop() {
        let config = seplos_config();
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.soc_permille = 980;
        inputs.max_cell_voltage_mv = 3545;
        inputs.min_cell_voltage_mv = 3450;
        for _ in 0..config.cell_stop_hold_secs - 1 {
            state.update(&config, &inputs);
        }
        assert!(!state.in_float);
        state.update(&config, &inputs);
        assert!(state.in_float);
        assert_eq!(state.float_reason, FloatReason::CellStop);
    }

    fn seplos_full_config() -> DvccConfig {
        let mut c = seplos_config();
        c.top_cell_target_mv = 3530;
        c.tail_current_da = 145; // 290 Ah / 20
        c.full_charge_interval_secs = 14 * 86_400;
        c
    }

    /// Tail current ends absorption only at CVL: low current because PV is
    /// weak (pack below CVL) does not count.
    #[test]
    fn test_dvcc_tail_current() {
        let config = seplos_full_config();
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.soc_permille = 970;
        inputs.max_cell_voltage_mv = 3505;
        inputs.min_cell_voltage_mv = 3460; // 45 mV: not balanced
        // Weak PV: 10 A but the pack is at 54.5 V, well below CVL 56.0.
        let weak = inputs.with_pack(5450, 100);
        for _ in 0..TAIL_SECS * 3 {
            state.update(&config, &weak);
        }
        assert!(!state.in_float);
        // At CVL with 10 A < 14.5 A: float after TAIL_SECS.
        let mut inputs = default_inputs();
        inputs.soc_permille = 970;
        inputs.max_cell_voltage_mv = 3505;
        inputs.min_cell_voltage_mv = 3460;
        let tail = inputs.with_pack(5595, 100);
        for _ in 0..TAIL_SECS {
            state.update(&config, &tail);
        }
        assert!(state.in_float);
        assert_eq!(state.float_reason, FloatReason::TailCurrent);
        assert_eq!(state.secs_since_full, 0);
    }

    /// The state-of-power limit holding the highest cell (`charge::ccl`)
    /// just above the current is the cell voltage limiting it, as in the
    /// CV phase: the tail current still counts. Any other limit below the
    /// tail current (here the cold limit) means a derated charge: it does
    /// not.
    #[test]
    fn test_dvcc_tail_current_under_the_state_of_power_limit() {
        let config = seplos_full_config();
        for (sop, cold, floats) in [(120, u16::MAX, true), (u16::MAX, 120, false)] {
            let mut state = DvccState::new();
            state.init(&config);
            let mut inputs = default_inputs();
            inputs.soc_permille = 970;
            inputs.max_cell_voltage_mv = 3505;
            inputs.min_cell_voltage_mv = 3460;
            inputs.ccl_sop_da = sop;
            inputs.ccl_cold_da = cold;
            let tail = inputs.with_pack(5595, 100);
            for _ in 0..TAIL_SECS + 2 {
                state.update(&config, &tail);
            }
            assert_eq!(state.ccl, 120);
            assert_eq!(state.ccl_binding, if floats { ccl_part::SOP } else { ccl_part::COLD });
            assert_eq!(state.in_float, floats, "sop {sop} cold {cold}");
        }
    }

    /// A cell above the target lowers CVL (integrator), never more than
    /// 0.3 V below the pack; CVL comes back once the cell is below target.
    #[test]
    fn test_dvcc_top_cell_regulation() {
        let mut config = seplos_full_config();
        config.cvl_ramp_per_sec = 0;
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.soc_permille = 970;
        inputs.max_cell_voltage_mv = 3545; // 15 mV over 3530: past REG_FAST_MV
        inputs.min_cell_voltage_mv = 3440;
        // Starts from the pack (55.0 V + 0.1), then fast: the pack-level
        // overshoot per second, at least 0.2 V (16 x 15 mV = 0.24 V).
        state.update(&config, &inputs.with_pack(5500, 50));
        assert_eq!(state.cvl, 551 - 2);
        state.update(&config, &inputs.with_pack(5500, 50));
        assert_eq!(state.cvl, 547);
        state.update(&config, &inputs.with_pack(5500, 50));
        assert_eq!(state.cvl, 546); // the floor (below)
        // Anti-windup: not below 16 x the lowest cell (55.04 V) - 0.4 V.
        for _ in 0..30 {
            state.update(&config, &inputs.with_pack(5500, 50));
        }
        assert_eq!(state.cvl, 550 - 4);
        inputs.min_cell_voltage_mv = 3460; // the floor rises: CVL does not
        for _ in 0..5 {
            state.update(&config, &inputs.with_pack(5500, 50));
        }
        assert_eq!(state.cvl, 546);
        assert_eq!(state.tail_secs, 0); // CCL (C curve at 3545: 4 A) below the tail current
        // Below target - deadband: up 0.1 V per REG_RISE_SECS, after
        // REG_RISE_HOLD_SECS without a step down.
        inputs.max_cell_voltage_mv = 3515;
        for _ in 0..REG_RISE_HOLD_SECS {
            state.update(&config, &inputs);
        }
        assert_eq!(state.cvl, 546);
        for _ in 0..5 * REG_RISE_SECS as u32 {
            state.update(&config, &inputs);
        }
        assert_eq!(state.cvl, 551);
        for _ in 0..12 * REG_RISE_SECS as u32 {
            state.update(&config, &inputs);
        }
        assert_eq!(state.cvl, 560); // never above absorption
    }

    /// A cell stop with the pack at 55.8 V: CVL from the pack voltage, then
    /// down the float ramp (1 mV/s at pack level), not at once to 54.0 V.
    #[test]
    fn test_dvcc_cell_stop_ramps_from_the_pack() {
        let mut config = seplos_full_config();
        config.cvl_ramp_per_sec = 0;
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.soc_permille = 990;
        inputs.min_cell_voltage_mv = 3460;
        inputs.max_cell_voltage_mv = config.cell_stop_mv;
        state.update(&config, &inputs.with_pack(5580, 300));
        assert!(state.in_float);
        assert_eq!(state.float_reason, FloatReason::CellStop);
        assert!(state.cvl >= 557 && state.cvl <= 558, "{}", state.cvl);
        inputs.max_cell_voltage_mv = 3450; // relaxed: the ramp, not the regulation
        for _ in 0..600 {
            state.update(&config, &inputs.with_pack(5520, 0));
        }
        let after_10_min = state.cvl;
        assert!((551..=552).contains(&after_10_min), "{after_10_min}"); // 0.6 V in 600 s
        for _ in 0..1800 {
            state.update(&config, &inputs.with_pack(5450, 0));
        }
        assert_eq!(state.cvl, pack_voltage_from_cell(config.float_cell_voltage_mv, 16));
    }

    /// Above the target but falling (the charger follows): CVL holds; still
    /// above it and not falling: CVL goes on down.
    #[test]
    fn test_dvcc_regulation_holds_while_the_cell_falls() {
        let mut config = seplos_full_config();
        config.cvl_ramp_per_sec = 0;
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.soc_permille = 970;
        inputs.min_cell_voltage_mv = 3440;
        // 10 mV over 3530, steady: in proportion, 0.1 V per 5 s.
        inputs.max_cell_voltage_mv = 3540;
        for _ in 0..4 {
            state.update(&config, &inputs.with_pack(5590, 300));
        }
        assert_eq!(state.cvl, 560);
        state.update(&config, &inputs.with_pack(5590, 300));
        assert_eq!(state.cvl, 559);
        let held = state.cvl;
        // Falling (3 mV per s, more than the 2 mV noise allowance in 3 s),
        // still above the target: no further step.
        for k in 0..3 {
            inputs.max_cell_voltage_mv = 3540 - 3 * (k + 1);
            state.update(&config, &inputs.with_pack(5590, 300));
        }
        assert_eq!(state.cvl, held);
        // Rising fast (2 mV/s: 6 mV in 3 s) above the target: after
        // REG_FAST_RISE_SECS of it, a fast step (at least 0.2 V).
        // The cell already rising as it crosses the target (a charger that
        // does not follow): the third second of it above the target steps
        // fast, at 6 mV over, before REG_FAST_MV (10 mV) would.
        let mut fresh = DvccState::new();
        fresh.init(&config);
        let mut before = fresh.cvl;
        let mut fast_at = None;
        for k in 0..=12u16 {
            inputs.max_cell_voltage_mv = 3518 + 2 * k; // 3518 .. 3542
            fresh.update(&config, &inputs.with_pack(5590, 300));
            if before >= fresh.cvl + 2 && fast_at.is_none() {
                fast_at = Some(inputs.max_cell_voltage_mv);
            }
            before = fresh.cvl;
        }
        assert_eq!(fast_at, Some(3536));
        // A pack 0.4 V above the CVL sent (a charger above CVL): fast at
        // once; 0.2 V above (a measurement offset seen on the development pack):
        // in proportion.
        let mut s2 = DvccState::new();
        s2.init(&config);
        inputs.max_cell_voltage_mv = 3533;
        s2.update(&config, &inputs.with_pack(5640, 300));
        assert_eq!(s2.cvl, 558);
        let mut s3 = DvccState::new();
        s3.init(&config);
        s3.update(&config, &inputs.with_pack(5620, 300));
        assert_eq!(s3.cvl, 560);
    }

    /// Tail current while the top cell is regulated ends the charge as
    /// `TopCellTail`, which is not a full charge (the interval keeps running).
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn test_dvcc_top_cell_tail_is_not_full() {
        let mut config = seplos_full_config();
        config.cvl_ramp_per_sec = 0;
        config.top_cell_target_mv = 3520;
        let mut state = DvccState::new();
        state.init(&config);
        state.secs_since_full = 1000;
        let mut inputs = default_inputs();
        inputs.soc_permille = 950;
        inputs.max_cell_voltage_mv = 3525; // C curve: 20 A, above the 14.5 A tail
        inputs.min_cell_voltage_mv = 3350;
        for _ in 0..TAIL_SECS + 5 {
            let pack = state.cvl * 10; // the charger holds the pack at CVL
            state.update(&config, &inputs.with_pack(pack, 50));
            if state.in_float {
                break;
            }
        }
        assert!(state.in_float);
        assert_eq!(state.float_reason, FloatReason::TopCellTail);
        assert!(!state.float_reason.is_full());
        assert!(state.secs_since_full > 1000);
    }

    /// A noisy CCL target (the C curve on a highest cell that moves a few
    /// mV): the CCL takes each low at once, holds it, and rises only after
    /// `ccl_rise_hold_secs` without a new low, at the ramp rate.
    #[test]
    fn test_dvcc_ccl_holds_the_lows() {
        let mut config = seplos_full_config();
        config.ccl_rise_hold_secs = 30;
        config.ccl_ramp_per_sec = 50;
        let mut state = DvccState::new();
        state.init(&config);
        state.ccl = 700;
        // 50 <-> 72 A every few seconds, as seen at the knee.
        let noisy = [720u16, 600, 680, 500, 720, 650, 560, 700];
        let mut seen = std::vec::Vec::new();
        for k in 0..36 {
            state.ccl = state.step_ccl(noisy[k % noisy.len()], &config);
            seen.push(state.ccl);
        }
        // Down to 50 A at once (k = 3), held 30 s (k = 4..=33) through
        // the higher lows, then up toward the target at 5 A/s (k = 34:
        // 55 A) until the next low below it (k = 35: 50 A) holds it again.
        assert!(seen[3..=33].iter().all(|&c| c == 500), "{seen:?}");
        assert_eq!((seen[34], seen[35]), (550, 500));
        // A drop to 40 A, then a steady 72 A target: 30 s held, then 5 A/s.
        state.ccl = state.step_ccl(400, &config);
        let mut held = 0;
        while state.step_ccl(720, &config) == 400 {
            held += 1;
        }
        assert_eq!(held, 30);
        state.ccl = 450;
        let mut steps = 1;
        while state.ccl < 720 {
            let before = state.ccl;
            state.ccl = state.step_ccl(720, &config);
            assert!(state.ccl - before <= 50);
            steps += 1;
        }
        assert_eq!(steps, 7); // 400 -> 720 at 50 per step
        // 0 = rise at once, as before.
        config.ccl_rise_hold_secs = 0;
        state.ccl = 500;
        state.ccl_hold_secs = 0;
        assert_eq!(state.step_ccl(400, &config), 400);
        state.ccl = 400;
        assert_eq!(state.step_ccl(720, &config), 450);
    }

    /// While a full charge is due, tail current with the top cell regulated
    /// does not end the charge: it keeps absorbing (to balance) until the
    /// cells are balanced, a cell stops, or the long absorption time.
    #[test]
    fn test_dvcc_due_regulated_tail_keeps_absorbing() {
        let mut config = seplos_full_config();
        config.cvl_ramp_per_sec = 0;
        config.top_cell_target_mv = 3520;
        let mut state = DvccState::new();
        state.init(&config);
        state.full_charge_due = true;
        let mut inputs = default_inputs();
        inputs.soc_permille = 950;
        inputs.max_cell_voltage_mv = 3525;
        inputs.min_cell_voltage_mv = 3350;
        for _ in 0..TAIL_SECS * 5 {
            let pack = state.cvl * 10;
            state.update(&config, &inputs.with_pack(pack, 50));
        }
        assert!(!state.in_float, "ended as {:?}", state.float_reason);
        assert!(state.full_charge_due);
        // Balanced at absorption (still 20 A, no tail): the full charge
        // ends as Balanced.
        inputs.max_cell_voltage_mv = 3500;
        inputs.min_cell_voltage_mv = 3490;
        for _ in 0..config.float_transition_secs + 5 {
            let pack = state.cvl * 10;
            state.update(&config, &inputs.with_pack(pack, 200));
            if state.in_float {
                break;
            }
        }
        assert!(state.in_float);
        assert_eq!(state.float_reason, FloatReason::Balanced);
        assert!(!state.full_charge_due);
    }

    /// A due full charge, once the top cell is regulated: CCL at C/25 for
    /// the rest of the absorption, also after the regulation lets go;
    /// released at float. An everyday charge is not capped.
    #[test]
    fn test_dvcc_due_regulated_absorption_caps_ccl() {
        let cap = 116; // 290 Ah: C/20 14.5 A, C/25 11.6 A
        for due in [true, false] {
            let mut config = seplos_full_config();
            config.cvl_ramp_per_sec = 0;
            config.top_cell_target_mv = 3520;
            assert_eq!(regulated_absorption_ccl(&config), cap);
            let mut state = DvccState::new();
            state.init(&config);
            state.full_charge_due = due;
            let mut inputs = default_inputs();
            inputs.soc_permille = 950;
            inputs.min_cell_voltage_mv = 3440;
            // Absorbing at 30 A, the top cell below its target: no cap.
            inputs.max_cell_voltage_mv = 3490;
            for _ in 0..30 {
                let pack = state.cvl * 10;
                state.update(&config, &inputs.with_pack(pack - 10, 300));
            }
            assert!(!state.reg_capped);
            assert_eq!(state.ccl_parts[ccl_part::REGULATED as usize], u16::MAX);
            // The top cell past its target: the regulation, and in a due
            // charge the cap with its first step.
            inputs.max_cell_voltage_mv = 3526;
            for _ in 0..30 {
                let pack = state.cvl * 10;
                state.update(&config, &inputs.with_pack(pack - 10, 300));
                if state.regulating {
                    break;
                }
            }
            assert!(state.regulating);
            assert_eq!(state.reg_capped, due);
            // (Another limiter can be lower: the backstop on a 100 A board.)
            if due {
                assert_eq!(state.ccl_parts[ccl_part::REGULATED as usize], cap);
                assert!(state.ccl <= cap, "{}", state.ccl);
            } else {
                assert_eq!(state.ccl_parts[ccl_part::REGULATED as usize], u16::MAX);
                continue;
            }
            // The cell back below the target, the regulation lets go: the
            // cap stays for the rest of the absorption.
            inputs.max_cell_voltage_mv = 3480;
            for _ in 0..600 {
                let pack = state.cvl * 10;
                state.update(&config, &inputs.with_pack(pack - 5, 100));
            }
            assert!(!state.regulating && !state.in_float);
            assert_eq!(state.ccl_parts[ccl_part::REGULATED as usize], cap);
            assert!(state.ccl <= cap);
            // Capped below C/20, the current is no tail: the due charge
            // does not end as a full one on it.
            assert_eq!(state.tail_secs, 0);
            // Float (balanced): the cap goes, CCL ramps up again.
            inputs.max_cell_voltage_mv = 3500;
            inputs.min_cell_voltage_mv = 3490;
            for _ in 0..config.float_transition_secs + 5 {
                let pack = state.cvl * 10;
                state.update(&config, &inputs.with_pack(pack, 100));
            }
            assert!(state.in_float);
            assert_eq!(state.float_reason, FloatReason::Balanced);
            assert!(!state.reg_capped);
            state.update(&config, &inputs.with_pack(state.cvl * 10, 0));
            assert_eq!(state.ccl_parts[ccl_part::REGULATED as usize], u16::MAX);
        }
    }

    /// In float the regulation still holds a high cell: CVL goes below the
    /// float voltage (down to the anti-windup floor) and returns to it
    /// afterwards.
    #[test]
    fn test_dvcc_regulates_in_float() {
        let mut config = seplos_full_config();
        config.cvl_ramp_per_sec = 0;
        let mut state = DvccState::new();
        state.init(&config);
        state.in_float = true;
        state.cvl_reg = 540;
        state.phase_cvl_mv = 54_000;
        let mut inputs = default_inputs();
        inputs.soc_permille = 970;
        inputs.max_cell_voltage_mv = 3560; // 30 mV over 3530: fast, 16 x 30 mV = 0.4 V/s
        inputs.min_cell_voltage_mv = 3200; // floor = REG_FLOOR_CELL_MV
        for _ in 0..5 {
            state.update(&config, &inputs);
        }
        assert!(state.in_float);
        assert_eq!(state.cvl, 540 - 20);
        for _ in 0..200 {
            state.update(&config, &inputs);
        }
        assert_eq!(state.cvl, pack_voltage_from_cell(REG_FLOOR_CELL_MV, 16)); // 51.2 V
        inputs.max_cell_voltage_mv = 3400;
        for _ in 0..200 {
            state.update(&config, &inputs);
        }
        assert_eq!(state.cvl, 540); // back at float, never above it in float
    }

    /// Near empty DCL tapers to 0 and stays there while the cells recover
    /// (no on/off at the bottom), until the derating start or a charge.
    #[test]
    fn test_dvcc_dcl_hold_at_empty() {
        let mut config = seplos_config();
        config.cell_uvp_mv = 2750;
        config.dcl_ramp_per_sec = 0;
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.min_cell_voltage_mv = 2850;
        state.update(&config, &inputs);
        assert_eq!(state.dcl, config.max_discharge_current / 2);
        inputs.min_cell_voltage_mv = 2750;
        state.update(&config, &inputs);
        assert_eq!(state.dcl, 0);
        inputs.min_cell_voltage_mv = 2900; // recovered without load: still 0
        state.update(&config, &inputs);
        assert_eq!(state.dcl, 0);
        inputs.min_cell_voltage_mv = 2950; // derating start: released
        state.update(&config, &inputs);
        assert_eq!(state.dcl, config.max_discharge_current);
        inputs.min_cell_voltage_mv = 2740;
        state.update(&config, &inputs);
        inputs.min_cell_voltage_mv = 2800;
        state.update(&config, &inputs.with_pack(5000, 50)); // charging 5 A
        assert!(state.dcl > 0);
    }

    /// Temperature zero points from the config move the derating windows.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn test_dvcc_temperature_zero_points() {
        let mut config = seplos_config();
        config.ccl_ramp_per_sec = 0;
        config.dcl_ramp_per_sec = 0;
        config.charge_temp_zero_dc = (20, 500); // 2.0 / 50.0 degC
        config.discharge_temp_zero_dc = (-100, 550);
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.min_cell_voltage_mv = 3300;
        inputs.max_cell_voltage_mv = 3310;
        inputs.min_temp_deci_c = 20;
        state.update(&config, &inputs);
        assert_eq!(state.ccl, 0); // at the charge low alarm
        inputs.min_temp_deci_c = 120; // 10 degC above it: full
        state.update(&config, &inputs);
        assert_eq!(state.ccl, config.max_charge_current);
        inputs.max_temp_deci_c = 500; // charge high alarm
        state.update(&config, &inputs);
        assert_eq!(state.ccl, 0);
        assert_eq!(state.dcl, config.max_discharge_current / 2); // 50: halfway 45..55
        inputs.max_temp_deci_c = 550;
        state.update(&config, &inputs);
        assert_eq!(state.dcl, 0);
        inputs.max_temp_deci_c = 250;
        inputs.min_temp_deci_c = -100;
        state.update(&config, &inputs);
        assert_eq!(state.dcl, 0);
    }

    /// A full charge is due after the interval; the request goes out at its
    /// own threshold (0 = never), not in float, and one charge end
    /// completes the attempt.
    #[test]
    fn test_dvcc_full_charge_due() {
        let mut config = seplos_full_config();
        config.full_charge_interval_secs = 100;
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.soc_permille = 950;
        for _ in 0..100 {
            state.update(&config, &inputs);
        }
        assert!(state.full_charge_due);
        assert!(!state.full_charge_request(&config)); // 0 = never
        config.full_charge_request_secs = 150;
        assert!(!state.full_charge_request(&config)); // not yet
        for _ in 0..50 {
            state.update(&config, &inputs);
        }
        assert!(state.full_charge_request(&config));
        // An unbalanced pack ends on the long absorption time (6 h while
        // due, not 2 h): the attempt is done.
        inputs.max_cell_voltage_mv = 3505;
        inputs.min_cell_voltage_mv = 3450;
        for _ in 0..config.max_absorption_secs {
            state.update(&config, &inputs);
        }
        assert!(!state.in_float);
        for _ in config.max_absorption_secs..LONG_ABSORPTION_SECS {
            state.update(&config, &inputs);
        }
        assert!(state.in_float);
        assert_eq!(state.float_reason, FloatReason::AbsorptionTime);
        assert!(!state.full_charge_due);
        assert!(!state.full_charge_request(&config));
    }

    /// A manual trigger goes out at once and makes a full charge due; the
    /// charge end completes it; stopped manually, the interval decides again.
    #[test]
    fn test_dvcc_manual_request() {
        let mut config = seplos_full_config();
        config.full_charge_interval_secs = 100;
        config.full_charge_request_secs = 0; // the setting: never
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.soc_permille = 600;
        state.update(&config, &inputs);
        assert!(!state.full_charge_request(&config));
        state.set_manual_request(true, &config);
        assert!(state.full_charge_due && state.full_charge_request(&config));
        // Stopped before the interval: nothing due.
        state.set_manual_request(false, &config);
        assert!(!state.full_charge_due && !state.full_charge_request(&config));
        // Stopped after the interval: still due, but no request.
        for _ in 0..100 {
            state.update(&config, &inputs);
        }
        state.set_manual_request(true, &config);
        state.set_manual_request(false, &config);
        assert!(state.full_charge_due && !state.full_charge_request(&config));
        // Not in float: it waits for the re-bulk.
        state.set_manual_request(true, &config);
        state.in_float = true;
        assert!(!state.full_charge_request(&config));
        state.in_float = false;
        // The charge end (here the long absorption time) completes it.
        inputs.soc_permille = 950;
        inputs.max_cell_voltage_mv = 3505;
        inputs.min_cell_voltage_mv = 3450;
        for _ in 0..2 * LONG_ABSORPTION_SECS {
            state.update(&config, &inputs);
            if state.in_float {
                break;
            }
        }
        assert!(state.in_float);
        assert!(!state.manual_request && !state.full_charge_due && !state.full_charge_request(&config));
        assert_eq!(state.secs_since_full, 0);
    }

    /// While a full charge is due, float re-bulks below 98 % instead of 90 %.
    #[test]
    fn test_dvcc_due_rebulk_threshold() {
        let config = seplos_full_config();
        let mut state = DvccState::new();
        state.init(&config);
        state.in_float = true;
        state.float_secs = MIN_FLOAT_SECS;
        let mut inputs = default_inputs();
        inputs.soc_permille = 950;
        state.update(&config, &inputs);
        assert!(state.in_float);
        state.full_charge_due = true;
        state.update(&config, &inputs);
        assert!(!state.in_float);
    }

    /// A low SOC estimate while the cells are at absorption does not make
    /// DVCC flip between float and absorption.
    #[test]
    fn test_dvcc_no_rebulk_at_absorption_or_too_soon() {
        let config = seplos_config();
        let mut state = DvccState::new();
        state.init(&config);
        let mut inputs = default_inputs();
        inputs.soc_permille = 850; // estimate below the re-bulk threshold
        inputs.max_cell_voltage_mv = 3550;
        inputs.min_cell_voltage_mv = 3480;
        state.update(&config, &inputs);
        assert!(state.in_float);
        // Cells relax but stay at absorption voltage: stay in float.
        inputs.max_cell_voltage_mv = 3505;
        for _ in 0..2000 {
            state.update(&config, &inputs);
        }
        assert!(state.in_float);
        // Below absorption and long enough in float: re-bulk.
        inputs.max_cell_voltage_mv = 3400;
        state.update(&config, &inputs);
        assert!(!state.in_float);
    }

    #[test]
    fn test_dvcc_from_feedback() {
        let mut fb = InverterFeedback::new();
        fb.handle_keepalive();

        let inputs = DvccInputs::from_feedback(3400, 3300, 250, 280, 500, &fb);

        assert!(!inputs.gx_comm_loss);
        assert_eq!(inputs.max_cell_voltage_mv, 3400);
    }

    #[test]
    fn test_dvcc_from_feedback_comm_loss() {
        let mut fb = InverterFeedback::new();
        fb.handle_keepalive();
        // Simulate timeout
        for _ in 0..601 {
            fb.tick(1000);
        }
        assert!(!fb.gx_alive);

        let inputs = DvccInputs::from_feedback(3400, 3300, 250, 280, 500, &fb);
        assert!(inputs.gx_comm_loss);
    }
}
