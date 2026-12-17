//! The BMS task: every 100 ms one pass over the measurements, alarms,
//! protection, outputs and power state, as C's 100 ms batch (0x08014BB4)
//! and its once-a-second branch.
//!
//! The AFE, fuel gauge and ADC tasks put the raw inputs into the runtime
//! struct; [`BmsProcessor::tick`] then runs these steps:
//!
//! 0. [`current_sense`](BmsProcessor::current_sense): with the current-sense
//!    chip lost (`measure::current::GAUGE_FAILED`, not in C), the pack
//!    state to idle and failure rt+0x69 bit1.
//! 1. [`output_voltage`](BmsProcessor::output_voltage): rt+0x22, the output
//!    side's voltage, for the precharge.
//! 2. [`measure`](BmsProcessor::measure): cell voltages, the cells sorted,
//!    the filtered current, the temperatures.
//! 3. [`evaluate_alarms`](BmsProcessor::evaluate_alarms): the alarm and
//!    protection bits, the cells-full latch, the discharge counter, the SOC
//!    alarms, balancing, the LEDs.
//! 4. [`evaluate_faults`](BmsProcessor::evaluate_faults): which MOSFETs are
//!    forced off, the pack state, shutdown requests.
//! 5. [`drive_mosfets`](BmsProcessor::drive_mosfets): the MOSFET pins.
//! 6. [`track_current`](BmsProcessor::track_current): idle, charging or
//!    discharging from the current.
//! 7. [`check_failures`](BmsProcessor::check_failures): failures and the
//!    aerosol input.
//! 8. [`run_power_state`](BmsProcessor::run_power_state): off checks, the
//!    shutdown sequence, power-off.
//! 9. [`once_a_second`](BmsProcessor::once_a_second), every 10th pass: the
//!    charge and discharge limits, the alarm outputs.
//!
//! The order is C's, and it is behaviour: each step reads what the steps
//! before it wrote in the same pass. The MOSFETs are driven right after the
//! fault evaluation forced them off, not a pass later; a new failure from
//! step 7 reaches the MOSFETs in the next pass, as in C.

use core::sync::atomic::Ordering;

use crate::config::status_bits::{direction, failure, mosfet, shutdown, state};
#[cfg(feature = "hal")]
use embassy_time::{Duration, Timer};

use crate::config::types::{BmsConfig, BmsRuntimeState};
use crate::measure::current::{CurrentFilter, CurrentFlow, FilteredCurrent};
use crate::measure::temp_filter::TempFilter;
use crate::protection::aerosol::AerosolInput;
use crate::protection::faults::{self, ChargeStateCounters, ProtectionInputs};
use crate::alarms::{Alarms, Regs};
use crate::outputs::mosfet_drive::MosfetDrive;
use crate::outputs::balance::Balance;
use crate::measure::cell_filter::CellFilter;
use crate::charge::cells_full::CellsFull;
use crate::outputs::led::Display;
use crate::outputs::alarm_outputs::Outputs;
use crate::power::shutdown::{PowerAction, PowerState};
use crate::charge::derating;

/// The first 100 ms pass is done (it runs only after the first good AFE
/// read, as C's batch): from here on the runtime struct holds measured
/// cells, pack voltage and temperatures and evaluated alarms. The CAN task
/// sends nothing before it (`comms::can::task`): its first frames went out
/// with 0 V and -273.1 °C in 0x356 and "no alarm" in 0x35A/0x359 before
/// anything was measured (emulator 2026-12-06).
pub static FIRST_PASS_DONE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// What the BMS task keeps from one pass to the next.
pub struct BmsProcessor {
    current_filter: CurrentFilter,
    alarms: Alarms,
    mosfet: MosfetDrive,
    power: PowerState,
    cells_full: CellsFull,
    discharge: crate::soc::discharge_counter::DischargeCounter,
    cell_filter: CellFilter,
    balance: Balance,
    outputs: Outputs,
    leds: Display,
    /// Per-cell gains from the calibration page (x / 5000).
    cell_gains: [u16; 16],
    direction_ctr: [u8; 2],
    aerosol: AerosolInput,
    temp_filter: TempFilter,
    current: FilteredCurrent,
    /// Passes since the start; every 10th runs [`BmsProcessor::once_a_second`].
    tick_count: u32,
    charge_state_ctr: ChargeStateCounters,
    current_flow: CurrentFlow,
    /// Balancing learned per pack (report-only, `outputs::balance_learn`).
    learner: crate::outputs::balance_learn::Learner,
    /// The learner asked for a save at its last tick.
    learn_save: bool,
    /// The current-sense chip is lost (`measure::current::GaugeWatch`),
    /// from the task before each pass.
    current_sense_failed: bool,
}

/// The runtime and config structs for the alarm, protection and output
/// code (`alarms::Regs`).
fn regs<'a>(runtime: &'a mut BmsRuntimeState, config: &'a BmsConfig) -> Regs<'a> {
    Regs { rt: runtime, cfg: config }
}

impl BmsProcessor {
    pub const fn new() -> Self {
        Self {
            current_filter: CurrentFilter::new(),
            alarms: Alarms::new(),
            mosfet: MosfetDrive::new(),
            power: PowerState::new(),
            cells_full: CellsFull::new(),
            discharge: crate::soc::discharge_counter::DischargeCounter::new(),
            cell_filter: CellFilter::new(),
            balance: Balance::new(),
            outputs: Outputs::new(),
            leds: Display::new(),
            cell_gains: [5000; 16],
            direction_ctr: [0; 2],
            aerosol: AerosolInput::new(),
            temp_filter: TempFilter::new(),
            current: FilteredCurrent::ZERO,
            tick_count: 0,
            charge_state_ctr: ChargeStateCounters { charge: 0, discharge: 0 },
            current_flow: CurrentFlow::new(),
            learner: crate::outputs::balance_learn::Learner::new(),
            learn_save: false,
            current_sense_failed: false,
        }
    }

    /// The balancing learner, for the task's restore and report.
    pub fn learner(&mut self) -> &mut crate::outputs::balance_learn::Learner {
        &mut self.learner
    }

    /// The learner asked for a save since the last call.
    pub fn take_learn_save(&mut self) -> bool {
        core::mem::take(&mut self.learn_save)
    }

    /// Whether the current-sense chip is lost (`measure::current::GAUGE_FAILED`),
    /// for the passes from now on.
    pub fn set_current_sense_failed(&mut self, failed: bool) {
        self.current_sense_failed = failed;
    }

    /// The MOSFET pin levels of the last pass (`examples/regs_equiv.rs`).
    pub fn mosfet_pins(&self) -> crate::outputs::mosfet_drive::Pins {
        self.mosfet.pins
    }

    /// One pass, every 100 ms: the steps of the module docs, in their order.
    pub fn tick(&mut self, runtime: &mut BmsRuntimeState, config: &BmsConfig) {
        self.tick_count += 1;
        self.current_sense(runtime);
        self.output_voltage(runtime);
        self.measure(runtime, config);
        self.evaluate_alarms(runtime, config);
        let fault_mosfet_flags = self.evaluate_faults(runtime, config);
        self.drive_mosfets(runtime, config);
        self.track_current(runtime, config);
        self.check_failures(runtime, config);
        self.run_power_state(runtime, config);
        if self.tick_count % 10 == 0 {
            self.once_a_second(runtime, config, fault_mosfet_flags);
        }
    }

    /// The current-sense chip lost (not in C, which keeps the last current,
    /// `measure::current::GaugeWatch`): the current is unknown, so
    /// - the pack state goes from charging or discharging to idle, and its
    ///   debounce and the current direction rt+0x6F start again: in idle the
    ///   fault evaluation weighs both sides, and neither state holds the other
    ///   side's MOSFET on (`mosfet_drive::control`) nor releases the other
    ///   side's protections (`alarms::current`);
    /// - failure rt+0x69 bit1 is set, here for this pass's fault evaluation
    ///   and again after the failure checks ([`BmsProcessor::check_failures`]):
    ///   both MOSFETs forced off, CCL and DCL 0 (`comms::can::limits`), the
    ///   state frozen at idle;
    /// - [`BmsProcessor::measure`] filters a current of 0.
    ///
    /// Bit1 is C's AFE failure: there is no current-sense failure bit, and
    /// the AFE is the closest (a measurement chip lost); BMS-Studio and the
    /// GX show an AFE / internal failure, the log says which. It does not
    /// wait for the AFE failure switch (cfg+0xDD bit1) or its 5 s delay. Once
    /// the chip answers again, the failure check clears the bit at the end of
    /// the next pass (unless the AFE itself failed). A failure that lasts
    /// 60 s shuts the pack down as any other (`power::shutdown`, C 0x0800D798).
    fn current_sense(&mut self, runtime: &mut BmsRuntimeState) {
        if !self.current_sense_failed {
            return;
        }
        if runtime.pack_state == state::CHARGING || runtime.pack_state == state::DISCHARGING {
            runtime.pack_state = state::IDLE;
        }
        self.charge_state_ctr = ChargeStateCounters::default();
        self.direction_ctr = [0; 2];
        runtime.direction_flags &= !(direction::CHARGE | direction::DISCHARGE);
        runtime.failure_flags |= failure::AFE;
    }

    /// rt+0x22: the output side's voltage in permille of the cells, from PB1
    /// across the discharge MOSFET; the precharge in `mosfet_drive` waits
    /// for it. C 0x08008B98 computes it right before the cell chain, so with
    /// the previous pass's cell sum rt+0x79.
    fn output_voltage(&mut self, runtime: &mut BmsRuntimeState) {
        use crate::outputs::mosfet_drive::{across_fet_mv, output_ratio_permille, ACROSS_FET_RAW};
        let across_mv = across_fet_mv(ACROSS_FET_RAW.load(Ordering::Acquire));
        let discharge_on = runtime.mosfet_flags & mosfet::DISCHARGE_FET != 0;
        let total_mv = runtime.total_cell_voltage_mv;
        runtime.output_ratio_permille = output_ratio_permille(discharge_on, total_mv, across_mv);
    }

    /// The measurements:
    /// - cell voltages (C 0x0800C510): the raw AFE values rt+0x9E averaged,
    ///   calibrated, compensated and step-limited to rt+0x24..0x43, their
    ///   sum to rt+0x79, the pack voltage rt+0x00, the mean cell rt+0x10;
    /// - the cells sorted by voltage for balancing, max rt+0x14, min
    ///   rt+0x16, spread rt+0x77 (C 0x0800D910; Modbus 0x1000 reads these
    ///   words raw);
    /// - the filtered current, rt+0x02 and rt+0x85/0x8B (`measure::current`);
    /// - the temperatures (C 0x0800F338 + 0x0800D9C0): 40-sample means of
    ///   the raw channels rt+0xBE.. to rt+0x44.., 0x54, 0x56, max/min/mean
    ///   to rt+0x18/0x1A/0x12, the out-of-range bitmap rt+0x75.
    fn measure(&mut self, runtime: &mut BmsRuntimeState, config: &BmsConfig) {
        self.cell_filter.tick(&mut regs(runtime, config), &self.cell_gains);
        self.balance.sort(&mut regs(runtime, config));

        let active = runtime.pack_state & state::ACTIVE != 0;
        let calibrated = if self.current_sense_failed {
            // Lost (`current_sense`): 0 from now on, not the mean of the
            // last readings; the mean starts again when it is back.
            self.current_filter = CurrentFilter::new();
            0
        } else {
            runtime.current_cal_10ma
        };
        self.current = self.current_filter.update(calibrated, active);
        runtime.pack_current = self.current.pack_current;
        runtime.filtered_current_a = self.current.filtered_current_a;
        runtime.filtered_current_10ma = self.current.filtered_current_10ma;

        self.temp_filter.tick(&mut regs(runtime, config));
    }

    /// The alarm and protection bits rt+0x61..0x66 (`crate::alarms`; C
    /// alarms 0x08015F94, protections 0x0801B718) and the rest of C's SOC
    /// pass, then balancing and the LEDs.
    fn evaluate_alarms(&mut self, runtime: &mut BmsRuntimeState, config: &BmsConfig) {
        let mut r = regs(runtime, config);
        // What the PA9 short-circuit interrupt did since the last pass (C
        // wrote these bytes in the handler), before the fault evaluation
        // sees 0x64/0x67/0x89.
        self.mosfet.take_short_event(&mut r);
        self.alarms.tick(&mut r);
        // Cells-full latch at rest and its release (C 0x0800CEE6 /
        // 0x0800D03C, in the SOC protection of the same batch).
        self.cells_full.rest_check(&mut r);
        self.cells_full.release_check(&mut r);
        // The rest cell voltage for Modbus 0x2900 (C 0x0800F0C0, the same
        // SOC pass).
        crate::comms::modbus::system::track_rest_voltage(r.rt.current_flow, r.rt.avg_cell_voltage);
        // Total-discharge counter rt+0x08 (V1.5D 0x0800F48E, the same SOC
        // protection pass); the SOC task makes the cycles rt+0x0E and the
        // SOH rt+0x0C of it (`soc::soh`). A Modbus clear
        // first; the RTC block is then saved at once.
        if self.discharge.take_clear(&mut r) {
            crate::storage::history::SAVE_REQ.store(true, Ordering::Release);
        }
        self.discharge.tick(&mut r);
        // Then the SOC alarm/protection (0x0800F184), the end of the
        // protection pass; not before the SOC is an estimate (not in C).
        self.alarms.soc(&mut r, crate::soc::system::ESTIMATED.load(Ordering::Acquire));
        // Balancing 0x08016008: rt+0x68 and the mask rt+0x5E for the AFE task.
        self.balance.tick(&mut r);
        // LED display 0x08016E4C (mode A, 0x080192D8); the blinker in the
        // 1 ms task writes the pins.
        if let Some(_mask) = self.leds.update(&mut r) {
            #[cfg(feature = "hal")]
            crate::outputs::led::set(_mask);
        }
    }

    /// Emergency shutdown and fault evaluation (C 0x08014720,
    /// `protection::faults`): which MOSFETs are forced off (rt+0x67), the
    /// pack state (rt+0x60), the shutdown flags (rt+0xDE). It consumes the
    /// power-off requests: Modbus 0x1517 (`request::POWER_OFF`), the power
    /// button's long press, the external switch. Returns the MOSFET flags
    /// it set, before [`BmsProcessor::drive_mosfets`] updates the FET bits.
    fn evaluate_faults(&mut self, runtime: &mut BmsRuntimeState, config: &BmsConfig) -> u8 {
        // The external switch's request (`power::key`; C 0x0800E84C sets the
        // bit from its 1 ms tick).
        if crate::power::key::EXTERNAL_OFF.swap(false, Ordering::Acquire) {
            runtime.shutdown_flags |= shutdown::EXTERNAL_SWITCH_OFF;
        }
        let mut prot = ProtectionInputs {
            pack_state: runtime.pack_state,
            voltage_flags: runtime.voltage_flags,
            temperature_flags: runtime.temperature_flags,
            ambient_flags: runtime.ambient_flags,
            current_flags: runtime.current_flags,
            soc_balance_flags: runtime.soc_balance_flags,
            mosfet_flags: runtime.mosfet_flags,
            failure_flags: runtime.failure_flags,
            request_flags: runtime.request_flags,
            power_key_request: crate::power::key::REQUEST.load(Ordering::Relaxed),
            shutdown_flags: runtime.shutdown_flags,
            uv_override_open: { runtime.forced_output_ticks } < { config.forced_output_delay },
        };
        faults::tick(&mut prot);
        runtime.mosfet_flags = prot.mosfet_flags;
        runtime.pack_state = prot.pack_state;
        runtime.shutdown_flags = prot.shutdown_flags;
        runtime.request_flags = prot.request_flags;
        crate::power::key::REQUEST.store(prot.power_key_request, Ordering::Relaxed);
        prot.mosfet_flags
    }

    /// The MOSFET batch (C 0x080148E4, at the end of the fault evaluation):
    /// which FETs are on, the force-off timers, the precharge, the current
    /// limiter; then the pins.
    fn drive_mosfets(&mut self, runtime: &mut BmsRuntimeState, config: &BmsConfig) {
        let mut r = regs(runtime, config);
        // The limiter request (C 0x200000F2, consumed by 0x0800DC30): bit0
        // from the current alarm, bit1 from the 1 ms over-current check.
        let fast_req = crate::protection::fast_oc::LIMIT_REQUEST.load(Ordering::Acquire);
        self.mosfet.limiter_request = self.alarms.current.limit_flags != 0 || fast_req != 0;
        self.mosfet.tick(&mut r);
        if !self.mosfet.limiter_request {
            self.alarms.current.limit_flags = 0;
            crate::protection::fast_oc::LIMIT_REQUEST.store(0, Ordering::Release);
        }
        #[cfg(feature = "hal")]
        crate::outputs::mosfet_drive::apply(&self.mosfet.pins);
    }

    /// Idle, charging or discharging from the filtered current (C, end of
    /// the fault evaluation after the MOSFET batch: 0x08014838 ->
    /// 0x0800AB64), the charging/discharging bits rt+0x8D (0x0800AAAC) and
    /// the current-direction flags rt+0x6F (0x0800A9FC).
    fn track_current(&mut self, runtime: &mut BmsRuntimeState, config: &BmsConfig) {
        let mut pack_state = runtime.pack_state;
        faults::update_charge_state(
            &mut pack_state,
            self.current.filtered_current_10ma,
            runtime.failure_flags,
            &mut self.charge_state_ctr,
        );
        runtime.pack_state = pack_state;

        self.current_flow.tick(&mut regs(runtime, config));

        let mut dir = runtime.direction_flags;
        faults::update_current_direction(
            &mut dir,
            runtime.failure_flags,
            runtime.filtered_current_10ma,
            &mut self.direction_ctr,
        );
        runtime.direction_flags = dir;
    }

    /// The failure checks (C 0x0800D0E0, rt+0x69) and the aerosol input at
    /// their tail (failure bit7), after the fault evaluation as C
    /// (0x08014BCA): a new failure switches the MOSFETs in the next pass.
    fn check_failures(&mut self, runtime: &mut BmsRuntimeState, config: &BmsConfig) {
        self.alarms.current.failures(&mut regs(runtime, config));
        // The current-sense chip lost (`current_sense`): the AFE failure
        // check just cleared bit1 if the AFE itself is fine.
        if self.current_sense_failed {
            runtime.failure_flags |= failure::AFE;
        }

        #[cfg(feature = "hal")]
        let pin = crate::protection::aerosol::read_pin();
        #[cfg(not(feature = "hal"))]
        let pin = false;
        let mut misc = runtime.misc_flags; // the 0x151C bus level
        let mut failures = runtime.failure_flags;
        self.aerosol.tick(config.system_switches, pin, &mut misc, &mut failures);
        runtime.misc_flags = misc;
        runtime.failure_flags = failures;
    }

    /// The power state (C 0x08014900): the off checks (0x0800D798), then
    /// the shutdown sequence, which may decide to power off (the persist
    /// task carries it out, `power::shutdown::POWER_OFF`).
    fn run_power_state(&mut self, runtime: &mut BmsRuntimeState, config: &BmsConfig) {
        let mut r = regs(runtime, config);
        let inverter = crate::power::shutdown::INVERTER_PRESENT.load(Ordering::Relaxed);
        self.power.off_checks(&mut r, inverter);
        #[cfg(feature = "hal")]
        let keys = crate::power::shutdown::read_inputs();
        #[cfg(not(feature = "hal"))]
        let keys = crate::power::shutdown::Inputs { button_released: true, ..Default::default() };
        if self.power.shutdown_sequence(&mut r, keys) == PowerAction::PowerOff {
            crate::power::shutdown::POWER_OFF.store(true, Ordering::Release);
        }
        #[cfg(feature = "hal")]
        log_power_changes(&r, keys);
    }

    /// Once a second (C's main-loop branch on rt+0xDC bit7, set every 100th
    /// 10 ms step by 0x08014870, right after that pass's 100 ms batch): the
    /// limit function (0x08014AC8) and the alarm outputs (0x080153A8). The
    /// RTC and the history run in other tasks.
    fn once_a_second(&mut self, runtime: &mut BmsRuntimeState, config: &BmsConfig, fault_mosfet_flags: u8) {
        let cells_full = runtime.shutdown_flags & shutdown::CELLS_FULL != 0;
        let limits = derating::compute_charge_discharge_limits(
            fault_mosfet_flags,
            runtime.failure_flags,
            cells_full,
            runtime.max_cell_voltage, // rt+0x14, as C
            config.charge_request_current_a,           // BMS-Studio #103
            config.discharge_request_current_a as i16, // stored negative (#104)
            config.cell_ov_protection_mv,
        );
        // C 0x08014AC8 writes rt+0x20 = min(curve, cfg+0xCC) and rt+0x1E =
        // -(cfg+0xCE), both in A (config -80 -> +80). The CAN telemetry
        // (0x0800C16C) sends them x10 as 0.1 A in 0x351.
        runtime.discharge_current_limit = limits.discharge_limit;
        runtime.charge_current_limit = limits.charge_limit;
        // When the curve itself gives 0 A, C latches "cells full"
        // (0x08014B46): rt+0xDE bit4 holds the CCL at 0 and the CVL
        // (rt+0xDA, from cfg+0xCA at boot, 0x08009D06) at the pack voltage
        // until released (`cells_full`).
        self.cells_full.on_curve_zero(&mut regs(runtime, config), limits.cells_full);
        // The alarm outputs PD11 / PC5 / PC4 (C 0x080153A8, right after the
        // limit function).
        let pins = self.outputs.tick(&mut regs(runtime, config));
        #[cfg(feature = "hal")]
        crate::outputs::alarm_outputs::apply(pins);
        #[cfg(not(feature = "hal"))]
        let _ = pins;
        // Balancing learned per pack (report-only, not in C): the cells, the
        // current and the balance mask once a second.
        use crate::outputs::balance_learn::{Event, Sample};
        let n = (config.cells_in_series as usize).clamp(1, 16);
        let cells = runtime.cell_voltages; // a copy: the struct is packed
        let sample = Sample {
            t: self.tick_count / 10,
            current_10ma: runtime.pack_current as i32,
            cells_mv: &cells[..n],
            bleeding: runtime.balance_mask,
            epoch: crate::storage::full_charge::epoch_secs(&crate::storage::rtc::TIME.load()),
            // rt+0x12, 0.1 K (0: no NTC read yet).
            temp_deci_c: match runtime.avg_temperature {
                0 => None,
                k => Some(crate::measure::ntc::k10_to_dc(k)),
            },
            // No resistance windows while a failure, a protection, a stale
            // AFE, no current reading or an uncalibrated zero could bend
            // them (`charge::ccl`).
            paused: crate::charge::ccl::learning_paused(runtime)
                || self.current_sense_failed
                || crate::measure::afe::STALE.load(Ordering::Acquire),
        };
        if self.learner.tick(&sample) == Event::Save {
            self.learn_save = true;
        }
    }
}

/// The shutdown state and rt+0xDE in the log when they change, with the
/// switch inputs (the external switch, `power::key`).
#[cfg(feature = "hal")]
fn log_power_changes(r: &Regs, keys: crate::power::shutdown::Inputs) {
    use core::sync::atomic::AtomicU16;
    static LAST: AtomicU16 = AtomicU16::new(0);
    let st = r.rt.pack_state;
    let sf = r.rt.shutdown_flags;
    let now = (((st & state::SHUTDOWN) as u16) << 8) | sf as u16;
    if LAST.swap(now, Ordering::Relaxed) != now {
        defmt::info!("power: state {=u8:#x}, shutdown flags rt+0xDE {=u8:#x}, button released {} switch off {} activation released {}",
            st, sf, keys.button_released, keys.switch_off, keys.activation_released);
    }
}

/// Embassy task wrapper.
#[cfg(feature = "hal")]
#[embassy_executor::task]
pub async fn bms_processing_task(
    runtime: &'static crate::shared::Shared<BmsRuntimeState>,
    config: &'static crate::shared::Shared<BmsConfig>,
    secondary: &'static crate::shared::Shared<[u8; crate::config::secondary::SECONDARY_BYTES]>,
) {
    let mut processor = BmsProcessor::new();
    // Cell gains from the calibration page; again after Modbus 0x150F
    // replaced it (`config::GENERATION`).
    let load_gains = |processor: &mut BmsProcessor| {
        let page = secondary.get();
        for (c, g) in processor.cell_gains.iter_mut().enumerate() {
            *g = crate::config::secondary::cell_gain(&page, c);
        }
    };
    load_gains(&mut processor);
    let mut generation = crate::config::GENERATION.load(Ordering::Acquire);

    // C runs its 100 ms measurement/protection batch (0x08019EE0) only after
    // the first good AFE read (flag 0x2000401B); until then the FETs stay
    // off as initialised.
    while !crate::measure::afe::READY.load(Ordering::Acquire) {
        crate::platform::watchdog::alive(crate::platform::watchdog::Task::Bms);
        Timer::after(Duration::from_millis(10)).await;
    }
    // Let the fuel gauge deliver a current sample first.
    Timer::after(Duration::from_millis(100)).await;
    defmt::info!("BMS processing task started");

    #[cfg(feature = "wd-stall-test")]
    let mut loops: u32 = 0;
    // Every 100 ms from here, not 100 ms after each pass: C counts SysTick,
    // and its tick timers (the 48 h standby, static balancing) assume the
    // period. With a sleep after the work the period was 100 ms plus the
    // pass (and any flash stall), so those ran ~0.6 % long. After a stall
    // of a whole period or more the missed passes are dropped, not run back
    // to back (`platform::cadence`): every protection delay counts passes.
    let mut ticker = crate::platform::cadence::Cadence::every(Duration::from_millis(100), 1);
    loop {
        let g = crate::config::GENERATION.load(Ordering::Acquire);
        if g != generation {
            generation = g;
            load_gains(&mut processor);
        }
        #[cfg(not(feature = "wd-stall-test"))]
        crate::platform::watchdog::alive(crate::platform::watchdog::Task::Bms);
        #[cfg(feature = "wd-stall-test")]
        {
            loops += 1;
            if loops < 110 {
                crate::platform::watchdog::alive(crate::platform::watchdog::Task::Bms);
            }
        }
        processor.set_current_sense_failed(crate::measure::current::GAUGE_FAILED.load(Ordering::Acquire));
        // One synchronous step: the runtime struct and the config are this
        // task's until it awaits again (`shared`).
        runtime.with(|rt| config.with(|cfg| processor.tick(rt, cfg)));
        FIRST_PASS_DONE.store(true, Ordering::Release);
        // Balancing learned per pack: the EEPROM record once (from the
        // persist task), the report for Modbus, a save when it asks.
        {
            use crate::outputs::balance_learn::{take_restore, REPORT, SAVE_REQ};
            if let Some(stored) = take_restore() {
                processor.learner().restore(stored);
            }
            // Modbus 0xA00B: forget the resistances (after a busbar repair),
            // the charge limit's baselines with them, in this one step.
            if crate::charge::ccl::reset_resistance(processor.learner()) {
                defmt::info!("Resistance learning: reset over Modbus, the bands and cells start again");
            }
            REPORT.set(*processor.learner().learned());
            if processor.take_learn_save() {
                SAVE_REQ.store(true, Ordering::Release);
            }
        }
        // 10Hz processing (matching firmware's ADC flag rate)
        let resets = ticker.resets();
        ticker.tick().await;
        if ticker.resets() != resets {
            defmt::warn!("BMS task: a period or more late, missed passes dropped");
        }
    }
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::defaults::C_FACTORY_PRIMARY;
    use crate::config::status_bits::{current, direction, failure, mosfet, state, temperature, voltage};
    use crate::config::write::config_from_bytes;
    use crate::outputs::mosfet_drive::{ACROSS_FET_RAW, SHARED};

    /// The processor's globals (`mosfet_drive::SHARED`, `ACROSS_FET_RAW`,
    /// and what its pass takes or sets: `discharge_counter::CLEAR_REQ`,
    /// `system::REST_CELL_MV`, ...): one test at a time
    /// (`crate::shared::test_statics`).
    fn globals() -> std::sync::MutexGuard<'static, ()> {
        let g = crate::shared::test_statics();
        ACROSS_FET_RAW.store(0, Ordering::Release);
        SHARED.on_glitch(); // the "recently closed" window shut
        g
    }

    /// A healthy pack after the start-up window: the factory config, 16
    /// cells at 3300 mV, 25 °C, idle, both MOSFETs on after 30 passes.
    fn healthy() -> (BmsProcessor, BmsRuntimeState, BmsConfig) {
        let mut cfg = config_from_bytes(&C_FACTORY_PRIMARY);
        let mut rt: BmsRuntimeState = crate::shared::zeroed();
        crate::config::apply::apply_config_changes(&mut cfg, &mut rt);
        rt.pack_state = state::IDLE;
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        rt.raw_cell_voltages = [3300; 16];
        rt.raw_cell_temperatures = [2981; 8];
        rt.raw_ambient_temp = 2981;
        rt.raw_power_temp = 2981;
        let mut p = BmsProcessor::new();
        for _ in 0..30 {
            p.tick(&mut rt, &cfg);
        }
        assert_eq!(rt.failure_flags, 0);
        assert_eq!(rt.mosfet_flags & (mosfet::DISCHARGE_FET | mosfet::CHARGE_FET), mosfet::DISCHARGE_FET | mosfet::CHARGE_FET);
        (p, rt, cfg)
    }

    fn run(p: &mut BmsProcessor, rt: &mut BmsRuntimeState, cfg: &BmsConfig, current_10ma: i16, n: usize) {
        rt.current_cal_10ma = current_10ma;
        for _ in 0..n {
            p.tick(rt, cfg);
        }
    }

    /// The current-sense chip lost while discharging at 50 A with a cell
    /// over-voltage (the case of the review): C keeps the last current, so
    /// the state stays discharging, the charge MOSFET on and the discharge
    /// direction releases the OV protection every pass. Here the state goes
    /// idle, both MOSFETs open, the limits go to 0; and back when the chip
    /// answers again.
    #[test]
    fn lost_current_sense_opens_both_mosfets_and_recovers() {
        let _g = globals();
        let (mut p, mut rt, cfg) = healthy();
        run(&mut p, &mut rt, &cfg, -5000, 40);
        assert_eq!(rt.pack_state, state::DISCHARGING);
        assert_ne!(rt.direction_flags & direction::DISCHARGE, 0);

        // The chip stops answering: rt+0x98 would stay at -50 A (C).
        p.set_current_sense_failed(true);
        run(&mut p, &mut rt, &cfg, -5000, 1);
        assert_eq!(rt.pack_state, state::IDLE);
        assert_eq!(rt.failure_flags & failure::AFE, failure::AFE);
        assert_eq!(rt.direction_flags, 0);
        assert_eq!({ rt.filtered_current_10ma }, 0);
        let forced = mosfet::CHARGE_FORCED_OFF | mosfet::DISCHARGE_FORCED_OFF;
        assert_eq!(rt.mosfet_flags & forced, forced, "forced off in the same pass");
        assert_eq!(p.mosfet_pins(), crate::outputs::mosfet_drive::Pins::default(), "every MOSFET pin low");
        assert_eq!(crate::comms::can::limits::gate_limits(&rt, 800, 800, false), (0, 0));

        // An over-voltage protection now holds (no discharge direction to
        // release it), and the state stays idle for as long as it lasts.
        rt.raw_cell_voltages[3] = { cfg.cell_ov_protection_mv } + 50;
        run(&mut p, &mut rt, &cfg, -5000, 100);
        assert_eq!(rt.pack_state, state::IDLE);
        assert_ne!(rt.voltage_flags & voltage::CELL_OVER_VOLTAGE, 0);
        assert_eq!(p.mosfet_pins(), crate::outputs::mosfet_drive::Pins::default());
        rt.raw_cell_voltages[3] = 3300;
        run(&mut p, &mut rt, &cfg, -5000, 100);
        assert_eq!(rt.voltage_flags & voltage::CELL_OVER_VOLTAGE, 0);

        // Back: the failure clears at the end of the next pass, the MOSFETs
        // close the pass after (the discharge one through the precharge).
        p.set_current_sense_failed(false);
        run(&mut p, &mut rt, &cfg, 0, 1);
        assert_eq!(rt.failure_flags, 0);
        run(&mut p, &mut rt, &cfg, 0, 5);
        assert_eq!(rt.mosfet_flags & forced, 0);
        assert!(p.mosfet_pins().charge && p.mosfet_pins().discharge);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, 0);
    }

    /// pack_sim F2 (IMPROVEMENTS.md 48): a charge that the current sense
    /// reads as a 4 A discharge. The state is discharging; a cell over the
    /// OV protection still opens the charge MOSFET, and the discharge
    /// direction does not release the protection while the cell is above
    /// it; below, it does.
    #[test]
    #[cfg_attr(any(feature = "board-48100-v11", feature = "board-48100-v10"), ignore = "the 48200's numbers; src/board.rs tests the 48100")]
    fn a_current_offset_toward_discharge_keeps_the_over_voltage_protection() {
        let _g = globals();
        let (mut p, mut rt, cfg) = healthy();
        run(&mut p, &mut rt, &cfg, -400, 40);
        assert_eq!(rt.pack_state, state::DISCHARGING);
        assert!(p.mosfet_pins().charge, "the charge MOSFET on while discharging (its body diode)");
        rt.raw_cell_voltages[3] = { cfg.cell_ov_protection_mv } + 50;
        run(&mut p, &mut rt, &cfg, -400, 100);
        assert_eq!(rt.pack_state, state::DISCHARGING);
        assert_ne!(rt.voltage_flags & voltage::CELL_OVER_VOLTAGE, 0);
        assert_ne!(rt.mosfet_flags & mosfet::CHARGE_FORCED_OFF, 0);
        assert!(!p.mosfet_pins().charge && !p.mosfet_pins().current_limiter);
        assert!(p.mosfet_pins().discharge);
        assert_eq!(crate::comms::can::limits::gate_limits(&rt, 800, 800, false).0, 0);
        rt.raw_cell_voltages[3] = { cfg.cell_ov_protection_mv } - 50;
        run(&mut p, &mut rt, &cfg, -400, 100);
        assert_eq!(rt.voltage_flags & voltage::CELL_OVER_VOLTAGE, 0, "released below the threshold");
        assert!(p.mosfet_pins().charge);
    }

    /// pack_sim F2: in the start-up window both sides are forced off, and a
    /// discharging state no longer switches the charge MOSFET on.
    #[test]
    fn no_charge_mosfet_in_the_start_up_window() {
        let _g = globals();
        let (mut p, mut rt, cfg) = healthy();
        run(&mut p, &mut rt, &cfg, -400, 40);
        assert_eq!(rt.pack_state, state::DISCHARGING);
        rt.mosfet_flags &= !mosfet::STARTUP_COMPLETE;
        run(&mut p, &mut rt, &cfg, -400, 10);
        assert_eq!(p.mosfet_pins(), crate::outputs::mosfet_drive::Pins::default());
    }

    /// pack_sim F3 (IMPROVEMENTS.md 49): a frozen cell reading while the
    /// others move: the break-line failure, both MOSFETs open.
    #[test]
    fn a_frozen_cell_reading_opens_both_mosfets() {
        let _g = globals();
        let (mut p, mut rt, cfg) = healthy();
        assert_ne!(cfg.failure_switches & crate::config::switches::failure::WIRE_BREAK, 0, "on in the factory config");
        for mv in 3301..3330u16 {
            rt.raw_cell_voltages = [mv; 16];
            rt.raw_cell_voltages[4] = 3300;
            run(&mut p, &mut rt, &cfg, 0, 1);
        }
        run(&mut p, &mut rt, &cfg, 0, 60);
        assert_eq!(rt.failure_flags, failure::WIRE_BREAK);
        assert_eq!(p.mosfet_pins(), crate::outputs::mosfet_drive::Pins::default());
        assert_eq!(crate::comms::can::limits::gate_limits(&rt, 800, 800, false), (0, 0));
        rt.raw_cell_voltages[4] = 3331;
        run(&mut p, &mut rt, &cfg, 0, 10);
        assert_eq!(rt.failure_flags, 0);
        assert!(p.mosfet_pins().charge && p.mosfet_pins().discharge);
    }

    /// pack_sim F4 (IMPROVEMENTS.md 50): -5 °C with the factory config's
    /// charge UT protection at -10 °C: charging blocked, discharging not.
    #[test]
    fn no_charging_below_0_c() {
        let _g = globals();
        let (mut p, mut rt, cfg) = healthy();
        rt.raw_cell_temperatures = [2681; 8];
        run(&mut p, &mut rt, &cfg, 0, 60);
        assert_ne!(rt.temperature_flags & temperature::CHARGE_UNDER_TEMPERATURE, 0);
        assert!(!p.mosfet_pins().charge && p.mosfet_pins().discharge);
        rt.raw_cell_temperatures = [2741; 8]; // +1 °C: held
        run(&mut p, &mut rt, &cfg, 0, 60);
        assert!(!p.mosfet_pins().charge);
        rt.raw_cell_temperatures = [2761; 8]; // +3 °C: released
        run(&mut p, &mut rt, &cfg, 0, 60);
        assert!(p.mosfet_pins().charge);
    }

    /// Without a lost chip nothing of this runs (the C path).
    #[test]
    fn current_sense_ok_changes_nothing() {
        let _g = globals();
        let (mut p, mut rt, cfg) = healthy();
        run(&mut p, &mut rt, &cfg, 5000, 30);
        assert_eq!(rt.pack_state, state::CHARGING);
        assert_eq!(rt.failure_flags, 0);
    }

    /// The review's sequence (C 0x0800E4DC / 0x0801066E / 0x0800E4B4):
    /// charging at 50 A, a short on the output. The PA9 interrupt sends the
    /// path back to precharge, whose step 2 sees the output held down. C
    /// then closes PA10 into the short about every 400 ms until the state
    /// leaves charging (the charge direction clears the short the next pass,
    /// the discharge FET is on while charging, the step counter still at 2
    /// with the ratio at 1000). Here PA10 stays open and the precharge does
    /// not run again while the short lasts.
    #[test]
    fn short_while_charging_is_not_closed_into() {
        let _g = globals();
        let (mut p, mut rt, cfg) = healthy();
        run(&mut p, &mut rt, &cfg, 5000, 150); // past the "recently closed" window
        assert_eq!(rt.pack_state, state::CHARGING);
        assert!(p.mosfet_pins().discharge && p.mosfet_pins().charge);

        // The short: PA9 fires (outside the window: back to precharge); the
        // output stays down (ratio 90 ‰ with the FET bit set), no current.
        assert!(!SHARED.on_short_irq());
        ACROSS_FET_RAW.store(2900, Ordering::Release);
        let mut pa10_closed = 0;
        let mut precharges = 0;
        for _ in 0..200 {
            run(&mut p, &mut rt, &cfg, 0, 1);
            pa10_closed += p.mosfet_pins().discharge as u32;
            precharges += p.mosfet_pins().precharge as u32;
        }
        assert_eq!(pa10_closed, 0, "PA10 never closed into the short");
        assert_eq!(precharges, 2, "one precharge (steps 0 and 1), not one every 400 ms");
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, current::SHORT_CIRCUIT, "held until its timer");
        assert_eq!(rt.pack_state, state::IDLE);
        ACROSS_FET_RAW.store(0, Ordering::Release);
    }
}
