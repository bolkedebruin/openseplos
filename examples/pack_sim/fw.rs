//! The firmware, driven as its tasks drive it (`main.rs` spawns them):
//!
//! | task | period | here |
//! |---|---|---|
//! | AFE (`measure::afe_task`) | a read every ~100 ms, ~500 ms while balancing | [`Firmware::afe_read`]: `rt.raw_cell_voltages`, `AfeWatch` (STALE, the AFE fault) |
//! | current sense (`measure::fuel_gauge_task`) | 100 ms | [`Firmware::gauge_read`]: `rt.current_cal_10ma`, `GaugeWatch` |
//! | ADC (`measure::adc_task`) | 100 ms | [`Firmware::adc_read`]: the NTC channels, `ACROSS_FET_RAW` |
//! | 1 ms (`one_ms_task`) | 1 ms | [`Firmware::one_ms`]: `power::key`, `FastOc::tick` (after the first good AFE read) |
//! | BMS (`bms_task`) | 100 ms, after the first good AFE read | [`Firmware::pass`]: `BmsProcessor::tick` |
//! | SOC (`soc::system`) | 200 ms, from 1 s after the start | [`Firmware::soc_step`]: the task's `step` without the SOH |
//! | CAN (`comms::can::task`) | 0x351 once a second | [`Firmware::limits`]: `charge::ccl`, DVCC, `gate_limits` |
//!
//! The MOSFET pins are the board's: what the last 100 ms pass wrote
//! (`mosfet_drive::apply`), changed in between by the 1 ms over-current
//! check (`fast_oc::apply`) and the PA9 short-circuit interrupt.

use core::sync::atomic::Ordering;

use openseplos::alarms::Regs;
use openseplos::bms_task::BmsProcessor;
use openseplos::charge::ccl::Runner;
use openseplos::charge::dvcc::{DvccConfig, DvccState};
use openseplos::comms::can::limits::{dvcc_config, dvcc_inputs, gate_limits};
use openseplos::config::status_bits::{mosfet, task};
use openseplos::config::types::{BmsConfig, BmsRuntimeState, InverterFeedback};
use openseplos::measure::afe::AfeWatch;
use openseplos::measure::current::GaugeWatch;
use openseplos::outputs::mosfet_drive::{Pins, ACROSS_FET_RAW, SHARED};
use openseplos::power::key::{Keys, PowerKey};
use openseplos::protection::fast_oc::FastOc;
use openseplos::soc::system::{polarization_word, soc_from_record, SocSystem};

use crate::inverter::Limits;

/// The firmware's process-wide statics, as at a reset.
pub fn reset_globals() {
    use openseplos::protection::fast_oc::LIMIT_REQUEST;
    LIMIT_REQUEST.store(0, Ordering::Release);
    openseplos::power::key::REQUEST.store(0, Ordering::Release);
    openseplos::power::key::EXTERNAL_OFF.store(false, Ordering::Release);
    openseplos::power::shutdown::POWER_OFF.store(false, Ordering::Release);
    openseplos::storage::history::SAVE_REQ.store(false, Ordering::Release);
    openseplos::soc::discharge_counter::CLEAR_REQ.store(0, Ordering::Release);
    openseplos::comms::modbus::system::REST_CELL_MV.store(0, Ordering::Release);
    openseplos::measure::afe::STALE.store(false, Ordering::Release);
    openseplos::measure::afe::READY.store(false, Ordering::Release);
    openseplos::measure::current::GAUGE_FAILED.store(false, Ordering::Release);
    openseplos::soc::system::ESTIMATED.store(false, Ordering::Release);
    ACROSS_FET_RAW.store(0, Ordering::Release);
    SHARED.on_glitch();
    // Drop a pending interrupt event.
    let mut scratch: BmsRuntimeState = openseplos::shared::zeroed();
    let cfg: BmsConfig = openseplos::shared::zeroed();
    openseplos::outputs::mosfet_drive::MosfetDrive::new().take_short_event(&mut Regs { rt: &mut scratch, cfg: &cfg });
}

pub struct Firmware {
    pub cfg: BmsConfig,
    pub rt: BmsRuntimeState,
    pub bms: Box<BmsProcessor>,
    fast: FastOc,
    key: PowerKey,
    pub soc: SocSystem,
    soc_started: bool,
    pub polarization: u32,
    pub dcfg: DvccConfig,
    pub dvcc: DvccState,
    ccl: Runner,
    pub fb: InverterFeedback,
    afe_watch: AfeWatch,
    since_read_ms: u32,
    pub afe_ready: bool,
    pub afe_stale: bool,
    gauge_watch: GaugeWatch,
    pub gauge_failed: bool,
    /// The board's MOSFET pins.
    pub pins: Pins,
    /// Milliseconds since this start.
    pub ms: u64,
    /// The first pass ran.
    pub first_pass: bool,
    /// The pack state the last pass drove the MOSFETs in (`pack_state`
    /// before the pass; `mosfet_drive::control` reads it).
    pub drive_state: u8,
    /// The last 0x351.
    pub sent: Limits,
    pub sent_any: bool,
    /// The short-circuit interrupts and fast over-current actions so far.
    pub irqs: u32,
    pub fast_actions: u32,
}

impl Firmware {
    /// A start (`main.rs`: `load_config`, `restore_from_rtc`): the config
    /// applied, state idle, the CVL from the config, the capacity record
    /// (`full_ah100`, `remaining_ah100`, 0 = none) for the SOC task.
    pub fn boot(mut cfg: BmsConfig, full_ah100: u16, remaining_ah100: u16) -> Self {
        reset_globals();
        let mut rt: BmsRuntimeState = openseplos::shared::zeroed();
        rt.pack_state = openseplos::config::status_bits::state::IDLE;
        rt.charge_voltage_limit_10mv = cfg.charge_request_voltage_10mv;
        openseplos::config::apply::apply_config_changes(&mut cfg, &mut rt);
        rt.full_capacity_ah100 = full_ah100;
        rt.remaining_capacity_ah100 = remaining_ah100;
        // `main.rs` (`restore_from_rtc`): the SOC from the record, which
        // then counts as an estimate.
        if let Some(soc) = soc_from_record(full_ah100, remaining_ah100) {
            rt.soc_permille = soc;
            openseplos::soc::system::ESTIMATED.store(true, Ordering::Release);
        }
        let mut bms = Box::new(BmsProcessor::new());
        // The persist task's restore with an empty EEPROM.
        bms.learner().restore(None);
        let nominal_mah = cfg.rated_capacity_ah100 as i32 * 10;
        let dcfg = dvcc_config(&cfg, &openseplos::storage::settings::Settings::DEFAULT);
        let mut dvcc = DvccState::new();
        dvcc.init(&dcfg);
        Self {
            cfg,
            rt,
            bms,
            fast: FastOc::new(),
            key: PowerKey::new(),
            soc: SocSystem::new(if nominal_mah > 0 { nominal_mah } else { 200_000 }),
            soc_started: false,
            polarization: 0,
            dcfg,
            dvcc,
            ccl: Runner::new(),
            fb: InverterFeedback::new(),
            afe_watch: AfeWatch::new(),
            since_read_ms: 0,
            afe_ready: false,
            afe_stale: false,
            gauge_watch: GaugeWatch::new(),
            gauge_failed: false,
            pins: Pins::default(),
            ms: 0,
            first_pass: false,
            drive_state: 0,
            sent: Limits::default(),
            sent_any: false,
            irqs: 0,
            fast_actions: 0,
        }
    }

    pub fn startup_complete(&self) -> bool {
        self.rt.mosfet_flags & mosfet::STARTUP_COMPLETE != 0
    }

    /// The AFE task's read: `cells` None = the read failed; `dt_ms` since
    /// its last read. The firmware's watch (`afe::AfeWatch`) restarts the AFE after
    /// 2 s without a good read (STALE from there) and sets the AFE fault at
    /// the tenth restart.
    pub fn afe_read(&mut self, cells: Option<[u16; 16]>, dt_ms: u32) {
        self.since_read_ms = 0;
        if let Some(c) = cells {
            self.rt.raw_cell_voltages = c;
            self.afe_ready = true;
            openseplos::measure::afe::READY.store(true, Ordering::Release);
        }
        let act = self.afe_watch.tick(dt_ms, cells.is_some());
        self.afe_stale = self.afe_watch.stale();
        openseplos::measure::afe::STALE.store(self.afe_stale, Ordering::Release);
        if act.fault && self.afe_ready {
            self.rt.task_flags |= task::AFE_FAULT;
        }
    }

    /// The current-sense task's cycle: `reading` None = it failed.
    pub fn gauge_read(&mut self, reading: Option<i16>) {
        if let Some(i) = reading {
            self.rt.current_cal_10ma = i;
        }
        let failed = self.gauge_watch.cycle(reading.is_some());
        if failed && reading.is_none() {
            self.rt.current_cal_10ma = 0;
        }
        self.gauge_failed = failed;
        openseplos::measure::current::GAUGE_FAILED.store(failed, Ordering::Release);
    }

    /// The ADC task: the NTC channels (0.1 K: four cells, ambient, power)
    /// and the voltage across the discharge MOSFET.
    pub fn adc_read(&mut self, ntc: [i16; 6], across: u16) {
        let mut cells = self.rt.raw_cell_temperatures;
        cells[..4].copy_from_slice(&ntc[..4]);
        self.rt.raw_cell_temperatures = cells;
        self.rt.raw_ambient_temp = ntc[4];
        self.rt.raw_power_temp = ntc[5];
        ACROSS_FET_RAW.store(across, Ordering::Release);
    }

    /// One millisecond of the 1 ms task: the start-up window and the power
    /// button (`activation`: an outside source on the output terminals,
    /// PE11), then the over-current check on the board's pins.
    pub fn one_ms(&mut self, activation: bool) {
        self.ms += 1;
        let keys = Keys { button_pressed: false, switch_on: true, activation };
        let (mut m, mut misc, mut st) = (self.rt.mosfet_flags, self.rt.misc_flags, self.rt.pack_state);
        if self.key.tick(keys, self.cfg.function_switches, &mut m, &mut misc, &mut st) {
            openseplos::power::key::raise_request();
        }
        if self.key.external_switch_tick(!keys.switch_on, self.cfg.function_switches, m, self.rt.parallel_role) {
            openseplos::power::key::EXTERNAL_OFF.store(true, Ordering::Release);
        }
        (self.rt.mosfet_flags, self.rt.misc_flags, self.rt.pack_state) = (m, misc, st);
        let _ = self.key.take_led();
        if self.afe_ready {
            let act = self.fast.tick(&mut Regs { rt: &mut self.rt, cfg: &self.cfg });
            // `fast_oc::apply`.
            if act.discharge_off {
                self.pins.discharge = false;
            }
            if act.charge_off {
                self.pins.charge = false;
                self.pins.current_limiter = false;
            }
            if act.to_limiter {
                self.pins.current_limiter = true;
                self.pins.charge = false;
            }
            self.fast_actions += (act.discharge_off || act.charge_off || act.to_limiter) as u32;
        }
    }

    /// The PA9 comparator's rising edge (the handler's decision after its
    /// debounce, `mosfet_drive::Shared::on_short_irq`): both discharge
    /// pins low (a short within the "recently closed" window), or back to
    /// precharge.
    pub fn short_irq(&mut self) {
        self.irqs += 1;
        if SHARED.on_short_irq() {
            self.pins.discharge = false;
            self.pins.precharge = false;
        } else {
            self.pins.discharge = false;
            self.pins.precharge = true;
        }
    }

    /// The BMS task's 100 ms pass (only after the first good AFE read).
    pub fn pass(&mut self) -> bool {
        if !self.afe_ready {
            return false;
        }
        self.bms.set_current_sense_failed(self.gauge_failed);
        self.drive_state = self.rt.pack_state;
        self.bms.tick(&mut self.rt, &self.cfg);
        self.pins = self.bms.mosfet_pins();
        self.first_pass = true;
        true
    }

    /// The SOC task's step, every 200 ms from 1 s after the start (its
    /// `step`, without the SOH and the saves).
    pub fn soc_step(&mut self) {
        if self.ms < 1000 {
            return;
        }
        let (current_ma, avg_mv, temp_01c) = SocSystem::read_inputs(&self.rt);
        if !self.soc_started {
            self.soc_started = true;
            let (full, rem) = ({ self.rt.full_capacity_ah100 }, { self.rt.remaining_capacity_ah100 });
            self.soc.restore_capacity(full as i32 * 10);
            match soc_from_record(full, rem) {
                Some(soc) => self.soc.init_from_soc(soc, temp_01c),
                None => self.soc.init_from_ocv(avg_mv, temp_01c),
            }
        }
        self.soc.set_full_anchor(openseplos::soc::system::full_anchor_mv(&self.cfg));
        self.soc.cells_full({ self.rt.shutdown_flags } & openseplos::config::status_bits::shutdown::CELLS_FULL != 0);
        let result = self.soc.update(current_ma, avg_mv, temp_01c, 200);
        self.polarization = polarization_word(&self.soc.ekf, current_ma);
        SocSystem::write_outputs(&mut self.rt, &result);
    }

    /// The CAN task's 0x351 (`can::task::Limits::step`), once a second;
    /// `keepalive`: a 0x305 came in this second.
    pub fn limits(&mut self, keepalive: bool) -> Limits {
        if keepalive {
            self.fb.handle_keepalive();
        }
        self.fb.tick(1000);
        if self.startup_complete() {
            let learned = *self.bms.learner().learned();
            self.ccl.step(&self.rt, &learned, &self.dcfg, self.cfg.rated_capacity_ah100, self.afe_stale, self.polarization, None);
            let inputs = self.ccl.apply(dvcc_inputs(&self.rt, &self.fb));
            self.dvcc.update(&self.dcfg, &inputs);
        }
        let (ccl, dcl) = gate_limits(&self.rt, self.dvcc.ccl, self.dvcc.dcl, self.afe_stale);
        self.sent = Limits { cvl_dv: self.dvcc.cvl, ccl_da: ccl, dcl_da: dcl };
        self.sent_any = true;
        self.sent
    }

    /// The AFE reads every ~100 ms, ~500 ms while the balance mask is set
    /// (`afe_task`: 90 / 490 ms after a read, plus the conversion).
    pub fn afe_due(&mut self) -> bool {
        self.since_read_ms += 100;
        let period = if { self.rt.balance_mask } != 0 { 500 } else { 100 };
        self.since_read_ms >= period
    }
}
