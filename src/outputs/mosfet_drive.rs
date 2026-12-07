//! MOSFET pin driver and precharge, as C V1.43l does them.
//!
//! The protection forces MOSFETs off (runtime+0x67 bits 4/5,
//! `protection::faults::evaluate_fault_flags`); `MosfetDrive::control` decides which
//! should be on (bits 0-3, C 0x0800DC30/0x0800E4DC/0x0800EA58).
//! This module turns those flags into pin levels. Before it, Rust drove no
//! MOSFET pin at all: PA10/PA11/PD0/PB11 were floating inputs.
//!
//! C's MOSFET batch 0x080148E4 runs every 100 ms, right after the fault
//! evaluation 0x08014720 has set the forced-off bits 4/5:
//!
//! - **0x0800DC30 / 0x0800E4DC / 0x0800EA58, which FETs are on**
//!   ([`MosfetDrive::control`]):
//!   - Charge FET (bit1): on while discharging, so the current does not run
//!     through its body diode. Otherwise it is on unless bit4 (charge forced
//!     off) is set.
//!   - Current-limit FET (bit2), by cfg+0xDA:
//!     - bit6: charge always runs through the limiter, unless 0x6A bit3
//!       ("Current Limit FETs Off", Modbus 0x1512) is set.
//!     - bit7: the limiter runs for cfg+0x4A ticks once
//!       [`MosfetDrive::limiter_request`] is set (C 0x200000F2, set by the
//!       charge over-current path 0x0801199E, not ported).
//!     - Neither bit: no limiter.
//!   - Discharge FET (bit0): on while charging, likewise (not in C: unless
//!     a short circuit is set, rt+0x64 bit6).
//!     Otherwise it is on unless bit5 (discharge forced off) is set or the
//!     state is 0x20.
//!   - Heater (bit3): on for 0x63 bit6 (cell temperature low heating), 0x6A
//!     bit5 (Modbus 0x1514 "Heater FETs On") or 0x6B bit0 (cooling). Not in
//!     C: the first two not during an over-temperature protection or an NTC
//!     failure ([`heater_blocked`]).
//! - **0x0800E888, timed force-off** ([`MosfetDrive::force_off_timers`]):
//!   runtime+0x6A bit1 keeps the discharge FET off and bit2 keeps the charge
//!   and current-limit FETs off, each for 3000 ticks (300 s), then clears
//!   itself. bit5 is a 300 s timer that turns nothing off here. bit3 is a
//!   one-tick pulse (see PE13 below).
//! - **0x0801058C, pin driver** ([`MosfetDrive::drive`]):
//!   - PA11 = charge FET (0x67 bit1).
//!   - PE12 = 0x67 bit3 ("Temp. regulate FET").
//!   - PE13 = current-limit FET (0x67 bit2), held low for the tick 0x6A
//!     bit3 is set.
//!   - Discharge (0x67 bit0) is switched with precharge:
//!     - PD0 is the precharge FET, PA10 the main discharge FET.
//!     - PB11 is high while a precharge runs.
//!     - The step counter is runtime+0x89, one step per tick.
//!     - The input is runtime+0x22: the output voltage in permille of the
//!       pack voltage (ADC 0x08008B98, `output_ratio_permille`).
//!     - Steps 0-1 switch precharge on. From step 2:
//!       - above cfg+0x58 ("Normal precharge completion rate", 80 %):
//!         switch to PA10 (done);
//!       - below 10 % before the timeout: output short circuit;
//!       - at the timeout cfg+0x5C ("Precharge over time", 30 steps = 3 s):
//!         done if at least cfg+0x5A ("Abnormal precharge completion rate",
//!         20 %), otherwise short circuit.
//!     - Short circuit clears 0x67 bit0, sets 0x64 bit6 ("Output
//!       short-circuit protection") and opens everything.
//!     - After a completed precharge, C sets a flag (0x20000004 byte 0) for
//!       100 ticks: [`MosfetDrive::recently_closed`].
//! - **PA9 short-circuit interrupt** (C 0x08014170 arms EXTI line 9, rising
//!   edge; handler 0x0800B8DC): a hardware comparator on PA9. The handler
//!   debounces PA9 for [`debounce_count`] of cfg+0x44 ("Output
//!   short-circuit delay", us), or of cfg+0x56 while the "recently closed"
//!   flag is set, then (rt+0x89 = 0 in both cases):
//!     - recently closed: short circuit. PA10 and PD0 low, 0x64 bit6 set,
//!       0x67 bit0 cleared, flag cleared;
//!     - otherwise: PA10 low, PD0 high, i.e. back to precharge, whose step
//!       2 then catches an output that stays down.
//!   PA9 dropping during the debounce clears the flag and does nothing else.
//!   Here the handler (`hal::ShortCircuitIrq`) switches the pins at once,
//!   as C; the runtime-byte effects are applied by the BMS task at the
//!   start of its next tick ([`MosfetDrive::take_short_event`]), before the
//!   fault evaluation, so the interrupt never races the task's
//!   read-modify-writes. Not ported: the PE8 (EXTI8) wake part of the
//!   shared handler, used only by C's sleep.

use crate::config::switches;
use crate::config::status_bits::{ambient, cooling, current, failure, mosfet, request, state, temperature, SetBits};
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU8, Ordering};

use crate::alarms::Regs;

/// Pin levels C writes in 0x0801058C (true = high).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pins {
    /// The main discharge FET (PA10).
    pub discharge: bool,
    /// The charge FET (PA11).
    pub charge: bool,
    /// The precharge FET (PD0).
    pub precharge: bool,
    /// High while a precharge runs (PB11).
    pub precharging: bool,
    /// The heater FET (PE12): 0x67 bit3 ("Temp. regulate FET on").
    pub heater: bool,
    /// The current-limit FET (PE13).
    pub current_limiter: bool,
}

/// State shared between the 100 ms driver and the PA9 interrupt.
pub struct Shared {
    /// C 0x20000004 byte 0: a precharge completed less than 10 s ago.
    closed: AtomicBool,
    /// Pending interrupt result: [`EVENT_NONE`], [`EVENT_RETRY`], [`EVENT_SHORT`].
    event: AtomicU8,
    /// Debounce counts: [normal (cfg+0x44), recently closed (cfg+0x56)].
    debounce: [AtomicU16; 2],
}

pub const EVENT_NONE: u8 = 0;
/// Outside the window: back to precharge.
pub const EVENT_RETRY: u8 = 1;
/// Inside the window: short circuit.
pub const EVENT_SHORT: u8 = 2;

impl Shared {
    pub const fn new() -> Self {
        Self {
            closed: AtomicBool::new(false),
            event: AtomicU8::new(EVENT_NONE),
            debounce: [AtomicU16::new(0), AtomicU16::new(0)],
        }
    }

    /// The interrupt's decision after the debounce (C 0x0800B92C): returns
    /// what to do with PA10/PD0 (`true` = short circuit: both low; `false`
    /// = back to precharge: PA10 low, PD0 high) and records the event.
    pub fn on_short_irq(&self) -> bool {
        let short = self.closed.swap(false, Ordering::AcqRel);
        self.event.fetch_max(if short { EVENT_SHORT } else { EVENT_RETRY }, Ordering::AcqRel);
        short
    }

    /// PA9 dropped during the debounce (C 0x0800B926).
    pub fn on_glitch(&self) {
        self.closed.store(false, Ordering::Release);
    }

    /// Debounce count for the current window (C 0x0800B8F6).
    pub fn debounce_now(&self) -> u16 {
        let i = self.closed.load(Ordering::Acquire) as usize;
        self.debounce[i].load(Ordering::Relaxed)
    }

    pub fn event_pending(&self) -> bool {
        self.event.load(Ordering::Acquire) != EVENT_NONE
    }
}

/// The firmware's instance.
pub static SHARED: Shared = Shared::new();

/// C 0x0800D4F4 / 0x0800D51C: a delay in us (cfg+0x44 / cfg+0x56) to loop
/// counts of about 9 us after a fixed 106 us: 0 at or below 106, else at
/// least 1.
pub fn debounce_count(us: u16) -> u16 {
    if us <= 106 {
        0
    } else {
        ((us - 106) / 9).max(1)
    }
}

const FORCE_OFF_TICKS: u16 = 3000;
const SHORT_RATIO: u16 = 100;
const CLOSED_WINDOW: u16 = 100;

pub struct MosfetDrive {
    pub pins: Pins,
    /// Shared with the PA9 interrupt (the C flag 0x20000004 byte 0 lives here).
    shared: &'static Shared,
    /// C 0x20000004 +0x12.
    closed_ticks: u16,
    /// C 0x20000004 +0x24 / +0x22 / +0x26: 0x6A bit1 / bit2 / bit5 timers.
    force_ticks: [u16; 3],
    /// C 0x200000F2: switch charging onto the current limiter (cfg+0xDA bit7).
    pub limiter_request: bool,
    /// C 0x20000004 +0x10: current-limiter ticks left.
    limiter_ticks: u16,
}

impl MosfetDrive {
    pub const fn new() -> Self {
        Self::with_shared(&SHARED)
    }

    pub const fn with_shared(shared: &'static Shared) -> Self {
        Self {
            pins: Pins {
                discharge: false,
                charge: false,
                precharge: false,
                precharging: false,
                heater: false,
                current_limiter: false,
            },
            shared,
            closed_ticks: 0,
            force_ticks: [0; 3],
            limiter_request: false,
            limiter_ticks: 0,
        }
    }

    /// The discharge path closed after a precharge less than 10 s ago.
    pub fn recently_closed(&self) -> bool {
        self.shared.closed.load(Ordering::Acquire)
    }

    fn set_closed(&self, v: bool) {
        self.shared.closed.store(v, Ordering::Release);
    }

    /// Start of the BMS tick, before the fault evaluation: apply what the
    /// PA9 interrupt did (C 0x0800B934..0x0800B95E, done in the handler
    /// there), and refresh its debounce counts from the config.
    pub fn take_short_event(&mut self, r: &mut Regs) {
        self.shared.debounce[0].store(debounce_count(r.cfg.short_circuit_delay_us), Ordering::Relaxed);
        self.shared.debounce[1].store(debounce_count(r.cfg.short_circuit_precharge_rate), Ordering::Relaxed);
        match self.shared.event.swap(EVENT_NONE, Ordering::AcqRel) {
            EVENT_SHORT => {
                r.rt.precharge_step_counter = 0;
                r.rt.current_flags |= current::SHORT_CIRCUIT;
                r.rt.mosfet_flags.set_bits(mosfet::DISCHARGE_FET, false);
                self.pins.discharge = false;
                self.pins.precharge = false;
            }
            EVENT_RETRY => {
                r.rt.precharge_step_counter = 0;
                self.pins.discharge = false;
                self.pins.precharge = true;
            }
            _ => {}
        }
    }

    /// One 100 ms tick, the C batch 0x080148E4 after the fault evaluation:
    /// 0x0800DC30, 0x0800E4DC, 0x0800EA58, 0x0800E888, 0x0801058C.
    pub fn tick(&mut self, r: &mut Regs) {
        self.control(r);
        self.force_off_timers(r);
        self.drive(r);
    }

    /// C 0x0800DC30 (charge FET, current limiter), 0x0800E4DC (discharge
    /// FET), 0x0800EA58 (heater).
    pub fn control(&mut self, r: &mut Regs) {
        let pack_state = r.rt.pack_state;
        let flags = r.rt.mosfet_flags;
        // 0x0800DC30
        let chg_on = (flags | mosfet::CHARGE_FET) & !mosfet::LIMITER_FET;
        let chg_off = flags & !mosfet::CHARGE_FET;
        // C turns the charge FET on while discharging whatever is forced off
        // (so the discharge current does not run through its body diode).
        // Not in C (IMPROVEMENTS.md 48): a side forced off comes first. While
        // discharging that is the start-up window (both sides off: nothing
        // flows) or an over-voltage protection the discharge has not pulled
        // below its threshold (`protection::faults`): a current reading
        // offset toward discharge holds the state at discharging while a
        // charge current flows.
        if flags & mosfet::CHARGE_FORCED_OFF != 0 {
            r.rt.mosfet_flags = chg_off & !mosfet::LIMITER_FET;
            self.limiter_ticks = 0;
            self.limiter_request = false;
        } else if pack_state & state::DISCHARGING != 0 {
            r.rt.mosfet_flags = chg_on;
            self.limiter_request = false;
            self.limiter_ticks = 0;
        } else {
            let mode = r.cfg.function_switches;
            let limiter_off = r.rt.request_flags & request::LIMITER_OFF != 0;
            if mode & switches::function::ACTIVE_LIMITER != 0 {
                r.rt.mosfet_flags = if limiter_off { chg_on } else { chg_off | mosfet::LIMITER_FET };
            } else if mode & switches::function::PASSIVE_LIMITER != 0 {
                if limiter_off {
                    r.rt.mosfet_flags = chg_on;
                } else if self.limiter_ticks != 0 {
                    r.rt.mosfet_flags = chg_off | mosfet::LIMITER_FET;
                    self.limiter_request = false;
                } else if self.limiter_request {
                    self.limiter_request = false;
                    r.rt.mosfet_flags = chg_off | mosfet::LIMITER_FET;
                    self.limiter_ticks = r.cfg.limiter_on_ticks;
                } else {
                    r.rt.mosfet_flags = chg_on;
                }
            } else {
                r.rt.mosfet_flags = chg_on;
                self.limiter_ticks = 0;
                self.limiter_request = false;
            }
        }
        // 0x0800DC84: limiter timer (counts down once per call).
        self.limiter_ticks = self.limiter_ticks.saturating_sub(1);

        // 0x0800E4DC: discharge FET. While charging C turns it on whatever
        // is forced off (the fault evaluation releases the discharge side
        // then anyway), so the charge current does not run through its body
        // diode. Not while a short circuit is set (not in C): the precharge
        // would close PA10 into the short
        // (`alarms::current::CurrentState::protections`). Outside charging
        // it forces the discharge side off already (`faults`). (Its lock is
        // set only at a timed release, cfg+0x46 = 60 s after the short; a
        // charge direction then is current after the short, which releases
        // the lock as C.)
        let flags = r.rt.mosfet_flags;
        let dchg_on = if pack_state & state::CHARGING != 0 {
            r.rt.current_flags & current::SHORT_CIRCUIT == 0
        } else {
            flags & mosfet::DISCHARGE_FORCED_OFF == 0 && pack_state & state::SHUTDOWN == 0
        };
        r.rt.mosfet_flags.set_bits(mosfet::DISCHARGE_FET, dchg_on);

        // 0x0800EA58: heater. Not in C: the heating request and the Modbus
        // test (0x1514) only without an over-temperature protection (cell,
        // ambient, MOSFET) or an NTC failure ([`heater_blocked`]). The
        // cooling request (cfg+0xD7 bit1, the same FET driving a cooler
        // above cfg+0x98) is not blocked: it is for the heat.
        let heat = (!heater_blocked(r)
            && (r.rt.ambient_flags & ambient::HEATING != 0 || r.rt.request_flags & request::HEATER_ON != 0))
            || r.rt.cooling_flags & cooling::ON != 0;
        r.rt.mosfet_flags.set_bits(mosfet::HEATER_FET, heat);
    }

    /// C 0x0800E888.
    pub fn force_off_timers(&mut self, r: &mut Regs) {
        // bit1: discharge FET off for 300 s.
        if r.rt.request_flags & request::DISCHARGE_FETS_OFF != 0 {
            r.rt.mosfet_flags.set_bits(mosfet::DISCHARGE_FET, false);
            if !step(&mut self.force_ticks[0]) {
                r.rt.request_flags.set_bits(request::DISCHARGE_FETS_OFF, false);
            }
        } else {
            self.force_ticks[0] = 0;
        }
        // bit2: charge and current-limit FETs off for 300 s.
        if r.rt.request_flags & request::CHARGE_FETS_OFF != 0 {
            r.rt.mosfet_flags.set_bits(mosfet::LIMITER_FET | mosfet::CHARGE_FET, false);
            if !step(&mut self.force_ticks[1]) {
                r.rt.request_flags.set_bits(request::CHARGE_FETS_OFF, false);
            }
        } else {
            self.force_ticks[1] = 0;
        }
        // bit3: one-tick pulse, cleared here (0x0801058C read it the tick before).
        r.rt.request_flags.set_bits(request::LIMITER_OFF, false);
        // bit5: 300 s timer.
        if r.rt.request_flags & request::HEATER_ON != 0 {
            if !step(&mut self.force_ticks[2]) {
                r.rt.request_flags.set_bits(request::HEATER_ON, false);
            }
        } else {
            self.force_ticks[2] = 0;
        }
    }

    /// The pin driver (C 0x0801058C, module docs): the current limiter, the
    /// discharge path with its precharge, the "recently closed" window, the
    /// charge MOSFET and the heater.
    pub fn drive(&mut self, r: &mut Regs) {
        let flags = r.rt.mosfet_flags;
        // 0x0801059C: current-limit FET, low for the tick 0x6A bit3 is set.
        self.pins.current_limiter = flags & mosfet::LIMITER_FET != 0 && r.rt.request_flags & request::LIMITER_OFF == 0;

        if flags & mosfet::DISCHARGE_FET != 0 {
            self.precharge(r);
        } else {
            // 0x080106BE: discharge off.
            self.discharge_path(false, false);
            r.rt.precharge_step_counter = 0;
            self.closed_ticks = 0;
            self.set_closed(false);
            self.pins.precharging = false;
        }

        self.track_closed_window(r);

        // 0x08010706: charge FET and PE12, from 0x67 as it is now.
        let flags = r.rt.mosfet_flags;
        self.pins.charge = flags & mosfet::CHARGE_FET != 0;
        self.pins.heater = flags & mosfet::HEATER_FET != 0;
    }

    /// The discharge path while the discharge MOSFET should be on: precharge
    /// through PD0 until the output is up, then the main MOSFET PA10 (module
    /// docs). The step counter runtime+0x89: 0 starts the precharge, then one
    /// step per tick; above the timeout cfg+0x5C the path is closed.
    fn precharge(&mut self, r: &mut Regs) {
        let step = r.rt.precharge_step_counter;
        let timeout = r.cfg.precharge_timeout_100ms;
        if step > timeout {
            // 0x080105E8: precharge done, main FET on.
            self.discharge_path(true, false);
        } else if step == 0 {
            // 0x08010628: start the precharge.
            self.discharge_path(false, true);
            self.closed_ticks = 0;
            self.pins.precharging = true;
            r.rt.precharge_step_counter = 1;
        } else if step == 1 {
            // 0x0801063C
            self.discharge_path(false, true);
            r.rt.precharge_step_counter = 2;
        } else {
            let ratio = r.rt.output_ratio_permille;
            if ratio > r.cfg.normal_precharge_rate_permille {
                // 0x0801060C: output up, close the main FET.
                self.set_closed(true);
                r.rt.precharge_step_counter = timeout.wrapping_add(1);
                self.discharge_path(true, false);
                self.pins.precharging = false;
            } else if step < timeout {
                if ratio < SHORT_RATIO {
                    // 0x0801066E: output held down, short circuit.
                    self.short_circuit(r);
                } else {
                    // 0x08010680: keep precharging.
                    r.rt.precharge_step_counter = step + 1;
                    self.discharge_path(false, true);
                }
            } else {
                // 0x0801068C: timeout.
                r.rt.precharge_step_counter = step.wrapping_add(1);
                if ratio < r.cfg.abnormal_precharge_rate_permille {
                    self.short_circuit(r);
                } else {
                    self.set_closed(true);
                    self.discharge_path(true, false);
                }
                self.pins.precharging = false;
            }
        }
    }

    /// The main discharge MOSFET (PA10) and the precharge MOSFET (PD0).
    fn discharge_path(&mut self, main: bool, precharge: bool) {
        self.pins.discharge = main;
        self.pins.precharge = precharge;
    }

    /// The "recently closed" window (0x080106D2): it ends CLOSED_WINDOW
    /// ticks after the path closed, or stays open while the short-circuit
    /// bit (runtime+0x64 bit6) is set; see [`MosfetDrive::recently_closed`].
    fn track_closed_window(&mut self, r: &mut Regs) {
        if self.recently_closed() {
            if r.rt.current_flags & current::SHORT_CIRCUIT != 0 {
                self.closed_ticks = 0;
            } else if self.closed_ticks < CLOSED_WINDOW {
                self.closed_ticks += 1;
            } else {
                self.closed_ticks = 0;
                self.set_closed(false);
            }
        } else {
            self.closed_ticks = 0;
        }
    }

    fn short_circuit(&mut self, r: &mut Regs) {
        r.rt.mosfet_flags.set_bits(mosfet::DISCHARGE_FET, false);
        r.rt.current_flags |= current::SHORT_CIRCUIT;
        self.pins.discharge = false;
        self.pins.precharge = false;
        self.pins.precharging = false;
    }
}

/// The heater interlock (not in C, whose 0x0800EA58 switches PE12 on for
/// the heating request rt+0x63 bit6 or the Modbus test 0x6A bit5 whatever
/// the temperatures): any cell over-temperature protection (charge or
/// discharge, rt+0x62 bits 1/5), the ambient or MOSFET one (rt+0x63 bits
/// 1/5), or the NTC failure (rt+0x69 bit0). C's heating request already
/// needs no failure (`alarms::temperature`, 0x0800DE40) but looks only at
/// the lowest cell temperature; the test command looks at nothing.
pub fn heater_blocked(r: &Regs) -> bool {
    r.rt.temperature_flags & (temperature::CHARGE_OVER_TEMPERATURE | temperature::DISCHARGE_OVER_TEMPERATURE) != 0
        || r.rt.ambient_flags & (ambient::AMBIENT_OVER_TEMPERATURE | ambient::MOSFET_OVER_TEMPERATURE) != 0
        || r.rt.failure_flags & failure::NTC != 0
}

/// Count a force-off timer; false (and reset) when it ran out.
fn step(t: &mut u16) -> bool {
    if *t < FORCE_OFF_TICKS {
        *t += 1;
        true
    } else {
        *t = 0;
        false
    }
}

/// The voltage across the discharge FET (PB1): the averaged ADC count (8
/// scans), published by the ADC task; the BMS task turns it into
/// runtime+0x22 at the start of its tick, as C 0x08008B98 does in the
/// batch right before the cell chain.
pub static ACROSS_FET_RAW: core::sync::atomic::AtomicU16 = core::sync::atomic::AtomicU16::new(0);

/// runtime+0x22 as C's ADC task computes it (0x08008B98): with the
/// discharge FET on, `(total - across) * 1000 / total`, where `total` is the
/// cell sum (runtime+0x79, mV) and `across_mv` the PB1 reading; 1000 while
/// the discharge FET is off or the reading exceeds the cell sum.
pub fn output_ratio_permille(discharge_on: bool, total_mv: u32, across_mv: u32) -> u16 {
    if !discharge_on || total_mv < across_mv {
        return 1000;
    }
    if total_mv == 0 {
        return 0; // Cortex-M udiv by zero gives 0
    }
    ((total_mv - across_mv) * 1000 / total_mv) as u16
}

/// [`ACROSS_FET_RAW`] (PB1 ADC count) to mV, as C (`adc * 0x108EA >> 12`).
pub fn across_fet_mv(adc: u16) -> u32 {
    (adc as u32 * 0x108EA) >> 12
}

#[cfg(feature = "hal")]
mod hal {
    use super::{Pins, SHARED};
    use crate::platform::pins::{
        CHARGE_FET, DISCHARGE_FET, HEATER_FET, LIMITER_FET, PRECHARGE_FET, PRECHARGING, SHORT_CIRCUIT,
    };

    /// Write the pin levels in C's order (0x0801058C: PE13, discharge path,
    /// PA11, PE12). The pins are push-pull outputs (low) from `main`; this
    /// only writes BSRR/BRR, as C does. With the interrupts masked, so the
    /// PA9 handler cannot fire in between: while its event is pending, its
    /// PA10/PD0 levels stand until the next tick has applied it.
    pub fn apply(p: &Pins) {
        cortex_m::interrupt::free(|_| {
            LIMITER_FET.set(p.current_limiter);
            if !SHARED.event_pending() {
                DISCHARGE_FET.set(p.discharge);
                PRECHARGE_FET.set(p.precharge);
            }
            PRECHARGING.set(p.precharging);
            CHARGE_FET.set(p.charge);
            HEATER_FET.set(p.heater);
        });
    }

    use embassy_stm32::pac::{AFIO, EXTI};

    /// PA9's EXTI line.
    const LINE: usize = 9;
    /// PE8's (the wake line C's shared handler also serves, module docs).
    const WAKE_LINE: usize = 8;
    /// One debounce count: about 9 us, the unit C's own conversion assumes
    /// (`debounce_count`: (us - 106) / 9; its loop 0x0800AF8E plus the IDR
    /// reads, at C's 48 MHz).
    const COUNT_CYCLES: u32 = crate::cycles_us(9);

    fn short_circuit_signalled() -> bool {
        SHORT_CIRCUIT.is_high()
    }

    /// Arm EXTI line 9 on PA9, rising edge (C 0x08014170). PA9 must be a
    /// floating input (`main`); the interrupt is bound to
    /// [`ShortCircuitIrq`] and enabled at the highest priority by the caller.
    pub fn arm_short_circuit() {
        AFIO.exticr(LINE / 4).modify(|w| w.set_exti(LINE % 4, 0)); // port A
        EXTI.ftsr(0).modify(|w| w.set_line(LINE, false));
        EXTI.rtsr(0).modify(|w| w.set_line(LINE, true));
        EXTI.pr(0).write(|w| w.set_line(LINE, true));
        EXTI.imr(0).modify(|w| w.set_line(LINE, true));
    }

    /// EXTI9_5 handler, C 0x0800B8DC (see the module docs).
    pub struct ShortCircuitIrq;

    impl embassy_stm32::interrupt::typelevel::Handler<embassy_stm32::interrupt::typelevel::EXTI9_5>
        for ShortCircuitIrq
    {
        unsafe fn on_interrupt() {
            if short_circuit_signalled() {
                let mut count = SHARED.debounce_now();
                let mut glitch = false;
                loop {
                    if !short_circuit_signalled() {
                        glitch = true;
                        break;
                    }
                    if count == 0 {
                        break;
                    }
                    cortex_m::asm::delay(COUNT_CYCLES);
                    count -= 1;
                }
                if glitch {
                    SHARED.on_glitch();
                } else if EXTI.pr(0).read().line(LINE) {
                    // PA10 low first, then PD0 (C 0x0800B950 / 0x0800B968).
                    DISCHARGE_FET.set_low();
                    PRECHARGE_FET.set(!SHARED.on_short_irq());
                }
            }
            EXTI.pr(0).write(|w| {
                w.set_line(LINE, true);
                w.set_line(WAKE_LINE, true);
            });
        }
    }
}

#[cfg(feature = "hal")]
pub use hal::{apply, arm_short_circuit, ShortCircuitIrq};


#[cfg(test)]
mod tests {
    use super::*;
    use crate::alarms::test_util::structs;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    fn cfg_defaults(cfg: &mut BmsConfig) {
        cfg.normal_precharge_rate_permille = 800;
        cfg.abnormal_precharge_rate_permille = 200;
        cfg.precharge_timeout_100ms = 30;
    }

    fn tick_with_ratio(d: &mut MosfetDrive, rt: &mut BmsRuntimeState, cfg: &BmsConfig, ratio: u16) {
        rt.output_ratio_permille = ratio;
        d.drive(&mut Regs { rt, cfg });
    }

    #[test]
    fn precharge_then_main_fet() {
        let (mut rt, mut cfg) = structs();
        cfg_defaults(&mut cfg);
        let mut d = MosfetDrive::with_shared(Box::leak(Box::new(Shared::new())));
        rt.mosfet_flags = mosfet::DISCHARGE_FET;
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        assert_eq!((d.pins.precharge, d.pins.discharge, d.pins.precharging), (true, false, true));
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        // Rising output, still below 80 %: keep precharging.
        for _ in 0..5 {
            tick_with_ratio(&mut d, &mut rt, &cfg, 500);
            assert!(d.pins.precharge && !d.pins.discharge);
        }
        tick_with_ratio(&mut d, &mut rt, &cfg, 850);
        assert_eq!((d.pins.precharge, d.pins.discharge, d.pins.precharging), (false, true, false));
        assert_eq!({ rt.precharge_step_counter }, 31);
        assert!(d.recently_closed());
        // Stays closed whatever the ratio does now.
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        assert!(d.pins.discharge);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, 0);
        // The "recently closed" window ends after 100 ticks.
        for _ in 0..100 {
            tick_with_ratio(&mut d, &mut rt, &cfg, 1000);
        }
        assert!(!d.recently_closed());
    }

    #[test]
    fn output_held_down_is_a_short_circuit() {
        let (mut rt, mut cfg) = structs();
        cfg_defaults(&mut cfg);
        let mut d = MosfetDrive::with_shared(Box::leak(Box::new(Shared::new())));
        rt.mosfet_flags = mosfet::DISCHARGE_FET;
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        tick_with_ratio(&mut d, &mut rt, &cfg, 50); // step 2, below 10 %
        assert_eq!(rt.mosfet_flags & mosfet::DISCHARGE_FET, 0);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, current::SHORT_CIRCUIT);
        assert_eq!(d.pins, Pins::default());
    }

    #[test]
    fn timeout_closes_above_20_percent_and_fails_below() {
        for (ratio, closes) in [(300u16, true), (150, false)] {
            let (mut rt, mut cfg) = structs();
            cfg_defaults(&mut cfg);
            let mut d = MosfetDrive::with_shared(Box::leak(Box::new(Shared::new())));
            rt.mosfet_flags = mosfet::DISCHARGE_FET;
            tick_with_ratio(&mut d, &mut rt, &cfg, 0);
            tick_with_ratio(&mut d, &mut rt, &cfg, 0);
            // Steps 2..29 at 50 %: precharging; step 30 is the timeout.
            for _ in 2..30 {
                tick_with_ratio(&mut d, &mut rt, &cfg, 500);
            }
            assert!(d.pins.precharge);
            tick_with_ratio(&mut d, &mut rt, &cfg, ratio);
            assert_eq!(d.pins.discharge, closes, "ratio {ratio}");
            assert!(!d.pins.precharge && !d.pins.precharging);
            assert_eq!(rt.current_flags & current::SHORT_CIRCUIT != 0, !closes);
        }
    }

    #[test]
    fn discharge_off_resets_and_charge_follows_flags() {
        let (mut rt, mut cfg) = structs();
        cfg_defaults(&mut cfg);
        let mut d = MosfetDrive::with_shared(Box::leak(Box::new(Shared::new())));
        rt.mosfet_flags = mosfet::DISCHARGE_FET;
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        rt.mosfet_flags = mosfet::CHARGE_FET | 0x04 | 0x08;
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        assert_eq!(
            d.pins,
            Pins { charge: true, heater: true, current_limiter: true, ..Pins::default() }
        );
        assert_eq!({ rt.precharge_step_counter }, 0);
        // 0x6A bit3 holds PE13 low for that tick.
        rt.request_flags = request::LIMITER_OFF;
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        assert!(!d.pins.current_limiter);
    }

    #[test]
    fn force_off_for_300_s() {
        let (mut rt, cfg) = structs();
        let mut d = MosfetDrive::with_shared(Box::leak(Box::new(Shared::new())));
        rt.request_flags = request::DISCHARGE_FETS_OFF | 0x04 | 0x08;
        for _ in 0..3000 {
            rt.mosfet_flags = mosfet::DISCHARGE_FET | mosfet::CHARGE_FET | mosfet::LIMITER_FET;
            d.force_off_timers(&mut Regs { rt: &mut rt, cfg: &cfg });
            assert_eq!(rt.mosfet_flags, 0);
        }
        assert_eq!(rt.request_flags, request::DISCHARGE_FETS_OFF | request::CHARGE_FETS_OFF); // bit3 gone after the first tick
        d.force_off_timers(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!(rt.request_flags, 0);
    }

    fn control(d: &mut MosfetDrive, rt: &mut BmsRuntimeState, cfg: &BmsConfig) -> u8 {
        d.control(&mut Regs { rt, cfg });
        rt.mosfet_flags
    }

    #[test]
    fn control_fets_like_c() {
        let (mut rt, mut cfg) = structs();
        let mut d = MosfetDrive::with_shared(Box::leak(Box::new(Shared::new())));
        rt.pack_state = 0x10; // standby, nothing forced off: both FETs on
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x03);
        rt.mosfet_flags = mosfet::CHARGE_FORCED_OFF; // charge forced off
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x11);
        rt.pack_state = 0x01; // ...but while discharging the charge FET stays on
        rt.mosfet_flags = 0;
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x03);
        // Not in C: not when the charge side is forced off while
        // discharging (start-up window, an over-voltage protection).
        rt.mosfet_flags = mosfet::CHARGE_FORCED_OFF;
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x11);
        rt.pack_state = 0x10;
        rt.mosfet_flags = mosfet::DISCHARGE_FORCED_OFF; // discharge forced off
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x22);
        rt.pack_state = 0x02; // ...but on while charging
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x23);
        // Not in C: not while charging with a short circuit.
        rt.current_flags = current::SHORT_CIRCUIT;
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x22);
        rt.current_flags = current::SHORT_CIRCUIT_LOCK; // the lock is C's
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x23);
        rt.current_flags = 0;
        rt.pack_state = 0x20; // shutdown state, nothing forced: discharge off
        rt.mosfet_flags = 0x00;
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x02);
        // Heater requests.
        rt.pack_state = 0x10;
        rt.ambient_flags = ambient::HEATING;
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x0B);
        rt.ambient_flags = 0;
        // Not in C: no heating, and no heater test, while hot or with a
        // broken NTC; cooling still runs.
        for (t, a, f) in [
            (temperature::CHARGE_OVER_TEMPERATURE, 0, 0),
            (temperature::DISCHARGE_OVER_TEMPERATURE, 0, 0),
            (0, ambient::AMBIENT_OVER_TEMPERATURE, 0),
            (0, ambient::MOSFET_OVER_TEMPERATURE, 0),
            (0, 0, failure::NTC),
        ] {
            rt.temperature_flags = t;
            rt.failure_flags = f;
            for (heat, req) in [(ambient::HEATING, 0), (0, request::HEATER_ON)] {
                rt.ambient_flags = a | heat;
                rt.request_flags = req;
                assert_eq!(control(&mut d, &mut rt, &cfg) & mosfet::HEATER_FET, 0, "{t:#x} {a:#x} {f:#x}");
            }
            rt.ambient_flags = a;
            rt.request_flags = 0;
            rt.cooling_flags = cooling::ON;
            assert_eq!(control(&mut d, &mut rt, &cfg) & mosfet::HEATER_FET, mosfet::HEATER_FET, "cooling");
            rt.cooling_flags = 0;
        }
        rt.temperature_flags = 0;
        rt.ambient_flags = 0;
        rt.failure_flags = 0;
        rt.request_flags = request::HEATER_ON; // the test without a reason to block
        assert_eq!(control(&mut d, &mut rt, &cfg) & mosfet::HEATER_FET, mosfet::HEATER_FET);
        rt.request_flags = 0;
        // cfg+0xDA bit6: charge through the limiter, unless 0x6A bit3.
        cfg.function_switches = switches::function::ACTIVE_LIMITER;
        rt.mosfet_flags = mosfet::DISCHARGE_FET | mosfet::CHARGE_FET;
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x05);
        rt.request_flags = request::LIMITER_OFF;
        assert_eq!(control(&mut d, &mut rt, &cfg), 0x03);
    }

    #[test]
    fn timed_limiter_after_a_request() {
        let (mut rt, mut cfg) = structs();
        let mut d = MosfetDrive::with_shared(Box::leak(Box::new(Shared::new())));
        cfg.function_switches = switches::function::PASSIVE_LIMITER;
        cfg.limiter_on_ticks = 3;
        rt.pack_state = 0x10;
        assert_eq!(control(&mut d, &mut rt, &cfg) & 0x06, 0x02);
        d.limiter_request = true;
        // Request tick, then 2 ticks of the loaded 3 left after the countdown.
        for _ in 0..3 {
            assert_eq!(control(&mut d, &mut rt, &cfg) & 0x06, 0x04);
        }
        assert_eq!(control(&mut d, &mut rt, &cfg) & 0x06, 0x02);
    }

    #[test]
    fn ratio_like_c() {
        assert_eq!(output_ratio_permille(false, 53000, 100), 1000);
        assert_eq!(output_ratio_permille(true, 53000, 53000), 0);
        assert_eq!(output_ratio_permille(true, 53000, 5300), 900);
        assert_eq!(output_ratio_permille(true, 53000, 60000), 1000);
        assert_eq!(across_fet_mv(4095), 67801);
    }

    #[test]
    fn debounce_counts_like_c() {
        assert_eq!(debounce_count(0), 0);
        assert_eq!(debounce_count(106), 0); // the development pack: act on the first edge
        assert_eq!(debounce_count(110), 1);
        assert_eq!(debounce_count(1000), 99); // the development pack's cfg+0x56
    }

    #[test]
    fn short_inside_the_window_and_retry_outside() {
        let (mut rt, mut cfg) = structs();
        cfg_defaults(&mut cfg);
        cfg.short_circuit_precharge_rate = 1000;
        let sh: &'static Shared = Box::leak(Box::new(Shared::new()));
        let mut d = MosfetDrive::with_shared(sh);
        rt.mosfet_flags = mosfet::DISCHARGE_FET;
        // Precharge to closed.
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        tick_with_ratio(&mut d, &mut rt, &cfg, 900);
        assert!(d.recently_closed() && d.pins.discharge);
        d.take_short_event(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!(sh.debounce_now(), 99, "window debounce from cfg+0x56");
        // Interrupt inside the window: short circuit.
        assert!(sh.on_short_irq());
        assert!(sh.event_pending() && !d.recently_closed());
        d.take_short_event(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!(({ rt.precharge_step_counter }, rt.current_flags & current::SHORT_CIRCUIT, rt.mosfet_flags & mosfet::DISCHARGE_FET), (0, 0x40, 0));
        assert!(!d.pins.discharge && !d.pins.precharge);
        assert!(!sh.event_pending());

        // Outside the window: back to precharge (step 0 on the next tick).
        let (mut rt, cfg) = (structs().0, cfg);
        let sh: &'static Shared = Box::leak(Box::new(Shared::new()));
        let mut d = MosfetDrive::with_shared(sh);
        rt.mosfet_flags = mosfet::DISCHARGE_FET;
        rt.precharge_step_counter = 31; // closed long ago
        assert!(!sh.on_short_irq());
        d.take_short_event(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!({ rt.precharge_step_counter }, 0);
        assert_eq!(rt.current_flags & current::SHORT_CIRCUIT, 0);
        tick_with_ratio(&mut d, &mut rt, &cfg, 0);
        assert!(d.pins.precharge && !d.pins.discharge, "precharge again");
    }

    #[test]
    fn glitch_clears_the_window() {
        let sh = Shared::new();
        sh.closed.store(true, Ordering::Relaxed);
        sh.on_glitch();
        assert!(!sh.closed.load(Ordering::Relaxed));
        assert!(!sh.event_pending());
    }
}
