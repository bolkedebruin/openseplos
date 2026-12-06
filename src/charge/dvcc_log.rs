//! What DVCC did (not in C): its phase changes, for the firmware log and
//! for Modbus 0xA004 / 0xA005 (`comms::modbus::openseplos`). The CAN task,
//! which owns DVCC, steps a [`Watch`] after each update and logs its
//! events; a charge gives a handful of lines, so they do not push the ones
//! that explain a crash out of the 4 KB log.

use super::dvcc::{DvccConfig, DvccInputs, DvccState, FloatReason};
use core::sync::atomic::{AtomicU16, Ordering};

/// Bulk (charging up to CVL), absorption (at CVL, or regulated), float.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Phase {
    Bulk,
    Absorption,
    Float,
}

impl Phase {
    pub fn of(st: &DvccState) -> Phase {
        if st.in_float {
            Phase::Float
        } else if st.absorb_secs > 0 {
            Phase::Absorption
        } else {
            Phase::Bulk
        }
    }

    /// Modbus 0xA004.
    pub fn code(self) -> u16 {
        self as u16
    }
}

/// Published by the CAN task for 0xA004 / 0xA005: the phase ([`Phase::code`])
/// and the reason of the last float ([`FloatReason::code`]); 0xFFFF while
/// DVCC does not run.
pub static PHASE: AtomicU16 = AtomicU16::new(0xFFFF);
pub static FLOAT_REASON: AtomicU16 = AtomicU16::new(0xFFFF);

pub fn publish(st: &DvccState) {
    PHASE.store(Phase::of(st).code(), Ordering::Relaxed);
    FLOAT_REASON.store(st.float_reason.code(), Ordering::Relaxed);
}

/// One thing to log.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Event {
    /// Bulk -> absorption.
    Absorption { cell_max_mv: u16, soc_permille: u16 },
    /// The top-cell regulation first held CVL down in this charge.
    Regulating { cvl_dv: u16, cell_max_mv: u16 },
    /// The charge ended: why, how long it absorbed, the cell spread, the
    /// lowest CVL sent in it, and whether it counts as a full charge
    /// (resets the interval).
    Float { reason: FloatReason, absorbed_secs: u16, spread_mv: u16, lowest_cvl_dv: u16, full: bool },
    /// Float -> absorption again.
    Rebulk { soc_permille: u16 },
    /// A full charge became due (interval, request, or the manual trigger).
    Due,
    /// The full-charge request started or ended.
    Request { on: bool, manual: bool },
}

/// The state between steps.
pub struct Watch {
    prev: Option<Snap>,
    regulated: bool,
    lowest_cvl_dv: u16,
}

#[derive(Clone, Copy)]
struct Snap {
    phase: Phase,
    absorb_secs: u16,
    due: bool,
    request: bool,
    secs_since_full: u32,
}

impl Watch {
    pub const fn new() -> Self {
        Self { prev: None, regulated: false, lowest_cvl_dv: u16::MAX }
    }

    /// After a DVCC update: what changed (at most 4 events).
    pub fn step(&mut self, st: &DvccState, config: &DvccConfig, inputs: &DvccInputs) -> [Option<Event>; 4] {
        let now = Snap {
            phase: Phase::of(st),
            absorb_secs: st.absorb_secs,
            due: st.full_charge_due,
            request: st.full_charge_request(config),
            secs_since_full: st.secs_since_full,
        };
        let mut ev = [None; 4];
        let Some(prev) = self.prev.replace(now) else {
            return ev;
        };
        if now.phase != Phase::Float {
            self.lowest_cvl_dv = self.lowest_cvl_dv.min(st.cvl);
        }
        let mut n = 0;
        let mut push = |e| {
            if n < ev.len() {
                ev[n] = Some(e);
                n += 1;
            }
        };
        match (prev.phase, now.phase) {
            (Phase::Bulk, Phase::Absorption) => push(Event::Absorption {
                cell_max_mv: inputs.max_cell_voltage_mv,
                soc_permille: inputs.soc_permille,
            }),
            (Phase::Bulk | Phase::Absorption, Phase::Float) => {
                push(Event::Float {
                    reason: st.float_reason,
                    absorbed_secs: prev.absorb_secs,
                    spread_mv: inputs.max_cell_voltage_mv.saturating_sub(inputs.min_cell_voltage_mv),
                    lowest_cvl_dv: self.lowest_cvl_dv,
                    full: now.secs_since_full < prev.secs_since_full,
                });
                self.regulated = false;
                self.lowest_cvl_dv = u16::MAX;
            }
            (Phase::Absorption, Phase::Bulk) => {
                // The charge ended without float (`CHARGE_END_DISCHARGE_SECS`):
                // the next one logs its regulation and lowest CVL afresh.
                self.regulated = false;
                self.lowest_cvl_dv = u16::MAX;
            }
            (Phase::Float, Phase::Bulk | Phase::Absorption) => {
                push(Event::Rebulk { soc_permille: inputs.soc_permille });
                self.lowest_cvl_dv = st.cvl;
            }
            _ => {}
        }
        if st.regulating && !st.in_float && !self.regulated {
            self.regulated = true;
            push(Event::Regulating { cvl_dv: st.cvl, cell_max_mv: inputs.max_cell_voltage_mv });
        }
        if now.due && !prev.due {
            push(Event::Due);
        }
        if now.request != prev.request {
            push(Event::Request { on: now.request, manual: st.manual_request });
        }
        ev
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn inputs(max: u16, min: u16, soc: u16) -> DvccInputs {
        DvccInputs {
            max_cell_voltage_mv: max,
            min_cell_voltage_mv: min,
            min_temp_deci_c: 200,
            max_temp_deci_c: 200,
            soc_permille: soc,
            gx_comm_loss: false,
            pack_voltage_10mv: 0,
            current_da: 0,
            ccl_curve_da: u16::MAX,
            ccl_sop_da: u16::MAX,
            ccl_cold_da: u16::MAX,
            ovp_taper_mv: 0,
        }
    }

    fn events(w: &mut Watch, st: &DvccState, c: &DvccConfig, i: &DvccInputs) -> std::vec::Vec<Event> {
        w.step(st, c, i).into_iter().flatten().collect()
    }

    #[test]
    fn a_charge_in_events() {
        let _l = crate::shared::test_statics(); // PHASE, FLOAT_REASON
        let c = DvccConfig::default_lifepo4_16s();
        let mut st = DvccState::new();
        st.init(&c);
        let mut w = Watch::new();
        let i = inputs(3400, 3380, 700);
        assert_eq!(events(&mut w, &st, &c, &i), []); // the first step only records
        st.full_charge_due = true;
        st.manual_request = true;
        assert_eq!(events(&mut w, &st, &c, &i), [Event::Due, Event::Request { on: true, manual: true }]);
        st.absorb_secs = 1;
        st.cvl = 560;
        assert_eq!(events(&mut w, &st, &c, &i), [Event::Absorption { cell_max_mv: 3400, soc_permille: 700 }]);
        st.regulating = true;
        st.cvl = 553;
        assert_eq!(events(&mut w, &st, &c, &i), [Event::Regulating { cvl_dv: 553, cell_max_mv: 3400 }]);
        // Once per charge, however often it lets go and starts again.
        st.regulating = false;
        assert_eq!(events(&mut w, &st, &c, &i), []);
        st.regulating = true;
        st.cvl = 549;
        st.absorb_secs = 3600;
        st.secs_since_full = 5000;
        assert_eq!(events(&mut w, &st, &c, &i), []);
        // The charge ends, as a full one.
        st.in_float = true;
        st.regulating = false;
        st.float_reason = FloatReason::Balanced;
        st.absorb_secs = 0;
        st.secs_since_full = 0;
        st.full_charge_due = false;
        st.manual_request = false;
        let e = events(&mut w, &st, &c, &inputs(3520, 3500, 990));
        assert_eq!(
            e,
            [
                Event::Float { reason: FloatReason::Balanced, absorbed_secs: 3600, spread_mv: 20, lowest_cvl_dv: 549, full: true },
                Event::Request { on: false, manual: false },
            ]
        );
        publish(&st);
        assert_eq!((PHASE.load(Ordering::Relaxed), FLOAT_REASON.load(Ordering::Relaxed)), (2, 1));
        // Re-bulk, then the next charge's regulation is logged again.
        st.in_float = false;
        assert_eq!(events(&mut w, &st, &c, &inputs(3350, 3330, 970)), [Event::Rebulk { soc_permille: 970 }]);
        st.regulating = true;
        assert_eq!(events(&mut w, &st, &c, &i).len(), 1);
    }
}
