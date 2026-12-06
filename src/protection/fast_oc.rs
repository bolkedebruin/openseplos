//! Secondary over-current, every 1 ms, as C V1.43l 0x0801189C (TIM2
//! interrupt 0x08014C08 -> 0x08014014, only after the first good AFE read,
//! flag 0x2000401B; [`crate::measure::afe::READY`] here).
//!
//! The current is rt+0x98 (10 mA) / 100, in A (C `x * 0x147B >> 19`,
//! rounded toward zero). It is updated every 100 ms by the current-sense
//! task, so the delays below count milliseconds over 100 ms samples, as C.
//!
//! - **Discharge** (cfg+0xD8 bit5, "Secondary discharge over current
//!   protection"): below cfg+0x3E (A, negative) for more than cfg+0x40 ms
//!   -> PA10 low, rt+0x67 bit0 cleared, rt+0x64 bit5 set. Disabled: 0x64
//!   bit5 cleared.
//! - **Charge** (cfg+0xD8 bit2): at or above cfg+0x32 (A) for more than
//!   cfg+0x34 ms -> PA11 and PE13 low, rt+0x67 bits 1-2 cleared, rt+0x64 bit2
//!   set. Disabled: 0x64 bit2 cleared.
//! - **Limiter switch** (during a charge over-current count, with cfg+0xDA
//!   bit7, rt+0x6A bit3 and rt+0x67 bit4 clear): from half of cfg+0x34 on,
//!   once: request bit1 (C 0x200000F2, [`LIMIT_REQUEST`]) set, PE13 high,
//!   PA11 low, rt+0x67 bit2 set / bit1 cleared. Otherwise bit1 is cleared.
//!
//! rt+0x98 is clamped to +-320 A (C 0x080119EC), so a threshold beyond
//! that never trips: the development pack's discharge setting (-350 A) leaves the
//! discharge part inert; its charge setting (300 A) is reachable.
//!
//! The protection bits then act through the 100 ms fault evaluation (0x64
//! & 0x0B70 forces discharge off, 0x64 & 0x0406 charge), which keeps the
//! FETs off until the C auto-release (`alarms::current`) clears them.

use crate::config::switches;
use crate::config::status_bits::{current, mosfet, request, SetBits};
use core::sync::atomic::{AtomicU8, Ordering};

use crate::alarms::Regs;

/// C 0x200000F2 bit1: current-limiter request from this routine. Bit0 is
/// the alarm's (`alarms::current::CurrentState::limit_flags`); 0x0800DC30
/// consumes both (`bms_task`).
pub static LIMIT_REQUEST: AtomicU8 = AtomicU8::new(0);
/// [`LIMIT_REQUEST`] bit1: set by this routine.
pub const LIMIT_FROM_FAST_OC: u8 = 0x02;

/// Pin actions for the caller, in C's order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Actions {
    /// PA10 low (discharge cut).
    pub discharge_off: bool,
    /// PA11 and PE13 low (charge cut).
    pub charge_off: bool,
    /// PE13 high, then PA11 low (charge through the limiter).
    pub to_limiter: bool,
}

pub struct FastOc {
    /// [`LIMIT_REQUEST`] in the firmware; a private one in tests.
    request: &'static AtomicU8,
    /// C 0x200000F2 +0x12: discharge over-current ms.
    dis_ms: u16,
    /// C 0x200000F2 +0x14: charge over-current ms.
    chg_ms: u16,
}

impl FastOc {
    pub const fn new() -> Self {
        Self::with_request(&LIMIT_REQUEST)
    }

    pub const fn with_request(request: &'static AtomicU8) -> Self {
        Self { request, dis_ms: 0, chg_ms: 0 }
    }

    /// One 1 ms tick.
    pub fn tick(&mut self, r: &mut Regs) -> Actions {
        let mut act = Actions::default();
        let amps = r.rt.current_cal_10ma as i32 / 100;
        let enabled = r.cfg.current_switches;

        // 0x080118C6: discharge.
        if enabled & switches::current::DISCHARGE_OVER_CURRENT_SECONDARY != 0 {
            if amps < r.cfg.secondary_discharge_oc_a as i32 {
                if r.cfg.secondary_discharge_oc_delay_ms > self.dis_ms {
                    self.dis_ms += 1;
                } else {
                    act.discharge_off = true;
                    self.dis_ms = 0;
                    r.rt.mosfet_flags.set_bits(mosfet::DISCHARGE_FET, false);
                    r.rt.current_flags |= current::DISCHARGE_OVER_CURRENT_SECONDARY;
                }
            } else {
                self.dis_ms = 0;
            }
        } else {
            r.rt.current_flags &= !current::DISCHARGE_OVER_CURRENT_SECONDARY;
        }

        // 0x08011912: charge.
        if enabled & switches::current::CHARGE_OVER_CURRENT_SECONDARY == 0 {
            r.rt.current_flags &= !current::CHARGE_OVER_CURRENT_SECONDARY;
            return act;
        }
        if amps < r.cfg.secondary_charge_oc_a as i32 {
            self.chg_ms = 0;
            return act;
        }
        let delay = r.cfg.secondary_charge_oc_delay_ms;
        if delay > self.chg_ms {
            self.chg_ms += 1;
        } else {
            act.charge_off = true;
            self.chg_ms = 0;
            r.rt.mosfet_flags.set_bits(mosfet::CHARGE_FET | mosfet::LIMITER_FET, false);
            r.rt.current_flags |= current::CHARGE_OVER_CURRENT_SECONDARY;
        }
        // 0x0801195C: limiter switch.
        let limiter_mode = r.cfg.function_switches & switches::function::PASSIVE_LIMITER != 0
            && r.rt.request_flags & request::LIMITER_OFF == 0
            && r.rt.mosfet_flags & mosfet::CHARGE_FORCED_OFF == 0;
        if !limiter_mode {
            self.request.fetch_and(!LIMIT_FROM_FAST_OC, Ordering::AcqRel);
            return act;
        }
        if self.chg_ms >= delay / 2 && self.request.load(Ordering::Acquire) & LIMIT_FROM_FAST_OC == 0 {
            self.request.fetch_or(LIMIT_FROM_FAST_OC, Ordering::AcqRel);
            act.to_limiter = true;
            let f = r.rt.mosfet_flags;
            r.rt.mosfet_flags = (f | mosfet::LIMITER_FET) & !mosfet::CHARGE_FET;
        }
        act
    }
}

/// Apply the pin actions (BSRR/BRR, as C).
#[cfg(feature = "hal")]
pub fn apply(a: Actions) {
    use crate::platform::pins::{CHARGE_FET, DISCHARGE_FET, LIMITER_FET};
    if a.discharge_off {
        DISCHARGE_FET.set_low();
    }
    if a.charge_off {
        CHARGE_FET.set_low();
        LIMITER_FET.set_low();
    }
    if a.to_limiter {
        LIMITER_FET.set_high();
        CHARGE_FET.set_low();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::alarms::test_util::structs;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    /// Charge 300 A / 300 ms (the development pack), discharge -300 A / 300 ms (the
    /// development pack has -350 A, beyond the +-320 A range of rt+0x98), both
    /// enabled (cfg+0xD8 bits 2 and 5).
    fn setup() -> (BmsRuntimeState, BmsConfig) {
        let (rt, mut cfg) = structs();
        cfg.current_switches = switches::current::CHARGE_OVER_CURRENT_SECONDARY | switches::current::DISCHARGE_OVER_CURRENT_SECONDARY;
        cfg.secondary_charge_oc_a = 300;
        cfg.secondary_charge_oc_delay_ms = 300;
        cfg.secondary_discharge_oc_a = -300;
        cfg.secondary_discharge_oc_delay_ms = 300;
        (rt, cfg)
    }

    fn set_current(rt: &mut BmsRuntimeState, amps: i32) {
        rt.current_cal_10ma = (amps * 100).clamp(-32000, 32000) as i16;
    }

    fn run(f: &mut FastOc, rt: &mut BmsRuntimeState, cfg: &BmsConfig, ms: u32) -> Actions {
        let mut any = Actions::default();
        for _ in 0..ms {
            let a = f.tick(&mut Regs { rt: &mut *rt, cfg });
            any.discharge_off |= a.discharge_off;
            any.charge_off |= a.charge_off;
            any.to_limiter |= a.to_limiter;
        }
        any
    }

    #[test]
    fn discharge_cut_after_the_delay() {
        let (mut rt, cfg) = setup();
        let mut f = FastOc::with_request(Box::leak(Box::new(AtomicU8::new(0))));
        rt.mosfet_flags = mosfet::DISCHARGE_FET | mosfet::CHARGE_FET | mosfet::STARTUP_COMPLETE;
        set_current(&mut rt, -310);
        assert_eq!(run(&mut f, &mut rt, &cfg, 300), Actions::default());
        let a = run(&mut f, &mut rt, &cfg, 1);
        assert!(a.discharge_off && !a.charge_off);
        assert_eq!((rt.mosfet_flags & mosfet::DISCHARGE_FET, rt.current_flags & current::DISCHARGE_OVER_CURRENT_SECONDARY), (0, 0x20));
        // A short dip below the threshold does nothing.
        let (mut rt, cfg) = setup();
        let mut f = FastOc::with_request(Box::leak(Box::new(AtomicU8::new(0))));
        set_current(&mut rt, -310);
        run(&mut f, &mut rt, &cfg, 200);
        set_current(&mut rt, -100);
        run(&mut f, &mut rt, &cfg, 1);
        set_current(&mut rt, -310);
        assert_eq!(run(&mut f, &mut rt, &cfg, 300), Actions::default());
    }

    #[test]
    fn beyond_the_clamp_never_trips() {
        let (mut rt, mut cfg) = setup();
        cfg.secondary_discharge_oc_a = -350; // the development pack
        let mut f = FastOc::with_request(Box::leak(Box::new(AtomicU8::new(0))));
        set_current(&mut rt, -500);
        assert_eq!(run(&mut f, &mut rt, &cfg, 2000), Actions::default());
    }

    #[test]
    fn charge_cut_after_the_delay_and_disabled_clears() {
        let (mut rt, mut cfg) = setup();
        let mut f = FastOc::with_request(Box::leak(Box::new(AtomicU8::new(0))));
        rt.mosfet_flags = 0x47;
        set_current(&mut rt, 300);
        assert_eq!(run(&mut f, &mut rt, &cfg, 300), Actions::default());
        let a = run(&mut f, &mut rt, &cfg, 1);
        assert!(a.charge_off);
        assert_eq!((rt.mosfet_flags & (mosfet::CHARGE_FET | mosfet::LIMITER_FET), rt.current_flags & current::CHARGE_OVER_CURRENT_SECONDARY), (0, 0x04));
        cfg.current_switches = 0;
        run(&mut f, &mut rt, &cfg, 1);
        assert_eq!(rt.current_flags & (current::CHARGE_OVER_CURRENT_SECONDARY | current::DISCHARGE_OVER_CURRENT_SECONDARY), 0);
    }

    #[test]
    fn limiter_switch_at_half_the_delay() {
        let (mut rt, mut cfg) = setup();
        cfg.function_switches = switches::function::PASSIVE_LIMITER;
        let req: &'static AtomicU8 = Box::leak(Box::new(AtomicU8::new(0)));
        let mut f = FastOc::with_request(req);
        rt.mosfet_flags = mosfet::DISCHARGE_FET | mosfet::CHARGE_FET | mosfet::STARTUP_COMPLETE;
        set_current(&mut rt, 320);
        assert!(!run(&mut f, &mut rt, &cfg, 149).to_limiter);
        let a = run(&mut f, &mut rt, &cfg, 1);
        assert!(a.to_limiter);
        assert_eq!(rt.mosfet_flags & (mosfet::CHARGE_FET | mosfet::LIMITER_FET), mosfet::LIMITER_FET);
        assert_eq!(req.load(Ordering::Relaxed) & 0x02, 0x02);
        // Only once while the request is pending.
        assert!(!run(&mut f, &mut rt, &cfg, 10).to_limiter);
    }
}
