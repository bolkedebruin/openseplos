//! Total-discharge counter, runtime+0x08 (BMS-Studio "total discharge
//! capacity", 10 Ah units), from which the cycles (rt+0x0E, equivalent full
//! cycles; C 0x0800D448 counts 1.25 x those) and the cycle model's SOH
//! follow (`soc::soh`, run by the SOC task).
//!
//! As C **V1.5D**, the firmware on the development pack (coulomb tick 0x0800F290,
//! counter 0x0800F48E..0x0800F4CA, aging 0x0800D7BC; V1.43l 0x0800F0F6, the
//! same code): every 100 ms tick adds the discharge charge of the tick to an
//! accumulator (10 mA x 100 ms units); above 36,000,000 (0x02255100 = 10 Ah)
//! the counter goes up by one (to 0xFFFF at most) and 36,000,000 is taken
//! off. The tick is the filtered current rt+0x8B while current flows
//! (rt+0x8D bits 0-1), times a rate and a temperature factor whose V1.5D
//! tables are all 1.0 (0x0801FB06: 10000; 0x0801FB16: 1000), so the current
//! itself. At rest V1.5D counts a fixed -5 (50 mA standby drain,
//! 0x0800F45A; V1.43l: -3). The accumulator is RAM only, as C's: a reset
//! loses up to 10 Ah of count.
//!
//! Before this, Rust only loaded the counter at boot: cycles and SOH froze
//! while it ran, and C would have resumed from the old value.

use crate::config::status_bits::current_flow;
use crate::alarms::Regs;
use core::sync::atomic::{AtomicU8, Ordering};

/// A clear requested over Modbus, for the BMS task (the counter's only
/// writer) to carry out at its next tick: 0, [`CLEAR_COUNTER`] or
/// [`CLEAR_RUNNING_DATA`].
pub static CLEAR_REQ: AtomicU8 = AtomicU8::new(0);
/// 0x151B "Parameter Reset" (C 0x08014614: the default capacity record,
/// cycles 0): the counter (rt+0x08).
pub const CLEAR_COUNTER: u8 = 1;
/// 0x1516 "Running Data Clear" (C 0x080127DC): the counter, its
/// accumulator (C coulomb state +0x1C) and the under-voltage override
/// counter rt+0x8E.
pub const CLEAR_RUNNING_DATA: u8 = 2;

/// 0x02255100: 10 Ah in 10 mA x 100 ms.
pub const STEP: u32 = 36_000_000;
/// V1.5D 0x0800F45A `mvn r0, #4`: the tick at rest (10 mA units).
pub const REST_TICK: i32 = -5;

#[derive(Default)]
pub struct DischargeCounter {
    /// C coulomb state +0x1C.
    acc: u32,
}

impl DischargeCounter {
    pub const fn new() -> Self {
        Self { acc: 0 }
    }

    /// Carries out a requested clear ([`CLEAR_REQ`]). Returns true if there
    /// was one: the caller then has the RTC block saved.
    pub fn take_clear(&mut self, r: &mut Regs) -> bool {
        let what = CLEAR_REQ.swap(0, Ordering::AcqRel);
        if what == 0 {
            return false;
        }
        r.rt.total_discharge_10ah = 0;
        if what == CLEAR_RUNNING_DATA {
            self.acc = 0;
            r.rt.forced_output_count = 0;
        }
        true
    }

    /// One 100 ms tick. Returns true when the counter went up.
    pub fn tick(&mut self, r: &mut Regs) -> bool {
        let tick = if r.rt.current_flow & current_flow::ANY != 0 { r.rt.filtered_current_10ma as i32 } else { REST_TICK };
        if tick < 0 {
            self.acc = self.acc.wrapping_sub(tick as u32); // C: acc - tick
        }
        if self.acc <= STEP {
            return false;
        }
        let mut up = false;
        let count = r.rt.total_discharge_10ah;
        if count < 0xFFFF {
            // (C also recomputes cycles/SOH here, 0x0800D7BC; in Rust the
            // SOC task does that from rt+0x08 every 200 ms.)
            r.rt.total_discharge_10ah = count + 1;
            up = true;
        }
        self.acc = self.acc.wrapping_sub(STEP);
        up
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::alarms::test_util::structs;
    use crate::config::status_bits::SetBits;

    #[test]
    fn counts_10_ah_of_discharge() {
        let (mut rt, mut cfg) = structs();
        cfg.rated_capacity_ah100 = 29000; // 290 Ah
        rt.total_discharge_10ah = 5213; // the development pack
        let mut c = DischargeCounter::new();
        let mut r = Regs { rt: &mut rt, cfg: &cfg };
        // -100 A (rt+0x8B = -10000 x 10 mA), discharging: 10 Ah in 360 s.
        r.rt.filtered_current_10ma = -10000;
        r.rt.current_flow.set_bits(0x01, true);
        let mut ups = 0;
        for _ in 0..3600 {
            ups += c.tick(&mut r) as u32;
        }
        assert_eq!(ups, 0); // 36,000,000 exactly is not > STEP
        c.tick(&mut r);
        assert_eq!({ r.rt.total_discharge_10ah }, 5214);
        // Charging adds nothing; rest adds the 50 mA standby drain.
        let before = c.acc;
        r.rt.filtered_current_10ma = 10000;
        r.rt.current_flow.set_bits(0x01, false);
        r.rt.current_flow.set_bits(0x02, true);
        c.tick(&mut r);
        assert_eq!(c.acc, before);
        r.rt.current_flow.set_bits(0x02, false);
        c.tick(&mut r);
        assert_eq!(c.acc, before + 5);
    }

    #[test]
    fn clears_on_request() {
        let _l = crate::shared::test_statics(); // CLEAR_REQ, which a BMS pass takes
        let (mut rt, cfg) = structs();
        let mut c = DischargeCounter { acc: 1234 };
        let mut r = Regs { rt: &mut rt, cfg: &cfg };
        r.rt.total_discharge_10ah = 5213;
        r.rt.forced_output_count = 3;
        assert!(!c.take_clear(&mut r), "nothing requested");
        CLEAR_REQ.store(CLEAR_COUNTER, Ordering::Release);
        assert!(c.take_clear(&mut r));
        assert_eq!((r.rt.total_discharge_10ah, c.acc, r.rt.forced_output_count), (0, 1234, 3), "Parameter Reset: the counter only");
        r.rt.total_discharge_10ah = 5213;
        CLEAR_REQ.store(CLEAR_RUNNING_DATA, Ordering::Release);
        assert!(c.take_clear(&mut r));
        assert_eq!((r.rt.total_discharge_10ah, c.acc, r.rt.forced_output_count), (0, 0, 0), "Running Data Clear");
    }

    #[test]
    fn saturates() {
        let (mut rt, cfg) = structs();
        rt.total_discharge_10ah = 0xFFFF;
        let mut c = DischargeCounter { acc: STEP };
        let mut r = Regs { rt: &mut rt, cfg: &cfg };
        assert!(!c.tick(&mut r)); // rest tick pushes it over: no count, acc reduced
        assert_eq!({ r.rt.total_discharge_10ah }, 0xFFFF);
        assert_eq!(c.acc, 5);
    }
}
