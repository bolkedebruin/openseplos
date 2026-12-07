//! Cycles and SOH from the total-discharge counter, as C V1.43l 0x0800D448
//! (V1.5D 0x0800D7BC), run by the SOC task every 200 ms.
//!
//! - `cycles = total discharge * 5/4 / (rated capacity / 10 Ah)`, at most
//!   65000 (rt+0x0E, BMS-Studio 0x1007 "Cycle times"). The total discharge
//!   is rt+0x08 in 10 Ah (`soc::discharge_counter`), the rated capacity
//!   cfg+0xB0 in Ah x 100; so 1.25 x discharged Ah / rated Ah.
//! - `SOH = 100 % - 0.1 % per 10 cycles` (rounded), at least 0 (rt+0x0C,
//!   0x1006).
//!
//! OpenSeplos reports the cycles as C (BMS-Studio "Cycle times", the
//! display; parity). The 1.25 most likely counts a cycle per 80 % of the
//! rated capacity discharged, the depth many cycle-life ratings use. The
//! SOH it reports is not this one: `soc::soh` (the measured capacity, or a
//! cycle model on equivalent full cycles; IMPROVEMENTS.md 11). C's SOH is
//! kept here for reference and the replays.

/// Cycles and SOH, as C writes them to rt+0x0E and rt+0x0C.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CyclesAndSoh {
    pub cycles: u16,
    /// 0.1 %.
    pub soh_permille: u16,
}

/// C 0x0800D448. `total_discharge_10ah`: rt+0x08; `rated_capacity_ah100`:
/// cfg+0xB0. A rated capacity under 10 Ah gives 0 cycles and 100 %.
pub fn cycles_and_soh(total_discharge_10ah: u16, rated_capacity_ah100: u16) -> CyclesAndSoh {
    let rated_10ah = rated_capacity_ah100 as u32 / 1000;
    if rated_10ah == 0 {
        return CyclesAndSoh { cycles: 0, soh_permille: 1000 };
    }
    let cycles = (((total_discharge_10ah as u32 * 5) >> 2) / rated_10ah).min(65_000);
    let loss = (cycles * 1000 + 5000) / 10_000;
    CyclesAndSoh { cycles: cycles as u16, soh_permille: 1000u32.saturating_sub(loss) as u16 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn like_c() {
        // C V1.43l in the emulator: counter 42 (420 Ah), rated 200 Ah.
        assert_eq!(cycles_and_soh(42, 20000), CyclesAndSoh { cycles: 2, soh_permille: 1000 });
        // The development pack: 52130 Ah discharged, 290 Ah rated.
        assert_eq!(cycles_and_soh(5213, 29000), CyclesAndSoh { cycles: 224, soh_permille: 978 });
        // 0.1 % per 10 cycles, rounded: 5 cycles round up.
        assert_eq!(cycles_and_soh(80, 20000).soh_permille, 999); // 5 cycles
        assert_eq!(cycles_and_soh(64, 20000).soh_permille, 1000); // 4 cycles
    }

    #[test]
    fn limits() {
        assert_eq!(cycles_and_soh(500, 999), CyclesAndSoh { cycles: 0, soh_permille: 1000 });
        assert_eq!(cycles_and_soh(60_000, 1000), CyclesAndSoh { cycles: 65_000, soh_permille: 0 });
    }
}

