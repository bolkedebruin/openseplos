//! Alarm outputs, as C V1.43l 0x080153A8 (main loop, once a second, right
//! after the limit function 0x08014AC8; called once a second here too):
//!
//! - **Alarm output** (PD11) high while any failure bit (rt+0x69) is set.
//! - **Buzzer** (PC5): one 2 s beep (high for two ticks) when the cell
//!   difference alarm (rt+0x66 bit4) comes on, again every 88200 ticks
//!   (24.5 h) while it stays on, and on request (rt+0xDE bit3, set by
//!   Modbus 0x151D = 0xAA55, C 0x08012982, `comms::modbus`).
//! - **Fault output** (PC4) high while a FET is forced off (rt+0x67 bit4
//!   charge, bit5 discharge).

use crate::alarms::Regs;
use crate::config::status_bits::{mosfet, shutdown, soc_balance, SetBits};

/// The cell-difference beep repeats after this many ticks (1 s each, 24.5 h;
/// C 0x15888).
const REPEAT_TICKS: u32 = 88_200;

/// Pin levels for the caller (`platform::pins`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pins {
    /// The alarm output (PD11).
    pub alarm: bool,
    /// The buzzer (PC5); None = leave it as it is.
    pub buzzer: Option<bool>,
    /// The fault output (PC4).
    pub fault: bool,
}

#[derive(Default)]
pub struct Outputs {
    /// C 0x20000554 +4: beep state (1 start, 2 on, 3 off).
    beep: u8,
    /// C 0x20000554 +5: last 0x66 bit4.
    last_diff: bool,
    /// C 0x20000554 +0x28: ticks with the alarm on.
    repeat: u32,
}

impl Outputs {
    pub const fn new() -> Self {
        Self { beep: 0, last_diff: false, repeat: 0 }
    }

    pub fn tick(&mut self, r: &mut Regs) -> Pins {
        let alarm = r.rt.failure_flags != 0;
        let diff = r.rt.soc_balance_flags & soc_balance::CELL_DIFFERENCE_HIGH != 0;
        if diff != self.last_diff {
            if !self.last_diff {
                self.beep = 1;
            }
            self.last_diff = diff;
        }
        if diff {
            if self.repeat < REPEAT_TICKS {
                self.repeat += 1;
            } else {
                self.repeat = 0;
                self.beep = 1;
            }
        } else {
            self.repeat = 0;
        }
        if r.rt.shutdown_flags & shutdown::BEEP != 0 {
            r.rt.shutdown_flags.set_bits(shutdown::BEEP, false);
            self.repeat = 0;
            self.beep = 1;
        }
        let buzzer = match self.beep {
            1 => {
                self.beep = 2;
                Some(true)
            }
            2 => {
                self.beep = 3;
                None
            }
            3 => Some(false),
            _ => None,
        };
        Pins { alarm, buzzer, fault: r.rt.mosfet_flags & (mosfet::CHARGE_FORCED_OFF | mosfet::DISCHARGE_FORCED_OFF) != 0 }
    }
}

/// Write the pins (BSRR / BRR, as C).
#[cfg(feature = "hal")]
pub fn apply(p: Pins) {
    use crate::platform::pins::{ALARM_OUTPUT, BUZZER, FAULT_OUTPUT};
    ALARM_OUTPUT.set(p.alarm);
    if let Some(on) = p.buzzer {
        BUZZER.set(on);
    }
    FAULT_OUTPUT.set(p.fault);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::status_bits::failure;
    use crate::alarms::test_util::structs;
    use crate::config::types::BmsRuntimeState;

    #[test]
    fn levels_and_beep() {
        let (mut rt, cfg) = structs();
        let mut o = Outputs::new();
        let mut tick = |rt: &mut BmsRuntimeState| o.tick(&mut Regs { rt, cfg: &cfg });
        let p = tick(&mut rt);
        assert_eq!(p, Pins { alarm: false, buzzer: None, fault: false });
        rt.failure_flags = failure::AFE;
        rt.mosfet_flags = mosfet::DISCHARGE_FORCED_OFF;
        rt.soc_balance_flags = soc_balance::CELL_DIFFERENCE_HIGH;
        let p = tick(&mut rt);
        assert_eq!(p, Pins { alarm: true, buzzer: Some(true), fault: true });
        assert_eq!(tick(&mut rt).buzzer, None);
        assert_eq!(tick(&mut rt).buzzer, Some(false));
        assert_eq!(tick(&mut rt).buzzer, Some(false));
        // Request bit: beeps again and is consumed.
        rt.shutdown_flags = shutdown::BEEP;
        assert_eq!(tick(&mut rt).buzzer, Some(true));
        assert_eq!(rt.shutdown_flags, 0);
    }

    #[test]
    fn repeats_while_the_alarm_stays() {
        let (mut rt, cfg) = structs();
        let mut o = Outputs::new();
        rt.soc_balance_flags = soc_balance::CELL_DIFFERENCE_HIGH;
        let mut beeps = 0;
        for _ in 0..(2 * REPEAT_TICKS + 3) {
            if o.tick(&mut Regs { rt: &mut rt, cfg: &cfg }).buzzer == Some(true) {
                beeps += 1;
            }
        }
        assert_eq!(beeps, 3);
    }
}
