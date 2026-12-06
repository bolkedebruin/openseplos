//! Aerosol fire-suppression input.
//!
//! A battery cabinet can have an aerosol fire extinguisher whose contact
//! tells the BMS it went off; the BMS then raises "Aerosol alarm" and opens
//! the MOSFETs. BMS-Studio: switches "Aerosol detection function" (0x1445,
//! config+0xDC bit5) and "Aerosol normally disconnected mode" (0x1446,
//! config+0xDC bit6), status "Aerosol alarm" (coil 0x128F = runtime+0x69 bit7,
//! a protection).
//!
//! C V1.43l: tail of 0x0800D0E0 (0x0800D2B8..0x0800D434), run every
//! protection tick (100 ms, main loop 0x08019EE8). The contact level comes
//! from one of two places, chosen by config+0xDC bit1 ("LCD display"):
//!
//! - **pin** (bit1 clear): GPIOA IDR bit3, debounced over 50 ticks (5 s).
//! - **bus** (bit1 set): a level written over the bus, Modbus 0x151C
//!   (0x55AA = level 0, 0xAA55 = level 1), into runtime+0xDD bit6 with bit7
//!   as "updated". A level counts only while it keeps being refreshed: it
//!   expires 20 ticks (2 s) after the last update. Debounced over 100 ticks.
//!
//! Active level: the contact level itself in "normally disconnected" mode
//! (bit6 set), its inverse otherwise. Unlike a latch, the alarm clears as
//! soon as the input is inactive again (or the function is disabled).
//!
//! The alarm acts through the normal MOSFET logic: any runtime+0x69 bit
//! except bit3 blocks discharge, any except bit2 blocks charge
//! (`protection::faults::evaluate_fault_flags`, C 0xF7/0xFB masks).
//!
//! PA3 is also the USART2 RX pin (RS485 #2); C reads its input register here
//! without changing the pin mode. See TODO.md.

use crate::config::switches::system;
use crate::config::status_bits::{failure, misc};

const PIN_DEBOUNCE: u8 = 50;
const BUS_DEBOUNCE: u8 = 100;
const BUS_TIMEOUT: u8 = 20;

/// State kept between ticks (C: 0x20000004 + 0x0D/0x0E/0x0F).
#[derive(Default)]
pub struct AerosolInput {
    /// Ticks the input has been active (C +0x0E, shared by both sources).
    count: u8,
    /// Ticks since the last bus update (C +0x0D).
    bus_age: u8,
    /// A bus level was received recently (C +0x0F).
    bus_valid: bool,
}

impl AerosolInput {
    pub const fn new() -> Self {
        Self { count: 0, bus_age: 0, bus_valid: false }
    }

    /// One protection tick (100 ms).
    ///
    /// `cfg_dc`: config+0xDC. `pin_high`: GPIOA IDR bit3. `bus_flags`:
    /// runtime+0xDD (the "updated" bit is consumed). `alarms`: runtime+0x69,
    /// whose bit7 is set or cleared.
    pub fn tick(&mut self, cfg_dc: u8, pin_high: bool, bus_flags: &mut u8, alarms: &mut u8) {
        let (level, debounce) = if cfg_dc & system::LCD != 0 {
            if *bus_flags & misc::BUS_UPDATED != 0 {
                *bus_flags &= !misc::BUS_UPDATED;
                self.bus_valid = true;
                self.bus_age = 0;
            } else if self.bus_age >= BUS_TIMEOUT {
                self.bus_age = 0;
                self.bus_valid = false;
            } else {
                self.bus_age += 1;
            }
            if !self.bus_valid {
                return self.inactive(alarms);
            }
            (*bus_flags & misc::BUS_LEVEL != 0, BUS_DEBOUNCE)
        } else {
            (pin_high, PIN_DEBOUNCE)
        };
        if cfg_dc & system::AEROSOL == 0 {
            return self.inactive(alarms);
        }
        let active = if cfg_dc & system::AEROSOL_ACTIVE_HIGH != 0 { level } else { !level };
        if !active {
            return self.inactive(alarms);
        }
        if self.count >= debounce {
            *alarms |= failure::AEROSOL;
        } else {
            self.count += 1;
        }
    }

    fn inactive(&mut self, alarms: &mut u8) {
        self.count = 0;
        *alarms &= !failure::AEROSOL;
    }
}

/// Read the contact pin (PA3) without touching its mode.
#[cfg(feature = "hal")]
pub fn read_pin() -> bool {
    crate::platform::pins::AEROSOL_CONTACT.is_high()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(a: &mut AerosolInput, ticks: u32, cfg: u8, pin: bool, bus: &mut u8, alarms: &mut u8) {
        for _ in 0..ticks {
            a.tick(cfg, pin, bus, alarms);
        }
    }

    #[test]
    fn disabled_does_nothing() {
        let (mut a, mut bus, mut alarms) = (AerosolInput::new(), 0, failure::AEROSOL | 0x02);
        run(&mut a, 200, 0, false, &mut bus, &mut alarms);
        assert_eq!(alarms, 0x02); // only our bit cleared
    }

    #[test]
    fn pin_normally_closed_alarms_after_5_s_low_and_clears_at_once() {
        let cfg = system::AEROSOL; // active level low
        let (mut a, mut bus, mut alarms) = (AerosolInput::new(), 0, 0);
        run(&mut a, 100, cfg, true, &mut bus, &mut alarms); // contact closed: fine
        assert_eq!(alarms, 0);
        run(&mut a, 50, cfg, false, &mut bus, &mut alarms); // 50 ticks: counting
        assert_eq!(alarms, 0);
        run(&mut a, 1, cfg, false, &mut bus, &mut alarms); // 51st: alarm
        assert_eq!(alarms, failure::AEROSOL);
        run(&mut a, 1, cfg, true, &mut bus, &mut alarms); // back: cleared
        assert_eq!(alarms, 0);
    }

    #[test]
    fn pin_normally_disconnected_mode_alarms_on_high() {
        let cfg = system::AEROSOL | system::AEROSOL_ACTIVE_HIGH;
        let (mut a, mut bus, mut alarms) = (AerosolInput::new(), 0, 0);
        run(&mut a, 100, cfg, false, &mut bus, &mut alarms);
        assert_eq!(alarms, 0);
        run(&mut a, 51, cfg, true, &mut bus, &mut alarms);
        assert_eq!(alarms, failure::AEROSOL);
    }

    #[test]
    fn short_glitch_is_ignored() {
        let cfg = system::AEROSOL | system::AEROSOL_ACTIVE_HIGH;
        let (mut a, mut bus, mut alarms) = (AerosolInput::new(), 0, 0);
        run(&mut a, 30, cfg, true, &mut bus, &mut alarms);
        run(&mut a, 1, cfg, false, &mut bus, &mut alarms);
        run(&mut a, 30, cfg, true, &mut bus, &mut alarms);
        assert_eq!(alarms, 0);
    }

    #[test]
    fn bus_level_must_keep_being_refreshed() {
        let cfg = system::AEROSOL | system::AEROSOL_ACTIVE_HIGH | system::LCD;
        let (mut a, mut alarms) = (AerosolInput::new(), 0);
        let mut bus = misc::BUS_UPDATED | misc::BUS_LEVEL; // 0x151C = 0xAA55
        // Refreshed every 10 ticks: alarm after 100 ticks of debounce.
        for _ in 0..12 {
            run(&mut a, 10, cfg, false, &mut bus, &mut alarms);
            bus |= misc::BUS_UPDATED;
        }
        assert_eq!(alarms, failure::AEROSOL);
        assert_eq!(bus & misc::BUS_UPDATED, misc::BUS_UPDATED); // set again by us above
        // No refresh: the level expires after 20 ticks and the alarm clears.
        bus &= !misc::BUS_UPDATED;
        run(&mut a, 22, cfg, false, &mut bus, &mut alarms);
        assert_eq!(alarms, 0);
    }

    #[test]
    fn bus_source_ignores_the_pin() {
        let cfg = system::AEROSOL | system::AEROSOL_ACTIVE_HIGH | system::LCD;
        let (mut a, mut bus, mut alarms) = (AerosolInput::new(), 0, 0);
        run(&mut a, 200, cfg, true, &mut bus, &mut alarms); // pin active, no bus
        assert_eq!(alarms, 0);
    }
}
