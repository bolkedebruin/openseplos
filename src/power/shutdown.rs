//! Off state, standby timeout and power-off, as C V1.43l does them.
//!
//! C runs these at the end of the 100 ms protection batch, after the MOSFET
//! evaluation (0x08014900, which first calls `emergency_shutdown_check`
//! 0x0800EB9C, ported in `protection`):
//!
//! - **0x0800D798** ([`PowerState::off_checks`]):
//!   - A cell/pack UV protection (0x61 & 0x88) or any failure (0x69) for
//!     600 ticks (60 s) switches the pack off (state 0x20).
//!   - With cfg+0xDA bit3, standby (state 0x10) longer than rt+0x81 ticks
//!     ("Stand-by time", 48 h in the factory config, `config::apply`) also
//!     switches it off.
//!
//!     Deliberate difference (OpenSeplos, 2026-12-17, IMPROVEMENTS.md 54):
//!     the standby time does not count while an inverter is connected, that
//!     is while its CAN keepalive (0x305/0x307) arrives
//!     ([`INVERTER_PRESENT`], `InverterFeedback::gx_alive`: lost after 10
//!     minutes without one). The count starts again from zero once the
//!     inverter has gone. Seplos counts it whatever is connected: on the
//!     development pack, idle at minimum SOC in winter with the GX
//!     connected, it switched off after 48 h (2026-12-17 00:31) and needed
//!     the button.
//!   - 50 ticks (5 s) in state 0x20 set runtime+0xDE bit0 ("shut down").
//! - **0x08014900** ([`PowerState::shutdown_sequence`]), while 0xDE bit0 is
//!   set:
//!   - Once the activation input (PE11) has been released (high) for 20
//!     ticks, 0x08014238 decides:
//!     - with 0xDE bit2 (the external switch asked, `power::key`): power
//!       off if PE10 is high, else back to standby;
//!     - without: power off if PE8 is high (power button released) or PE11
//!       is high (activation released).
//!   - After 600 ticks (60 s) in the sequence: back to standby (state 0x10)
//!     and 0xDE bits 0-2 cleared.
//!
//!   So a pack started without the button (start-up ends in 0x20,
//!   `power_key`) turns itself off again when the activation is released,
//!   or switches on after about 65 s.
//!
//!   Deliberate difference (OpenSeplos, 2026-12-06): when the 60 s run out
//!   with 0xDE bit2 still set, cfg+0xDA bit2 and PE10 high (the external
//!   switch still off), the pack stays off (state 0x20, 0xDE bits 0 and 2
//!   kept) and the sequence starts again. C goes back to standby: with the
//!   switch off and the activation active (an inverter on the output
//!   terminals) it closes the FETs every ~62 s until the switch's next
//!   1.5 s request opens them (emulator, V1.43l and V1.5D: 0.7 s on at
//!   65.9 s). The switch back on still returns to standby here, at the
//!   timeout or once the activation is released (0x08014238).
//! - **Power off** (0x08014238): C saves the EEPROM, switches the FETs,
//!   PB11 and the LEDs off (0x08009D40), masks interrupts, pulls PE9 (power
//!   hold) low and resets. Here: [`PowerAction::PowerOff`], carried out by
//!   the persist task with [`outputs_off`].
//!
//! Not ported:
//! - the parallel-pack shutdown command (rt+0x71 == 1 with 0xDE bit1,
//!   0x0801492A..0x080149B6);
//! - the LED pattern at the start of the sequence (0x08010580);
//!
//! Dead in C as well, nothing to port: the Stop-mode sleep that 0x08014238
//! takes instead of the power-off when a cell or pack UV protection (rt+0x61
//! & 0x88) is on, cfg+0xDC bit3 ("auto forced output") is set and rt+0x8E <
//! cfg+0xBC. C's `apply_config_changes` clears that bit unconditionally
//! (0x08014530, V1.43l), at system init and after every switch write, as
//! `config::apply` does; in the emulator a FC0F 0x1400 write of coil 67, the
//! whole block or the one coil, reads back cleared in V1.43l and V1.5D
//! (2026-12-06). What it would have done: save the EEPROM and switch the
//! outputs off as for a power-off (0x080090DC, 0x08009D40), program the RTC
//! chip's countdown timer to cfg+0xBA (clamped to 255; CTR3 = 0xB0, most
//! likely minutes) through 0x08012AF4, stop SysTick and enter Stop mode
//! (0x0801ADF8), keeping the power hold; the RTC's interrupt wakes it into
//! 0x08009DC0, which runs the start-up again (clocks, SysTick, peripherals,
//! the AFE check 0x080086E4), so the pack measures and protects as after a
//! start; the next shutdown sleeps again until rt+0x8E (the forced-output
//! windows, `alarms::voltage`) reaches cfg+0xBC, then it powers off.

use crate::config::switches;
use crate::config::status_bits::{misc, shutdown, state, voltage, SetBits};
use crate::alarms::Regs;

/// What the caller must do after [`PowerState::shutdown_sequence`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerAction {
    None,
    /// Save the EEPROM, release the power hold (PE9 low) and reset.
    PowerOff,
}

/// The inputs the power-off sequence reads (port E levels).
#[derive(Clone, Copy, Debug, Default)]
pub struct Inputs {
    /// The power button is released (PE8 high; it is active low).
    pub button_released: bool,
    /// The external switch is off (PE10 high).
    pub switch_off: bool,
    /// The activation input is released (PE11 high, `platform::pins`).
    pub activation_released: bool,
}

/// An inverter is connected: its CAN keepalive arrived within the
/// keepalive timeout (`InverterFeedback::gx_alive`). Written by the CAN
/// task (single pack and bank mode), read by the BMS task's off checks.
pub static INVERTER_PRESENT: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// An inverter's CAN keepalive arrived at least once since the start
/// (`InverterFeedback::has_received_keepalive`).
pub static INVERTER_HEARD: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// The CAN task's keepalive state into [`INVERTER_PRESENT`] and
/// [`INVERTER_HEARD`]: `Some(present)` when "present" changed (the caller
/// logs it).
pub fn set_inverter(present: bool, heard: bool) -> Option<bool> {
    use core::sync::atomic::Ordering::Relaxed;
    INVERTER_HEARD.store(heard, Relaxed);
    let was = INVERTER_PRESENT.swap(present, Relaxed);
    (was != present).then_some(present)
}

/// Modbus 0xA02A: bit 0 an inverter is connected (its keepalive within the
/// timeout), bit 1 one was heard since the start.
pub fn inverter_word() -> u16 {
    use core::sync::atomic::Ordering::Relaxed;
    INVERTER_PRESENT.load(Relaxed) as u16 | (INVERTER_HEARD.load(Relaxed) as u16) << 1
}

const FAULT_OFF_TICKS: u16 = 600;
const OFF_TO_SHUTDOWN_TICKS: u16 = 50;
const SEQUENCE_TICKS: u16 = 600;
const RELEASED_TICKS: u16 = 20;

#[derive(Default)]
pub struct PowerState {
    /// C 0x20000004 +0x14: UV protection / failure ticks.
    fault_ticks: u16,
    /// C 0x20000004 +0x28: standby ticks.
    standby_ticks: u32,
    /// C 0x20000004 +0x16: ticks in state 0x20.
    off_ticks: u16,
    /// C 0x20000004 +0x18: shutdown sequence ticks.
    seq_ticks: u16,
    /// C 0x20000004 +0x1A: ticks with the activation released (PE11 high;
    /// starts at 1).
    released_ticks: u16,
}

impl PowerState {
    pub const fn new() -> Self {
        Self { fault_ticks: 0, standby_ticks: 0, off_ticks: 0, seq_ticks: 0, released_ticks: 0 }
    }

    /// C 0x0800D798. `inverter_present`: an inverter's CAN keepalive
    /// arrives ([`INVERTER_PRESENT`]); the standby time does not count then
    /// (not in C, module docs).
    pub fn off_checks(&mut self, r: &mut Regs, inverter_present: bool) {
        if r.rt.voltage_flags & (voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE) != 0 || r.rt.failure_flags != 0 {
            if self.fault_ticks < FAULT_OFF_TICKS {
                self.fault_ticks += 1;
            } else {
                self.fault_ticks = 0;
                r.rt.pack_state = state::SHUTDOWN;
            }
        } else {
            self.fault_ticks = 0;
        }

        // 0x0800D7CE: standby timeout; not while an inverter is connected
        // (OpenSeplos, module docs).
        if r.cfg.function_switches & switches::function::STANDBY_SLEEP != 0
            && r.rt.pack_state & state::IDLE != 0
            && !inverter_present
        {
            let limit = r.rt.standby_timeout_ticks;
            if limit > self.standby_ticks {
                self.standby_ticks += 1;
            } else {
                self.standby_ticks = 0;
                r.rt.pack_state = state::SHUTDOWN;
            }
        } else {
            self.standby_ticks = 0;
        }

        // 0x0800D7FE: off for 5 s -> shut down.
        if r.rt.pack_state & state::SHUTDOWN != 0 {
            if self.off_ticks < OFF_TO_SHUTDOWN_TICKS {
                self.off_ticks += 1;
            } else {
                self.off_ticks = 0;
                r.rt.shutdown_flags.set_bits(shutdown::SHUTDOWN, true);
            }
        } else {
            self.off_ticks = 0;
        }
    }

    /// C 0x08014900 after 0x0800EB9C and 0x0800D798 (standalone pack).
    pub fn shutdown_sequence(&mut self, r: &mut Regs, keys: Inputs) -> PowerAction {
        if r.rt.shutdown_flags & shutdown::SHUTDOWN == 0 {
            // 0x08014A58
            if self.seq_ticks != 0 {
                self.seq_ticks = 0;
                r.rt.shutdown_command_state = 0;
                r.rt.shutdown_slave_addr = 0;
                r.rt.forced_output_ticks = 0;
            }
            return PowerAction::None;
        }
        // 0x080149B8 (the parallel path 0x0801492A is not ported).
        if self.released_ticks == 0 {
            self.released_ticks = 1;
            r.rt.misc_flags.set_bits(misc::KEY_AT_STARTUP, false); // and the LED pattern 0x08010580
        }
        if keys.activation_released && self.released_ticks < 0xFF {
            self.released_ticks += 1;
        }
        if self.released_ticks > RELEASED_TICKS {
            if power_off_check(r, keys) {
                return PowerAction::PowerOff;
            }
            r.rt.shutdown_command_state = 0;
            r.rt.shutdown_slave_addr = 0;
            r.rt.parallel_role = 0;
            r.rt.shutdown_flags.set_bits(shutdown::SHUTDOWN, false);
            r.rt.forced_output_ticks = 0;
        }
        r.rt.shutdown_flags.set_bits(shutdown::DEEP_SLEEP, false);

        // 0x08014A18
        if self.seq_ticks < SEQUENCE_TICKS {
            self.seq_ticks += 1;
            return PowerAction::None;
        }
        self.seq_ticks = 0;
        r.rt.shutdown_command_state = 0;
        r.rt.shutdown_slave_addr = 0;
        r.rt.forced_output_ticks = 0;
        if switch_keeps_off(r, keys) {
            // OpenSeplos (module docs): stay off, the sequence again.
            r.rt.pack_state = state::SHUTDOWN;
            return PowerAction::None;
        }
        r.rt.shutdown_flags.set_bits(shutdown::SHUTDOWN | shutdown::DEEP_SLEEP | shutdown::EXTERNAL_SWITCH_OFF, false);
        r.rt.pack_state = state::IDLE;
        PowerAction::None
    }
}

/// The external switch keeps the pack off (OpenSeplos, module docs): its
/// request (0xDE bit2) stands, the switch control is on (cfg+0xDA bit2) and
/// the switch is off (PE10 high).
fn switch_keeps_off(r: &Regs, keys: Inputs) -> bool {
    r.rt.shutdown_flags & shutdown::EXTERNAL_SWITCH_OFF != 0
        && r.cfg.function_switches & switches::function::EXTERNAL_SWITCH != 0
        && keys.switch_off
}

/// C 0x08014238: true = power off now; otherwise it may return to standby.
fn power_off_check(r: &mut Regs, keys: Inputs) -> bool {
    if r.rt.shutdown_flags & shutdown::EXTERNAL_SWITCH_OFF != 0 {
        if keys.switch_off {
            return true;
        }
        r.rt.pack_state = state::IDLE;
        r.rt.shutdown_flags.set_bits(shutdown::EXTERNAL_SWITCH_OFF, false);
        false
    } else {
        keys.button_released || keys.activation_released
    }
}

/// Read the button, the external switch and the activation input (GPIOE
/// IDR) without
/// touching the pin modes; the power-key task owns the pins.
#[cfg(feature = "hal")]
pub fn read_inputs() -> Inputs {
    use crate::platform::pins::{Port, ACTIVATION, EXTERNAL_SWITCH, POWER_BUTTON};
    let idr = Port::E.read();
    Inputs {
        button_released: idr & POWER_BUTTON.mask() != 0,
        switch_off: idr & EXTERNAL_SWITCH.mask() != 0,
        activation_released: idr & ACTIVATION.mask() != 0,
    }
}

/// The pin part of C 0x08009D40 (power-off preparation, from 0x08014238):
/// LED bar off (PE4-PE6, PC13-PC15 high, active low), current limiter PE13,
/// discharge PA10, charge PA11, precharge PD0 and PB11 low. C also stops
/// SysTick and de-initialises the peripherals; the caller masks interrupts
/// instead, so no task drives the pins again before the reset.
#[cfg(feature = "hal")]
pub fn outputs_off() {
    use crate::platform::pins::*;
    Port::E.set_high(LEDS_PORT_E); // the LED bar off (active low)
    Port::C.set_high(LEDS_PORT_C);
    LIMITER_FET.set_low();
    DISCHARGE_FET.set_low();
    CHARGE_FET.set_low();
    PRECHARGE_FET.set_low();
    PRECHARGING.set_low();
}

/// Release the power hold (PE9 low, GPIOE BRR), as C before its final reset.
/// First a config or calibration page still waiting for its save interval
/// (`config::runtime::flush_pending`, IMPROVEMENTS.md 34): the MCU loses
/// its supply with PE9.
#[cfg(feature = "hal")]
pub fn release_power_hold() {
    crate::config::runtime::flush_pending();
    // Diagnostic builds for the development pack (no SWD, power button only):
    // log instead, so the BMS stays reachable over RS485-1 (outputs are
    // already off on every path that gets here).
    #[cfg(feature = "no-power-off")]
    {
        defmt::error!("POWER OFF requested (PE9 kept high: no-power-off build)");
        return;
    }
    #[allow(unreachable_code)]
    crate::platform::pins::POWER_HOLD.set_low();
}

/// Set by the BMS task when C would power off; the persist task saves the
/// EEPROM, releases the power hold and resets.
pub static POWER_OFF: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::status_bits::failure;
    use crate::alarms::test_util::structs;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    fn off(p: &mut PowerState, rt: &mut BmsRuntimeState, cfg: &BmsConfig, n: u32) {
        off_with(p, rt, cfg, n, false);
    }

    fn off_with(p: &mut PowerState, rt: &mut BmsRuntimeState, cfg: &BmsConfig, n: u32, inverter: bool) {
        for _ in 0..n {
            p.off_checks(&mut Regs { rt: &mut *rt, cfg }, inverter);
        }
    }

    #[test]
    fn off_state_leads_to_shutdown_flag_after_5_s() {
        let (mut rt, cfg) = structs();
        let mut p = PowerState::new();
        rt.pack_state = 0x20;
        off(&mut p, &mut rt, &cfg, 50);
        assert_eq!(rt.shutdown_flags & 1, 0);
        off(&mut p, &mut rt, &cfg, 1);
        assert_eq!(rt.shutdown_flags & 1, 1);
    }

    #[test]
    fn failure_for_60_s_switches_off() {
        let (mut rt, cfg) = structs();
        let mut p = PowerState::new();
        rt.pack_state = 0x10;
        rt.failure_flags = failure::NTC;
        off(&mut p, &mut rt, &cfg, 600);
        assert_eq!(rt.pack_state, 0x10);
        off(&mut p, &mut rt, &cfg, 1);
        assert_eq!(rt.pack_state, 0x20);
    }

    #[test]
    fn standby_timeout() {
        let (mut rt, mut cfg) = structs();
        let mut p = PowerState::new();
        cfg.function_switches = switches::function::STANDBY_SLEEP;
        rt.pack_state = 0x10;
        rt.standby_timeout_ticks = 100;
        off(&mut p, &mut rt, &cfg, 100);
        assert_eq!(rt.pack_state, 0x10);
        off(&mut p, &mut rt, &cfg, 1);
        assert_eq!(rt.pack_state, 0x20);
        // A zero timeout (unset) would switch off at once: config::apply fills it.
    }

    #[test]
    fn standby_timeout_waits_while_an_inverter_is_connected() {
        let (mut rt, mut cfg) = structs();
        let mut p = PowerState::new();
        cfg.function_switches = switches::function::STANDBY_SLEEP;
        rt.pack_state = 0x10;
        rt.standby_timeout_ticks = 100;
        off_with(&mut p, &mut rt, &cfg, 90, false);
        // The inverter appears: no count, and what was counted is dropped.
        off_with(&mut p, &mut rt, &cfg, 10_000, true);
        assert_eq!(rt.pack_state, 0x10);
        // It goes: the full standby time from zero.
        off_with(&mut p, &mut rt, &cfg, 100, false);
        assert_eq!(rt.pack_state, 0x10);
        off_with(&mut p, &mut rt, &cfg, 1, false);
        assert_eq!(rt.pack_state, 0x20);
    }

    #[test]
    fn inverter_state_changes_and_word() {
        let _l = crate::shared::test_statics();
        set_inverter(false, false);
        assert_eq!(inverter_word(), 0);
        assert_eq!(set_inverter(true, true), Some(true));
        assert_eq!(set_inverter(true, true), None);
        assert_eq!(inverter_word(), 3);
        assert_eq!(set_inverter(false, true), Some(false));
        assert_eq!(inverter_word(), 2);
        set_inverter(false, false);
    }

    #[test]
    fn inverter_does_not_hold_off_the_protection_switch_off() {
        let (mut rt, cfg) = structs();
        let mut p = PowerState::new();
        rt.pack_state = 0x10;
        rt.voltage_flags = voltage::CELL_UNDER_VOLTAGE;
        off_with(&mut p, &mut rt, &cfg, 601, true);
        assert_eq!(rt.pack_state, 0x20);
        let mut p = PowerState::new();
        rt.pack_state = 0x10;
        rt.voltage_flags = 0;
        rt.failure_flags = failure::NTC;
        off_with(&mut p, &mut rt, &cfg, 601, true);
        assert_eq!(rt.pack_state, 0x20);
    }

    fn seq(p: &mut PowerState, rt: &mut BmsRuntimeState, cfg: &BmsConfig, keys: Inputs, n: u32) -> PowerAction {
        let mut last = PowerAction::None;
        for _ in 0..n {
            last = p.shutdown_sequence(&mut Regs { rt: &mut *rt, cfg }, keys);
            if last == PowerAction::PowerOff {
                break;
            }
        }
        last
    }

    #[test]
    fn sequence_returns_to_standby_after_60_s_while_activation_active() {
        let (mut rt, cfg) = structs();
        let mut p = PowerState::new();
        rt.pack_state = 0x20;
        rt.shutdown_flags = shutdown::SHUTDOWN | shutdown::DEEP_SLEEP;
        let keys = Inputs { button_released: true, switch_off: false, activation_released: false };
        assert_eq!(seq(&mut p, &mut rt, &cfg, keys, 600), PowerAction::None);
        assert_eq!(rt.pack_state, 0x20);
        assert_eq!(rt.shutdown_flags, shutdown::SHUTDOWN);
        assert_eq!(seq(&mut p, &mut rt, &cfg, keys, 1), PowerAction::None);
        assert_eq!((rt.pack_state, rt.shutdown_flags), (0x10, 0x00));
    }

    #[test]
    fn activation_released_powers_off() {
        let (mut rt, cfg) = structs();
        let mut p = PowerState::new();
        rt.pack_state = 0x20;
        rt.shutdown_flags = shutdown::SHUTDOWN;
        let keys = Inputs { button_released: false, switch_off: false, activation_released: true };
        // Count starts at 1: power-off on the 20th tick with the activation released.
        assert_eq!(seq(&mut p, &mut rt, &cfg, keys, 19), PowerAction::None);
        assert_eq!(seq(&mut p, &mut rt, &cfg, keys, 1), PowerAction::PowerOff);
    }

    /// OpenSeplos (module docs): the 60 s run out with the external switch
    /// still off and the activation active: the pack stays off; released,
    /// it powers off. With the switch on again at the timeout: standby (C).
    #[test]
    fn switch_off_keeps_pack_off_past_60_s() {
        let (mut rt, mut cfg) = structs();
        cfg.function_switches = switches::function::EXTERNAL_SWITCH;
        let mut p = PowerState::new();
        rt.pack_state = 0x20;
        rt.shutdown_flags = shutdown::SHUTDOWN | shutdown::EXTERNAL_SWITCH_OFF;
        let held = Inputs { button_released: true, switch_off: true, activation_released: false };
        for _ in 0..3 {
            assert_eq!(seq(&mut p, &mut rt, &cfg, held, 601), PowerAction::None);
            assert_eq!((rt.pack_state, rt.shutdown_flags), (0x20, shutdown::SHUTDOWN | shutdown::EXTERNAL_SWITCH_OFF));
        }
        let released = Inputs { activation_released: true, ..held };
        assert_eq!(seq(&mut p, &mut rt, &cfg, released, 20), PowerAction::PowerOff);

        // The switch on at the timeout: back to standby as C.
        let mut p = PowerState::new();
        rt.shutdown_flags = shutdown::SHUTDOWN | shutdown::EXTERNAL_SWITCH_OFF;
        let on = Inputs { switch_off: false, ..held };
        assert_eq!(seq(&mut p, &mut rt, &cfg, on, 601), PowerAction::None);
        assert_eq!((rt.pack_state, rt.shutdown_flags), (0x10, 0));

        // Without the switch control bit: standby as C.
        cfg.function_switches = 0;
        let mut p = PowerState::new();
        rt.pack_state = 0x20;
        rt.shutdown_flags = shutdown::SHUTDOWN | shutdown::EXTERNAL_SWITCH_OFF;
        assert_eq!(seq(&mut p, &mut rt, &cfg, held, 601), PowerAction::None);
        assert_eq!((rt.pack_state, rt.shutdown_flags), (0x10, 0));
    }

    #[test]
    fn de_bit2_returns_to_standby_without_pe10() {
        let (mut rt, cfg) = structs();
        let mut p = PowerState::new();
        rt.pack_state = 0x20;
        rt.shutdown_flags = shutdown::SHUTDOWN | shutdown::EXTERNAL_SWITCH_OFF;
        let keys = Inputs { button_released: true, switch_off: false, activation_released: true };
        assert_eq!(seq(&mut p, &mut rt, &cfg, keys, 20), PowerAction::None);
        assert_eq!(rt.pack_state, 0x10);
        assert_eq!(rt.shutdown_flags & (shutdown::SHUTDOWN | shutdown::EXTERNAL_SWITCH_OFF), 0);
    }
}
