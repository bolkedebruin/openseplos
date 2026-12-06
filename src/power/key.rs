//! Start-up window and the power button, as C V1.43l does them.
//!
//! C keeps both in one struct at RAM 0x20000554, run every 1 ms from the
//! SysTick-driven main loop (runtime+0xDC bit 0x20 branch, 0x08014224):
//!
//! - **Start-up window** (0x0800ED54): for 2.5 s it counts low samples on
//!   PE8, PE10 and PE11 (button, external switch, activation; floating
//!   inputs, 0x0800F664). If one of them is low
//!   for more than 100 ms (a button held at power-up), C plays a 7-step LED
//!   animation (table 0x0801DC54 via 0x08010160, one step per 250 ms). When
//!   the window and any animation are over it sets runtime+0x67 bit6
//!   ("start-up complete"); with a press also runtime+0xDD bit3, without one
//!   it clears that bit and sets the state to idle (runtime+0x60 = 0x20).
//!   C sets 0x67 bit6 nowhere else: the protection's full fault evaluation
//!   (`protection::faults::evaluate_fault_flags`), the power button and other logic
//!   wait for it.
//! - **Power button** (0x0800F2D4): once start-up is complete, PE8 (active
//!   low) is debounced with a 16-sample history; held for more than 2500 ms
//!   it raises the long-press request (byte 0 of the C struct), which
//!   `protection::faults::emergency_shutdown_check` turns into a shutdown (state
//!   0x20, runtime+0xDE |= 3) and clears.
//! - **External switch** (0x0800E7E0, tail-called after the button; V1.5D
//!   0x0800EB54), with cfg+0xDA bit2 "External switch control" and once
//!   start-up is complete: PE10 high is debounced with its own 16-sample
//!   history (C +0x10); held high for more than 1500 ms it sets
//!   runtime+0xDE bit2 (`shutdown::EXTERNAL_SWITCH_OFF`), and again every
//!   1.5 s while held. The shutdown check switches the pack off on it when
//!   not charging, and the shutdown sequence powers off if PE10 is still
//!   high (`power::shutdown`). The development pack's toggle switch is wired this
//!   way (cfg+0xDA = 0xBF): switched off, C powers the pack off. Not ported
//!   until 2026-11-26 (the switch did nothing). Here the key task raises
//!   [`EXTERNAL_OFF`] and the BMS task sets the bit (C sets it from the
//!   1 ms tick; the shutdown check reads it in the 100 ms batch either
//!   way).
//!
//! Deliberate difference (OpenSeplos, 2026-12-06): with cfg+0xDA bit2 and
//! the external switch off (PE10 high for the last 16 ms of the start-up
//! window), start-up ends in the off state (runtime+0x60 = 0x20) even after
//! a press or an active activation input. C (V1.43l 0x0800ED54, V1.5D the
//! same, emulator 2026-12-06) counts PE11 low as a press, ends in standby
//! and closes the FETs at 2.8 s, then opens them again once the switch's
//! 1.5 s request has gone through (5.95 s, after the blocking LED pattern
//! 0x08010580). On the development pack (a MultiPlus on the output terminals, the
//! switch off) that brief connection came at every power-on, in a loop of
//! power losses. Switched on, PE10 low at start-up counts as a press as in C.
//! The shutdown sequence keeps the pack off past its 60 s while the switch
//! stays off (`power::shutdown`).
//!
//! Not ported: the write of 0 to 0x20000040 during the animation.

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use crate::config::status_bits::{misc::KEY_AT_STARTUP, mosfet::{PARALLEL_BIT7, STARTUP_COMPLETE}, state};
use crate::config::switches::function::EXTERNAL_SWITCH;

const WINDOW_MS: u16 = 2500;
const PRESS_AT_STARTUP_MS: u16 = 100;
const ANIM_STEP_MS: u8 = 250; // C: step when the counter wraps at 0xF9 -> 0
const ANIM_STEPS: u8 = 6;
const LONG_PRESS_MS: u16 = 2500;
/// External switch high this long (C 0x0800E82E: > 1500 ticks of 1 ms).
const EXTERNAL_SWITCH_MS: u16 = 1500;
/// rt+0x71 value for which rt+0x67 bit7 blocks the external switch.
const PARALLEL_ROLE_1: u8 = 1;
/// PE10 high this long at the end of the start-up window: the external
/// switch is off (OpenSeplos; 16 samples as C's debounce of the switch).
const SWITCH_OFF_AT_STARTUP_MS: u8 = 16;

/// Long-press power-off request (C 0x20000554 byte 0): set by the key task,
/// consumed by the emergency shutdown check.
pub static REQUEST: AtomicU8 = AtomicU8::new(0);

/// The external switch asks to switch off: set by the key task, turned into
/// runtime+0xDE bit2 by the BMS task.
pub static EXTERNAL_OFF: AtomicBool = AtomicBool::new(false);

/// The three start-up inputs, each true when its pin reads low.
#[derive(Clone, Copy, Default)]
pub struct Keys {
    /// The power button is pressed (PE8 low).
    pub button_pressed: bool,
    /// The external switch is on (PE10 low).
    pub switch_on: bool,
    /// The activation input is active (PE11 low, `platform::pins`).
    pub activation: bool,
}

#[derive(Default)]
pub struct PowerKey {
    /// C +1: 0 counting, 1 animating, 2 animation done.
    phase: u8,
    /// C +2: animation step timer.
    anim_ms: u8,
    /// C +3: animation step.
    anim_step: u8,
    /// C +0x12: start-up window elapsed.
    window_ms: u16,
    /// C +0x14 / +0x16 / +0x18: low samples on PE8 / PE10 / PE11.
    low: [u16; 3],
    /// C +0x0C: PE8 debounce history (1 = low).
    history: u16,
    /// C +0x0A: PE8 held time.
    hold_ms: u16,
    /// C +0x10: PE10 debounce history (1 = high).
    ext_history: u16,
    /// C +0x0E: PE10 high time.
    ext_hold_ms: u16,
    /// PE10 high samples in a row in the start-up window, up to
    /// [`SWITCH_OFF_AT_STARTUP_MS`] (OpenSeplos, not in C).
    switch_off_run: u8,
    /// LED pattern to write (start-up animation), see [`PowerKey::take_led`].
    led: Option<u8>,
}

impl PowerKey {
    pub const fn new() -> Self {
        Self {
            phase: 0,
            anim_ms: 0,
            anim_step: 0,
            window_ms: 0,
            low: [0; 3],
            history: 0,
            hold_ms: 0,
            ext_history: 0,
            ext_hold_ms: 0,
            switch_off_run: 0,
            led: None,
        }
    }

    /// The start-up animation step to show, once (C writes it with
    /// 0x08010160 in the same tick).
    pub fn take_led(&mut self) -> Option<u8> {
        self.led.take()
    }

    /// One 1 ms tick: start-up window (0x0800ED54), then the button
    /// (0x0800F2D4). Updates runtime+0x67 (`startup`), +0xDD (`flags_dd`) and
    /// +0x60 (`state`); returns true when the long-press request is raised.
    /// `function_switches` is cfg+0xDA (bit2: the external switch, see the
    /// module docs).
    pub fn tick(&mut self, keys: Keys, function_switches: u8, startup: &mut u8, flags_dd: &mut u8, state: &mut u8) -> bool {
        self.startup_tick(keys, function_switches, startup, flags_dd, state);
        self.button_tick(keys.button_pressed, *startup)
    }

    fn startup_tick(&mut self, keys: Keys, function_switches: u8, startup: &mut u8, flags_dd: &mut u8, state: &mut u8) {
        if *startup & STARTUP_COMPLETE != 0 {
            self.window_ms = 0;
            self.low = [0; 3];
            return;
        }
        self.switch_off_run = if keys.switch_on { 0 } else { (self.switch_off_run + 1).min(SWITCH_OFF_AT_STARTUP_MS) };
        match self.phase {
            0 => {
                for (count, low) in self.low.iter_mut().zip([keys.button_pressed, keys.switch_on, keys.activation]) {
                    if low {
                        *count = count.saturating_add(1);
                    }
                }
                if self.low.iter().any(|&c| c > PRESS_AT_STARTUP_MS) {
                    self.phase = 1;
                }
            }
            1 => {
                if self.anim_ms == 0 {
                    // One animation step (C 0x0800EDD2): the table entry,
                    // after the last one all LEDs off.
                    if self.anim_step < ANIM_STEPS {
                        self.led = Some(crate::outputs::led::STARTUP_ANIMATION[self.anim_step as usize]);
                        self.anim_step += 1;
                    } else {
                        self.led = Some(0);
                        self.phase = 2;
                    }
                    self.anim_ms = 1;
                } else if self.anim_ms < ANIM_STEP_MS - 1 {
                    self.anim_ms += 1;
                } else {
                    self.anim_ms = 0;
                }
            }
            _ => {}
        }
        if self.window_ms < WINDOW_MS {
            self.window_ms += 1;
            return;
        }
        match self.phase {
            0 => {
                *flags_dd &= !KEY_AT_STARTUP;
                *state = state::SHUTDOWN;
                *startup |= STARTUP_COMPLETE;
            }
            2 => {
                *flags_dd |= KEY_AT_STARTUP;
                *startup |= STARTUP_COMPLETE;
                // OpenSeplos: the external switch off keeps the pack off
                // (module docs); C stays in standby here.
                if function_switches & EXTERNAL_SWITCH != 0 && self.switch_off_run >= SWITCH_OFF_AT_STARTUP_MS {
                    *state = state::SHUTDOWN;
                }
            }
            _ => {} // still animating: wait for it
        }
    }

    fn button_tick(&mut self, pressed: bool, startup: u8) -> bool {
        if startup & STARTUP_COMPLETE == 0 {
            return false;
        }
        self.history = (self.history << 1) | pressed as u16;
        if self.history == 0xFFFF {
            self.hold_ms = self.hold_ms.saturating_add(1);
            self.hold_ms > LONG_PRESS_MS
        } else {
            if self.history == 0 {
                self.hold_ms = 0;
            }
            false
        }
    }
}

impl PowerKey {
    /// The external switch, one 1 ms tick after [`PowerKey::tick`] (C
    /// 0x0800E7E0): true when it asks to switch off (runtime+0xDE bit2).
    /// `function_switches` is cfg+0xDA, `mosfet` runtime+0x67, `parallel_role`
    /// runtime+0x71.
    pub fn external_switch_tick(&mut self, switched_off: bool, function_switches: u8, mosfet: u8, parallel_role: u8) -> bool {
        if function_switches & EXTERNAL_SWITCH == 0 || mosfet & STARTUP_COMPLETE == 0 {
            self.ext_hold_ms = 0;
            return false;
        }
        self.ext_history = (self.ext_history << 1) | switched_off as u16;
        if self.ext_history == 0xFFFF {
            self.ext_hold_ms = self.ext_hold_ms.saturating_add(1);
            if self.ext_hold_ms > EXTERNAL_SWITCH_MS {
                self.ext_hold_ms = 0;
                return !(parallel_role == PARALLEL_ROLE_1 && mosfet & PARALLEL_BIT7 != 0);
            }
        } else if self.ext_history == 0 {
            self.ext_hold_ms = 0;
        }
        false
    }
}

/// Raise the long-press request (C rewrites 1 on every tick while held).
pub fn raise_request() {
    REQUEST.store(1, Ordering::Relaxed);
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Rt {
        startup: u8,
        dd: u8,
        state: u8,
        /// cfg+0xDA.
        fs: u8,
    }

    fn run(k: &mut PowerKey, rt: &mut Rt, ms: u32, keys: Keys) -> u32 {
        let mut requests = 0;
        for _ in 0..ms {
            if k.tick(keys, rt.fs, &mut rt.startup, &mut rt.dd, &mut rt.state) {
                requests += 1;
            }
        }
        requests
    }

    fn rt() -> Rt {
        Rt { startup: 0, dd: KEY_AT_STARTUP, state: 0x10, fs: 0 }
    }

    const NONE: Keys = Keys { button_pressed: false, switch_on: false, activation: false };
    const PRESSED: Keys = Keys { button_pressed: true, switch_on: false, activation: false };

    #[test]
    fn startup_without_press_completes_after_2_5_s_idle() {
        let (mut k, mut r) = (PowerKey::new(), rt());
        run(&mut k, &mut r, 2500, NONE);
        assert_eq!(r.startup & STARTUP_COMPLETE, 0);
        run(&mut k, &mut r, 1, NONE);
        assert_eq!(r.startup & STARTUP_COMPLETE, STARTUP_COMPLETE);
        assert_eq!(r.state, state::SHUTDOWN);
        assert_eq!(r.dd & KEY_AT_STARTUP, 0);
    }

    #[test]
    fn press_at_startup_animates_then_completes_without_power_off() {
        let (mut k, mut r) = (PowerKey::new(), rt());
        r.dd = 0;
        // Held through power-up: animation, start-up flag set with KEY_AT_STARTUP.
        let req = run(&mut k, &mut r, 2600, PRESSED);
        assert_eq!(r.startup & STARTUP_COMPLETE, STARTUP_COMPLETE);
        assert_eq!(r.dd & KEY_AT_STARTUP, KEY_AT_STARTUP);
        assert_eq!(r.state, 0x10, "state untouched with a press");
        // The long-press count only starts once start-up is complete.
        assert_eq!(req, 0);
    }

    /// OpenSeplos (module docs): with cfg+0xDA bit2 and the external switch
    /// off through the window, an active activation input (or a press) ends
    /// start-up in the off state, not in standby as C.
    #[test]
    fn switch_off_at_startup_ends_in_off_state() {
        const ACTIVE_SWITCH_OFF: Keys = Keys { button_pressed: false, switch_on: false, activation: true };
        let (mut k, mut r) = (PowerKey::new(), rt());
        r.fs = EXTERNAL_SWITCH;
        run(&mut k, &mut r, 2600, ACTIVE_SWITCH_OFF);
        assert_eq!(r.startup & STARTUP_COMPLETE, STARTUP_COMPLETE);
        assert_eq!(r.dd & KEY_AT_STARTUP, KEY_AT_STARTUP, "the press is still recorded");
        assert_eq!(r.state, state::SHUTDOWN);

        // The button pressed with the switch off: off as well.
        let (mut k, mut r) = (PowerKey::new(), rt());
        r.fs = EXTERNAL_SWITCH;
        run(&mut k, &mut r, 2600, PRESSED);
        assert_eq!((r.startup & STARTUP_COMPLETE, r.state), (STARTUP_COMPLETE, state::SHUTDOWN));

        // Without the switch bit: standby as C.
        let (mut k, mut r) = (PowerKey::new(), rt());
        run(&mut k, &mut r, 2600, ACTIVE_SWITCH_OFF);
        assert_eq!((r.startup & STARTUP_COMPLETE, r.state), (STARTUP_COMPLETE, 0x10));

        // Switch on (PE10 low): a press of its own, standby as C.
        let (mut k, mut r) = (PowerKey::new(), rt());
        r.fs = EXTERNAL_SWITCH;
        run(&mut k, &mut r, 2600, Keys { button_pressed: false, switch_on: true, activation: true });
        assert_eq!((r.startup & STARTUP_COMPLETE, r.state), (STARTUP_COMPLETE, 0x10));

        // Switched off for the last 15 samples of the window (the
        // completing tick included): not yet debounced, standby (the
        // switch's own 1.5 s request follows); 16 samples: off.
        for (off_samples, expected) in [(15, 0x10), (16, state::SHUTDOWN)] {
            let (mut k, mut r) = (PowerKey::new(), rt());
            r.fs = EXTERNAL_SWITCH;
            let on = Keys { button_pressed: false, switch_on: true, activation: true };
            while k.window_ms < WINDOW_MS + 1 - off_samples {
                run(&mut k, &mut r, 1, on);
            }
            let mut n = 0;
            while r.startup & STARTUP_COMPLETE == 0 {
                run(&mut k, &mut r, 1, ACTIVE_SWITCH_OFF);
                n += 1;
            }
            assert_eq!((n, r.state), (off_samples, expected));
        }
    }

    #[test]
    fn long_press_after_startup_raises_request() {
        let (mut k, mut r) = (PowerKey::new(), rt());
        run(&mut k, &mut r, 2501, NONE);
        // The history is full on the 16th sample (held 1 ms); the request
        // comes once held more than 2500 ms, on sample 15 + 2501.
        assert_eq!(run(&mut k, &mut r, 15 + 2500, PRESSED), 0);
        assert_eq!(run(&mut k, &mut r, 1, PRESSED), 1);
    }

    /// The external switch (C 0x0800E7E0): PE10 high for more than 1.5 s
    /// once start-up is complete, with cfg+0xDA bit2; again every 1.5 s.
    #[test]
    fn external_switch_off_after_1_5_s() {
        let mut k = PowerKey::new();
        let run = |k: &mut PowerKey, ms: u32, high: bool, fs: u8, mosfet: u8, role: u8| -> u32 {
            (0..ms).filter(|_| k.external_switch_tick(high, fs, mosfet, role)).count() as u32
        };
        let (on, done) = (EXTERNAL_SWITCH, STARTUP_COMPLETE);
        // History full on the 16th sample; the request on sample 15 + 1501.
        assert_eq!(run(&mut k, 15 + 1500, true, on, done, 0), 0);
        assert_eq!(run(&mut k, 1, true, on, done, 0), 1);
        assert_eq!(run(&mut k, 1500, true, on, done, 0), 0);
        assert_eq!(run(&mut k, 1, true, on, done, 0), 1);
        // Switched on again (low): the hold time resets.
        run(&mut k, 16, false, on, done, 0);
        assert_eq!(run(&mut k, 15 + 1500, true, on, done, 0), 0);
        // Without the switch bit, before start-up is complete, or as a
        // parallel slave with rt+0x67 bit7: never.
        for (fs, mosfet, role) in [(0, done, 0), (on, 0, 0), (on, done | PARALLEL_BIT7, 1)] {
            let mut k = PowerKey::new();
            assert_eq!(run(&mut k, 5000, true, fs, mosfet, role), 0, "{fs:#x} {mosfet:#x} {role}");
        }
        // Bit7 alone (not a parallel slave) does not block it.
        let mut k = PowerKey::new();
        assert_eq!(run(&mut k, 15 + 1501, true, on, done | PARALLEL_BIT7, 0), 1);
    }

    #[test]
    fn short_press_and_bounce_do_nothing() {
        let (mut k, mut r) = (PowerKey::new(), rt());
        run(&mut k, &mut r, 2501, NONE);
        assert_eq!(run(&mut k, &mut r, 2000, PRESSED), 0);
        run(&mut k, &mut r, 20, NONE); // released: hold time reset
        assert_eq!(run(&mut k, &mut r, 2000, PRESSED), 0);
    }
}
