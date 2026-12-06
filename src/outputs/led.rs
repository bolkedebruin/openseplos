//! LED bar, as C V1.43l does it.
//!
//! Six LEDs, active low (C `set_leds` 0x08010160: a set bit pulls the pin
//! low): bits 0-3 the SOC bar (PE6, PC13, PC14, PC15), bit4 ALM (PE5), bit5
//! RUN (PE4). Bit6 exists in the masks below but drives no pin.
//!
//! - **Display** ([`Display::update`], via 0x08016E4C in the 100 ms batch:
//!   mode A 0x080192D8 with cfg+0xD7 bit2 clear, mode B 0x08019470 with it
//!   set; the blinker is the same for both): once start-up is complete
//!   (rt+0x67 bit6) it picks a pattern (LEDs that may light) and a blink
//!   mask, stored for the blinker (C 0x20000038 +7 / +8). A new pattern
//!   switches all LEDs off, restarts the blink cycle and asks the blinker
//!   to write the pins (rt+0xDD bit2).
//! - **Blinker** ([`Blinker::tick`], C 0x08019B3C, every 1 ms after the
//!   first good AFE read, from 0x08014014): every 250 ms one of 16 slots
//!   (4 s); LEDs in the blink mask light in some slots only, the rest of
//!   the pattern stays lit.
//! - **Start-up animation** ([`STARTUP_ANIMATION`], C 0x0800ED54): with a
//!   button held at power-up, one step per 250 ms, then off.
//!
//! Mode B differs from A: the SOC bar shows at rest too, the bar blinks
//! only while charging, a protection-class alarm shows ALM alone (bar off),
//! and RUN blinks unless charging; C keeps its last pattern in +1 instead of
//! +2, so each mode has its own.
//!
//! Not ported: the parallel-pack
//! display (rt+0x71 == 1 with a shutdown command, table 0x0801DC4E); the
//! shutdown-sequence pattern (0x08010580).

use crate::config::switches;
use crate::config::status_bits::{ambient, current, misc, mosfet, soc_balance, state, temperature, voltage, SetBits};
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use crate::alarms::Regs;

/// LED bits of a pattern or blink mask: the SOC bar (four LEDs, bit0 the
/// lowest).
pub const BAR: u8 = 0x0F;
/// The ALM LED.
pub const ALM: u8 = 0x10;
/// The RUN LED.
pub const RUN: u8 = 0x20;
/// The buzzer bit (cfg+0xDC bit0 "Buzzer indicator"): with ALM; no pin.
pub const BUZZER: u8 = 0x40;

/// ALM blinks for these (C 0x08019346..0x08019386): the low-voltage alarms,
/// any cell temperature bit, the ambient/power bits but heating, the
/// current bits but these, and the SOC and cell difference alarms.
const ALM_VOLTAGE: u8 = voltage::CELL_LOW | voltage::PACK_LOW;
const ALM_CURRENT_IGNORED: u16 = 1 << 7 | current::FLOAT_LOCK | current::ZERO_POINT_UNCALIBRATED | 1 << 15;
const ALM_SOC_BALANCE: u8 = soc_balance::SOC_LOW | soc_balance::SOC_LOW_PROTECTION | soc_balance::CELL_DIFFERENCE_HIGH;
const _: () = assert!(ALM_VOLTAGE == 0x44 && ALM_CURRENT_IGNORED == 0xD080 && ALM_SOC_BALANCE == 0x1C);

/// ALM steady for a protection (bar off at rest): these.
const UV_PROTECTIONS: u8 = voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE;
const TEMPERATURE_PROTECTIONS: u8 = temperature::CHARGE_OVER_TEMPERATURE
    | temperature::CHARGE_UNDER_TEMPERATURE
    | temperature::DISCHARGE_OVER_TEMPERATURE
    | temperature::DISCHARGE_UNDER_TEMPERATURE;
const AMBIENT_PROTECTIONS: u8 =
    ambient::AMBIENT_OVER_TEMPERATURE | ambient::AMBIENT_UNDER_TEMPERATURE | ambient::MOSFET_OVER_TEMPERATURE;
/// The current bits that are no protection.
const CURRENT_NOT_PROTECTIONS: u16 = current::CHARGE_HIGH
    | current::DISCHARGE_HIGH
    | 1 << 7
    | current::FLOAT_LOCK
    | current::ZERO_NOT_CALIBRATED
    | current::ZERO_POINT_UNCALIBRATED
    | 1 << 15;
const _: () = assert!(UV_PROTECTIONS == 0x88 && TEMPERATURE_PROTECTIONS == 0xAA && AMBIENT_PROTECTIONS == 0x2A);
const _: () = assert!(CURRENT_NOT_PROTECTIONS == 0xF089);

/// The ALM blink condition (`a6x` = runtime+0x6x).
fn alm_blinks(voltage_flags: u8, temperature_flags: u8, ambient_flags: u8, current_flags: u16, soc_balance_flags: u8) -> bool {
    voltage_flags & ALM_VOLTAGE != 0 || temperature_flags != 0 || ambient_flags & ambient::ALARMS != 0 || current_flags & !ALM_CURRENT_IGNORED != 0 || soc_balance_flags & ALM_SOC_BALANCE != 0
}

/// The ALM-steady protections other than UV.
fn protection(temperature_flags: u8, ambient_flags: u8, current_flags: u16, soc_balance_flags: u8) -> bool {
    temperature_flags & TEMPERATURE_PROTECTIONS != 0
        || ambient_flags & AMBIENT_PROTECTIONS != 0
        || current_flags & !CURRENT_NOT_PROTECTIONS != 0
        || soc_balance_flags & soc_balance::SOC_LOW_PROTECTION != 0
}

/// C table 0x0801DC54 (the seventh entry, 0x55, is read but overwritten).
pub const STARTUP_ANIMATION: [u8; 6] = [0x08, 0x0C, 0x0E, 0x0F, 0x1F, 0x3F];


/// C 0x20000038 +7 (pattern) and +8 (blink mask), written by the display,
/// read by the blinker; `RESTART` stands for the display's write of 0 to
/// the slot counter +0.
pub struct Shared {
    pattern: AtomicU8,
    blink: AtomicU8,
    restart: AtomicBool,
}

impl Shared {
    pub const fn new() -> Self {
        Self { pattern: AtomicU8::new(0), blink: AtomicU8::new(0), restart: AtomicBool::new(false) }
    }
}

impl Default for Shared {
    fn default() -> Self {
        Self::new()
    }
}

pub static SHARED: Shared = Shared::new();

/// The 100 ms display, C 0x080192D8.
pub struct Display {
    shared: &'static Shared,
    /// C 0x20000038 +2 (mode A) / +1 (mode B): the last pattern.
    last: [u8; 2],
}

impl Display {
    pub const fn new() -> Self {
        Self::with_shared(&SHARED)
    }

    pub const fn with_shared(shared: &'static Shared) -> Self {
        Self { shared, last: [0; 2] }
    }

    /// Returns `Some(0)` when the pattern changed: switch all LEDs off now.
    pub fn update(&mut self, r: &mut Regs) -> Option<u8> {
        if r.rt.mosfet_flags & mosfet::STARTUP_COMPLETE == 0 {
            return None;
        }
        let mode_b = r.cfg.extra_switches & switches::extra::CAP_LEDS_IDLE != 0;
        let (pattern, blink) = if mode_b { mode_b_pattern(r) } else { mode_a(r) };
        let last = &mut self.last[mode_b as usize];
        self.shared.pattern.store(pattern, Ordering::Release);
        self.shared.blink.store(blink, Ordering::Release);
        if pattern == *last {
            return None;
        }
        *last = pattern;
        self.shared.restart.store(true, Ordering::Release);
        r.rt.misc_flags.set_bits(misc::LED_REFRESH, true);
        Some(0)
    }
}

impl Default for Display {
    fn default() -> Self {
        Self::new()
    }
}

/// C 0x080192D8: (pattern, blink mask).
fn mode_a(r: &Regs) -> (u8, u8) {
    let pack_state = r.rt.pack_state;
    let (voltage_flags, temperature_flags, ambient_flags, current_flags, soc_balance_flags) = (r.rt.voltage_flags, r.rt.temperature_flags, r.rt.ambient_flags, r.rt.current_flags, r.rt.soc_balance_flags);
    // Any alarm or protection worth the ALM LED (0x08019346..0x08019386).
    let alarm = alm_blinks(voltage_flags, temperature_flags, ambient_flags, current_flags, soc_balance_flags);
    let (mut pattern, mut blink) = if r.rt.failure_flags != 0 && pack_state & state::SHUTDOWN == 0 {
        (BAR | ALM | RUN, BAR | ALM | RUN)
    } else if pack_state & state::ACTIVE != 0 {
        let (bar, bar_blink) = soc_bar(r.rt.soc_permille);
        if pack_state & state::DISCHARGING != 0 {
            // Discharging: RUN blinks, the bar is steady.
            if alarm { (bar | ALM | RUN, ALM | RUN) } else { (bar | RUN, RUN) }
        } else if alarm {
            (bar | ALM | RUN, bar_blink | ALM)
        } else {
            (bar | RUN, bar_blink)
        }
    } else if pack_state & state::SHUTDOWN != 0 {
        (0, 0)
    } else if voltage_flags & UV_PROTECTIONS != 0 {
        // UV protection at rest: ALM steady, as V1.5D (0x0801A0E2), the
        // firmware on the development pack. V1.43l (0x080193C6) left every LED
        // off, so a pack cut off for low voltage looked switched off.
        (ALM, 0)
    } else if protection(temperature_flags, ambient_flags, current_flags, soc_balance_flags) {
        (ALM, 0)
    } else if alarm {
        (ALM | RUN, ALM | RUN)
    } else {
        (RUN, RUN)
    };
    // cfg+0xDC bit0 with ALM lit: the buzzer too.
    if r.cfg.system_switches & switches::system::BUZZER != 0 && pattern & ALM != 0 {
        pattern |= BUZZER;
        blink |= BUZZER;
    }
    (pattern, blink)
}

/// The capacity LEDs for an SOC (both LED modes): the ones lit (from bit 3
/// down) and the one that blinks. SOC in quarters, C's (soc + 1) * 0x4189
/// >> 22: the same as soc / 250 for every SOC 0-1000 permille, so it steps
/// at 25, 50, 75 and 100 %.
fn soc_bar(soc_permille: i16) -> (u8, u8) {
    let q = (((soc_permille as u16) as u32 * 0x4189 + 0x4189) >> 22) as u8;
    match q {
        0 => (0x08, 0x08),
        1 => (0x0C, 0x04),
        2 => (0x0E, 0x02),
        3 => (0x0F, 0x01),
        _ => (0x0F, 0x00),
    }
}

/// C 0x08019470 (LED mode B): (pattern, blink mask).
fn mode_b_pattern(r: &Regs) -> (u8, u8) {
    let pack_state = r.rt.pack_state;
    let (voltage_flags, temperature_flags, ambient_flags, current_flags, soc_balance_flags) = (r.rt.voltage_flags, r.rt.temperature_flags, r.rt.ambient_flags, r.rt.current_flags, r.rt.soc_balance_flags);
    let (mut pattern, mut blink) = if r.rt.failure_flags != 0 && pack_state & state::SHUTDOWN == 0 {
        (BAR | ALM | RUN, BAR | ALM | RUN)
    } else if pack_state & state::SHUTDOWN != 0 {
        (0, 0)
    } else {
        let (bar, bar_blink) = soc_bar(r.rt.soc_permille);
        let charging = pack_state & state::CHARGING != 0;
        let blink = if charging { bar_blink } else { 0 };
        let alarm = alm_blinks(voltage_flags, temperature_flags, ambient_flags, current_flags, soc_balance_flags);
        if voltage_flags & UV_PROTECTIONS != 0 {
            // ALM steady in a UV protection, as V1.5D (0x0801A1E4; V1.43l
            // 0x080194C8: all off).
            (ALM, 0)
        } else if protection(temperature_flags, ambient_flags, current_flags, soc_balance_flags) {
            (ALM, 0)
        } else if alarm {
            (bar | ALM | RUN, blink | if charging { ALM } else { ALM | RUN })
        } else {
            (bar | RUN, blink | if charging { 0 } else { RUN })
        }
    };
    if r.cfg.system_switches & switches::system::BUZZER != 0 && pattern & ALM != 0 {
        pattern |= BUZZER;
        blink |= BUZZER;
    }
    (pattern, blink)
}

/// The 1 ms blinker, C 0x08019B3C (standalone path).
pub struct Blinker {
    shared: &'static Shared,
    /// C +3: ms within the 250 ms step.
    ms: u8,
    /// C +0: slot 0..15.
    slot: u8,
    /// C +4: the last pins written.
    out: u8,
}

const STEP_MS: u8 = 0xF9;

impl Blinker {
    pub const fn new() -> Self {
        Self::with_shared(&SHARED)
    }

    pub const fn with_shared(shared: &'static Shared) -> Self {
        Self { shared, ms: 0, slot: 0, out: 0 }
    }

    /// One 1 ms tick; `Some(mask)` = write the LEDs.
    pub fn tick(&mut self, r: &mut Regs) -> Option<u8> {
        if self.ms < STEP_MS {
            self.ms += 1;
            return None;
        }
        self.ms = 0;
        // A pending shutdown command (rt+0x90) freezes the bar; with
        // rt+0x71 == 1 C shows the parallel-pack display (not ported).
        if r.rt.shutdown_command_state != 0 {
            return None;
        }
        if self.shared.restart.swap(false, Ordering::AcqRel) {
            self.slot = 0;
        }
        let slot = self.slot;
        let blink = self.shared.blink.load(Ordering::Acquire);
        let mut t = 0u8;
        if r.rt.failure_flags != 0 {
            if slot & 3 == 0 {
                t = if blink & BUZZER != 0 { BAR | ALM | RUN | BUZZER } else { BAR | ALM | RUN };
            }
        } else {
            let charging = r.rt.pack_state & state::CHARGING != 0;
            let (run_mask, alm_mask) = if charging { (0x0F, 0x03) } else { (0x07, 0x07) };
            if blink & RUN != 0 && slot & run_mask == 0 {
                t = RUN;
            }
            if blink & ALM != 0 {
                if slot & alm_mask == 0 {
                    t |= ALM;
                } else if slot & alm_mask == 2 {
                    t &= !ALM;
                }
            }
            let bar = blink & BAR;
            if bar != 0 {
                if slot & 3 == 0 {
                    t |= bar;
                } else if slot & 3 == 2 {
                    t &= !bar;
                }
            }
            if blink & BUZZER != 0 {
                if slot & 7 == 0 {
                    t |= BUZZER;
                } else if slot & 7 == 2 {
                    t &= !BUZZER;
                }
            }
        }
        self.slot = if slot < 15 { slot + 1 } else { 0 };
        let out = !(t ^ blink) & self.shared.pattern.load(Ordering::Acquire);
        if out == self.out && r.rt.misc_flags & misc::LED_REFRESH == 0 {
            return None;
        }
        self.out = out;
        r.rt.misc_flags.set_bits(misc::LED_REFRESH, false);
        Some(out)
    }
}

impl Default for Blinker {
    fn default() -> Self {
        Self::new()
    }
}

/// C `set_leds` 0x08010160: bit set = LED on = pin low.
#[cfg(feature = "hal")]
pub fn set(mask: u8) {
    use crate::platform::pins::LEDS;
    for (i, led) in LEDS.iter().enumerate() {
        led.set(mask & (1 << i) == 0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::status_bits::failure;
    use crate::alarms::test_util::structs;
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    fn shared() -> &'static Shared {
        Box::leak(Box::new(Shared::new()))
    }

    #[test]
    fn idle_blinks_run_every_2_s() {
        let (mut rt, cfg) = structs();
        rt.mosfet_flags = mosfet::DISCHARGE_FET | mosfet::CHARGE_FET | mosfet::STARTUP_COMPLETE;
        rt.pack_state = 0x10;
        let sh = shared();
        let mut d = Display::with_shared(sh);
        let mut b = Blinker::with_shared(sh);
        assert_eq!(d.update(&mut Regs { rt: &mut rt, cfg: &cfg }), Some(0));
        let mut writes = Vec::new();
        for ms in 0..4000u32 {
            if let Some(m) = b.tick(&mut Regs { rt: &mut rt, cfg: &cfg }) {
                writes.push((ms, m));
            }
        }
        // RUN on in slots 0 and 8, off in between.
        assert_eq!(writes, vec![(249, 0x20), (499, 0x00), (2249, 0x20), (2499, 0x00)]);
    }

    #[test]
    fn charging_soc_bar() {
        let (mut rt, cfg) = structs();
        rt.mosfet_flags = mosfet::DISCHARGE_FET | mosfet::CHARGE_FET | mosfet::STARTUP_COMPLETE;
        rt.pack_state = 0x02;
        rt.soc_permille = 600; // 60 %: quarter 2
        let sh = shared();
        let mut d = Display::with_shared(sh);
        d.update(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!(sh.pattern.load(Ordering::Relaxed), 0x2E);
        assert_eq!(sh.blink.load(Ordering::Relaxed), 0x02);
        let mut b = Blinker::with_shared(sh);
        let mut seen = Vec::new();
        for _ in 0..1000 {
            if let Some(m) = b.tick(&mut Regs { rt: &mut rt, cfg: &cfg }) {
                seen.push(m);
            }
        }
        // Bar LEDs 2-3 and RUN steady; LED 1 flashes once per second.
        assert_eq!(seen, vec![0x2E, 0x2C]);
    }

    #[test]
    fn failure_flashes_everything() {
        let (mut rt, cfg) = structs();
        rt.mosfet_flags = mosfet::DISCHARGE_FET | mosfet::CHARGE_FET | mosfet::STARTUP_COMPLETE;
        rt.pack_state = 0x10;
        rt.failure_flags = failure::AFE;
        let sh = shared();
        let mut d = Display::with_shared(sh);
        d.update(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!((sh.pattern.load(Ordering::Relaxed), sh.blink.load(Ordering::Relaxed)), (0x3F, 0x3F));
        let mut b = Blinker::with_shared(sh);
        let mut seen = Vec::new();
        for _ in 0..1000 {
            if let Some(m) = b.tick(&mut Regs { rt: &mut rt, cfg: &cfg }) {
                seen.push(m);
            }
        }
        assert_eq!(seen, vec![0x3F, 0x00]);
    }

    #[test]
    fn nothing_before_startup_and_off_state_dark() {
        let (mut rt, cfg) = structs();
        let sh = shared();
        let mut d = Display::with_shared(sh);
        assert_eq!(d.update(&mut Regs { rt: &mut rt, cfg: &cfg }), None);
        rt.mosfet_flags = mosfet::STARTUP_COMPLETE;
        rt.pack_state = 0x20;
        rt.failure_flags = failure::AFE; // off state: no failure display
        d.update(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!(sh.pattern.load(Ordering::Relaxed), 0);
    }

    fn mode_b_regs(state: u8, soc: u16) -> (BmsRuntimeState, BmsConfig) {
        let (mut rt, mut cfg) = structs();
        cfg.extra_switches = switches::extra::CAP_LEDS_IDLE;
        rt.mosfet_flags = mosfet::DISCHARGE_FET | mosfet::CHARGE_FET | mosfet::STARTUP_COMPLETE;
        rt.pack_state = state;
        rt.soc_permille = soc as i16;
        (rt, cfg)
    }

    #[test]
    fn mode_b_patterns() {
        let cases: [(u8, u16, u8, (u8, u8)); 5] = [
            (0x10, 600, 0, (0x2E, 0x20)),    // idle: bar steady, RUN blinks
            (0x02, 600, 0, (0x2E, 0x02)),    // charging: bar top blinks, RUN steady
            (0x01, 100, 0, (0x28, 0x20)),    // discharging, low SOC: bar steady
            (0x10, 600, 0x04, (0x3E, 0x30)), // alarm at rest: ALM + RUN blink
            (0x02, 600, 0x02, (0x10, 0x00)), // 0x62 bit1 (protection class): ALM only
        ];
        for (state, soc, a62, want) in cases {
            let (mut rt, cfg) = mode_b_regs(state, soc);
            rt.temperature_flags = a62;
            let sh = shared();
            let mut d = Display::with_shared(sh);
            d.update(&mut Regs { rt: &mut rt, cfg: &cfg });
            let got = (sh.pattern.load(Ordering::Relaxed), sh.blink.load(Ordering::Relaxed));
            assert_eq!(got, want, "state {state:#x} soc {soc} 0x62 {a62:#x}");
        }
    }

    #[test]
    fn mode_b_off_and_uv_alm_failure_flashes() {
        let (mut rt, cfg) = mode_b_regs(state::SHUTDOWN, 600);
        let sh = shared();
        let mut d = Display::with_shared(sh);
        d.update(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!(sh.pattern.load(Ordering::Relaxed), 0);
        let (mut rt, cfg) = mode_b_regs(state::IDLE, 600);
        rt.voltage_flags = voltage::CELL_UNDER_VOLTAGE; // cell UV protection: ALM steady (V1.5D)
        d.update(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!((sh.pattern.load(Ordering::Relaxed), sh.blink.load(Ordering::Relaxed)), (0x10, 0));
        rt.failure_flags = failure::NTC;
        d.update(&mut Regs { rt: &mut rt, cfg: &cfg });
        assert_eq!((sh.pattern.load(Ordering::Relaxed), sh.blink.load(Ordering::Relaxed)), (0x3F, 0x3F));
    }
}
