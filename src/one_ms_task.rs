//! The 1 ms task (hardware only): start-up window, power button, external
//! switch, the 1 ms over-current check and the LED blinker. The 100 ms work
//! is `bms_task`.

use core::sync::atomic::Ordering;
use embassy_stm32::gpio::Input;
use embassy_time::Duration;

use crate::config::status_bits::misc::KEY_AT_STARTUP;
use crate::power::key::{raise_request, Keys, PowerKey};
use crate::config::types::{BmsConfig, BmsRuntimeState};
use crate::shared::Shared;

/// The 1 ms task: C's 1 ms work, from its main loop (0x08014224) and the
/// TIM2 interrupt (0x08014C08):
/// - the start-up window, the power button and the external switch
///   (`power::key`);
/// - after the first good AFE read, the 1 ms over-current check
///   (`protection::fast_oc`) and the LED blinker (`outputs::led`).
///
/// It also logs the switch inputs' levels.
#[embassy_executor::task]
pub async fn one_ms_task(
    button: Input<'static>,
    external_switch: Input<'static>,
    activation: Input<'static>,
    runtime: &'static Shared<BmsRuntimeState>,
    config: &'static Shared<BmsConfig>,
) {
    let mut key = PowerKey::new();
    // The 1 ms secondary over-current check (C 0x0801189C from the TIM2
    // interrupt 0x08014C08) and the LED blinker (C 0x08019B3C, right after
    // it in 0x08014014), both after the first good AFE read as C.
    let mut fast_oc = crate::protection::fast_oc::FastOc::new();
    let mut blinker = crate::outputs::led::Blinker::new();
    let mut inputs = InputLog::new();
    let mut requests = RequestLog::default();
    // Catches up to 100 ms of missed passes (a long BMS pass, a flash
    // erase), so the ms delays stay on time as with C's TIM2 interrupt;
    // further behind they are dropped (`platform::cadence`).
    let mut ticker = crate::platform::cadence::Cadence::every(Duration::from_millis(1), 100);
    let mut clock = ClockWatch::new();
    loop {
        ticker.tick().await;
        crate::platform::watchdog::alive(crate::platform::watchdog::Task::OneMs);
        clock.check();
        let keys = Keys { button_pressed: button.is_low(), switch_on: external_switch.is_low(), activation: activation.is_low() };
        inputs.log(&keys);
        // cfg+0xDA bit2 "External switch control" (read only).
        let function_switches = config.with(|c| c.function_switches);
        runtime.with(|rt| power_inputs(rt, &mut key, keys, function_switches, &mut requests));
        if crate::measure::afe::READY.load(Ordering::Acquire) {
            runtime.with(|rt| config.with(|cfg| fast_checks(rt, cfg, &mut fast_oc, &mut blinker)));
        }
    }
}

/// The time driver's clock stepped back (`now()` earlier than a reading
/// before it), counted since the start. On 2026-12-02 the development pack (build
/// 703b6d2) panicked once in `Instant::duration_since` ("unwrap failed:
/// self.ticks.checked_sub(earlier.ticks)") after 693 s: a backward step.
/// Every subtraction is saturating now; this finds out how often and by
/// how much, with TIM4's state at that moment, in the log.
pub static CLOCK_BACK_STEPS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

struct ClockWatch {
    last: u64,
}

impl ClockWatch {
    fn new() -> Self {
        ClockWatch { last: embassy_time::Instant::now().as_ticks() }
    }

    /// Once a millisecond: a backward step is logged with its size and
    /// TIM4's CNT and SR (UIF, CC1IF); at most the first 20 a run.
    fn check(&mut self) {
        let now = embassy_time::Instant::now().as_ticks();
        if now < self.last {
            let n = CLOCK_BACK_STEPS.fetch_add(1, Ordering::Relaxed) + 1;
            if n <= 20 {
                let tim = embassy_stm32::pac::TIM4;
                let (cnt, sr) = (tim.cnt().read().cnt(), tim.sr().read().0);
                defmt::warn!("clock stepped back by {} ticks (now {}, before {}), TIM4 CNT {=u16:04x} SR {=u32:04x}, event {}", self.last - now, now, self.last, cnt, sr, n);
            }
        }
        self.last = now;
    }
}

/// The start-up window, the power button and the external switch
/// (`power::key`), on runtime bytes 0x67, 0xDD and 0x60 (see the spawn
/// site): the button's long press and the switch's off request go to the
/// BMS task through `key::REQUEST` and `key::EXTERNAL_OFF`.
fn power_inputs(rt: &mut BmsRuntimeState, key: &mut PowerKey, keys: Keys, function_switches: u8, requests: &mut RequestLog) {
    let (mut mosfet, mut misc, mut state) = (rt.mosfet_flags, rt.misc_flags, rt.pack_state);
    let before = (mosfet, misc, state);
    let held = key.tick(keys, function_switches, &mut mosfet, &mut misc, &mut state);
    if held {
        raise_request();
    }
    requests.long_press(held, state);
    // The external switch (C 0x0800E7E0, right after the button).
    let off = key.external_switch_tick(!keys.switch_on, function_switches, mosfet, rt.parallel_role);
    if off {
        crate::power::key::EXTERNAL_OFF.store(true, Ordering::Release);
    }
    requests.external_switch(off, keys.switch_on, state);
    if let Some(mask) = key.take_led() {
        crate::outputs::led::set(mask);
    }
    if (mosfet, misc, state) != before {
        (rt.mosfet_flags, rt.misc_flags, rt.pack_state) = (mosfet, misc, state);
        defmt::info!("Start-up complete (button at power-up: {}, state {=u8:#x})", misc & KEY_AT_STARTUP != 0, state);
    }
}

/// The 1 ms over-current check (runtime 0x64 bits 2/5, 0x67 bits 0-2, see
/// the spawn site; its pin actions at once) and the LED blinker.
fn fast_checks(
    rt: &mut BmsRuntimeState,
    cfg: &BmsConfig,
    fast_oc: &mut crate::protection::fast_oc::FastOc,
    blinker: &mut crate::outputs::led::Blinker,
) {
    let mut r = crate::alarms::Regs { rt, cfg };
    let act = fast_oc.tick(&mut r);
    crate::protection::fast_oc::apply(act);
    if let Some(mask) = blinker.tick(&mut r) {
        crate::outputs::led::set(mask);
    }
}

/// The inputs' levels in the log: at start-up, then every change that holds
/// for 50 ms (at most 64 lines a start: the inputs are floating). PE8 is the
/// power button, PE10 the external switch, PE11 the activation input
/// (`platform::pins`).
struct InputLog {
    level: [bool; 3],
    ms: [u8; 3],
    logged: [Option<bool>; 3],
    lines: u8,
}

impl InputLog {
    /// Per input: its name and the words for its level, low / high.
    const NAMES: [(&'static str, &'static str, &'static str); 3] = [
        ("power button (PE8)", "pressed", "released"),
        ("external switch (PE10)", "on", "off"),
        ("activation (PE11)", "active", "released"),
    ];

    fn new() -> Self {
        Self { level: [false; 3], ms: [0; 3], logged: [None; 3], lines: 0 }
    }

    fn log(&mut self, keys: &Keys) {
        for (i, low) in [keys.button_pressed, keys.switch_on, keys.activation].into_iter().enumerate() {
            if low != self.level[i] {
                self.level[i] = low;
                self.ms[i] = 0;
            } else if self.ms[i] < 50 {
                self.ms[i] += 1;
                if self.ms[i] == 50 && self.logged[i] != Some(low) && self.lines < 64 {
                    self.logged[i] = Some(low);
                    self.lines += 1;
                    let (name, when_low, when_high) = Self::NAMES[i];
                    defmt::info!("input {}: {}", name, if low { when_low } else { when_high });
                }
            }
        }
    }
}

/// The long press and the switch-off request in the log, once each time
/// they start.
#[derive(Default)]
struct RequestLog {
    long_press: bool,
    external_off: bool,
}

impl RequestLog {
    fn long_press(&mut self, held: bool, state: u8) {
        if held != self.long_press {
            self.long_press = held;
            if held {
                defmt::info!("power button held 2.5 s: power-off request (state {=u8:#x})", state);
            }
        }
    }

    /// `off`: the switch asks to switch off; `switch_on`: it is on again.
    fn external_switch(&mut self, off: bool, switch_on: bool, state: u8) {
        if off {
            if !self.external_off {
                self.external_off = true;
                defmt::info!("external switch off (PE10 high 1.5 s): switch-off request (state {=u8:#x})", state);
            }
        } else if switch_on {
            self.external_off = false;
        }
    }
}
