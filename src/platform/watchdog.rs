//! Task-level watchdog: the independent watchdog (IWDG, ~4 s, started in
//! `boot::start_watchdog`) is fed only while every supervised task keeps
//! checking in.
//!
//! Not in C: V1.43l never uses the IWDG, and its window-watchdog scheme
//! (IRQ0 handler 0x08015340: refresh only while an alive flag is set, or a
//! flash write is in progress) is never started, so a hang in C stays a
//! hang. See IMPROVEMENTS.md #15. Same idea here: supervision, with flash
//! operations short enough (page erase ~20-40 ms) to need no exception.
//!
//! Each supervised task calls [`alive`] once per loop. The feeder (the EEPROM
//! task, every 100 ms) checks every [`WINDOW_MS`] that all of them did; if
//! one did not, it stops feeding (and writes a config page still waiting
//! for its save interval, `config::runtime::flush_pending`) and the IWDG
//! resets the MCU 4 s later. The
//! reset is counted by `boot::check_at_boot`, so a firmware that keeps
//! stalling ends in safe mode.
//!
//! Supervised: the tasks the protection depends on, which all loop every
//! 1-200 ms (the power-key task sets the start-up flag the fault evaluation
//! waits for), and CAN (it never waits for a mailbox: with no inverter
//! acknowledging it skips frames, so a silent bus does not stop it; while
//! CAN2 waits for an idle bus at start it keeps checking in, so a stuck bus
//! means no CAN, not resets). Not supervised: Modbus and the LCD (they wait
//! for requests; their reply writes have a 500 ms timeout).

use core::sync::atomic::{AtomicU32, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Task {
    Afe = 0,
    FuelGauge = 1,
    Adc = 2,
    Bms = 3,
    Soc = 4,
    OneMs = 5,
    Can = 6,
}

pub const TASKS: [Task; 7] =
    [Task::Afe, Task::FuelGauge, Task::Adc, Task::Bms, Task::Soc, Task::OneMs, Task::Can];
/// All supervised tasks.
pub const REQUIRED: u32 = (1 << TASKS.len()) - 1;
/// Every task must check in at least once per window.
pub const WINDOW_MS: u32 = 2_000;
/// Feed unconditionally while the tasks start (AFE init, first reads).
pub const STARTUP_GRACE_MS: u32 = 10_000;

static SEEN: AtomicU32 = AtomicU32::new(0);

/// The feeder's last decision (true: it fed the IWDG). The bootloader
/// update writes only while it holds (`bl_update::precond`): with a task
/// stalled, the IWDG resets within seconds.
pub static FEEDING: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Called by a supervised task once per loop.
pub fn alive(task: Task) {
    SEEN.fetch_or(1 << task as u8, Ordering::Relaxed);
}

/// Decides whether to feed. Pure logic, driven by the feeder's clock.
pub struct Supervisor {
    uptime_ms: u32,
    since_check_ms: u32,
    healthy: bool,
    /// Time since the last window in which a task missed (or since start).
    clean_ms: u32,
}

impl Supervisor {
    pub const fn new() -> Self {
        Self { uptime_ms: 0, since_check_ms: 0, healthy: true, clean_ms: 0 }
    }

    /// Call every `dt_ms` with the check-ins taken since the last call
    /// window (`take_seen`). Returns `(feed, missing)`: whether to feed the
    /// IWDG now, and the task bits that missed the last window (0 = none).
    pub fn tick(&mut self, dt_ms: u32, take_seen: impl FnOnce() -> u32) -> (bool, u32) {
        self.uptime_ms = self.uptime_ms.saturating_add(dt_ms);
        self.since_check_ms += dt_ms;
        self.clean_ms = self.clean_ms.saturating_add(dt_ms);
        let mut missing = 0;
        if self.since_check_ms >= WINDOW_MS {
            self.since_check_ms = 0;
            missing = REQUIRED & !take_seen();
            if missing != 0 {
                self.clean_ms = 0;
            }
            if self.uptime_ms > STARTUP_GRACE_MS {
                self.healthy = missing == 0;
            }
        }
        (self.uptime_ms <= STARTUP_GRACE_MS || self.healthy, missing)
    }

    /// The start is good (`boot::mark_good`, `boot::confirm_to_bootloader`):
    /// `healthy_after_ms` of uptime, and no task missed in the last two
    /// windows. Without the second part, a task that stalled just before
    /// the mark was found only at the next window and the IWDG reset came
    /// after the mark: a start that stalls the same way every time counted
    /// as good, and never reached safe mode. A stall that starts within
    /// the last two windows started after `healthy_after_ms` of good
    /// running anyway.
    pub fn start_is_good(&self, healthy_after_ms: u32) -> bool {
        self.uptime_ms >= healthy_after_ms && self.clean_ms >= 2 * WINDOW_MS
    }
}

/// Take (and clear) the check-ins of the window.
pub fn take_seen() -> u32 {
    SEEN.swap(0, Ordering::Relaxed)
}

/// Names of the tasks in `bits`, for the log.
pub fn names(bits: u32) -> impl Iterator<Item = &'static str> {
    TASKS.iter().filter(move |t| bits & (1 << **t as u8) != 0).map(|t| match t {
        Task::Afe => "afe",
        Task::FuelGauge => "fuel_gauge",
        Task::Adc => "adc",
        Task::Bms => "bms",
        Task::Soc => "soc",
        Task::OneMs => "one_ms",
        Task::Can => "can",
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Run `ms` in 100 ms steps with `seen` check-ins per window; returns the
    /// last feed decision and every task that missed a window.
    fn run(s: &mut Supervisor, ms: u32, seen: u32) -> (bool, u32) {
        let (mut feed, mut missing) = (true, 0);
        for _ in 0..ms / 100 {
            let (f, m) = s.tick(100, || seen);
            feed = f;
            missing |= m;
        }
        (feed, missing)
    }

    #[test]
    fn feeds_while_all_tasks_check_in() {
        let mut s = Supervisor::new();
        assert_eq!(run(&mut s, 60_000, REQUIRED), (true, 0));
    }

    #[test]
    fn stops_feeding_when_a_task_stalls() {
        let mut s = Supervisor::new();
        run(&mut s, 20_000, REQUIRED);
        let stalled = REQUIRED & !(1 << Task::Bms as u8);
        let (feed, missing) = run(&mut s, WINDOW_MS, stalled);
        assert!(!feed);
        assert_eq!(missing, 1 << Task::Bms as u8);
        assert_eq!(names(missing).collect::<Vec<_>>(), ["bms"]);
    }

    #[test]
    fn grace_period_at_startup() {
        let mut s = Supervisor::new();
        // Nothing checked in yet, but within the grace period: keep feeding.
        let (feed, _) = run(&mut s, STARTUP_GRACE_MS, 0);
        assert!(feed);
        // After it, a silent task stops the feeding.
        let (feed, _) = run(&mut s, WINDOW_MS * 2, 0);
        assert!(!feed);
    }

    #[test]
    fn a_start_is_good_only_with_the_tasks_checking_in() {
        let mut s = Supervisor::new();
        run(&mut s, 60_000, REQUIRED);
        assert!(s.start_is_good(60_000));
        // A task stalls just before the mark: not good, and the feeding stops.
        let mut s = Supervisor::new();
        run(&mut s, 59_000, REQUIRED);
        let (feed, _) = run(&mut s, 4 * WINDOW_MS, REQUIRED & !(1 << Task::Soc as u8));
        assert!(!feed);
        assert!(!s.start_is_good(60_000));
        // Not before the uptime either.
        let mut s = Supervisor::new();
        run(&mut s, 30_000, REQUIRED);
        assert!(!s.start_is_good(60_000));
        // A miss earlier on that recovered: good once two windows are clean.
        let mut s = Supervisor::new();
        run(&mut s, 58_000, REQUIRED);
        run(&mut s, WINDOW_MS, 0);
        run(&mut s, WINDOW_MS, REQUIRED);
        assert!(!s.start_is_good(60_000));
        run(&mut s, WINDOW_MS, REQUIRED);
        assert!(s.start_is_good(60_000));
    }

    #[test]
    fn recovers_if_the_task_comes_back_before_the_reset() {
        let mut s = Supervisor::new();
        run(&mut s, 20_000, REQUIRED);
        run(&mut s, WINDOW_MS, 0);
        assert_eq!(run(&mut s, WINDOW_MS, REQUIRED), (true, 0));
    }
}
