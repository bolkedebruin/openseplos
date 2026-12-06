//! A task loop's fixed period, as embassy's `Ticker` keeps it, with the
//! catch-up bounded.
//!
//! `embassy_time::Ticker::next` returns at once, without yielding, for every
//! period it is behind: after a stall (a flash erase, a long pass of another
//! task on the one executor) the loop runs its missed passes back to back,
//! and what counts passes (the BMS task's 100 ms tick timers: the 48 h
//! standby, the static balancing, every protection delay; the SOC task's
//! 200 ms step) advances without the time passing. [`Cadence`] catches up at
//! most `max_behind` periods; further behind it drops the missed passes, runs
//! one at once and counts the period from there.
//!
//! - BMS task and SOC task: `max_behind` 1. A pass late by less than a
//!   period still runs (jitter), a whole period missed is dropped.
//! - 1 ms task: `max_behind` 100. Its delays count milliseconds (the 1 ms
//!   over-current check, the power button, the start-up window), and a long
//!   BMS pass or a flash page erase on the same executor delays it by a few
//!   to tens of ms: catching those up keeps its timers on time, as C's TIM2
//!   interrupt never misses one. Beyond 100 ms the button would be sampled
//!   hundreds of times at one instant (a long press seen at once), so those
//!   are dropped.
//!
//! The deadline also never lies more than one period ahead: a backward step
//! of the clock (`one_ms_task::CLOCK_BACK_STEPS`) would otherwise stall the
//! loop until the clock is back.
//!
//! The arithmetic is on plain ticks, host-tested; [`Cadence::tick`] is the
//! firmware's wait.

/// See the module docs. All values in time-driver ticks.
pub struct Cadence {
    /// The next deadline.
    next: u64,
    period: u64,
    /// Periods it may be behind and still catch up.
    max_behind: u64,
    /// Times it dropped missed passes (or re-anchored after a backward step).
    resets: u32,
}

impl Cadence {
    /// The first deadline one period after `now`, as `Ticker::every`.
    pub const fn new(now: u64, period: u64, max_behind: u64) -> Self {
        Self { next: now + period, period, max_behind, resets: 0 }
    }

    /// The deadline of the next pass at `now` (wait until it). Behind by
    /// `max_behind` periods or more, or with the deadline more than a period
    /// ahead: the next pass is now, and the count goes on from there.
    pub fn next(&mut self, now: u64) -> u64 {
        let behind = now.saturating_sub(self.next);
        let ahead = self.next.saturating_sub(now);
        if behind >= self.max_behind * self.period || ahead > self.period {
            self.next = now;
            self.resets = self.resets.wrapping_add(1);
        }
        let at = self.next;
        self.next += self.period;
        at
    }

    /// How often it dropped passes so far.
    pub fn resets(&self) -> u32 {
        self.resets
    }
}

#[cfg(feature = "hal")]
impl Cadence {
    /// Every `period` from now, catching up at most `max_behind` periods.
    pub fn every(period: embassy_time::Duration, max_behind: u64) -> Self {
        Self::new(embassy_time::Instant::now().as_ticks(), period.as_ticks(), max_behind)
    }

    /// Wait for the next pass. `Timer::at` yields once even when the
    /// deadline has passed, so a catch-up lets the other tasks run.
    /// One copy for the tasks that use it (`crate::shared::NoInline`).
    pub fn tick(&mut self) -> crate::shared::NoInline<impl core::future::Future<Output = ()> + '_> {
        crate::shared::NoInline(async move {
            let at = self.next(embassy_time::Instant::now().as_ticks());
            embassy_time::Timer::at(embassy_time::Instant::from_ticks(at)).await;
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// On time: one period apart, as a Ticker.
    #[test]
    fn on_time_like_a_ticker() {
        let mut c = Cadence::new(0, 100, 1);
        assert_eq!(c.next(0), 100);
        assert_eq!(c.next(100), 200);
        assert_eq!(c.next(250), 300, "late by less than a period: no change");
        assert_eq!(c.resets(), 0);
    }

    /// A late pass within a period runs at once and keeps the grid.
    #[test]
    fn jitter_keeps_the_grid() {
        let mut c = Cadence::new(0, 100, 1);
        assert_eq!(c.next(0), 100);
        assert_eq!(c.next(190), 200);
        assert_eq!(c.next(201), 300);
    }

    /// A stall of 1 s on a 100 ms period: a Ticker runs 10 passes back to
    /// back; this runs one at once and the next a full period later.
    #[test]
    fn a_stall_drops_the_missed_passes() {
        let mut c = Cadence::new(0, 100, 1);
        assert_eq!(c.next(0), 100);
        // The pass at 100 started, then stalled until 1100.
        assert_eq!(c.next(1100), 1100, "one pass at once");
        assert_eq!(c.next(1101), 1200, "then a full period");
        assert_eq!(c.resets(), 1);
    }

    /// The 1 ms task catches up to 100 ms of passes, beyond that drops them.
    #[test]
    fn one_ms_catches_up_to_100() {
        let mut c = Cadence::new(0, 1, 100);
        assert_eq!(c.next(0), 1);
        let mut ran = 0;
        let now = 50; // 48 ms behind the deadline at 2
        while c.next(now) <= now && ran < 1000 {
            ran += 1;
        }
        assert_eq!(ran, 49, "the passes due at 2..=50, back to back");
        assert_eq!(c.resets(), 0);
        let mut c = Cadence::new(0, 1, 100);
        assert_eq!(c.next(0), 1);
        assert_eq!(c.next(500), 500, "500 ms behind: dropped");
        assert_eq!(c.next(500), 501);
        assert_eq!(c.resets(), 1);
    }

    /// A clock that stepped back by 10 s: the next pass is now, not in 10 s.
    #[test]
    fn a_backward_step_does_not_stall() {
        let mut c = Cadence::new(10_000, 100, 1);
        assert_eq!(c.next(10_000), 10_100);
        assert_eq!(c.next(50), 50);
        assert_eq!(c.next(60), 150);
    }
}
