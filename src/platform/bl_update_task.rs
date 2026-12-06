//! The bootloader update's task (hardware only): every 100 ms the system
//! preconditions (`bl_update::SYSTEM`) and the session timeout; after a
//! commit, the write (`bl_update::channel`), one bounded step at a time.
//!
//! **Between steps** the preconditions are checked again, all of them (a
//! power-off, a Modbus reset or a stalled task stops the write; the old
//! slot stays), and the IWDG is fed, only while the task watchdog itself
//! feeds (`watchdog::FEEDING`): its period is 2.7-5.3 s (LSI 30-60 kHz,
//! `boot::start_watchdog`), one step at most one erase of 20-40 ms (or 500
//! ms before it counts as failed), so no IWDG reset can land inside a flash
//! operation, and a stall elsewhere still resets: the write then stops at
//! its next step and the feeding stops with it.
//!
//! **Pacing**: after an erase (the CPU stalls 20-40 ms, as for a config
//! page save) the task sleeps 20 ms so the 1 ms and 100 ms passes catch
//! up; after a batch of 32 half-words (~3.5-4 ms on the clone) it yields. The whole write
//! (6 erases, up to 10 KB) takes about 0.5-1 s.

use core::sync::atomic::Ordering;
use embassy_time::{Duration, Instant, Ticker, Timer};

use crate::comms::modbus::handler::SharedState;
use crate::platform::bl_update::{self, channel::{Error, State, Step}, confirm, hal, packlog, precond, CHANNEL, STAGING, SYSTEM};

#[embassy_executor::task]
pub async fn bl_update_task(state: &'static SharedState) {
    CHANNEL.with(|c| c.refresh(&bl_update::Mapped));
    log_slots();
    let mut logged = CHANNEL.with(|c| c.active()).map(|s| packlog::current(&bl_update::Mapped, s));
    // The slot that started this run, on its trial (bootloader 1.1.0):
    // confirmed once the start is good.
    let mut trial = confirm::slot_on_trial(crate::platform::boot::HANDOVER.load(Ordering::Relaxed));
    let mut ticker = Ticker::every(Duration::from_millis(100));
    let mut tick = 0u32;
    loop {
        ticker.next().await;
        tick = tick.wrapping_add(1);
        SYSTEM.store(hal::system_failing(now_ms()), Ordering::Relaxed);
        let writing = CHANNEL.with(|c| {
            c.tick();
            c.state == State::Writing
        });
        #[cfg(feature = "flash-probe")]
        let probe = !writing && crate::platform::flash_probe::PROBE.with(|p| {
            p.tick();
            p.take()
        });
        #[cfg(not(feature = "flash-probe"))]
        let probe = false;
        if probe {
            #[cfg(feature = "flash-probe")]
            crate::platform::flash_probe::hal::run(state).await;
        } else if writing {
            write(state).await;
            // A new slot starts its log with the address of its commit.
            logged = CHANNEL.with(|c| c.active()).map(|s| packlog::current(&bl_update::Mapped, s));
        } else if tick % 10 == 0 {
            confirm_slot(&mut trial, &mut logged);
            pack_log(&mut logged);
        }
    }
}

/// Once a second: the boot window's address into the pack log of the slot
/// stage 0 starts, when it changed (`packlog`: the one write into that
/// slot's record page). `logged`: the log's address as last read (None:
/// no slot to write to).
fn pack_log(logged: &mut Option<u8>) {
    // Without stage 0 no bootloader reads the log: nothing to write.
    if !CHANNEL.with(|c| c.stage0) {
        return;
    }
    let (Some(want), Some(have)) = (bl_update::log_address(), *logged) else { return };
    if want == have {
        return;
    }
    let Some(sel) = CHANNEL.with(|c| c.active()) else { return };
    crate::platform::boot::feed_watchdog();
    hal::arm_log(Some(sel));
    let r = {
        let mut f = hal::Stm32SlotFlash::new();
        packlog::append(&mut f, sel, want)
    };
    hal::arm_log(None);
    match r {
        Ok(_) => defmt::info!("bootloader pack log (slot {}): address {} (was {})", sel.index(), want, have),
        Err(e) => defmt::error!("bootloader pack log (slot {}): address {} not written: {}", sel.index(), want, e),
    }
    // Written or not, not again until the address changes once more.
    *logged = Some(want);
}

/// Once the start is good (60 s healthy, `boot::confirm_to_bootloader`):
/// the confirm mark of the slot that started this run on its trial
/// (`bl_update::confirm`), once; then the slots as stage 0 now sees them.
fn confirm_slot(trial: &mut Option<bootimage::layout::Slot>, logged: &mut Option<u8>) {
    let Some(s) = *trial else { return };
    if !crate::platform::boot::START_CONFIRMED.load(Ordering::Acquire) {
        return;
    }
    *trial = None;
    crate::platform::boot::feed_watchdog();
    hal::arm_confirm(Some(s));
    let r = {
        let mut f = hal::Stm32SlotFlash::new();
        confirm::confirm(&mut f, s)
    };
    hal::arm_confirm(None);
    match r {
        Ok(true) => defmt::info!("bootloader slot {} confirmed: this start is good", s.index()),
        Ok(false) => defmt::info!("bootloader slot {}: nothing to confirm", s.index()),
        Err(e) => defmt::error!("bootloader slot {} not confirmed: {}", s.index(), e),
    }
    CHANNEL.with(|c| c.refresh(&bl_update::Mapped));
    *logged = CHANNEL.with(|c| c.active()).map(|s| packlog::current(&bl_update::Mapped, s));
}

fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}

/// The write, to its end.
async fn write(state: &SharedState) {
    let target = CHANNEL.with(|c| c.target);
    if let Some((h, t)) = CHANNEL.with(|c| c.staged()) {
        defmt::info!("bootloader update: writing slot {} ({} bytes, version 0x{:06X})", target.map_or(0, |t| t.index()), t.len, h.version);
    }
    hal::arm(target);
    let t0 = Instant::now();
    let mut steps = 0u32;
    let step = loop {
        let system = hal::system_failing(now_ms());
        SYSTEM.store(system, Ordering::Relaxed);
        let failing = {
            let snap = state.snapshot();
            precond::failing(&snap.runtime, &snap.config, system)
        };
        if failing != 0 {
            CHANNEL.with(|c| c.stop_write(Error::Preconditions, failing));
            break Step::Failed;
        }
        crate::platform::boot::feed_watchdog();
        let s = {
            let mut flash = hal::Stm32SlotFlash::new();
            CHANNEL.with(|c| STAGING.with(|b| c.step(b, &mut flash)))
        };
        steps += 1;
        match s {
            Step::Erased => Timer::after(Duration::from_millis(20)).await,
            Step::More => embassy_futures::yield_now().await,
            Step::Done | Step::Failed => break s,
        }
    };
    hal::arm(None);
    let ms = Instant::now().saturating_duration_since(t0).as_millis() as u32;
    let (error, addr, failing) = CHANNEL.with(|c| (c.error, c.error_addr, c.failing));
    if step == Step::Done {
        defmt::info!("bootloader update: done in {} ms ({} steps); stage 0 boots the new slot next start", ms, steps);
    } else {
        defmt::error!(
            "bootloader update failed after {} ms: error {} at 0x{:08X}, preconditions 0x{:04X}; the old slot stays",
            ms, error as u16, addr, failing
        );
    }
}

/// The slots as stage 0 sees them, once at start (one line).
fn log_slots() {
    let (a, b, active) = CHANNEL.with(|c| (c.slots[0], c.slots[1], c.active()));
    let flags = |s: &bootimage::slot::SlotState| s.usable() as u8 | (s.tried as u8) << 1 | (s.confirmed as u8) << 2;
    defmt::info!(
        "bootloader slots: A seq {} flags {}, B seq {} flags {} (1 usable, 2 tried, 4 confirmed); stage 0 starts {=u8} (0 none, 1 A, 2 B)",
        a.seq(), flags(&a), b.seq(), flags(&b), active.map_or(0, |s| s.index() + 1)
    );
}
