//! The on-chip flash controller (STM32F1, RM0008 3.3.3; the registers C's
//! StdPeriph routines use): unlock, the bounded BSY wait, one page erase,
//! one half-word program. The one copy of the sequence for its four users,
//! each with its own address guard in front and its own timeouts:
//!
//! | User | What | Erase | Program |
//! |---|---|---|---|
//! | `platform::boot` | the marker page 0x0803D000 (Modbus 0x1519), read back after | 500 ms (`MARKER_ERASE_US`) | - |
//! | `config::store` | the config and calibration pages, backup then main, read back | 100 ms | 100 ms |
//! | `platform::bl_update::hal` | the Rust bootloader's inactive slot (`guard::allowed`, `ARMED`) | 500 ms | 1 ms |
//! | `platform::flash_probe` | its scratch page 0x0803C800 | 1 s | 1 ms |
//!
//! (A page erase takes 20-40 ms on an STM32F105, 16-21 ms measured on the
//! pack's clone; a half-word program 40-70 µs, 110-124 µs on the clone.)
//!
//! **No guard here**: these functions program and erase whatever address
//! they are given. Only call them behind the caller's guard.
//!
//! **Interrupts**: [`erase_page`] and [`program_half`] each mask interrupts
//! for their own operation (the wait for a free controller, the operation,
//! the wait for its end), as C's FLASH_ErasePage; nothing in between.
//! A caller may mask them for longer (`boot`: the whole erase with its
//! unlock). An erase stalls every flash read until it ends, instruction
//! fetches included; the code runs from flash all the same (an interrupt
//! handler or the vector table would stall the same: see
//! `bl_update::hal`).

use embassy_stm32::pac::FLASH;

/// The unlocked flash controller: unlocked when made, locked again when
/// dropped. Not nested: the inner drop would lock the outer one's flash.
pub struct Unlocked(());

impl Unlocked {
    pub fn new() -> Self {
        // The key sequence only when locked (a second sequence would
        // lock it until reset).
        if FLASH.cr().read().lock() {
            FLASH.keyr().write_value(0x4567_0123);
            FLASH.keyr().write_value(0xCDEF_89AB);
        }
        Unlocked(())
    }
}

impl Drop for Unlocked {
    fn drop(&mut self) {
        FLASH.cr().modify(|w| w.set_lock(true));
    }
}

/// BSY clear within about `us` microseconds (a loop of ~8 cycles per
/// read): false when it is still set.
pub fn wait(us: u32) -> bool {
    for _ in 0..crate::cycles_us(us) / 8 {
        if !FLASH.sr().read().bsy() {
            return true;
        }
    }
    false
}

/// Clear EOP and the error flags (write 1 to clear).
pub fn clear_flags() {
    FLASH.sr().write(|w| {
        w.set_eop(true);
        w.set_pgerr(true);
        w.set_wrprterr(true);
    });
}

/// How an operation ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// The operation was started (the controller was free in time).
    pub started: bool,
    /// BSY cleared within the timeout after the start.
    pub done: bool,
    /// FLASH_SR and FLASH_CR right after the operation (the probe keeps
    /// them), before the flags and PG/PER are cleared.
    pub sr: u16,
    pub cr: u16,
}

impl Status {
    /// Started, ended in time, without PGERR or WRPRTERR.
    pub fn ok(&self) -> bool {
        let sr = embassy_stm32::pac::flash::regs::Sr(self.sr as u32);
        self.started && self.done && !sr.pgerr() && !sr.wrprterr()
    }
}

/// The controller stayed busy: SR and CR as they are, nothing written.
fn not_started() -> Status {
    let (sr, cr) = (FLASH.sr().read().0 as u16, FLASH.cr().read().0 as u16);
    Status { started: false, done: false, sr, cr }
}

/// SR and CR now, then the flags cleared and PG/PER off.
fn finish(done: bool) -> Status {
    let (sr, cr) = (FLASH.sr().read().0 as u16, FLASH.cr().read().0 as u16);
    clear_flags();
    FLASH.cr().modify(|w| {
        w.set_pg(false);
        w.set_per(false);
    });
    Status { started: true, done, sr, cr }
}

/// Erase the page at `addr` (as C 0x0800C3F4), interrupts masked: wait
/// up to `timeout_us` for a free controller (else nothing is started),
/// clear the flags, PER + address + STRT, wait up to `timeout_us` for the
/// end. Needs an [`Unlocked`] controller and the caller's guard.
pub fn erase_page(addr: u32, timeout_us: u32) -> Status {
    cortex_m::interrupt::free(|_| {
        if !wait(timeout_us) {
            return not_started();
        }
        clear_flags();
        FLASH.cr().modify(|w| w.set_per(true));
        FLASH.ar().write(|w| w.set_far(addr));
        FLASH.cr().modify(|w| w.set_strt(true));
        let done = wait(timeout_us);
        finish(done)
    })
}

/// Program the half-word at `addr` (aligned), interrupts masked: wait up
/// to `timeout_us` for a free controller (else nothing is written), PG +
/// the write, wait up to `timeout_us` for the end. The flags are not
/// cleared before (as C's FLASH_ProgramHalfWord). Needs an [`Unlocked`]
/// controller and the caller's guard.
pub fn program_half(addr: u32, half: u16, timeout_us: u32) -> Status {
    cortex_m::interrupt::free(|_| {
        if !wait(timeout_us) {
            return not_started();
        }
        FLASH.cr().modify(|w| w.set_pg(true));
        // SAFETY: an aligned half-word of the on-chip flash that the
        // caller's guard admitted, programmed with PG set.
        unsafe { (addr as *mut u16).write_volatile(half) };
        let done = wait(timeout_us);
        finish(done)
    })
}
