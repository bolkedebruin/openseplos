//! The hardware side of the bootloader update: the flash controller behind
//! the second address guard, the MCU's identity, the system preconditions.
//!
//! **Flash routine from flash, not RAM.** An erase stalls every flash
//! read, instruction fetches included, until it ends (RM0008 3.3.3, 20-40
//! ms a page; 16-21 ms measured on the pack's clone), a half-word program
//! for 40-70 µs (110-124 µs measured on the clone). Running the routine from
//! RAM would let the CPU poll BSY meanwhile, but nothing useful could run:
//! interrupts are masked around each operation anyway (as C's
//! FLASH_ErasePage, and `config::store`), and every handler and the vector
//! table are in flash, so an interrupt would stall the same. The latency is
//! the operation's in both cases; RAM code would add a linker section and
//! code to keep in sync for nothing. Interrupts are masked for one
//! operation at a time: one erase (the CPU stalls through it regardless),
//! or one half-word.

use core::sync::atomic::{AtomicU8, Ordering};

use bootimage::layout::Slot;

use super::guard::{self, FlashView, SlotFlash};
use super::precond::bit;

/// The slot a running write job may touch (`Slot::index`), [`NONE`]
/// outside a job: the second guard checks every erase and program against
/// it (and the same window rules, `guard`).
pub static ARMED: AtomicU8 = AtomicU8::new(NONE);
pub const NONE: u8 = 0xFF;

/// The slot whose pack log an append may touch (`packlog`), [`NONE`]
/// outside an append: the third guard's second layer.
pub static ARMED_LOG: AtomicU8 = AtomicU8::new(NONE);

pub fn arm_log(selected: Option<Slot>) {
    ARMED_LOG.store(selected.map_or(NONE, |s| s.index()), Ordering::SeqCst);
}

/// The slot whose confirm mark the application may program (`confirm`),
/// [`NONE`] otherwise: that guard's second layer.
pub static ARMED_CONFIRM: AtomicU8 = AtomicU8::new(NONE);

pub fn arm_confirm(slot: Option<Slot>) {
    ARMED_CONFIRM.store(slot.map_or(NONE, |s| s.index()), Ordering::SeqCst);
}

pub fn arm(target: Option<Slot>) {
    ARMED.store(target.map_or(NONE, |s| s.index()), Ordering::SeqCst);
}

fn armed() -> Option<Slot> {
    Slot::from_index(ARMED.load(Ordering::SeqCst))
}

/// DBGMCU_IDCODE, CPUID and the flash size register (F_SIZE, KB) into
/// `bl_update::IDCODE` / `CPUID` / `FLASH_KB`, once at start, for
/// `bootimage::mcu_ok`. (A genuine STM32F1 reads IDCODE 0 without a
/// debugger; the development pack's clone 0x21040418, CPUID 0x410FC241, 256 KB.)
pub fn read_ids() {
    const DBGMCU_IDCODE: *const u32 = 0xE004_2000 as *const u32;
    const SCB_CPUID: *const u32 = 0xE000_ED00 as *const u32;
    const F_SIZE: *const u16 = 0x1FFF_F7E0 as *const u16;
    // SAFETY: two read-only core registers and the device signature in
    // the system memory.
    let (idcode, cpuid, kb) = unsafe { (DBGMCU_IDCODE.read_volatile(), SCB_CPUID.read_volatile(), F_SIZE.read_volatile()) };
    super::IDCODE.store(idcode, Ordering::Relaxed);
    super::CPUID.store(cpuid, Ordering::Relaxed);
    super::FLASH_KB.store(kb, Ordering::Relaxed);
}

/// The system preconditions failing now (`precond::SYSTEM_BITS`).
pub fn system_failing(now_ms: u32) -> u16 {
    use crate::platform::{boot, pins, watchdog};
    let mut f = 0;
    if boot::SAFE_MODE.load(Ordering::Relaxed) {
        f |= bit::SAFE_MODE;
    }
    if crate::power::shutdown::POWER_OFF.load(Ordering::Relaxed) {
        f |= bit::POWER_OFF;
    }
    if crate::comms::modbus::handler::SAVE_AND_RESET.load(Ordering::Relaxed) {
        f |= bit::RESET;
    }
    if crate::comms::modbus::bus::update_in_progress(now_ms) {
        f |= bit::BUS_UPDATE;
    }
    // What the MCU drives on PE9 (ODR), not the pin level.
    let pe9 = pins::POWER_HOLD;
    if embassy_stm32::pac::GPIOE.odr().read().0 & pe9.mask() == 0 {
        f |= bit::POWER_HOLD;
    }
    if !watchdog::FEEDING.load(Ordering::Relaxed) {
        f |= bit::WATCHDOG;
    }
    f
}

/// The on-chip flash for the update (`platform::flash`). Unlocked while
/// it exists.
pub struct Stm32SlotFlash(crate::platform::flash::Unlocked);

impl Stm32SlotFlash {
    pub fn new() -> Self {
        Stm32SlotFlash(crate::platform::flash::Unlocked::new())
    }
}

/// An erase may take 40 ms on an STM32F105 (DS 5.3.9); the clone's is not
/// known, so 500 ms before it counts as failed.
const ERASE_US: u32 = 500_000;
const PROGRAM_US: u32 = 1_000;

impl FlashView for Stm32SlotFlash {
    fn bytes(&self, addr: u32, len: usize) -> &[u8] {
        super::Mapped.bytes(addr, len)
    }
}

impl SlotFlash for Stm32SlotFlash {
    fn erase(&mut self, page: u32) -> bool {
        // Second guard: only inside a job, only its window.
        match armed() {
            Some(t) if guard::erase_allowed(t, page) => {}
            _ => return false,
        }
        crate::platform::flash::erase_page(page, ERASE_US).ok()
    }

    fn program(&mut self, addr: u32, half: u16) -> bool {
        match armed() {
            Some(t) if guard::program_allowed(t, addr) => {}
            _ => return false,
        }
        program_half(addr, half)
    }
}

/// Program one half-word, interrupts masked. Only after a guard.
fn program_half(addr: u32, half: u16) -> bool {
    crate::platform::flash::program_half(addr, half, PROGRAM_US).ok()
}

/// A pack-log append: only into the armed slot's log area, only onto an
/// erased half-word (`packlog`); never an erase.
impl super::packlog::LogFlash for Stm32SlotFlash {
    fn program_log(&mut self, addr: u32, half: u16) -> bool {
        match Slot::from_index(ARMED_LOG.load(Ordering::SeqCst)) {
            Some(s) if super::packlog::allowed(s, addr) => {}
            _ => return false,
        }
        let b = super::Mapped.bytes(addr, 2);
        if u16::from_le_bytes([b[0], b[1]]) != 0xFFFF {
            return false;
        }
        program_half(addr, half)
    }
}

/// The slot's confirm mark (`confirm`): only the armed slot's, only onto
/// an erased half-word; never an erase.
impl super::confirm::ConfirmFlash for Stm32SlotFlash {
    fn program_confirm(&mut self, addr: u32, half: u16) -> bool {
        match Slot::from_index(ARMED_CONFIRM.load(Ordering::SeqCst)) {
            Some(s) if super::confirm::allowed(s, addr) => {}
            _ => return false,
        }
        let b = super::Mapped.bytes(addr, 2);
        if u16::from_le_bytes([b[0], b[1]]) != 0xFFFF {
            return false;
        }
        program_half(addr, half)
    }
}

/// The stage-0 install's variant while it runs (`Variant as u8`), [`NONE`]
/// otherwise: the second layer of the install's guard.
#[cfg(feature = "stage0-install")]
static ARMED_INSTALL: AtomicU8 = AtomicU8::new(NONE);

/// The stage-0 install's flash: only what `bootimage::install::allowed`
/// admits for the armed variant, with the flash as it is; never an erase.
/// Armed while it exists.
#[cfg(feature = "stage0-install")]
pub struct InstallFlash(Stm32SlotFlash);

#[cfg(feature = "stage0-install")]
impl InstallFlash {
    pub fn arm(v: bootimage::install::Variant) -> Self {
        ARMED_INSTALL.store(v as u8, Ordering::SeqCst);
        InstallFlash(Stm32SlotFlash::new())
    }
}

#[cfg(feature = "stage0-install")]
impl Drop for InstallFlash {
    fn drop(&mut self) {
        ARMED_INSTALL.store(NONE, Ordering::SeqCst);
    }
}

#[cfg(feature = "stage0-install")]
impl bootimage::session::Flash for InstallFlash {
    fn bytes(&self, addr: u32, len: usize) -> &[u8] {
        super::Mapped.bytes(addr, len)
    }
    fn erase(&mut self, _: u32) -> bool {
        false
    }
    fn program(&mut self, _: u32, _: &[u8]) -> bool {
        false
    }
}

#[cfg(feature = "stage0-install")]
impl bootimage::install::Program for InstallFlash {
    fn program_half(&mut self, addr: u32, half: u16) -> bool {
        use bootimage::install::{allowed, Variant, Write};
        let v = match ARMED_INSTALL.load(Ordering::SeqCst) {
            1 => Variant::Window,
            2 => Variant::Stock,
            _ => return false,
        };
        let b = super::Mapped.bytes(addr & !1, 2);
        if !allowed(v, &Write { addr, value: half }, u16::from_le_bytes([b[0], b[1]])) {
            return false;
        }
        program_half(addr, half)
    }
}

/// The end of this application's image in flash (the `.data` load image
/// is its last part): the stage-0 install's record, the flash probe's
/// check that the image stays below its page.
pub fn app_end() -> u32 {
    extern "C" {
        static __sidata: u32;
        static __sdata: u32;
        static __edata: u32;
    }
    // Linker symbols: only their addresses are used.
    let (li, s, e) = (core::ptr::addr_of!(__sidata) as u32, core::ptr::addr_of!(__sdata) as u32, core::ptr::addr_of!(__edata) as u32);
    li + (e - s)
}
