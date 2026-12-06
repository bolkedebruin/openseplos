//! Stage 0 (DESIGN.md): 0x08001C2C, after the boot window, written once.
//!
//! Entered by falling through the window's zeroed `pop {r4, pc}` and its
//! literal pool, on the Seplos bootloader's stack with the window's frame
//! {r4, lr} on top, after the Seplos start-up (clocks, SysTick, outputs,
//! UART4). That happens when the Seplos bootloader would otherwise go to
//! download mode: marker word 0 is not "BOOT" (the Rust bootloader is
//! active, or an application erased the marker).
//!
//! 1. Check both slots (`bootimage::slot::verdict`: commit record, CRC-32
//!    of the image, header, vectors, a failed trial) and pick the newest
//!    usable one; after three bootloader faults in a row (BKP DR39) the
//!    other one, after six none.
//! 2. A slot never started before is marked "tried" first (one half-word);
//!    then it runs (MSP and reset vector from its table, VTOR = its base).
//! 3. No slot: the application, if its record (marker page +0x20) and CRC
//!    check out, with the Seplos contract (deinit 0x080002D8, 16 bytes
//!    popped from its stack).
//! 4. Neither: back into the Seplos bootloader's main loop, exactly as the
//!    window's `pop {r4, pc}` would have: Seplos download mode.
#![no_std]
#![no_main]

use bootimage::layout::{Slot, APP_BASE, SLOT_SIZE};
use bootimage::session::{self, Flash};
use bootimage::slot::{self, REC_TRIAL};
use bootimage::{bkp, crc};

core::arch::global_asm!(
    r#"
    .section .stage0_entry, "ax"
    .global stage0_entry
    .type stage0_entry, %function
    .thumb_func
stage0_entry:
    cpsid i
    bl stage0_main
    cpsie i
    pop {{r4, pc}}
"#
);

/// The Seplos bootloader's pre-jump deinit (0x080002D8), Thumb.
const SEPLOS_DEINIT: usize = 0x0800_02D9;
const RCC_APB1ENR: u32 = 0x4002_101C;
const FLASH_KEYR: u32 = 0x4002_2004;
const FLASH_SR: u32 = 0x4002_200C;
const FLASH_CR: u32 = 0x4002_2010;
const SCB_VTOR: u32 = 0xE000_ED08;
const IWDG: u32 = 0x4000_3000;

fn rd(a: u32) -> u32 {
    // SAFETY: a register or flash word.
    unsafe { (a as *const u32).read_volatile() }
}

fn wr(a: u32, v: u32) {
    // SAFETY: a register.
    unsafe { (a as *mut u32).write_volatile(v) }
}

fn rd16(a: u32) -> u16 {
    // SAFETY: flash.
    unsafe { (a as *const u16).read_volatile() }
}

/// Read-only flash.
struct RoFlash;

impl Flash for RoFlash {
    fn bytes(&self, addr: u32, len: usize) -> &[u8] {
        // SAFETY: memory-mapped flash.
        unsafe { core::slice::from_raw_parts(addr as *const u8, len) }
    }
    fn erase(&mut self, _: u32) -> bool {
        false
    }
    fn program(&mut self, _: u32, _: &[u8]) -> bool {
        false
    }
}

/// The slot's sequence number if it is usable.
fn usable(s: Slot) -> Option<u32> {
    let f = RoFlash;
    slot::verdict(s, f.bytes(s.record(), 0x24), f.bytes(s.base(), SLOT_SIZE as usize), crc::crc32).ok().map(|c| c.seq)
}

/// Program the trial mark (0x0000 into an erased half-word); true when it
/// no longer reads erased.
fn mark_tried(addr: u32) -> bool {
    if rd(FLASH_CR) & (1 << 7) != 0 {
        wr(FLASH_KEYR, 0x4567_0123);
        wr(FLASH_KEYR, 0xCDEF_89AB);
    }
    wr(FLASH_SR, 0x34); // EOP, WRPRTERR, PGERR
    wr(FLASH_CR, 1); // PG
    // SAFETY: a half-word of the record page, PG set.
    unsafe { (addr as *mut u16).write_volatile(slot::TRIAL_MARK) };
    let mut n = 0u32;
    while rd(FLASH_SR) & 1 != 0 && n < 0x10_0000 {
        n += 1;
    }
    wr(FLASH_CR, 1 << 7); // LOCK
    rd16(addr) != 0xFFFF
}

#[no_mangle]
pub extern "C" fn stage0_main() {
    let (a, b) = (usable(Slot::A), usable(Slot::B));
    // Bootloader faults since its last good start (its fault handler counts).
    wr(RCC_APB1ENR, rd(RCC_APB1ENR) | (1 << 27) | (1 << 28)); // BKP, PWR
    let faults = bkp::bl_faults(rd(bkp::dr(bkp::DR_BL_FAULTS)) as u16);
    let pick = match slot::choose(a, b) {
        Some(s) if faults < bkp::MAX_BL_FAULTS => Some(s),
        Some(s) if faults < 2 * bkp::MAX_BL_FAULTS && [a, b][s.other().index() as usize].is_some() => Some(s.other()),
        _ => None,
    };
    if let Some(s) = pick {
        let trial = s.record() + REC_TRIAL;
        let first = rd16(trial) == 0xFFFF;
        if !first || mark_tried(trial) {
            if first {
                // The trial start: a hang anywhere in the new slot resets
                // (IWDG /256, RLR at its reset value 0xFFF: 26 s, 17-35 s),
                // and the next start skips the slot. A slot bootloader
                // feeds it from here (1.1.0 starts it the same way).
                wr(IWDG, 0x5555);
                wr(IWDG + 4, 6);
                wr(IWDG, 0xCCCC);
            }
            wr(SCB_VTOR, s.base());
            // SAFETY: slot::verdict checked its image and vector table.
            unsafe { jump(s.base(), false) }
        }
    }
    if session::app_valid(&RoFlash, crc::crc32).is_some() {
        // SAFETY: the Seplos bootloader's own function, AAPCS.
        let deinit: extern "C" fn() = unsafe { core::mem::transmute(SEPLOS_DEINIT) };
        deinit();
        // SAFETY: the record and CRC checked the image and its vectors.
        unsafe { jump(APP_BASE, true) }
    }
}

/// MSP and the reset vector from `base`; `pop16`: the Seplos jump's 16-byte pop.
unsafe fn jump(base: u32, pop16: bool) -> ! {
    let (sp, pc) = (rd(base), rd(base + 4));
    // SAFETY: the caller checked the vector table.
    unsafe {
        if pop16 {
            core::arch::asm!("msr msp, r0", "ldmia sp!, {{r4, r5, r6, lr}}", "bx r1", in("r0") sp, in("r1") pc, options(noreturn))
        } else {
            core::arch::asm!("msr msp, r0", "bx r1", in("r0") sp, in("r1") pc, options(noreturn))
        }
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    // The tools check the linked stage 0 has no panic path; were it
    // reached, the SYSRESETREQ retries through the Seplos bootloader.
    wr(0xE000_ED0C, 0x05FA_0004);
    loop {}
}
