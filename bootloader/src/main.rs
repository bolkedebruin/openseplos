//! The OpenSeplos bootloader, run from a slot by stage 0 (DESIGN.md).
//!
//! Every start: the independent watchdog when something will feed it
//! (`bkp::watchdog_at_start`: the slot's trial, an application that feeds
//! it, download mode), the outputs safe and the power hold on (as the
//! Seplos bootloader), the 48 MHz clock, UART4 at 19200. Then:
//!
//! 1. No valid application (no [`AppRecord`] in the marker page, i.e. an
//!    application asked for an update with Modbus 0x1519, or its CRC or
//!    vectors are wrong): download mode, open listening.
//! 2. An application that confirms its starts has [`bkp::MAX_FAILED_STARTS`]
//!    (6) unconfirmed starts in a row (OpenSeplos: 3 normal, then 3 in its
//!    own safe mode): download mode, addressed listening (silent on a
//!    shared bus until an RFL for this pack).
//! 3. A power-on or reset-pin start: the boot window, 1 s of addressed
//!    listening; an RFL for this pack keeps it in download mode.
//! 4. Start the application with the Seplos contract: PRIMASK set, SysTick
//!    running, the 48 MHz PLL, 16 bytes popped from its initial stack.
//!
//! Download mode ends with a WFG that checks out (the application starts)
//! or 60 s without a frame for us: the application again if no write was
//! started and it checks out (its record, or the copy in BKP after an
//! application erased the marker page), else power off as the Seplos
//! bootloader.
//!
//! Confirming the slot (1.1.0, `bootimage::slot`): only after a download
//! this bootloader wrote and checked (its update path works); otherwise
//! the application it starts on the slot's trial confirms it after 60 s
//! healthy (`bkp::HANDOFF_TRIAL`). Its fault count (DR39: faults, and hangs
//! its watchdog ended) is cleared only when it starts the application.
//! Interrupts stay masked throughout; nothing is interrupt driven.
#![no_std]
#![no_main]

mod hw;

use bootimage::app::{self, AppRecord};
use bootimage::layout::{Slot, APP_BASE, APP_RECORD, FLASH_BASE, PAGE_SIZE};
use bootimage::session::{self, EnterBootMatcher, Flash, Listen, Outcome, Session};
use bootimage::slot::{self as slots, CONFIRM_MARK, REC_CONFIRM, REC_PACK_LOG};
use bootimage::{bkp, crc, frame, pack, BOARD_ID};

include!(concat!(env!("OUT_DIR"), "/consts.rs"));

/// The boot window after a power-on or pin reset.
const WINDOW_MS: u32 = 1000;
/// Download mode without a frame for us this long: power off (the Seplos
/// bootloader's 60 s, 0x08000390).
const IDLE_MS: u32 = 60_000;
/// A frame that stops arriving for this long is dropped.
const FRAME_GAP_MS: u32 = 100;

core::arch::global_asm!(
    r#"
    .section .osbl_vectors, "a"
    .global OSBL_VECTORS
OSBL_VECTORS:
    .word _stack_top
    .word osbl_reset
    .word osbl_fault        /* NMI */
    .word osbl_fault        /* HardFault */
    .word osbl_fault        /* MemManage */
    .word osbl_fault        /* BusFault */
    .word osbl_fault        /* UsageFault */
    .word 0, 0, 0, 0
    .word osbl_fault        /* SVCall */
    .word osbl_fault        /* DebugMonitor */
    .word 0
    .word osbl_fault        /* PendSV */
    .word osbl_fault        /* SysTick: masked, never taken */

    .section .text.osbl_reset, "ax"
    .global osbl_reset
    .type osbl_reset, %function
    .thumb_func
osbl_reset:
    cpsid i
    ldr r0, =_stack_top
    msr msp, r0
    ldr r0, =_sbss
    ldr r1, =_ebss
    movs r2, #0
1:  cmp r0, r1
    bhs 2f
    str r2, [r0], #4
    b 1b
2:  ldr r0, =_sdata
    ldr r1, =_edata
    ldr r2, =_sidata
3:  cmp r0, r1
    bhs 4f
    ldr r3, [r2], #4
    str r3, [r0], #4
    b 3b
4:  bl osbl_main
    b .
    .ltorg
"#
);

/// The slot header (bootimage::slot::SlotHeader), at +0x40.
#[repr(C)]
pub struct Header {
    magic: u32,
    format: u16,
    len: u16,
    link: u32,
    board: u32,
    version: u32,
    flags: u32,
    reserved: [u32; 2],
}

#[no_mangle]
#[used]
#[link_section = ".osbl_header"]
pub static OSBL_HEADER: Header = Header {
    magic: bootimage::slot::HEADER_MAGIC,
    format: bootimage::slot::HEADER_FORMAT,
    len: bootimage::slot::HEADER_LEN as u16,
    link: SLOT_BASE,
    board: BOARD_ID,
    version: VERSION,
    flags: 0,
    reserved: [0xFFFF_FFFF; 2],
};

const _: () = assert!(core::mem::size_of::<Header>() == bootimage::slot::HEADER_LEN);

/// A fault (or a panic) in the bootloader: count it (stage 0 skips this
/// slot after three in a row), outputs safe, reset.
#[no_mangle]
pub extern "C" fn osbl_fault() -> ! {
    // SAFETY: masks interrupts.
    unsafe { core::arch::asm!("cpsid i") };
    for (port, pin) in [(hw::GPIOA, 10), (hw::GPIOA, 11), (hw::GPIOD, 0), (hw::GPIOE, 12), (hw::GPIOE, 13)] {
        hw::pin_low(port, pin);
    }
    hw::bkp_open();
    count_fault();
    // Counted here: not again as a hang at the next start.
    hw::bkp_write(bkp::DR_HANDOFF, 0);
    hw::system_reset()
}

/// One more bootloader fault in a row (DR39).
fn count_fault() {
    let n = bkp::bl_faults(hw::bkp_read(bkp::DR_BL_FAULTS));
    hw::bkp_write(bkp::DR_BL_FAULTS, bkp::BL_FAULTS_TAG | (n + 1).min(0xFF));
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    osbl_fault()
}

/// The receive and reply buffers (static: the stack is 1.25 KB).
struct Buffers {
    rx: frame::Receiver,
    out: [u8; frame::BUF_LEN + 17],
}

static mut BUFFERS: Buffers = Buffers { rx: frame::Receiver::new(), out: [0; frame::BUF_LEN + 17] };

struct Boot {
    slot: Slot,
    csr: u32,
    clock: hw::Clock,
    /// The boot window was opened at this start.
    window: bool,
    /// The independent watchdog runs (started at this start).
    iwdg: bool,
}

#[no_mangle]
pub extern "C" fn osbl_main() -> ! {
    let slot = match Slot::at(SLOT_BASE) {
        Some(s) => s,
        None => osbl_fault(),
    };
    hw::core_reset(SLOT_BASE);
    let flash = hw::ChipFlash;
    // The watchdog first, before anything that could hang (the clocks):
    // on the slot's trial a hang must end in a reset, which stage 0 then
    // takes as the failed trial. Only when something will feed it.
    let trial = slots::on_trial(flash.bytes(slot.record(), REC_PACK_LOG as usize));
    let app_flags = AppRecord::parse(flash.bytes(APP_RECORD, app::RECORD_LEN)).map(|r| r.flags);
    let iwdg = bkp::watchdog_at_start(trial, app_flags);
    if iwdg {
        hw::iwdg_start();
    }
    // Read only: the application reads and clears the flags (as after the
    // Seplos bootloader, which never touches them).
    let csr = hw::rd(hw::RCC + hw::rcc::CSR);
    hw::bkp_open();
    // The watchdog ended this bootloader's last run: a fault like any other.
    if bkp::bl_hung(csr, hw::bkp_read(bkp::DR_HANDOFF), slot.index()) {
        count_fault();
    }
    hw::bkp_write(bkp::DR_HANDOFF, bkp::running(slot.index()));
    hw::clocks();
    hw::safe_outputs();
    hw::leds();
    hw::systick_start();
    hw::uart4_init();

    let mut boot = Boot { slot, csr, clock: hw::Clock::new(), window: false, iwdg };
    let log = flash.bytes(slot.record() + REC_PACK_LOG, (PAGE_SIZE - REC_PACK_LOG) as usize);
    let addr = pack::scan(log).address();

    let app = match session::app_valid(&flash, crc::crc32_nibble) {
        Some(a) => a,
        None => download(&mut boot, Session::new(addr, Listen::Open)),
    };
    let count = if csr & bkp::csr::PORRSTF != 0 { 0 } else { bkp::boot_count(hw::bkp_read(bkp::DR_BOOT_COUNT)) };
    if app.confirms_boot() && count >= bkp::MAX_FAILED_STARTS {
        download(&mut boot, Session::new(addr, Listen::Addressed));
    }
    if bkp::window_start(csr) {
        boot.window = true;
        let mut s = Session::new(addr, Listen::Addressed);
        if let Some(after) = serve(&mut boot, &mut s, Some(WINDOW_MS)) {
            start_app(&mut boot, after);
        }
        // The window ended, or a catch was abandoned (60 s without a
        // frame): the application, if it is still valid (start_app checks;
        // after a WFE it is not, and download mode follows).
    }
    let _ = app;
    start_app(&mut boot, false)
}

/// Download mode until a WFG starts the application. 60 s without a frame
/// for us: the application again if no write was started and it still
/// checks out (an accidental 0x1519 must not switch a battery off and leave
/// the inverter without it); else power off, as the Seplos bootloader.
fn download(boot: &mut Boot, mut s: Session) -> ! {
    // Not confirmed here (1.0.0 did): download mode proves nothing yet,
    // and a download path that faults must count up to stage 0's switch.
    match serve(boot, &mut s, None) {
        Some(after) => start_app(boot, after),
        None if !s.started_writing() && restore_app() => start_app(boot, false),
        None => hw::power_off(),
    }
}

/// The application checks out: its record in the marker page, or (after an
/// application erased the marker page) the record of the application last
/// started (BKP DR34-DR38) matched against flash and written back.
fn restore_app() -> bool {
    let mut flash = hw::ChipFlash;
    if session::app_valid(&flash, crc::crc32_nibble).is_some() {
        return true;
    }
    let mut v = [0u16; 5];
    for (k, x) in v.iter_mut().enumerate() {
        *x = hw::bkp_read(bkp::DR_APP_CACHE + k as u32);
    }
    match bkp::app_from_cache(v) {
        Some(rec) if rec.matches(flash.bytes(APP_BASE, rec.len as usize), crc::crc32_nibble) => {
            session::write_record(&mut flash, &rec)
        }
        _ => false,
    }
}

/// Answer frames. `window`: give up after that many ms unless an RFL was
/// accepted. Returns `Some(after_download)` when a WFG asks to start the
/// application (`after_download`: it wrote the record of what this session
/// downloaded), `None` at the end of the window or after IDLE_MS. The
/// watchdog is fed while the clock runs ([`hw::Clock::now`]).
fn serve(boot: &mut Boot, s: &mut Session, window: Option<u32>) -> Option<bool> {
    // SAFETY: the only reference to BUFFERS; no interrupts.
    let bufs = unsafe { &mut *core::ptr::addr_of_mut!(BUFFERS) };
    bufs.rx.reset();
    let mut flash = hw::ChipFlash;
    let mut enter = EnterBootMatcher::new();
    let t0 = boot.clock.now();
    let (mut last, mut last_byte) = (t0, t0);
    loop {
        let t = boot.clock.now();
        let listening = window.is_none() || s.accepted();
        match window {
            Some(w) if !s.accepted() && t.wrapping_sub(t0) >= w => return None,
            _ => {}
        }
        if listening {
            if t.wrapping_sub(last) >= IDLE_MS {
                return None;
            }
            hw::led((t / 250) % 2 == 0);
        }
        if bufs.rx.busy() && t.wrapping_sub(last_byte) > FRAME_GAP_MS {
            bufs.rx.reset();
        }
        let Some(b) = hw::uart4_rx() else { continue };
        last_byte = t;
        if let Some(a) = enter.push(b) {
            // UpdateBMS's 0x1519 while we are already here: echo it (as
            // the Seplos bootloader), only when it is for this pack.
            if s.listen == Listen::Open && (a == 0 || a == s.addr) {
                hw::uart4_tx(&session::enter_boot_echo(a));
                last = boot.clock.now();
            }
        }
        let Some(n) = bufs.rx.push(b) else { continue };
        let outcome = s.handle(&bufs.rx.buf[..n], &mut flash, &mut bufs.out, crc::crc32_nibble);
        match outcome {
            Outcome::Silent => {}
            Outcome::Reply(m) => {
                hw::uart4_tx(&bufs.out[..m]);
                last = boot.clock.now();
            }
            Outcome::ReplyAndStart(m) => {
                hw::uart4_tx(&bufs.out[..m]);
                return Some(s.installed());
            }
        }
    }
}

/// This slot's update path works (a download written, checked and
/// recorded): mark it confirmed (once).
fn confirm(boot: &mut Boot) {
    let at = boot.slot.record() + REC_CONFIRM;
    if hw::rd16(at) == 0xFFFF {
        let _ = hw::flash_program(at, &CONFIRM_MARK.to_le_bytes());
    }
}

/// Start the application with the Seplos bootloader's contract; it is
/// checked again first (a WFG has just written it, or it was checked at
/// the start).
fn start_app(boot: &mut Boot, after_download: bool) -> ! {
    let flash = hw::ChipFlash;
    let app: AppRecord = match session::app_valid(&flash, crc::crc32_nibble) {
        Some(a) => a,
        None => {
            let addr = pack::scan(flash.bytes(boot.slot.record() + REC_PACK_LOG, (PAGE_SIZE - REC_PACK_LOG) as usize)).address();
            download(boot, Session::new(addr, Listen::Open))
        }
    };
    if after_download {
        confirm(boot);
    }
    // The start path worked: the fault count starts again.
    hw::bkp_write(bkp::DR_BL_FAULTS, bkp::BL_FAULTS_TAG);
    let trial = slots::on_trial(flash.bytes(boot.slot.record(), REC_PACK_LOG as usize));
    if boot.iwdg && !app.confirms_boot() && !trial {
        // An application whose record does not say it feeds the watchdog
        // (the C firmware), which cannot be stopped: start it from a reset
        // without one (the next start finds its record and leaves the
        // watchdog off). Not on the slot's trial: the application starts
        // with the watchdog. OpenSeplos with an installer's record (no
        // flag) feeds it and confirms the slot; C does not, the watchdog
        // resets it once and stage 0 takes the other slot (C confirms
        // no slot anyway).
        hw::bkp_write(bkp::DR_HANDOFF, 0);
        hw::uart4_wait_sent();
        hw::system_reset();
    }
    let count = if boot.csr & bkp::csr::PORRSTF != 0 || after_download {
        0
    } else {
        bkp::boot_count(hw::bkp_read(bkp::DR_BOOT_COUNT))
    };
    let next = if app.confirms_boot() { (count + 1).min(0xFF) } else { 0 };
    hw::bkp_write(bkp::DR_BOOT_COUNT, bkp::BOOT_COUNT_TAG | next);
    hw::bkp_write(bkp::DR_HANDOFF, bkp::handoff(boot.slot.index(), boot.window, after_download, trial));
    for (k, x) in bkp::app_cache(&app).iter().enumerate() {
        hw::bkp_write(bkp::DR_APP_CACHE + k as u32, *x);
    }
    hw::bkp_close();
    hw::led(false);
    hw::uart4_wait_sent();
    hw::seplos_deinit();
    // As the Seplos bootloader leaves them: its vector table, SysTick
    // running at 1 kHz with its interrupt enabled, PRIMASK set.
    hw::wr(hw::SCB_VTOR, FLASH_BASE);
    // SAFETY: the application's record and CRC were just checked, with its
    // vector table (bootimage::app::vectors_ok); interrupts are masked.
    unsafe { hw::jump(APP_BASE, true) }
}
