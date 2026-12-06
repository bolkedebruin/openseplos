//! The one-time install of stage 0 next to a Seplos bootloader, by the
//! application (the firmware's installer build, feature `stage0-install`;
//! `bootloader/DESIGN.md`, "The zero-erase install"). Pure: the plan of
//! half-word programs, the check of the flash before them, the guard that
//! admits exactly the planned half-words, and a model of the Seplos boot
//! paths for the tests. No page is ever erased, and every program is one
//! the F1 (and the board's clone, measured 2026-12-02) allows without an
//! erase: a value into erased flash (0xFFFF), or 0x0000 over anything. (A
//! non-zero value over a programmed half-word is refused, PGERR: no branch
//! can be retargeted, only turned into `movs r0, r0`.)
//!
//! Two bootloaders are taken, each by exact fingerprints (CRC-32s of the
//! Seplos code, 0x08000000-0x08001A2B); anything else (other Seplos
//! versions: 48100, V10 boards; a modified one) is refused, unchanged.
//! Only CRCs are compiled in, never Seplos bytes.
//!
//! - [`Variant::Window`]: the boot-window bootloader (`tools/seplos_bl`,
//!   SHA-256 ece138ee..., on the developer's pack since 2026-11-25): the
//!   Seplos `main` calls the window (0x08001C00) instead of the marker
//!   check. The install zeroes the window's `bcc` (one pass) and its `pop`
//!   (its exits slide into stage 0).
//! - [`Variant::Stock`]: the Seplos bootloader as from the factory
//!   (SHA-256 6c90b8fa..., `firmware/seplos_bootloader.bin`). Its `main`
//!   (0x0800179C) calls the marker check (0x080002A8: "BOOT" -> the
//!   application, never returning), then loops over its frame handlers
//!   (download mode, 0x080017AE-0x080017BF). Behind that loop, up to the
//!   erased flash at 0x08001A2C, lie only data: the loop's literal
//!   0x2000002C, the LED patterns 0x080017C4 (the SysTick handler's), the
//!   template of the Modbus 0x1519 request and the CRC-16 tables
//!   (0x080017CE-0x080019D8: download mode's 0x1519 recognition only),
//!   then the clock constant, the scatter-load table and the initial RAM
//!   values (read at every start: kept). The install zeroes the loop's
//!   closing `b.n` (0xE7F6 at 0x080017BE) and the data [`DATA`]: download
//!   mode then runs one pass of the Seplos loop and slides on through
//!   0x080017C0-0x08001A2B, which as code is now `movs`/shifts/adds on
//!   registers only (and one load from 0x00000040, r0 being 0), into the
//!   [trampoline](TRAMPOLINE) at 0x08001A2C: `bl` the window (written
//!   with its `bcc` and `pop` zeroed: the frame {r4, lr} stage 0 expects),
//!   stage 0; stage 0's last resort (`pop {r4, pc}`) returns into the
//!   trampoline's copy of the Seplos download loop. That Seplos download
//!   mode works (RFL, WFE, WFD, WFG: byte-sum checksums), without the LED
//!   patterns and without its echo of a Modbus 0x1519 (the zeroed CRC
//!   tables).
//!
//! Why there: clearing bits can only lower an address, and only to zero
//! for a programmed half-word on this chip. The reset vector (0x080001F5)
//! cannot reach the erased flash; a call cannot be retargeted. The loop
//! and the data behind it run or are read only in Seplos download mode,
//! i.e. never while marker word 0 is "BOOT", which it is until the
//! install's last step.
//!
//! **Every state between two programs boots**, for both variants (tests
//! below: a cut after every program, and the partial values of the
//! programs over programmed half-words):
//!
//! | Step | Window | Stock | Boot path after it |
//! |---|---|---|---|
//! | s1 | landing pad, stage 0 (erased) | landing pad, trampoline, window (`bcc`/`pop` 0), stage 0 (erased) | unchanged: nothing reaches them |
//! | s3 | `bcc` 0xD3F3 -> 0 | (in s1) | window: one pass. Stock: unchanged |
//! | s4 | `pop` 0xBD10 -> 0 | (in s1) | "BOOT" -> app; erased marker -> stage 0 |
//! | s7 | - | [`DATA`] -> 0 | "BOOT" -> app; erased marker -> Seplos download mode (no LEDs, no 0x1519 echo) |
//! | s8 | - | loop `b.n` 0xE7F6 -> 0 | "BOOT" -> app; erased marker -> one Seplos pass -> stage 0 |
//! | s5 | `AppRecord` (erased) | the same | unchanged |
//! | s6 | marker low half 0x4F54 -> 0 | the same | **the switch**: stage 0 -> slot A |
//!
//! A cut inside a program can leave it partly done (any subset of the bits
//! it clears). On the boot path ("BOOT" in the marker) are only the
//! window's `bcc` (window variant: its landing pad, bl-core) and the
//! marker word itself (s6: any partial value is "not BOOT", and all of
//! stage 0's path is in place by then). The stock variant writes nothing on
//! the path a "BOOT" start runs: its exposure is s6 alone. Every zero-write
//! is repeated by a resumed install (0x0000 programs over anything).
//!
//! A cut inside a program into erased flash (the code areas, the record)
//! can leave a half-word neither erased nor planned: [`check`] refuses it
//! ([`InstallError::Stage0Area`], [`InstallError::AppRecord`]); the pack
//! boots as before (nothing reaches it), the install cannot go on.

use crate::app::{AppRecord, RECORD_LEN};
use crate::layout::{FLASH_BASE, APP_RECORD, MARKER, MARKER_BOOT, STAGE0, STAGE0_END, WINDOW, WINDOW_BCC, WINDOW_END, WINDOW_POP};
use crate::session::Flash;
use crate::slot::SlotState;
use crate::{crc, rd16, rd32};

/// The Seplos bootloader as found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Variant {
    /// With the boot window (`tools/seplos_bl`).
    Window = 1,
    /// As from the factory.
    Stock = 2,
}

/// The Seplos code's end (its scatter-load data included); erased after it
/// up to 0x08001FFF in both variants (but for the window and its pad).
pub const SEPLOS_END: u32 = 0x0800_1A2C;
/// CRC-32 of 0x08000000-0x08001A2B then the window 0x08001C00-0x08001C2B
/// of the boot-window bootloader (bl_win.bin, SHA-256 ece138ee...), its
/// `bcc` and `pop` counted as their originals.
pub const WINDOW_CRC: u32 = 0xBA41_231C;

/// The stock bootloader's data behind its download loop that the install
/// zeroes (module docs): 0x080017C4-0x080019DB.
pub const DATA: u32 = 0x0800_17C4;
pub const DATA_END: u32 = 0x0800_19DC;
/// CRC-32s of the stock bootloader (SHA-256 6c90b8fa4a3366f2...): the code
/// 0x08000000-0x080017C3 (the loop branch counted as its original), the
/// tail 0x080019DC-0x08001A2B (clock constant, scatter-load table, initial
/// RAM values), the data [`DATA`] untouched.
pub const STOCK_CODE_CRC: u32 = 0xE24F_41E6;
pub const STOCK_TAIL_CRC: u32 = 0xA3D2_F1E4;
pub const STOCK_DATA_CRC: u32 = 0xBF5F_A50F;

/// The Seplos `main`'s download loop (stock: 0x080017AE-0x080017BF) and
/// its literal (the frame handlers' context, 0x2000002C).
pub const MAIN_LOOP: u32 = 0x0800_17AE;
pub const MAIN_LOOP_LITERAL: u32 = 0x0800_17C0;
/// Its closing branch, `b.n 0x080017AE`: zeroed (stock variant).
pub const LOOP_BRANCH: u32 = 0x0800_17BE;
pub const LOOP_ORIG: u16 = 0xE7F6;
/// The window's `bcc` and `pop` in the boot-window bootloader.
pub const BCC_ORIG: u16 = 0xD3F3;
pub const POP_ORIG: u16 = 0xBD10;
/// The marker word's low half: "BOOT" = 0x424F4F54.
pub const MARKER_LO_ORIG: u16 = (MARKER_BOOT & 0xFFFF) as u16;

/// The Seplos functions the trampoline calls, as the Seplos `main` does
/// (0x080017AE): the bootloader frames, the other frames (both with the
/// context at 0x2000002C), the 60 s idle check.
pub const SEPLOS_FRAMES: u32 = 0x0800_0580;
pub const SEPLOS_OTHER: u32 = 0x0800_1714;
pub const SEPLOS_IDLE: u32 = 0x0800_0390;
pub const SEPLOS_CTX: u32 = 0x2000_002C;
/// The Seplos marker check and jump.
pub const SEPLOS_START_APP: u32 = 0x0800_02A8;
/// The call of the marker check (stock) or of the window (window variant)
/// in the Seplos `main`: run at every start, never written.
pub const MAIN_CALL: u32 = 0x0800_17AA;

/// The landing pad in the gap before the window (both variants; bl-core):
/// 106 `nop`, `bl 0x080002A8`, `b.n 0x08001C26`. A half-done zero-write
/// of the window's `bcc` that branches back lands in it.
pub const PAD: u32 = 0x0800_1B24;
pub const PAD_BL: u32 = 0x0800_1BF8;
pub const PAD_END: u32 = PAD_BL + 6;

/// The trampoline (stock variant): where the slide through the zeroed data
/// arrives, the first erased half-word after the Seplos code.
pub const TRAMPOLINE: u32 = SEPLOS_END;
pub const TRAMPOLINE_HALVES: usize = 14;
pub const TRAMPOLINE_END: u32 = TRAMPOLINE + 2 * TRAMPOLINE_HALVES as u32;

/// The largest stage 0.
pub const STAGE0_MAX: usize = (STAGE0_END - STAGE0) as usize;

/// The boot window, `tools/seplos_bl/bootwin.S` assembled at 0x08001C00
/// with WINDOW_MS 1000 (OpenSeplos's own code; it calls the Seplos frame
/// handlers and the marker check by address). The stock variant writes it
/// with its `bcc` and `pop` zeroed ([`window_half`]).
pub const WINDOW_CODE: [u8; 44] = [
    0x10, 0xb5, 0x4f, 0xf0, 0x00, 0x54, 0x00, 0x20, 0xe0, 0x60, 0x07, 0x48, 0xfe, 0xf7, 0xb8, 0xfc, 0x05, 0x48, 0xff, 0xf7, 0x7f, 0xfd,
    0xa0, 0x79, 0x28, 0xb9, 0xe0, 0x68, 0xb0, 0xf5, 0x7a, 0x7f, 0xf3, 0xd3, 0xfe, 0xf7, 0x41, 0xfb, 0x10, 0xbd, 0x2c, 0x00, 0x00, 0x20,
];

/// Thumb-2 `bl` (T1) at `src` to `dst`, as two half-words.
pub const fn thumb_bl(src: u32, dst: u32) -> [u16; 2] {
    let off = dst.wrapping_sub(src.wrapping_add(4)) as i32;
    let s = ((off >> 24) & 1) as u16;
    let i1 = ((off >> 23) & 1) as u16;
    let i2 = ((off >> 22) & 1) as u16;
    let j1 = (!(i1 ^ s)) & 1;
    let j2 = (!(i2 ^ s)) & 1;
    [0xF000 | (s << 10) | ((off >> 12) & 0x3FF) as u16, 0xD000 | (j1 << 13) | (j2 << 11) | ((off >> 1) & 0x7FF) as u16]
}

/// The trampoline's half-words (at [`TRAMPOLINE`]):
///
/// ```text
/// 0x08001A2C  bl   0x08001C00          the window: one pass, then stage 0
/// 0x08001A30  ldr  r0, [pc, #16]       the Seplos download loop, as main's
/// 0x08001A32  bl   0x08000580
/// 0x08001A36  ldr  r0, [pc, #12]
/// 0x08001A38  bl   0x08001714
/// 0x08001A3C  bl   0x08000390
/// 0x08001A40  b.n  0x08001A30
/// 0x08001A42  nop
/// 0x08001A44  .word 0x2000002C
/// ```
pub const TRAMPOLINE_CODE: [u16; TRAMPOLINE_HALVES] = {
    let t = TRAMPOLINE;
    let a = thumb_bl(t, WINDOW);
    let b = thumb_bl(t + 6, SEPLOS_FRAMES);
    let c = thumb_bl(t + 12, SEPLOS_OTHER);
    let d = thumb_bl(t + 16, SEPLOS_IDLE);
    [a[0], a[1], 0x4804, b[0], b[1], 0x4803, c[0], c[1], d[0], d[1], 0xE7F6, 0xBF00, SEPLOS_CTX as u16, (SEPLOS_CTX >> 16) as u16]
};

/// The landing pad's half-word at `addr` (0xFFFF outside it).
pub const fn pad_half(addr: u32) -> u16 {
    match addr {
        a if a >= PAD && a < PAD_BL => 0xBF00,
        a if a == PAD_BL => 0xF7FE,
        a if a == PAD_BL + 2 => 0xFB56,
        a if a == PAD_BL + 4 => 0xE013,
        _ => 0xFFFF,
    }
}

/// The trampoline's half-word at `addr` (0xFFFF outside it).
pub const fn trampoline_half(addr: u32) -> u16 {
    if addr >= TRAMPOLINE && addr < TRAMPOLINE_END && addr % 2 == 0 {
        TRAMPOLINE_CODE[((addr - TRAMPOLINE) / 2) as usize]
    } else {
        0xFFFF
    }
}

/// The window's half-word at `addr` (0xFFFF outside it); `installed`: its
/// `bcc` and `pop` zeroed.
pub const fn window_half(addr: u32, installed: bool) -> u16 {
    if addr < WINDOW || addr >= WINDOW_END || addr % 2 != 0 {
        return 0xFFFF;
    }
    if installed && (addr == WINDOW_BCC || addr == WINDOW_POP) {
        return 0;
    }
    let k = (addr - WINDOW) as usize;
    WINDOW_CODE[k] as u16 | (WINDOW_CODE[k + 1] as u16) << 8
}

/// What the gap 0x08001A2C-0x08001BFF holds after the install.
pub const fn gap_half(v: Variant, addr: u32) -> u16 {
    match (v, trampoline_half(addr)) {
        (Variant::Stock, t) if t != 0xFFFF => t,
        _ => pad_half(addr),
    }
}

/// Why the install is refused or failed (the firmware reports this value,
/// FC04 0xB031).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InstallError {
    /// Stage 0's size: empty, odd or above 980 bytes.
    Size = 1,
    /// Pages 0-3 are not a Seplos bootloader this install knows.
    Bootloader = 2,
    /// The gap, the window or stage 0's area holds something else.
    Stage0Area = 3,
    /// Slot A is not usable, or slot B has a commit record.
    Slots = 4,
    /// The marker word is neither "BOOT" nor switched.
    Marker = 5,
    /// The application record's place holds something else.
    AppRecord = 6,
    /// Not the stage 0 this firmware installs.
    Stage0 = 7,
    /// A half-word did not read back as programmed.
    Program = 8,
}

/// One install write: a half-word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Write {
    pub addr: u32,
    pub value: u16,
}

fn half(f: &impl Flash, a: u32) -> u16 {
    rd16(f.bytes(a, 2), 0)
}

/// Erased, or already the planned value.
fn fresh(old: u16, value: u16) -> bool {
    old == 0xFFFF || old == value
}

/// `v` is `orig` with some of its bits cleared (a zero-write in part).
const fn within(v: u16, orig: u16) -> bool {
    v & !orig == 0
}

/// The guard: the half-words the install may program, with what value and
/// over what. The stage-0 area and the record's place onto erased flash;
/// the pad (and for the stock variant the trampoline and the window) only
/// with their own values onto erased flash; the zero-writes (window:
/// `bcc`, `pop`; stock: the window's `bcc` and `pop`, [`DATA`], the loop
/// branch; both: the marker's low half) over their originals or what is
/// left of them. Nothing else, never an erase.
pub fn allowed(v: Variant, w: &Write, old: u16) -> bool {
    let a = w.addr;
    let in_area = |lo: u32, hi: u32| a >= lo && a + 2 <= hi;
    if a % 2 != 0 {
        return false;
    }
    match (v, a) {
        (_, MARKER) => w.value == 0 && within(old, MARKER_LO_ORIG),
        (Variant::Window, WINDOW_BCC) => w.value == 0 && within(old, BCC_ORIG),
        (Variant::Window, WINDOW_POP) => w.value == 0 && within(old, POP_ORIG),
        (Variant::Stock, WINDOW_BCC | WINDOW_POP) => w.value == 0,
        (Variant::Stock, LOOP_BRANCH) => w.value == 0 && within(old, LOOP_ORIG),
        (Variant::Stock, _) if in_area(DATA, DATA_END) => w.value == 0,
        (Variant::Stock, _) if in_area(WINDOW, WINDOW_END) => fresh(old, w.value) && w.value == window_half(a, true),
        (_, _) if in_area(SEPLOS_END, WINDOW) => {
            let g = gap_half(v, a);
            fresh(old, w.value) && w.value == g && g != 0xFFFF
        }
        _ => fresh(old, w.value) && (in_area(STAGE0, STAGE0_END) || in_area(APP_RECORD, APP_RECORD + RECORD_LEN as u32)),
    }
}

/// The writes in order (module docs).
pub fn plan<'a>(v: Variant, stage0: &'a [u8], record: &'a [u8; RECORD_LEN]) -> impl Iterator<Item = Write> + 'a {
    let halves = |base: u32, b: &'a [u8]| {
        b.chunks(2).enumerate().map(move |(k, p)| Write { addr: base + 2 * k as u32, value: u16::from_le_bytes([p[0], *p.get(1).unwrap_or(&0xFF)]) })
    };
    let w = |addr, value| Write { addr, value };
    let stock = v == Variant::Stock;
    let pad = (PAD..PAD_END).step_by(2).map(move |a| w(a, pad_half(a)));
    let tramp = (TRAMPOLINE..TRAMPOLINE_END).step_by(2).filter(move |_| stock).map(move |a| w(a, trampoline_half(a)));
    let window = (WINDOW..WINDOW_END).step_by(2).filter(move |_| stock).map(move |a| w(a, window_half(a, true)));
    // Stock: the data, then the loop branch; window: its zero-writes.
    let data = (DATA..DATA_END).step_by(2).filter(move |_| stock).map(move |a| w(a, 0));
    let switch: [Write; 2] = if stock { [w(LOOP_BRANCH, 0), w(LOOP_BRANCH, 0)] } else { [w(WINDOW_BCC, 0), w(WINDOW_POP, 0)] };
    pad.chain(tramp)
        .chain(window)
        .chain(halves(STAGE0, stage0))
        .chain(data)
        .chain(switch.into_iter().take(if stock { 1 } else { 2 }))
        .chain(halves(APP_RECORD, record))
        .chain([w(MARKER, 0)])
        .filter(|w| w.value != 0xFFFF)
}

/// CRC-32 of `from..to` with `fixed` half-words counted as given.
fn crc_with(f: &impl Flash, from: u32, to: u32, fixed: &[(u32, u16)]) -> u32 {
    let mut c = !0u32;
    let mut a = from;
    for &(fa, fv) in fixed {
        if fa >= a && fa + 2 <= to {
            c = crc::update_nibble(c, f.bytes(a, (fa - a) as usize));
            c = crc::update_nibble(c, &fv.to_le_bytes());
            a = fa + 2;
        }
    }
    !crc::update_nibble(c, f.bytes(a, (to - a) as usize))
}

/// The value a zero-write's original had, when `v` is it or a part of it.
fn as_orig(v: u16, orig: u16) -> u16 {
    if within(v, orig) {
        orig
    } else {
        v
    }
}

fn all_halves(f: &impl Flash, lo: u32, hi: u32, val: impl Fn(u32) -> u16) -> bool {
    (lo..hi).step_by(2).all(|a| half(f, a) == val(a))
}

/// Which bootloader pages 0-3 hold. A half-installed one counts: the
/// zero-writes' half-words as their originals when they are those or a
/// part of them; the stock data when it is untouched, or once the
/// install's code (trampoline, window) is in place before it.
pub fn variant(f: &impl Flash) -> Option<Variant> {
    let w = |a, o| (a, as_orig(half(f, a), o));
    let win = [w(WINDOW_BCC, BCC_ORIG), w(WINDOW_POP, POP_ORIG)];
    // The window CRC: the Seplos code, then the window with its two
    // half-words as originals.
    let mut c = crc::update_nibble(!0, f.bytes(FLASH_BASE, (SEPLOS_END - FLASH_BASE) as usize));
    let mut a = WINDOW;
    for (fa, fv) in win {
        c = crc::update_nibble(c, f.bytes(a, (fa - a) as usize));
        c = crc::update_nibble(c, &fv.to_le_bytes());
        a = fa + 2;
    }
    c = crc::update_nibble(c, f.bytes(a, (WINDOW_END - a) as usize));
    if !c == WINDOW_CRC {
        return Some(Variant::Window);
    }
    let code = crc_with(f, FLASH_BASE, DATA, &[w(LOOP_BRANCH, LOOP_ORIG)]) == STOCK_CODE_CRC;
    let tail = crc_with(f, DATA_END, SEPLOS_END, &[]) == STOCK_TAIL_CRC;
    let data = crc_with(f, DATA, DATA_END, &[]) == STOCK_DATA_CRC
        || (all_halves(f, TRAMPOLINE, TRAMPOLINE_END, trampoline_half) && all_halves(f, WINDOW, WINDOW_END, |a| window_half(a, true)));
    (code && tail && data).then_some(Variant::Stock)
}

/// The state before the install (module docs): the bootloader known, the
/// gap, window and stage-0 area erased or holding what the install puts
/// there (in part), slot A usable and slot B without a commit record, the
/// marker "BOOT" or switched (or in between), the record's place erased or
/// this record. `slots`: as stage 0 sees them. Ok: the variant.
pub fn check(f: &impl Flash, stage0: &[u8], record: &[u8; RECORD_LEN], slots: &[SlotState; 2]) -> Result<Variant, InstallError> {
    if stage0.is_empty() || stage0.len() > STAGE0_MAX || stage0.len() % 2 != 0 {
        return Err(InstallError::Size);
    }
    let v = variant(f).ok_or(InstallError::Bootloader)?;
    let gap_ok = (SEPLOS_END..WINDOW).step_by(2).all(|a| {
        let x = half(f, a);
        x == 0xFFFF || x == gap_half(v, a)
    });
    let window_ok = v == Variant::Window
        || (WINDOW..WINDOW_END).step_by(2).all(|a| {
            let x = half(f, a);
            x == 0xFFFF || x == window_half(a, true) || a == WINDOW_BCC || a == WINDOW_POP
        });
    let area = f.bytes(STAGE0, STAGE0_MAX);
    let s0_ok = area.iter().enumerate().all(|(k, &b)| b == 0xFF || stage0.get(k) == Some(&b));
    if !(gap_ok && window_ok && s0_ok) {
        return Err(InstallError::Stage0Area);
    }
    if !slots[0].usable() || slots[1].commit.is_some() {
        return Err(InstallError::Slots);
    }
    let marker = rd32(f.bytes(MARKER, 4), 0);
    if marker >> 16 != MARKER_BOOT >> 16 || !within(marker as u16, MARKER_LO_ORIG) {
        return Err(InstallError::Marker);
    }
    let rec = f.bytes(APP_RECORD, RECORD_LEN);
    if rec.iter().zip(record.iter()).any(|(&o, &n)| o != 0xFF && o != n) {
        return Err(InstallError::AppRecord);
    }
    Ok(v)
}

/// Program one half-word (the firmware's guarded flash).
pub trait Program: Flash {
    fn program_half(&mut self, addr: u32, half: u16) -> bool;
}

/// Run the writes; each one checked against [`allowed`] with the flash as
/// it is, skipped when already done, read back (a zero-write once more).
/// Ok: the programs made. Err: the address that failed.
pub fn run(f: &mut impl Program, v: Variant, writes: impl Iterator<Item = Write>) -> Result<u32, u32> {
    let mut n = 0;
    for w in writes {
        let old = half(f, w.addr);
        if old == w.value {
            continue;
        }
        if !allowed(v, &w, old) {
            return Err(w.addr);
        }
        let tries = if w.value == 0 { 2 } else { 1 };
        let mut ok = false;
        for _ in 0..tries {
            f.program_half(w.addr, w.value);
            n += 1;
            if half(f, w.addr) == w.value {
                ok = true;
                break;
            }
        }
        if !ok {
            return Err(w.addr);
        }
    }
    Ok(n)
}

/// Step bits (FC04 0xB036): what the flash shows done.
pub mod step {
    /// The landing pad and stage 0 (stock: and the trampoline, the window).
    pub const CODE: u16 = 1 << 0;
    /// The window's `bcc` zeroed.
    pub const BCC: u16 = 1 << 1;
    /// The window's `pop` zeroed.
    pub const POP: u16 = 1 << 2;
    /// The application record.
    pub const RECORD: u16 = 1 << 3;
    /// The marker switched.
    pub const MARKER: u16 = 1 << 4;
    /// Stock: the data behind the download loop zeroed.
    pub const DATA: u16 = 1 << 5;
    /// Stock: the download loop's branch zeroed.
    pub const BRANCH: u16 = 1 << 6;
    /// Every step of a variant.
    pub const fn all(v: super::Variant) -> u16 {
        match v {
            super::Variant::Window => CODE | BCC | POP | RECORD | MARKER,
            super::Variant::Stock => CODE | BCC | POP | RECORD | MARKER | DATA | BRANCH,
        }
    }
}

/// Where the install is: the [`step`] bits from the flash (`v`: the
/// variant; None when unknown: the stock-only parts are then not asked).
pub fn done_steps(f: &impl Flash, v: Option<Variant>, stage0: &[u8]) -> u16 {
    let stock = v == Some(Variant::Stock);
    let mut code = all_halves(f, PAD, PAD_END, pad_half) && !stage0.is_empty() && f.bytes(STAGE0, stage0.len()) == stage0;
    if stock {
        code = code && all_halves(f, TRAMPOLINE, TRAMPOLINE_END, trampoline_half) && all_halves(f, WINDOW, WINDOW_END, |a| window_half(a, true));
    }
    let mut s = 0;
    for (bit, on) in [
        (step::CODE, code),
        (step::BCC, half(f, WINDOW_BCC) == 0),
        (step::POP, half(f, WINDOW_POP) == 0),
        (step::RECORD, AppRecord::parse(f.bytes(APP_RECORD, RECORD_LEN)).is_some()),
        (step::MARKER, half(f, MARKER) == 0),
        (step::DATA, stock && all_halves(f, DATA, DATA_END, |_| 0)),
        (step::BRANCH, stock && half(f, LOOP_BRANCH) == 0),
    ] {
        if on {
            s |= bit;
        }
    }
    s
}

/// The window is on the download exit of the boot path: the boot-window
/// bootloader's `main` calls it, or the stock loop slides into the
/// trampoline (branch and data zeroed, the trampoline's call in place).
/// With the window's `pop` zeroed, an erased marker then runs stage 0 (the
/// update channel's `stage0_active`).
pub fn window_reached(f: &impl Flash) -> bool {
    let call = thumb_bl(MAIN_CALL, WINDOW);
    let at = |a| half(f, a);
    (at(MAIN_CALL) == call[0] && at(MAIN_CALL + 2) == call[1])
        || (at(LOOP_BRANCH) == 0
            && all_halves(f, DATA, DATA_END, |_| 0)
            && at(TRAMPOLINE) == TRAMPOLINE_CODE[0]
            && at(TRAMPOLINE + 2) == TRAMPOLINE_CODE[1])
}

/// Where a start goes, as far as the install changes it (a model of the
/// Seplos bootloader's paths: tests, the inspector).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Boot {
    /// The Seplos marker check finds "BOOT" and starts the application.
    App,
    /// The Seplos download mode (marker not "BOOT").
    SeplosDownload,
    /// Stage 0, with every half-word on the way and stage 0 in place.
    Stage0,
    /// Something else: a half-word on the path at this address is neither
    /// its original nor its planned value, or code it reaches is missing
    /// (0: not a known bootloader).
    Unknown(u32),
}

/// The boot path of the flash `f`; `stage0`: the stage 0 expected.
pub fn boot_path(f: &impl Flash, stage0: &[u8]) -> Boot {
    let boot = rd32(f.bytes(MARKER, 4), 0) == MARKER_BOOT;
    let h = |a| half(f, a);
    let first_off = |lo: u32, hi: u32, val: &dyn Fn(u32) -> u16| (lo..hi).step_by(2).find(|&a| h(a) != val(a));
    let s0 = || {
        if !stage0.is_empty() && f.bytes(STAGE0, stage0.len()) == stage0 {
            Boot::Stage0
        } else {
            Boot::Unknown(STAGE0)
        }
    };
    match variant(f) {
        Some(Variant::Window) => {
            // main -> the window: its loop, its `bcc` on every start.
            match h(WINDOW_BCC) {
                BCC_ORIG | 0 => {}
                _ => return Boot::Unknown(WINDOW_BCC),
            }
            if boot {
                return Boot::App;
            }
            match h(WINDOW_POP) {
                POP_ORIG => Boot::SeplosDownload,
                0 => s0(),
                _ => Boot::Unknown(WINDOW_POP),
            }
        }
        Some(Variant::Stock) => {
            if boot {
                return Boot::App;
            }
            match h(LOOP_BRANCH) {
                LOOP_ORIG => return Boot::SeplosDownload,
                0 => {}
                _ => return Boot::Unknown(LOOP_BRANCH),
            }
            // The slide: the data zeroed, then the trampoline and the window.
            let off = first_off(DATA, DATA_END, &|_| 0)
                .or_else(|| first_off(TRAMPOLINE, TRAMPOLINE_END, &trampoline_half))
                .or_else(|| first_off(WINDOW, WINDOW_END, &|a| window_half(a, true)));
            match off {
                Some(a) => Boot::Unknown(a),
                None => s0(),
            }
        }
        None => Boot::Unknown(0),
    }
}

/// The slide (stock, module docs): what each half-word between the loop
/// and the trampoline does as a Thumb instruction once the data is zeroed:
/// true when it only computes on registers (shifts, adds, moves, compares)
/// or is the one load from 0x00000040 (`ldr r0, [r0, #64]` with r0 = 0:
/// the `movs r0, #0` of the loop's literal, then only `movs r0, r0`).
pub fn slide_harmless(addr: u32, h: u16) -> bool {
    match h {
        // lsl/lsr/asr imm, add/sub reg/imm3, mov/cmp/add/sub imm8,
        // data processing between registers (no multiply-accumulate).
        0x0000..=0x43FF => true,
        0x6C00 => addr == DATA_END,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::app::Source;
    use crate::layout::{Slot, APP_BASE, SLOT_SIZE};
    use crate::session::sim::SimFlash;
    use crate::slot::{self, SlotCommit, SlotHeader, HEADER_LEN, HEADER_OFFSET};
    use crate::BOARD_ID;
    use std::vec::Vec;

    impl Program for SimFlash {
        fn program_half(&mut self, addr: u32, v: u16) -> bool {
            self.program(addr, &v.to_le_bytes())
        }
    }

    fn repo_file(rel: &str) -> Option<Vec<u8>> {
        std::fs::read(std::format!("{}/../{rel}", env!("CARGO_MANIFEST_DIR"))).ok()
    }

    /// The stock Seplos bootloader: a local-only file, never committed
    /// (`firmware/README.md`: read it from your own board). The firmware
    /// only knows its CRCs. Without it the tests that need it skip that
    /// part, and say so.
    fn stock() -> Option<Vec<u8>> {
        let b = repo_file("firmware/seplos_bootloader.bin").filter(|b| b.len() == 0x8000);
        if b.is_none() {
            // Straight to stderr, past the test harness's capture, once.
            static ONCE: std::sync::Once = std::sync::Once::new();
            ONCE.call_once(|| {
                use std::io::Write;
                let _ = std::io::stderr().write_all(
                    b"skipped: the parts of the bootimage::install tests that need firmware/seplos_bootloader.bin \
                      (local-only, see firmware/README.md)\n",
                );
            });
        }
        b
    }

    /// The boot-window bootloader as `tools/seplos_bl/patch.py` makes it:
    /// the stock one, the window at 0x08001C00, main's call to it.
    fn with_window(stock: &[u8]) -> Vec<u8> {
        let mut b = stock.to_vec();
        let o = (WINDOW - FLASH_BASE) as usize;
        b[o..o + WINDOW_CODE.len()].copy_from_slice(&WINDOW_CODE);
        let call = thumb_bl(MAIN_CALL, WINDOW);
        let m = (MAIN_CALL - FLASH_BASE) as usize;
        b[m..m + 2].copy_from_slice(&call[0].to_le_bytes());
        b[m + 2..m + 4].copy_from_slice(&call[1].to_le_bytes());
        b
    }

    fn slot_image(s: Slot) -> Vec<u8> {
        let len = 3008;
        let mut img: Vec<u8> = (0..len).map(|i| (i * 13 + 5) as u8).collect();
        img[0..4].copy_from_slice(&0x2000_1980u32.to_le_bytes());
        img[4..8].copy_from_slice(&(s.base() + 0x101).to_le_bytes());
        let h = SlotHeader { link: s.base(), board: BOARD_ID, version: 0x0001_0100, flags: 0 };
        img[HEADER_OFFSET..HEADER_OFFSET + HEADER_LEN].copy_from_slice(&h.encode());
        img
    }

    fn commit(f: &mut SimFlash, s: Slot, seq: u32) {
        let img = slot_image(s);
        f.put(s.base(), &img);
        let c = SlotCommit { slot: s, seq, len: img.len() as u32, crc: crc::crc32(&img), board: BOARD_ID, version: 0x0001_0100 };
        f.put(s.record(), &c.encode());
    }

    fn slots(f: &SimFlash) -> [SlotState; 2] {
        Slot::ALL.map(|s| slot::check(s, f.bytes(s.record(), 0x24), f.bytes(s.base(), SLOT_SIZE as usize), crc::crc32))
    }

    struct Setup {
        f: SimFlash,
        stage0: Vec<u8>,
        rec: [u8; RECORD_LEN],
    }

    /// The flash before the install: a bootloader region, slot A committed,
    /// an application, "BOOT".
    fn before(region: &[u8]) -> Setup {
        let mut f = SimFlash::new();
        f.put(FLASH_BASE, region);
        commit(&mut f, Slot::A, 1);
        let app: Vec<u8> = (0..4096u32).map(|i| (i * 7) as u8).collect();
        f.put(APP_BASE, &app);
        f.put(MARKER, &MARKER_BOOT.to_le_bytes());
        let stage0: Vec<u8> = (0..968u32).map(|i| (i * 13 + 1) as u8).collect();
        let rec = AppRecord { source: Source::Installer, len: app.len() as u32, crc: crc::crc32(&app), board: BOARD_ID, flags: 0 }.encode();
        Setup { f, stage0, rec }
    }

    fn put_half(f: &mut SimFlash, a: u32, v: u16) {
        f.put(a, &v.to_le_bytes());
    }

    fn copy(f: &SimFlash) -> SimFlash {
        let mut g = SimFlash::new();
        g.mem = f.mem.clone();
        g
    }

    #[test]
    fn fingerprints() {
        let Some(s) = stock() else { return };
        let st = before(&s);
        assert_eq!(variant(&st.f), Some(Variant::Stock));
        let at = |lo: u32, hi: u32| crc::crc32(&s[(lo - FLASH_BASE) as usize..(hi - FLASH_BASE) as usize]);
        assert_eq!((at(FLASH_BASE, DATA), at(DATA_END, SEPLOS_END), at(DATA, DATA_END)), (STOCK_CODE_CRC, STOCK_TAIL_CRC, STOCK_DATA_CRC));
        let w = before(&with_window(&s));
        assert_eq!(variant(&w.f), Some(Variant::Window));
        // The window image from tools/seplos_bl (when python runs here).
        let out = std::process::Command::new("python3")
            .args(["-c", "import sys; sys.path.insert(0, 'tools/osbl'); import osbl; sys.stdout.buffer.write(osbl.window_image(None))"])
            .current_dir(std::format!("{}/..", env!("CARGO_MANIFEST_DIR")))
            .output();
        if let Ok(o) = out {
            if o.stdout.len() == 0x8000 {
                assert!(o.stdout == with_window(&s), "WINDOW_CODE is bootwin.S as patch.py assembles it");
            }
        }
        // osbl.py's copy of the trampoline (its stock flash files).
        let out = std::process::Command::new("python3")
            .args(["-c", "import sys; sys.path.insert(0, 'tools/osbl'); import osbl; sys.stdout.buffer.write(osbl.trampoline())"])
            .current_dir(std::format!("{}/..", env!("CARGO_MANIFEST_DIR")))
            .output();
        if let Ok(o) = out {
            if o.status.success() {
                let t: Vec<u8> = TRAMPOLINE_CODE.iter().flat_map(|h| h.to_le_bytes()).collect();
                assert_eq!(o.stdout, t, "osbl.py's trampoline");
            }
        }
    }

    /// The stock bootloader's layout as the stock variant relies on it.
    #[test]
    fn the_stock_layout() {
        let target = |src: u32, h: [u16; 2]| {
            let s = (h[0] >> 10 & 1) as u32;
            let (j1, j2) = ((h[1] >> 13 & 1) as u32, (h[1] >> 11 & 1) as u32);
            let (i1, i2) = (!(j1 ^ s) & 1, !(j2 ^ s) & 1);
            let imm = s << 24 | i1 << 23 | i2 << 22 | ((h[0] & 0x3FF) as u32) << 12 | ((h[1] & 0x7FF) as u32) << 1;
            let off = ((imm << 7) as i32) >> 7;
            src.wrapping_add(4).wrapping_add(off as u32)
        };
        let t = &TRAMPOLINE_CODE;
        assert_eq!(target(TRAMPOLINE, [t[0], t[1]]), WINDOW);
        assert_eq!(target(TRAMPOLINE + 6, [t[3], t[4]]), SEPLOS_FRAMES);
        assert_eq!(target(TRAMPOLINE + 12, [t[6], t[7]]), SEPLOS_OTHER);
        assert_eq!(target(TRAMPOLINE + 16, [t[8], t[9]]), SEPLOS_IDLE);
        assert_eq!(thumb_bl(MAIN_CALL, SEPLOS_START_APP), [0xF7FE, 0xFD7D], "the stock call");
        // The literal is 4-aligned and both ldr reach it; the loop closes.
        let lit = TRAMPOLINE + 24;
        assert_eq!((lit % 4, t[12], t[13]), (0, 0x002C, 0x2000));
        assert_eq!(((TRAMPOLINE + 4 + 4) & !3) + 4 * (t[2] & 0xFF) as u32, lit);
        assert_eq!(((TRAMPOLINE + 10 + 4) & !3) + 4 * (t[5] & 0xFF) as u32, lit);
        assert_eq!(TRAMPOLINE + 20 + 4 - 2 * (0x800 - (t[10] & 0x7FF)) as u32, TRAMPOLINE + 4);
        assert!(TRAMPOLINE_END <= PAD);
        let Some(s) = stock() else { return };
        let at = |a: u32| u16::from_le_bytes([s[(a - FLASH_BASE) as usize], s[(a - FLASH_BASE) as usize + 1]]);
        // The Seplos loop and its literal; main's call of the marker check.
        assert_eq!((at(MAIN_LOOP), at(MAIN_LOOP + 6), at(LOOP_BRANCH)), (0x4804, 0x4802, LOOP_ORIG));
        assert_eq!(LOOP_BRANCH + 4 - 2 * (0x800 - (LOOP_ORIG & 0x7FF)) as u32, MAIN_LOOP);
        assert_eq!((at(MAIN_LOOP_LITERAL), at(MAIN_LOOP_LITERAL + 2), MAIN_LOOP_LITERAL + 4), (0x002C, 0x2000, DATA));
        for (k, (a, dst)) in [(MAIN_LOOP + 2, SEPLOS_FRAMES), (MAIN_LOOP + 8, SEPLOS_OTHER), (MAIN_LOOP + 12, SEPLOS_IDLE), (MAIN_CALL, SEPLOS_START_APP)].into_iter().enumerate() {
            assert_eq!([at(a), at(a + 2)], thumb_bl(a, dst), "call {k}");
        }
        // Erased after the Seplos code.
        assert!(s[(SEPLOS_END - FLASH_BASE) as usize..].iter().all(|&b| b == 0xFF));
        // Nothing in the bootloader points into the data but the three
        // download-mode users (SysTick's LED patterns, the 0x1519 template,
        // the CRC-16 tables); the clock constant after it is kept.
        let mut refs = Vec::new();
        for i in (0..(SEPLOS_END - FLASH_BASE) as usize).step_by(2) {
            let w = u32::from_le_bytes([s[i], s[i + 1], s[i + 2], s[i + 3]]);
            if (DATA..DATA_END).contains(&w) {
                refs.push((FLASH_BASE + i as u32, w));
            }
        }
        assert_eq!(refs, [(0x0800_03E0, 0x0800_17D9), (0x0800_0820, 0x0800_17C4), (0x0800_16E0, 0x0800_17CE)]);
        // The slide: after the loop's literal (movs r4, r5; movs r0, #0),
        // the zeroed data (movs r0, r0), the tail is harmless as code.
        for a in (DATA_END..SEPLOS_END).step_by(2) {
            assert!(slide_harmless(a, at(a)), "{a:#x}: {:#06x}", at(a));
        }
        assert!(slide_harmless(MAIN_LOOP_LITERAL, at(MAIN_LOOP_LITERAL)) && at(MAIN_LOOP_LITERAL + 2) == 0x2000);
    }

    /// Program `w` in part: of the bits it clears, only `cleared`.
    fn partial(f: &mut SimFlash, w: &Write, cleared: u16) {
        let old = half(f, w.addr);
        put_half(f, w.addr, old & !cleared);
    }

    /// The non-empty subsets of `bits` to try: all of them up to 2^12,
    /// else the single bits, their complements and a spread of others.
    fn subsets(bits: u16) -> Vec<u16> {
        let n = bits.count_ones();
        let mut out = Vec::new();
        if n <= 12 {
            let mut sub = bits;
            while sub != 0 {
                out.push(sub);
                sub = (sub - 1) & bits;
            }
        } else {
            for b in 0..16 {
                if bits >> b & 1 == 1 {
                    out.push(1 << b);
                    out.push(bits & !(1 << b));
                }
            }
            let mut x = 0x9E37u16;
            for _ in 0..64 {
                x = x.wrapping_mul(25173).wrapping_add(13849);
                if x & bits != 0 {
                    out.push(x & bits);
                }
            }
        }
        out
    }

    /// Install from `region`: after every program (a cut), and for partial
    /// values of the programs over programmed half-words, the start goes
    /// where it went before or where the install leads; and the install
    /// resumes to the same flash.
    fn every_state(region: &[u8], v: Variant) {
        let Setup { f: base, stage0, rec } = before(region);
        assert_eq!(check(&base, &stage0, &rec, &slots(&base)), Ok(v));
        assert_eq!(boot_path(&base, &stage0), Boot::App);
        let writes: Vec<Write> = plan(v, &stage0, &rec).collect();
        let mut full = copy(&base);
        let n = run(&mut full, v, writes.iter().copied()).unwrap();
        assert_eq!(n as usize, writes.iter().filter(|w| half(&base, w.addr) != w.value).count());
        assert_eq!(done_steps(&full, Some(v), &stage0), step::all(v));
        assert_eq!(boot_path(&full, &stage0), Boot::Stage0);
        assert!(window_reached(&full));
        // Only the planned half-words changed.
        for k in (0..base.mem.len()).step_by(2) {
            if base.mem[k..k + 2] != full.mem[k..k + 2] {
                let a = FLASH_BASE + k as u32;
                assert!(writes.iter().any(|w| w.addr == a), "{a:#x}");
            }
        }
        let mut cur = copy(&base);
        for (i, w) in writes.iter().enumerate() {
            // A cut before this program: boots, the check passes, resumes.
            assert_eq!(boot_path(&cur, &stage0), Boot::App, "before write {i} at {:#x}", w.addr);
            assert_eq!(check(&cur, &stage0, &rec, &slots(&cur)), Ok(v), "before write {i}");
            if i % 97 == 0 {
                let mut g = copy(&cur);
                run(&mut g, v, writes.iter().copied()).unwrap();
                assert!(g.mem == full.mem, "resumed after {i}");
            }
            // The program over a programmed half-word, half done.
            let old = half(&cur, w.addr);
            if old != 0xFFFF {
                assert_eq!(w.value, 0, "only zero-writes over programmed flash");
                let window_bcc = v == Variant::Window && w.addr == WINDOW_BCC;
                for sub in subsets(old) {
                    let mut g = copy(&cur);
                    partial(&mut g, w, sub);
                    let b = boot_path(&g, &stage0);
                    if w.addr == MARKER {
                        // Any partial value is "not BOOT": stage 0's path is complete.
                        assert_eq!(b, Boot::Stage0, "marker partial {sub:#x}");
                    } else if window_bcc {
                        // The window variant's one exposure (its landing pad).
                        assert!(matches!(b, Boot::App | Boot::Unknown(WINDOW_BCC)));
                    } else {
                        assert_eq!(b, Boot::App, "{:#x} partial {sub:#x}", w.addr);
                    }
                    if sub % 7 == 0 || w.addr == MARKER || w.addr == LOOP_BRANCH {
                        assert_eq!(check(&g, &stage0, &rec, &slots(&g)), Ok(v), "{:#x} partial {sub:#x}", w.addr);
                        let mut r = copy(&g);
                        run(&mut r, v, writes.iter().copied()).unwrap();
                        assert!(r.mem == full.mem, "{:#x} partial {sub:#x} resumed", w.addr);
                    }
                }
            }
            run(&mut cur, v, [*w].into_iter()).unwrap();
        }
        assert!(cur.mem == full.mem);
        // After the switch, the download path too (an application asking
        // for an update erases the marker page): stage 0.
        let mut g = copy(&full);
        g.mem[(MARKER - FLASH_BASE) as usize..][..0x800].fill(0xFF);
        assert_eq!(boot_path(&g, &stage0), Boot::Stage0);
        // A second run changes nothing.
        let mut again = copy(&full);
        assert_eq!(check(&again, &stage0, &rec, &slots(&again)), Ok(v));
        assert_eq!(run(&mut again, v, plan(v, &stage0, &rec)), Ok(0));
    }

    #[test]
    fn stock_every_state_boots() {
        let Some(s) = stock() else { return };
        every_state(&s, Variant::Stock);
    }

    #[test]
    fn window_every_state_boots() {
        let Some(s) = stock() else { return };
        every_state(&with_window(&s), Variant::Window);
    }

    #[test]
    fn stock_order_and_download_path() {
        let Some(s) = stock() else { return };
        let st = before(&s);
        let w: Vec<Write> = plan(Variant::Stock, &st.stage0, &st.rec).collect();
        let at = |a: u32| w.iter().position(|x| x.addr == a).unwrap();
        assert!(at(PAD) < at(TRAMPOLINE) && at(TRAMPOLINE) < at(WINDOW) && at(WINDOW_POP) < at(STAGE0));
        assert!(at(STAGE0 + 966) < at(DATA) && at(DATA_END - 2) < at(LOOP_BRANCH) && at(LOOP_BRANCH) < at(APP_RECORD));
        assert_eq!(at(MARKER), w.len() - 1);
        assert!(!w.iter().any(|x| x.addr < LOOP_BRANCH || (x.addr >= DATA_END && x.addr < SEPLOS_END)), "nothing a BOOT start runs");
        // Every point before the branch: the download path is Seplos's own.
        for k in [at(TRAMPOLINE), at(STAGE0), at(DATA), at(DATA) + 100, at(LOOP_BRANCH)] {
            let mut f = copy(&st.f);
            run(&mut f, Variant::Stock, w[..k].iter().copied()).unwrap();
            f.mem[(MARKER - FLASH_BASE) as usize..][..4].fill(0xFF);
            assert_eq!(boot_path(&f, &st.stage0), Boot::SeplosDownload, "{k}");
            assert!(!window_reached(&f));
        }
        // The branch zeroed in part (a cut in it): download mode undefined,
        // a "BOOT" start unchanged, and the install goes on.
        let mut f = copy(&st.f);
        run(&mut f, Variant::Stock, w[..at(LOOP_BRANCH)].iter().copied()).unwrap();
        put_half(&mut f, LOOP_BRANCH, LOOP_ORIG & !0x0600);
        assert_eq!(boot_path(&f, &st.stage0), Boot::App);
        assert_eq!(check(&f, &st.stage0, &st.rec, &slots(&f)), Ok(Variant::Stock));
    }

    #[test]
    fn refused_states() {
        let Some(s) = stock() else { return };
        let Setup { f, stage0, rec } = before(&s);
        let chk = |g: &SimFlash, s0: &[u8]| check(g, s0, &rec, &slots(g));
        assert_eq!(chk(&f, &[]), Err(InstallError::Size));
        assert_eq!(chk(&f, &std::vec![0u8; STAGE0_MAX + 2]), Err(InstallError::Size));
        // One byte of the Seplos bootloader changed (another version, a patch).
        for a in [0x0800_0100u32, MAIN_CALL, 0x0800_17D0, 0x0800_19DC, 0x0800_1A2A] {
            let mut g = copy(&f);
            let x = g.bytes(a, 1)[0] ^ 0x01;
            g.put(a, &[x]);
            assert_eq!(chk(&g, &stage0), Err(InstallError::Bootloader), "{a:#x}");
        }
        // The data zeroed before the install's code is in place: not ours.
        let mut g = copy(&f);
        put_half(&mut g, DATA, 0);
        assert_eq!(chk(&g, &stage0), Err(InstallError::Bootloader));
        // An erased bootloader.
        let mut g = copy(&f);
        g.mem[..0x2000].fill(0xFF);
        assert_eq!(chk(&g, &stage0), Err(InstallError::Bootloader));
        // Something in the gap, the window, stage 0's area.
        for (a, v) in [(SEPLOS_END + 0x40, 0x1234u16), (TRAMPOLINE, 0x1234), (WINDOW, 0x1234), (STAGE0 + 10, 0x1212)] {
            let mut g = copy(&f);
            put_half(&mut g, a, v);
            assert_eq!(chk(&g, &stage0), Err(InstallError::Stage0Area), "{a:#x}");
        }
        let mut g = copy(&f);
        put_half(&mut g, TRAMPOLINE, TRAMPOLINE_CODE[0]);
        put_half(&mut g, WINDOW, window_half(WINDOW, true));
        put_half(&mut g, WINDOW_POP, 0x0110);
        assert_eq!(chk(&g, &stage0), Ok(Variant::Stock), "in part, a half-done zero-write");
        // The window variant does not take a trampoline.
        let w = before(&with_window(&s));
        let mut g = copy(&w.f);
        put_half(&mut g, TRAMPOLINE, TRAMPOLINE_CODE[0]);
        assert_eq!(chk(&g, &stage0), Err(InstallError::Stage0Area));
        // A window variant's bcc in part (a cut): taken, resumable.
        let mut g = copy(&w.f);
        put_half(&mut g, WINDOW_BCC, BCC_ORIG & !0x0300);
        assert_eq!(chk(&g, &stage0), Ok(Variant::Window));
        // Slots, marker, record.
        let mut g = copy(&f);
        g.put(Slot::A.record(), &[0]);
        assert_eq!(chk(&g, &stage0), Err(InstallError::Slots));
        let mut g = copy(&f);
        commit(&mut g, Slot::B, 2);
        assert_eq!(chk(&g, &stage0), Err(InstallError::Slots));
        let mut g = copy(&f);
        g.put(MARKER, &[0xFF; 4]);
        assert_eq!(chk(&g, &stage0), Err(InstallError::Marker));
        let mut g = copy(&f);
        put_half(&mut g, MARKER, 0x4F44);
        assert_eq!(chk(&g, &stage0), Ok(Variant::Stock), "the marker in part");
        let mut g = copy(&f);
        g.put(APP_RECORD + 4, &[0]);
        assert_eq!(chk(&g, &stage0), Err(InstallError::AppRecord));
    }

    #[test]
    fn the_guard_admits_only_the_install() {
        let w = |addr, value| Write { addr, value };
        for v in [Variant::Stock, Variant::Window] {
            assert!(allowed(v, &w(PAD, 0xBF00), 0xFFFF) && allowed(v, &w(PAD_BL + 4, 0xE013), 0xFFFF));
            assert!(!allowed(v, &w(PAD, 0x1234), 0xFFFF) && !allowed(v, &w(PAD, 0xBF00), 0x1234));
            assert!(!allowed(v, &w(PAD - 2, 0xBF00), 0xFFFF) && !allowed(v, &w(PAD_END, 0), 0xFFFF));
            assert!(allowed(v, &w(STAGE0, 0x1234), 0xFFFF) && !allowed(v, &w(STAGE0, 0x1234), 0x1200));
            assert!(allowed(v, &w(STAGE0_END - 2, 1), 0xFFFF) && !allowed(v, &w(STAGE0_END, 1), 0xFFFF));
            assert!(allowed(v, &w(MARKER, 0), 0x4F54) && allowed(v, &w(MARKER, 0), 0x0F14) && !allowed(v, &w(MARKER, 0), 0x1234));
            assert!(!allowed(v, &w(MARKER + 2, 0), 0x424F) && !allowed(v, &w(MARKER, 1), 0x4F54));
            assert!(allowed(v, &w(APP_RECORD, 0x4F53), 0xFFFF) && !allowed(v, &w(APP_RECORD + RECORD_LEN as u32, 0), 0xFFFF));
            assert!(!allowed(v, &w(STAGE0 + 1, 0), 0xFFFF), "odd");
            for a in [FLASH_BASE, 0x0800_1A00, MAIN_CALL, MAIN_CALL + 2, MAIN_LOOP, DATA_END, Slot::A.base(), Slot::B.record(), APP_BASE, 0x0803_E000] {
                assert!(!allowed(v, &w(a, 0), 0xFFFF) && !allowed(v, &w(a, 0), 0x1234), "{v:?} {a:#x}");
            }
        }
        // Stock only: the trampoline, the window, the data, the branch.
        let s = Variant::Stock;
        assert!(allowed(s, &w(TRAMPOLINE, TRAMPOLINE_CODE[0]), 0xFFFF) && !allowed(s, &w(TRAMPOLINE, 0xBF00), 0xFFFF));
        assert!(!allowed(Variant::Window, &w(TRAMPOLINE, TRAMPOLINE_CODE[0]), 0xFFFF));
        assert!(allowed(s, &w(WINDOW, 0xB510), 0xFFFF) && !allowed(s, &w(WINDOW, 0xB511), 0xFFFF));
        assert!(!allowed(Variant::Window, &w(WINDOW, 0xB510), 0xFFFF));
        assert!(allowed(s, &w(WINDOW_BCC, 0), 0xFFFF) && allowed(s, &w(WINDOW_POP, 0), 0x0010) && !allowed(s, &w(WINDOW_BCC, BCC_ORIG), 0xFFFF));
        assert!(allowed(s, &w(LOOP_BRANCH, 0), LOOP_ORIG) && allowed(s, &w(LOOP_BRANCH, 0), 0xE1F0));
        assert!(!allowed(s, &w(LOOP_BRANCH, 0xE176), LOOP_ORIG) && !allowed(s, &w(LOOP_BRANCH, 0), 0x1234));
        assert!(allowed(s, &w(DATA, 0), 0x1020) && allowed(s, &w(DATA_END - 2, 0), 0x0040) && !allowed(s, &w(DATA, 1), 0x1020));
        assert!(!allowed(Variant::Window, &w(LOOP_BRANCH, 0), LOOP_ORIG) && !allowed(Variant::Window, &w(DATA, 0), 0x1020));
        // Window only: the zero-writes over their originals.
        let v = Variant::Window;
        assert!(allowed(v, &w(WINDOW_BCC, 0), BCC_ORIG) && !allowed(v, &w(WINDOW_BCC, 0), 0x1234) && !allowed(v, &w(WINDOW_BCC, 5), BCC_ORIG));
        assert!(allowed(v, &w(WINDOW_POP, 0), POP_ORIG) && !allowed(v, &w(WINDOW_POP, 0), BCC_ORIG));
        // The whole flash: the stock guard admits the plan's half-words,
        // stage 0's area and the record's place, nothing else.
        let Some(st) = stock() else { return };
        let Setup { stage0, rec, .. } = before(&st);
        let planned: std::collections::BTreeSet<u32> = plan(s, &stage0, &rec).map(|w| w.addr).collect();
        for a in (FLASH_BASE..0x0804_0000).step_by(2) {
            let any = [0u16, 0x1234, 0xBF00, TRAMPOLINE_CODE[0]].iter().any(|&x| [0xFFFF, LOOP_ORIG, 0x4F54].iter().any(|&o| allowed(s, &w(a, x), o)));
            if any {
                let free = (STAGE0..STAGE0_END).contains(&a) || (APP_RECORD..APP_RECORD + RECORD_LEN as u32).contains(&a);
                assert!(free || planned.contains(&a), "{a:#x}");
            }
        }
    }
}
