//! The clone flash probe (not in C): the checks `bootloader/DESIGN.md`
//! ("Before any hardware step") asks of the development pack's MCU before the
//! Rust bootloader goes on it, run by the normal firmware on a scratch
//! page, on command only (`TODO.md`, the Rust bootloader on the development pack,
//! step 2).
//!
//! **The page**: 0x0803C800-0x0803CFFF, the last application page before
//! the marker page. Refused when the running image (the linker's end of
//! flash plus a trailer, or the AppRecord's length) reaches it; left
//! erased at the end. An address guard of its own ([`erase_allowed`],
//! [`program_allowed`]) admits that page only, in the flash routine too,
//! and only while a probe runs (`hal::ARMED`).
//!
//! **The checks**, each logged and kept in the status registers:
//! 1. erase the page: time, FLASH_SR/CR after it, the page reads 0xFF;
//! 2. program [`PATTERN`] into erased flash: time, SR/CR, read-back;
//! 3. program 0x0000 over that programmed half-word (what the zero-erase
//!    install depends on): SR (PGERR or not), read-back;
//! 4. program [`FIRST`] into erased flash, then [`OVER`] over it (bits
//!    0 -> 1 among them): RM0008 says PGERR and unchanged; what the clone
//!    does is recorded;
//! 5. FLASH_SR/CR after each operation (BSY, PGERR, WRPRTERR, EOP; LOCK,
//!    PG, PER) are kept with it;
//! 6. SysTick COUNTFLAG with PRIMASK set: SysTick (unused here: embassy's
//!    time driver is TIM4, `boot::reset_core_state` stops SysTick) runs
//!    without its interrupt at 0.5 ms, interrupts masked for at most ~2 ms
//!    while COUNTFLAG is polled twice, then its registers are restored;
//! 7. a marker in BKP DR1 (free: the bootloader owns DR34-DR42, C uses
//!    none), under DBP; every start logs whether it is there, with RCC_CSR,
//!    so a 0x1518 reset and a power cycle show what survives;
//! 8. erase the page again: it reads 0xFF.
//!
//! Modbus (any port), next to the bootloader channel's block:
//!
//! | Register | | What |
//! |---|---|---|
//! | FC10 0xB080 | 2 | unlock: 0x5052 0x4F42 ("PROB"); 30 s to start |
//! | FC10 0xB082 | 1 | start: 0x5354 ("ST"); exception 04 when refused (0xB091 says why) |
//! | FC04 0xB090-0xB0BE | | the results ([`Results::words`]) |

use crate::shared::Shared;

/// The probe's state and results.
pub static PROBE: Shared<Results> = Shared::new(Results::new());

/// The scratch page and its end (the marker page follows).
pub const PAGE: u32 = 0x0803_C800;
pub const PAGE_END: u32 = bootimage::layout::MARKER;
const _: () = assert!(PAGE + bootimage::layout::PAGE_SIZE == PAGE_END);
/// The half-words the checks program.
pub const PATTERN_AT: u32 = PAGE + 0x10;
pub const PATTERN: u16 = 0xA55A;
pub const OVER_AT: u32 = PAGE + 0x20;
pub const FIRST: u16 = 0x1234;
pub const OVER: u16 = 0x4321;
/// The BKP data register and the marker of check 7.
pub const BKP_DR: u32 = 1;
pub const BKP_MARKER: u16 = 0x50B1;

pub const KEY: [u16; 2] = [0x5052, 0x4F42];
pub const START: u16 = 0x5354;
/// An unlock waits this many 100 ms ticks for the start.
pub const UNLOCK_TICKS: u16 = 300;

pub mod reg {
    pub const UNLOCK: u16 = 0xB080;
    pub const START: u16 = 0xB082;
    pub const STATUS: u16 = 0xB090;
    pub const STATUS_END: u16 = 0xB0BF;
    pub const fn ours(addr: u16) -> bool {
        addr >= 0xB080 && addr < 0xB0C0
    }
}

/// The probe's own guard: the scratch page only.
pub fn erase_allowed(page: u32) -> bool {
    page == PAGE
}

pub fn program_allowed(addr: u32) -> bool {
    addr % 2 == 0 && addr >= PAGE && addr + 2 <= PAGE_END
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u16)]
pub enum State {
    #[default]
    Idle = 0,
    Unlocked = 1,
    /// Started: the update task runs it.
    Requested = 2,
    Running = 3,
    Done = 4,
    Failed = 5,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u16)]
pub enum Error {
    #[default]
    None = 0,
    BadKey = 1,
    WrongState = 2,
    /// The pack's preconditions (0xB092, as the bootloader channel's).
    Preconditions = 3,
    /// The running image reaches the scratch page (its end in 0xB093).
    ImageReachesPage = 4,
    /// The page did not read erased at the end.
    NotErased = 5,
    Timeout = 6,
    /// The bootloader channel is writing.
    Busy = 7,
}

/// One flash operation: its time, FLASH_SR and CR right after it (before
/// the flags are cleared), and the value read back (an erase: the first
/// half-word offset that is not 0xFFFF, or 0xFFFF when all are).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Op {
    pub us: u32,
    pub sr: u16,
    pub cr: u16,
    pub value: u16,
}

/// The operations, in order: [`ERASE1`] .. [`ERASE2`].
pub const ERASE1: usize = 0;
pub const PROGRAM: usize = 1;
pub const ZERO: usize = 2;
pub const FIRST_OP: usize = 3;
pub const OVER_OP: usize = 4;
pub const ERASE2: usize = 5;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct SysTick {
    /// COUNTFLAG seen with PRIMASK set (0 no, 1 once, 2 twice).
    pub seen: u16,
    /// Poll loops to the first flag, and between the first and second.
    pub loops_first: u32,
    pub loops_between: u32,
    /// SysTick's CSR before; 1 when CSR and RVR read back as before.
    pub csr_before: u16,
    pub restored: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Results {
    pub state: State,
    pub error: Error,
    pub failing: u16,
    pub image_end: u32,
    /// The last check done (1-8).
    pub step: u16,
    pub ops: [Op; 6],
    pub systick: SysTick,
    /// DR1 at this start, RCC_CSR at this start, DR1 after the write.
    pub bkp_at_start: u16,
    pub csr_at_start: u32,
    pub bkp_written: u16,
    idle: u16,
}

impl Results {
    pub const fn new() -> Self {
        Results {
            state: State::Idle,
            error: Error::None,
            failing: 0,
            image_end: 0,
            step: 0,
            ops: [Op { us: 0, sr: 0, cr: 0, value: 0 }; 6],
            systick: SysTick { seen: 0, loops_first: 0, loops_between: 0, csr_before: 0, restored: 0 },
            bkp_at_start: 0,
            csr_at_start: 0,
            bkp_written: 0,
            idle: 0,
        }
    }

    /// FC10 0xB080.
    pub fn unlock(&mut self, key: [u16; 2]) -> Result<(), Error> {
        if matches!(self.state, State::Requested | State::Running) {
            return Err(Error::WrongState);
        }
        if key != KEY {
            self.error = Error::BadKey;
            return Err(Error::BadKey);
        }
        let (bkp, csr) = (self.bkp_at_start, self.csr_at_start);
        *self = Results { state: State::Unlocked, bkp_at_start: bkp, csr_at_start: csr, ..Results::new() };
        Ok(())
    }

    /// FC10 0xB082: `failing` the preconditions now, `image_end` the
    /// running image's end, `busy` the bootloader channel writing.
    pub fn start(&mut self, value: u16, failing: u16, image_end: u32, busy: bool) -> Result<(), Error> {
        let refuse = |s: &mut Self, e: Error| {
            s.error = e;
            Err(e)
        };
        if self.state != State::Unlocked || value != START {
            return refuse(self, Error::WrongState);
        }
        self.failing = failing;
        self.image_end = image_end;
        if busy {
            return refuse(self, Error::Busy);
        }
        if failing != 0 {
            return refuse(self, Error::Preconditions);
        }
        if image_end > PAGE {
            return refuse(self, Error::ImageReachesPage);
        }
        self.state = State::Requested;
        Ok(())
    }

    /// Every 100 ms: an unlock without a start ends after 30 s.
    pub fn tick(&mut self) {
        if self.state == State::Unlocked {
            self.idle += 1;
            if self.idle >= UNLOCK_TICKS {
                self.state = State::Idle;
                self.error = Error::Timeout;
            }
        }
    }

    /// The update task takes a started probe.
    pub fn take(&mut self) -> bool {
        if self.state == State::Requested {
            self.state = State::Running;
            return true;
        }
        false
    }

    /// The status registers 0xB090.. ([`reg::STATUS`]).
    pub fn words(&self) -> [u16; (reg::STATUS_END - reg::STATUS) as usize] {
        let mut w = [0u16; (reg::STATUS_END - reg::STATUS) as usize];
        let hi = |v: u32| (v >> 16) as u16;
        w[0] = self.state as u16;
        w[1] = self.error as u16;
        w[2] = self.failing;
        w[3] = hi(self.image_end);
        w[4] = self.image_end as u16;
        w[5] = self.step;
        for (k, o) in self.ops.iter().enumerate() {
            let b = 6 + 5 * k;
            w[b..b + 5].copy_from_slice(&[hi(o.us), o.us as u16, o.sr, o.cr, o.value]);
        }
        let s = &self.systick;
        w[0x24..0x2B].copy_from_slice(&[
            s.seen,
            hi(s.loops_first),
            s.loops_first as u16,
            hi(s.loops_between),
            s.loops_between as u16,
            s.restored,
            s.csr_before,
        ]);
        w[0x2B] = self.bkp_at_start;
        w[0x2C] = hi(self.csr_at_start);
        w[0x2D] = self.csr_at_start as u16;
        w[0x2E] = self.bkp_written;
        w
    }
}

/// The running image's end: the linker's end of flash plus a trailer
/// (`tools/mkimage.py`, 16-aligned, 32 bytes), or the AppRecord's length
/// (`bootimage::app`) when that reaches further.
pub fn image_end(linker_end: u32, record_len: Option<u32>) -> u32 {
    let with_trailer = ((linker_end + 15) & !15) + 32;
    let from_record = record_len.map_or(0, |len| bootimage::layout::APP_BASE + len + 32);
    with_trailer.max(from_record)
}

/// The status registers' read (FC04 within 0xB090..0xB0BE).
pub fn read(r: &Results, addr: u16, count: u16, out: &mut [u8]) -> Result<usize, u8> {
    use crate::comms::modbus::map::exception::ILLEGAL_DATA_ADDRESS;
    let end = addr as u32 + count as u32;
    if count == 0 || addr < reg::STATUS || end > reg::STATUS_END as u32 || out.len() < 2 * count as usize {
        return Err(ILLEGAL_DATA_ADDRESS);
    }
    let w = r.words();
    let from = (addr - reg::STATUS) as usize;
    for (k, v) in w[from..from + count as usize].iter().enumerate() {
        out[2 * k..2 * k + 2].copy_from_slice(&v.to_be_bytes());
    }
    Ok(2 * count as usize)
}

/// FC04 / FC10 on the probe's registers (`bl_update::read` / `write`
/// route them here): the start takes the pack's preconditions as a slot
/// write does (`bl_update::failing_now`: the update task, which runs the
/// probe, must be running), the running image's end, and whether the
/// bootloader channel is writing.
pub fn modbus_write(addr: u16, data: &[u8], failing: u16, image_end: u32, busy: bool) -> Result<(), u8> {
    use crate::comms::modbus::map::exception::{ILLEGAL_DATA_ADDRESS, SLAVE_FAILURE};
    let word = |i: usize| u16::from_be_bytes([data[2 * i], data[2 * i + 1]]);
    let r = match (addr, data.len()) {
        (reg::UNLOCK, 4) => PROBE.with(|p| p.unlock([word(0), word(1)])),
        (reg::START, 2) => PROBE.with(|p| p.start(word(0), failing, image_end, busy)),
        _ => return Err(ILLEGAL_DATA_ADDRESS),
    };
    r.map_err(|_| SLAVE_FAILURE)
}

pub fn modbus_read(addr: u16, count: u16, out: &mut [u8]) -> Result<usize, u8> {
    PROBE.with(|p| read(p, addr, count, out))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_guard_admits_the_scratch_page_only() {
        let mut n = 0;
        for a in (0x0800_0000u32..0x0804_0000).step_by(2) {
            if program_allowed(a) {
                n += 1;
                assert!((PAGE..PAGE_END).contains(&a));
            }
            if a % 0x800 == 0 {
                assert_eq!(erase_allowed(a), a == PAGE, "{a:#x}");
            }
        }
        assert_eq!(n, 1024);
        for a in [PAGE + 1, PAGE_END, PAGE - 2, bootimage::layout::MARKER, bootimage::layout::CONFIG, 0x0800_8000] {
            assert!(!program_allowed(a), "{a:#x}");
        }
        assert!(!erase_allowed(PAGE + 2) && !erase_allowed(bootimage::layout::MARKER));
    }

    #[test]
    fn unlock_start_and_refusals() {
        let mut r = Results::new();
        assert_eq!(r.start(START, 0, 0x0803_0000, false), Err(Error::WrongState), "no unlock");
        assert_eq!(r.unlock([0x5052, 0x4F43]), Err(Error::BadKey));
        r.unlock(KEY).unwrap();
        assert_eq!(r.start(1, 0, 0x0803_0000, false), Err(Error::WrongState), "the start value");
        assert_eq!(r.start(START, 0x0010, 0x0803_0000, false), Err(Error::Preconditions));
        assert_eq!(r.start(START, 0, PAGE + 4, false), Err(Error::ImageReachesPage));
        assert_eq!(r.start(START, 0, 0x0803_0000, true), Err(Error::Busy));
        assert_eq!(r.state, State::Unlocked, "refusals keep the unlock");
        r.start(START, 0, PAGE, false).unwrap();
        assert_eq!(r.state, State::Requested);
        assert_eq!(r.unlock(KEY), Err(Error::WrongState), "not while it runs");
        assert!(r.take());
        assert!(!r.take());
        assert_eq!(r.state, State::Running);
    }

    #[test]
    fn unlock_times_out() {
        let mut r = Results::new();
        r.unlock(KEY).unwrap();
        for _ in 0..UNLOCK_TICKS - 1 {
            r.tick();
        }
        assert_eq!(r.state, State::Unlocked);
        r.tick();
        assert_eq!((r.state, r.error), (State::Idle, Error::Timeout));
    }

    #[test]
    fn image_end_with_trailer_and_record() {
        assert_eq!(image_end(0x0803_5BA4, None), 0x0803_5BB0 + 32);
        assert_eq!(image_end(0x0803_5BB0, Some(0x2_DBB0)), 0x0803_5BB0 + 32);
        assert_eq!(image_end(0x0802_0000, Some(0x3_4800)), 0x0803_C800 + 32, "a record past the linker's end");
    }

    #[test]
    fn status_words() {
        let mut r = Results::new();
        r.bkp_at_start = BKP_MARKER;
        r.csr_at_start = 0x0C00_0000;
        r.unlock(KEY).unwrap();
        r.ops[ZERO] = Op { us: 70, sr: 0x20, cr: 0x80, value: 0 };
        r.systick = SysTick { seen: 2, loops_first: 0x1_0002, loops_between: 3, csr_before: 0, restored: 1 };
        let w = r.words();
        assert_eq!(&w[..2], &[1, 0]);
        assert_eq!(&w[6 + 10..6 + 15], &[0, 70, 0x20, 0x80, 0]);
        assert_eq!(&w[0x24..0x2B], &[2, 1, 2, 0, 3, 1, 0]);
        assert_eq!(&w[0x2B..0x2F], &[BKP_MARKER, 0x0C00, 0, 0]);
        let mut out = [0u8; 100];
        assert_eq!(read(&r, reg::STATUS, 0x2F, &mut out), Ok(0x5E));
        assert!(read(&r, reg::STATUS, 0x30, &mut out).is_err());
    }
}

/// The hardware side: the flash operations behind the guard, SysTick,
/// BKP, and the run (from the update task).
#[cfg(feature = "hal")]
pub mod hal {
    use super::*;
    use core::sync::atomic::{AtomicBool, Ordering};
    use embassy_time::{Duration, Instant, Timer};

    use crate::platform::flash;

    use crate::comms::modbus::handler::SharedState;
    use crate::platform::bl_update::precond;

    /// True only while a probe runs: the flash routine's second guard.
    static ARMED: AtomicBool = AtomicBool::new(false);

    /// An erase may take 40 ms on an STM32F105, more on a GD32: 1 s, as the
    /// bootloader waits. Each BSY wait (`platform::flash`); an operation the
    /// controller stays busy for 1 s before is not started (its SR/CR are
    /// kept all the same).
    const ERASE_US: u32 = 1_000_000;
    const PROGRAM_US: u32 = 1_000;

    fn half(addr: u32) -> u16 {
        // SAFETY: an aligned half-word of the on-chip flash.
        unsafe { (addr as *const u16).read_volatile() }
    }

    /// The first half-word offset of the page that is not 0xFFFF, or 0xFFFF.
    fn first_not_erased() -> u16 {
        (0..(PAGE_END - PAGE) / 2).find(|k| half(PAGE + 2 * k) != 0xFFFF).map_or(0xFFFF, |k| (2 * k) as u16)
    }

    fn erase() -> Op {
        if !ARMED.load(Ordering::SeqCst) || !erase_allowed(PAGE) {
            return Op { value: 0xEEEE, ..Op::default() };
        }
        let unlocked = flash::Unlocked::new();
        let t0 = Instant::now();
        let s = flash::erase_page(PAGE, ERASE_US);
        let us = embassy_time::Instant::now().saturating_duration_since(t0).as_micros() as u32;
        drop(unlocked);
        Op { us, sr: s.sr, cr: s.cr, value: first_not_erased() }
    }

    fn program(addr: u32, value: u16) -> Op {
        if !ARMED.load(Ordering::SeqCst) || !program_allowed(addr) {
            return Op { value: 0xEEEE, ..Op::default() };
        }
        let unlocked = flash::Unlocked::new();
        let t0 = Instant::now();
        // The scratch page's half-word, guarded above.
        let s = flash::program_half(addr, value, PROGRAM_US);
        let us = embassy_time::Instant::now().saturating_duration_since(t0).as_micros() as u32;
        drop(unlocked);
        Op { us, sr: s.sr, cr: s.cr, value: half(addr) }
    }

    /// Check 6: COUNTFLAG polled with PRIMASK set; SysTick restored.
    fn systick() -> SysTick {
        const CSR: *mut u32 = 0xE000_E010 as *mut u32;
        const RVR: *mut u32 = 0xE000_E014 as *mut u32;
        const CVR: *mut u32 = 0xE000_E018 as *mut u32;
        const COUNTFLAG: u32 = 1 << 16;
        // SAFETY: the core's SysTick registers; nothing else uses SysTick
        // (embassy's time driver is TIM4; `boot::reset_core_state` stops it).
        unsafe {
            let (csr0, rvr0) = (CSR.read_volatile(), RVR.read_volatile());
            CSR.write_volatile(0);
            RVR.write_volatile(crate::SYSCLK_HZ / 2000 - 1); // 0.5 ms
            CVR.write_volatile(0);
            CSR.write_volatile(0b101); // enabled, the processor clock, no interrupt
            let limit = crate::cycles_us(1_800) / 8;
            let (mut seen, mut first, mut between, mut n) = (0u16, 0u32, 0u32, 0u32);
            cortex_m::interrupt::free(|_| {
                while n < limit && seen < 2 {
                    if CSR.read_volatile() & COUNTFLAG != 0 {
                        seen += 1;
                        if seen == 1 {
                            first = n;
                        } else {
                            between = n - first;
                        }
                    }
                    n += 1;
                }
            });
            CSR.write_volatile(0);
            RVR.write_volatile(rvr0);
            CVR.write_volatile(0);
            CSR.write_volatile(csr0 & 0b111);
            let restored = (CSR.read_volatile() & 0b111 == csr0 & 0b111 && RVR.read_volatile() == rvr0) as u16;
            SysTick { seen, loops_first: first, loops_between: between, csr_before: csr0 as u16, restored }
        }
    }

    /// Check 7: the marker into BKP DR1 (under DBP), read back.
    fn bkp() -> u16 {
        use embassy_stm32::pac;
        pac::RCC.apb1enr().modify(|w| {
            w.set_pwren(true);
            w.set_bkpen(true);
        });
        pac::PWR.cr().modify(|w| w.set_dbp(true));
        let dr = bootimage::bkp::dr(BKP_DR) as *mut u32;
        // SAFETY: a free backup data register, clocks on, writes allowed.
        let v = unsafe {
            dr.write_volatile(BKP_MARKER as u32);
            dr.read_volatile() as u16
        };
        pac::PWR.cr().modify(|w| w.set_dbp(false));
        v
    }

    /// At start (before embassy's init, BKP clocks on: `boot::check_at_boot`):
    /// DR1 and RCC_CSR for check 7.
    pub fn note_start(csr: u32) {
        // SAFETY: a backup data register, its clocks on (check_at_boot).
        let v = unsafe { (bootimage::bkp::dr(BKP_DR) as *const u32).read_volatile() } as u16;
        PROBE.with(|p| {
            p.bkp_at_start = v;
            p.csr_at_start = csr;
        });
    }

    /// The start's log line for check 7.
    pub fn log_start() {
        let (v, csr) = PROBE.with(|p| (p.bkp_at_start, p.csr_at_start));
        defmt::info!("flash probe: BKP DR1 0x{:04X} at this start ({}), RCC_CSR 0x{:08X}", v, if v == BKP_MARKER { "marker kept" } else { "no marker" }, csr);
    }

    /// The running image's end (`super::image_end`).
    pub fn running_image_end() -> u32 {
        use crate::platform::bl_update::guard::FlashView;
        let rec = bootimage::app::AppRecord::parse(crate::platform::bl_update::Mapped.bytes(bootimage::layout::APP_RECORD, bootimage::app::RECORD_LEN));
        image_end(crate::platform::bl_update::hal::app_end(), rec.map(|r| r.len))
    }

    fn live_failing(state: &SharedState) -> u16 {
        let system = crate::platform::bl_update::hal::system_failing(Instant::now().as_millis() as u32);
        state.runtime.with(|rt| state.config.with(|cfg| precond::failing(rt, cfg, system)))
    }

    fn store(step: u16, k: Option<(usize, Op)>) {
        PROBE.with(|p| {
            p.step = step;
            if let Some((k, o)) = k {
                p.ops[k] = o;
            }
        });
    }

    fn log_op(step: u16, what: &str, o: &Op) {
        defmt::info!("flash probe {}: {}: {} us, SR 0x{:02X}, CR 0x{:04X}, value 0x{:04X}", step, what, o.us, o.sr, o.cr, o.value);
    }

    /// The probe, from the update task (module docs).
    pub async fn run(state: &SharedState) {
        let failing = live_failing(state);
        if failing != 0 {
            PROBE.with(|p| {
                p.failing = failing;
                p.error = Error::Preconditions;
                p.state = State::Failed;
            });
            defmt::warn!("flash probe: preconditions 0x{:04X}", failing);
            return;
        }
        crate::platform::boot::feed_watchdog();
        ARMED.store(true, Ordering::SeqCst);
        let e1 = erase();
        store(1, Some((ERASE1, e1)));
        log_op(1, "erase", &e1);
        Timer::after(Duration::from_millis(20)).await;
        crate::platform::boot::feed_watchdog();
        let p = program(PATTERN_AT, PATTERN);
        store(2, Some((PROGRAM, p)));
        log_op(2, "program 0xA55A into erased flash", &p);
        let z = program(PATTERN_AT, 0x0000);
        store(3, Some((ZERO, z)));
        log_op(3, "program 0x0000 over 0xA55A", &z);
        let f = program(OVER_AT, FIRST);
        store(4, Some((FIRST_OP, f)));
        let o = program(OVER_AT, OVER);
        store(4, Some((OVER_OP, o)));
        log_op(4, "program 0x4321 over 0x1234", &o);
        // Check 5 is the SR/CR kept with every operation.
        store(5, None);
        let s = systick();
        PROBE.with(|p| p.systick = s);
        store(6, None);
        defmt::info!("flash probe 6: SysTick COUNTFLAG with PRIMASK set: seen {} (loops {} then {}), restored {}", s.seen, s.loops_first, s.loops_between, s.restored);
        let b = bkp();
        PROBE.with(|p| p.bkp_written = b);
        store(7, None);
        defmt::info!("flash probe 7: BKP DR1 0x{:04X} written, reads 0x{:04X}", BKP_MARKER, b);
        crate::platform::boot::feed_watchdog();
        let e2 = erase();
        store(8, Some((ERASE2, e2)));
        log_op(8, "erase again", &e2);
        Timer::after(Duration::from_millis(20)).await;
        ARMED.store(false, Ordering::SeqCst);
        PROBE.with(|p| {
            if e2.value == 0xFFFF {
                p.state = State::Done;
            } else {
                p.state = State::Failed;
                p.error = Error::NotErased;
            }
        });
    }
}
