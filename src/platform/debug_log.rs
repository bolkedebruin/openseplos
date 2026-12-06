//! The firmware's own log, readable over Modbus, and kept across resets.
//!
//! No SWD on the development pack, so this is how we see what Rust does there.
//! Every defmt frame goes into [`LogRing`], a 4 KB ring in RAM that the
//! startup code does not clear (`.uninit`, above the Seplos bootloader's RAM
//! 0x20000000-0x20001980, which it zeroes at every start; the seed test of
//! 2026-11-25 showed RAM above C's survives a reset through the bootloader).
//! After a crash or a watchdog reset the last lines are still there, next to
//! the [`crate::platform::crash`] record. The frames also go to an RTT up channel
//! (`_SEGGER_RTT`, the layout the emulator's RTT reader scans for), so the
//! emulator shows the log as before.
//!
//! Modbus (FC04, any port; C answers these addresses with exception 2):
//!
//! | Registers | Content |
//! |---|---|
//! | 0x8000.. ([`HEADER_WORDS`]) | [`header`]: format, write position, boots, reset cause, build, crash record |
//! | 0x9000 + w, count <= 100 | ring bytes from byte offset 2w, raw memory order |
//!
//! The ring holds rzcobs-encoded defmt frames (0x00-terminated); a reader
//! (`tools/rust_log.py`) follows the write position and pipes the bytes to
//! `defmt-print -e <elf of this build>`. Each boot pushes one 0x00, so a
//! frame cut by a reset does not swallow the next one. Reading never removes
//! anything, so batlog and a debug reader can both poll.

/// Ring size (bytes).
pub const LOG_BYTES: usize = 4096;
/// Format of the header (register 0x8000).
pub const FORMAT: u16 = 1;
/// Header length (registers from 0x8000).
pub const HEADER_WORDS: u16 = 50;
/// First register of the ring window.
pub const RING_REG: u16 = 0x9000;
const MAGIC: u32 = 0xD10C_0001;

#[repr(C)]
pub struct LogRing {
    magic: u32,
    /// Bytes written ever (mod 2^32); the next byte goes to `head % LOG_BYTES`.
    head: u32,
    /// Starts counted since the ring was (re)initialised.
    boots: u32,
    data: [u8; LOG_BYTES],
}

impl LogRing {
    pub const fn zeroed() -> Self {
        Self { magic: 0, head: 0, boots: 0, data: [0; LOG_BYTES] }
    }

    /// Once per start, before the first log line: keep what the last run
    /// wrote if the ring is intact, else start empty.
    pub fn boot(&mut self) {
        if self.magic != MAGIC {
            self.magic = MAGIC;
            self.head = 0;
            self.boots = 0;
            self.data = [0; LOG_BYTES];
        }
        self.boots = self.boots.wrapping_add(1);
        self.push(&[0]);
    }

    pub fn push(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.data[self.head as usize % LOG_BYTES] = b;
            self.head = self.head.wrapping_add(1);
        }
    }

    pub fn head(&self) -> u32 {
        self.head
    }

    pub fn boots(&self) -> u32 {
        self.boots
    }

    /// Raw ring bytes from `offset` (memory order), or None outside it.
    pub fn window(&self, offset: usize, len: usize) -> Option<&[u8]> {
        self.data.get(offset..offset.checked_add(len)?)
    }
}

/// The header as Modbus words (big-endian), `HEADER_WORDS` long:
///
/// | word | content |
/// |---|---|
/// | 0 | [`FORMAT`] |
/// | 1-2 | write position (bytes ever, high word first) |
/// | 3 | [`LOG_BYTES`] |
/// | 4-5 | boots |
/// | 6-7 | RCC_CSR at this boot (reset cause) |
/// | 8-11 | build: 8 ASCII bytes of the git commit (`build.rs`), raw order |
/// | 12-49 | [`crate::platform::crash::CrashRecord::words`] |
pub fn header(ring: &LogRing, reset_csr: u32, build: &[u8; 8], crash: &crate::platform::crash::CrashRecord, out: &mut [u8]) -> usize {
    let mut w = [0u16; HEADER_WORDS as usize];
    w[0] = FORMAT;
    w[1] = (ring.head() >> 16) as u16;
    w[2] = ring.head() as u16;
    w[3] = LOG_BYTES as u16;
    w[4] = (ring.boots() >> 16) as u16;
    w[5] = ring.boots() as u16;
    w[6] = (reset_csr >> 16) as u16;
    w[7] = reset_csr as u16;
    for i in 0..4 {
        w[8 + i] = u16::from_be_bytes([build[2 * i], build[2 * i + 1]]);
    }
    crash.words(&mut w[12..]);
    let n = (HEADER_WORDS as usize * 2).min(out.len());
    for (i, word) in w.iter().enumerate() {
        if 2 * i + 1 < n {
            out[2 * i..2 * i + 2].copy_from_slice(&word.to_be_bytes());
        }
    }
    n
}

/// The ring and crash record, as the firmware keeps them. Host tests use
/// a zeroed copy.
#[cfg_attr(feature = "hal", unsafe(link_section = ".uninit.DEBUG_LOG"))]
static mut RING: LogRing = LogRing::zeroed();

/// SAFETY of the accessors: single core. The logger pushes inside a
/// critical section; readers (the Modbus tasks) take one too.
pub fn with_ring<R>(f: impl FnOnce(&mut LogRing) -> R) -> R {
    critical(|| unsafe { f(&mut *core::ptr::addr_of_mut!(RING)) })
}

#[cfg(feature = "hal")]
fn critical<R>(f: impl FnOnce() -> R) -> R {
    cortex_m::interrupt::free(|_| f())
}
#[cfg(not(feature = "hal"))]
fn critical<R>(f: impl FnOnce() -> R) -> R {
    f()
}

/// The 8-character build id (`build.rs`: `git describe --always --dirty`, cut).
pub fn build_id() -> [u8; 8] {
    let mut b = [b' '; 8];
    let s = env!("FW_BUILD_ID").as_bytes();
    let n = s.len().min(8);
    b[..n].copy_from_slice(&s[..n]);
    b
}

/// RCC_CSR read at this boot (`boot::check_at_boot`), for the header.
pub static RESET_CSR: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// FC04 0x8000.. / 0x9000..: the reply data (big-endian words for the
/// header, raw bytes for the ring), or None (C's exception 2).
pub fn read_registers(addr: u16, count: u16, out: &mut [u8]) -> Option<usize> {
    let count = count as usize;
    if count == 0 || count > 100 || out.len() < 2 * count {
        return None;
    }
    if (0x8000..0x8000 + HEADER_WORDS).contains(&addr) {
        let start = (addr - 0x8000) as usize;
        if start + count > HEADER_WORDS as usize {
            return None;
        }
        let mut full = [0u8; HEADER_WORDS as usize * 2];
        let crash = crate::platform::crash::record();
        with_ring(|r| header(r, RESET_CSR.load(core::sync::atomic::Ordering::Relaxed), &build_id(), &crash, &mut full));
        out[..2 * count].copy_from_slice(&full[2 * start..2 * (start + count)]);
        return Some(2 * count);
    }
    if addr >= RING_REG && ((addr - RING_REG) as usize) < LOG_BYTES / 2 {
        let off = 2 * (addr - RING_REG) as usize;
        return with_ring(|r| {
            let w = r.window(off, 2 * count)?;
            out[..w.len()].copy_from_slice(w);
            Some(w.len())
        });
    }
    None
}

#[cfg(feature = "hal")]
mod logger {
    use super::*;
    use core::cell::UnsafeCell;
    use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

    /// RTT up channel for the emulator (and a probe, if one is ever
    /// attached). Same layout as defmt-rtt; non-blocking, it overwrites when
    /// nobody reads, like defmt-rtt without a host.
    #[repr(C)]
    struct Channel {
        name: *const u8,
        buffer: *mut u8,
        size: u32,
        write: AtomicU32,
        read: AtomicU32,
        flags: AtomicU32,
    }
    #[repr(C)]
    struct Header {
        id: [u8; 16],
        max_up: u32,
        max_down: u32,
        up: Channel,
    }
    unsafe impl Sync for Header {}

    const RTT_BYTES: usize = 1024;
    struct Buf(UnsafeCell<[u8; RTT_BYTES]>);
    unsafe impl Sync for Buf {}
    static RTT_BUF: Buf = Buf(UnsafeCell::new([0; RTT_BYTES]));
    static NAME: [u8; 6] = *b"defmt\0";

    #[unsafe(no_mangle)]
    static _SEGGER_RTT: Header = Header {
        id: *b"SEGGER RTT\0\0\0\0\0\0",
        max_up: 1,
        max_down: 0,
        up: Channel {
            name: NAME.as_ptr(),
            buffer: RTT_BUF.0.get() as *mut u8,
            size: RTT_BYTES as u32,
            write: AtomicU32::new(0),
            read: AtomicU32::new(0),
            flags: AtomicU32::new(1), // non-blocking, trim
        },
    };

    fn rtt_write(bytes: &[u8]) {
        let ch = &_SEGGER_RTT.up;
        let mut w = ch.write.load(Ordering::Relaxed) as usize % RTT_BYTES;
        for &b in bytes {
            // SAFETY: inside the logger's critical section.
            unsafe { (ch.buffer).add(w).write_volatile(b) };
            w = (w + 1) % RTT_BYTES;
        }
        ch.write.store(w as u32, Ordering::Release);
    }

    fn emit(bytes: &[u8]) {
        // SAFETY: called with the logger's critical section held.
        unsafe { (*core::ptr::addr_of_mut!(RING)).push(bytes) };
        rtt_write(bytes);
    }

    struct State {
        taken: AtomicBool,
        restore: UnsafeCell<critical_section::RestoreState>,
        encoder: UnsafeCell<defmt::Encoder>,
    }
    unsafe impl Sync for State {}
    static STATE: State = State {
        taken: AtomicBool::new(false),
        restore: UnsafeCell::new(critical_section::RestoreState::invalid()),
        encoder: UnsafeCell::new(defmt::Encoder::new()),
    };

    /// True while a log frame is being written (the panic handler must not
    /// start another one then).
    pub fn busy() -> bool {
        STATE.taken.load(Ordering::Relaxed)
    }

    #[defmt::global_logger]
    struct Logger;

    unsafe impl defmt::Logger for Logger {
        fn acquire() {
            let restore = unsafe { critical_section::acquire() };
            if STATE.taken.load(Ordering::Relaxed) {
                // Re-entered (a log from a fault inside a log): drop it.
                unsafe { critical_section::release(restore) };
                panic!("defmt logger taken reentrantly");
            }
            STATE.taken.store(true, Ordering::Relaxed);
            unsafe {
                STATE.restore.get().write(restore);
                (*STATE.encoder.get()).start_frame(emit);
            }
        }
        unsafe fn flush() {}
        unsafe fn release() {
            unsafe {
                (*STATE.encoder.get()).end_frame(emit);
                let restore = STATE.restore.get().read();
                STATE.taken.store(false, Ordering::Relaxed);
                critical_section::release(restore);
            }
        }
        unsafe fn write(bytes: &[u8]) {
            unsafe { (*STATE.encoder.get()).write(bytes, emit) };
        }
    }
}

#[cfg(feature = "hal")]
pub use logger::busy;

/// First thing after `boot::reset_core_state`: keep or reset the ring.
pub fn init() {
    with_ring(|r| r.boot());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ring_keeps_its_contents_over_a_boot_and_wraps() {
        let mut r = LogRing::zeroed();
        r.boot();
        assert_eq!((r.head(), r.boots()), (1, 1));
        r.push(b"abc");
        r.boot(); // reset: kept, one 0x00 separator
        assert_eq!((r.head(), r.boots()), (5, 2));
        assert_eq!(r.window(0, 5).unwrap(), &[0, b'a', b'b', b'c', 0]);
        for i in 0..LOG_BYTES as u32 {
            r.push(&[(i & 0xFF) as u8]);
        }
        assert_eq!(r.head(), 5 + LOG_BYTES as u32);
        assert_eq!(r.window(5, 1).unwrap(), &[0]); // overwritten in order
        assert!(r.window(LOG_BYTES - 1, 2).is_none());
        // Garbage RAM after a power-up: started empty.
        let mut g = LogRing { magic: 0x1234, head: 77, boots: 9, data: [0x55; LOG_BYTES] };
        g.boot();
        assert_eq!((g.head(), g.boots(), g.window(1, 1).unwrap()[0]), (1, 1, 0));
    }

    #[test]
    fn modbus_windows() {
        let mut out = [0u8; 200];
        assert_eq!(read_registers(0x8000, HEADER_WORDS, &mut out), Some(HEADER_WORDS as usize * 2));
        assert_eq!(u16::from_be_bytes([out[0], out[1]]), FORMAT);
        assert_eq!(u16::from_be_bytes([out[6], out[7]]), LOG_BYTES as u16);
        assert_eq!(read_registers(0x8000 + HEADER_WORDS - 1, 2, &mut out), None);
        assert_eq!(read_registers(RING_REG, 100, &mut out), Some(200));
        assert_eq!(read_registers(RING_REG + (LOG_BYTES / 2) as u16 - 1, 1, &mut out), Some(2));
        assert_eq!(read_registers(RING_REG + (LOG_BYTES / 2) as u16 - 1, 2, &mut out), None);
        assert_eq!(read_registers(0x8100, 1, &mut out), None);
        assert_eq!(read_registers(RING_REG, 101, &mut out), None);
    }
}
