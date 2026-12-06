//! What happens when the firmware crashes, and what it leaves behind.
//!
//! Before (panic-probe, cortex-m-rt's default handlers): a panic or fault
//! spun in `b .` with every output as it was until the independent watchdog
//! reset the MCU 2.7-5.3 s later (LSI 30-60 kHz). The FET pins kept their
//! levels, the PA9 short-circuit interrupt could not run, and the AFE does
//! not protect on its own (CONF = 0): the pack was connected with no
//! protection at all. Now the panic handler, HardFault and DefaultHandler
//! switch the outputs off at once (`power::shutdown::outputs_off`, as C's
//! power-off 0x08009D40, plus the heater PE12), write a [`CrashRecord`] to
//! RAM that survives the reset, log one line if the logger is free, and
//! reset. The Seplos bootloader then drives all FET pins low itself
//! (0x08000B24, every boot), so they stay off until the next start-up has
//! run its checks. PE9 (power hold) stays high: the BMS restarts.
//!
//! The record is read with the log over Modbus (`debug_log`, registers
//! 0x800C..) and logged at the next boot.
//!
//! A config or calibration page still waiting for its save interval
//! (`config::runtime::flush_pending`, IMPROVEMENTS.md 34) is not written
//! here: RAM may be what crashed, and a corrupt page with a good checksum
//! would outlive the reset, where the reset alone starts from the last
//! good page. The writes of up to the last 30 s are lost instead.

const MAGIC: u32 = 0xC4A5_0001;

/// What crashed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u32)]
pub enum Kind {
    None = 0,
    Panic = 1,
    HardFault = 2,
    /// An interrupt without a handler (`irqn`).
    Unhandled = 3,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CrashRecord {
    magic: u32,
    pub kind: u32,
    /// `debug_log` boot number of the run that crashed.
    pub boot: u32,
    /// Fault frame (HardFault), else 0.
    pub pc: u32,
    pub lr: u32,
    pub xpsr: u32,
    /// SCB fault status at the time (CFSR, HFSR, BFAR, MMFAR).
    pub cfsr: u32,
    pub hfsr: u32,
    pub bfar: u32,
    pub mmfar: u32,
    /// Panic location (line; file: the last 32 bytes of the path).
    pub line: u32,
    pub irqn: i32,
    pub file: [u8; 32],
}

impl CrashRecord {
    pub const fn zeroed() -> Self {
        Self {
            magic: 0, kind: 0, boot: 0, pc: 0, lr: 0, xpsr: 0, cfsr: 0, hfsr: 0,
            bfar: 0, mmfar: 0, line: 0, irqn: 0, file: [0; 32],
        }
    }

    pub fn valid(&self) -> bool {
        self.magic == MAGIC
    }

    /// For the Modbus header (36 words, big-endian u32 pairs high first,
    /// the file name in raw byte order): kind, boot, pc, lr, xpsr, cfsr,
    /// hfsr, bfar, mmfar, line, irqn, then 16 words of file. All 0 when
    /// there is no record.
    pub fn words(&self, out: &mut [u16]) {
        if !self.valid() {
            out.iter_mut().for_each(|w| *w = 0);
            return;
        }
        let vals = [
            self.kind, self.boot, self.pc, self.lr, self.xpsr, self.cfsr, self.hfsr, self.bfar,
            self.mmfar, self.line, self.irqn as u32,
        ];
        for (i, v) in vals.iter().enumerate() {
            if 2 * i + 1 < out.len() {
                out[2 * i] = (v >> 16) as u16;
                out[2 * i + 1] = *v as u16;
            }
        }
        for i in 0..16 {
            if 22 + i < out.len() {
                out[22 + i] = u16::from_be_bytes([self.file[2 * i], self.file[2 * i + 1]]);
            }
        }
    }

    /// Fill the record for a panic at `file:line`.
    pub fn set_panic(&mut self, boot: u32, file: &str, line: u32) {
        *self = Self::zeroed();
        self.magic = MAGIC;
        self.kind = Kind::Panic as u32;
        self.boot = boot;
        self.line = line;
        let b = file.as_bytes();
        let tail = &b[b.len().saturating_sub(32)..];
        self.file[..tail.len()].copy_from_slice(tail);
    }
}

#[cfg_attr(feature = "hal", unsafe(link_section = ".uninit.CRASH"))]
static mut RECORD: CrashRecord = CrashRecord::zeroed();

/// A copy of the record (the last crash, kept until the next one).
pub fn record() -> CrashRecord {
    // SAFETY: plain integers; written only by the crash handlers, which
    // never return.
    unsafe { core::ptr::addr_of!(RECORD).read_volatile() }
}

#[cfg(feature = "hal")]
mod handlers {
    use super::*;
    use cortex_m_rt::{exception, ExceptionFrame};

    const SCB_CFSR: *const u32 = 0xE000_ED28 as *const u32;
    const SCB_HFSR: *const u32 = 0xE000_ED2C as *const u32;
    const SCB_MMFAR: *const u32 = 0xE000_ED34 as *const u32;
    const SCB_BFAR: *const u32 = 0xE000_ED38 as *const u32;

    fn outputs_off() {
        crate::power::shutdown::outputs_off();
        // The heater too; not in C's power-off list.
        crate::platform::pins::HEATER_FET.set_low();
    }

    fn boot_no() -> u32 {
        // Not `with_ring` (no nested critical section needed here:
        // interrupts are off).
        crate::platform::debug_log::with_ring(|r| r.boots())
    }

    fn fill_fault(rec: &mut CrashRecord, kind: Kind) {
        unsafe {
            rec.cfsr = SCB_CFSR.read_volatile();
            rec.hfsr = SCB_HFSR.read_volatile();
            rec.mmfar = SCB_MMFAR.read_volatile();
            rec.bfar = SCB_BFAR.read_volatile();
        }
        rec.magic = MAGIC;
        rec.kind = kind as u32;
        rec.boot = boot_no();
    }

    fn store(rec: &CrashRecord) {
        unsafe { core::ptr::addr_of_mut!(RECORD).write_volatile(*rec) };
    }

    #[panic_handler]
    fn panic(info: &core::panic::PanicInfo) -> ! {
        cortex_m::interrupt::disable();
        outputs_off();
        let mut rec = CrashRecord::zeroed();
        let (file, line) = info.location().map_or(("?", 0), |l| (l.file(), l.line()));
        rec.set_panic(boot_no(), file, line);
        store(&rec);
        if !crate::platform::debug_log::busy() {
            // Not `Display2Format(info)`: that pulls in core::fmt (~3.5 KB).
            // The location, and the message when it is a plain string
            // (`expect`, `assert!` with a literal, `panic!("...")`).
            match info.message().as_str() {
                Some(m) => defmt::error!("PANIC {=str}:{}: {=str}", file, line, m),
                None => defmt::error!("PANIC {=str}:{}", file, line),
            }
        }
        cortex_m::peripheral::SCB::sys_reset();
    }

    #[exception]
    unsafe fn HardFault(ef: &ExceptionFrame) -> ! {
        outputs_off();
        let mut rec = CrashRecord::zeroed();
        rec.pc = ef.pc();
        rec.lr = ef.lr();
        rec.xpsr = ef.xpsr();
        fill_fault(&mut rec, Kind::HardFault);
        store(&rec);
        if !crate::platform::debug_log::busy() {
            defmt::error!("HARDFAULT pc=0x{:08X} lr=0x{:08X} cfsr=0x{:08X} hfsr=0x{:08X}", rec.pc, rec.lr, rec.cfsr, rec.hfsr);
        }
        cortex_m::peripheral::SCB::sys_reset();
    }

    #[exception]
    unsafe fn DefaultHandler(irqn: i16) {
        outputs_off();
        let mut rec = CrashRecord::zeroed();
        rec.irqn = irqn as i32;
        fill_fault(&mut rec, Kind::Unhandled);
        store(&rec);
        if !crate::platform::debug_log::busy() {
            defmt::error!("unhandled interrupt {}", irqn);
        }
        cortex_m::peripheral::SCB::sys_reset();
    }

    /// At boot (after `debug_log::init`): log the last crash if it was the
    /// previous run.
    pub fn report_previous() {
        let rec = record();
        let now = boot_no();
        if !rec.valid() || rec.boot.wrapping_add(1) != now {
            return;
        }
        match rec.kind {
            1 => {
                let n = rec.file.iter().position(|&b| b == 0).unwrap_or(32);
                let file = core::str::from_utf8(&rec.file[..n]).unwrap_or("?");
                defmt::error!("previous run panicked at {}:{}", file, rec.line);
            }
            2 => defmt::error!(
                "previous run: HardFault pc=0x{:08X} lr=0x{:08X} cfsr=0x{:08X} hfsr=0x{:08X} bfar=0x{:08X}",
                rec.pc, rec.lr, rec.cfsr, rec.hfsr, rec.bfar
            ),
            3 => defmt::error!("previous run: unhandled interrupt {}", rec.irqn),
            _ => {}
        }
    }
}

#[cfg(feature = "hal")]
pub use handlers::report_previous;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn record_words() {
        let mut r = CrashRecord::zeroed();
        let mut w = [0xFFFFu16; 38];
        r.words(&mut w);
        assert!(w.iter().all(|&x| x == 0)); // no record
        r.set_panic(7, "/home/someone/dev/openseplos/src/very/long/path/afe.rs", 123);
        r.words(&mut w);
        assert_eq!((w[0], w[1]), (0, Kind::Panic as u16));
        assert_eq!((w[2], w[3]), (0, 7));
        assert_eq!((w[18], w[19]), (0, 123));
        let tail: Vec<u8> = w[22..38].iter().flat_map(|x| x.to_be_bytes()).collect();
        assert!(tail.ends_with(b"path/afe.rs"));
    }
}
