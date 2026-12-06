//! Updating the Rust bootloader from the running firmware (not in C): a
//! slot image goes over Modbus into a RAM staging buffer, is checked, and
//! is written to the slot stage 0 does not start; a commit record written
//! last makes stage 0 start it at the next start. Design:
//! `bootloader/DESIGN.md`; layout, formats and stage 0's rules: the
//! `bootimage` crate.
//!
//! | Module | What |
//! |---|---|
//! | [`channel`] | the state machine: transfer, checks, commit, the write sequence (pure) |
//! | [`confirm`] | the application confirms the slot that started it on its trial (bootloader 1.1.0) |
//! | [`guard`] | the address guards and the flash traits |
//! | [`precond`] | the pack's preconditions |
//! | `hal` | the flash controller behind the guards, the MCU ids, the system preconditions (hardware only) |
//!
//! The update task (`platform::bl_update_task`) ends idle sessions and runs
//! the write. Modbus (any port: RS485-1 at 19200 or 115200, BLE) reaches
//! the channel through [`read`] and [`write`] (`comms::modbus::handler`):
//!
//! **FC04 0xB000..0xB029** (status, big-endian words, u32 high word first):
//!
//! | Register | What |
//! |---|---|
//! | 0xB000 | channel version (1) |
//! | 0xB001 | state (`channel::State`): 0 idle, 1 unlocked, 2 receiving, 3 staged, 4 writing, 5 done, 6 failed |
//! | 0xB002 | the last refusal or failure (`channel::Error`) |
//! | 0xB003 | preconditions failing at the last check (`precond::bit`) |
//! | 0xB004-05 | announced size, bytes |
//! | 0xB006-07 | announced CRC32 |
//! | 0xB008-09 | bytes received |
//! | 0xB00A | the slot stage 0 starts: 0 none, 1 A, 2 B |
//! | 0xB00B | the target slot (the other one): 0 none yet, 1 A, 2 B |
//! | 0xB00C | write phase (`channel::Phase`) |
//! | 0xB00D-0E | bytes programmed |
//! | 0xB00F-10 | the flash address of a write error, or the offset of a refused chunk |
//! | 0xB011 | preconditions failing now |
//! | 0xB012-13 | DBGMCU_IDCODE as read at start |
//! | 0xB014-15 | CPUID as read at start |
//! | 0xB016-17 | the target's sequence number |
//! | 0xB018 | the staging buffer, bytes (the largest file) |
//! | 0xB019 | the most data bytes in one chunk |
//! | 0xB01A | 1: the stage-0 install is built in (feature `stage0-install`) |
//! | 0xB01B | the flash size register, KB |
//! | 0xB01C | 1: stage 0 is in the boot path (`channel::stage0_active`); 0: no slot runs, a slot written is staging for the install (always A) |
//! | 0xB01D | the Rust bootloader's hand-over as read at this start (BKP DR40, `bootimage::bkp::handoff`: 0xB0xx, bits 0-1 the slot (0 A, 1 B), bit 2 window, bit 3 after a download, bit 4 the slot's trial); 0: not started by the Rust bootloader |
//! | 0xB01E | unconfirmed starts as the bootloader counted them at this start (BKP DR42) |
//! | 0xB020-24 | slot A as stage 0 sees it: flags (bit 0 usable, 1 tried, 2 confirmed, bits 8-15 `SlotFault` + 1, 0 none), sequence (u32), version (u32) |
//! | 0xB025-29 | slot B, the same |
//!
//! **FC10** (exception 04 when the channel refuses: 0xB002 says why; 02
//! for another register or count):
//!
//! | Register | Count | What |
//! |---|---|---|
//! | 0xB040 | 2 | unlock: "BL" "UP" (0x424C 0x5550); a new session (not while writing). "BL" "DN" (0x424C 0x444E): the same, and a version older than the running slot's is allowed |
//! | 0xB042 | 4 | announce: size (u32), CRC32 (u32) of the file (image and trailer) |
//! | 0xB050 | 2-121 | chunk: the byte offset, then the bytes (raw order: first byte high) |
//! | 0xB060 | 2 | commit: the CRC32 again |
//! | 0xB062 | 1 | abort: 0xAB07 (not while writing) |
//!
//! **FC04 0xC000..0xEFFF**: the flash of pages 4-15 (0x08002000..), raw
//! byte order, at most 125 registers: the tool reads back the slots and
//! their record pages.

pub mod channel;
pub mod confirm;
pub mod guard;
pub mod packlog;
pub mod precond;
#[cfg(any(test, feature = "stage0-install"))]
pub mod stage0;
#[cfg(feature = "stage0-install")]
mod stage0_glue;
#[cfg(feature = "hal")]
pub mod hal;

use core::sync::atomic::{AtomicU16, AtomicU32, Ordering};

use bootimage::layout::{Slot, BL_REGION, SLOT_A};
use bootimage::slot::SlotState;

use crate::config::types::{BmsConfig, BmsRuntimeState};
use crate::shared::Shared;
use channel::{Channel, Error, Ids};
use guard::FlashView;

/// The channel's state.
pub static CHANNEL: Shared<Channel> = Shared::new(Channel::new());
/// The staging buffer: the file as sent.
pub static STAGING: Shared<[u8; channel::MAX_IMAGE]> = Shared::new([0; channel::MAX_IMAGE]);
/// DBGMCU_IDCODE, CPUID and the flash size register, read once at start
/// (`hal::read_ids`).
pub static IDCODE: AtomicU32 = AtomicU32::new(0);
pub static CPUID: AtomicU32 = AtomicU32::new(0);
pub static FLASH_KB: AtomicU16 = AtomicU16::new(0);
/// The system preconditions failing (`precond::SYSTEM_BITS`), refreshed by
/// the update task every 100 ms; "no task" until it first runs.
pub static SYSTEM: AtomicU16 = AtomicU16::new(precond::bit::NO_TASK);

/// The MCU's identity as read at start.
pub fn ids() -> Ids {
    Ids {
        idcode: IDCODE.load(Ordering::Relaxed),
        cpuid: CPUID.load(Ordering::Relaxed),
        flash_kb: FLASH_KB.load(Ordering::Relaxed),
    }
}

/// The registers.
pub mod reg {
    pub const STATUS: u16 = 0xB000;
    pub const SLOTS: u16 = 0xB020;
    pub const STATUS_END: u16 = 0xB02A;
    pub const UNLOCK: u16 = 0xB040;
    pub const ANNOUNCE: u16 = 0xB042;
    pub const CHUNK: u16 = 0xB050;
    pub const COMMIT: u16 = 0xB060;
    pub const ABORT: u16 = 0xB062;
    /// The stage-0 install (feature `stage0-install`): its own unlock,
    /// announce, chunks, commit, and its status.
    pub const STAGE0: u16 = 0xB070;
    pub const STAGE0_ANNOUNCE: u16 = 0xB072;
    pub const STAGE0_CHUNK: u16 = 0xB074;
    pub const STAGE0_COMMIT: u16 = 0xB076;
    pub const STAGE0_STATUS: u16 = 0xB030;
    pub const STAGE0_STATUS_END: u16 = 0xB039;
    /// FC04: the flash of pages 4-15.
    pub const FLASH: u16 = 0xC000;
    pub const FLASH_END: u16 = 0xF000;
    /// The registers the handler sends here (FC04 and FC10).
    pub const fn ours(addr: u16) -> bool {
        addr >= STATUS && addr < FLASH_END
    }
}

/// Channel version (0xB000).
pub const VERSION: u16 = 1;

/// The flash as the channel reads it: memory-mapped on the chip; on the
/// host (tests of the glue) erased.
pub struct Mapped;

/// Pages 0-15: what [`Mapped`] reads on the host (the channel never asks
/// for more; the stage-0 install also reads the application and the
/// marker page, on the chip).
#[cfg(not(feature = "hal"))]
const MAPPED_END: u32 = bootimage::layout::APP_BASE;

impl FlashView for Mapped {
    fn bytes(&self, addr: u32, len: usize) -> &[u8] {
        #[cfg(feature = "hal")]
        {
            let end = bootimage::layout::FLASH_BASE + bootimage::layout::FLASH_SIZE;
            assert!(addr >= BL_REGION && addr as usize + len <= end as usize);
            // SAFETY: on-chip flash (checked above); memory-mapped and
            // readable; it changes only through this module's flash
            // operations, never while the slice is held.
            unsafe { core::slice::from_raw_parts(addr as *const u8, len) }
        }
        #[cfg(not(feature = "hal"))]
        {
            assert!(addr >= BL_REGION && addr as usize + len <= MAPPED_END as usize);
            static ERASED: [u8; (MAPPED_END - BL_REGION) as usize] = [0xFF; (MAPPED_END - BL_REGION) as usize];
            &ERASED[..len]
        }
    }
}

/// The preconditions failing now, from the snapshot `rt`/`cfg` and the
/// system bits.
pub fn failing_now(rt: &BmsRuntimeState, cfg: &BmsConfig) -> u16 {
    let mut system = SYSTEM.load(Ordering::Relaxed);
    if crate::platform::boot::SAFE_MODE.load(Ordering::Relaxed) {
        system |= precond::bit::SAFE_MODE;
    }
    precond::failing(rt, cfg, system)
}

/// The address the Rust bootloader's boot window should answer to
/// (`bootimage::pack`): bank mode off: 0 (standalone); on, with an
/// address claimed: that address; on, none free: `pack::NO_ADDRESS` (the
/// window answers nothing); None while bank mode has not claimed yet.
pub fn log_address() -> Option<u8> {
    let (on, addr) = crate::comms::can::bank_link::STATUS.with(|s| (s.on, s.address));
    match (on, addr) {
        (false, _) => Some(bootimage::pack::STANDALONE),
        (true, 1..=16) => Some(addr),
        (true, 0xFE) => Some(bootimage::pack::NO_ADDRESS),
        (true, _) => None,
    }
}

/// The first pack-log entry of a new slot: [`log_address`], or
/// `pack::NO_ADDRESS` until bank mode has claimed (the appends follow).
pub fn pack_address() -> u8 {
    log_address().unwrap_or(bootimage::pack::NO_ADDRESS)
}

fn slot_word(s: Option<Slot>) -> u16 {
    s.map_or(0, |s| s.index() as u16 + 1)
}

/// A slot's status words: flags, sequence, version.
fn slot_words(st: &SlotState) -> [u16; 5] {
    let fault = st.fault.map_or(0, |f| f as u16 + 1);
    let flags = st.usable() as u16 | (st.tried as u16) << 1 | (st.confirmed as u16) << 2 | fault << 8;
    let (seq, ver) = st.commit.map_or((0, 0), |c| (c.seq, c.version));
    [flags, (seq >> 16) as u16, seq as u16, (ver >> 16) as u16, ver as u16]
}

/// FC04 of `count` registers from `addr` into `out` (big-endian words):
/// the byte count, or the exception code.
pub fn read(addr: u16, count: u16, rt: &BmsRuntimeState, cfg: &BmsConfig, out: &mut [u8]) -> Result<usize, u8> {
    use crate::comms::modbus::map::exception::ILLEGAL_DATA_ADDRESS;
    let end = addr as u32 + count as u32;
    let n = count as usize;
    if count == 0 || count > 125 || out.len() < 2 * n {
        return Err(ILLEGAL_DATA_ADDRESS);
    }
    #[cfg(any(test, feature = "flash-probe"))]
    if crate::platform::flash_probe::reg::ours(addr) {
        return crate::platform::flash_probe::modbus_read(addr, count, out);
    }
    if addr >= reg::FLASH && end <= reg::FLASH_END as u32 {
        let from = SLOT_A + 2 * (addr - reg::FLASH) as u32;
        out[..2 * n].copy_from_slice(Mapped.bytes(from, 2 * n));
        return Ok(2 * n);
    }
    #[cfg(feature = "stage0-install")]
    if addr >= reg::STAGE0_STATUS && end <= reg::STAGE0_STATUS_END as u32 {
        return stage0_glue::read(addr, count, out);
    }
    if addr < reg::STATUS || end > reg::STATUS_END as u32 {
        return Err(ILLEGAL_DATA_ADDRESS);
    }
    let mut w = [0u16; (reg::STATUS_END - reg::STATUS) as usize];
    let live = failing_now(rt, cfg);
    let ids = ids();
    CHANNEL.with(|c| {
        let (phase, programmed) = c.progress();
        let u32s: [(usize, u32); 8] = [
            (4, c.size),
            (6, c.crc),
            (8, c.received),
            (0xD, programmed),
            (0xF, c.error_addr),
            (0x12, ids.idcode),
            (0x14, ids.cpuid),
            (0x16, c.seq),
        ];
        for (i, v) in u32s {
            w[i] = (v >> 16) as u16;
            w[i + 1] = v as u16;
        }
        w[0] = VERSION;
        w[1] = c.state as u16;
        w[2] = c.error as u16;
        w[3] = c.failing;
        w[0xA] = slot_word(c.active());
        w[0xB] = slot_word(c.target);
        w[0x1C] = c.stage0 as u16;
        w[0xC] = phase as u16;
        w[0x11] = live;
        w[0x20..0x25].copy_from_slice(&slot_words(&c.slots[0]));
        w[0x25..0x2A].copy_from_slice(&slot_words(&c.slots[1]));
    });
    w[0x18] = channel::MAX_IMAGE as u16;
    w[0x19] = channel::CHUNK_MAX as u16;
    w[0x1A] = cfg!(feature = "stage0-install") as u16;
    w[0x1B] = ids.flash_kb;
    w[0x1D] = crate::platform::boot::HANDOVER.load(Ordering::Relaxed);
    w[0x1E] = crate::platform::boot::BOOT_COUNT.load(Ordering::Relaxed);
    let from = (addr - reg::STATUS) as usize;
    for (k, v) in w[from..from + n].iter().enumerate() {
        out[2 * k..2 * k + 2].copy_from_slice(&v.to_be_bytes());
    }
    Ok(2 * n)
}

/// An FC10 of `count` registers at `addr` (`data`: their bytes): Ok, or
/// the exception code (02 another register or count, 04 refused by the
/// channel: 0xB002 says why).
pub fn write(addr: u16, count: u16, data: &[u8], rt: &BmsRuntimeState, cfg: &BmsConfig) -> Result<(), u8> {
    use crate::comms::modbus::map::exception::{ILLEGAL_DATA_ADDRESS, SLAVE_FAILURE};
    let n = count as usize;
    if data.len() != 2 * n {
        return Err(ILLEGAL_DATA_ADDRESS);
    }
    let word = |i: usize| u16::from_be_bytes([data[2 * i], data[2 * i + 1]]);
    let long = |i: usize| (word(i) as u32) << 16 | word(i + 1) as u32;
    let refused = |r: Result<(), Error>| r.map_err(|_| SLAVE_FAILURE);
    #[cfg(any(test, feature = "flash-probe"))]
    if crate::platform::flash_probe::reg::ours(addr) {
        let busy = CHANNEL.with(|c| c.state == channel::State::Writing);
        #[cfg(feature = "hal")]
        let image_end = crate::platform::flash_probe::hal::running_image_end();
        #[cfg(not(feature = "hal"))]
        let image_end = 0;
        return crate::platform::flash_probe::modbus_write(addr, data, failing_now(rt, cfg), image_end, busy);
    }
    #[cfg(feature = "stage0-install")]
    if (reg::STAGE0..reg::STAGE0 + 8).contains(&addr) {
        return stage0_glue::write(addr, n, data, failing_now(rt, cfg));
    }
    #[cfg(feature = "stage0-install")]
    if addr == reg::UNLOCK && stage0_glue::active() {
        return Err(SLAVE_FAILURE);
    }
    match (addr, n) {
        (reg::UNLOCK, 2) => refused(CHANNEL.with(|c| c.unlock([word(0), word(1)]))),
        (reg::ANNOUNCE, 4) => refused(CHANNEL.with(|c| c.announce(long(0), long(2)))),
        (reg::CHUNK, 2..=121) => {
            let ids = ids();
            refused(CHANNEL.with(|c| STAGING.with(|b| c.chunk(b, word(0) as u32, &data[2..], ids, &Mapped))))
        }
        (reg::COMMIT, 2) => {
            let failing = failing_now(rt, cfg);
            let pack = pack_address();
            refused(CHANNEL.with(|c| c.commit(long(0), failing, Some(pack), &Mapped)))
        }
        (reg::ABORT, 1) => refused(CHANNEL.with(|c| c.abort(word(0)))),
        _ => Err(ILLEGAL_DATA_ADDRESS),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::modbus::map::exception::{ILLEGAL_DATA_ADDRESS, SLAVE_FAILURE};

    /// The glue on the one static channel: unlock, announce, a refused
    /// chunk, the status words, abort. (The state machine itself is
    /// tested in `channel`.)
    #[test]
    fn registers() {
        let rt: BmsRuntimeState = crate::shared::zeroed();
        let cfg = crate::config::write::config_from_bytes(&crate::config::defaults::C_FACTORY_PRIMARY);
        let be = |v: &[u16]| v.iter().flat_map(|w| w.to_be_bytes()).collect::<Vec<u8>>();
        let status = |from: u16, n: u16| {
            let mut out = [0u8; 250];
            let k = read(from, n, &rt, &cfg, &mut out).unwrap();
            out[..k].chunks(2).map(|p| u16::from_be_bytes([p[0], p[1]])).collect::<Vec<u16>>()
        };
        assert_eq!(write(reg::UNLOCK, 2, &be(&[0x424C, 0x5550]), &rt, &cfg), Ok(()));
        assert_eq!(write(reg::UNLOCK, 1, &be(&[0x424C]), &rt, &cfg), Err(ILLEGAL_DATA_ADDRESS));
        assert_eq!(write(reg::ANNOUNCE, 4, &be(&[0, 1024, 0x1234, 0x5678]), &rt, &cfg), Ok(()));
        assert_eq!(write(reg::CHUNK, 2, &be(&[8, 0xAAAA]), &rt, &cfg), Err(SLAVE_FAILURE), "out of order");
        let s = status(reg::STATUS, 0x2A);
        assert_eq!(&s[..10], &[1, 2, Error::OutOfOrder as u16, 0, 0, 1024, 0x1234, 0x5678, 0, 0]);
        assert_eq!((s[0x10], s[0x18], s[0x19]), (8, channel::MAX_IMAGE as u16, 240));
        assert_ne!(s[0x11], 0, "preconditions: nothing read yet, no update task");
        // Erased slots: not usable, fault NoCommit (0 + 1).
        assert_eq!((s[0x20], s[0x25]), (0x0100, 0x0100));
        assert_eq!(write(reg::CHUNK, 3, &be(&[0, 0x0102, 0x0304]), &rt, &cfg), Ok(()));
        assert_eq!(status(reg::STATUS + 8, 2), [0, 4]);
        // Commit before staging: refused.
        assert_eq!(write(reg::COMMIT, 2, &be(&[0x1234, 0x5678]), &rt, &cfg), Err(SLAVE_FAILURE));
        assert_eq!(write(reg::ABORT, 1, &be(&[0xAB07]), &rt, &cfg), Ok(()));
        assert_eq!(status(reg::STATUS + 1, 2), [0, Error::Aborted as u16]);
        // Other registers.
        assert_eq!(write(0xB041, 2, &be(&[0, 0]), &rt, &cfg), Err(ILLEGAL_DATA_ADDRESS));
        let mut out = [0u8; 300];
        assert_eq!(read(0xB029, 2, &rt, &cfg, &mut out), Err(ILLEGAL_DATA_ADDRESS));
        assert_eq!(read(reg::FLASH, 126, &rt, &cfg, &mut out), Err(ILLEGAL_DATA_ADDRESS));
        assert_eq!(read(0xEFFF, 2, &rt, &cfg, &mut out), Err(ILLEGAL_DATA_ADDRESS));
        // The flash window: erased on the host.
        assert_eq!(read(0xEFFF, 1, &rt, &cfg, &mut out), Ok(2));
        assert_eq!(&out[..2], &[0xFF, 0xFF]);
    }

    #[test]
    fn pack_address_for_a_new_slot() {
        // Bank mode off on the host.
        assert_eq!(pack_address(), bootimage::pack::STANDALONE);
    }
}
