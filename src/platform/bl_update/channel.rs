//! The update channel's state machine: the transfer into the RAM staging
//! buffer, the checks, the commit, and the write sequence. Pure; the
//! Modbus glue (`super`) and the update task (`bl_update_task`) drive it.
//! Formats and stage 0's rules: the `bootimage` crate
//! (`bootloader/DESIGN.md`).
//!
//! **The file** is a slot image as `tools/osbl/osbl.py build` makes it
//! (`slot_a.bin`, `slot_b.bin`): linked at its slot's base, the
//! [`SlotHeader`] at 0x40, and right after the `len` bytes it covers a
//! 32-byte [`Trailer`] (kind bootloader). All of it goes into the slot;
//! the commit record carries the trailer's length and CRC.
//!
//! **Transfer.** Unlock (key "BLUP"), announce the size and CRC32 of the
//! file, then chunks in order: each names its byte offset, which must be
//! the next byte expected. The chunk the master repeats because our reply
//! was lost (the last one taken, same bytes) is answered again and changes
//! nothing; anything else out of order is refused. The last byte runs the
//! checks ([`validate`]); the image is then *staged*. 30 s without a
//! command ends a session.
//!
//! **Target**: `slot::install_target`: the slot stage 0 does not select
//! now, with the next sequence number. Refused while the selected slot has
//! not confirmed a start (a bootloader installed and not started since):
//! replacing the other one could leave no proven bootloader
//! ([`Error::Unconfirmed`]; restart first). Without stage 0 in the boot
//! path ([`stage0_active`]: a stock Seplos bootloader, or uninstalled) no
//! slot ever runs or confirms: the target is then always A, the staging
//! for a later install (`blupdate.py install`), with no Unconfirmed rule.
//!
//! **Version**: not older than the slot stage 0 starts now
//! (`slot::version_ok`): a rollback to a bootloader with a known bug is
//! refused ([`Error::Older`]). Deliberately: unlock with
//! [`DOWNGRADE_KEY`] ("BLDN", `blupdate.py send --allow-older`).
//!
//! **Commit** carries the CRC32 again; it is taken only for the staged
//! image, with every precondition met (`precond`) and the slots as they
//! were at staging.
//!
//! **Write** ([`Channel::step`], one bounded step a call): erase the
//! target's record page (the target is invalid for stage 0 from here: no
//! commit record), erase its five pages, program the file page by page,
//! each page read back; program the first pack-log entry (the address the
//! new bootloader's boot window answers to, `bootimage::pack`); program the
//! commit record **last**, read back; then stage 0's verdict
//! (`slot::check`, `slot::select`) on the flash as it is must be the target
//! with the new sequence. Until the commit record is complete and correct,
//! stage 0 sees no valid target and starts the slot it started before,
//! which this sequence never touches: a power cut or reset at any point
//! leaves the old slot or (after the commit record) the new one. The trial
//! and confirm marks stay erased (stage 0 writes the trial mark; the new
//! bootloader, from 1.1.0 only after a download, or the application after
//! 60 s healthy on the slot's trial writes the confirm mark, `confirm`).
//! While a new slot is on its trial it looks failed to stage 0 (tried, not
//! confirmed), so the other slot counts as selected. An erase that does not read back erased is tried again, a page
//! that does not read back as staged is erased and programmed again, three
//! times each; then the write fails with the reason and the address.
//!
//! **Staged in RAM, not streamed into the slot** (decided 2026-12-02):
//! the 10 KB buffer costs RAM (28 KB stay free, stack high water 3.2 KB)
//! but keeps every flash operation after the whole file is checked, so a
//! wrong or damaged file never touches flash and the inactive slot stays a
//! second fallback until a commit. If RAM gets tight, the chunks can go
//! straight into the target slot (stage 0 ignores it until the commit
//! record): saves ~10 KB of RAM, flash about even; conditions then: hold
//! the first chunk and check the slot header at 0x40 (link, board, MCU)
//! before erasing; preconditions and the watchdog rule for the whole
//! transfer (10-60 s), not just the write; ~240 ms of erase stalls at its
//! start; a chunk that programs wrong needs its page erased and resent from
//! the page start (a protocol change); a damaged file is only seen at the
//! trailer, after the slot is erased.

use bootimage::app::{Kind, Trailer, TRAILER_LEN};
use bootimage::layout::{Slot, MARKER, MARKER_BOOT, PAGE_SIZE, RAM_BASE, RAM_END, SLOT_SIZE, STAGE0, WINDOW_POP};
use bootimage::slot::{self, SlotCommit, SlotFault, SlotHeader, SlotState, COMMIT_LEN, HEADER_LEN, HEADER_OFFSET, MIN_IMAGE};
use bootimage::{pack, BOARD_ID};

use super::guard::{FlashView, Guarded, SlotFlash};

/// The staging buffer: one slot.
pub const MAX_IMAGE: usize = SLOT_SIZE as usize;
/// The smallest file: the vectors, the header, some code and the trailer.
pub const MIN_FILE: usize = MIN_IMAGE as usize + TRAILER_LEN;
/// FC10 0xB040: the unlock key, "BLUP".
pub const UNLOCK_KEY: [u16; 2] = [0x424C, 0x5550];
/// FC10 0xB040: the unlock key that also allows a version older than the
/// running slot's, "BLDN" (a deliberate downgrade).
pub const DOWNGRADE_KEY: [u16; 2] = [0x424C, 0x444E];
/// FC10 0xB062: the abort value.
pub const ABORT_VALUE: u16 = 0xAB07;
/// The most data bytes one chunk carries (FC10 of 1 + 120 registers: a
/// 251-byte frame, within the ports' 256-byte buffers).
pub const CHUNK_MAX: usize = 240;
/// A session ends after this many 100 ms ticks without a command (30 s).
pub const SESSION_TICKS: u16 = 300;
/// Tries per erase, per page and for the record page.
pub const TRIES: u8 = 3;
/// Half-words programmed per step (~3.5-4 ms of flash time on the pack's
/// clone, 110-124 µs a half-word).
pub const PROGRAM_BATCH: u32 = 32;
/// The record page bytes `slot::check` reads (commit, trial, confirm).
const RECORD_HEAD: usize = slot::REC_PACK_LOG as usize;

/// CRC-32 (zlib's, `bootimage::crc`), four bits a step: 10 KB in ~2 ms.
pub use bootimage::crc::crc32_nibble as crc32;

/// The channel's state (Modbus 0xB001).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum State {
    Idle = 0,
    Unlocked = 1,
    Receiving = 2,
    /// The image is complete and passed every check.
    Staged = 3,
    /// The commit was taken; the update task writes the slot.
    Writing = 4,
    /// Written, committed, read back: stage 0 starts it at the next start.
    Done = 5,
    /// The image or the write failed (0xB002 says why); the old slot stays.
    Failed = 6,
}

/// Why the last command was refused or the update failed (0xB002).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Error {
    None = 0,
    /// A command this state does not take.
    WrongState = 1,
    BadKey = 2,
    /// The announced size: below the smallest file, above a slot, or not
    /// a multiple of 4.
    BadSize = 3,
    /// A chunk's offset is not the next byte expected.
    OutOfOrder = 4,
    /// A chunk reaches past the announced size.
    Overflow = 5,
    /// A chunk without data, with an odd byte count or above 240 bytes.
    BadChunk = 6,
    /// The staged bytes' CRC32 is not the announced one.
    Crc = 7,
    /// No valid bootloader trailer at the end, or it does not cover the
    /// rest of the file, or its CRC32 does not match.
    Trailer = 8,
    /// No valid slot header at 0x40.
    Header = 9,
    /// Built for another board (`bootimage::BOARD_ID`).
    Board = 10,
    /// This MCU is not one the image runs on (`bootimage::mcu_ok`).
    Mcu = 11,
    /// Linked for the slot stage 0 starts now, not the target (0xB00B).
    Slot = 12,
    /// The initial stack pointer is not in RAM or not 8-aligned.
    StackPointer = 13,
    /// The reset vector is outside the image's code or not Thumb.
    ResetVector = 14,
    /// NMI, HardFault or another set system vector outside the code or
    /// not Thumb.
    Vector = 15,
    /// Stage 0's own check (`slot::check`) refuses it.
    Stage0 = 16,
    /// The slot stage 0 starts has not confirmed a start yet: restart
    /// first, so it proves itself before the other one is replaced.
    Unconfirmed = 17,
    /// The commit's CRC32 is not the announced one.
    CommitCrc = 18,
    /// A precondition is not met (bits in 0xB003).
    Preconditions = 19,
    /// The slots changed between staging and commit.
    Changed = 20,
    /// The session timed out (30 s without a command).
    Timeout = 21,
    Aborted = 22,
    /// A page did not read back erased (address in 0xB00F).
    Erase = 23,
    /// The flash controller reported an error programming (address).
    Program = 24,
    /// A page did not read back as staged (address).
    Verify = 25,
    /// The pack-log entry did not read back as written.
    PackLog = 26,
    /// The commit record did not read back as written.
    CommitWrite = 27,
    /// After the commit, stage 0 would not start the new slot.
    NotChosen = 28,
    /// The address guard refused an operation (address): a bug, nothing
    /// was written there.
    Guard = 29,
    /// The image's version is older than the slot stage 0 starts now
    /// (unlock with [`DOWNGRADE_KEY`] to install it anyway).
    Older = 30,
}

/// What the write is doing (0xB00C).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Phase {
    None = 0,
    EraseRecord = 1,
    EraseSlot = 2,
    Program = 3,
    Verify = 4,
    PackLog = 5,
    Commit = 6,
    Check = 7,
}

/// The MCU's identity as read at start: DBGMCU_IDCODE, CPUID, the flash
/// size register (KB).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Ids {
    pub idcode: u32,
    pub cpuid: u32,
    pub flash_kb: u16,
}

impl Ids {
    /// The real board (dump 2026-11-25): DEV_ID 0x418, Cortex-M4 r0p1, 256 KB.
    pub const BOARD: Ids = Ids { idcode: 0x2104_0418, cpuid: 0x410F_C241, flash_kb: 256 };
}

/// What one write step did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// An erase (20-40 ms with the CPU stalled): let the other tasks run.
    Erased,
    /// Programmed or compared; more to do.
    More,
    Done,
    Failed,
}

#[derive(Clone, Copy)]
struct Job {
    phase: Phase,
    page: u32,
    half: u32,
    tries: u8,
    programmed: u32,
    /// The first pack-log entry's address (None: no entry).
    pack: Option<u8>,
}

impl Job {
    const IDLE: Job = Job { phase: Phase::None, page: 0, half: 0, tries: 0, programmed: 0, pack: None };
}

/// A slot not read yet.
const UNKNOWN: [SlotState; 2] = [
    SlotState { slot: Slot::A, commit: None, fault: Some(SlotFault::NoCommit), tried: false, confirmed: false },
    SlotState { slot: Slot::B, commit: None, fault: Some(SlotFault::NoCommit), tried: false, confirmed: false },
];

pub struct Channel {
    pub state: State,
    pub error: Error,
    /// The flash address of a write error, or the offset of a refused chunk.
    pub error_addr: u32,
    /// The preconditions that failed at the last check.
    pub failing: u16,
    pub size: u32,
    pub crc: u32,
    pub received: u32,
    /// Both slots as stage 0 sees them, as last read from flash.
    pub slots: [SlotState; 2],
    /// Stage 0 is in the boot path ([`stage0_active`]), as last read.
    pub stage0: bool,
    /// The slot this image is for (`slot::install_target`), and the
    /// sequence it gets.
    pub target: Option<Slot>,
    pub seq: u32,
    /// Unlocked with [`DOWNGRADE_KEY`]: an older version may be staged.
    pub allow_older: bool,
    idle: u16,
    staged: Option<(SlotHeader, Trailer)>,
    job: Job,
}

/// Both slots as stage 0 judges them, from the flash as it is.
pub fn slot_states(f: &impl FlashView) -> [SlotState; 2] {
    Slot::ALL.map(|s| slot::check(s, f.bytes(s.record(), RECORD_HEAD), f.bytes(s.base(), MAX_IMAGE), crc32))
}

/// The slot stage 0 starts with these slots.
pub fn selected(slots: &[SlotState; 2]) -> Option<Slot> {
    slot::select(&slots[0], &slots[1])
}

/// Stage 0 is in the boot path (`bootloader/DESIGN.md`, "Activation"):
/// the boot window's `pop` zeroed (install step s4), the window reached
/// from the Seplos `main` (`bootimage::install::window_reached`: the
/// boot-window bootloader's call, or a stock one's download loop sliding
/// into the trampoline), stage 0's area holds code, and marker word 0 is
/// not "BOOT" (with "BOOT" the Seplos bootloader starts the application
/// itself). Pages 2-3 and the marker's
/// word 0 are what no application download changes. Without it no slot
/// ever runs: a slot written then is staging for the install.
pub fn stage0_active(f: &impl FlashView) -> bool {
    let h = f.bytes(WINDOW_POP, 2);
    let pop_zeroed = h[0] == 0 && h[1] == 0;
    let code = f.bytes(STAGE0, 4) != [0xFF; 4];
    let m = f.bytes(MARKER, 4);
    let marker = u32::from_le_bytes([m[0], m[1], m[2], m[3]]);
    pop_zeroed && code && marker != MARKER_BOOT && bootimage::install::window_reached(&super::guard::View(f))
}

/// The selected slot has not confirmed a start (`bootloader/DESIGN.md`):
/// no install until it has.
pub fn unconfirmed(slots: &[SlotState; 2]) -> bool {
    selected(slots).is_some_and(|s| !slots[s.index() as usize].confirmed)
}

fn commit_record(target: Slot, seq: u32, h: &SlotHeader, t: &Trailer) -> SlotCommit {
    SlotCommit { slot: target, seq, len: t.len, crc: t.crc, board: BOARD_ID, version: h.version }
}

impl Channel {
    pub const fn new() -> Self {
        Self {
            state: State::Idle,
            error: Error::None,
            error_addr: 0,
            failing: 0,
            size: 0,
            crc: 0,
            received: 0,
            slots: UNKNOWN,
            stage0: false,
            target: None,
            seq: 0,
            allow_older: false,
            idle: 0,
            staged: None,
            job: Job::IDLE,
        }
    }

    fn refuse(&mut self, e: Error) -> Result<(), Error> {
        self.error = e;
        Err(e)
    }

    fn fail(&mut self, e: Error, addr: u32) -> Error {
        self.state = State::Failed;
        self.error = e;
        self.error_addr = addr;
        self.job.phase = Phase::None;
        e
    }

    /// The slots as stage 0 sees them now, from the flash.
    pub fn refresh(&mut self, f: &impl FlashView) {
        self.slots = slot_states(f);
        self.stage0 = stage0_active(f);
    }

    /// The slot stage 0 starts now (as last read).
    pub fn active(&self) -> Option<Slot> {
        selected(&self.slots)
    }

    /// The version of the slot stage 0 starts now (its commit record).
    pub fn running_version(&self) -> Option<u32> {
        self.active().and_then(|s| self.slots[s.index() as usize].commit).map(|c| c.version)
    }

    /// FC10 0xB040: a new session (any state but Writing); with
    /// [`DOWNGRADE_KEY`] an older version may be installed.
    pub fn unlock(&mut self, key: [u16; 2]) -> Result<(), Error> {
        if self.state == State::Writing {
            return self.refuse(Error::WrongState);
        }
        if key != UNLOCK_KEY && key != DOWNGRADE_KEY {
            return self.refuse(Error::BadKey);
        }
        // The staging buffer is not cleared: every byte of an image is
        // received before it is used.
        *self = Self { slots: self.slots, ..Self::new() };
        self.state = State::Unlocked;
        self.allow_older = key == DOWNGRADE_KEY;
        Ok(())
    }

    /// FC10 0xB042: the file's size and CRC32, once a session.
    pub fn announce(&mut self, size: u32, crc: u32) -> Result<(), Error> {
        if self.state != State::Unlocked {
            return self.refuse(Error::WrongState);
        }
        if (size as usize) < MIN_FILE || size as usize > MAX_IMAGE || size % 4 != 0 {
            return self.refuse(Error::BadSize);
        }
        self.idle = 0;
        self.size = size;
        self.crc = crc;
        self.received = 0;
        self.state = State::Receiving;
        Ok(())
    }

    /// FC10 0xB050: `data` at byte `offset` of the staging buffer `buf`.
    /// The last byte stages the image: checks against `ids` and the flash.
    pub fn chunk(&mut self, buf: &mut [u8], offset: u32, data: &[u8], ids: Ids, f: &impl FlashView) -> Result<(), Error> {
        let end = offset + data.len() as u32;
        let last = |c: &Self, buf: &[u8]| end == c.received && offset < c.received && buf[offset as usize..end as usize] == *data;
        match self.state {
            State::Receiving => {}
            // The repeat of the chunk that completed the image.
            State::Staged | State::Failed if self.received == self.size && last(self, buf) => {
                return self.result_of_staging()
            }
            _ => return self.refuse(Error::WrongState),
        }
        if data.is_empty() || data.len() > CHUNK_MAX || data.len() % 2 != 0 {
            return self.refuse(Error::BadChunk);
        }
        if end > self.size {
            self.error_addr = offset;
            return self.refuse(Error::Overflow);
        }
        self.idle = 0;
        if offset != self.received {
            if last(self, buf) {
                return Ok(());
            }
            self.error_addr = offset;
            return self.refuse(Error::OutOfOrder);
        }
        buf[offset as usize..end as usize].copy_from_slice(data);
        self.received = end;
        if self.received == self.size {
            self.stage(&buf[..self.size as usize], ids, f);
            return self.result_of_staging();
        }
        Ok(())
    }

    fn result_of_staging(&self) -> Result<(), Error> {
        match self.state {
            State::Staged => Ok(()),
            _ => Err(self.error),
        }
    }

    /// The image is complete: its CRC, the target, then [`validate`].
    fn stage(&mut self, img: &[u8], ids: Ids, f: &impl FlashView) {
        if crc32(img) != self.crc {
            self.fail(Error::Crc, 0);
            return;
        }
        self.refresh(f);
        let (target, seq) = if self.stage0 {
            slot::install_target(&self.slots[0], &self.slots[1])
        } else {
            // No stage 0: nothing runs a slot, nothing confirms one. Slot A
            // is the install's staging, rewritten each time, the newest.
            let next = self.slots[0].seq().max(self.slots[1].seq()).saturating_add(1).min(u32::MAX - 1);
            (Slot::A, next)
        };
        self.target = Some(target);
        self.seq = seq;
        if self.stage0 && unconfirmed(&self.slots) {
            self.fail(Error::Unconfirmed, target.other().record());
            return;
        }
        match validate(img, ids, target) {
            Ok((h, _)) if self.stage0 && !slot::version_ok(h.version, self.running_version(), self.allow_older) => {
                self.fail(Error::Older, 0);
            }
            Ok(s) => {
                self.staged = Some(s);
                self.state = State::Staged;
                self.error = Error::None;
            }
            Err(e) => {
                self.fail(e, 0);
            }
        }
    }

    /// FC10 0xB060: write the staged image, its CRC32 given again;
    /// `failing`: the preconditions not met now (`precond::failing`);
    /// `pack`: the first pack-log entry (the address the new bootloader's
    /// boot window answers to; None: no entry).
    pub fn commit(&mut self, crc: u32, failing: u16, pack: Option<u8>, f: &impl FlashView) -> Result<(), Error> {
        if self.state != State::Staged {
            return self.refuse(Error::WrongState);
        }
        self.idle = 0;
        if crc != self.crc {
            return self.refuse(Error::CommitCrc);
        }
        self.failing = failing;
        if failing != 0 {
            return self.refuse(Error::Preconditions);
        }
        let before = self.slots;
        self.refresh(f);
        if self.slots != before {
            return Err(self.fail(Error::Changed, 0));
        }
        self.job = Job { phase: Phase::EraseRecord, pack, ..Job::IDLE };
        self.state = State::Writing;
        self.error = Error::None;
        Ok(())
    }

    /// FC10 0xB062 = 0xAB07: end the session (not while writing).
    pub fn abort(&mut self, value: u16) -> Result<(), Error> {
        if value != ABORT_VALUE {
            return self.refuse(Error::BadKey);
        }
        if self.state == State::Writing {
            return self.refuse(Error::WrongState);
        }
        *self = Self { slots: self.slots, ..Self::new() };
        self.error = Error::Aborted;
        Ok(())
    }

    /// Every 100 ms: an open session without commands for 30 s ends.
    pub fn tick(&mut self) {
        self.idle = self.idle.saturating_add(1);
        if matches!(self.state, State::Unlocked | State::Receiving | State::Staged) && self.idle >= SESSION_TICKS {
            self.state = State::Idle;
            self.error = Error::Timeout;
        }
    }

    /// The update task stops the write (a precondition went away).
    pub fn stop_write(&mut self, e: Error, failing: u16) {
        if self.state == State::Writing {
            self.failing = failing;
            self.fail(e, 0);
        }
    }

    /// The write's phase and the bytes programmed so far.
    pub fn progress(&self) -> (Phase, u32) {
        (self.job.phase, self.job.programmed)
    }

    /// The staged image's header and trailer (for the log).
    pub fn staged(&self) -> Option<(SlotHeader, Trailer)> {
        self.staged
    }

    /// One bounded step of the write (module docs); `buf`: the staging
    /// buffer.
    pub fn step<F: SlotFlash>(&mut self, buf: &[u8], flash: &mut F) -> Step {
        let (Some(target), Some((h, t)), State::Writing) = (self.target, self.staged, self.state) else {
            return Step::Failed;
        };
        let mut g = Guarded::new(flash, target);
        let r = self.job_step(&mut g, &buf[..self.size as usize], target, &h, &t);
        if let Some(addr) = g.refused {
            self.fail(Error::Guard, addr);
            return Step::Failed;
        }
        match r {
            Ok(s) => s,
            Err((e, addr)) => {
                self.fail(e, addr);
                Step::Failed
            }
        }
    }

    fn job_step<F: SlotFlash>(
        &mut self,
        g: &mut Guarded<'_, F>,
        img: &[u8],
        target: Slot,
        h: &SlotHeader,
        t: &Trailer,
    ) -> Result<Step, (Error, u32)> {
        let size = img.len() as u32;
        let pages = size.div_ceil(PAGE_SIZE);
        let record = target.record();
        let j = &mut self.job;
        match j.phase {
            Phase::None => Err((Error::WrongState, 0)),
            Phase::EraseRecord => {
                erase_checked(g, record, &mut j.tries)?;
                if j.tries == 0 {
                    *j = Job { phase: Phase::EraseSlot, page: 0, ..*j };
                }
                Ok(Step::Erased)
            }
            Phase::EraseSlot => {
                erase_checked(g, target.base() + j.page * PAGE_SIZE, &mut j.tries)?;
                if j.tries == 0 {
                    j.page += 1;
                    if j.page * PAGE_SIZE == SLOT_SIZE {
                        *j = Job { phase: Phase::Program, page: 0, half: 0, ..*j };
                    }
                }
                Ok(Step::Erased)
            }
            Phase::Program => {
                let page_base = target.base() + j.page * PAGE_SIZE;
                let page_bytes = (size - j.page * PAGE_SIZE).min(PAGE_SIZE);
                let end = (j.half + PROGRAM_BATCH).min(page_bytes / 2);
                while j.half < end {
                    let o = (j.page * PAGE_SIZE + 2 * j.half) as usize;
                    let v = u16::from_le_bytes([img[o], img[o + 1]]);
                    // Erased flash already reads 0xFFFF.
                    if v != 0xFFFF && !g.program(page_base + 2 * j.half, v) {
                        return retry_page(g, j, page_base + 2 * j.half, Error::Program);
                    }
                    j.half += 1;
                }
                j.programmed = j.page * PAGE_SIZE + 2 * j.half;
                if j.half == page_bytes / 2 {
                    j.phase = Phase::Verify;
                }
                Ok(Step::More)
            }
            Phase::Verify => {
                let page_base = target.base() + j.page * PAGE_SIZE;
                let from = (j.page * PAGE_SIZE) as usize;
                let to = (from + PAGE_SIZE as usize).min(img.len());
                if let Some(bad) = first_mismatch(g, page_base, &img[from..to]) {
                    return retry_page(g, j, bad, Error::Verify);
                }
                j.page += 1;
                j.tries = 0;
                j.half = 0;
                j.phase = if j.page == pages { Phase::PackLog } else { Phase::Program };
                Ok(Step::More)
            }
            Phase::PackLog => {
                let ok = match j.pack {
                    Some(addr) => write_checked(g, record + slot::REC_PACK_LOG, &pack::encode(addr)),
                    None => true,
                };
                if ok {
                    j.phase = Phase::Commit;
                    return Ok(Step::More);
                }
                retry_record(g, j, record, Error::PackLog)
            }
            Phase::Commit => {
                // Last: the record that makes stage 0 start the target.
                let rec = commit_record(target, self.seq, h, t).encode();
                if write_checked(g, record + slot::REC_COMMIT, &rec) {
                    j.phase = Phase::Check;
                    return Ok(Step::More);
                }
                retry_record(g, j, record, Error::CommitWrite)
            }
            Phase::Check => {
                let slots = slot_states(g);
                let st = slots[target.index() as usize];
                self.slots = slots;
                if selected(&slots) == Some(target) && st.seq() == self.seq && !st.tried {
                    j.phase = Phase::None;
                    self.state = State::Done;
                    self.error = Error::None;
                    Ok(Step::Done)
                } else {
                    Err((Error::NotChosen, record))
                }
            }
        }
    }
}

/// Erase `page` and check it reads erased. `tries`: 0 when it worked,
/// else the failed tries so far (the step is repeated); an error after
/// [`TRIES`].
fn erase_checked<F: SlotFlash>(g: &mut Guarded<'_, F>, page: u32, tries: &mut u8) -> Result<(), (Error, u32)> {
    let ok = g.erase(page);
    if g.refused.is_some() {
        return Err((Error::Guard, page));
    }
    match (ok, first_not_erased(g, page)) {
        (true, None) => {
            *tries = 0;
            Ok(())
        }
        (_, bad) => {
            *tries += 1;
            if *tries >= TRIES {
                Err((Error::Erase, bad.unwrap_or(page)))
            } else {
                Ok(())
            }
        }
    }
}

/// A page failed to program or verify: erase it and program it again from
/// its start, or the error after [`TRIES`].
fn retry_page<F: SlotFlash>(g: &mut Guarded<'_, F>, j: &mut Job, addr: u32, e: Error) -> Result<Step, (Error, u32)> {
    j.tries += 1;
    if j.tries >= TRIES {
        return Err((e, addr));
    }
    let page = addr & !(PAGE_SIZE - 1);
    let mut t = 0;
    erase_checked(g, page, &mut t)?;
    if t != 0 {
        return Err((Error::Erase, page));
    }
    j.half = 0;
    j.phase = Phase::Program;
    Ok(Step::Erased)
}

/// The pack-log entry or the commit record failed: erase the record page
/// and write both again, or the error after [`TRIES`].
fn retry_record<F: SlotFlash>(g: &mut Guarded<'_, F>, j: &mut Job, record: u32, e: Error) -> Result<Step, (Error, u32)> {
    j.tries += 1;
    if j.tries >= TRIES {
        return Err((e, record));
    }
    let mut t = 0;
    erase_checked(g, record, &mut t)?;
    if t != 0 {
        return Err((Error::Erase, record));
    }
    j.phase = Phase::PackLog;
    Ok(Step::Erased)
}

/// Program `bytes` (even length) at `addr`, in order, and read them back.
fn write_checked<F: SlotFlash>(g: &mut Guarded<'_, F>, addr: u32, bytes: &[u8]) -> bool {
    for (k, p) in bytes.chunks(2).enumerate() {
        let v = u16::from_le_bytes([p[0], p[1]]);
        if v != 0xFFFF && !g.program(addr + 2 * k as u32, v) {
            return false;
        }
    }
    first_mismatch(g, addr, bytes).is_none()
}

/// The first half-word of `expect` at `addr` that reads otherwise.
fn first_mismatch<F: SlotFlash>(g: &Guarded<'_, F>, addr: u32, expect: &[u8]) -> Option<u32> {
    let got = g.bytes(addr, expect.len());
    (0..expect.len() / 2).find(|&k| got[2 * k..2 * k + 2] != expect[2 * k..2 * k + 2]).map(|k| addr + 2 * k as u32)
}

/// The first half-word of the page at `page` that is not erased.
fn first_not_erased<F: SlotFlash>(g: &Guarded<'_, F>, page: u32) -> Option<u32> {
    let got = g.bytes(page, PAGE_SIZE as usize);
    (0..got.len() / 2).find(|&k| got[2 * k] != 0xFF || got[2 * k + 1] != 0xFF).map(|k| page + 2 * k as u32)
}

/// The checks of a complete file `img` for an update of `target` on the
/// MCU `ids`: its trailer, header, board, MCU, vectors, then stage 0's own
/// check of exactly what will be in flash with the commit record it gets.
pub fn validate(img: &[u8], ids: Ids, target: Slot) -> Result<(SlotHeader, Trailer), Error> {
    let n = img.len();
    if n < MIN_FILE || n > MAX_IMAGE {
        return Err(Error::Trailer);
    }
    let t = Trailer::parse(&img[n - TRAILER_LEN..]).map_err(|_| Error::Trailer)?;
    if t.kind != Kind::Bootloader || t.len as usize + TRAILER_LEN != n || t.len % 4 != 0 {
        return Err(Error::Trailer);
    }
    let image = &img[..t.len as usize];
    if crc32(image) != t.crc {
        return Err(Error::Trailer);
    }
    // Linked for the target; for the other slot (the one stage 0 starts):
    // the tool picked the wrong file.
    let linked = |base: u32, otherwise: Error| match base {
        b if b == target.base() => Ok(()),
        b if b == target.other().base() => Err(Error::Slot),
        _ => Err(otherwise),
    };
    linked(t.base, Error::Trailer)?;
    let h = SlotHeader::parse(&image[HEADER_OFFSET..HEADER_OFFSET + HEADER_LEN]).ok_or(Error::Header)?;
    linked(h.link, Error::Header)?;
    if h.board != BOARD_ID || t.board != BOARD_ID {
        return Err(Error::Board);
    }
    if !bootimage::mcu_ok(ids.idcode, ids.cpuid, ids.flash_kb) {
        return Err(Error::Mcu);
    }
    check_vectors(image, target)?;
    let mut rec = [0xFFu8; RECORD_HEAD];
    rec[..COMMIT_LEN].copy_from_slice(&commit_record(target, 1, &h, &t).encode());
    if !slot::check(target, &rec, img, crc32).usable() {
        return Err(Error::Stage0);
    }
    Ok((h, t))
}

/// The vector table at the start of the image: the initial SP in RAM and
/// 8-aligned; the reset vector, NMI and HardFault in the code after the
/// header with the Thumb bit; the other system vectors 0 or the same.
fn check_vectors(image: &[u8], slot: Slot) -> Result<(), Error> {
    let word = |i: usize| u32::from_le_bytes([image[4 * i], image[4 * i + 1], image[4 * i + 2], image[4 * i + 3]]);
    let sp = word(0);
    if sp & 7 != 0 || sp <= RAM_BASE || sp > RAM_END {
        return Err(Error::StackPointer);
    }
    let lo = slot.base() + (HEADER_OFFSET + HEADER_LEN) as u32;
    let hi = slot.base() + image.len() as u32;
    let inside = |v: u32| v & 1 == 1 && (v & !1) >= lo && (v & !1) < hi;
    if !inside(word(1)) {
        return Err(Error::ResetVector);
    }
    for i in 2..16 {
        let v = word(i);
        if (i <= 3 || v != 0) && !inside(v) {
            return Err(Error::Vector);
        }
    }
    Ok(())
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use bootimage::layout::FLASH_BASE;
    use bootimage::slot::{CONFIRM_MARK, REC_COMMIT, REC_CONFIRM, REC_PACK_LOG, REC_TRIAL, TRIAL_MARK};

    /// The 256 KB flash with the STM32F1's rules (a half-word programs only
    /// when erased, else PGERR and unchanged; an erase sets 0xFF), counting
    /// operations; after `cut` operations the power is gone: the cut
    /// operation is half done (erase: every other word; program: some bits
    /// not cleared), or with `cut_clean` complete (a reset after it), and
    /// nothing after it happens.
    pub struct FakeFlash {
        pub mem: Vec<u8>,
        pub ops: u32,
        pub cut: Option<u32>,
        pub cut_clean: bool,
        pub log: Vec<(char, u32)>,
        /// Erases at these pages do nothing (once each).
        pub bad_erase: Vec<u32>,
        /// Programs at these addresses store a wrong value (once each).
        pub bad_program: Vec<u32>,
    }

    impl FakeFlash {
        pub fn new() -> Self {
            FakeFlash { mem: vec![0xFF; 0x4_0000], ops: 0, cut: None, cut_clean: false, log: vec![], bad_erase: vec![], bad_program: vec![] }
        }
        fn at(a: u32) -> usize {
            (a - FLASH_BASE) as usize
        }
        fn half(&self, a: u32) -> u16 {
            u16::from_le_bytes([self.mem[Self::at(a)], self.mem[Self::at(a) + 1]])
        }
        fn set(&mut self, a: u32, v: u16) {
            self.mem[Self::at(a)..Self::at(a) + 2].copy_from_slice(&v.to_le_bytes());
        }
        /// None: power gone; Some(true): this is the cut operation, left
        /// half done.
        fn power(&mut self) -> Option<bool> {
            self.ops += 1;
            match self.cut {
                Some(c) if self.ops > c + 1 => None,
                Some(c) if self.ops == c + 1 => Some(!self.cut_clean),
                _ => Some(false),
            }
        }
        pub fn load(&mut self, addr: u32, bytes: &[u8]) {
            self.mem[Self::at(addr)..Self::at(addr) + bytes.len()].copy_from_slice(bytes);
        }
        /// Stage 0 in the boot path ([`stage0_active`]): the window's `pop`
        /// zeroed and code in stage 0's area (the marker stays erased).
        pub fn with_stage0() -> Self {
            let mut f = Self::new();
            f.load(WINDOW_POP, &[0, 0]);
            f.load(STAGE0, &[0x00, 0xB5, 0x01, 0x20]);
            let call = bootimage::install::thumb_bl(bootimage::install::MAIN_CALL, bootimage::layout::WINDOW);
            f.load(bootimage::install::MAIN_CALL, &[call[0].to_le_bytes(), call[1].to_le_bytes()].concat());
            f
        }
        /// A stock Seplos pack: the window's `pop` (0xBD10) intact, stage 0's
        /// area erased, "BOOT" in marker word 0.
        pub fn stock() -> Self {
            let mut f = Self::new();
            f.load(WINDOW_POP, &0xBD10u16.to_le_bytes());
            f.load(MARKER, &MARKER_BOOT.to_le_bytes());
            f
        }
        /// Stage 0's trial mark and the bootloader's confirm mark.
        pub fn confirm(&mut self, s: Slot) {
            self.load(s.record() + REC_TRIAL, &TRIAL_MARK.to_le_bytes());
            self.load(s.record() + REC_CONFIRM, &CONFIRM_MARK.to_le_bytes());
        }
    }

    impl FlashView for FakeFlash {
        fn bytes(&self, addr: u32, len: usize) -> &[u8] {
            &self.mem[Self::at(addr)..Self::at(addr) + len]
        }
    }

    impl SlotFlash for FakeFlash {
        fn erase(&mut self, page: u32) -> bool {
            let Some(cut) = self.power() else { return false };
            self.log.push(('E', page));
            if let Some(i) = self.bad_erase.iter().position(|&p| p == page) {
                self.bad_erase.remove(i);
                return true;
            }
            for a in (page..page + PAGE_SIZE).step_by(2) {
                if !cut || (a / 4) % 2 == 0 {
                    self.set(a, 0xFFFF);
                }
            }
            !cut
        }
        fn program(&mut self, addr: u32, v: u16) -> bool {
            let Some(cut) = self.power() else { return false };
            self.log.push(('P', addr));
            if self.half(addr) != 0xFFFF {
                return false;
            }
            let v = if let Some(i) = self.bad_program.iter().position(|&p| p == addr) {
                self.bad_program.remove(i);
                v ^ 0x0101
            } else if cut {
                v | 0x5A5A // half done: some bits not yet cleared
            } else {
                v
            };
            self.set(addr, v);
            !cut
        }
    }

    /// A bootloader file for `slot`: `len` bytes (a multiple of 4) with a
    /// vector table and the header, then its trailer (as osbl.py builds).
    pub fn image(slot: Slot, len: u32, version: u32) -> Vec<u8> {
        let mut img: Vec<u8> = (0..len).map(|i| (i as u8).wrapping_mul(31).wrapping_add(version as u8)).collect();
        let code = slot.base() + 0x60;
        let mut vt = vec![0x2000_4000u32, code + 0x101, code + 0x201, code + 0x203];
        vt.extend([0u32; 7]);
        vt.extend([code + 0x205, 0, 0, code + 0x207, code + 0x209]);
        for (i, w) in vt.iter().enumerate() {
            img[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        let h = SlotHeader { link: slot.base(), board: BOARD_ID, version, flags: 0 };
        img[HEADER_OFFSET..HEADER_OFFSET + HEADER_LEN].copy_from_slice(&h.encode());
        let t = Trailer { kind: Kind::Bootloader, len, crc: crc32(&img), board: BOARD_ID, flags: 0, base: slot.base() };
        img.extend(t.encode());
        img
    }

    /// `img` in its slot, committed with `seq`; `confirmed`: started once
    /// and confirmed.
    pub fn install(f: &mut FakeFlash, img: &[u8], seq: u32, confirmed: bool) {
        let t = Trailer::parse(&img[img.len() - TRAILER_LEN..]).unwrap();
        let s = Slot::at(t.base).unwrap();
        let h = SlotHeader::parse(&img[HEADER_OFFSET..HEADER_OFFSET + HEADER_LEN]).unwrap();
        f.load(s.base(), img);
        f.load(s.record() + REC_COMMIT, &commit_record(s, seq, &h, &t).encode());
        if confirmed {
            f.confirm(s);
        }
    }

    pub fn installed(img: &[u8], seq: u32) -> FakeFlash {
        let mut f = FakeFlash::with_stage0();
        install(&mut f, img, seq, true);
        f
    }

    /// A channel with its staging buffer.
    pub struct Rig {
        pub c: Channel,
        pub buf: Vec<u8>,
    }

    impl Rig {
        pub fn chunk(&mut self, off: u32, data: &[u8], ids: Ids, f: &FakeFlash) -> Result<(), Error> {
            self.c.chunk(&mut self.buf, off, data, ids, f)
        }
        pub fn step(&mut self, f: &mut FakeFlash) -> Step {
            self.c.step(&self.buf, f)
        }
    }

    impl std::ops::Deref for Rig {
        type Target = Channel;
        fn deref(&self) -> &Channel {
            &self.c
        }
    }

    impl std::ops::DerefMut for Rig {
        fn deref_mut(&mut self) -> &mut Channel {
            &mut self.c
        }
    }

    pub fn rig() -> Rig {
        Rig { c: Channel::new(), buf: vec![0; MAX_IMAGE] }
    }

    /// Unlock, announce and send `img` in `chunk`-byte chunks.
    pub fn send(c: &mut Rig, img: &[u8], chunk: usize, flash: &FakeFlash) -> Result<(), Error> {
        c.refresh(flash);
        c.unlock(UNLOCK_KEY)?;
        c.announce(img.len() as u32, crc32(img))?;
        let mut off = 0;
        for p in img.chunks(chunk) {
            c.chunk(off, p, Ids::BOARD, flash)?;
            off += p.len() as u32;
        }
        Ok(())
    }

    /// Run the write to its end; the steps taken.
    pub fn run(c: &mut Rig, flash: &mut FakeFlash) -> (Step, u32) {
        let mut n = 0;
        loop {
            n += 1;
            if let s @ (Step::Done | Step::Failed) = c.step(flash) {
                return (s, n);
            }
            assert!(n < 100_000);
        }
    }

    /// Send, commit (pack entry 0) and write `img`.
    fn update(f: &mut FakeFlash, img: &[u8]) -> (Step, Error, u32) {
        let mut c = rig();
        if let Err(e) = send(&mut c, img, CHUNK_MAX, f) {
            return (Step::Failed, e, c.error_addr);
        }
        if let Err(e) = c.commit(crc32(img), 0, Some(0), f) {
            return (Step::Failed, e, 0);
        }
        let s = run(&mut c, f).0;
        (s, c.error, c.error_addr)
    }

    fn chosen(f: &FakeFlash) -> Option<(Slot, u32)> {
        let s = slot_states(f);
        selected(&s).map(|x| (x, s[x.index() as usize].seq()))
    }

    #[test]
    fn full_update_of_slot_b() {
        let a = image(Slot::A, 6000, 1);
        let mut f = installed(&a, 5);
        let b = image(Slot::B, 9200, 2);
        let mut c = rig();
        send(&mut c, &b, CHUNK_MAX, &f).unwrap();
        assert_eq!((c.state, c.target, c.seq, c.active()), (State::Staged, Some(Slot::B), 6, Some(Slot::A)));
        c.commit(crc32(&b), 0, Some(3), &f).unwrap();
        assert_eq!(c.state, State::Writing);
        let (s, steps) = run(&mut c, &mut f);
        assert_eq!((s, c.state, c.error), (Step::Done, State::Done, Error::None));
        assert!(steps < 400, "{steps} steps");
        assert_eq!(chosen(&f), Some((Slot::B, 6)));
        // The whole file in the slot, the pack entry, trial and confirm erased.
        assert_eq!(f.bytes(Slot::B.base(), b.len()), &b[..]);
        assert_eq!(pack::scan(f.bytes(Slot::B.record() + REC_PACK_LOG, 64)).addr, Some(3));
        assert_eq!(f.bytes(Slot::B.record() + REC_TRIAL, 4), &[0xFF; 4]);
        // Slot A untouched, nothing outside B's window written.
        assert!(f.log.iter().all(|&(_, a)| super::super::guard::allowed(Slot::B, a, 2)));
        assert_eq!(slot_states(&f)[0].seq(), 5);
        assert_eq!(c.progress().1, b.len() as u32);
    }

    /// The order: the record page erased first, then the slot pages; the
    /// commit record's half-words last of all, after the pack-log entry,
    /// after every image page.
    #[test]
    fn commit_record_is_written_last() {
        let a = image(Slot::A, 4096, 1);
        let mut f = installed(&a, 1);
        let b = image(Slot::B, 5008, 2);
        let mut c = rig();
        send(&mut c, &b, 200, &f).unwrap();
        c.commit(crc32(&b), 0, Some(0), &f).unwrap();
        f.log.clear();
        assert_eq!(run(&mut c, &mut f).0, Step::Done);
        let rec = Slot::B.record();
        let erases: Vec<u32> = f.log.iter().filter(|o| o.0 == 'E').map(|o| o.1).collect();
        let pages: Vec<u32> = bootimage::layout::slot_pages(Slot::B).collect();
        assert_eq!(erases[0], rec, "the record page first");
        assert_eq!(&erases[1..], &pages[..5]);
        let first_commit = f.log.iter().position(|&(k, a)| k == 'P' && (rec..rec + 32).contains(&a)).unwrap();
        assert!(f.log[first_commit..].iter().all(|&(k, a)| k == 'P' && (rec..rec + 32).contains(&a)));
        let pack_at = f.log.iter().rposition(|&(_, a)| (rec + REC_PACK_LOG..rec + REC_PACK_LOG + 4).contains(&a)).unwrap();
        let last_image = f.log.iter().rposition(|&(_, a)| (Slot::B.base()..Slot::B.base() + SLOT_SIZE).contains(&a)).unwrap();
        assert!(last_image < pack_at && pack_at < first_commit);
    }

    /// A power cut inside, or a reset after, every flash operation of a
    /// write over an older image in B: stage 0 then starts the old slot or
    /// the new one, never neither; the new one only once the commit
    /// record's last half-word is complete; and the next update from that
    /// flash succeeds.
    #[test]
    fn power_cut_at_every_operation() {
        let a = image(Slot::A, 3008, 1);
        let old_b = image(Slot::B, 2608, 5);
        let b = image(Slot::B, 4208, 2);
        // A committed at 9 and confirmed; an older B at 4, tried and failed.
        let start = || {
            let mut f = installed(&a, 9);
            install(&mut f, &old_b, 4, false);
            f.load(Slot::B.record() + REC_TRIAL, &TRIAL_MARK.to_le_bytes());
            f
        };
        assert_eq!(chosen(&start()), Some((Slot::A, 9)));
        let probe = {
            let mut f = start();
            let before = f.ops;
            assert_eq!(update(&mut f, &b).0, Step::Done);
            f.ops - before
        };
        for clean in [false, true] {
            let mut new = vec![];
            for cut in 0..=probe {
                let mut f = start();
                let mut c = rig();
                send(&mut c, &b, CHUNK_MAX, &f).unwrap();
                c.commit(crc32(&b), 0, Some(0), &f).unwrap();
                f.cut = Some(f.ops + cut);
                f.cut_clean = clean;
                run(&mut c, &mut f);
                f.cut = None;
                match chosen(&f).expect("a slot starts") {
                    (Slot::A, seq) => assert_eq!(seq, 9, "cut {cut}"),
                    (Slot::B, seq) => {
                        assert_eq!(seq, 10, "cut {cut}");
                        assert_eq!(f.bytes(Slot::B.base(), b.len()), &b[..]);
                        new.push(cut);
                    }
                }
                // The update after it (the next start's), every few cuts.
                if cut % 97 == 0 || cut + 3 >= probe {
                    let (s, _) = chosen(&f).unwrap();
                    let again = if s == Slot::A { b.clone() } else { image(Slot::A, 3008, 3) };
                    if s == Slot::B {
                        // B new, not started: refused until it confirms.
                        assert_eq!(update(&mut f, &again).1, Error::Unconfirmed);
                        f.confirm(Slot::B);
                    }
                    assert_eq!(update(&mut f, &again).0, Step::Done, "cut {cut}: the update after it");
                }
            }
            let want: Vec<u32> = if clean { vec![probe - 1, probe] } else { vec![probe] };
            assert_eq!(new, want, "clean {clean}, {probe} operations");
        }
    }

    #[test]
    fn retries_then_reasons() {
        let a = image(Slot::A, 3008, 1);
        let b = image(Slot::B, 3008, 2);
        // One erase that does nothing, one bad word: retried, written.
        let mut f = installed(&a, 1);
        f.load(Slot::B.base() + 0x800, &[0u8; 8]); // old content in page 2
        f.bad_erase = vec![Slot::B.base() + 0x800];
        f.bad_program = vec![Slot::B.base() + 0x10];
        assert_eq!(update(&mut f, &b).0, Step::Done);
        assert_eq!(chosen(&f).unwrap().0, Slot::B);
        // An erase that never works: Erase, at that page; A stays.
        let mut f = installed(&a, 1);
        f.load(Slot::B.base() + 0x1000, &[0u8; 8]);
        f.bad_erase = vec![Slot::B.base() + 0x1000; 3];
        assert_eq!(update(&mut f, &b), (Step::Failed, Error::Erase, Slot::B.base() + 0x1000));
        assert_eq!(chosen(&f).unwrap().0, Slot::A);
        // A word that never programs right: Verify.
        let mut f = installed(&a, 1);
        f.bad_program = vec![Slot::B.base() + 0x20; 3];
        assert_eq!(update(&mut f, &b), (Step::Failed, Error::Verify, Slot::B.base() + 0x20));
        assert_eq!(chosen(&f).unwrap().0, Slot::A);
        // The commit record never right: CommitWrite; A stays.
        let mut f = installed(&a, 1);
        f.bad_program = vec![Slot::B.record() + 4; 3];
        assert_eq!(update(&mut f, &b).1, Error::CommitWrite);
        assert_eq!(chosen(&f).unwrap().0, Slot::A);
        // The pack entry once wrong: the record page erased, both again.
        let mut f = installed(&a, 1);
        f.bad_program = vec![Slot::B.record() + REC_PACK_LOG];
        assert_eq!(update(&mut f, &b).0, Step::Done);
        assert_eq!(pack::scan(f.bytes(Slot::B.record() + REC_PACK_LOG, 16)).addr, Some(0));
    }

    #[test]
    fn out_of_order_and_repeats() {
        let f = installed(&image(Slot::A, 3008, 1), 1);
        let b = image(Slot::B, 1008, 2);
        let mut c = rig();
        c.refresh(&f);
        let ids = Ids::BOARD;
        // Nothing before the unlock and the announcement.
        assert_eq!(c.announce(b.len() as u32, 0), Err(Error::WrongState));
        assert_eq!(c.chunk(0, &b[..8], ids, &f), Err(Error::WrongState));
        assert_eq!(c.unlock([0x424C, 0x5551]), Err(Error::BadKey));
        assert_eq!(c.state, State::Idle);
        c.unlock(UNLOCK_KEY).unwrap();
        assert_eq!(c.chunk(0, &b[..8], ids, &f), Err(Error::WrongState));
        assert_eq!(c.announce(MAX_IMAGE as u32 + 4, 0), Err(Error::BadSize));
        assert_eq!(c.announce(1042, 0), Err(Error::BadSize));
        assert_eq!(c.announce(MIN_FILE as u32 - 4, 0), Err(Error::BadSize));
        c.announce(b.len() as u32, crc32(&b)).unwrap();
        assert_eq!(c.announce(b.len() as u32, 0), Err(Error::WrongState), "once");
        c.chunk(0, &b[..100], ids, &f).unwrap();
        // The same chunk again (our reply was lost): taken, no change.
        c.chunk(0, &b[..100], ids, &f).unwrap();
        assert_eq!(c.received, 100);
        // A gap, a step back, the same offset with other bytes.
        assert_eq!(c.chunk(102, &b[102..110], ids, &f), Err(Error::OutOfOrder));
        assert_eq!(c.chunk(50, &b[50..100], ids, &f), Ok(()), "the tail of the last chunk is a repeat");
        assert_eq!(c.chunk(50, &b[50..60], ids, &f), Err(Error::OutOfOrder));
        let mut other = b[..100].to_vec();
        other[3] ^= 1;
        assert_eq!(c.chunk(0, &other, ids, &f), Err(Error::OutOfOrder));
        assert_eq!(c.error_addr, 0);
        // Chunk shapes.
        assert_eq!(c.chunk(100, &[], ids, &f), Err(Error::BadChunk));
        assert_eq!(c.chunk(100, &b[100..103], ids, &f), Err(Error::BadChunk));
        assert_eq!(c.chunk(100, &[0u8; CHUNK_MAX + 2], ids, &f), Err(Error::BadChunk));
        assert_eq!(c.chunk(1036, &[0u8; 8], ids, &f), Err(Error::Overflow));
        assert_eq!((c.state, c.received), (State::Receiving, 100), "refusals change nothing");
        let mut off = 100;
        for p in b[100..].chunks(CHUNK_MAX) {
            c.chunk(off, p, ids, &f).unwrap();
            off += p.len() as u32;
        }
        assert_eq!(c.state, State::Staged);
        // The last chunk once more (reply lost): Ok; anything else refused.
        let last = b.len() - (b.len() - 100) % CHUNK_MAX;
        c.chunk(last as u32, &b[last..], ids, &f).unwrap();
        assert_eq!(c.chunk(0, &b[..8], ids, &f), Err(Error::WrongState));
        assert_eq!(c.state, State::Staged);
    }

    #[test]
    fn image_checks() {
        let f = installed(&image(Slot::A, 3008, 1), 1);
        let stage = |img: &[u8], ids: Ids| {
            let mut c = rig();
            c.refresh(&f);
            c.unlock(UNLOCK_KEY).unwrap();
            c.announce(img.len() as u32, crc32(img)).unwrap();
            let mut off = 0;
            let mut r = Ok(());
            for p in img.chunks(CHUNK_MAX) {
                r = c.chunk(off, p, ids, &f);
                off += p.len() as u32;
            }
            (r, c.state, c.error)
        };
        let good = image(Slot::B, 2004, 3);
        assert_eq!(stage(&good, Ids::BOARD), (Ok(()), State::Staged, Error::None));
        // Built for the active slot: refused (0xB00B says B).
        assert_eq!(stage(&image(Slot::A, 2000, 3), Ids::BOARD).2, Error::Slot);
        // MCUs (`bootimage::mcu_ok`): a genuine F105 (Cortex-M3, IDCODE 0
        // without a debugger), the emulator's M3 r2p1; another device,
        // another core, another flash size.
        let mcu = |ids: Ids| stage(&good, ids).2;
        assert_eq!(mcu(Ids { idcode: 0, cpuid: 0x411F_C231, flash_kb: 256 }), Error::None);
        assert_eq!(mcu(Ids { idcode: 0x2104_0418, cpuid: 0x412F_C231, flash_kb: 256 }), Error::None);
        assert_eq!(mcu(Ids { idcode: 0x2000_0414, ..Ids::BOARD }), Error::Mcu);
        assert_eq!(mcu(Ids { idcode: 0, ..Ids::BOARD }), Error::Mcu, "IDCODE 0 only with a Cortex-M3");
        assert_eq!(mcu(Ids { cpuid: 0x410F_C270, ..Ids::BOARD }), Error::Mcu, "Cortex-M7");
        assert_eq!(mcu(Ids { flash_kb: 128, ..Ids::BOARD }), Error::Mcu);
        // The announced CRC wrong: the whole image refused.
        let mut c = rig();
        c.refresh(&f);
        c.unlock(UNLOCK_KEY).unwrap();
        c.announce(good.len() as u32, crc32(&good) ^ 1).unwrap();
        let mut off = 0;
        let mut r = Ok(());
        for p in good.chunks(CHUNK_MAX) {
            r = c.chunk(off, p, Ids::BOARD, &f);
            off += p.len() as u32;
        }
        assert_eq!((r, c.state), (Err(Error::Crc), State::Failed));
        // Damage, with a matching announced CRC each time.
        let with = |g: &dyn Fn(&mut Vec<u8>)| {
            let mut img = good.clone();
            g(&mut img);
            stage(&img, Ids::BOARD).2
        };
        let n = good.len();
        assert_eq!(with(&|i| i[100] ^= 1), Error::Trailer, "the trailer's CRC");
        assert_eq!(with(&|i| i[n - 4] ^= 1), Error::Trailer, "the trailer itself");
        assert_eq!(with(&|i| i.truncate(n - 4)), Error::Trailer);
        // Header and vectors, the trailer rebuilt over the change.
        let rebuilt = |at: usize, v: &[u8]| {
            let mut img = good[..n - TRAILER_LEN].to_vec();
            img[at..at + v.len()].copy_from_slice(v);
            let t = Trailer { kind: Kind::Bootloader, len: img.len() as u32, crc: crc32(&img), board: BOARD_ID, flags: 0, base: Slot::B.base() };
            img.extend(t.encode());
            stage(&img, Ids::BOARD).2
        };
        assert_eq!(rebuilt(HEADER_OFFSET, b"XSBH"), Error::Header);
        let other = |link: u32, board: u32| SlotHeader { link, board, version: 3, flags: 0 }.encode();
        assert_eq!(rebuilt(HEADER_OFFSET, &other(Slot::A.base(), BOARD_ID)), Error::Slot);
        assert_eq!(rebuilt(HEADER_OFFSET, &other(Slot::B.base(), 0x0418_4821)), Error::Board);
        let vec = |i: usize, v: u32| rebuilt(4 * i, &v.to_le_bytes());
        let code = Slot::B.base() + 0x60;
        assert_eq!(vec(0, 0x0800_1000), Error::StackPointer);
        assert_eq!(vec(0, 0x2001_0008), Error::StackPointer);
        assert_eq!(vec(0, 0x2000_4004), Error::StackPointer, "not 8-aligned");
        assert_eq!(vec(0, 0x2001_0000), Error::None, "the top of RAM");
        assert_eq!(vec(1, code + 0x100), Error::ResetVector, "no Thumb bit");
        assert_eq!(vec(1, Slot::B.base() + 0x41), Error::ResetVector, "in the header");
        assert_eq!(vec(1, Slot::A.base() + 0x101), Error::ResetVector, "the active slot");
        assert_eq!(vec(1, Slot::B.base() + 2004 + 1), Error::ResetVector, "past the image");
        assert_eq!(vec(1, 0x0800_8001), Error::ResetVector, "the app");
        assert_eq!(vec(3, 0), Error::Vector, "HardFault");
        assert_eq!(vec(14, 0x0800_0101), Error::Vector, "PendSV in the Seplos bootloader");
        assert_eq!(vec(7, 0), Error::None, "reserved");
    }

    #[test]
    fn no_install_while_the_selected_slot_is_unconfirmed() {
        let a = image(Slot::A, 3008, 1);
        let b = image(Slot::B, 3008, 2);
        // A confirmed; B installed (seq 2), not started yet: B is selected,
        // the target would be A, the proven one: refused until B confirms.
        let mut f = installed(&a, 1);
        assert_eq!(update(&mut f, &b).0, Step::Done);
        let a2 = image(Slot::A, 3200, 3);
        assert_eq!(update(&mut f, &a2), (Step::Failed, Error::Unconfirmed, Slot::B.record()));
        assert_eq!(chosen(&f), Some((Slot::B, 2)), "nothing written");
        f.confirm(Slot::B);
        assert_eq!(update(&mut f, &a2).0, Step::Done);
        assert_eq!(chosen(&f), Some((Slot::A, 3)));
        // B tried and never confirmed (it hung): A runs, B is the target.
        let mut f = installed(&a, 1);
        assert_eq!(update(&mut f, &b).0, Step::Done);
        f.load(Slot::B.record() + REC_TRIAL, &TRIAL_MARK.to_le_bytes());
        assert_eq!(chosen(&f), Some((Slot::A, 1)));
        assert_eq!(update(&mut f, &image(Slot::B, 3008, 4)).0, Step::Done);
        assert_eq!(chosen(&f), Some((Slot::B, 3)));
        // No usable slot at all: the install goes to A; the next waits.
        let mut f = FakeFlash::with_stage0();
        assert_eq!(update(&mut f, &a).0, Step::Done);
        assert_eq!(update(&mut f, &b).1, Error::Unconfirmed);
    }

    #[test]
    fn no_rollback_unless_asked() {
        let a = image(Slot::A, 3008, 5);
        let mut f = installed(&a, 1);
        // Older than the running A (5): refused, nothing written.
        let mut c = rig();
        assert_eq!(send(&mut c, &image(Slot::B, 3008, 4), CHUNK_MAX, &f), Err(Error::Older));
        assert_eq!(c.state, State::Failed);
        assert_eq!(chosen(&f), Some((Slot::A, 1)));
        // The same version again: fine (a failed trial committed again).
        assert_eq!(update(&mut f, &image(Slot::B, 3008, 5)).0, Step::Done);
        f.confirm(Slot::B);
        // Deliberately: the downgrade key.
        let older = image(Slot::A, 3008, 4);
        let mut c = rig();
        c.refresh(&f);
        c.unlock(DOWNGRADE_KEY).unwrap();
        assert!(c.allow_older);
        c.announce(older.len() as u32, crc32(&older)).unwrap();
        let mut off = 0;
        for p in older.chunks(CHUNK_MAX) {
            c.chunk(off, p, Ids::BOARD, &f).unwrap();
            off += p.len() as u32;
        }
        assert_eq!(c.state, State::Staged);
        c.commit(crc32(&older), 0, Some(0), &f).unwrap();
        assert_eq!(run(&mut c, &mut f).0, Step::Done);
        assert_eq!(chosen(&f), Some((Slot::A, 3)));
        // The next session is a normal one again.
        c.unlock(UNLOCK_KEY).unwrap();
        assert!(!c.allow_older);
    }

    #[test]
    fn commit_rules() {
        let a = image(Slot::A, 3008, 1);
        let b = image(Slot::B, 2000, 2);
        let mut f = installed(&a, 1);
        let mut c = rig();
        assert_eq!(c.commit(0, 0, None, &f), Err(Error::WrongState));
        send(&mut c, &b, CHUNK_MAX, &f).unwrap();
        let crc = crc32(&b);
        assert_eq!(c.commit(crc ^ 1, 0, None, &f), Err(Error::CommitCrc));
        assert_eq!(c.commit(crc, 0x0010, None, &f), Err(Error::Preconditions));
        assert_eq!((c.state, c.failing), (State::Staged, 0x0010), "taken again once the pack is fine");
        // The slots changed since staging (another B written meanwhile).
        let mut f2 = installed(&a, 1);
        install(&mut f2, &image(Slot::B, 2000, 7), 2, false);
        assert_eq!(c.commit(crc, 0, None, &f2), Err(Error::Changed));
        assert_eq!(c.state, State::Failed);
        // Abort: not while writing; ends a session.
        let mut c = rig();
        send(&mut c, &b, CHUNK_MAX, &f).unwrap();
        c.commit(crc, 0, None, &f).unwrap();
        assert_eq!(c.abort(ABORT_VALUE), Err(Error::WrongState));
        assert_eq!(c.unlock(UNLOCK_KEY), Err(Error::WrongState));
        // The task stops it: Failed, the old slot starts.
        c.step(&mut f);
        c.stop_write(Error::Preconditions, 0x0002);
        assert_eq!((c.state, c.error, c.failing), (State::Failed, Error::Preconditions, 0x0002));
        assert_eq!(c.step(&mut f), Step::Failed);
        assert_eq!(chosen(&f).unwrap().0, Slot::A);
        assert_eq!(c.abort(1), Err(Error::BadKey));
        c.abort(ABORT_VALUE).unwrap();
        assert_eq!((c.state, c.error), (State::Idle, Error::Aborted));
        // Without a pack entry: none written.
        let mut f = installed(&a, 1);
        let mut c = rig();
        send(&mut c, &b, CHUNK_MAX, &f).unwrap();
        c.commit(crc, 0, None, &f).unwrap();
        assert_eq!(run(&mut c, &mut f).0, Step::Done);
        assert_eq!(f.bytes(Slot::B.record() + REC_PACK_LOG, 4), &[0xFF; 4]);
    }

    #[test]
    fn session_timeout() {
        let f = installed(&image(Slot::A, 3008, 1), 1);
        let b = image(Slot::B, 2000, 2);
        let mut c = rig();
        c.unlock(UNLOCK_KEY).unwrap();
        c.announce(b.len() as u32, crc32(&b)).unwrap();
        for _ in 0..SESSION_TICKS - 1 {
            c.tick();
        }
        c.chunk(0, &b[..100], Ids::BOARD, &f).unwrap(); // a command: the clock restarts
        for _ in 0..SESSION_TICKS - 1 {
            c.tick();
        }
        assert_eq!(c.state, State::Receiving);
        c.tick();
        assert_eq!((c.state, c.error), (State::Idle, Error::Timeout));
    }

    /// No valid slot: the target is A with sequence 1; then B with 2, A
    /// with 3 (each started and confirmed in between).
    #[test]
    fn first_install_then_alternating() {
        let mut f = FakeFlash::with_stage0();
        let mut c = rig();
        let a = image(Slot::A, 2000, 1);
        send(&mut c, &a, CHUNK_MAX, &f).unwrap();
        assert_eq!((c.target, c.seq), (Some(Slot::A), 1));
        for (k, img) in [a, image(Slot::B, 2400, 2), image(Slot::A, 2800, 3)].iter().enumerate() {
            assert_eq!(update(&mut f, img).0, Step::Done, "update {k}");
            let s = chosen(&f).unwrap();
            assert_eq!(s.1, k as u32 + 1);
            f.confirm(s.0);
        }
        let s = slot_states(&f);
        assert_eq!((selected(&s), s[0].commit.unwrap().version), (Some(Slot::A), 3));
    }

    /// A stock pack (no stage 0): every update rewrites slot A, the
    /// install's staging, with the newest sequence; no Unconfirmed, B
    /// untouched. With stage 0 the usual rules (the next waits for a
    /// confirm).
    #[test]
    fn without_stage0_slot_a_is_staging() {
        let mut f = FakeFlash::stock();
        assert!(!stage0_active(&f));
        let a1 = image(Slot::A, 2000, 1);
        let a2 = image(Slot::A, 2400, 2);
        assert_eq!(update(&mut f, &a1).0, Step::Done);
        assert_eq!(chosen(&f), Some((Slot::A, 1)));
        let b_before = f.bytes(Slot::B.base(), 64).to_vec();
        assert_eq!(update(&mut f, &a2).0, Step::Done, "no Unconfirmed without stage 0");
        assert_eq!(chosen(&f), Some((Slot::A, 2)));
        assert_eq!(f.bytes(Slot::B.base(), 64), &b_before[..], "B untouched");
        // An erased marker with the window intact is still no stage 0.
        let mut g = FakeFlash::new();
        g.load(WINDOW_POP, &0xBD10u16.to_le_bytes());
        assert!(!stage0_active(&g));
        // Uninstalled ("BOOT" written back) over an installed stage 0: no
        // slot runs, so no Unconfirmed either.
        let mut h = FakeFlash::with_stage0();
        assert!(stage0_active(&h));
        h.load(MARKER, &MARKER_BOOT.to_le_bytes());
        assert!(!stage0_active(&h));
    }
}
