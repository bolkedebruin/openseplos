//! Config pages in flash: writing them as C does, plus a backup copy.
//!
//! C (V1.43l 0x08014690 / 0x0800A634, V1.5D 0x08014E10 / 0x0800A830)
//! erases the page (0x0800C3F4, V1.5D 0x0800C7BC) and programs the words
//! in order with `FLASH_ProgramWord` (0x0800C470, V1.5D 0x0800C838): a
//! word that does not end with status 4 (complete) is tried again, at most
//! 50 failures per save. No read-back. A power cut between the erase and
//! the last word (the checksum) leaves a page whose checksum fails; at the
//! next start C writes its factory defaults there (0x080145A4) and the
//! settings are gone.
//!
//! Rust writes the same page, at the same address, in the same format (C
//! reads it after a downgrade), and verifies it by reading it back. Before
//! that it writes the same words to a backup page ([`PRIMARY_BACKUP`],
//! [`SECONDARY_BACKUP`]: the second half of each 4 KB config area, erased
//! and never touched by C V1.43l / V1.5D or the bootloader). So at any
//! moment one of the two holds a complete page: a cut while the backup is
//! written leaves the old main page, a cut while the main page is written
//! leaves the new backup. At start-up ([`load`]) the main page wins if its
//! checksum is good; otherwise the backup is used and copied back to the
//! main page. With neither good, the caller falls back to the defaults
//! (and, unlike C, does not write them).
//!
//! A page that already holds the words is not written again (no erase):
//! C erases and programs at every save, so a tool repeating the same write
//! wore the page and stalled the CPU 2 x 20-40 ms each time. Deliberate
//! difference; the page contents are the same.
//!
//! Saves are coalesced ([`Coalesce`], IMPROVEMENTS.md 34): C saves inside
//! the Modbus handler at once, every write (0x1300 0x0801235A, 0x1400
//! 0x080121D0, 0x1700 0x0801299A, 0x1800 0x080129B0, 0x151B 0x08014614,
//! each calling 0x08014690 or 0x0800A634). Here the first save of a page
//! pair is written at once too, but after it at most one per
//! [`MIN_INTERVAL_MS`]: a write within the interval updates the RAM copy at
//! once (what every reader uses, so a read-back right after the write
//! shows it) and leaves its page pending; the newest pending page is
//! written when the interval has run out, or at once before any reset or
//! power-off (`config::runtime::flush_pending`). The page written is the
//! one C would have written last, only later. Deliberate difference.

use super::flash::compute_checksum;

/// C's config page, and its backup.
pub const PRIMARY_MAIN: u32 = super::flash::PRIMARY_CONFIG_ADDR;
pub const PRIMARY_BACKUP: u32 = 0x0803_E800;
/// C's calibration/identity page, and its backup.
pub const SECONDARY_MAIN: u32 = super::flash::SECONDARY_CONFIG_ADDR;
pub const SECONDARY_BACKUP: u32 = 0x0803_F800;
/// STM32F105 page size.
pub const PAGE: u32 = bootimage::layout::PAGE_SIZE;

/// C's retry budget for one save (0x080146E2: up to 0x32 failed words).
pub const MAX_FAILED_WORDS: u32 = 50;

/// The flash operations a page write needs.
pub trait Flash {
    /// Erase the 2 KB page at `addr`. False on an error.
    fn erase(&mut self, addr: u32) -> bool;
    /// Program one word (two half-words). False on an error.
    fn program(&mut self, addr: u32, word: u32) -> bool;
    fn read(&self, addr: u32) -> u32;
}

fn allowed(addr: u32) -> bool {
    matches!(addr, PRIMARY_MAIN | PRIMARY_BACKUP | SECONDARY_MAIN | SECONDARY_BACKUP)
}

/// Whether the page at `addr` already holds `words`.
fn holds<F: Flash>(f: &F, addr: u32, words: &[u32]) -> bool {
    words.iter().enumerate().all(|(i, &w)| f.read(addr + 4 * i as u32) == w)
}

/// Whether both pages already hold `words` ([`commit`] then writes nothing).
pub fn unchanged<F: Flash>(f: &F, main: u32, backup: u32, words: &[u32]) -> bool {
    holds(f, main, words) && holds(f, backup, words)
}

/// Erase and program one page as C does, then read it back. Three tries.
/// Nothing when the page already holds `words`.
pub fn write_page<F: Flash>(f: &mut F, addr: u32, words: &[u32]) -> bool {
    if !allowed(addr) || words.len() * 4 > PAGE as usize {
        return false;
    }
    if holds(f, addr, words) {
        return true;
    }
    for _ in 0..3 {
        let mut failed = 0;
        f.erase(addr);
        let mut i = 0;
        while i < words.len() && failed < MAX_FAILED_WORDS {
            if f.program(addr + 4 * i as u32, words[i]) {
                i += 1;
            } else {
                failed += 1;
            }
        }
        if holds(f, addr, words) {
            return true;
        }
    }
    false
}

/// Write `words` to the backup page, then to the main page (each only if
/// it differs).
pub fn commit<F: Flash>(f: &mut F, main: u32, backup: u32, words: &[u32]) -> bool {
    let b = write_page(f, backup, words);
    let m = write_page(f, main, words);
    m && b
}

/// The shortest time between two writes of one page pair (main and
/// backup). 30 s, the loss window the RTC capacity record already has
/// (`persist_task`, every 30 s): a burst of writes (BMS-Studio writes the
/// registers and the switches one request each; a tool in a loop) costs
/// two saves, and a flood at most one erase of each page per 30 s (2880 a
/// day, against 10k cycles guaranteed for an STM32F1 page) instead of one
/// per write, with a 2 x 20-40 ms stall each. Only an unannounced end of
/// the run loses the pending page: a crash or a watchdog reset with the
/// feeder stalled, or the cells cut off (`config::runtime`).
pub const MIN_INTERVAL_MS: u64 = 30_000;

/// The saves of one page pair, coalesced: the first at once, then at most
/// one per [`MIN_INTERVAL_MS`], the newest page in between kept pending.
/// Pure: the caller writes the words it gets ([`commit`]), outside any
/// lock it holds this in.
pub struct Coalesce<const W: usize> {
    pending: Option<[u32; W]>,
    /// When a page was last handed out to be written (ms).
    last_write_ms: Option<u64>,
}

impl<const W: usize> Coalesce<W> {
    pub const fn new() -> Self {
        Coalesce { pending: None, last_write_ms: None }
    }

    fn ready(&self, now_ms: u64) -> bool {
        self.last_write_ms.map_or(true, |t| now_ms.saturating_sub(t) >= MIN_INTERVAL_MS)
    }

    fn write(&mut self, words: [u32; W], now_ms: u64) -> Option<[u32; W]> {
        self.pending = None;
        self.last_write_ms = Some(now_ms);
        Some(words)
    }

    /// A new page, `unchanged` when both flash pages already hold it
    /// ([`unchanged`]). The words to write now (the interval then counts
    /// from `now_ms`), or None: nothing to write (an older pending page is
    /// dropped, this newer one is in flash already) or the interval runs
    /// (this page pending, replacing an older one).
    pub fn offer(&mut self, words: &[u32; W], unchanged: bool, now_ms: u64) -> Option<[u32; W]> {
        if unchanged {
            self.pending = None;
            None
        } else if self.ready(now_ms) {
            self.write(*words, now_ms)
        } else {
            self.pending = Some(*words);
            None
        }
    }

    /// The pending page once the interval has run out, or with `flush`
    /// whatever the interval (before a reset or a power-off).
    pub fn take(&mut self, now_ms: u64, flush: bool) -> Option<[u32; W]> {
        match self.pending {
            Some(w) if flush || self.ready(now_ms) => self.write(w, now_ms),
            _ => None,
        }
    }

    /// The pending page once the interval has run out.
    pub fn due(&mut self, now_ms: u64) -> Option<[u32; W]> {
        self.take(now_ms, false)
    }

    /// The pending page now, whatever the interval.
    pub fn flush(&mut self, now_ms: u64) -> Option<[u32; W]> {
        self.take(now_ms, true)
    }

    pub fn is_pending(&self) -> bool {
        self.pending.is_some()
    }
}

/// Where [`load`] found a good page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Main,
    /// The main page was bad; the backup was used (and copied back:
    /// `restored` tells whether that worked).
    Backup { restored: bool },
    /// Neither page is good.
    None,
}

fn read_page<F: Flash, const N: usize>(f: &F, addr: u32) -> [u32; N] {
    let mut w = [0u32; N];
    for (i, x) in w.iter_mut().enumerate() {
        *x = f.read(addr + 4 * i as u32);
    }
    w
}

fn good(w: &[u32]) -> bool {
    let (data, sum) = w.split_at(w.len() - 1);
    compute_checksum(data) == sum[0]
}

/// The page to start from: main if its checksum is good, else the backup
/// (copied back to main). `N` words, the last the checksum.
pub fn load<F: Flash, const N: usize>(f: &mut F, main: u32, backup: u32) -> ([u32; N], Source) {
    let m: [u32; N] = read_page(f, main);
    if good(&m) {
        return (m, Source::Main);
    }
    let b: [u32; N] = read_page(f, backup);
    if good(&b) {
        let restored = write_page(f, main, &b);
        return (b, Source::Backup { restored });
    }
    (m, Source::None)
}

/// The on-chip flash (`platform::flash`): each erase and each half-word
/// program runs with interrupts off; nothing in between does. An erase
/// stalls the CPU (code runs from flash) for 20-40 ms either way, as in C.
/// Only [`write_page`] calls it, behind its page guard.
#[cfg(feature = "hal")]
pub mod hal {
    use crate::platform::flash;

    /// Each BSY wait (erase ~20-40 ms, program ~50 us), bounded.
    const WAIT_US: u32 = 100_000;

    /// The on-chip flash. Locked again when dropped.
    pub struct Stm32Flash(flash::Unlocked);

    impl Stm32Flash {
        pub fn new() -> Self {
            Stm32Flash(flash::Unlocked::new())
        }
    }

    impl super::Flash for Stm32Flash {
        fn erase(&mut self, addr: u32) -> bool {
            flash::erase_page(addr, WAIT_US).ok()
        }

        fn program(&mut self, addr: u32, word: u32) -> bool {
            // Two half-words, as FLASH_ProgramWord (low half first).
            flash::program_half(addr, word as u16, WAIT_US).ok() && flash::program_half(addr + 2, (word >> 16) as u16, WAIT_US).ok()
        }

        fn read(&self, addr: u32) -> u32 {
            // SAFETY: a word of the on-chip flash (the config pages).
            unsafe { (addr as *const u32).read_volatile() }
        }
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::config::flash::{PRIMARY_CONFIG_WORDS, PRIMARY_DATA_WORDS};

    /// Flash with the STM32F1's rules (program only erased half-words;
    /// a page erase sets 0xFF), and a power cut after `budget` operations.
    pub struct FakeFlash {
        pub mem: std::collections::HashMap<u32, u16>,
        pub budget: Option<u32>,
        pub ops: u32,
    }

    impl FakeFlash {
        pub fn new() -> Self {
            FakeFlash { mem: Default::default(), budget: None, ops: 0 }
        }
        fn alive(&mut self) -> bool {
            self.ops += 1;
            self.budget.map_or(true, |b| self.ops <= b)
        }
        fn half(&self, a: u32) -> u16 {
            *self.mem.get(&a).unwrap_or(&0xFFFF)
        }
    }

    impl Flash for FakeFlash {
        fn erase(&mut self, addr: u32) -> bool {
            if !self.alive() {
                return false;
            }
            for a in (addr..addr + PAGE).step_by(2) {
                self.mem.remove(&a);
            }
            true
        }
        fn program(&mut self, addr: u32, word: u32) -> bool {
            if !self.alive() {
                return false;
            }
            for (a, h) in [(addr, word as u16), (addr + 2, (word >> 16) as u16)] {
                if self.half(a) != 0xFFFF && h != 0 {
                    return false; // PGERR
                }
                self.mem.insert(a, h);
            }
            true
        }
        fn read(&self, addr: u32) -> u32 {
            self.half(addr) as u32 | (self.half(addr + 2) as u32) << 16
        }
    }

    fn page(seed: u32) -> [u32; PRIMARY_CONFIG_WORDS] {
        let mut w = [0u32; PRIMARY_CONFIG_WORDS];
        for (i, x) in w.iter_mut().take(PRIMARY_DATA_WORDS).enumerate() {
            *x = seed.wrapping_mul(0x9E37_79B9).wrapping_add(i as u32);
        }
        w[PRIMARY_DATA_WORDS] = compute_checksum(&w[..PRIMARY_DATA_WORDS]);
        w
    }

    #[test]
    fn write_and_read_back() {
        let mut f = FakeFlash::new();
        let p = page(1);
        assert!(commit(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP, &p));
        let (got, src) = load::<_, PRIMARY_CONFIG_WORDS>(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP);
        assert_eq!((got, src), (p, Source::Main));
        assert!(!write_page(&mut f, 0x0803_D000, &p), "only the config pages");
        assert!(!write_page(&mut f, 0x0800_8000, &p));
    }

    /// A power cut at every point of a save: the next start finds the old
    /// or the new settings, never nothing.
    #[test]
    fn power_cut_anywhere_keeps_a_good_page() {
        let (old, new) = (page(1), page(2));
        let ops = {
            let mut f = FakeFlash::new();
            commit(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP, &old);
            f.ops = 0;
            commit(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP, &new);
            f.ops
        };
        assert_eq!(ops, 2 * (1 + PRIMARY_CONFIG_WORDS as u32));
        for cut in 0..=ops {
            let mut f = FakeFlash::new();
            commit(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP, &old);
            f.ops = 0;
            f.budget = Some(cut);
            commit(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP, &new);
            f.budget = None;
            let (got, src) = load::<_, PRIMARY_CONFIG_WORDS>(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP);
            assert!(got == old || got == new, "cut after {cut} ops: {src:?}");
            assert_ne!(src, Source::None);
            // After a cut during the main page, the backup was copied back.
            let (again, src2) = load::<_, PRIMARY_CONFIG_WORDS>(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP);
            assert_eq!((again, src2), (got, Source::Main), "cut after {cut}");
        }
    }

    /// The same page again: no erase, no program. One page differing (C
    /// wrote the main page): only that one.
    #[test]
    fn unchanged_page_is_not_written() {
        let mut f = FakeFlash::new();
        let p = page(1);
        assert!(commit(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP, &p));
        assert!(unchanged(&f, PRIMARY_MAIN, PRIMARY_BACKUP, &p));
        f.ops = 0;
        assert!(commit(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP, &p));
        assert_eq!(f.ops, 0, "no flash operation");
        write_page(&mut f, PRIMARY_MAIN, &page(3)); // C after a downgrade
        assert!(!unchanged(&f, PRIMARY_MAIN, PRIMARY_BACKUP, &p));
        f.ops = 0;
        assert!(commit(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP, &p));
        assert_eq!(f.ops, 1 + PRIMARY_CONFIG_WORDS as u32, "the main page only");
        assert_eq!(load::<_, PRIMARY_CONFIG_WORDS>(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP), (p, Source::Main));
    }

    type Gate = Coalesce<PRIMARY_CONFIG_WORDS>;

    /// A write as `config::runtime` does it: offered, written when the gate
    /// hands it out. True when it was written.
    fn save(g: &mut Gate, f: &mut FakeFlash, p: &[u32; PRIMARY_CONFIG_WORDS], now: u64) -> bool {
        let u = unchanged(f, PRIMARY_MAIN, PRIMARY_BACKUP, p);
        g.offer(p, u, now).map(|w| assert!(commit(f, PRIMARY_MAIN, PRIMARY_BACKUP, &w))).is_some()
    }

    fn write_out(f: &mut FakeFlash, w: Option<[u32; PRIMARY_CONFIG_WORDS]>) -> bool {
        w.map(|w| assert!(commit(f, PRIMARY_MAIN, PRIMARY_BACKUP, &w))).is_some()
    }

    fn loaded(f: &mut FakeFlash) -> [u32; PRIMARY_CONFIG_WORDS] {
        load::<_, PRIMARY_CONFIG_WORDS>(f, PRIMARY_MAIN, PRIMARY_BACKUP).0
    }

    /// A burst of changed writes: the first written at once, the other 20
    /// within the interval as one save of the last, when it has run out.
    #[test]
    fn burst_of_writes_is_one_save() {
        let mut f = FakeFlash::new();
        let mut g = Gate::new();
        assert!(save(&mut g, &mut f, &page(1), 1_000), "the first at once, as C");
        assert_eq!(loaded(&mut f), page(1));
        f.ops = 0;
        for i in 0..20u32 {
            assert!(!save(&mut g, &mut f, &page(10 + i), 1_000 + 500 * i as u64));
        }
        assert!(g.is_pending());
        assert_eq!(f.ops, 0, "no erase within the interval");
        assert_eq!(loaded(&mut f), page(1));
        assert!(!write_out(&mut f, g.due(1_000 + MIN_INTERVAL_MS - 1)));
        assert!(write_out(&mut f, g.due(1_000 + MIN_INTERVAL_MS)));
        assert_eq!(f.ops, 2 * (1 + PRIMARY_CONFIG_WORDS as u32), "one save: two pages");
        assert_eq!(loaded(&mut f), page(29), "the last write");
        assert!(!g.is_pending());
        assert!(!write_out(&mut f, g.due(1_000 + 10 * MIN_INTERVAL_MS)), "nothing left");
        // Long after: at once again.
        assert!(save(&mut g, &mut f, &page(40), 1_000 + 10 * MIN_INTERVAL_MS));
        assert_eq!(loaded(&mut f), page(40));
    }

    /// A reset or power-off within the interval writes the pending page
    /// first; with nothing pending, nothing.
    #[test]
    fn pending_save_flushed_on_reset() {
        let mut f = FakeFlash::new();
        let mut g = Gate::new();
        assert!(save(&mut g, &mut f, &page(1), 0));
        assert!(!save(&mut g, &mut f, &page(2), 100));
        assert!(write_out(&mut f, g.flush(200)), "0x1518 at 200 ms");
        assert_eq!(loaded(&mut f), page(2));
        f.ops = 0;
        assert!(!write_out(&mut f, g.flush(300)));
        assert!(!write_out(&mut f, g.due(300 + MIN_INTERVAL_MS)));
        assert_eq!(f.ops, 0);
    }

    /// A write of what flash holds: nothing written, nor the interval
    /// started; it also drops an older pending page (it is newer).
    #[test]
    fn no_save_when_nothing_changed() {
        let mut f = FakeFlash::new();
        commit(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP, &page(1));
        let mut g = Gate::new();
        f.ops = 0;
        for t in 0..5 {
            assert!(!save(&mut g, &mut f, &page(1), t * 100));
        }
        assert_eq!(f.ops, 0);
        assert!(!g.is_pending());
        // Not counted as a write: a change right after goes at once.
        assert!(save(&mut g, &mut f, &page(2), 600));
        assert!(!save(&mut g, &mut f, &page(3), 700));
        assert!(!save(&mut g, &mut f, &page(2), 800), "back to what flash holds");
        assert!(!g.is_pending());
        f.ops = 0;
        assert!(!write_out(&mut f, g.flush(900)));
        assert!(!write_out(&mut f, g.due(600 + MIN_INTERVAL_MS)));
        assert_eq!(f.ops, 0);
        assert_eq!(loaded(&mut f), page(2));
    }

    /// C only writes the main page: a page C wrote is used as it is.
    #[test]
    fn page_written_by_c_wins() {
        let mut f = FakeFlash::new();
        commit(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP, &page(1));
        write_page(&mut f, PRIMARY_MAIN, &page(3)); // C after a downgrade
        let (got, src) = load::<_, PRIMARY_CONFIG_WORDS>(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP);
        assert_eq!((got, src), (page(3), Source::Main));
        // Both erased (a new board): nothing.
        let mut f = FakeFlash::new();
        assert_eq!(load::<_, PRIMARY_CONFIG_WORDS>(&mut f, PRIMARY_MAIN, PRIMARY_BACKUP).1, Source::None);
    }
}
