//! The firmware side of the parameter writes: loading the config pages at
//! start-up, and putting a new config / calibration page into RAM and
//! flash and applying it, as C does after a Modbus write
//! (`config::write` has the C references).
//!
//! Runs in the Modbus tasks (`modbus::task`), synchronously: nothing else
//! runs on the executor in between, so the other tasks see the old or the
//! new config, never a mix. The flash writes block the executor for about
//! 2 x (20-40 ms erase + 57 x 2 x ~60 us program) per page; C stalls its
//! main loop the same way. Interrupts are off only around each single
//! erase / half-word program (`config::store::hal`). Deliberate difference
//! (IMPROVEMENTS.md 34): within 30 s of the last save of a page the flash
//! write waits (`store::Coalesce`): the RAM copy, which every reader uses,
//! changes at once all the same.
//!
//! Applied at once, as C: the config (every task reads the RAM copy; the
//! CAN task re-derives its DVCC settings and Pylon/Victron selection,
//! `GENERATION`), the capacities (SOC task), the calibration page (fuel
//! gauge and BMS tasks re-read it). Deliberate differences, after the next
//! start only: an inverter protocol on another bus (CAN <-> RS485 / UART5,
//! C re-inits the port in 0x0801168C) and the RS485-2 mode cfg+0xDC bit1
//! (C 0x080104BC at the end of apply_config_changes).

use super::store::{self, hal::Stm32Flash, Source};
use super::types::{BmsConfig, BmsRuntimeState};
use super::write::{self as cfgw, CONFIG_BYTES};
use super::{apply, flash, secondary};
use crate::shared::Shared;
use core::sync::atomic::Ordering;

/// The coalesced saves of the config page pair and of the calibration page
/// pair (`store::Coalesce`, IMPROVEMENTS.md 34).
static PRIMARY_SAVES: Shared<store::Coalesce<{ flash::PRIMARY_CONFIG_WORDS }>> = Shared::new(store::Coalesce::new());
static SECONDARY_SAVES: Shared<store::Coalesce<{ flash::SECONDARY_CONFIG_WORDS }>> = Shared::new(store::Coalesce::new());

fn now_ms() -> u64 {
    embassy_time::Instant::now().as_millis()
}

/// Write `words` to the backup page, then the main page (`store::commit`),
/// outside the coalescing state's `with`: the CPU stalls 2 x 20-40 ms.
#[inline(never)]
fn commit(what: &str, main: u32, backup: u32, words: &[u32]) -> bool {
    let ok = store::commit(&mut Stm32Flash::new(), main, backup, words);
    if ok {
        defmt::info!("{=str} page saved (checksum {=u32:08X})", what, words[words.len() - 1]);
    } else {
        defmt::error!("{=str} page save failed (read-back differs)", what);
    }
    ok
}

/// One page offered to its coalescing state: written now, pending (logged
/// when it starts to wait), or nothing (both pages hold it already).
/// False only when a write now failed.
fn offer<const W: usize>(saves: &Shared<store::Coalesce<W>>, what: &str, main: u32, backup: u32, words: &[u32; W]) -> bool {
    let unchanged = store::unchanged(&Stm32Flash::new(), main, backup, words);
    let (write, newly_pending) = saves.with(|s| {
        let was = s.is_pending();
        let w = s.offer(words, unchanged, now_ms());
        (w, !was && s.is_pending())
    });
    if unchanged {
        defmt::info!("{=str} page unchanged: not written", what);
    }
    if newly_pending {
        defmt::info!("{=str} page save deferred (at most one per {=u64} s; written before a reset or power-off)", what, store::MIN_INTERVAL_MS / 1000);
    }
    match write {
        Some(w) => commit(what, main, backup, &w),
        None => true,
    }
}

/// Save the config page (and its backup) with `cfg` and its checksum, as
/// C's save 0x08014690: at once, or, within `store::MIN_INTERVAL_MS` of the
/// last write, once that has run out ([`save_due`]) or before the run ends
/// ([`flush_pending`]). Deliberate difference: C writes it inside every
/// Modbus write (IMPROVEMENTS.md 34). Not written when both pages already
/// hold it. False only when a write now failed.
pub fn save_primary(cfg: &[u8; CONFIG_BYTES]) -> bool {
    offer(&PRIMARY_SAVES, "Config", store::PRIMARY_MAIN, store::PRIMARY_BACKUP, &cfgw::primary_page(cfg))
}

/// Save the calibration/identity page (and its backup), as C 0x0800A634;
/// coalesced as [`save_primary`].
pub fn save_secondary(block: &[u8; secondary::SECONDARY_BYTES]) -> bool {
    offer(&SECONDARY_SAVES, "Calibration", store::SECONDARY_MAIN, store::SECONDARY_BACKUP, &secondary::page(block))
}

/// Every 100 ms (the persist task; safe mode's loop): a pending page whose
/// interval has run out.
pub fn save_due() {
    take(false);
}

/// The pending pages that are due, or all with `flush`; written.
#[inline(never)]
fn take(flush: bool) {
    let now = now_ms();
    if let Some(w) = PRIMARY_SAVES.with(|s| s.take(now, flush)) {
        commit("Config", store::PRIMARY_MAIN, store::PRIMARY_BACKUP, &w);
    }
    if let Some(w) = SECONDARY_SAVES.with(|s| s.take(now, flush)) {
        commit("Calibration", store::SECONDARY_MAIN, store::SECONDARY_BACKUP, &w);
    }
}

/// The pending pages now, whatever the interval, on every path that ends
/// the run on purpose: `boot::deliberate_reset` (Modbus 0x1518 and 0x1519,
/// from the persist task or safe mode's loop; also after a power-off that
/// kept power), `shutdown::release_power_hold` (the power-off, the AFE
/// task's two), and the task watchdog once it stops feeding
/// (`persist_task::feed_watchdog`: the IWDG resets 2.7-5.3 s later).
///
/// Not from the crash handlers (`platform::crash`): RAM may be what
/// crashed, and a corrupt page with a good checksum would outlive the
/// reset. So a crash, a watchdog reset with the persist task itself
/// stalled, or the cells cut off lose the writes since the last save: at
/// most `store::MIN_INTERVAL_MS` (30 s) of them. Thread mode only
/// (`Shared`).
pub fn flush_pending() {
    take(true);
}

/// Start-up: the config page, or its backup (copied back to the main
/// page). None if neither has a good checksum.
pub fn load_primary() -> Option<[u8; CONFIG_BYTES]> {
    let (words, src) = store::load::<_, { flash::PRIMARY_CONFIG_WORDS }>(
        &mut Stm32Flash::new(),
        store::PRIMARY_MAIN,
        store::PRIMARY_BACKUP,
    );
    report("Config", src)?;
    let mut c = [0u8; CONFIG_BYTES];
    for (i, w) in words.iter().take(flash::PRIMARY_DATA_WORDS).enumerate() {
        c[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    Some(c)
}

/// Start-up: the calibration/identity page, or its backup.
pub fn load_secondary() -> Option<[u8; secondary::SECONDARY_BYTES]> {
    let (words, src) = store::load::<_, { flash::SECONDARY_CONFIG_WORDS }>(
        &mut Stm32Flash::new(),
        store::SECONDARY_MAIN,
        store::SECONDARY_BACKUP,
    );
    report("Calibration", src)?;
    Some(secondary::from_page(&words))
}

fn report(what: &str, src: Source) -> Option<()> {
    match src {
        Source::Main => Some(()),
        Source::Backup { restored } => {
            defmt::warn!("{=str} page bad, using its backup (main page restored: {})", what, restored);
            Some(())
        }
        Source::None => None,
    }
}

type Secondary = [u8; secondary::SECONDARY_BYTES];

/// Writer of the RAM blocks (main's statics) the Modbus handler and the
/// tasks read. Runs in the Modbus tasks, without awaiting (`shared`).
pub struct Ram {
    config: &'static Shared<BmsConfig>,
    runtime: &'static Shared<BmsRuntimeState>,
    secondary: &'static Shared<Secondary>,
}

impl Ram {
    pub fn new(
        config: &'static Shared<BmsConfig>,
        runtime: &'static Shared<BmsRuntimeState>,
        secondary: &'static Shared<Secondary>,
    ) -> Self {
        Ram { config, runtime, secondary }
    }

    /// New config bytes: RAM, flash if `save` (before applying, as C, so
    /// the page holds what was written; within the save interval later,
    /// [`save_primary`]), apply_config_changes and what C does with it.
    pub fn set_config(&self, cfg: &[u8; CONFIG_BYTES], save: bool) {
        let live = self.runtime.with(|r| (r.full_capacity_ah100, r.remaining_capacity_ah100));
        let old_cvl = self.config.with(|c| c.charge_request_voltage_10mv);
        self.config.set(cfgw::config_from_bytes(cfg));
        if save {
            save_primary(cfg);
        }
        let config = self.config.with(|config| {
            self.runtime.with(|runtime| {
                apply::apply_config_changes(config, runtime);
                // Deliberate difference (IMPROVEMENTS.md 19): a changed charge
                // voltage (cfg+0xCA) reaches the CAN CVL copy rt+0xDA at once;
                // C copies it only at start-up (and so sends the old CVL until
                // a restart). Only when it changed, so a cells-full snapshot
                // in rt+0xDA is kept.
                if config.charge_request_voltage_10mv != old_cvl {
                    runtime.charge_voltage_limit_10mv = config.charge_request_voltage_10mv;
                }
            });
            *config
        });
        // 0x080144F4: history off -> ring state cleared.
        if config.function_switches & crate::config::switches::function::HISTORY == 0 {
            crate::storage::history::CLEAR_REQ.store(true, Ordering::Release);
        }
        // 0x080144FE: the serial number prefix.
        let mut blk = self.secondary.get();
        if secondary::fix_serial_prefix(&mut blk) {
            let blk = secondary::with_checksum(&blk);
            self.secondary.set(blk);
            save_secondary(&blk);
        }
        // 0x0801239C + 0x0800A894: the capacity record takes cfg+0xB2/0xB4.
        let caps = cfgw::capacities(cfg);
        let caps = (caps.0, caps.1.min(caps.0));
        if caps != live {
            crate::soc::system::request_capacity(caps.0, caps.1);
        }
        super::GENERATION.fetch_add(1, Ordering::Release);
    }

    /// New calibration/identity page: RAM and flash.
    pub fn set_secondary(&self, block: &Secondary) {
        self.secondary.set(*block);
        save_secondary(block);
        super::GENERATION.fetch_add(1, Ordering::Release);
    }

    /// 0x150D (C 0x0800A714 with cfg+0xD9 bit5): the new current offset
    /// saved, rt+0x65 bit5 cleared, the config page saved as it is in RAM.
    pub fn zero_current(&self, block: &Secondary) {
        self.set_secondary(block);
        let rt = self.runtime.with(|r| {
            r.current_flags &= !crate::config::status_bits::current::ZERO_NOT_CALIBRATED;
            *r
        });
        save_primary(&cfgw::live_config_bytes(&self.config.get(), &rt));
    }

    /// 0x151B (C 0x08014614): the factory config (saved, applied; its
    /// capacities 200.00 / 100.00 Ah equal C's record defaults 0x0801E6B8),
    /// history ring and discharge counter cleared, SOC from the cell voltage
    /// (rt+0xDC bit3).
    pub fn factory_reset(&self, cfg: &[u8; CONFIG_BYTES]) {
        let rec = cfgw::FACTORY_RTC_RECORD;
        let mut c = *cfg;
        cfgw::set_capacities(&mut c, u16::from_le_bytes([rec[4], rec[5]]), u16::from_le_bytes([rec[6], rec[7]]));
        crate::storage::history::CLEAR_REQ.store(true, Ordering::Release);
        // The default record has 0 cycles (0x0801E6B8): the discharge
        // counter too, by the BMS task, which then has the block saved.
        crate::soc::discharge_counter::CLEAR_REQ.store(crate::soc::discharge_counter::CLEAR_COUNTER, Ordering::Release);
        self.runtime.with(|r| r.task_flags |= crate::config::status_bits::task::RELOAD_SOC);
        self.set_config(&c, true);
        defmt::info!("Parameter reset: factory defaults saved");
    }
}
