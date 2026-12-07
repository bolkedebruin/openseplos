//! The RTC chip and the EEPROM on bit-bang I2C (PE2 SDA / PE3 SCL): time,
//! history records, the saved capacities, the SOC learning's record, the
//! SOH record, and the watchdog feed (hardware only; the record formats
//! are in `storage::rtc`, `history`, `full_charge`, `soc::learn`,
//! `soc::soh`).

use core::sync::atomic::{AtomicU32, Ordering};
use embassy_futures::select::{select, Either};
use embassy_time::{Duration, Timer};
use embedded_hal_async::i2c::I2c as _;

use crate::comms::modbus::handler::SAVE_AND_RESET;
use crate::config::switches;
use crate::config::types::{BmsConfig, BmsRuntimeState};
use crate::platform::boot;
use crate::platform::i2c_bitbang::I2cBitBang;
use crate::power::shutdown::POWER_OFF;
use crate::shared::{bytes, Shared};
use crate::storage::copies::{self, copy_of, TAIL};
use crate::storage::{bank_store, full_charge, history, rtc, settings};

/// The next save's sequence number of each record kept in two copies
/// (`storage::copies`), from the start-up read; it moves on with each save
/// the chip took.
static SETTINGS_SEQ: AtomicU32 = AtomicU32::new(1);
static BALANCE_SEQ: AtomicU32 = AtomicU32::new(1);
static CCL_SEQ: AtomicU32 = AtomicU32::new(1);
static LEARN_SEQ: AtomicU32 = AtomicU32::new(1);
static SOH_SEQ: AtomicU32 = AtomicU32::new(1);
static SOH_F_SEQ: AtomicU32 = AtomicU32::new(1);

/// A record's two copies of one piece each: the addresses as pieces.
fn one_piece(a: &'static [u16; 2]) -> [&'static [u16]; 2] {
    [core::slice::from_ref(&a[0]), core::slice::from_ref(&a[1])]
}

/// The storage task, owner of the PE2/PE3 bus (the RTC chip and the EEPROM).
/// Its schedule, in 100 ms ticks:
/// - every tick: serve Modbus history reads while waiting, feed the
///   watchdog, carry out a Modbus history clear;
/// - every second: the time, the last full charge, a history record when
///   one is due ([`once_a_second`]); a time set over Modbus 0x1500 instead,
///   when there is one;
/// - every 30 s, at once after a Modbus clear (0x1516, 0x151B), and before
///   a Modbus reset or a power-off: save the capacities and the total
///   discharge to the RTC SRAM block (C rtc_write_eeprom_data), so a power
///   loss loses at most 30 s; before the reset or power-off also the SOC
///   learning's record, marked clean (`soc::learn`); then the reset or
///   power-off ([`finish`]).
#[embassy_executor::task]
pub async fn eeprom_persist_task(
    mut i2c: I2cBitBang<'static>,
    runtime: &'static Shared<BmsRuntimeState>,
    config: &'static Shared<BmsConfig>,
) {
    let mut confirmed = false;
    let mut supervisor = crate::platform::watchdog::Supervisor::new();
    let mut second = Second {
        trigger: history::Trigger::new(),
        full_charge_read: false,
        settings_read: false,
        learned_read: false,
        soc_learn_read: false,
        ccl_read: false,
    };
    loop {
        let mut reset = false;
        for tick in 0..300u32 {
            serve_history_reads(&mut i2c, embassy_time::Instant::now() + Duration::from_millis(100)).await;
            feed_watchdog(&mut supervisor);
            // A config page whose save interval has run out (IMPROVEMENTS.md 34).
            crate::config::runtime::save_due();
            if history::CLEAR_REQ.swap(false, Ordering::AcqRel) {
                // Modbus 0x1516 (C 0x080127DC): empty the history; the ring
                // state reaches the RTC block with the next save.
                history::RING.store(history::Ring::default());
            }
            // A Modbus clear (0x1516, 0x151B) was carried out: save now,
            // as C does inside the command, not at the 30 s save.
            if history::SAVE_REQ.swap(false, Ordering::AcqRel) {
                break;
            }
            // A start is good after HEALTHY_AFTER_MS of this loop running,
            // with every supervised task checking in
            // (`watchdog::Supervisor::start_is_good`).
            if !confirmed && supervisor.start_is_good(boot::HEALTHY_AFTER_MS) {
                confirmed = true;
                boot::mark_good();
                boot::confirm_to_bootloader();
            }
            if SAVE_AND_RESET.load(Ordering::Acquire) || POWER_OFF.load(Ordering::Acquire) {
                reset = true;
                break;
            }
            if rtc::SET_PENDING.swap(false, Ordering::AcqRel) {
                let t = rtc::SET_TIME.load();
                if rtc::write_time(&mut i2c, &t).await.is_err() {
                    defmt::warn!("RTC write failed");
                }
            } else if tick % 10 == 9 {
                second.run(&mut i2c, runtime, config).await;
            }
        }
        let saved = save_capacities(&mut i2c, runtime).await;
        if reset {
            save_soc_learn(&mut i2c, true).await;
            finish(saved).await;
        }
    }
}

/// Wait until `deadline`, answering the Modbus history reads (FC04 0x1600)
/// meanwhile: the records are in the EEPROM on this task's bus.
async fn serve_history_reads(i2c: &mut I2cBitBang<'static>, deadline: embassy_time::Instant) {
    loop {
        match select(Timer::at(deadline), history::READ_REQ.wait()).await {
            Either::First(()) => return,
            Either::Second(addr) => {
                let mut rec = [0u8; history::RECORD_BYTES];
                let ok = i2c.write_read(history::EEPROM_ADDR, &addr.to_be_bytes(), &mut rec).await.is_ok();
                history::READ_DONE.signal(if ok { Some(rec) } else { None });
            }
        }
    }
}

/// The watchdog, fed from here every 100 ms while all supervised tasks keep
/// checking in (`platform::watchdog`).
fn feed_watchdog(supervisor: &mut crate::platform::watchdog::Supervisor) {
    let (feed, missing) = supervisor.tick(100, crate::platform::watchdog::take_seen);
    if missing != 0 {
        for name in crate::platform::watchdog::names(missing) {
            defmt::error!("watchdog: task {} stopped checking in", name);
        }
    }
    crate::platform::watchdog::FEEDING.store(feed, Ordering::Relaxed);
    if feed {
        boot::feed_watchdog();
    } else {
        // The IWDG resets within 2.7-5.3 s: a pending config page first
        // (IMPROVEMENTS.md 34; once, then nothing is pending).
        crate::config::runtime::flush_pending();
    }
}

/// The once-a-second work and what it keeps.
struct Second {
    trigger: history::Trigger,
    full_charge_read: bool,
    settings_read: bool,
    learned_read: bool,
    soc_learn_read: bool,
    ccl_read: bool,
}

impl Second {
    /// The time; then, with a valid time, the last full charge and the
    /// history record, in C's order (main loop 0x08019F28).
    async fn run(&mut self, i2c: &mut I2cBitBang<'static>, runtime: &Shared<BmsRuntimeState>, config: &Shared<BmsConfig>) {
        self.settings(i2c).await;
        self.learned(i2c).await;
        self.ccl(i2c).await;
        let time_ok = match rtc::read_time(i2c).await {
            Ok(Some(t)) => {
                // Not over a Modbus set still to be written (`rtc::chip_read`).
                rtc::chip_read(&t);
                true
            }
            _ => false,
        };
        if time_ok {
            self.full_charge(i2c).await;
        }
        self.soc_learn(i2c, time_ok).await;
        save_soh(i2c).await;
        if config.with(|c| c.function_switches) & switches::function::HISTORY != 0 {
            self.history_record(i2c, runtime, config).await;
        }
    }

    /// The OpenSeplos settings (`storage::settings`, not in C): read once at
    /// start-up (an unreadable or invalid record keeps the defaults; with
    /// one valid copy only, the other is written from it); then written
    /// only on a Modbus change.
    async fn settings(&mut self, i2c: &mut I2cBitBang<'static>) {
        let addrs = one_piece(&settings::COPY_ADDRS);
        let mut c = [[0u8; settings::COPY_LEN]; 2];
        // The copy in `c` to write.
        let mut save = None;
        if !self.settings_read {
            self.settings_read = true;
            let s = if read_copies(i2c, addrs, c.as_flattened_mut(), 1).await {
                let (rec, l) = settings::pick(&c);
                SETTINGS_SEQ.store(l.next_seq, Ordering::Relaxed);
                if let (true, Some(k)) = (l.copy_needed, l.copy) {
                    defmt::info!("Settings: one valid copy, writing the other");
                    save = Some(k);
                }
                // The saved UART4 baud (already read by `bank_at_boot`
                // unless that read failed), so a later save keeps it.
                settings::uart4_baud_loaded(&rec);
                settings::Settings::decode(&rec)
            } else {
                None
            };
            settings::loaded(s);
            defmt::info!(
                "Settings: full-charge request after {} days (0 = never){=str}",
                settings::get().full_charge_request_days,
                if s.is_some() { "" } else { ", default" }
            );
        }
        if settings::SAVE_REQ.swap(false, Ordering::AcqRel) {
            c[0][..settings::RECORD_LEN].copy_from_slice(&settings::get().encode());
            save = Some(0);
        }
        if let Some(k) = save {
            copies::seal(&mut c[k], SETTINGS_SEQ.load(Ordering::Relaxed));
            if !save_copy(i2c, addrs, &SETTINGS_SEQ, &c[k]).await {
                defmt::warn!("settings: EEPROM write failed");
            } else {
                defmt::info!("Settings saved");
            }
        }
        // The bank protocol's address and block (bank mode only).
        if bank_store::SAVE_REQ.swap(false, Ordering::AcqRel) {
            if let Some((addr, rec)) = bank_store::take_save() {
                let ok = eeprom_write(i2c, addr, &rec).await;
                if !ok {
                    defmt::warn!("bank: EEPROM write failed");
                }
                bank_store::saved(ok);
            }
        }
    }

    /// Balancing learned per pack (`outputs::balance_learn`, not in C): two
    /// copies of five pieces each (`bl::COPY_ADDRS`), read once at start-up
    /// (three tries per piece; a failed read leaves the learner off, so no
    /// save can overwrite a good record; with one valid copy only, the other
    /// is written from it), written when the learner asks.
    async fn learned(&mut self, i2c: &mut I2cBitBang<'static>) {
        use crate::outputs::balance_learn as bl;
        let addrs = [&bl::COPY_ADDRS[0][..], &bl::COPY_ADDRS[1][..]];
        let mut c = [[0u8; bl::COPY_LEN]; 2];
        // The copy in `c` to write.
        let mut save = None;
        if !self.learned_read {
            self.learned_read = true;
            if read_copies(i2c, addrs, c.as_flattened_mut(), 3).await {
                let (l, at) = bl::pick(&c);
                defmt::info!(
                    "Balance learning: {=str}",
                    if l.is_some() { "record restored" } else { "no record, starting empty" }
                );
                BALANCE_SEQ.store(at.next_seq, Ordering::Relaxed);
                if let (true, Some(k)) = (at.copy_needed, at.copy) {
                    defmt::info!("Balance learning: one valid copy, writing the other");
                    save = Some(k);
                }
                bl::set_restore(l);
            } else {
                defmt::warn!("Balance learning: EEPROM read failed, off until the next start");
            }
        }
        if bl::SAVE_REQ.swap(false, Ordering::AcqRel) {
            c[0][..bl::RECORD_LEN].copy_from_slice(&bl::REPORT.get().encode());
            save = Some(0);
        }
        if let Some(k) = save {
            copies::seal(&mut c[k], BALANCE_SEQ.load(Ordering::Relaxed));
            if !save_copy(i2c, addrs, &BALANCE_SEQ, &c[k]).await {
                defmt::warn!("Balance learning: EEPROM write failed");
            }
        }
    }

    /// The charge limit's record (`charge::ccl::Record`, not in C: the IR
    /// and cold modes, the resistance baselines; two copies): read once at
    /// start-up (three tries; without a valid record the defaults; a failed
    /// read leaves `LOADED` clear, so nothing overwrites the record this
    /// run; with one valid copy only, a save writes the other), written on
    /// a mode write or a new baseline.
    async fn ccl(&mut self, i2c: &mut I2cBitBang<'static>) {
        use crate::charge::ccl;
        let addrs = one_piece(&ccl::COPY_ADDRS);
        if !self.ccl_read {
            self.ccl_read = true;
            let mut c = [[0u8; ccl::RECORD_LEN]; 2];
            if read_copies(i2c, addrs, c.as_flattened_mut(), 3).await {
                let (r, at) = ccl::Record::pick(&c);
                CCL_SEQ.store(at.next_seq, Ordering::Relaxed);
                r.unwrap_or(ccl::Record::DEFAULT).apply();
                ccl::LOADED.store(true, Ordering::Release);
                if at.copy_needed && r.is_some() {
                    ccl::SAVE_REQ.store(true, Ordering::Release);
                }
                defmt::info!("Charge limit: IR mode {}, cold limit {=str}{=str}", ccl::IR_MODE.load(Ordering::Relaxed),
                    if ccl::COLD_MODE.load(Ordering::Relaxed) == 0 { "on" } else { "off" }, if r.is_some() { "" } else { " (defaults)" });
            } else {
                defmt::warn!("Charge limit: EEPROM read failed, defaults, nothing saved until the next start");
            }
        }
        if let Some(rec) = ccl::take_save(CCL_SEQ.load(Ordering::Relaxed)) {
            let ok = save_copy(i2c, addrs, &CCL_SEQ, &rec).await;
            if !ok {
                defmt::warn!("Charge limit: EEPROM write failed, again at the next pass");
            }
            ccl::saved(ok);
        }
    }

    /// The SOC learning's record (`soc::learn`, not in C): read once at
    /// start-up (three tries; a failed read gives the SOC task nothing, so
    /// nothing is saved this run), with the time if there is one (how much
    /// of it holds, `learn::restore_kind`); written when the SOC task asks
    /// (the newer valid of two copies; an older build's record is a valid
    /// copy 0, and its next save writes the other copy: no copy is forced at
    /// start-up, as copying a consumed clean record could bring its counts
    /// back after a later crash).
    async fn soc_learn(&mut self, i2c: &mut I2cBitBang<'static>, time_ok: bool) {
        use crate::soc::learn;
        if !self.soc_learn_read {
            self.soc_learn_read = true;
            let mut c = [[0u8; learn::RECORD_LEN]; 2];
            if read_copies(i2c, one_piece(&learn::COPY_ADDRS), c.as_flattened_mut(), 3).await {
                let (rec, at) = learn::pick(&c);
                LEARN_SEQ.store(at.next_seq, Ordering::Relaxed);
                let now = if time_ok { full_charge::epoch_secs(&rtc::TIME.load()) } else { None };
                learn::set_restore(rec, learn::restore_kind(rec.as_ref(), now));
            } else {
                defmt::warn!("SOC learning: EEPROM read failed, nothing saved until the next start");
            }
        }
        if learn::SAVE_REQ.swap(false, Ordering::AcqRel) {
            save_soc_learn(i2c, false).await;
        }
    }

    /// The last full charge (`storage::full_charge`, not in C): read once at
    /// start-up (without one, this start is saved), written when DVCC ends one.
    async fn full_charge(&mut self, i2c: &mut I2cBitBang<'static>) {
        if !self.full_charge_read {
            self.full_charge_read = true;
            let mut rec = [0u8; full_charge::RECORD_LEN];
            let addr = full_charge::EEPROM_ADDR_OFFSET.to_be_bytes();
            // A failed read saves nothing: the record may be there.
            let (secs, start) = match i2c.write_read(history::EEPROM_ADDR, &addr, &mut rec).await {
                Ok(()) => full_charge::restore(&rec, &rtc::TIME.load()),
                Err(_) => (0, false),
            };
            if start {
                defmt::info!("Last full charge: none saved, counting from now");
                full_charge::SAVE_REQ.store(true, Ordering::Release);
            } else {
                defmt::info!("Last full charge: {} h ago", secs / 3600);
            }
            full_charge::set_restore(secs);
        }
        if full_charge::SAVE_REQ.swap(false, Ordering::AcqRel) {
            if let Some(now) = full_charge::epoch_secs(&rtc::TIME.load()) {
                if !eeprom_write(i2c, full_charge::EEPROM_ADDR_OFFSET, &full_charge::encode(now)).await {
                    defmt::warn!("full charge: EEPROM write failed");
                } else {
                    defmt::info!("Full-charge time saved");
                }
            }
        }
    }

    /// A history record when one is due (C 0x0800EA98 -> 0x08015468): the
    /// trigger and the record in one synchronous step, the EEPROM write and
    /// the ring state in the RTC block (C 0x080156B6) after it.
    async fn history_record(&mut self, i2c: &mut I2cBitBang<'static>, runtime: &Shared<BmsRuntimeState>, config: &Shared<BmsConfig>) {
        let trigger = &mut self.trigger;
        let (due, rec) = runtime.with(|rt| {
            config.with(|cfg| {
                let due = trigger.tick(bytes(rt), &rtc::TIME.load(), &history::SCHEDULE);
                if due == history::Due::EndTimed {
                    // C 0x0800EAE2: the timed window is over.
                    rt.request_flags &= !crate::config::status_bits::request::TIMED_RECORDING;
                }
                let rec = (due == history::Due::Record)
                    .then(|| history::build_record(bytes(rt), bytes(cfg), &rtc::TIME.load()));
                (due, rec)
            })
        });
        let (history::Due::Record, Some(rec)) = (due, rec) else {
            return;
        };
        let mut ring = history::RING.load();
        let addr = history::Ring::slot_addr(ring.head as u32);
        if eeprom_write(i2c, addr, &rec).await {
            ring.advance();
            history::RING.store(ring);
            let (full, rem, total_discharge) =
                runtime.with(|rt| (rt.full_capacity_ah100, rt.remaining_capacity_ah100, rt.total_discharge_10ah));
            if full != 0 && rtc::SRAM_OK.load(Ordering::Acquire) {
                let block = history::rtc_block(ring, full, rem, total_discharge);
                if !matches!(rtc::write_sram(i2c, &block).await, Ok(true)) {
                    defmt::warn!("RTC SRAM write (history) failed");
                }
            }
        } else {
            defmt::warn!("history: EEPROM write failed");
        }
        // EEPROM write cycle (24Cxx: up to 5 ms).
        Timer::after(Duration::from_millis(10)).await;
    }
}

/// What `bank_at_boot` found.
pub enum BankBoot {
    /// Bank mode off: the single pack's CAN task.
    Off,
    /// Bank mode on, with the newest bank record if one is valid, on this
    /// link.
    On(Option<bank_store::Record>, settings::BankLink),
    /// The settings record could not be read: with the CAN link
    /// (`bank-can`) the CAN task listens for a bank before it decides
    /// (`bank_can::bank_probe_task`); with RS485 the pack runs as a single
    /// pack (the probe only ever heard CAN banks).
    Unreadable,
}

/// At start-up, before the CAN task starts (`main`): the bank mode and the
/// UART4 baud from the settings record (`storage::settings`; an unreadable
/// record leaves 19200; the newer valid of its two copies,
/// `settings::pick`), and in bank mode the newest bank
/// record (`storage::bank_store`). Up to 5 reads each, as the RTC SRAM.
/// With bank mode off the settings are applied by this task's own read, as
/// before.
pub async fn bank_at_boot(i2c: &mut I2cBitBang<'static>) -> BankBoot {
    let mut c = [[0u8; settings::COPY_LEN]; 2];
    if !read_copies(i2c, one_piece(&settings::COPY_ADDRS), c.as_flattened_mut(), 5).await {
        #[cfg(feature = "bank-can")]
        defmt::error!("Settings: EEPROM read failed at start-up; listening for a bank on CAN2");
        #[cfg(not(feature = "bank-can"))]
        defmt::error!("Settings: EEPROM read failed at start-up; single pack (bank mode not known)");
        return BankBoot::Unreadable;
    }
    let (rec, _) = settings::pick(&c);
    // The UART4 baud, before `main` opens UART4.
    settings::uart4_baud_loaded(&rec);
    settings::bank_loaded(&rec);
    let Some(link) = settings::bank_link_of(&rec) else {
        if let Some(l) = settings::foreign_link(&rec) {
            defmt::warn!("Settings: bank mode on {} (0xA006), a link this build does not carry: single pack", l);
        }
        return BankBoot::Off;
    };
    // Bank mode: the settings in force now, for the block a new bank starts
    // with (`bank_link::fresh_block`).
    settings::loaded(settings::Settings::decode(&rec));
    let mut slots = [None, None];
    for (k, addr) in bank_store::SLOT_ADDRS.iter().enumerate() {
        let mut b = [0u8; bank_store::RECORD_LEN];
        if read_pieces(i2c, core::slice::from_ref(addr), &mut b, 5).await {
            slots[k] = bank_store::Record::decode(&b);
        }
    }
    let (newest, next) = bank_store::newest(slots);
    bank_store::loaded(newest, next);
    BankBoot::On(newest, link)
}

/// The RTC SRAM block (C 0x200033B4): the history count and head at +0/+2
/// (not the SOC: C recomputes it from remaining/full at boot), the
/// capacities, the total discharge; unlocked, written and read back
/// (`rtc::write_sram`, C 0x08013C3C). False when there is nothing to save
/// yet (no full capacity) or the block was not read at start-up
/// (`rtc::SRAM_OK`: a failed read must not become an overwrite).
async fn save_capacities(i2c: &mut I2cBitBang<'static>, runtime: &Shared<BmsRuntimeState>) -> bool {
    let (soc, full, remaining, total_discharge) = runtime.with(|rt| {
        (rt.soc_permille as u16, rt.full_capacity_ah100, rt.remaining_capacity_ah100, rt.total_discharge_10ah)
    });
    if full == 0 || !rtc::SRAM_OK.load(Ordering::Acquire) {
        return false;
    }
    let block = history::rtc_block(history::RING.load(), full, remaining, total_discharge);
    match rtc::write_sram(i2c, &block).await {
        Ok(true) => {
            defmt::debug!("RTC SRAM saved: SOC={}‰ cap={}/{} (Ah×100) total_dis={}", soc, remaining, full, total_discharge);
        }
        Ok(false) => defmt::warn!("RTC SRAM save: reads back different"),
        Err(_) => defmt::warn!("RTC SRAM save: bus error"),
    }
    true
}

/// The SOC learning's record as the SOC task last published it
/// (`soc::learn::REPORT`), with the RTC time, `clean` before a deliberate
/// reset or power-off. Only once the SOC task took this start's record
/// (`learn::RESTORED`): before that the report holds defaults, and a failed
/// read never gets that far.
async fn save_soc_learn(i2c: &mut I2cBitBang<'static>, clean: bool) {
    use crate::soc::learn;
    if learn::RESTORED.load(Ordering::Acquire) == 0 {
        return;
    }
    let mut rec = learn::REPORT.get();
    rec.epoch = full_charge::epoch_secs(&rtc::TIME.load()).unwrap_or(0);
    rec.flags = if clean { rec.flags | learn::flag::CLEAN } else { rec.flags & !learn::flag::CLEAN };
    let b = rec.encode(LEARN_SEQ.load(Ordering::Relaxed));
    if !save_copy(i2c, one_piece(&learn::COPY_ADDRS), &LEARN_SEQ, &b).await {
        defmt::warn!("SOC learning: EEPROM write failed");
    }
}

/// The SOH records (`soc::soh`, not in C) at start-up, before the tasks
/// (`main`): the v1 record and the features record, both copies each,
/// three tries; the newer valid ones (None: none) for the SOC task. None
/// when a read failed: then nothing is saved this run, so a good record is
/// not overwritten.
pub async fn soh_at_boot(i2c: &mut I2cBitBang<'static>) -> Option<crate::soc::soh::Restored> {
    use crate::soc::soh;
    let mut c = [[0u8; soh::RECORD_LEN]; 2];
    let mut fc = [[0u8; soh::F_LEN]; 2];
    let f_addrs = [&soh::F_COPY_ADDRS[0][..], &soh::F_COPY_ADDRS[1][..]];
    if !read_copies(i2c, one_piece(&soh::COPY_ADDRS), c.as_flattened_mut(), 3).await
        || !read_copies(i2c, f_addrs, fc.as_flattened_mut(), 3).await
    {
        defmt::warn!("SOH: EEPROM read failed, nothing saved until the next start");
        return None;
    }
    let (rec, at) = soh::pick(&c);
    SOH_SEQ.store(at.next_seq, Ordering::Relaxed);
    let (f, fat) = soh::pick_features(&fc);
    SOH_F_SEQ.store(fat.next_seq, Ordering::Relaxed);
    soh::set_restore(rec, f);
    Some((rec, f))
}

/// The SOH records as the SOC task last published them, when it asks
/// (`soc::soh::SAVE_REQ`: a qualified estimate, a move of the measured SOH;
/// `SAVE_F_REQ`: a step result, a `Q_low`, a baseline, the calendar once a
/// day).
async fn save_soh(i2c: &mut I2cBitBang<'static>) {
    use crate::soc::soh;
    if soh::SAVE_REQ.swap(false, Ordering::AcqRel) {
        let b = soh::REPORT.get().state.encode(SOH_SEQ.load(Ordering::Relaxed));
        if !save_copy(i2c, one_piece(&soh::COPY_ADDRS), &SOH_SEQ, &b).await {
            defmt::warn!("SOH: EEPROM write failed, again at the next pass");
            soh::SAVE_REQ.store(true, Ordering::Release);
        }
    }
    if soh::SAVE_F_REQ.swap(false, Ordering::AcqRel) {
        let b = soh::REPORT.with(|r| r.state.f.encode(r.state.rated_ah100, SOH_F_SEQ.load(Ordering::Relaxed)));
        let addrs = [&soh::F_COPY_ADDRS[0][..], &soh::F_COPY_ADDRS[1][..]];
        if !save_copy(i2c, addrs, &SOH_F_SEQ, &b).await {
            defmt::warn!("SOH features: EEPROM write failed, again at the next pass");
            soh::SAVE_F_REQ.store(true, Ordering::Release);
        }
    }
}

/// `buf` from the EEPROM, in pieces of [`TAIL`] bytes (the last one
/// shorter) at `addrs`, up to `tries` reads a piece, 20 ms apart. False
/// when a piece could not be read.
fn read_pieces<'a>(
    i2c: &'a mut I2cBitBang<'static>,
    addrs: &'a [u16],
    buf: &'a mut [u8],
    tries: u8,
) -> crate::shared::NoInline<impl core::future::Future<Output = bool> + 'a> {
    crate::shared::NoInline(async move {
        for (piece, addr) in buf.chunks_mut(TAIL).zip(addrs) {
            let mut n = 0;
            while i2c.write_read(history::EEPROM_ADDR, &addr.to_be_bytes(), piece).await.is_err() {
                n += 1;
                if n >= tries {
                    return false;
                }
                Timer::after(Duration::from_millis(20)).await;
            }
        }
        true
    })
}

/// Both copies of a record kept twice (`storage::copies`) into `c` (copy 0,
/// then copy 1), copy k from its pieces at `addrs[k]`. False when a read
/// failed.
fn read_copies<'a>(
    i2c: &'a mut I2cBitBang<'static>,
    addrs: [&'a [u16]; 2],
    c: &'a mut [u8],
    tries: u8,
) -> crate::shared::NoInline<impl core::future::Future<Output = bool> + 'a> {
    crate::shared::NoInline(async move {
        let (c0, c1) = c.split_at_mut(c.len() / 2);
        read_pieces(i2c, addrs[0], c0, tries).await && read_pieces(i2c, addrs[1], c1, tries).await
    })
}

/// A save of a record kept twice (`storage::copies`): `data`, sealed with
/// `seq`'s sequence number, to the copy that number picks, in pieces of
/// [`TAIL`] bytes at that copy's `addrs` (the trailer last). The sequence
/// number moves on only when the chip took every piece: after a failed
/// save the next one goes to the same copy, never over the one in use.
fn save_copy<'a>(
    i2c: &'a mut I2cBitBang<'static>,
    addrs: [&'a [u16]; 2],
    seq: &'static AtomicU32,
    data: &'a [u8],
) -> crate::shared::NoInline<impl core::future::Future<Output = bool> + 'a> {
    crate::shared::NoInline(async move {
        let n = seq.load(Ordering::Relaxed);
        let mut ok = true;
        for (piece, addr) in data.chunks(TAIL).zip(addrs[copy_of(n)]) {
            ok &= eeprom_write(i2c, *addr, piece).await;
        }
        if ok {
            seq.store(n.wrapping_add(1), Ordering::Relaxed);
        }
        ok
    })
}

/// One record into the EEPROM at `addr` (big-endian address, then the
/// bytes), then its write cycle (24Cxx: up to 5 ms; 10 ms here). A record
/// must not cross a 128-byte page: the chip would wrap it inside the page.
/// True when the chip acknowledged it.
/// One copy of its state machine for its callers
/// ([`NoInline`](crate::shared::NoInline)).
fn eeprom_write<'a>(
    i2c: &'a mut I2cBitBang<'static>,
    addr: u16,
    data: &'a [u8],
) -> crate::shared::NoInline<impl core::future::Future<Output = bool> + 'a> {
    crate::shared::NoInline(async move {
        const PAGE: usize = 128;
        debug_assert!(addr as usize % PAGE + data.len() <= PAGE, "EEPROM write across a page");
        let mut frame = [0u8; 2 + PAGE];
        let n = data.len().min(PAGE);
        frame[..2].copy_from_slice(&addr.to_be_bytes());
        frame[2..2 + n].copy_from_slice(&data[..n]);
        let ok = i2c.write(history::EEPROM_ADDR, &frame[..2 + n]).await.is_ok();
        Timer::after(Duration::from_millis(10)).await;
        ok
    })
}

/// After the save: the power-off (C 0x08014238: EEPROM saved, power hold
/// released, reset; the reset only matters if the board keeps power, e.g.
/// on a charger) or the Modbus reset. With a save, logged and 50 ms for the
/// log; without one, at once.
async fn finish(saved: bool) -> ! {
    let power_off = POWER_OFF.load(Ordering::Acquire);
    if saved {
        if power_off {
            defmt::info!("Power off: EEPROM saved, releasing the power hold");
        } else {
            defmt::info!("Modbus System Reset: EEPROM saved, resetting");
        }
        Timer::after(Duration::from_millis(50)).await;
    }
    if power_off {
        power_off_now();
    }
    deliberate_reset();
}

/// C 0x08014238 after the EEPROM save: outputs off (0x08009D40), interrupts
/// masked, the power hold PE9 low, a wait; then the reset (by the caller).
fn power_off_now() {
    crate::power::shutdown::outputs_off();
    cortex_m::interrupt::disable();
    crate::power::shutdown::release_power_hold();
    cortex_m::asm::delay(crate::cycles_us(100_000));
}

/// A deliberate reset (`boot::deliberate_reset`); out of a normal run the
/// Rust bootloader's count restarts too.
fn deliberate_reset() -> ! {
    boot::deliberate_reset(true)
}
