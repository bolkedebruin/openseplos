//! Hand-over to the Seplos bootloader, and a way back to it when this
//! firmware keeps failing.
//!
//! The Seplos bootloader (flash 0x08000000-0x08007FFF, not in our dumps)
//! starts the application while the flash page [`MARKER_PAGE`] is
//! programmed, and waits for a firmware download (UpdateBMS "Online
//! Upgrade": RFL/WFE/WFD/WFG) once it is erased. The C firmware erases it
//! on Modbus 0x1519 = 0x55AA (0x08012858 -> page erase 0x0800C3F4), saves
//! the EEPROM and resets. We do the same, so BMS-Studio can always replace
//! this firmware (with the original one, too).
//!
//! Seen on the development pack (2026-11-24, V1.42d -> V1.5D): the bootloader
//! answers within a second of the 0x1519 echo, uses 2048-byte packets and
//! starts the application about 0.5 s after WFG, without a listening
//! window after that reset.
//!
//! Safe mode, not in C: a reset counter in RAM that survives resets but not
//! a power cycle. A start counts as failed until the firmware has run
//! [`HEALTHY_AFTER_MS`]; after [`MAX_FAILED_BOOTS`] failed starts in a row
//! the next start runs in **safe mode** (`main.rs`): FET outputs off, power
//! hold on, only Modbus on RS485-1 (the log `debug_log`, 0x1518 reset,
//! 0x1519 update) and the watchdog fed from a plain loop. The config pages
//! are not loaded, so config and calibration writes answer exception 04
//! (`comms::modbus::handler::refuse_in_safe_mode`): they would save the
//! zeroed RAM config to flash. With the
//! independent watchdog (fed only while the protection tasks keep checking
//! in, `crate::platform::watchdog`) a hang or a stalled task is a failed start too.
//!
//! Until 2026-11-25 this erased the marker instead, so the bootloader stayed
//! in download mode. But that bootloader switches the BMS off after 60 s
//! idle (PE9 low, 0x08000390) and then hangs without a reset: unreachable
//! until power is removed, and after that every start went back into
//! download mode. With the boot window installed on the pack
//! (`tools/seplos_bl`) a crash loop can be caught remotely anyway; safe mode
//! keeps the pack switched off and reachable instead of switching the FETs
//! into the inverter on every restart. 0x1518 in safe mode starts normally
//! again; a power cycle clears the count.

/// Bootloader "application valid" marker (C erases this page on 0x1519).
pub const MARKER_PAGE: u32 = bootimage::layout::MARKER;
/// Failed starts in a row before falling back to the bootloader.
pub const MAX_FAILED_BOOTS: u32 = 3;
/// A start counts as good after this much uptime.
pub const HEALTHY_AFTER_MS: u32 = 60_000;

const RECORD_MAGIC: u32 = 0xB007_C0DE;

/// Kept in RAM that the startup code does not clear.
#[repr(C)]
pub struct BootRecord {
    pub magic: u32,
    pub failed: u32,
}

#[derive(Debug, PartialEq, Eq)]
pub enum BootDecision {
    /// Run the firmware.
    Run,
    /// Too many failed starts: run in safe mode.
    SafeMode,
}

impl BootRecord {
    /// Called once per start. `power_on`: the reset was a power-on reset
    /// (RCC_CSR PORRSTF), which clears the count (someone power-cycled it).
    pub fn on_boot(&mut self, power_on: bool) -> BootDecision {
        if power_on || self.magic != RECORD_MAGIC || self.failed > MAX_FAILED_BOOTS {
            self.magic = RECORD_MAGIC;
            self.failed = 0;
        }
        if self.failed >= MAX_FAILED_BOOTS {
            // Stays at the limit: every further start is safe mode, until a
            // power cycle or a deliberate reset (`mark_good`).
            return BootDecision::SafeMode;
        }
        self.failed += 1;
        BootDecision::Run
    }

    /// The firmware runs fine, or resets on purpose: this start was good.
    pub fn mark_good(&mut self) {
        self.magic = RECORD_MAGIC;
        self.failed = 0;
    }
}

/// The Rust bootloader's hand-over (BKP DR40, `bootimage::bkp`), read at
/// start before anything else: 0 when the Seplos bootloader started this
/// run directly (no tag).
pub static HANDOVER: core::sync::atomic::AtomicU16 = core::sync::atomic::AtomicU16::new(0);
/// Unconfirmed starts in a row as the Rust bootloader counts them (DR42).
pub static BOOT_COUNT: core::sync::atomic::AtomicU16 = core::sync::atomic::AtomicU16::new(0);

/// Set when this start was confirmed good to the Rust bootloader
/// (`confirm_to_bootloader`): the update task then confirms the slot that
/// started this run on its trial (`bl_update::confirm`).
pub static START_CONFIRMED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Set at start when this run is safe mode (`main.rs`).
pub static SAFE_MODE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Set by Modbus 0x1519: erase [`MARKER_PAGE`] before the save-and-reset.
pub static ERASE_MARKER: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

#[cfg(feature = "hal")]
mod hal {
    use super::*;
    use core::mem::MaybeUninit;

    #[link_section = ".uninit.BOOT_RECORD"]
    static mut RECORD: MaybeUninit<BootRecord> = MaybeUninit::uninit();

    use embassy_stm32::pac::{self, IWDG, RCC};

    /// The boot record, for one step. Only `check_at_boot` (before the
    /// executor) and `mark_good` (one task) use it.
    fn with_record<R>(f: impl FnOnce(&mut BootRecord) -> R) -> R {
        // SAFETY: plain integers, any bit pattern is valid; the two users
        // run one after the other, and the reference ends with `f`.
        f(unsafe { (*core::ptr::addr_of_mut!(RECORD)).assume_init_mut() })
    }

    /// The marker erase's bound on each BSY wait (before and after the
    /// start): far above a page erase (16-21 ms on the clone, 40 ms at
    /// most on an STM32F105). Two tries, each at most twice this, stay
    /// well inside the 4 s watchdog. (Before `platform::flash`, unbounded.)
    pub const MARKER_ERASE_US: u32 = 500_000;

    /// Erase the bootloader marker (as C 0x0800C3F4): the next reset stays
    /// in the bootloader. Interrupts are off from the unlock to the lock.
    /// The result is the read-back's ([`erase_marker_checked`]).
    pub fn erase_marker() {
        cortex_m::interrupt::free(|_| {
            let _flash = crate::platform::flash::Unlocked::new();
            crate::platform::flash::erase_page(MARKER_PAGE, MARKER_ERASE_US);
        });
    }

    /// This start was a power-on reset (RCC_CSR PORRSTF, read at boot):
    /// the bank's chain position goes before the persisted address
    /// (`bank::claim`). Assumes the Seplos bootloader leaves the flags, as
    /// the boot record's count does.
    pub fn power_on_reset() -> bool {
        pac::rcc::regs::Csr(crate::platform::debug_log::RESET_CSR.load(core::sync::atomic::Ordering::Relaxed)).porrstf()
    }

    /// Why the MCU last reset (RCC_CSR flags read at boot), for the log.
    pub fn reset_cause() -> &'static str {
        let csr = pac::rcc::regs::Csr(crate::platform::debug_log::RESET_CSR.load(core::sync::atomic::Ordering::Relaxed));
        if csr.iwdgrstf() {
            "independent watchdog"
        } else if csr.wwdgrstf() {
            "window watchdog"
        } else if csr.sftrstf() {
            "software (SYSRESETREQ)"
        } else if csr.porrstf() {
            "power-on"
        } else if csr.lpwrrstf() {
            "low power"
        } else if csr.pinrstf() {
            "NRST pin"
        } else {
            "unknown"
        }
    }

    /// Very first thing in `main`: undo what the Seplos bootloader leaves.
    ///
    /// Its `main` (dumped from the real board 2026-11-25, 0x080017A0) sets
    /// up its download mode on every boot -- CMSIS SystemInit and
    /// SetSysClock (PLL2 -> PREDIV1 -> PLL x6 = 48 MHz, 0x0800132C),
    /// SysTick with its interrupt, UART4 -- and only then checks the marker
    /// and jumps (0x08000CC4): after `cpsid i`, so PRIMASK = 1, with SysTick
    /// still running and the PLL still the system clock. embassy assumes the
    /// reset state. It never unmasks interrupts (no interrupt would ever be
    /// taken: timers never fire), and its F1 clock setup switches to HSI but
    /// does not stop a running PLL, whose source and multiplier the chip then
    /// ignores: every baud rate would be computed for 72 MHz on a 48 MHz
    /// clock (RS485 at ~12800 instead of 19200). C copes with its own
    /// SystemInit (0x08014A7C) and an explicit `cpsie i` (V1.5D 0x08009C70).
    /// The emulator starts Rust from a real reset, so it never showed.
    pub fn reset_core_state() {
        const SYST_CSR: *mut u32 = 0xE000_E010 as *mut u32;
        const SCB_ICSR: *mut u32 = 0xE000_ED04 as *mut u32;
        const NVIC_ICER: *mut u32 = 0xE000_E180 as *mut u32;
        const NVIC_ICPR: *mut u32 = 0xE000_E280 as *mut u32;
        use pac::rcc::{regs, vals::Sw};
        cortex_m::interrupt::disable();
        // SAFETY: core registers (no pac for them), before the executor and
        // before anything else uses them; interrupts are masked.
        unsafe {
            // SysTick off and not pending (ICSR PENDSTCLR, PENDSVCLR).
            SYST_CSR.write_volatile(0);
            SCB_ICSR.write_volatile((1 << 25) | (1 << 27));
            // Every NVIC interrupt disabled and not pending (68 IRQs).
            for k in 0..3 {
                NVIC_ICER.add(k).write_volatile(!0);
                NVIC_ICPR.add(k).write_volatile(!0);
            }
        }
        // RCC back to its reset state, as CMSIS SystemInit for the
        // connectivity line (C 0x08014A7C), waiting for the switch to HSI.
        RCC.cr().modify(|w| w.set_hsion(true));
        while !RCC.cr().read().hsirdy() {}
        RCC.cfgr().modify(|w| w.set_sw(Sw::HSI));
        while RCC.cfgr().read().sws() != Sw::HSI {}
        RCC.cfgr().write_value(regs::Cfgr(0));
        RCC.cr().modify(|w| {
            w.set_hseon(false);
            w.set_csson(false);
            w.set_pllon(false);
            w.set_pll2on(false);
            w.set_pll3on(false);
        });
        RCC.cr().modify(|w| w.set_hsebyp(false));
        RCC.cfgr2().write_value(regs::Cfgr2(0));
        RCC.cir().write_value(regs::Cir(0x00FF_0000)); // clear the ready flags, no interrupts
        // SAFETY: nothing is enabled now, so unmasking is safe; embassy
        // enables the interrupts it uses.
        unsafe { cortex_m::interrupt::enable() };
    }

    /// The backup registers' clocks (BKP needs PWR and BKP on APB1; a
    /// write also PWR_CR.DBP).
    fn bkp_access(write: bool) {
        RCC.apb1enr().modify(|w| {
            w.set_pwren(true);
            w.set_bkpen(true);
        });
        if write {
            pac::PWR.cr().modify(|w| w.set_dbp(true));
        }
    }

    fn bkp_read(n: u32) -> u16 {
        // SAFETY: a backup data register (16 bits used), clocks on.
        unsafe { (bootimage::bkp::dr(n) as *const u32).read_volatile() as u16 }
    }

    /// This application confirms a good start to the Rust bootloader
    /// (`bootimage::app::FLAG_CONFIRMS_BOOT`: `tools/mkimage.py` sets the
    /// trailer flag when the ELF has this symbol). Without the
    /// confirmation (DR42 back to 0xBC00 within 60 s) the bootloader counts
    /// the start as failed and stays in download mode after 3 in a row.
    #[no_mangle]
    #[used]
    pub static OSBL_CONFIRMS_BOOT: u8 = 1;

    /// A build with a test or diagnostic feature (Cargo.toml: bit 0
    /// `crash-test`, 1 `wd-stall-test`, 3 `no-power-off`; bit 2 was
    /// `stage0-install` before it became the installer image, below):
    /// `tools/mkimage.py` refuses to make an update image of an ELF with
    /// this symbol unless `--allow-test-build`. Read at start
    /// (`check_at_boot`) so the linker keeps it.
    #[cfg(any(feature = "crash-test", feature = "wd-stall-test", feature = "no-power-off"))]
    #[no_mangle]
    #[used]
    pub static OSBL_TEST_FEATURES: u8 = cfg!(feature = "crash-test") as u8
        | (cfg!(feature = "wd-stall-test") as u8) << 1
        | (cfg!(feature = "no-power-off") as u8) << 3;

    /// The installer image (feature `stage0-install`): a whole OpenSeplos
    /// firmware with the one-time stage-0 install. `tools/mkimage.py` makes
    /// an update image of it only with `--installer` (and names it so);
    /// `tools/install_openseplos.py` flashes it once and replaces it with
    /// the normal image right after the install. "OSIN".
    #[cfg(feature = "stage0-install")]
    #[no_mangle]
    #[used]
    pub static OSBL_INSTALLER: u32 = u32::from_le_bytes(*b"OSIN");

    /// A good start (60 s up, or a deliberate reset from a normal run), or
    /// a deliberate 0x1518 in safe mode (a person retries): DR42 =
    /// `bkp::BOOT_COUNT_GOOD`, the bootloader's failed-start count back to
    /// 0 (bootloader/DESIGN.md). Never just for entering or running safe
    /// mode: that run is the failure the count is for. (DR34-DR38, the
    /// bootloader's app cache, are not touched.)
    pub fn confirm_to_bootloader() {
        START_CONFIRMED.store(true, core::sync::atomic::Ordering::Release);
        // SAFETY: a byte of this image; read so the symbol stays linked.
        if unsafe { core::ptr::addr_of!(OSBL_CONFIRMS_BOOT).read_volatile() } == 0 {
            return;
        }
        bkp_access(true);
        // SAFETY: a backup data register, clocks on and writes allowed.
        unsafe { (bootimage::bkp::dr(bootimage::bkp::DR_BOOT_COUNT) as *mut u32).write_volatile(bootimage::bkp::BOOT_COUNT_GOOD as u32) };
        pac::PWR.cr().modify(|w| w.set_dbp(false));
    }

    /// First thing in `main` after `reset_core_state`: count this start.
    /// Returns true for safe mode (too many failed starts in a row).
    pub fn check_at_boot() -> bool {
        #[cfg(any(feature = "crash-test", feature = "wd-stall-test", feature = "no-power-off"))]
        // SAFETY: a byte of this image; read so the marker stays linked.
        let _ = unsafe { core::ptr::addr_of!(OSBL_TEST_FEATURES).read_volatile() };
        #[cfg(feature = "stage0-install")]
        // SAFETY: a word of this image; read so the marker stays linked.
        let _ = unsafe { core::ptr::addr_of!(OSBL_INSTALLER).read_volatile() };
        // The Rust bootloader's hand-over and its failed-start count, before
        // `embassy_stm32::init` (`main::clock_config` keeps it from resetting
        // the backup domain).
        bkp_access(false);
        let (dr40, dr42) = (bkp_read(bootimage::bkp::DR_HANDOFF), bkp_read(bootimage::bkp::DR_BOOT_COUNT));
        HANDOVER.store(if dr40 & bootimage::bkp::HANDOFF_TAG_MASK == bootimage::bkp::HANDOFF_TAG { dr40 } else { 0 }, core::sync::atomic::Ordering::Relaxed);
        BOOT_COUNT.store(bootimage::bkp::boot_count(dr42), core::sync::atomic::Ordering::Relaxed);
        let csr = RCC.csr().read();
        #[cfg(feature = "flash-probe")]
        crate::platform::flash_probe::hal::note_start(csr.0);
        crate::platform::debug_log::RESET_CSR.store(csr.0, core::sync::atomic::Ordering::Relaxed);
        let mut clear = csr;
        clear.set_rmvf(true); // clear the flags for the next start
        RCC.csr().write_value(clear);
        with_record(|r| r.on_boot(csr.porrstf())) == BootDecision::SafeMode
    }

    /// Erase the marker and check that it reads erased (two tries).
    pub fn erase_marker_checked() -> bool {
        for _ in 0..2 {
            erase_marker();
            // SAFETY: a word of the on-chip flash.
            let w = unsafe { (MARKER_PAGE as *const u32).read_volatile() };
            if w == 0xFFFF_FFFF {
                return true;
            }
        }
        false
    }

    /// Before a deliberate reset: wait until UART4 (RS485-1) has sent the
    /// last reply byte (USART SR.TC), at most ~50 ms. The DMA write returns
    /// when the last byte is in the transmitter, not on the wire; UpdateBMS
    /// and fake_updater wait for the 0x1519 / 0x1518 echo.
    pub fn wait_uart4_sent() {
        for _ in 0..crate::cycles_us(50_000) / 8 {
            if pac::UART4.sr().read().tc() {
                break;
            }
        }
        cortex_m::asm::delay(crate::cycles_us(2_000));
    }

    /// The firmware runs fine (or resets on purpose).
    pub fn mark_good() {
        with_record(|r| r.mark_good());
    }

    /// Start the independent watchdog: LSI ~40 kHz / 64, reload 2500 =
    /// about 4 s. It cannot be stopped; a reset stops it (C does not use it,
    /// so the option bytes leave it software-started).
    pub fn start_watchdog() {
        use pac::iwdg::vals::{Key, Pr};
        IWDG.kr().write(|w| w.set_key(Key::ENABLE)); // allow PR/RLR writes
        IWDG.pr().write(|w| w.set_pr(Pr::DIVIDE_BY64));
        IWDG.rlr().write(|w| w.set_rl(2500));
        IWDG.kr().write(|w| w.set_key(Key::RESET)); // reload
        IWDG.kr().write(|w| w.set_key(Key::START));
    }

    /// Feed the watchdog.
    pub fn feed_watchdog() {
        IWDG.kr().write(|w| w.set_key(pac::iwdg::vals::Key::RESET));
    }

    /// A deliberate reset (Modbus 0x1518/0x1519, power-off; from the
    /// persist task, or safe mode's loop): the start counts as good, the
    /// Rust bootloader's count restarts when `confirm`, the reply leaves
    /// UART4, and for 0x1519 the bootloader marker is erased, as C, so the
    /// bootloader waits for a firmware download.
    pub fn deliberate_reset(confirm: bool) -> ! {
        mark_good();
        if confirm {
            confirm_to_bootloader();
        }
        wait_uart4_sent();
        // A config or calibration page still waiting for its save interval
        // (IMPROVEMENTS.md 34), before the marker erase: the bootloader's
        // download (0x1519) then finds no save to race.
        crate::config::runtime::flush_pending();
        if ERASE_MARKER.load(core::sync::atomic::Ordering::Acquire) {
            defmt::info!("Modbus 0x1519: erasing bootloader marker, resetting into the bootloader");
            if !erase_marker_checked() {
                defmt::error!("marker erase did not read back erased");
            }
        }
        cortex_m::peripheral::SCB::sys_reset();
    }
}

#[cfg(feature = "hal")]
pub use hal::*;

#[cfg(test)]
mod tests {
    use super::*;

    fn fresh() -> BootRecord {
        BootRecord { magic: 0x1234_5678, failed: 99 } // random RAM after power-up
    }

    #[test]
    fn safe_mode_after_three_failed_starts() {
        let mut r = fresh();
        assert_eq!(r.on_boot(true), BootDecision::Run); // power on
        assert_eq!(r.on_boot(false), BootDecision::Run); // crash -> reset
        assert_eq!(r.on_boot(false), BootDecision::Run);
        assert_eq!(r.on_boot(false), BootDecision::SafeMode);
        // Stays in safe mode over resets (a watchdog reset in safe mode).
        assert_eq!(r.on_boot(false), BootDecision::SafeMode);
        // 0x1518 in safe mode: mark_good, the next start runs normally.
        r.mark_good();
        assert_eq!(r.on_boot(false), BootDecision::Run);
        // A power cycle also clears it.
        r.on_boot(false);
        r.on_boot(false);
        assert_eq!(r.on_boot(false), BootDecision::SafeMode);
        assert_eq!(r.on_boot(true), BootDecision::Run);
    }

    #[test]
    fn good_runs_and_power_cycles_clear_the_count() {
        let mut r = fresh();
        r.on_boot(true);
        r.on_boot(false);
        r.mark_good(); // ran 60 s, or a Modbus "System Reset"
        assert_eq!(r.on_boot(false), BootDecision::Run);
        assert_eq!(r.on_boot(false), BootDecision::Run);
        assert_eq!(r.on_boot(true), BootDecision::Run); // power cycle
        assert_eq!(r.on_boot(false), BootDecision::Run);
        assert_eq!(r.on_boot(false), BootDecision::Run);
        assert_eq!(r.on_boot(false), BootDecision::SafeMode);
    }

    #[test]
    fn garbage_record_is_reset() {
        let mut r = BootRecord { magic: RECORD_MAGIC, failed: 0xFFFF_FFFF };
        assert_eq!(r.on_boot(false), BootDecision::Run);
        assert_eq!(r.failed, 1);
    }
}
