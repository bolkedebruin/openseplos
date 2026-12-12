#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_stm32::gpio::{Flex, Input, Level, Output, Pull, Speed};
use embassy_stm32::rcc::{ADCPrescaler, Hse, HseMode, Pll, Pll2Mul, Pll2Or3, PllMul, PllPreDiv, PllSource, Sysclk};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::Uart;
use embassy_stm32::{bind_interrupts, can, Config};
use embassy_time::{Duration, Timer};
use static_cell::{ConstStaticCell, StaticCell};
// Logger and panic handler: openseplos::platform::debug_log, openseplos::platform::crash.

use openseplos::config::types::{BmsConfig, BmsRuntimeState, InverterFeedback};
use openseplos::platform::i2c_bitbang::I2cBitBang;
use openseplos::comms::can::task::can_task;
use openseplos::comms::modbus::handler::SharedState;
use openseplos::shared::{bytes_mut, zeroed, Shared};
use openseplos::config::switches;
use openseplos::config::status_bits::task;
use openseplos::comms::modbus::modbus_task;
use openseplos::comms::modbus::DISPLAY_BUS_ADDR;
use openseplos::soc::system::soc_task;
use openseplos::bms_task::bms_processing_task;
use openseplos::measure::adc_task::adc_temp_task;
use openseplos::measure::afe_task::afe_read_task;
use openseplos::measure::fuel_gauge_task::fuel_gauge_task;
use openseplos::storage::persist_task::eeprom_persist_task;
use openseplos::comms::ble_task::ble_task;
use openseplos::one_ms_task::one_ms_task;

// BMS runtime state — populated by sensor tasks.
static BMS_RUNTIME: Shared<BmsRuntimeState> = Shared::new(zeroed());
// BMS config — loaded from flash at startup.
static BMS_CONFIG: Shared<BmsConfig> = Shared::new(zeroed());
static INVERTER_FB: ConstStaticCell<InverterFeedback> = ConstStaticCell::new(InverterFeedback::new());
// Secondary config block (flash 0x0803F000) — product identity for Modbus 0x1700.
static BMS_SECONDARY: Shared<[u8; openseplos::config::secondary::SECONDARY_BYTES]> =
    Shared::new(openseplos::config::secondary::SECONDARY_DEFAULTS);
// The shared state (`openseplos::shared`). The Modbus tasks read it through
// snapshots (`SharedState`, a copy per request). Its write actions touch only
// runtime 0x6A (request_flags bits, incl. bit4 history timed mode via
// 0x1504), 0x90 (shutdown_command_state) and
// 0xDD/0xDE single bits; the parameter writes (`config::runtime`) also
// replace BMS_CONFIG / BMS_SECONDARY and, through apply_config_changes,
// write runtime 0x65 bit5, 0x6A bit4, 0x7D, 0x81, 0x8E, 0xDC bit3 and
// 0xDA (CAN CVL copy, only when cfg+0xCA changed; the BMS task's cells-full
// latch writes it too, `charge::cells_full`: a cfg+0xCA write during the
// latch replaces its snapshot), all
// synchronously (no await) between other tasks' ticks. The BLE task runs
// the same write actions (`comms::ble_task`), as does the bank task through
// `set_config`. The BMS task also read-modify-writes 0xDD (aerosol
// bus level, consumes bit7) and 0xDE (shutdown flags) within one tick with no
// await in between; all tasks run on one executor, so Modbus bits set between
// ticks are seen and kept. SOC task writes are non-overlapping fields.
static MODBUS_STATE: SharedState =
    SharedState { runtime: &BMS_RUNTIME, config: &BMS_CONFIG, secondary: &BMS_SECONDARY };

bind_interrupts!(struct Irqs {
    // CAN2 (PB5/PB6, remapped) — inverter protocol, C CAN2 base 0x40006800.
    CAN2_TX => can::TxInterruptHandler<embassy_stm32::peripherals::CAN2>;
    CAN2_RX0 => can::Rx0InterruptHandler<embassy_stm32::peripherals::CAN2>;
    CAN2_RX1 => can::Rx1InterruptHandler<embassy_stm32::peripherals::CAN2>;
    CAN2_SCE => can::SceInterruptHandler<embassy_stm32::peripherals::CAN2>;
    // CAN1 handlers still required: CAN1 owns the shared filter bank on
    // STM32F105/F107 connectivity-line MCUs, so its peripheral must be
    // instantiated (even if we never TX on it) for CAN2 RX to work.
    CAN1_TX => can::TxInterruptHandler<embassy_stm32::peripherals::CAN1>;
    CAN1_RX0 => can::Rx0InterruptHandler<embassy_stm32::peripherals::CAN1>;
    CAN1_RX1 => can::Rx1InterruptHandler<embassy_stm32::peripherals::CAN1>;
    CAN1_SCE => can::SceInterruptHandler<embassy_stm32::peripherals::CAN1>;
    // PA9 short-circuit comparator (C EXTI9_5 handler 0x0800B8DC).
    EXTI9_5 => openseplos::outputs::mosfet_drive::ShortCircuitIrq;
    USART2 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::USART2>;
    DMA1_CHANNEL6 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH6>;
    DMA1_CHANNEL7 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH7>;
    // UART4 — Modbus on RS485 #1 (PC port), DMA2 CH3 (RX) / CH5 (TX).
    UART4 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::UART4>;
    DMA2_CHANNEL3 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH3>;
    DMA2_CHANNEL5 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH5>;
    ADC1_2 => embassy_stm32::adc::InterruptHandler<embassy_stm32::peripherals::ADC1>;
    DMA1_CHANNEL1 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH1>;
    // TIM2: the parallel-link chain's 1 ms sample, bank mode only
    // (`bank::chain_task`; enabled there).
    TIM2 => openseplos::bank::chain_task::ChainIrq;
    // USART3 (PD8/PD9, full remap) — BLE module, `ble_task`.
    USART3 => embassy_stm32::usart::BufferedInterruptHandler<embassy_stm32::peripherals::USART3>;
});

/// The clock tree as C sets it (`rcc_system_clock_init`, V1.43l
/// 0x0801408C, the same in V1.5D and in the Seplos bootloader 0x0800132C),
/// read back on the real board (RCC_CFGR 0x0011040A, CFGR2 0x00010814):
/// HSE 8 MHz / 2 x 10 = PLL2 40 MHz; PREDIV1 = PLL2 / 5 = 8 MHz; PLL x6 =
/// SYSCLK 48 MHz ([`openseplos::SYSCLK_HZ`]); AHB /1, APB1 /2 = 24 MHz, APB2
/// /1 = 48 MHz. Deliberate difference: ADC clock 48 / 4 = 12 MHz; C leaves
/// ADCPRE at /2 (24 MHz, beyond the STM32's 14 MHz, which embassy enforces).
fn clock_config() -> Config {
    let mut config = Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz::mhz(8),
        mode: HseMode::Oscillator,
    });
    config.rcc.prediv2 = PllPreDiv::DIV2;
    config.rcc.pll2 = Some(Pll2Or3 { mul: Pll2Mul::MUL10 });
    config.rcc.pll = Some(Pll {
        src: PllSource::PLL2,
        prediv: PllPreDiv::DIV5,
        mul: PllMul::MUL6,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = embassy_stm32::rcc::AHBPrescaler::DIV1;
    config.rcc.apb1_pre = embassy_stm32::rcc::APBPrescaler::DIV2;
    config.rcc.apb2_pre = embassy_stm32::rcc::APBPrescaler::DIV1;
    config.rcc.adc_pre = ADCPrescaler::DIV4;
    // No LSI/LSE RTC clock: the backup domain stays as it is. embassy's
    // default (the RTC on LSI) differs from BDCR after every power-on, and
    // embassy then resets the backup domain (BDRST, embassy-stm32 0.6
    // rcc/bd.rs), clearing every BKP register: the Rust bootloader's
    // hand-over (DR40) and failed-start count (DR42) of that start were
    // lost (bl-core, emulator). Nothing here uses the internal RTC (the
    // time is the external RTC chip on PE2/PE3, embassy's time driver is
    // TIM4); the IWDG starts the LSI by itself (`boot::start_watchdog`).
    config.rcc.ls = embassy_stm32::rcc::LsConfig::off();
    config
}

/// Safe mode (src/platform/boot.rs): after too many failed starts in a row. FET and
/// heater/limiter outputs low (the Seplos bootloader already drove them low
/// at this start), power hold on, LEDs off, and only Modbus on RS485-1 at
/// the pack address (rt+0x70, 0: no bank runs) and 19200 baud: the log (FC04 0x8000/0x9000), 0x1518 (normal start
/// next time), 0x1519 (update). The watchdog is fed from this loop.
async fn safe_mode_run(spawner: Spawner, p: embassy_stm32::Peripherals) -> ! {
    use core::sync::atomic::Ordering;
    defmt::error!("SAFE MODE: {} failed starts in a row; outputs off, Modbus on RS485-1 only", openseplos::platform::boot::MAX_FAILED_BOOTS);
    let pins = (
        Output::new(p.PA10, Level::Low, Speed::Low),
        Output::new(p.PA11, Level::Low, Speed::Low),
        Output::new(p.PD0, Level::Low, Speed::Low),
        Output::new(p.PB11, Level::Low, Speed::Low),
        Output::new(p.PE12, Level::Low, Speed::Low),
        Output::new(p.PE13, Level::Low, Speed::Low),
        Output::new(p.PE9, Level::High, Speed::Low),
    );
    core::mem::forget(pins);
    // Always 19200, whatever the UART4 baud setting says (the settings
    // record is not even read): a wrong setting cannot lock the PC out of a
    // pack in trouble (`storage::settings`, "UART4 baud").
    let mut uart_config = embassy_stm32::usart::Config::default();
    uart_config.baudrate = 19200;
    let uart4 = Uart::new(p.UART4, p.PC11, p.PC10, p.DMA2_CH5, p.DMA2_CH3, Irqs, uart_config).or_die();
    spawner.spawn(modbus_task(uart4, &MODBUS_STATE, "UART4", None).or_die());
    loop {
        Timer::after(Duration::from_millis(100)).await;
        openseplos::platform::boot::feed_watchdog();
        // Config writes work here too: a page whose save interval has run
        // out (IMPROVEMENTS.md 34; the reset below writes a pending one).
        openseplos::config::runtime::save_due();
        if openseplos::comms::modbus::handler::SAVE_AND_RESET.load(Ordering::Acquire) {
            // 0x1518: a person chose to retry, so the Rust bootloader's
            // failed-start count restarts too (DR42, bl-core: its hold comes
            // after this safe mode, `bkp::MAX_FAILED_STARTS` 6). Entering or
            // running safe mode never confirms; 0x1519 needs nothing (an
            // erased marker is download mode whatever the count).
            let confirm = !openseplos::platform::boot::ERASE_MARKER.load(Ordering::Acquire);
            Timer::after(Duration::from_millis(20)).await;
            openseplos::platform::boot::deliberate_reset(confirm);
        }
    }
}

/// Before anything else can hang: the core back to its reset state (the
/// Seplos bootloader jumps here with interrupts masked, SysTick running and
/// its 48 MHz PLL as the system clock, `boot::reset_core_state`), the log
/// ring (kept over resets, read over Modbus, `debug_log`), this start
/// counted and the independent watchdog started, so a hang resets and
/// counts too. True after too many failed starts in a row: safe mode
/// (`boot`).
fn start_core() -> bool {
    openseplos::platform::boot::reset_core_state();
    openseplos::platform::debug_log::init();
    let safe_mode = openseplos::platform::boot::check_at_boot();
    openseplos::platform::boot::SAFE_MODE.store(safe_mode, core::sync::atomic::Ordering::Relaxed);
    openseplos::platform::boot::start_watchdog();
    // The MCU's identity for the bootloader update's image check.
    openseplos::platform::bl_update::hal::read_ids();
    safe_mode
}

/// The start in the log: firmware, start count, build, reset cause, and
/// the last crash if there was one (`platform::crash`).
fn log_start() {
    defmt::info!(
        "{=str} {=str} ({=str}): start {}, build {=[u8]:a}, reset cause: {}",
        openseplos::FW_NAME,
        openseplos::FW_VERSION_STR,
        openseplos::board::NAME,
        openseplos::platform::debug_log::with_ring(|r| r.boots()),
        openseplos::platform::debug_log::build_id(),
        openseplos::platform::boot::reset_cause()
    );
    // The MCU's 96-bit unique ID (0x1FFFF7E8), the identity a pack-to-pack
    // protocol would use (TODO.md, multi-pack test plan step 0: is it
    // unique on this clone MCU?).
    let uid = embassy_stm32::pac::UID;
    defmt::info!("MCU unique ID: {=u32:08x}-{=u32:08x}-{=u32:08x}", uid.uid(0).read(), uid.uid(1).read(), uid.uid(2).read());
    check_time_driver();
    openseplos::platform::crash::report_previous();
    #[cfg(feature = "flash-probe")]
    openseplos::platform::flash_probe::hal::log_start();
    let handover = openseplos::platform::boot::HANDOVER.load(core::sync::atomic::Ordering::Relaxed);
    if handover != 0 {
        defmt::info!(
            "started by the Rust bootloader in slot {} (window {}, after a download {}), unconfirmed starts {} (this one included)",
            handover & bootimage::bkp::HANDOFF_SLOT_MASK, (handover & bootimage::bkp::HANDOFF_WINDOW != 0) as u8, (handover & bootimage::bkp::HANDOFF_AFTER_DOWNLOAD != 0) as u8,
            openseplos::platform::boot::BOOT_COUNT.load(core::sync::atomic::Ordering::Relaxed)
        );
    }
}


/// The time driver's half-period count (embassy-stm32's gp16 driver on
/// TIM4, 1 MHz). `now()` is the count (CC1 at 0x8000 and the overflow)
/// and CNT, and reads right through the moment a boundary has passed but
/// its interrupt has not yet counted it only while the count's parity
/// matches CNT's top bit. `init` sets CR1.URS around its UG so that the
/// UG sets no UIF; the board's clone MCU sets UIF anyway, so the count
/// starts one half-period ahead: parity wrong. The clock then reads
/// 65 536 ticks ahead (one extra count with the parity flipped looks like
/// two), and in the microseconds after every boundary, before the
/// interrupt, 65 536 ticks back: on the development pack (2026-12-02/03) a panic
/// in `Instant::duration_since` after 693 s, then 9 backward steps in 7 h,
/// each at CNT 0x0003 or 0x8003 (`one_ms_task::ClockWatch`).
///
/// So the start tests the parity at a boundary ([`boundary_step`]) and,
/// when it is wrong, has the timer count one more half-period: CC1G, a
/// compare event that leaves CNT alone, which the driver's own interrupt
/// counts. The reading does not move (the offset stays), the window
/// glitch goes. A genuine STM32 tests right and is left alone.
fn check_time_driver() {
    let tim = embassy_stm32::pac::TIM4;
    let cnt = tim.cnt().read().cnt() as u64;
    let offset = embassy_time::Instant::now().as_ticks().wrapping_sub(cnt);
    match boundary_step() {
        Some(step) if step < 0 => {
            tim.egr().write(|w| w.set_ccg(0, true));
            match boundary_step() {
                Some(again) if again >= 0 => defmt::info!(
                    "time driver: now - TIM4 CNT = {} ticks, half-period count off by one (the clone MCU's UG sets UIF; boundary step {}): corrected with CC1G, boundary step now {}",
                    offset, step, again
                ),
                again => defmt::warn!(
                    "time driver: now - TIM4 CNT = {} ticks, boundary step {}; CC1G did not correct it (now {}): backward steps stay",
                    offset, step, again
                ),
            }
        }
        Some(step) => defmt::info!("time driver: now - TIM4 CNT = {} ticks, boundary step {}: half-period count right", offset, step),
        None => defmt::warn!("time driver: now - TIM4 CNT = {} ticks, the boundary check found no boundary", offset),
    }
}

/// `now()` just after a TIM4 half-period boundary, read with interrupts
/// masked so the driver has not counted it yet, minus `now()` just before
/// it: a few hundred ticks with the count's parity right, about -65 000
/// with it wrong. Waits (interrupts on) until CNT is within 256 ticks of a
/// boundary, then masks interrupts for at most those 256 ticks. None when
/// no clean boundary was caught in three tries (each at most a half-period,
/// 32.8 ms).
fn boundary_step() -> Option<i64> {
    let tim = embassy_stm32::pac::TIM4;
    let now = || embassy_time::Instant::now().as_ticks();
    for _ in 0..3 {
        let mut spins = 0u32;
        while tim.cnt().read().cnt() & 0x7FFF < 0x7F00 {
            spins += 1;
            if spins > 2_000_000 {
                return None;
            }
        }
        let r = cortex_m::interrupt::free(|_| {
            if tim.cnt().read().cnt() & 0x7FFF < 0x7F00 {
                return None; // the boundary passed before the mask
            }
            let before = now();
            let mut n = 0u32;
            while tim.cnt().read().cnt() & 0x7FFF >= 0x7F00 {
                n += 1;
                if n > 200_000 {
                    return None;
                }
            }
            Some(now() as i64 - before as i64)
        });
        if r.is_some() {
            return r;
        }
    }
    None
}

/// The config and calibration pages into RAM, and what C derives from
/// them at start-up.
fn load_config() {
    // C system_init (0x08009CF4) boots in idle; update_charge_state moves on
    // from there. Modbus coil 0x1244 (idle) is what BMS-Studio shows.
    BMS_RUNTIME.with(|rt| rt.pack_state = openseplos::config::status_bits::state::IDLE);
    defmt::info!("BMS Firmware initialized - {} MHz SYSCLK", openseplos::SYSCLK_HZ / 1_000_000);

    // Load config from flash (0x0803E000: 0xE0 bytes + checksum word), as
    // C V1.5D 0x08014D24: if the checksum (0x0801DFD8) fails, the factory
    // defaults (0x080204EC = `C_FACTORY_PRIMARY`) and runtime+0xDC bit3.
    // Rust first tries the backup copy at 0x0803E800 (`config::store`,
    // written before every save) and copies it back. Deliberate
    // difference: with both bad, C also writes the defaults to flash
    // (0x08014E10); Rust leaves the pages as they are until a Modbus write.
    BMS_CONFIG.with(|cfg| {
        BMS_RUNTIME.with(|rt| {
            let cfg_bytes = bytes_mut(cfg);
            if let Some(flash_cfg) = openseplos::config::runtime::load_primary() {
                cfg_bytes[..flash_cfg.len()].copy_from_slice(&flash_cfg);
            } else {
                defmt::error!("Config page (and backup) checksum bad: the factory defaults (not written to flash)");
                let d = &openseplos::config::defaults::FACTORY_PRIMARY;
                cfg_bytes[..d.len()].copy_from_slice(d);
                rt.task_flags |= task::RELOAD_SOC;
            }
            let (cells, ov_mv) = (cfg.cells_in_series, cfg.cell_ov_protection_mv);
            defmt::info!("Config from flash: {}S, cell OV {} mV", cells, ov_mv);
            // C system_init (0x08009D06): rt+0xDA = cfg+0xCA, the CAN CVL source.
            rt.charge_voltage_limit_10mv = cfg.charge_request_voltage_10mv;
            // C system_init 0x08009CC4 -> apply_config_changes 0x0801448C.
            openseplos::config::apply::apply_config_changes(cfg, rt);
        })
    });

    // Secondary config (calibration and the identity block for Modbus
    // 0x1700), same boot logic as the C firmware's 0x0800A5D0: flash copy
    // if its checksum verifies (or its backup at 0x0803F800, copied back),
    // else built-in defaults (C writes them to flash, Rust does not).
    {
        use openseplos::config::secondary;
        let (mut blk, from_flash) = match openseplos::config::runtime::load_secondary() {
            Some(b) => (b, true),
            None => (secondary::with_checksum(&secondary::SECONDARY_DEFAULTS), false),
        };
        defmt::info!("Secondary config: {}", if from_flash { "flash" } else { "defaults" });
        // The version in the serial's first two characters (Modbus 0x1700),
        // where C V1.5D writes its "15" at every start (0x08014C7E, from its
        // defaults 0x08020458 + 0x50) and saves the page when they differ
        // (0x0800A830). Rust writes FW_VERSION, and saves it as C (not when
        // the page was bad: the defaults are not written, see above). C
        // rewrites its own after a downgrade.
        if secondary::fix_serial_prefix(&mut blk) {
            blk = secondary::with_checksum(&blk);
            if from_flash {
                openseplos::config::runtime::save_secondary(&blk);
            }
        }
        BMS_SECONDARY.set(blk);
    }
}

/// The RTC chip's check (C rtc_init_and_validate 0x08012BD4), then the
/// saved record from its SRAM (C rtc_read_eeprom_data): the capacities, the
/// total discharge, the history ring; the SOC and cycles computed from
/// them as C does at start-up; then the SOH record (`soc::soh`).
async fn restore_from_rtc(i2c: &mut I2cBitBang<'static>) {
    if !openseplos::storage::rtc::init(i2c).await {
        defmt::warn!("RTC not responding");
    }
    // The RTC SRAM block (history count/head, capacities, cycles): up to 5
    // reads, checked as C 0x08009064; C's defaults written when the chip
    // answers but the block is invalid. Writes later only after this
    // (`rtc::SRAM_OK`): a failed read must not become an overwrite.
    let mut ee_read = None;
    for _ in 0..5 {
        match openseplos::storage::rtc::read_sram(i2c).await {
            Ok(b) => {
                ee_read = Some(b);
                break;
            }
            Err(_) => Timer::after(Duration::from_millis(20)).await,
        }
    }
    let ee_buf = match ee_read {
        Some(b) if openseplos::storage::rtc::sram_valid(&b) => Some(b),
        Some(b) => {
            defmt::warn!("RTC SRAM invalid ({=[u8]:02X}): writing C's defaults", b);
            match openseplos::storage::rtc::write_sram(i2c, &openseplos::storage::rtc::SRAM_DEFAULT).await {
                Ok(true) => Some(openseplos::storage::rtc::SRAM_DEFAULT),
                _ => {
                    defmt::error!("RTC SRAM: defaults did not stick; no SRAM writes this run");
                    None
                }
            }
        }
        None => {
            defmt::error!("RTC SRAM: no answer in 5 reads; no SRAM writes this run");
            None
        }
    };
    if let Some(ee_buf) = ee_buf {
        openseplos::storage::rtc::SRAM_OK.store(true, core::sync::atomic::Ordering::Release);
        let hist_count = u16::from_le_bytes([ee_buf[0], ee_buf[1]]);
        // Capacities in Ah x 100 (the record's old names said Wh).
        let full = u16::from_le_bytes([ee_buf[4], ee_buf[5]]);
        let remaining = u16::from_le_bytes([ee_buf[6], ee_buf[7]]);
        let total_discharge = u16::from_le_bytes([ee_buf[8], ee_buf[9]]);
        defmt::info!("RTC SRAM: history {} records, cap {}/{} (Ah×100), total discharge {}", hist_count, remaining, full, total_discharge);
        let (comm, rated) = BMS_CONFIG.with(|c| (c.function_switches, c.rated_capacity_ah100));
        BMS_RUNTIME.with(|rt| {
            // SOC = remaining/full, as C (0x0800A894); the stored SOC field is not used.
            // (Bytes 0-1 are the history count, not a SOC: the
            // fallback used to show it as SOC for a moment.)
            let soc = openseplos::soc::system::soc_from_record(full, remaining);
            rt.soc_permille = soc.unwrap_or(0);
            // A SOC from the record counts as an estimate (the SOC alarm
            // and protection use it); without one they wait for the SOC
            // task's first step.
            openseplos::soc::system::ESTIMATED.store(soc.is_some(), core::sync::atomic::Ordering::Release);
            rt.remaining_capacity_ah100 = remaining;
            rt.full_capacity_ah100 = full;
            rt.total_discharge_10ah = total_discharge;
            // History ring state (+0/+2). C clears it when the
            // history is disabled (apply_config_changes 0x080144E8).
            if comm & switches::function::HISTORY != 0 {
                openseplos::storage::history::RING.store(openseplos::storage::history::ring_from_block(&ee_buf));
            }
            // C 0x0800A894 -> 0x0800D448, not as C: the cycles are
            // equivalent full cycles (`soc::soh::equivalent_cycles`); the
            // SOH from the SOH record (below), else the cycle model.
            let cycles = openseplos::soc::soh::equivalent_cycles(total_discharge, rated);
            rt.cycles = cycles;
            rt.soh_permille = openseplos::soc::soh::cycle_model(cycles);
        });
    }
    // The SOH record (`soc::soh`), before any task sends the SOH: the
    // measured one from the start, not the cycle model's for a second.
    if let Some((rec, f)) = openseplos::storage::persist_task::soh_at_boot(i2c).await {
        let rated = BMS_CONFIG.with(|c| c.rated_capacity_ah100);
        use openseplos::soc::soh::{Restore, Soh, Source};
        let (mut s, kind) = Soh::restored(rec.as_ref(), rated);
        let fkind = s.with_features(f.as_ref());
        if let (soh, Source::Measured | Source::Step) = s.reported(0) {
            BMS_RUNTIME.with(|rt| rt.soh_permille = soh);
        }
        let name = |k: Restore| match k {
            Restore::NoRecord => "none",
            Restore::Restored => "restored",
            Restore::OtherRating => "for another rated capacity, not used",
        };
        defmt::info!(
            "SOH record: {=str}, {} qualified capacity estimates, measured SOH {}‰ (0: not yet); features {=str}, {} step results",
            name(kind),
            s.qualified,
            s.measured,
            name(fkind),
            s.f.top_n
        );
    }
}

/// The single pack's CAN task (bank mode off), on CAN2.
fn spawn_single_pack_can(spawner: Spawner, can: can::Can<'static>, dvl_pack_10mv: u16) {
    spawner.spawn(can_task(
        can,
        &BMS_RUNTIME,
        INVERTER_FB.take(),
        &BMS_CONFIG,
        &BMS_SECONDARY,
        dvl_pack_10mv,
    ).or_die());
    defmt::info!("Inverter CAN task spawned on CAN2 (PB5 RX / PB6 TX, remapped)");
}

/// `unwrap` without the error's `Debug`: `Result::unwrap` formats the error
/// (`SpawnError`, usart `ConfigError`), which pulls core::fmt into the image
/// (~2 KB). The panic location (this call's line) is in the crash record.
trait OrDie<T> {
    fn or_die(self) -> T;
}

impl<T, E> OrDie<T> for Result<T, E> {
    #[track_caller]
    #[inline(always)]
    fn or_die(self) -> T {
        match self {
            Ok(v) => v,
            Err(_) => panic!("start-up step failed"),
        }
    }
}

/// What `#[embassy_executor::main]` expands to, but without its
/// `__embassy_main(spawner).unwrap()`: that `unwrap` formats `SpawnError`
/// and so keeps core::fmt in the image. Same order: the executor, then the
/// main task, whose first step is `start_core` (`boot::reset_core_state`).
#[cortex_m_rt::entry]
fn main() -> ! {
    let mut executor = embassy_executor::Executor::new();
    // SAFETY: `run` never returns, so `executor` lives for the rest of the
    // program (as in the macro's expansion).
    let executor: &'static mut embassy_executor::Executor = unsafe { &mut *(&mut executor as *mut _) };
    executor.run(|spawner| spawner.spawn(main_task(spawner).or_die()))
}

#[embassy_executor::task]
async fn main_task(spawner: Spawner) {
    let safe_mode = start_core();
    let p = embassy_stm32::init(clock_config());
    log_start();
    if safe_mode {
        safe_mode_run(spawner, p).await;
    }

    // MOSFET gate outputs, push-pull, low (C gpio init 0x0800F6E6), driven
    // every 100 ms by `mosfet_drive::apply` (C 0x0801058C) through BSRR/BRR:
    // PA10 discharge FET, PA11 charge FET, PD0 precharge FET, PB11 high
    // while a precharge runs, PE12 heater, PE13 current limiter. Driven low
    // before `load_config`, not after it as in C's order: restoring a config
    // page from its backup erases and programs flash (40-80 ms), and the
    // pins would keep whatever the bootloader left meanwhile. They do not
    // depend on the config.
    let _discharge_fet = Output::new(p.PA10, Level::Low, Speed::Low);
    let _charge_fet = Output::new(p.PA11, Level::Low, Speed::Low);
    let _precharge_fet = Output::new(p.PD0, Level::Low, Speed::Low);
    let _precharging = Output::new(p.PB11, Level::Low, Speed::Low);
    let _heater_fet = Output::new(p.PE12, Level::Low, Speed::Low);
    let _limiter_fet = Output::new(p.PE13, Level::Low, Speed::Low);

    load_config();

    // ---- Pins, as C's GPIO init ----

    // LED bar (PE4-PE6, PC13-PC15), active low: outputs high (off) at init
    // as C; driven through `led::set` (C 0x08010160).
    let _leds = [
        Output::new(p.PE4, Level::High, Speed::Low),
        Output::new(p.PE5, Level::High, Speed::Low),
        Output::new(p.PE6, Level::High, Speed::Low),
        Output::new(p.PC13, Level::High, Speed::Low),
        Output::new(p.PC14, Level::High, Speed::Low),
        Output::new(p.PC15, Level::High, Speed::Low),
    ];

    // Port E as C gpio init 0x0800F664: PE8, PE10, PE11 floating inputs
    // (power button, external switch, activation; read by the 1 ms task),
    // PE9 output high (0x0800F776), PE12 and PE13 outputs low (above).
    let button = Input::new(p.PE8, Pull::None);
    let external_switch = Input::new(p.PE10, Pull::None);
    let activation = Input::new(p.PE11, Pull::None);
    let _power_hold = Output::new(p.PE9, Level::High, Speed::Low);

    // PD11 alarm output (C 0x080153B2: high while runtime+0x69 != 0),
    // driven by the BMS task (`outputs`).
    let _alarm_output = Output::new(p.PD11, Level::Low, Speed::Low);

    // PC4 fault output (C 0x08015436: high while 0x67 & 0x30) and PC5 buzzer
    // (C 0x080153A8, 2 s beeps): low at init as C (not SPI chip selects;
    // high would sound the buzzer). Driven by the BMS task (`outputs`).
    let _fault_output = Output::new(p.PC4, Level::Low, Speed::Low);
    let _buzzer = Output::new(p.PC5, Level::Low, Speed::Low);

    // PA9: short-circuit comparator, floating input with EXTI line 9 on the
    // rising edge (C 0x08014170, at boot). The handler cuts PA10 (and
    // drives PD0) itself, at the highest interrupt priority.
    let _short_circuit = Input::new(p.PA9, Pull::None);
    openseplos::outputs::mosfet_drive::arm_short_circuit();
    {
        use embassy_stm32::interrupt::{InterruptExt, Priority};
        embassy_stm32::interrupt::EXTI9_5.set_priority(Priority::P0);
        // SAFETY: the handler (`mosfet_drive::ShortCircuitIrq`, bound in
        // `Irqs`) touches only its atomics, EXTI's pending bit and the FET
        // pins, all set up above; it shares no `Shared` state.
        unsafe { embassy_stm32::interrupt::EXTI9_5.enable() };
    }

    defmt::info!("GPIO initialized");

    // ---- BLE ----

    // BLE module (HLK-B40 type, `comms::ble`; C 0x08009A0C): PB12 (RESET,
    // active high) and PD14 (sleep input) low, PC6 (function key, active
    // low) high, PB13 and PD15 (status outputs, unread) floating inputs;
    // USART3 on PD8/PD9 (full remap) at 115200 8N1 (0x08008F20).
    let ble_reset = Output::new(p.PB12, Level::Low, Speed::Low);
    let ble_key = Output::new(p.PC6, Level::High, Speed::Low);
    let _ble_sleep = Output::new(p.PD14, Level::Low, Speed::Low);
    let _pb13 = Input::new(p.PB13, Pull::None);
    let _pd15 = Input::new(p.PD15, Pull::None);
    {
        static BLE_TX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
        static BLE_RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
        let mut cfg = embassy_stm32::usart::Config::default();
        cfg.baudrate = 115_200;
        match embassy_stm32::usart::BufferedUart::new(
            p.USART3, p.PD9, p.PD8,
            BLE_TX_BUF.init([0u8; 256]), BLE_RX_BUF.init([0u8; 256]),
            Irqs, cfg,
        ) {
            // SAFETY: the Modbus write actions, as the Modbus tasks (see
            // MODBUS_STATE).
            Ok(uart) => spawner.spawn(ble_task(uart, ble_reset, ble_key, &MODBUS_STATE).or_die()),
            Err(_) => defmt::error!("BLE: USART3 init failed"),
        }
    }

    // PD3 / PD4: the parallel-pack address chain (pin 4 of the middle and
    // the right "Internal 485" jack; pin 5 is ground; "automatic address
    // assignment"), pull-up inputs as C 0x0801A1E8. In C, PD3 is the
    // open-drain link toward the master and PD4 the one to the next pack:
    // the master pulses PD4 low for 5 ms every 500 ms, each slave measures
    // the width on PD3 (EXTI3 0x0800B4D4) to take its address and passes
    // n+1 on through PD4 (EXTI4 0x0800B6DC, TIM4 0x08014C28). Not ported:
    // in bank mode `bank::chain_task` runs its own scheme on them (below).
    // Flex set as `Input::new(.., Pull::Up)` sets them, kept for that.
    let mut link_upstream = Flex::new(p.PD3);
    link_upstream.set_as_input(Pull::Up);
    let mut link_downstream = Flex::new(p.PD4);
    link_downstream.set_as_input(Pull::Up);

    // ---- RTC chip and EEPROM (PE2/PE3) ----

    let mut rtc_i2c = I2cBitBang::new(p.PE2, p.PE3);
    restore_from_rtc(&mut rtc_i2c).await;
    // Bank mode (`storage::settings`), before the CAN task starts: a pack
    // in a bank must never send a single pack's inverter frames.
    let bank = openseplos::storage::persist_task::bank_at_boot(&mut rtc_i2c).await;
    // The parallel-link chain (PD3-PD6, TIM2): position hints for the bank
    // (`bank::chain`), bank mode only; otherwise PD3/PD4 stay pull-up
    // inputs and PD5/PD6 untouched, as before.
    // SAFETY: writes no shared runtime state, only `bank::chain::CHAIN`.
    if matches!(bank, openseplos::storage::persist_task::BankBoot::On(..)) {
        openseplos::bank::chain_task::start(link_upstream, link_downstream, p.PD5, p.PD6, p.TIM2);
    } else {
        core::mem::forget((link_upstream, link_downstream));
    }
    // The storage task gets the bus (`storage::persist_task`).
    // SAFETY: reads runtime SOC/capacity fields and the history inputs; writes
    // only runtime 0x6A bit4 (history timed mode over, C 0x0800EAE2) with a
    // single-byte RMW that does not await, like the BMS task's 0x6A updates.
    spawner.spawn(eeprom_persist_task(rtc_i2c, &BMS_RUNTIME, &BMS_CONFIG).or_die());
    defmt::info!("EEPROM persist task spawned (30s interval)");

    // ---- Inverter CAN ----

    // CAN1 must be clock-enabled for CAN2 to access the shared filter
    // bank on STM32F105/F107 connectivity-line parts (RM0008 §24.7.4).
    // We do NOT instantiate CAN1::new because the board's PA11/PA12
    // (CAN1_RX/TX default) are used as GPIO inputs per the C firmware,
    // and we don't transmit on CAN1.
    embassy_stm32::rcc::enable_and_reset::<embassy_stm32::peripherals::CAN1>();

    // CAN2 on PB5 (RX) / PB6 (TX), the remapped pins: C CAN init 0x0801157C
    // makes PB5 an input with pull-up and PB6 an AF output, then
    // GPIO_PinRemapConfig(GPIO_Remap_CAN2) at 0x080115CE (unconditional).
    // Inverter protocol: Pylon, or Victron when config.protocol_index is 5.
    let can = can::Can::new(p.CAN2, p.PB5, p.PB6, Irqs);
    // DVL = (cfg+0x0E + 5) / 10, as the C CAN telemetry builder (0x0800C37A).
    let dvl_pack_10mv = BMS_CONFIG.with(|c| c.pack_low_alarm_10mv);
    // SAFETY: the CAN task only reads BMS_RUNTIME, BMS_CONFIG and
    // BMS_SECONDARY (copies per slot); INVERTER_FB is its own. In bank mode
    // it also writes its own statics (`bank_link::STATUS`, `bank_store`), the
    // settings (`storage::settings`, atomics), and, when the bank's inverter
    // protocol differs from cfg+0xD0, the config as a Modbus write of 0x1800
    // does (`config::runtime::Ram::set_config`: BMS_CONFIG, the runtime
    // fields apply_config_changes sets, the calibration page's serial
    // prefix), in one synchronous step.
    use openseplos::storage::persist_task::BankBoot;
    // The bank's link is the build's (`storage::settings::BANK_ON_BUILT`):
    // RS485 by default, CAN with the feature `bank-can`.
    // A bank on the RS485 link: its task starts once its UART is open (below).
    #[cfg(not(feature = "bank-can"))]
    let mut bank_rs485 = None;
    #[cfg(not(feature = "bank-can"))]
    if let BankBoot::On(record, openseplos::storage::settings::BankLink::Rs485 { slots }) = bank {
        bank_rs485 = Some((can, record, slots));
    } else {
        // Bank mode off, or the settings record unreadable: the single
        // pack (no probe: it only ever heard CAN banks).
        spawn_single_pack_can(spawner, can, dvl_pack_10mv);
    }
    #[cfg(feature = "bank-can")]
    match bank {
        BankBoot::On(record, _) => {
            spawner.spawn(openseplos::comms::can::bank_task::bank_can_task(
                can,
                &BMS_RUNTIME,
                INVERTER_FB.take(),
                &BMS_CONFIG,
                &BMS_SECONDARY,
                dvl_pack_10mv,
                record,
                true,
                openseplos::comms::can::bank_task::LinkConfig,
            ).or_die());
            defmt::info!("Inverter CAN task spawned on CAN2 in bank mode");
        }
        // The bank bit could not be read: listen 2 s for a bank first.
        BankBoot::Unreadable => spawner.spawn(openseplos::comms::can::bank_can::bank_probe_task(
            spawner,
            can,
            &BMS_RUNTIME,
            INVERTER_FB.take(),
            &BMS_CONFIG,
            &BMS_SECONDARY,
            dvl_pack_10mv,
        ).or_die()),
        BankBoot::Off => spawn_single_pack_can(spawner, can, dvl_pack_10mv),
    }

    {
        use embassy_stm32::pac::{self, afio::vals::SwjCfg, gpio::vals::{CnfIn, Mode}};
        // SWD only, JTAG off (AFIO_MAPR SWJ_CFG = 0b010), as C: frees PA15,
        // PB3 and PB4. SWJ_CFG reads as 0, so the read-modify-write keeps
        // the CAN2 remap (bit 22) and only sets these bits.
        pac::AFIO.mapr().modify(|w| w.set_swj_cfg(SwjCfg::JTAG_DISABLE));
        // embassy leaves PB5 a floating input: input with pull-up as C (CRL
        // nibble 5 = 0b1000, ODR bit5 = 1), so an unconnected bus reads
        // recessive.
        pac::GPIOB.cr(0).modify(|w| {
            w.set_mode(5, Mode::INPUT);
            w.set_cnf_in(5, CnfIn::PULL);
        });
        pac::GPIOB.bsrr().write(|w| w.set_bs(5, true));
    }

    // ---- RS485 ports ----

    let mut uart_config = embassy_stm32::usart::Config::default();
    uart_config.baudrate = 19200;

    // RS485 #2 (PA2/PA3). C picks its use by config+0xDC bit1 "LCD display"
    // (0x080104BC), at start-up:
    // - set: USART2 display bus (0x0801039C: 19200 8N1), Modbus slave at
    //   0xE0 only (byte parser 0x080136C8 with port context 0x20000695);
    //   the display sends the aerosol level with 0x151C.
    // - clear: no UART. PA2 driven high, PA3 input with pull-down
    //   (0x08008690): the port is the aerosol dry-contact input, read by
    //   aerosol::read_pin.
    // DMA mapping (RM0008 13.3.7): USART2_RX=DMA1_CH6, USART2_TX=DMA1_CH7.
    let display_bus = BMS_CONFIG.with(|c| c.system_switches)
        & switches::system::LCD != 0;
    if display_bus {
        let uart = Uart::new(
            p.USART2, p.PA3, p.PA2,
            p.DMA1_CH7, p.DMA1_CH6,
            Irqs, uart_config,
        ).or_die();
        spawner.spawn(modbus_task(uart, &MODBUS_STATE, "USART2", Some(DISPLAY_BUS_ADDR)).or_die());
    } else {
        let drive = embassy_stm32::gpio::Output::new(
            p.PA2, embassy_stm32::gpio::Level::High, embassy_stm32::gpio::Speed::Low,
        );
        let contact = embassy_stm32::gpio::Input::new(p.PA3, embassy_stm32::gpio::Pull::Down);
        // Keep both pin configurations for good (dropping would reset them).
        core::mem::forget(drive);
        core::mem::forget(contact);
        defmt::info!("RS485 #2: aerosol contact input (LCD display off)");
    }

    // UART4 on PC10 (TX) / PC11 (RX) — RS485 #1, the PC port: BMS-Studio and
    // UpdateBMS talk here (C uart4 init 0x0800FF38: 19200 8N1, TX DMA2 CH5,
    // RX interrupt; RS485 direction is automatic, no DE pin). We use DMA for
    // both (UART4_RX = DMA2 CH3, RM0008 13.3.7). The baud is OpenSeplos's
    // setting (`storage::settings`, Modbus 0xA008, read by `bank_at_boot`):
    // 19200 as C by default, or 115200 (APB1 24 MHz: BRR 208, +0.16 %).
    // With the bank on RS485 #1 the Modbus task shares UART4 with the bank's
    // link (`comms::modbus::bus::share`): it keeps the receive half and
    // hands the bank its bursts, both send through one half.
    let mut uart4_config = uart_config;
    uart4_config.baudrate = openseplos::storage::settings::uart4_baud();
    if uart4_config.baudrate != uart_config.baudrate {
        defmt::info!("UART4 at {} baud (setting 0xA008)", uart4_config.baudrate);
    }
    #[cfg(not(feature = "bank-can"))]
    if bank_rs485.is_some() {
        openseplos::comms::modbus::bus::share::share_uart4(openseplos::bank::link::rs485::burst_len);
        defmt::info!("RS485 #1: shared by Modbus and the bank link");
    }
    let uart4 = Uart::new(
        p.UART4, p.PC11, p.PC10,
        p.DMA2_CH5, p.DMA2_CH3,
        Irqs, uart4_config,
    ).or_die();
    spawner.spawn(modbus_task(uart4, &MODBUS_STATE, "UART4", None).or_die());
    // The bootloader update (`platform::bl_update`): ends idle sessions and
    // writes a committed image to the inactive slot. Not in safe mode.
    // SAFETY: writes no shared runtime state (reads BMS_RUNTIME/BMS_CONFIG
    // through snapshots); only the `bl_update` statics and, during a
    // write, the target slot's flash pages (pages 4-15, `bl_update::guard`).
    spawner.spawn(openseplos::platform::bl_update_task::bl_update_task(&MODBUS_STATE).or_die());
    #[cfg(not(feature = "bank-can"))]
    if let Some((can, record, slots)) = bank_rs485 {
        use openseplos::comms::can::bank_task::LinkConfig;
        // SAFETY: as the CAN task in bank mode above; it reads the bank's
        // bursts from the Modbus task's channel (`bus::share::BANK_RX`).
        let rs485 = LinkConfig { baud: uart4_config.baudrate, slots };
        spawner.spawn(openseplos::comms::can::bank_task::bank_can_task(
            can,
            &BMS_RUNTIME,
            INVERTER_FB.take(),
            &BMS_CONFIG,
            &BMS_SECONDARY,
            dvl_pack_10mv,
            record,
            true,
            rs485,
        ).or_die());
        defmt::info!("Inverter CAN task spawned on CAN2 in bank mode, the bank on RS485");
    }

    // UART5 on PC12 (TX) / PD2 (RX): the inverter RS485 port. C V1.43l opens
    // it only with an RS485 entry (0x080116E6) and otherwise makes PC12/PD2
    // pull-down inputs (0x0800B320). OpenSeplos has no RS485 inverter
    // protocol (the Seplos ASCII one was retired to attic/rs485_ascii.rs on
    // 2026-12-01 for flash space), so UART5 is always off, as C with a CAN
    // entry; an RS485 entry runs as Pylon CAN (`comms::modbus::pcs`).
    core::mem::forget(Input::new(p.PC12, Pull::Down));
    core::mem::forget(Input::new(p.PD2, Pull::Down));
    let protocol_index = BMS_CONFIG.with(|c| c.protocol_index);
    if matches!(openseplos::comms::protocol::bus(protocol_index), openseplos::comms::protocol::Bus::Rs485(_)) {
        defmt::warn!("UART5 off: RS485 inverter protocols are not supported, entry {} runs as Pylon CAN", protocol_index);
    } else {
        defmt::info!("UART5 off (CAN protocol): PC12/PD2 pull-down inputs, as C 0x0800B320");
    }

    // ---- Measurement tasks ----

    // The AFE on bit-bang I2C, PC1/PC2 (`measure::afe_task`).
    let afe_i2c = I2cBitBang::new(p.PC1, p.PC2);
    // PC3: AFE EEPROM-programming enable (VPRO), output low at init (C
    // 0x08013D36), high only during the AFE init. PC0: an AFE control line
    // held high (C 0x08013D5A, and again before sleep, 0x08008B80; never
    // low, never read): the SH367309's MODE (high = acquisition mode, the
    // one with I2C) or SHIP (low = ship mode), through a level shifter;
    // which one is not known.
    let vpro = Output::new(p.PC3, Level::Low, Speed::Low);
    let _afe_control = Output::new(p.PC0, Level::High, Speed::Low);
    // SAFETY: writes the cell voltages 0x9E..0xBE, 0xDC bit4 (AFE fault, no
    // other writer) and, before the first good read only (the BMS task, the
    // other writer of 0x69, waits for afe::READY), 0x69 bit1; reads the
    // balance mask 0x5E (written by the BMS task).
    spawner.spawn(afe_read_task(afe_i2c, vpro, &BMS_RUNTIME).or_die());
    defmt::info!("AFE cell read task spawned");

    // The current-sense chip on bit-bang I2C, PC8 SDA / PC7 SCL
    // (`measure::fuel_gauge_task`; C i2c3_bitbang_write_byte).
    // SAFETY: writes only rt+0x98 (current), rt+0x9A (raw current), rt+0xD2
    // (voltage) and rt+0xD4 (temperature compensation); reads BMS_CONFIG/
    // BMS_SECONDARY, set before spawn, and rt+0x56/0x75 (BMS task).
    let fg_i2c = I2cBitBang::new(p.PC8, p.PC7);
    spawner.spawn(fuel_gauge_task(fg_i2c, &BMS_RUNTIME, &BMS_CONFIG, &BMS_SECONDARY).or_die());
    defmt::info!("Fuel gauge task spawned");

    // The NTCs and PB1 on the MCU's ADC1 (`measure::adc_task`).
    // Same hardware pins/sequence as C firmware's adc_dma_init (V1.43l):
    //   PA1 (ambient), PA4-PA7 (cell NTCs), PB0 (power/MOSFET), PB1 (across the discharge FET).
    // SAFETY: writes rt+0xBE-0xD1 (raw temperatures); PB1 goes to
    // mosfet_drive::ACROSS_FET_RAW (rt+0x22 is computed by the BMS task).
    // PA2/PA3 are reserved for USART2 Modbus and are NOT claimed here.
    let dma_peri: embassy_stm32::Peri<'_, embassy_stm32::peripherals::DMA1_CH1> = p.DMA1_CH1.into();
    let dma_ch = embassy_stm32::dma::Channel::new(dma_peri, Irqs);
    spawner.spawn(adc_temp_task(
        p.ADC1.into(), dma_ch,
        p.PA1.into(), p.PA4.into(), p.PA5.into(),
        p.PA6.into(), p.PA7.into(),
        p.PB0.into(), p.PB1.into(),
        &BMS_RUNTIME,
    ).or_die());
    defmt::info!("ADC temp task spawned");

    // ---- Processing tasks ----

    // BMS processing task — the 100 ms pass (`bms_task`)
    // SAFETY: writes pack current 0x02, pack voltage, cell summary
    // (0x10-0x1A, 0x24-0x43), 0x1E/0x20 limits, 0x22 output ratio,
    // temperatures (0x44-0x57), alarm bitmaps 0x58-0x5D, balance mask 0x5E
    // and flags 0x68 (`balance`, read by the AFE task),
    // charge state (0x60), the alarm/protection bytes 0x61-0x66 and 0x6B
    // (`alarms`), MOSFET flags (0x67), failures/aerosol (0x69), 0x6A
    // force-off bits, 0x6F current direction, 0x71/0x90/0x94 (the parallel
    // shutdown, `power::shutdown`; Modbus writes 0x90 too, see
    // MODBUS_STATE), 0x75 NTC faults, 0x77 cell diff, 0x79 cell sum,
    // 0x85/0x8B/0x8D current, 0x87/0x8E UV windows, 0x89 precharge step,
    // 0x08 total discharge (`discharge_counter`; set once at boot before
    // the spawn, read by the SOC and persist tasks), 0xDA at the cells-full
    // latch (`charge::cells_full`; Modbus too, see MODBUS_STATE),
    // 0xDD (aerosol bus level and the 0x0800CDEC latches bits 4/5, shared
    // with Modbus: see MODBUS_STATE) and 0xDE (shutdown flags), each
    // read-modify-written within one tick without awaiting. Single-core MCU,
    // non-overlapping with AFE/fuel gauge/ADC/SOC write offsets.
    spawner.spawn(bms_processing_task(&BMS_RUNTIME, &BMS_CONFIG, &BMS_SECONDARY).or_die());
    defmt::info!("BMS processing task spawned");

    // The 1 ms task: start-up window, power button, external switch, the
    // 1 ms over-current check, the LED blinker (`one_ms_task`).
    // SAFETY: writes runtime 0x67 bit6 (start-up complete, once), 0xDD bit3
    // and 0x60 (`state::SHUTDOWN`, `power::key`) at the end of the
    // start-up window, from the 1 ms
    // over-current check 0x64 bits 2/5 (a read-modify-write of the u16
    // 0x64-0x65) and 0x67 bits 0-2 (`fast_oc`), and
    // clears 0xDD bit2 (LED refresh, set by the BMS task's display); the
    // BMS task read-modify-writes 0x60/0x64/0x67/0xDD within its own tick
    // without awaiting, so on one executor neither loses the other's change.
    spawner.spawn(one_ms_task(button, external_switch, activation, &BMS_RUNTIME, &BMS_CONFIG).or_die());

    // SOC estimation task, every 200 ms (`soc::system`).
    // SAFETY: soc_task writes rt+0x04/0x06 (capacities), 0x0A (SOC), 0x0C
    // (SOH) and 0x0E (cycles), and clears 0xDC bit3 (`RELOAD_SOC`, set by
    // the Modbus parameter writes; the AFE task writes bit4 of that byte)
    // in one synchronous read-modify-write. Single-core MCU, one executor.
    // Outside the runtime it is the only writer of
    // `soc::system::POLARIZATION` (an atomic word the CAN task reads for
    // `charge::ccl`'s state-of-power limit).
    spawner.spawn(soc_task(&BMS_RUNTIME, &BMS_CONFIG).or_die());
    defmt::info!("SOC estimation task spawned");

    // Nothing left for main: the tasks run, the storage task feeds the
    // watchdog.
    loop {
        Timer::after(Duration::from_millis(500)).await;
    }
}
