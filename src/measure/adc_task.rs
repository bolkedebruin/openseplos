//! MCU ADC: the NTCs and the output voltage, ADC1 + DMA1 CH1, as C V1.43l
//! (`adc_dma_init` 0x0800830C, the ADC batch 0x08008B98).
//!
//! Scan sequence (C SQR3 = 0x101214C7, SQR1.L = 6), every 100 ms, 8 scans
//! averaged:
//!
//! | Rank | Channel | Pin | What | To |
//! |---|---|---|---|---|
//! | 1-4 | 7, 6, 5, 4 | PA7..PA4 | cell NTCs 1-4 | `raw_cell_temperatures` (0xBE..) |
//! | 5 | 1 | PA1 | ambient NTC | `raw_ambient_temp` (0xCE), filtered into 0x54 |
//! | 6 | 8 | PB0 | power (MOSFET) NTC | `raw_power_temp` (0xD0), filtered into 0x56 |
//! | 7 | 9 | PB1 | across the discharge MOSFET | `outputs::mosfet_drive::ACROSS_FET_RAW` (rt+0x22) |
//!
//! NTC counts become 0.1 K through `measure::ntc`; the temperature filter
//! (`measure::temp_filter`) averages them in the BMS task.
//!
//! PA2/PA3 are USART2 (RS485 #2) and PA0 is not used here.
//!
//! The ADC is set up through the PAC: embassy 0.6's DMA read is not
//! available for the F1 ADC.

use embassy_stm32::adc::SampleTime;
use embassy_stm32::dma::{Channel, TransferOptions};
use embassy_stm32::pac;
use embassy_stm32::peripherals::ADC1;
use embassy_stm32::{Peri, rcc};
use embassy_time::{Duration, Timer};

use crate::measure::ntc::adc_to_kelvin_x10;
use crate::config::types::BmsRuntimeState;

/// Channels in the scan sequence (C SQR1.L + 1).
const NUM_CHANNELS: usize = 7;
/// Scans averaged (C's 8-sample DMA buffer).
const NUM_SCANS: usize = 8;
/// Scan ranks: the ambient NTC, the power NTC, PB1.
const AMBIENT: usize = 4;
const POWER: usize = 5;
const OUTPUT: usize = 6;

/// The ADC inputs: PA1, PA4..PA7 and PB0, PB1.
const ADC_PINS_A: [usize; 5] = [1, 4, 5, 6, 7];
const ADC_PINS_B: [usize; 2] = [0, 1];

/// The ADC task: every 100 ms, 8 scans of the 7 channels, averaged; the NTCs
/// in 0.1 K to the runtime struct, PB1 to the MOSFET driver.
#[embassy_executor::task]
pub async fn adc_temp_task(
    _adc1: Peri<'static, ADC1>,
    dma: Channel<'static>,
    _ambient_ntc: Peri<'static, embassy_stm32::peripherals::PA1>,
    _cell_ntc4: Peri<'static, embassy_stm32::peripherals::PA4>,
    _cell_ntc3: Peri<'static, embassy_stm32::peripherals::PA5>,
    _cell_ntc2: Peri<'static, embassy_stm32::peripherals::PA6>,
    _cell_ntc1: Peri<'static, embassy_stm32::peripherals::PA7>,
    _power_ntc: Peri<'static, embassy_stm32::peripherals::PB0>,
    _across_fet: Peri<'static, embassy_stm32::peripherals::PB1>,
    runtime: &'static crate::shared::Shared<BmsRuntimeState>,
) {
    let mut dma = dma;
    let regs = pac::ADC1;
    start_adc(regs).await;
    defmt::info!("ADC temp task started (7ch × 8 scans, DMA, 10Hz)");

    let mut buf = [0u16; NUM_CHANNELS];
    loop {
        crate::platform::watchdog::alive(crate::platform::watchdog::Task::Adc);
        let sums = scan(regs, &mut dma, &mut buf).await;
        store(&sums, runtime);
        Timer::after(Duration::from_millis(100)).await;
    }
}

/// ADC1 as C's adc_dma_init: the pins analog, the clock, power on, the
/// calibration, the sample times and the scan sequence.
async fn start_adc(regs: pac::adc::Adc) {
    // Analog mode (CNF/MODE = 0) on the ADC pins: they came out of reset as
    // floating digital inputs. Nothing else touches these registers
    // concurrently (cooperative tasks, no GPIO writes in interrupts).
    let analog = |w: &mut pac::gpio::regs::Cr, pins: &[usize]| {
        for &n in pins {
            w.set_mode(n, pac::gpio::vals::Mode::INPUT);
            w.set_cnf_in(n, pac::gpio::vals::CnfIn::ANALOG);
        }
    };
    pac::GPIOA.cr(0).modify(|w| analog(w, &ADC_PINS_A));
    pac::GPIOB.cr(0).modify(|w| analog(w, &ADC_PINS_B));
    rcc::enable_and_reset::<ADC1>();

    regs.cr2().modify(|w| w.set_adon(true));
    Timer::after(Duration::from_micros(10)).await;

    // Calibration, required before the first conversion on the F1.
    regs.cr2().modify(|w| w.set_rstcal(true));
    while regs.cr2().read().rstcal() {}
    regs.cr2().modify(|w| w.set_cal(true));
    while regs.cr2().read().cal() {}
    Timer::after(Duration::from_micros(5)).await;

    // Sample time 239.5 cycles on the channels in use (1, 4-9); SMPR2 holds
    // channels 0-9, 3 bits each.
    let stime: u8 = SampleTime::CYCLES239_5.into();
    regs.smpr2().modify(|w| {
        for ch in [1u8, 4, 5, 6, 7, 8, 9] {
            w.set_smp(ch as usize, stime.into());
        }
    });

    // The scan sequence, C SQR3 = 0x101214C7, SQR1.L = 6 (module docs).
    regs.sqr1().modify(|w| w.set_l(NUM_CHANNELS as u8 - 1));
    regs.sqr3().write(|w| {
        w.set_sq(0, 7); // SQ1: cell NTC0 (PA7)
        w.set_sq(1, 6); // SQ2: cell NTC1 (PA6)
        w.set_sq(2, 5); // SQ3: cell NTC2 (PA5)
        w.set_sq(3, 4); // SQ4: cell NTC3 (PA4)
        w.set_sq(4, 1); // SQ5: ambient NTC (PA1)
        w.set_sq(5, 8); // SQ6: power (MOSFET) NTC (PB0)
    });
    regs.sqr2().write(|w| {
        w.set_sq(0, 9); // SQ7: across the discharge MOSFET (PB1)
    });
}

/// NUM_SCANS scans of the sequence, each by DMA into `buf`; the sums.
async fn scan(regs: pac::adc::Adc, dma: &mut Channel<'static>, buf: &mut [u16; NUM_CHANNELS]) -> [u32; NUM_CHANNELS] {
    let mut sums = [0u32; NUM_CHANNELS];
    for _ in 0..NUM_SCANS {
        // Scan + DMA, one conversion each, started by software.
        regs.cr1().modify(|w| {
            w.set_scan(true);
            w.set_eocie(false);
        });
        regs.cr2().modify(|w| {
            w.set_dma(true);
            w.set_cont(false);
            w.set_exttrig(true);
            w.set_extsel(7); // SWSTART trigger source
        });

        // DMA: ADC1_DR -> buf, one value per channel.
        let transfer = unsafe {
            dma.read(
                (), // Request is () on STM32F1 (hardwired DMA mapping)
                regs.dr().as_ptr() as *mut u16,
                buf,
                TransferOptions::default(),
            )
        };
        regs.cr2().modify(|w| {
            w.set_adon(true);
            w.set_swstart(true);
        });
        // Until all 7 channels are in.
        transfer.await;
        // DMA off again (required before the next scan on the F1).
        regs.cr2().modify(|w| w.set_dma(false));

        for (i, &v) in buf.iter().enumerate() {
            sums[i] += v as u32;
        }
    }
    sums
}

/// The averages: the NTCs in 0.1 K to the raw channels the temperature
/// filter averages (`measure::temp_filter`); PB1 (across the discharge
/// MOSFET) to the MOSFET driver, from which the BMS task computes rt+0x22 at
/// the start of its pass (C 0x08008B98, in the batch).
fn store(sums: &[u32; NUM_CHANNELS], runtime: &crate::shared::Shared<BmsRuntimeState>) {
    let average = |ch: usize| (sums[ch] / NUM_SCANS as u32) as u16;
    let k10 = |ch: usize| adc_to_kelvin_x10(average(ch));
    runtime.with(|rt| {
        let mut cells = rt.raw_cell_temperatures;
        for (ch, t) in cells.iter_mut().take(crate::measure::temp_filter::CELL_NTCS).enumerate() {
            *t = k10(ch);
        }
        rt.raw_cell_temperatures = cells;
        rt.raw_ambient_temp = k10(AMBIENT);
        rt.raw_power_temp = k10(POWER);
    });
    crate::outputs::mosfet_drive::ACROSS_FET_RAW.store(average(OUTPUT), core::sync::atomic::Ordering::Release);
}
