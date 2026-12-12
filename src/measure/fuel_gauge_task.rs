//! The current-sense chip on bit-bang I2C (PC8 SDA / PC7 SCL, address 0x40;
//! C calls it the fuel gauge): pack current and voltage every 100 ms
//! (hardware only; the arithmetic is in `measure::current`).

use embassy_time::{Duration, Timer};
use embedded_hal_async::i2c::I2c as _;

use crate::config::types::{BmsConfig, BmsRuntimeState};
use crate::platform::i2c_bitbang::I2cBitBang;
use crate::shared::Shared;

/// Current-sense ("fuel gauge") task: pack current and voltage over I2C
/// (address 0x40, PC7/PC8), every 100 ms as C (0x080119EC, called from the
/// 100 ms branch of the main loop).
///   Register 0: config, written once at start (0x0725, C 0x0800FD60).
///   Register 1: current. Raw value to rt+0x9A, calibrated (board offset
///               and gain from the secondary config, / the board's
///               divisor, `board::CURRENT_DIVISOR`) and, with
///               cfg+0xDC bit7, temperature-compensated to rt+0x98 in
///               10 mA (`current::calibrate_current`, `temp_comp_ppm`).
///   Register 2: voltage, x 125 / 100 = mV to rt+0xD2.
///
/// Not in C: failed reads are counted (`current::GaugeWatch`). After about
/// 1 s of them the current is lost: rt+0x98 goes to 0 (C keeps the last
/// value, also for the 1 ms over-current check) and `current::GAUGE_FAILED`
/// tells the BMS task, which opens both MOSFETs (`bms_task`).
#[embassy_executor::task]
pub async fn fuel_gauge_task(
    mut i2c: I2cBitBang<'static>,
    runtime: &'static Shared<BmsRuntimeState>,
    config: &'static Shared<BmsConfig>,
    secondary: &'static Shared<[u8; crate::config::secondary::SECONDARY_BYTES]>,
) {
    use crate::measure::current::{calibrate_current, temp_comp_ppm, GAUGE_CONFIG};
    Timer::after(Duration::from_millis(200)).await;
    let cfg = GAUGE_CONFIG.to_be_bytes();
    if i2c.write(0x40, &[0x00, cfg[0], cfg[1]]).await.is_err() {
        defmt::warn!("current sense: config write failed");
    }
    let calibration = || {
        // Modbus 0x150D/0x150E replace the page at run time.
        crate::config::secondary::current_calibration(&secondary.get())
    };
    let (mut offset, mut gain) = calibration();
    defmt::info!("current sense: offset {} gain {}/{}", offset, gain, crate::board::CURRENT_DIVISOR);
    let mut generation = crate::config::GENERATION.load(core::sync::atomic::Ordering::Acquire);

    let mut buf = [0u8; 2];
    let mut watch = crate::measure::current::GaugeWatch::new();
    loop {
        crate::platform::watchdog::alive(crate::platform::watchdog::Task::FuelGauge);
        let g = crate::config::GENERATION.load(core::sync::atomic::Ordering::Acquire);
        if g != generation {
            generation = g;
            (offset, gain) = calibration();
        }
        // Read current (register 1)
        let current_ok = match i2c.write_read(0x40, &[0x01], &mut buf).await {
            Ok(()) => {
                let raw = i16::from_be_bytes(buf);
                // This task is the only writer of 0x98/0x9A/0xD4. 0x9C is
                // only read (never written in C V1.43l). The temperature
                // compensation (cfg+0xDC bit7, off by default) works on the
                // power-board temperature 0x56 and the NTC faults 0x75 (BMS
                // task); 0xD4 shows what it applied.
                let (system, tc) = config.with(|c| (c.system_switches, c.current_temp_coeff));
                runtime.with(|rt| {
                    rt.current_raw = raw;
                    let comp = temp_comp_ppm(system, tc, rt.avg_power_temp, rt.ntc_fault_map);
                    rt.current_temp_comp = (comp / 100) as i16;
                    rt.current_cal_10ma = calibrate_current(raw, offset, gain, rt.current_zero_10ma, comp);
                });
                true
            }
            Err(_) => false,
        };

        // Read voltage (register 2)
        let voltage_ok = match i2c.write_read(0x40, &[0x02], &mut buf).await {
            Ok(()) => {
                let raw = u16::from_be_bytes([buf[0], buf[1]]);
                // Firmware: voltage_mv = raw * 0x7D / 100 (= raw * 125 / 100)
                let mv = (raw as u32 * 125 / 100) as i16;
                runtime.with(|rt| rt.gauge_bus_voltage_mv = mv);
                true
            }
            Err(_) => false,
        };

        // Lost: the last current no longer stands (rt+0x98 to 0, also for
        // the 1 ms check); the BMS task opens the MOSFETs.
        let was_failed = watch.failed();
        let failed = watch.cycle(current_ok && voltage_ok);
        if failed && !current_ok {
            runtime.with(|rt| rt.current_cal_10ma = 0);
        }
        if failed != was_failed {
            crate::measure::current::GAUGE_FAILED.store(failed, core::sync::atomic::Ordering::Release);
            if failed {
                defmt::error!("current sense: no read for {} cycles, current lost (MOSFETs off)", crate::measure::current::GAUGE_FAIL_CYCLES);
            } else {
                defmt::warn!("current sense: reads back");
            }
        }

        Timer::after(Duration::from_millis(100)).await;
    }
}
