//! Cell voltages from the AFE (SH367309) on bit-bang I2C (PC1/PC2), and its
//! balance mask (hardware only; the protocol is in `measure::afe`).

use core::sync::atomic::Ordering;
use embassy_stm32::gpio::Output;
use embassy_time::{Duration, Timer};

use crate::config::status_bits::{failure, misc, task};
use crate::config::types::BmsRuntimeState;
use crate::measure::afe::{self, CellReading};
use crate::platform::i2c_bitbang::I2cBitBang;
use crate::shared::Shared;

/// The AFE task: the bus check, the AFE set-up, then the cell voltages to
/// rt+0x9E and the balance mask to the AFE, with C's retry, re-init and
/// fault handling (`measure::afe`).
#[embassy_executor::task]
pub async fn afe_read_task(
    mut i2c: I2cBitBang<'static>,
    vpro: Output<'static>,
    runtime: &'static Shared<BmsRuntimeState>,
) {
    bus_check_at_start(&mut i2c, runtime).await;
    let mut afe = Afe {
        i2c,
        vpro,
        reading: CellReading { voltages: [0; 16] },
        watch: afe::AfeWatch::new(),
        initialised: false,
        early_faults: 0,
        balance: crate::outputs::balance::AfeBalance::new(),
        last: embassy_time::Instant::now(),
    };
    loop {
        crate::platform::watchdog::alive(crate::platform::watchdog::Task::Afe);
        let good = afe.step(runtime).await;
        afe.watch(good, runtime).await;
        // C waits 90 ms after a read (490 ms while balancing) before it
        // polls the AFE again (0x08008924).
        Timer::after(Duration::from_millis(afe.balance.read_interval_ms())).await;
    }
}

/// C 0x08009C76: the bus check before anything else. On failure C blinks
/// all LEDs 6 x 1 s, sets failure 0x69 bit1 and releases the power hold.
async fn bus_check_at_start(i2c: &mut I2cBitBang<'static>, runtime: &Shared<BmsRuntimeState>) {
    if i2c.bus_check() {
        return;
    }
    defmt::error!("AFE bus check failed: powering off");
    for i in 0..60 {
        crate::platform::watchdog::alive(crate::platform::watchdog::Task::Afe);
        if i % 5 == 0 {
            crate::outputs::led::set(if (i / 5) % 2 == 0 { 0xFF } else { 0 });
        }
        Timer::after(Duration::from_millis(100)).await;
    }
    runtime.with(|rt| rt.failure_flags |= failure::AFE);
    crate::power::shutdown::release_power_hold();
}

/// The AFE, its bus and what the task keeps between reads.
struct Afe {
    i2c: I2cBitBang<'static>,
    /// PC3, high around the AFE set-up.
    vpro: Output<'static>,
    reading: CellReading,
    watch: afe::AfeWatch,
    initialised: bool,
    /// Faults before the first good read (3 power the pack off).
    early_faults: u8,
    balance: crate::outputs::balance::AfeBalance,
    /// When the last read was.
    last: embassy_time::Instant,
}

impl Afe {
    /// The set-up until it succeeds (C 0x08008790 states 0-4: SCONF check,
    /// reset, CONF = 0, PC3 high around it), then a cell read. True for a
    /// good read.
    async fn step(&mut self, runtime: &Shared<BmsRuntimeState>) -> bool {
        if !self.initialised {
            self.initialised = afe::init_once(&mut self.i2c, &mut self.vpro).await.is_ok();
            if self.initialised {
                defmt::info!("AFE initialised");
            }
            return false;
        }
        // C polls 10 ms apart while the BMS's mask (rt+0x5E) is set.
        let balancing = runtime.with(|rt| rt.balance_mask) != 0;
        if let Err(e) = afe::read_cells(&mut self.i2c, &mut self.reading, balancing).await {
            // Which way (no answer, CRC, conversion not done): on the real
            // pack these came in pairs right after the balance mask turned
            // on (2026-11-28, TODO.md), with the polls back to back.
            defmt::warn!("AFE cell read failed: {} (balance mask {=u16:04x})", e, self.balance.written);
            if e == afe::AfeError::AdcTimeout {
                // C state 5 after 100 polls: back to state 4, CONF again
                // (0x08008956).
                self.initialised = afe::reinit(&mut self.i2c, &mut self.vpro).await.is_ok();
            }
            return false;
        }
        // The raw cell voltages to rt+0x9E (this task is their only writer);
        // the balance mask rt+0x5E back (BMS task).
        let voltages = self.reading.voltages;
        let mask = runtime.with(|rt| {
            rt.raw_cell_voltages = voltages;
            rt.balance_mask
        });
        // C sets 0x2000401B after the first good read.
        afe::READY.store(true, Ordering::Release);
        // The balance mask to BALANCEL/H when it changed or every 30 s (C
        // 0x08008A96..0x08008B3C).
        let dt = embassy_time::Instant::now().saturating_duration_since(self.last).as_millis() as u32;
        if let Some(m) = self.balance.after_read(dt, mask) {
            let ok = afe::write_reg(&mut self.i2c, afe::REG_BALANCE_LOW, m as u8).await.is_ok()
                && afe::write_reg(&mut self.i2c, afe::REG_BALANCE_HIGH, (m >> 8) as u8).await.is_ok();
            if !ok {
                self.balance.written = !m; // retry after the next read
            }
        }
        true
    }

    /// C 0x08008700, 2 s without a good read (`afe::AfeWatch`): a bus probe,
    /// a re-init, a fault; before the first good read the LEDs show the
    /// retries (with a button held at power-up), and the third fault powers
    /// the pack off.
    async fn watch(&mut self, good: bool, runtime: &Shared<BmsRuntimeState>) {
        let now = embassy_time::Instant::now();
        let act = self.watch.tick(now.saturating_duration_since(self.last).as_millis() as u32, good);
        self.last = now;
        // Not in C: frozen cell voltages stop the inverter (CCL/DCL 0)
        // until the next good read (`afe::STALE`).
        if afe::STALE.swap(self.watch.stale(), Ordering::AcqRel) != self.watch.stale() {
            if self.watch.stale() {
                defmt::warn!("AFE: cell voltages frozen, CCL/DCL 0 until the next good read");
            } else {
                defmt::info!("AFE: cell voltages back");
            }
        }
        if act.probe {
            let _ = self.i2c.bus_check(); // C ignores the result here
        }
        // C main loop 0x08019E8C: until the first good read, with a button
        // held at power-up, the LEDs follow the retry count (odd: all on).
        if !afe::READY.load(Ordering::Acquire) && runtime.with(|rt| rt.misc_flags) & misc::KEY_AT_STARTUP != 0 {
            crate::outputs::led::set(if self.watch.retries() & 1 != 0 { 0xFF } else { 0 });
        }
        if act.reinit {
            defmt::warn!("AFE: no good read for 2 s, restarting at CONF");
            self.initialised = afe::reinit(&mut self.i2c, &mut self.vpro).await.is_ok();
        }
        if act.fault {
            if afe::READY.load(Ordering::Acquire) {
                // Stays set until reset (C clears it only before the first
                // read); alarms::current turns it into failure 0x69 bit1.
                defmt::error!("AFE fault");
                runtime.with(|rt| rt.task_flags |= task::AFE_FAULT);
            } else {
                // C main loop 0x08019EAE: before the first good read, the
                // third fault (about 60 s) powers the pack off.
                self.early_faults += 1;
                if self.early_faults >= afe::FAULTS_BEFORE_POWER_OFF {
                    defmt::error!("AFE never answered: powering off");
                    runtime.with(|rt| rt.failure_flags |= failure::AFE);
                    crate::power::shutdown::release_power_hold();
                }
            }
        }
    }
}
