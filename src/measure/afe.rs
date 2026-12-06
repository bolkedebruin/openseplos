//! The AFE: cell voltages from the Sinowealth SH367309 (identified by its
//! register map), I2C address 0x1A on bit-bang I2C (PC1 SDA, PC2 SCL), PC3
//! its VPRO pin.
//!
//! C state machine 0x08008790, run every 1 ms while its delay counter is 0:
//!
//! - Init, once ([`init_once`]):
//!   0. PC3 high, read SCONF1/SCONF2 (0x00, two bytes); both 0x10: go to 3.
//!   1. Write SCONF1 = 0x10, 40 ms.
//!   2. Write SCONF2 = 0x10, 40 ms.
//!   3. Write the reset command 0xC0 to 0xEA, 250 ms.
//!   4. PC3 low, CONF (0x40) = 0x00, 2 ms ([`reinit`]). CONF = 0 keeps the
//!      AFE's own CHG/DSG outputs off: the MCU switches the MOSFETs.
//! - Each cycle ([`read_cells`]): state 6 polls BFLAG (0x70, three bytes)
//!   until the conversion is done, state 5 waiting 2 ms between polls (10
//!   ms while rt+0x5E holds a balance mask), at most 100 polls, then back
//!   to state 4; state 7 reads the 16 cells (0x4E, 32 bytes, big endian),
//!   mV = count * 5 / 32. A transfer that fails (no answer, a bad CRC) is
//!   tried again the next millisecond, until the 2 s watch.
//! - The balance mask (rt+0x5E, `outputs::balance::AfeBalance`, C
//!   0x08008AD8) goes to BALANCEL / BALANCEH when it changed or every 30 s;
//!   the next read then waits 490 ms instead of 90 ms.
//! - [`AfeWatch`] (C 0x08008700): 2 s without a good read restarts at
//!   state 4.
//!
//! Every read reply ends in a CRC-8 (polynomial 0x07) over `34 reg count 35
//! data...`; every write is `34 reg data CRC` (C 0x08013EAC).

/// I2C address (7-bit): 0x34 to write, 0x35 to read.
pub const ADDR: u8 = 0x1A;

/// SCONF1 and SCONF2: EEPROM settings, both 0x10 as C expects.
pub const REG_SCONF1: u8 = 0x00;
pub const REG_SCONF2: u8 = 0x01;
pub const SCONF_VALUE: u8 = 0x10;
/// CONF: 0x00, the AFE's own MOSFET outputs off.
pub const REG_CONF: u8 = 0x40;
/// Balancing switches: BALANCEH cells 9-16, BALANCEL cells 1-8.
pub const REG_BALANCE_HIGH: u8 = 0x41;
pub const REG_BALANCE_LOW: u8 = 0x42;
/// The 16 cell readings, 32 bytes.
pub const REG_CELLS: u8 = 0x4E;
/// BFLAG, read as three bytes; byte 1 [`VADC_DONE`]: a conversion is done.
pub const REG_BFLAG: u8 = 0x70;
pub const VADC_DONE: u8 = 0x10;
/// Command register: [`RESET_CMD`] once at init.
pub const REG_COMMAND: u8 = 0xEA;
pub const RESET_CMD: u8 = 0xC0;

pub const CELLS: usize = 16;
const CELL_BYTES: usize = 2 * CELLS;
/// BFLAG polls that find no finished conversion before a read gives up
/// (C state 5, 0x08008904: 100, then state 4).
#[cfg(feature = "hal")]
const BFLAG_POLLS: usize = 100;
/// Between BFLAG polls (C state 5, 0x0800890C..0x08008944): 2 ms, 10 ms
/// while the BMS's balance mask (rt+0x5E) is set.
pub const BFLAG_WAIT_MS: u64 = 2;
pub const BFLAG_WAIT_BALANCING_MS: u64 = 10;

/// Set after the first good cell read (C flag 0x2000401B, `0x20003E87 +
/// 0x194`): C runs its 1 ms over-current check (0x08014014) and its 100 ms
/// measurement/protection batch (0x08019EE0) only from then on.
pub static READY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// No good cell read for [`WATCH_TIMEOUT_MS`] or longer ([`AfeWatch::stale`]),
/// from the AFE task: the cell voltages in the runtime struct are frozen.
/// Not in C, whose AFE failure (rt+0x69 bit1) comes only after ten restarts
/// and its 5 s delay, about 25 s; `comms::can::limits::gate_limits` sends
/// CCL and DCL 0 from here on.
pub static STALE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Cell reading (count) to mV, as C: `count * 5 / 32`.
#[inline]
pub fn counts_to_mv(count: u16) -> u16 {
    ((count as u32 * 5) >> 5) as u16
}

/// CRC-8, polynomial 0x07, initial 0.
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x07 } else { crc << 1 };
        }
    }
    crc
}

/// The CRC an AFE read reply ends in: over `34 reg count 35 data`.
pub fn read_crc(reg: u8, data: &[u8]) -> u8 {
    let mut crc_input = [0u8; 4 + CELL_BYTES];
    crc_input[..4].copy_from_slice(&[ADDR << 1, reg, data.len() as u8, (ADDR << 1) | 1]);
    crc_input[4..4 + data.len()].copy_from_slice(data);
    crc8(&crc_input[..4 + data.len()])
}

/// The 16 cell voltages of one read, mV.
pub struct CellReading {
    pub voltages: [u16; CELLS],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "hal", derive(defmt::Format))]
pub enum AfeError {
    /// No answer on the bus.
    Nack,
    /// The reply's CRC does not match.
    CrcError,
    /// No finished conversion after 100 BFLAG polls.
    AdcTimeout,
}

/// Read `N` data bytes from `reg` and check the reply's CRC.
#[cfg(feature = "hal")]
async fn read_reg<I: embedded_hal_async::i2c::I2c, const N: usize>(
    i2c: &mut I,
    reg: u8,
    reply: &mut [u8; N],
) -> Result<(), AfeError> {
    i2c.write_read(ADDR, &[reg, (N - 1) as u8], reply).await.map_err(|_| AfeError::Nack)?;
    if reply[N - 1] != read_crc(reg, &reply[..N - 1]) {
        return Err(AfeError::CrcError);
    }
    Ok(())
}

/// One cell read (C states 5-7, 0x080088FC..0x080089F2): wait for a
/// finished conversion, read the 16 cells, convert to mV. `balancing`:
/// the BMS's balance mask (rt+0x5E) is set, the polls go 10 ms apart.
///
/// As C: up to 100 BFLAG polls 2 ms apart (10 ms while balancing), a
/// window of ~0.3 s (~1.1 s); a failed transfer (no answer, a bad CRC)
/// is tried again 1 ms later, C's next pass of the state machine, until
/// [`WATCH_TIMEOUT_MS`]. Rust polled 100 times back to back before
/// (2026-12-06), a ~75 ms window, and gave up the read at the first failed
/// transfer: the "AFE cell read failed" pairs right after the balance mask
/// turned on (TODO.md), when C allows the conversion ten times longer.
#[cfg(feature = "hal")]
pub async fn read_cells<I: embedded_hal_async::i2c::I2c>(
    i2c: &mut I,
    reading: &mut CellReading,
    balancing: bool,
) -> Result<(), AfeError> {
    use embassy_time::{Duration, Instant, Timer};
    let give_up = Instant::now() + Duration::from_millis(WATCH_TIMEOUT_MS as u64);
    let poll_ms = if balancing { BFLAG_WAIT_BALANCING_MS } else { BFLAG_WAIT_MS };
    // A failed transfer: again in 1 ms (C returns and its 1 ms loop calls
    // the same state again), until the watch's 2 s.
    let retry = |e: AfeError| async move {
        if Instant::now() >= give_up {
            return Err(e);
        }
        crate::platform::watchdog::alive(crate::platform::watchdog::Task::Afe);
        Timer::after(Duration::from_millis(1)).await;
        Ok(())
    };
    // State 6. The BFLAG reply's CRC is not checked (C +0x19D = 0).
    let mut bflag = [0u8; 3];
    let mut polls = 0;
    loop {
        if i2c.write_read(ADDR, &[REG_BFLAG, 3], &mut bflag).await.is_err() {
            retry(AfeError::Nack).await?;
            continue;
        }
        if bflag[1] & VADC_DONE != 0 {
            break;
        }
        polls += 1;
        if polls >= BFLAG_POLLS {
            return Err(AfeError::AdcTimeout);
        }
        crate::platform::watchdog::alive(crate::platform::watchdog::Task::Afe);
        Timer::after(Duration::from_millis(poll_ms)).await;
    }
    // State 7.
    let mut reply = [0u8; CELL_BYTES + 1];
    while let Err(e) = read_reg(i2c, REG_CELLS, &mut reply).await {
        retry(e).await?;
    }
    for (c, mv) in reading.voltages.iter_mut().enumerate() {
        *mv = counts_to_mv(u16::from_be_bytes([reply[2 * c], reply[2 * c + 1]]));
    }
    Ok(())
}

/// Write one register as C does (0x08013EAC): `34 reg data CRC`.
#[cfg(feature = "hal")]
pub fn write_reg<I: embedded_hal_async::i2c::I2c>(
    i2c: &mut I,
    reg: u8,
    value: u8,
) -> crate::shared::NoInline<impl core::future::Future<Output = Result<(), AfeError>> + '_> {
    // One copy for its callers (`crate::shared::NoInline`).
    crate::shared::NoInline(async move {
        let crc = crc8(&[ADDR << 1, reg, value]);
        i2c.write(ADDR, &[reg, value, crc]).await.map_err(|_| AfeError::Nack)
    })
}

/// SCONF1 and SCONF2 both 0x10, as C expects (state 0).
#[cfg(feature = "hal")]
pub async fn sconf_ok<I: embedded_hal_async::i2c::I2c>(i2c: &mut I) -> Result<bool, AfeError> {
    let mut reply = [0u8; 3]; // 2 data + CRC (not checked)
    i2c.write_read(ADDR, &[REG_SCONF1, 2], &mut reply).await.map_err(|_| AfeError::Nack)?;
    Ok(reply[0] == SCONF_VALUE && reply[1] == SCONF_VALUE)
}

/// One pass of the init sequence, C 0x08008790 states 0-4 (see the module
/// docs). `vpro` is PC3 (high around the EEPROM accesses). C retries
/// failed steps from its 1 ms state machine, bounded by the 2 s watch
/// ([`AfeWatch`]); here the caller retries on `Err`.
#[cfg(feature = "hal")]
pub async fn init_once<I: embedded_hal_async::i2c::I2c>(
    i2c: &mut I,
    vpro: &mut embassy_stm32::gpio::Output<'_>,
) -> Result<(), AfeError> {
    use embassy_time::{Duration, Timer};
    vpro.set_high();
    if !sconf_ok(i2c).await? {
        write_reg(i2c, REG_SCONF1, SCONF_VALUE).await?;
        Timer::after(Duration::from_millis(40)).await;
        write_reg(i2c, REG_SCONF2, SCONF_VALUE).await?;
        Timer::after(Duration::from_millis(40)).await;
    }
    write_reg(i2c, REG_COMMAND, RESET_CMD).await?;
    Timer::after(Duration::from_millis(250)).await;
    reinit(i2c, vpro).await
}

/// State 4 (also where C restarts after 2 s without a good read): PC3
/// low, CONF = 0x00, 2 ms.
#[cfg(feature = "hal")]
pub async fn reinit<I: embedded_hal_async::i2c::I2c>(
    i2c: &mut I,
    vpro: &mut embassy_stm32::gpio::Output<'_>,
) -> Result<(), AfeError> {
    vpro.set_low();
    write_reg(i2c, REG_CONF, 0x00).await?;
    embassy_time::Timer::after(embassy_time::Duration::from_millis(2)).await;
    Ok(())
}

/// What [`AfeWatch::tick`] asks the AFE task to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WatchAction {
    /// Restart at state 4 (CONF write), C 0x08008750.
    pub reinit: bool,
    /// First re-check the bus and AFE pins (retries 3, 6, 9; C 0x080086E4).
    pub probe: bool,
    /// Tenth time in a row: AFE fault (`config::status_bits::task::AFE_FAULT`,
    /// C 0x0800877A).
    pub fault: bool,
}

/// C 0x08008700 (every 1 ms): 2 s without a good cell read restart the
/// AFE at state 4; every third retry re-checks the bus first; the tenth
/// sets the AFE fault. A good read resets both counts.
#[derive(Default)]
pub struct AfeWatch {
    /// C 0x20003E87 +0x190.
    since_good_ms: u32,
    /// C 0x20003E87 +0x192.
    retries: u8,
    /// Not in C: no good read since the last restart ([`STALE`]).
    stale: bool,
}

pub const WATCH_TIMEOUT_MS: u32 = 2000;

impl AfeWatch {
    pub const fn new() -> Self {
        Self { since_good_ms: 0, retries: 0, stale: false }
    }

    /// No good read for [`WATCH_TIMEOUT_MS`] or longer (not in C, [`STALE`]):
    /// from the first restart until the next good read, also after the
    /// fault.
    pub fn stale(&self) -> bool {
        self.stale
    }

    /// Restarts since the last good read (C +0x192).
    pub fn retries(&self) -> u8 {
        self.retries
    }

    /// `dt_ms` since the last call; `good`: a cell read succeeded.
    pub fn tick(&mut self, dt_ms: u32, good: bool) -> WatchAction {
        let none = WatchAction { reinit: false, probe: false, fault: false };
        if good {
            self.since_good_ms = 0;
            self.retries = 0;
            self.stale = false;
            return none;
        }
        self.since_good_ms += dt_ms;
        if self.since_good_ms < WATCH_TIMEOUT_MS {
            return none;
        }
        self.since_good_ms = 0;
        self.stale = true;
        if self.retries < 9 {
            self.retries += 1;
            WatchAction { reinit: true, probe: self.retries % 3 == 0, fault: false }
        } else {
            self.retries = 0;
            WatchAction { reinit: true, probe: false, fault: true }
        }
    }
}

/// C main loop 0x08019E86..0x08019ED8, before the first good read: each AFE
/// fault counts; the third sets failure bit rt+0x69 bit1 and releases the
/// power hold (PE9 low).
pub const FAULTS_BEFORE_POWER_OFF: u8 = 3;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_to_mv_like_c() {
        assert_eq!(counts_to_mv(20480), 3200);
        assert_eq!(counts_to_mv(23360), 3650);
        assert_eq!(counts_to_mv(23365), 3650, "truncated");
        assert_eq!(counts_to_mv(0), 0);
    }

    #[test]
    fn crc8_poly_07() {
        assert_eq!(crc8(&[0x00]), 0x00);
        assert_eq!(crc8(&[0x01]), 0x07);
        // CRC-8 (poly 0x07, init 0) check value of "123456789".
        assert_eq!(crc8(b"123456789"), 0xF4);
    }

    #[test]
    fn read_crc_covers_both_addresses_and_the_count() {
        let data = [0x10, 0x10];
        assert_eq!(read_crc(REG_SCONF1, &data), crc8(&[0x34, 0x00, 0x02, 0x35, 0x10, 0x10]));
    }

    #[test]
    fn watch_retries_and_faults_like_c() {
        let mut w = AfeWatch::new();
        let mut actions = Vec::new();
        // 20 s of failed reads every 100 ms.
        for i in 0..200 {
            assert_eq!(w.stale(), i >= 20, "stale from the first restart (2 s)");
            let a = w.tick(100, false);
            if a.reinit {
                actions.push((a.probe, a.fault));
            }
        }
        assert_eq!(actions.len(), 10);
        assert_eq!(actions.iter().filter(|a| a.0).count(), 3, "probe at 3, 6, 9");
        assert_eq!(actions.last(), Some(&(false, true)), "fault on the tenth");
        assert!(w.stale(), "stale after the fault too");
        // A good read resets everything.
        w.tick(100, false);
        w.tick(100, true);
        assert!(!w.stale());
        for _ in 0..19 {
            assert!(!w.tick(100, false).reinit);
        }
        assert!(w.tick(100, false).reinit);
    }
}
