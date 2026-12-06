/// Software I2C (bit-bang) driver using Embassy GPIO.
///
/// Implements `embedded_hal_async::i2c::I2c` for any two GPIO pins.
/// Used for the AFE chip on GPIOC (PC1=SDA, PC2=SCL) which has no
/// hardware I2C peripheral on the STM32F103VC.
///
/// Timing as C V1.5D (AFE bus 0x0801A71C..0x0801A7FE): about 5 us per
/// clock half (C's delay 0x0800B322, 27 loop passes at 48 MHz), so ~100 kHz,
/// busy-waited as C, with a yield after every byte.

use embassy_stm32::gpio::{Flex, Pin, Pull, Speed};
use embassy_stm32::Peri;
use embedded_hal_async::i2c::{ErrorKind, ErrorType, Operation};

/// Delay between clock transitions (microseconds), as C's 0x0800B322.
///
/// Was 0 until 2026-11-25 ("0 for the emulator, 5 for real hardware" -- it
/// was never set back): on the development pack the bus then ran at ~1 MHz. The
/// RTC/EEPROM and the current-sense chip coped, the SH367309 AFE never
/// answered, and after its third fault the firmware powered the pack off
/// (first deploy, build c825fbc). The emulator's I2C models answer at any
/// speed.
const HALF_PERIOD_US: u32 = 5;

/// Software I2C master using two GPIO pins (open-drain).
pub struct I2cBitBang<'d> {
    sda: Flex<'d>,
    scl: Flex<'d>,
}

/// Error type for bit-bang I2C
#[derive(Debug, Clone, Copy)]
pub struct BitBangError {
    kind: ErrorKind,
}

impl embedded_hal_async::i2c::Error for BitBangError {
    fn kind(&self) -> ErrorKind {
        self.kind
    }
}

impl ErrorType for I2cBitBang<'_> {
    type Error = BitBangError;
}

impl<'d> I2cBitBang<'d> {
    /// Create a new bit-bang I2C master.
    ///
    /// SDA open-drain (external pull-up), SCL push-pull as C configures
    /// PC2 / PC7 / PE3 (no clock stretching on these buses). Both start
    /// high: the output latch is set before the mode, so no low glitch.
    pub fn new(
        sda: Peri<'d, impl Pin>,
        scl: Peri<'d, impl Pin>,
    ) -> Self {
        let mut sda = Flex::new(sda.into());
        let mut scl = Flex::new(scl.into());
        sda.set_high();
        scl.set_high();
        sda.set_as_input_output(Speed::Medium);
        scl.set_as_output(Speed::Medium);
        Self { sda, scl }
    }

    /// Bus check as C 0x080198D4 (AFE bus at boot, and on AFE retries
    /// 3/6/9): both lines released read high (pull-ups present, nothing
    /// holds the bus), SCL stays high with SDA driven low, and SDA stays
    /// high with SCL driven low (the lines are not shorted together). Each
    /// read is retried once after a short delay, as C. Leaves both released.
    pub fn bus_check(&mut self) -> bool {
        fn high(f: &Flex<'_>) -> bool {
            if f.is_high() {
                return true;
            }
            cortex_m::asm::delay(crate::cycles_us(2));
            f.is_high()
        }
        // C reads both lines as floating inputs (SDA released = input here).
        self.sda.set_high();
        self.scl.set_high();
        self.scl.set_as_input(Pull::None);
        cortex_m::asm::delay(crate::cycles_us(2));
        let ok = high(&self.sda) && high(&self.scl) && {
            self.sda.set_low();
            cortex_m::asm::delay(crate::cycles_us(2));
            high(&self.scl)
        } && {
            self.scl.set_low();
            self.scl.set_as_output(Speed::Medium);
            self.sda.set_high();
            cortex_m::asm::delay(crate::cycles_us(2));
            high(&self.sda)
        };
        self.sda.set_high();
        self.scl.set_high();
        self.scl.set_as_output(Speed::Medium);
        ok
    }

    // --- Low-level bus operations ---

    // Busy waits and pin steps are plain functions: an `async fn` that never
    // suspends still adds states to every caller's state machine. The only
    // suspension points are the `yield_now` after each byte, as before.
    fn delay(&self) {
        cortex_m::asm::delay(crate::cycles_us(HALF_PERIOD_US));
    }

    fn sda_high(&mut self) {
        self.sda.set_high(); // release (open-drain pulled up)
    }

    fn sda_low(&mut self) {
        self.sda.set_low(); // drive low
    }

    fn scl_high(&mut self) {
        self.scl.set_high();
    }

    fn scl_low(&mut self) {
        self.scl.set_low();
    }

    fn read_sda(&self) -> bool {
        self.sda.is_high()
    }

    // --- I2C protocol ---

    fn start(&mut self) {
        // SDA high, SCL high (idle)
        self.sda_high();
        self.scl_high();
        self.delay();
        // SDA falls while SCL high = START
        self.sda_low();
        self.delay();
        // SCL low (prepare for first data bit)
        self.scl_low();
        self.delay();
    }

    fn stop(&mut self) {
        // SDA low, SCL low
        self.sda_low();
        self.scl_low();
        self.delay();
        // SCL high
        self.scl_high();
        self.delay();
        // SDA rises while SCL high = STOP
        self.sda_high();
        self.delay();
    }

    fn repeated_start(&mut self) {
        // Release SDA
        self.sda_high();
        self.delay();
        // SCL high
        self.scl_high();
        self.delay();
        // SDA falls while SCL high = repeated START
        self.sda_low();
        self.delay();
        // SCL low
        self.scl_low();
        self.delay();
    }

    /// Write a byte and return true if ACK received.
    async fn write_byte(&mut self, byte: u8) -> bool {
        let ack = self.write_byte_bits(byte);
        // ~0.1 ms of busy-waiting per byte: let the 1 ms tasks run.
        embassy_futures::yield_now().await;
        ack
    }

    #[inline(never)]
    fn write_byte_bits(&mut self, byte: u8) -> bool {
        // Send 8 bits MSB first
        for bit in (0..8).rev() {
            if byte & (1 << bit) != 0 {
                self.sda_high();
            } else {
                self.sda_low();
            }
            self.delay();
            self.scl_high();
            self.delay();
            self.scl_low();
        }
        // Release SDA for ACK
        self.sda_high();
        self.delay();
        // Clock ACK bit
        self.scl_high();
        self.delay();
        let ack = !self.read_sda(); // ACK = SDA low
        self.scl_low();
        self.delay();
        ack
    }

    /// Read a byte and send ACK (true) or NACK (false).
    async fn read_byte(&mut self, ack: bool) -> u8 {
        let byte = self.read_byte_bits(ack);
        embassy_futures::yield_now().await;
        byte
    }

    #[inline(never)]
    fn read_byte_bits(&mut self, ack: bool) -> u8 {
        let mut byte: u8 = 0;
        // Release SDA for slave to drive
        self.sda_high();
        // Read 8 bits MSB first
        for _ in 0..8 {
            self.delay();
            self.scl_high();
            self.delay();
            byte = (byte << 1) | if self.read_sda() { 1 } else { 0 };
            self.scl_low();
        }
        // Send ACK or NACK
        if ack {
            self.sda_low(); // ACK
        } else {
            self.sda_high(); // NACK
        }
        self.delay();
        self.scl_high();
        self.delay();
        self.scl_low();
        self.delay();
        self.sda_high(); // Release SDA
        byte
    }

    /// Write bytes to a 7-bit address. Returns error on NACK.
    async fn write_to(&mut self, addr: u8, bytes: &[u8]) -> Result<(), BitBangError> {
        self.start();
        // Address byte with write bit (0)
        if !self.write_byte(addr << 1).await {
            self.stop();
            return Err(BitBangError { kind: ErrorKind::NoAcknowledge(embedded_hal_async::i2c::NoAcknowledgeSource::Address) });
        }
        for &b in bytes {
            if !self.write_byte(b).await {
                self.stop();
                return Err(BitBangError { kind: ErrorKind::NoAcknowledge(embedded_hal_async::i2c::NoAcknowledgeSource::Data) });
            }
        }
        self.stop();
        Ok(())
    }

    /// Write then read (repeated start) for a 7-bit address.
    async fn write_read_to(
        &mut self,
        addr: u8,
        write: &[u8],
        read: &mut [u8],
    ) -> Result<(), BitBangError> {
        self.start();
        // Write phase
        if !self.write_byte(addr << 1).await {
            self.stop();
            return Err(BitBangError { kind: ErrorKind::NoAcknowledge(embedded_hal_async::i2c::NoAcknowledgeSource::Address) });
        }
        for &b in write {
            if !self.write_byte(b).await {
                self.stop();
                return Err(BitBangError { kind: ErrorKind::NoAcknowledge(embedded_hal_async::i2c::NoAcknowledgeSource::Data) });
            }
        }
        // Repeated start + read phase
        self.repeated_start();
        if !self.write_byte((addr << 1) | 1).await {
            self.stop();
            return Err(BitBangError { kind: ErrorKind::NoAcknowledge(embedded_hal_async::i2c::NoAcknowledgeSource::Address) });
        }
        let len = read.len();
        for (i, slot) in read.iter_mut().enumerate() {
            *slot = self.read_byte(i < len - 1).await; // ACK all except last
        }
        self.stop();
        Ok(())
    }
}

impl embedded_hal_async::i2c::I2c for I2cBitBang<'_> {
    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Self::Error> {
        for op in operations {
            match op {
                Operation::Write(data) => {
                    self.write_to(address, data).await?;
                }
                Operation::Read(buf) => {
                    // Standalone read (no write phase)
                    self.start();
                    if !self.write_byte((address << 1) | 1).await {
                        self.stop();
                        return Err(BitBangError {
                            kind: ErrorKind::NoAcknowledge(
                                embedded_hal_async::i2c::NoAcknowledgeSource::Address,
                            ),
                        });
                    }
                    let len = buf.len();
                    for (i, slot) in buf.iter_mut().enumerate() {
                        *slot = self.read_byte(i < len - 1).await;
                    }
                    self.stop();
                }
            }
        }
        Ok(())
    }

    async fn write(&mut self, address: u8, write: &[u8]) -> Result<(), Self::Error> {
        self.write_to(address, write).await
    }

    async fn read(&mut self, address: u8, read: &mut [u8]) -> Result<(), Self::Error> {
        self.start();
        if !self.write_byte((address << 1) | 1).await {
            self.stop();
            return Err(BitBangError {
                kind: ErrorKind::NoAcknowledge(
                    embedded_hal_async::i2c::NoAcknowledgeSource::Address,
                ),
            });
        }
        let len = read.len();
        for (i, slot) in read.iter_mut().enumerate() {
            *slot = self.read_byte(i < len - 1).await;
        }
        self.stop();
        Ok(())
    }

    async fn write_read(
        &mut self,
        address: u8,
        write: &[u8],
        read: &mut [u8],
    ) -> Result<(), Self::Error> {
        self.write_read_to(address, write, read).await
    }
}
