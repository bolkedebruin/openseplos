//! Registers and the hardware steps, as the Seplos bootloader does them
//! (addresses in `firmware/seplos_bootloader.bin`). Plain volatile
//! accesses, no HAL: everything here runs with interrupts masked.
#![allow(dead_code)]

use bootimage::bkp;

pub const RCC: u32 = 0x4002_1000;
pub mod rcc {
    pub const CR: u32 = 0x00;
    pub const CFGR: u32 = 0x04;
    pub const CIR: u32 = 0x08;
    pub const AHBENR: u32 = 0x14;
    pub const APB2ENR: u32 = 0x18;
    pub const APB1ENR: u32 = 0x1C;
    pub const CSR: u32 = 0x24;
    pub const CFGR2: u32 = 0x2C;
    pub const APB1_UART4: u32 = 1 << 19;
    pub const APB1_BKP: u32 = 1 << 27;
    pub const APB1_PWR: u32 = 1 << 28;
}
pub const FLASH: u32 = 0x4002_2000;
pub mod flash {
    pub const ACR: u32 = 0x00;
    pub const KEYR: u32 = 0x04;
    pub const SR: u32 = 0x0C;
    pub const CR: u32 = 0x10;
    pub const AR: u32 = 0x14;
    pub const SR_BSY: u32 = 1 << 0;
    pub const SR_PGERR: u32 = 1 << 2;
    pub const SR_WRPRTERR: u32 = 1 << 4;
    pub const SR_EOP: u32 = 1 << 5;
    pub const CR_PG: u32 = 1 << 0;
    pub const CR_PER: u32 = 1 << 1;
    pub const CR_STRT: u32 = 1 << 6;
    pub const CR_LOCK: u32 = 1 << 7;
}
pub const AFIO_MAPR: u32 = 0x4001_0004;
pub const GPIOA: u32 = 0x4001_0800;
pub const GPIOB: u32 = 0x4001_0C00;
pub const GPIOC: u32 = 0x4001_1000;
pub const GPIOD: u32 = 0x4001_1400;
pub const GPIOE: u32 = 0x4001_1800;
pub const UART4: u32 = 0x4000_4C00;
pub mod usart {
    pub const SR: u32 = 0x00;
    pub const DR: u32 = 0x04;
    pub const BRR: u32 = 0x08;
    pub const CR1: u32 = 0x0C;
    pub const CR2: u32 = 0x10;
    pub const CR3: u32 = 0x14;
    pub const SR_NE: u32 = 1 << 2;
    pub const SR_FE: u32 = 1 << 1;
    pub const SR_ORE: u32 = 1 << 3;
    pub const SR_RXNE: u32 = 1 << 5;
    pub const SR_TC: u32 = 1 << 6;
    pub const SR_TXE: u32 = 1 << 7;
}
pub const PWR_CR: u32 = 0x4000_7000;
pub const IWDG: u32 = 0x4000_3000;
pub const PWR_CR_DBP: u32 = 1 << 8;
pub const DMA2_CH5_CCR: u32 = 0x4002_0458;

pub const SYST_CSR: u32 = 0xE000_E010;
pub const SYST_RVR: u32 = 0xE000_E014;
pub const SYST_CVR: u32 = 0xE000_E018;
pub const SCB_ICSR: u32 = 0xE000_ED04;
pub const SCB_VTOR: u32 = 0xE000_ED08;
pub const SCB_AIRCR: u32 = 0xE000_ED0C;
pub const SCB_SHPR3: u32 = 0xE000_ED20;
pub const NVIC_ICER: u32 = 0xE000_E180;
pub const NVIC_ICPR: u32 = 0xE000_E280;

/// SYSCLK as the Seplos bootloader sets it (0x0800132C): HSE 8 MHz ->
/// PREDIV2 /2 -> PLL2 x10 -> PREDIV1 /5 -> PLL x6 = 48 MHz.
pub const SYSCLK_HZ: u32 = 48_000_000;

#[inline(always)]
pub fn rd(a: u32) -> u32 {
    // SAFETY: a peripheral or flash address from this module.
    unsafe { (a as *const u32).read_volatile() }
}

#[inline(always)]
pub fn wr(a: u32, v: u32) {
    // SAFETY: as rd.
    unsafe { (a as *mut u32).write_volatile(v) }
}

#[inline(always)]
pub fn rd16(a: u32) -> u16 {
    // SAFETY: as rd.
    unsafe { (a as *const u16).read_volatile() }
}

#[inline(always)]
pub fn set(a: u32, bits: u32) {
    wr(a, rd(a) | bits);
}

#[inline(always)]
pub fn clr(a: u32, bits: u32) {
    wr(a, rd(a) & !bits);
}

/// GPIO CNF|MODE nibbles.
pub const OUT_PP_2MHZ: u32 = 0x2;
pub const IN_FLOAT: u32 = 0x4;
pub const IN_PULL: u32 = 0x8;
pub const AF_PP_50MHZ: u32 = 0xB;

pub fn pin_mode(port: u32, pin: u32, cfg: u32) {
    let (reg, sh) = if pin < 8 { (port, pin * 4) } else { (port + 4, (pin - 8) * 4) };
    wr(reg, (rd(reg) & !(0xF << sh)) | (cfg << sh));
}

pub fn pin_high(port: u32, pin: u32) {
    wr(port + 0x10, 1 << pin); // BSRR
}

pub fn pin_low(port: u32, pin: u32) {
    wr(port + 0x14, 1 << pin); // BRR
}

/// The core as the bootloader wants it: no SysTick, no NVIC interrupt
/// enabled or pending, our vector table. PRIMASK stays set throughout.
pub fn core_reset(vtor: u32) {
    // SAFETY: masks interrupts; nothing else runs.
    unsafe { core::arch::asm!("cpsid i") };
    wr(SYST_CSR, 0);
    wr(SCB_ICSR, (1 << 25) | (1 << 27)); // PENDSTCLR, PENDSVCLR
    for k in 0..3 {
        wr(NVIC_ICER + 4 * k, !0);
        wr(NVIC_ICPR + 4 * k, !0);
    }
    wr(SCB_VTOR, vtor);
}

/// Wait until `ready` (bounded: about 30-200 ms, whatever the clock).
fn until(ready: impl Fn() -> bool) -> bool {
    let mut n = 0u32;
    while !ready() {
        n += 1;
        if n == 0x4_0000 {
            return false;
        }
    }
    true
}

/// Back to HSI 8 MHz, PLLs and HSE off: a clock that did not come up.
fn hsi_fallback() {
    wr(RCC + rcc::CFGR, rd(RCC + rcc::CFGR) & !3);
    let _ = until(|| (rd(RCC + rcc::CFGR) >> 2) & 3 == 0);
    clr(RCC + rcc::CR, (1 << 24) | (1 << 26) | (1 << 16));
}

/// CMSIS SystemInit and SetSysClock of the Seplos bootloader (0x0800144C,
/// 0x0800132C), skipped when the clock already is that PLL (started
/// through the Seplos bootloader). A missing HSE, or a PLL that does not
/// lock, hangs there in the Seplos bootloader (0x08001372); we fall back
/// to HSI 8 MHz instead and run on (every wait bounded since 1.1.0; the
/// baud rate and the milliseconds are then 6x off, but nothing hangs and
/// the application sets its own clock).
pub fn clocks() {
    let cfgr = rd(RCC + rcc::CFGR);
    if (cfgr >> 2) & 3 == 2 && cfgr & 0x003F_0000 == 0x0011_0000 && rd(RCC + rcc::CFGR2) & 0x0001_0FFF == 0x0001_0814 {
        return;
    }
    // SystemInit (connectivity line).
    set(RCC + rcc::CR, 1);
    wr(RCC + rcc::CFGR, rd(RCC + rcc::CFGR) & 0xF0FF_0000);
    wr(RCC + rcc::CR, rd(RCC + rcc::CR) & 0xFEF6_FFFF);
    clr(RCC + rcc::CR, 1 << 18);
    clr(RCC + rcc::CFGR, 0x007F_0000);
    clr(RCC + rcc::CR, 0x1400_0000);
    wr(RCC + rcc::CIR, 0x00FF_0000);
    wr(RCC + rcc::CFGR2, 0);
    // SetSysClock: HSE.
    set(RCC + rcc::CR, 1 << 16);
    let mut n = 0u32;
    while rd(RCC + rcc::CR) & (1 << 17) == 0 {
        n += 1;
        if n == 0xFFFF {
            clr(RCC + rcc::CR, 1 << 16);
            return; // no HSE: stay on HSI (8 MHz)
        }
    }
    let acr = rd(FLASH + flash::ACR);
    wr(FLASH + flash::ACR, (acr | 0x10) & !3 | 1); // prefetch, 1 wait state
    set(RCC + rcc::CFGR, 0x400); // HCLK /1, PCLK2 /1, PCLK1 /2
    wr(RCC + rcc::CFGR2, (rd(RCC + rcc::CFGR2) & 0xFFFE_F000) | 0x0001_0814);
    set(RCC + rcc::CR, 1 << 26); // PLL2ON
    if !until(|| rd(RCC + rcc::CR) & (1 << 27) != 0) {
        return hsi_fallback();
    }
    wr(RCC + rcc::CFGR, (rd(RCC + rcc::CFGR) & !0x003F_0000) | 0x0011_0000); // PREDIV1, x6
    set(RCC + rcc::CR, 1 << 24); // PLLON
    if !until(|| rd(RCC + rcc::CR) & (1 << 25) != 0) {
        return hsi_fallback();
    }
    wr(RCC + rcc::CFGR, (rd(RCC + rcc::CFGR) & !3) | 2);
    if !until(|| (rd(RCC + rcc::CFGR) >> 2) & 3 == 2) {
        hsi_fallback();
    }
}

/// Start the independent watchdog with its longest period: LSI ~40 kHz
/// /256, reload 0xFFF = 26 s (17-35 s over the LSI's 30-60 kHz). It cannot
/// be stopped until a reset. The bootloader feeds it every millisecond
/// its clock counts ([`Clock::now`]); OpenSeplos reprograms it to ~4 s at
/// its start and feeds it (`platform::boot::start_watchdog`). When to
/// start it: `bootimage::bkp::watchdog_at_start`.
pub fn iwdg_start() {
    wr(IWDG, 0x5555); // PR, RLR writable
    wr(IWDG + 0x04, 6); // /256
    wr(IWDG + 0x08, 0xFFF);
    wr(IWDG, 0xAAAA); // reload
    wr(IWDG, 0xCCCC); // start
}

/// Reload the watchdog (harmless when it was never started).
pub fn iwdg_feed() {
    wr(IWDG, 0xAAAA);
}

/// The outputs as the Seplos bootloader sets them (0x08000B24): every
/// MOSFET gate low, the power hold PE9 high, the start-up inputs floating.
pub fn safe_outputs() {
    set(RCC + rcc::APB2ENR, 0x7D); // AFIO, GPIOA-E
    for pin in [11, 8, 10] {
        pin_mode(GPIOE, pin, IN_FLOAT);
    }
    for (port, pin) in [(GPIOE, 13), (GPIOA, 10), (GPIOA, 11)] {
        pin_low(port, pin);
        pin_mode(port, pin, OUT_PP_2MHZ);
    }
    // SWJ: JTAG off, SWD on (GPIO_Remap_SWJ_JTAGDisable).
    wr(AFIO_MAPR, (rd(AFIO_MAPR) & !(7 << 24)) | (2 << 24));
    for (port, pin) in [(GPIOD, 0), (GPIOB, 11), (GPIOE, 12)] {
        pin_low(port, pin);
        pin_mode(port, pin, OUT_PP_2MHZ);
    }
    pin_high(GPIOE, 9);
    pin_mode(GPIOE, 9, OUT_PP_2MHZ);
    for (port, pin) in [(GPIOD, 11), (GPIOC, 5), (GPIOC, 4)] {
        pin_low(port, pin);
        pin_mode(port, pin, OUT_PP_2MHZ);
    }
}

/// The LED bar off (high), as 0x08000F9C: PE4-PE6 and PC13-PC15 outputs.
pub fn leds() {
    for pin in [4, 5, 6] {
        pin_high(GPIOE, pin);
        pin_mode(GPIOE, pin, OUT_PP_2MHZ);
    }
    wr(GPIOC + 4, 0x2220_0000); // CRH as the Seplos bootloader writes it
    wr(GPIOC + 0x10, 0xE000);
}

/// LED 1 (PE6, the Seplos pattern's bit 0) on or off.
pub fn led(on: bool) {
    if on {
        pin_low(GPIOE, 6)
    } else {
        pin_high(GPIOE, 6)
    }
}

/// Release the power hold: the pack switches the BMS off (as 0x08000390).
/// A BMS still powered from elsewhere stays here, as with the Seplos
/// bootloader: the watchdog, if running, is fed (this is no hang).
pub fn power_off() -> ! {
    pin_low(GPIOE, 9);
    loop {
        iwdg_feed();
    }
}

/// SysTick at 1 kHz with its interrupt enabled (masked by PRIMASK), as the
/// Seplos bootloader leaves it for the application.
pub fn systick_start() {
    wr(SYST_RVR, SYSCLK_HZ / 1000 - 1);
    // SAFETY: the SysTick priority byte of SHPR3.
    unsafe { ((SCB_SHPR3 + 3) as *mut u8).write_volatile(0xF0) };
    wr(SYST_CVR, 0);
    wr(SYST_CSR, 7);
}

/// UART4 at 19200 8N1 on PC10/PC11 (0x08000E10), polled.
pub fn uart4_init() {
    pin_high(GPIOC, 10);
    set(RCC + rcc::APB2ENR, 0x11);
    pin_mode(GPIOC, 10, AF_PP_50MHZ);
    pin_mode(GPIOC, 11, IN_FLOAT);
    set(RCC + rcc::APB1ENR, rcc::APB1_UART4);
    wr(UART4 + usart::CR1, 0);
    wr(UART4 + usart::BRR, (SYSCLK_HZ / 2) / 19_200); // PCLK1 24 MHz: 0x4E2
    wr(UART4 + usart::CR2, 0);
    wr(UART4 + usart::CR3, 0);
    wr(UART4 + usart::CR1, 0x200C); // UE, TE, RE
    let _ = rd(UART4 + usart::SR);
    let _ = rd(UART4 + usart::DR);
}

/// A received byte, if any (overrun, framing and noise errors drop it).
pub fn uart4_rx() -> Option<u8> {
    let sr = rd(UART4 + usart::SR);
    if sr & (usart::SR_RXNE | usart::SR_ORE | usart::SR_FE | usart::SR_NE) == 0 {
        return None;
    }
    let d = rd(UART4 + usart::DR) as u8; // clears the error flags too
    (sr & usart::SR_RXNE != 0 && sr & (usart::SR_FE | usart::SR_NE) == 0).then_some(d)
}

/// Send and wait until the last stop bit is out; then drop what arrived
/// meanwhile (the Seplos bootloader masks RX while it sends).
pub fn uart4_tx(data: &[u8]) {
    for &b in data {
        let mut n = 0u32;
        while rd(UART4 + usart::SR) & usart::SR_TXE == 0 && n < 1_000_000 {
            n += 1;
        }
        wr(UART4 + usart::DR, b as u32);
    }
    uart4_wait_sent();
    while uart4_rx().is_some() {}
}

pub fn uart4_wait_sent() {
    let mut n = 0u32;
    while rd(UART4 + usart::SR) & usart::SR_TC == 0 && n < 1_000_000 {
        n += 1;
    }
}

/// What the Seplos bootloader undoes before it jumps (0x080002D8): UART4's
/// DMA request and the UART off, its DMA channel off, PC10/PC11 pulled
/// down, DMA clocks off; AFIO and PWR clocks on.
pub fn seplos_deinit() {
    clr(UART4 + usart::CR3, 0x80);
    clr(UART4 + usart::CR1, 1 << 13);
    clr(DMA2_CH5_CCR, 1);
    for pin in [10, 11] {
        pin_low(GPIOC, pin);
        pin_mode(GPIOC, pin, IN_PULL);
    }
    clr(RCC + rcc::AHBENR, 3);
    set(RCC + rcc::APB2ENR, 1);
    set(RCC + rcc::APB1ENR, rcc::APB1_PWR);
}

/// Milliseconds from SysTick's COUNTFLAG (call at least once a millisecond
/// for an exact count; flash operations make it late, never early). Each
/// millisecond counted feeds the watchdog: a loop that keeps reading a
/// clock that runs is alive; a stopped SysTick or a loop that never
/// reads it ends in the watchdog's reset.
pub struct Clock {
    ms: u32,
}

impl Clock {
    pub const fn new() -> Clock {
        Clock { ms: 0 }
    }

    pub fn now(&mut self) -> u32 {
        if rd(SYST_CSR) & (1 << 16) != 0 {
            self.ms = self.ms.wrapping_add(1);
            iwdg_feed();
        }
        self.ms
    }
}

/// BKP: clocks on and writes allowed.
pub fn bkp_open() {
    set(RCC + rcc::APB1ENR, rcc::APB1_PWR | rcc::APB1_BKP);
    set(PWR_CR, PWR_CR_DBP);
}

/// BKP writes locked again, its clock off (PWR stays on, as the Seplos
/// bootloader leaves it).
pub fn bkp_close() {
    clr(PWR_CR, PWR_CR_DBP);
    clr(RCC + rcc::APB1ENR, rcc::APB1_BKP);
}

pub fn bkp_read(n: u32) -> u16 {
    rd(bkp::dr(n)) as u16
}

pub fn bkp_write(n: u32, v: u16) {
    wr(bkp::dr(n), v as u32);
}

/// Wait for the flash controller; false after about `ms` milliseconds.
fn flash_wait(ms: u32) -> bool {
    let mut clock = Clock::new();
    let t0 = clock.now();
    while rd(FLASH + flash::SR) & flash::SR_BSY != 0 {
        if clock.now().wrapping_sub(t0) > ms {
            return false;
        }
    }
    true
}

fn flash_unlock() {
    if rd(FLASH + flash::CR) & flash::CR_LOCK != 0 {
        wr(FLASH + flash::KEYR, 0x4567_0123);
        wr(FLASH + flash::KEYR, 0xCDEF_89AB);
    }
}

fn flash_done(ok: bool) -> bool {
    let sr = rd(FLASH + flash::SR);
    wr(FLASH + flash::SR, flash::SR_EOP | flash::SR_PGERR | flash::SR_WRPRTERR);
    wr(FLASH + flash::CR, flash::CR_LOCK);
    ok && sr & (flash::SR_PGERR | flash::SR_WRPRTERR) == 0
}

/// Erase one page (as the Seplos bootloader's FLASH_ErasePage 0x08000830,
/// with a timeout and the result read back).
pub fn flash_erase(page: u32) -> bool {
    if !flash_wait(1000) {
        return false;
    }
    flash_unlock();
    wr(FLASH + flash::SR, flash::SR_EOP | flash::SR_PGERR | flash::SR_WRPRTERR);
    wr(FLASH + flash::CR, flash::CR_PER);
    wr(FLASH + flash::AR, page);
    wr(FLASH + flash::CR, flash::CR_PER | flash::CR_STRT);
    let ok = flash_wait(1000);
    flash_done(ok)
}

/// Program half-words; stops at the first error.
pub fn flash_program(addr: u32, data: &[u8]) -> bool {
    if !flash_wait(1000) {
        return false;
    }
    flash_unlock();
    wr(FLASH + flash::SR, flash::SR_EOP | flash::SR_PGERR | flash::SR_WRPRTERR);
    wr(FLASH + flash::CR, flash::CR_PG);
    let mut ok = true;
    let mut a = addr;
    for hw in data.chunks_exact(2) {
        // SAFETY: a half-word of the on-chip flash, PG set.
        unsafe { (a as *mut u16).write_volatile(u16::from_le_bytes([hw[0], hw[1]])) };
        ok = flash_wait(10) && rd(FLASH + flash::SR) & (flash::SR_PGERR | flash::SR_WRPRTERR) == 0;
        if !ok {
            break;
        }
        a += 2;
    }
    flash_done(ok)
}

/// The chip's flash for `bootimage::session`.
pub struct ChipFlash;

impl bootimage::session::Flash for ChipFlash {
    fn bytes(&self, addr: u32, len: usize) -> &[u8] {
        // SAFETY: memory-mapped flash; the session asks only for flash addresses.
        unsafe { core::slice::from_raw_parts(addr as *const u8, len) }
    }

    fn erase(&mut self, page: u32) -> bool {
        flash_erase(page)
    }

    fn program(&mut self, addr: u32, data: &[u8]) -> bool {
        flash_program(addr, data)
    }
}

/// Request a system reset.
pub fn system_reset() -> ! {
    // SAFETY: data and instruction barriers around the AIRCR write.
    unsafe { core::arch::asm!("dsb") };
    wr(SCB_AIRCR, 0x05FA_0004);
    unsafe { core::arch::asm!("dsb") };
    loop {
        core::hint::spin_loop();
    }
}

/// Start an image: MSP from its vector table, then its reset handler.
/// `pop16`: pop 16 bytes from the new stack first, as the Seplos jump does
/// (0x08000D00: the application's contract).
///
/// # Safety
/// `base` holds a checked vector table; PRIMASK is set.
pub unsafe fn jump(base: u32, pop16: bool) -> ! {
    let sp = rd(base);
    let pc = rd(base + 4);
    if pop16 {
        // SAFETY: the caller checked the image.
        unsafe {
            core::arch::asm!(
                "msr msp, r0",
                "ldmia sp!, {{r4, r5, r6, lr}}",
                "bx r1",
                in("r0") sp,
                in("r1") pc,
                options(noreturn),
            )
        }
    } else {
        // SAFETY: as above.
        unsafe {
            core::arch::asm!(
                "msr msp, r0",
                "bx r1",
                in("r0") sp,
                in("r1") pc,
                options(noreturn),
            )
        }
    }
}
