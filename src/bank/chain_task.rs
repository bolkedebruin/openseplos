//! The chain driver (hal): `bank::chain` on PD3-PD6, stepped from TIM2's
//! 1 ms update interrupt (C runs its chain state machine 0x08010A18 from its
//! 1 ms tick too), so a busy executor never delays a sample. Bank mode only
//! (`main`); with bank mode off nothing here runs and the pins stay as C
//! sets them.
//!
//! - PD5/PD6: floating inputs, as C 0x0801A1E8 (the board pulls them up;
//!   C reads them floating).
//! - PD3/PD4: released = input with pull-up (as C and `main`), pulled =
//!   open-drain output low (C's GPIO_Mode_Out_OD, 0x08010910); never driven
//!   high. Switched without a glitch: to pull, open-drain output first (ODR
//!   still 1: high impedance), then ODR 0; to release, ODR 1 first, then
//!   input with pull-up.
//! - TIM2 (unused otherwise; embassy's time driver is TIM4): 1 MHz, an
//!   update every 1000 counts, at the lowest interrupt priority (it only
//!   has to pre-empt the tasks).
//!
//! The result is in `bank::chain::CHAIN` (`chain::info()`); changes are
//! logged at most every 5 s. Writes no shared runtime state.

use core::sync::atomic::{AtomicPtr, Ordering};

use embassy_stm32::gpio::Flex;
use embassy_stm32::interrupt::{self, typelevel, InterruptExt, Priority};
use embassy_stm32::pac::{
    self,
    gpio::vals::{CnfIn, CnfOut, Mode},
};
use embassy_stm32::peripherals::{PD5, PD6, TIM2};
use embassy_stm32::Peri;
use static_cell::StaticCell;

use super::chain::{self, Chain, Drive, Pins};
use super::reached;

/// At most one chain log line per this (ms): a flapping chain must not
/// push the lines that explain a crash out of the 4 KB log.
const LOG_GAP: u32 = 5000;

struct Driver {
    chain: Chain,
    drive: Drive,
    published: u32,
    logged: u32,
    log_at: u32,
}

/// The interrupt's state: set up once by `start`, then touched by the
/// interrupt only (through `ACTIVE`).
static DRIVER: StaticCell<Driver> = StaticCell::new();
static ACTIVE: AtomicPtr<Driver> = AtomicPtr::new(core::ptr::null_mut());

fn now_ms() -> u32 {
    embassy_time::Instant::now().as_millis() as u32
}

/// Start the driver: PD3/PD4 as `main` set them (inputs with pull-up),
/// PD5/PD6 and TIM2 taken here. The interrupt must be bound to
/// [`ChainIrq`].
pub fn start(pd3: Flex<'static>, pd4: Flex<'static>, _pd5: Peri<'static, PD5>, _pd6: Peri<'static, PD6>, _tim: Peri<'static, TIM2>) {
    // The pins are driven through the registers from here on; dropping
    // the Flex would disconnect them.
    core::mem::forget(pd3);
    core::mem::forget(pd4);
    critical_section::with(|_| {
        pac::GPIOD.cr(0).modify(|w| {
            for n in [5, 6] {
                w.set_mode(n, Mode::INPUT);
                w.set_cnf_in(n, CnfIn::FLOATING);
            }
        })
    });
    let now = now_ms();
    let d = DRIVER.init(Driver {
        chain: Chain::new(now),
        drive: Drive::default(),
        published: u32::MAX,
        logged: u32::MAX,
        log_at: now,
    });
    ACTIVE.store(d, Ordering::Release);

    embassy_stm32::rcc::enable_and_reset::<TIM2>();
    let t = pac::TIM2;
    t.psc().write_value((embassy_stm32::rcc::frequency::<TIM2>().0 / 1_000_000 - 1) as u16);
    t.arr().write(|w| w.set_arr(999));
    t.egr().write(|w| w.set_ug(true));
    t.sr().write_value(Default::default());
    t.dier().write(|w| w.set_uie(true));
    t.cr1().write(|w| w.set_cen(true));
    interrupt::TIM2.set_priority(Priority::P15);
    unsafe { interrupt::TIM2.enable() };
    defmt::info!("Chain: PD3-PD6 driver on TIM2 (bank mode)");
}

/// Pull line PDn low, or release it (see the module docs for the order).
/// In a critical section: the tasks' read-modify-writes of GPIOD's CRL
/// (embassy's, in critical sections too) and ours never interleave.
#[inline(never)]
fn set_line(n: usize, low: bool) {
    let g = pac::GPIOD;
    critical_section::with(|_| {
        if low {
            g.cr(0).modify(|w| {
                w.set_mode(n, Mode::OUTPUT2MHZ);
                w.set_cnf_out(n, CnfOut::OPEN_DRAIN);
            });
            g.bsrr().write(|w| w.set_br(n, true));
        } else {
            g.bsrr().write(|w| w.set_bs(n, true));
            g.cr(0).modify(|w| {
                w.set_mode(n, Mode::INPUT);
                w.set_cnf_in(n, CnfIn::PULL);
            });
        }
    });
}

/// TIM2's update interrupt: one sample of the chain.
pub struct ChainIrq;

impl typelevel::Handler<typelevel::TIM2> for ChainIrq {
    unsafe fn on_interrupt() {
        pac::TIM2.sr().write_value(Default::default());
        let now = now_ms();
        let idr = pac::GPIOD.idr().read().0;
        let pins = Pins {
            above: idr & 1 << 6 == 0,
            below: idr & 1 << 5 == 0,
            up: idr & 1 << 3 == 0,
            down: idr & 1 << 4 == 0,
        };
        let p = ACTIVE.load(Ordering::Acquire);
        if p.is_null() {
            return;
        }
        // SAFETY: only this interrupt uses the driver once `start` set it.
        let d = unsafe { &mut *p };
        let drive = d.chain.step(now, pins);
        if drive.up != d.drive.up {
            set_line(3, drive.up);
        }
        if drive.down != d.drive.down {
            set_line(4, drive.down);
        }
        d.drive = drive;
        let info = d.chain.info();
        let bits = info.to_bits();
        if bits != d.published {
            chain::publish(info);
            d.published = bits;
        }
        if bits != d.logged && reached(now, d.log_at) {
            // pos/count 0: unknown; flags bit 0 above, 1 below, 2 top.
            defmt::info!(
                "Chain: {} pos {=u8} count {=u8} flags {=u8:#05b}",
                info.status,
                (bits >> 8) as u8,
                (bits >> 16) as u8,
                (bits & 7) as u8
            );
            d.logged = bits;
            d.log_at = now.wrapping_add(LOG_GAP);
        }
    }
}
