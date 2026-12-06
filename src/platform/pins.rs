//! The board's GPIO pins by function (CLAUDE.md "Hardware"), and direct
//! register access (pac, not embassy's GPIO driver) for the code that must
//! not go through embassy: the short-circuit interrupt, the 1 ms
//! over-current check, the 100 ms MOSFET drive, power-off with the
//! interrupts masked, the crash handler. As C: BSRR sets and BRR clears
//! pins atomically, IDR reads them whatever their mode. `main.rs` sets the
//! modes (C gpio init 0x0800F664 / 0x0800F6E6).
//!
//! Set up through embassy in `main.rs`, not in this table: the BLE
//! module's RESET (PB12), function key (PC6) and sleep input (PD14) and
//! its unread status outputs (PB13, PD15); the AFE's VPRO (PC3) and
//! control line (PC0); the parallel address chain (PD3 upstream, PD4
//! downstream).

#[cfg(feature = "hal")]
use embassy_stm32::pac::{self, gpio::regs};

/// A GPIO port.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Port {
    A,
    B,
    C,
    D,
    E,
}

impl Port {
    /// Its register block (folds to a constant: the pins are constants).
    #[cfg(feature = "hal")]
    #[inline(always)]
    fn regs(self) -> pac::gpio::Gpio {
        match self {
            Port::A => pac::GPIOA,
            Port::B => pac::GPIOB,
            Port::C => pac::GPIOC,
            Port::D => pac::GPIOD,
            Port::E => pac::GPIOE,
        }
    }

    /// The pins in `mask` high (BSRR).
    #[cfg(feature = "hal")]
    #[inline(always)]
    pub fn set_high(self, mask: u32) {
        self.regs().bsrr().write_value(regs::Bsrr(mask))
    }

    /// The pins in `mask` low (BRR).
    #[cfg(feature = "hal")]
    #[inline(always)]
    pub fn set_low(self, mask: u32) {
        self.regs().brr().write_value(regs::Brr(mask))
    }

    /// The input levels (IDR), bit n = pin n.
    #[cfg(feature = "hal")]
    #[inline(always)]
    pub fn read(self) -> u32 {
        self.regs().idr().read().0
    }
}

/// A pin: its port and number.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Pin {
    pub port: Port,
    pub n: u8,
}

impl Pin {
    pub const fn new(port: Port, n: u8) -> Self {
        Self { port, n }
    }

    /// The pin's bit in its port's registers.
    pub const fn mask(self) -> u32 {
        1 << self.n
    }

    #[cfg(feature = "hal")]
    #[inline(always)]
    pub fn set(self, high: bool) {
        if high {
            self.port.set_high(self.mask())
        } else {
            self.port.set_low(self.mask())
        }
    }

    #[cfg(feature = "hal")]
    #[inline(always)]
    pub fn set_low(self) {
        self.port.set_low(self.mask())
    }

    #[cfg(feature = "hal")]
    #[inline(always)]
    pub fn set_high(self) {
        self.port.set_high(self.mask())
    }

    #[cfg(feature = "hal")]
    #[inline(always)]
    pub fn is_high(self) -> bool {
        self.port.read() & self.mask() != 0
    }
}

// MOSFET gates and their companions (`outputs::mosfet_drive`, C 0x0801058C).
/// The discharge MOSFET (high = on).
pub const DISCHARGE_FET: Pin = Pin::new(Port::A, 10);
/// The charge MOSFET.
pub const CHARGE_FET: Pin = Pin::new(Port::A, 11);
/// The precharge MOSFET.
pub const PRECHARGE_FET: Pin = Pin::new(Port::D, 0);
/// High while a precharge runs.
pub const PRECHARGING: Pin = Pin::new(Port::B, 11);
/// The heater (or cooling) MOSFET.
pub const HEATER_FET: Pin = Pin::new(Port::E, 12);
/// The current limiter MOSFET.
pub const LIMITER_FET: Pin = Pin::new(Port::E, 13);

// Power.
/// Keeps the board powered while high (`power::shutdown`).
pub const POWER_HOLD: Pin = Pin::new(Port::E, 9);
/// The power button (low = pressed, `power::key`).
pub const POWER_BUTTON: Pin = Pin::new(Port::E, 8);
/// The external switch (high = switched off, `power::key`).
pub const EXTERNAL_SWITCH: Pin = Pin::new(Port::E, 10);
/// The activation input (low = active): C counts it as a power-on source
/// like the button (`power::key`) and powers off only once it is released
/// (`power::shutdown`). The Seplos spec's "charging activation": on the
/// development pack it is low while something holds voltage on the output
/// terminals and went high only when the inverter's DC bus fell below the
/// pack with the FETs open (inferred from the logs, TODO.md "PE11").
pub const ACTIVATION: Pin = Pin::new(Port::E, 11);

// Inputs.
/// The short-circuit comparator, EXTI line 9 (`outputs::mosfet_drive`).
pub const SHORT_CIRCUIT: Pin = Pin::new(Port::A, 9);
/// The aerosol dry contact on RS485-2 when that port is not the display
/// bus (`protection::aerosol`).
pub const AEROSOL_CONTACT: Pin = Pin::new(Port::A, 3);

// Outputs (`outputs::alarm_outputs`).
/// High while a failure is set (rt+0x69).
pub const ALARM_OUTPUT: Pin = Pin::new(Port::D, 11);
/// High while a MOSFET is forced off.
pub const FAULT_OUTPUT: Pin = Pin::new(Port::C, 4);
pub const BUZZER: Pin = Pin::new(Port::C, 5);

/// The LED bar, active low, in `outputs::led::set`'s bit order (bit 0
/// first).
pub const LEDS: [Pin; 6] = [
    Pin::new(Port::E, 6),
    Pin::new(Port::C, 13),
    Pin::new(Port::C, 14),
    Pin::new(Port::C, 15),
    Pin::new(Port::E, 5),
    Pin::new(Port::E, 4),
];
/// The LED bar's pins on port E and on port C, to switch them in one write
/// each.
pub const LEDS_PORT_E: u32 = LEDS[0].mask() | LEDS[4].mask() | LEDS[5].mask();
pub const LEDS_PORT_C: u32 = LEDS[1].mask() | LEDS[2].mask() | LEDS[3].mask();
const _: () = assert!(LEDS_PORT_E == 0x70 && LEDS_PORT_C == 0xE000);
