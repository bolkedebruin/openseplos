//! Named bits of the runtime status and flag bytes.
//!
//! The alarm code (`crate::alarms`) sets the status bits, and the reporting
//! code (CAN, Modbus coils 0x1200, the LEDs) reads them. The names follow
//! BMS-Studio's coil names (`ProtocolRtu.dat` table PIC). "Alarm" is
//! BMS-Studio's warning level: the BMS reports it and takes no action. A
//! "protection" switches a MOSFET off. A "failure" is a hardware fault.
//! The enable switches in the config (cfg+0xD4..0xDD) are in
//! `config::switches`.
//!
//! Byte offsets (`config::offsets::rt`) and fields (`BmsRuntimeState`,
//! `config/types.rs`):
//!
//! | Offset | `rt::` | Field | Module here |
//! |---|---|---|---|
//! | 0x60 | `STATE` | `pack_state` | [`state`] (one value at a time) |
//! | 0x61 | `VOLTAGE` | `voltage_flags` | [`voltage`] |
//! | 0x62 | `TEMPERATURE` | `temperature_flags` | [`temperature`] |
//! | 0x63 | `AMBIENT` | `ambient_flags` | [`ambient`] |
//! | 0x64-0x65 | `CURRENT` | `current_flags` (u16) | [`current`] |
//! | 0x66 | `SOC_BALANCE` | `soc_balance_flags` | [`soc_balance`] |
//! | 0x67 | `MOSFET` | `mosfet_flags` | [`mosfet`] |
//! | 0x68 | `BALANCE` | `balance_flags` | [`balance`] |
//! | 0x69 | `FAILURE` | `failure_flags` | [`failure`] |
//! | 0x6A | `REQUEST` | `request_flags` | [`request`] |
//! | 0x6B | `COOLING` | `cooling_flags` | [`cooling`] |
//! | 0x6F | `DIRECTION` | `direction_flags` | [`direction`] |
//! | 0x8D | `CURRENT_FLOW` | `current_flow` | [`current_flow`] |
//! | 0xDC | `TASK_FLAGS` | `task_flags` | [`task`] |
//! | 0xDD | `MISC_FLAGS` | `misc_flags` | [`misc`] |
//! | 0xDE | `SHUTDOWN` | `shutdown_flags` | [`shutdown`] |

/// Set or clear named bits of a status byte in place, as the alarm code
/// does: `r.rt.voltage_flags.set_bits(voltage::CELL_LOW, true)`. (The u16
/// `current_flags` is packed at an odd offset, so no reference to it: it
/// takes `|=` and `&= !` instead.)
pub trait SetBits {
    /// Set (`on`) or clear the bits `mask`; the others stay.
    fn set_bits(&mut self, mask: Self, on: bool);
}

impl SetBits for u8 {
    #[inline]
    fn set_bits(&mut self, mask: u8, on: bool) {
        if on {
            *self |= mask;
        } else {
            *self &= !mask;
        }
    }
}

/// runtime+0x60: what the pack is doing. One value at a time (Modbus coils
/// 0x1240.. show the bits; `protection::faults::update_charge_state`).
pub mod state {
    pub const DISCHARGING: u8 = 0x01;
    pub const CHARGING: u8 = 0x02;
    /// "Standby mode".
    pub const IDLE: u8 = 0x10;
    /// "Turn off": both MOSFETs forced off.
    pub const SHUTDOWN: u8 = 0x20;
    /// Current flows: charging or discharging.
    pub const ACTIVE: u8 = DISCHARGING | CHARGING;
    /// The six states BMS-Studio shows (bits 2/3 are "Floating charge" and
    /// "Full charge", which C V1.43l does not set).
    pub const ALL: u8 = 0x3F;
}

/// runtime+0x61: cell and pack voltage.
pub mod voltage {
    pub const CELL_HIGH: u8 = 1 << 0;
    pub const CELL_OVER_VOLTAGE: u8 = 1 << 1;
    pub const CELL_LOW: u8 = 1 << 2;
    pub const CELL_UNDER_VOLTAGE: u8 = 1 << 3;
    pub const PACK_HIGH: u8 = 1 << 4;
    pub const PACK_OVER_VOLTAGE: u8 = 1 << 5;
    pub const PACK_LOW: u8 = 1 << 6;
    pub const PACK_UNDER_VOLTAGE: u8 = 1 << 7;
}

/// runtime+0x62: cell temperature, with separate limits for charge and
/// discharge.
pub mod temperature {
    pub const CHARGE_HIGH: u8 = 1 << 0;
    pub const CHARGE_OVER_TEMPERATURE: u8 = 1 << 1;
    pub const CHARGE_LOW: u8 = 1 << 2;
    pub const CHARGE_UNDER_TEMPERATURE: u8 = 1 << 3;
    pub const DISCHARGE_HIGH: u8 = 1 << 4;
    pub const DISCHARGE_OVER_TEMPERATURE: u8 = 1 << 5;
    pub const DISCHARGE_LOW: u8 = 1 << 6;
    pub const DISCHARGE_UNDER_TEMPERATURE: u8 = 1 << 7;
    /// The four charge-side bits.
    pub const CHARGE_SIDE: u8 = CHARGE_HIGH | CHARGE_OVER_TEMPERATURE | CHARGE_LOW | CHARGE_UNDER_TEMPERATURE;
    /// The four discharge-side bits.
    pub const DISCHARGE_SIDE: u8 =
        DISCHARGE_HIGH | DISCHARGE_OVER_TEMPERATURE | DISCHARGE_LOW | DISCHARGE_UNDER_TEMPERATURE;
}

/// runtime+0x63: ambient and MOSFET (power board) temperature, and cell
/// heating.
pub mod ambient {
    pub const AMBIENT_HIGH: u8 = 1 << 0;
    pub const AMBIENT_OVER_TEMPERATURE: u8 = 1 << 1;
    pub const AMBIENT_LOW: u8 = 1 << 2;
    pub const AMBIENT_UNDER_TEMPERATURE: u8 = 1 << 3;
    pub const MOSFET_HIGH: u8 = 1 << 4;
    pub const MOSFET_OVER_TEMPERATURE: u8 = 1 << 5;
    /// The cell heater is on (low temperature).
    pub const HEATING: u8 = 1 << 6;
    /// The six alarm and protection bits (not `HEATING`).
    pub const ALARMS: u8 = AMBIENT_HIGH
        | AMBIENT_OVER_TEMPERATURE
        | AMBIENT_LOW
        | AMBIENT_UNDER_TEMPERATURE
        | MOSFET_HIGH
        | MOSFET_OVER_TEMPERATURE;
}

/// runtime+0x64..0x65 (one u16): current. The "secondary" protections are
/// the fast hardware-level over-current trips. A "lock" stays set after
/// repeated trips until a current in the other direction releases it.
pub mod current {
    pub const CHARGE_HIGH: u16 = 1 << 0;
    pub const CHARGE_OVER_CURRENT: u16 = 1 << 1;
    pub const CHARGE_OVER_CURRENT_SECONDARY: u16 = 1 << 2;
    pub const DISCHARGE_HIGH: u16 = 1 << 3;
    pub const DISCHARGE_OVER_CURRENT: u16 = 1 << 4;
    pub const DISCHARGE_OVER_CURRENT_SECONDARY: u16 = 1 << 5;
    pub const SHORT_CIRCUIT: u16 = 1 << 6;
    pub const SHORT_CIRCUIT_LOCK: u16 = 1 << 8;
    /// BMS-Studio: "inverse current protection".
    pub const REVERSE_CURRENT: u16 = 1 << 9;
    pub const CHARGE_OVER_CURRENT_SECONDARY_LOCK: u16 = 1 << 10;
    pub const DISCHARGE_OVER_CURRENT_SECONDARY_LOCK: u16 = 1 << 11;
    /// BMS-Studio: "zero point uncalibrated". C itself sets and clears bit 13
    /// (0x65 bit5) around the zero-current calibration (`config/apply.rs`,
    /// Modbus 0x150D), not this bit; which one BMS-Studio means is not
    /// verified.
    pub const ZERO_POINT_UNCALIBRATED: u16 = 1 << 14;
    /// The float charge lock: charging at a high pack or cell voltage with
    /// almost no current (cfg+0xD9 bit4, cfg+0x50..0x54; `alarms::current`).
    /// BMS-Studio: "Reservation".
    pub const FLOAT_LOCK: u16 = 1 << 12;
    /// What C sets (0x65 bit5, BMS-Studio "Reservation"): the zero current
    /// is not calibrated, from cfg+0xD9 bit5 clear (`config/apply.rs`);
    /// cleared by the zero calibration (Modbus 0x150D).
    pub const ZERO_NOT_CALIBRATED: u16 = 1 << 13;

    /// Every discharge-side protection, as C groups them for CAN (mask
    /// 0x0B70, C 0x0800C2EA).
    pub const DISCHARGE_PROTECTIONS: u16 = DISCHARGE_OVER_CURRENT
        | DISCHARGE_OVER_CURRENT_SECONDARY
        | SHORT_CIRCUIT
        | SHORT_CIRCUIT_LOCK
        | REVERSE_CURRENT
        | DISCHARGE_OVER_CURRENT_SECONDARY_LOCK;

    /// Every charge-side protection, as C groups them for CAN (mask 0x0406).
    pub const CHARGE_PROTECTIONS: u16 =
        CHARGE_OVER_CURRENT | CHARGE_OVER_CURRENT_SECONDARY | CHARGE_OVER_CURRENT_SECONDARY_LOCK;
}

/// runtime+0x66: SOC and cell balance.
pub mod soc_balance {
    /// C's coulomb counter sets it when an OV protection forces the SOC to
    /// 100 % (0x0800EFE2); a discharge current or an SOC below cfg+0xA6
    /// clears it. Rust never sets it (IMPROVEMENTS 21).
    pub const SOC_FORCED_FULL: u8 = 1 << 0;
    /// Presumably the counterpart of `SOC_FORCED_FULL` for a UV protection:
    /// a charge current clears it, but nothing in C V1.43l sets it.
    pub const SOC_FORCED_EMPTY: u8 = 1 << 1;
    pub const SOC_LOW: u8 = 1 << 2;
    pub const SOC_LOW_PROTECTION: u8 = 1 << 3;
    /// Difference between the highest and the lowest cell above the alarm
    /// limit.
    pub const CELL_DIFFERENCE_HIGH: u8 = 1 << 4;
    /// An OV protection came on; cleared once the SOC is below cfg+0xA6
    /// (`alarms::current`, C 0x0800F294). BMS-Studio: "Reservation".
    pub const OVER_VOLTAGE_SEEN: u8 = 1 << 5;
}

/// runtime+0x67: MOSFET control. Bits 0-3 are the MOSFETs that should be on
/// (`mosfet_drive.rs`), bits 4/5 what the protection forces off.
pub mod mosfet {
    /// "Discharge FET on" (PA10, with the precharge PD0).
    pub const DISCHARGE_FET: u8 = 1 << 0;
    /// "Charge FET on" (PA11).
    pub const CHARGE_FET: u8 = 1 << 1;
    /// "Current limiting FET on" (PE13).
    pub const LIMITER_FET: u8 = 1 << 2;
    /// "Temp. regulate FET on" (PE12): the cell heater, or the cooling.
    pub const HEATER_FET: u8 = 1 << 3;
    /// All four MOSFETs.
    pub const FETS: u8 = DISCHARGE_FET | CHARGE_FET | LIMITER_FET | HEATER_FET;
    /// A charge-side fault forces the charge MOSFET off.
    pub const CHARGE_FORCED_OFF: u8 = 1 << 4;
    /// A discharge-side fault forces the discharge MOSFET off.
    pub const DISCHARGE_FORCED_OFF: u8 = 1 << 5;
    /// The start-up window is over (`power/key.rs`).
    pub const STARTUP_COMPLETE: u8 = 1 << 6;
    /// Bit 7: with parallel role 1 (rt+0x71) it keeps the external switch
    /// from asking to switch off (C 0x0800E854). Not set by OpenSeplos (one
    /// pack); what sets it in C was not traced.
    pub const PARALLEL_BIT7: u8 = 1 << 7;
}

/// runtime+0x68: balancing (`balance.rs`, C 0x08016008; coils 0x1280..).
pub mod balance {
    /// "Equilibrium module to open": balancing now.
    pub const BALANCING: u8 = 1 << 0;
    /// "Static equilibrium indicate": balancing while not charging.
    pub const STATIC: u8 = 1 << 1;
    /// "Static equilibrium overtime": static balancing ran for rt+0x7D ticks.
    pub const STATIC_TIMEOUT: u8 = 1 << 2;
    /// "Equalization temperature limit": ambient outside the balancing window.
    pub const TEMPERATURE_LIMIT: u8 = 1 << 3;
    /// Cell spread above cfg+0xA2 with candidates (BMS-Studio "Reservation").
    pub const SPREAD_HIGH: u8 = 1 << 5;
}

/// runtime+0x69: hardware failures.
pub mod failure {
    pub const NTC: u8 = 1 << 0;
    pub const AFE: u8 = 1 << 1;
    pub const CHARGE_MOSFET: u8 = 1 << 2;
    pub const DISCHARGE_MOSFET: u8 = 1 << 3;
    /// The cell difference passed the failure limit.
    pub const CELL_DIFFERENCE: u8 = 1 << 4;
    /// A cell sense wire is broken.
    pub const WIRE_BREAK: u8 = 1 << 5;
    pub const KEY: u8 = 1 << 6;
    /// The aerosol (fire suppression) contact is active.
    pub const AEROSOL: u8 = 1 << 7;
}

/// runtime+0xDE: shutdown and one-shot requests.
pub mod shutdown {
    pub const SHUTDOWN: u8 = 1 << 0;
    pub const DEEP_SLEEP: u8 = 1 << 1;
    /// The external switch asks to switch off (cfg+0xDA bit2 "External
    /// switch control", `power::key`, C 0x0800E7E0): the pack switches off
    /// when not charging, and powers off if PE10 is still high.
    pub const EXTERNAL_SWITCH_OFF: u8 = 1 << 2;
    /// One buzzer beep.
    pub const BEEP: u8 = 1 << 3;
    /// Cells-full latch: a cell reached the end of the charge curve, so
    /// charging stops (`cells_full.rs`).
    pub const CELLS_FULL: u8 = 1 << 4;
}

/// runtime+0x6A: commands from Modbus (0x1510-0x151A, 0x1517, 0x1504).
/// The MOSFET test commands hold for 300 s and then clear themselves
/// (`mosfet_drive::force_off_timers`).
pub mod request {
    /// Power off (0x1517 "System Power Off"), consumed by
    /// `protection::faults::emergency_shutdown_check`.
    pub const POWER_OFF: u8 = 1 << 0;
    /// Discharge MOSFET off for 300 s (0x1510 "Discharging FETs Off").
    pub const DISCHARGE_FETS_OFF: u8 = 1 << 1;
    /// Charge and current-limit MOSFETs off for 300 s (0x1511 "Charging
    /// FETs Off").
    pub const CHARGE_FETS_OFF: u8 = 1 << 2;
    /// Current limiter bypassed for one tick (0x1512 "Current Limit FETs
    /// Off").
    pub const LIMITER_OFF: u8 = 1 << 3;
    /// History timed recording active (0x1504, `history.rs`).
    pub const TIMED_RECORDING: u8 = 1 << 4;
    /// Heater MOSFET on for 300 s (0x1514 "Heater FETs On").
    pub const HEATER_ON: u8 = 1 << 5;
    /// 0x1513 "Precharging FETs On". C V1.43l sets it but nothing reads it.
    pub const PRECHARGE_ON: u8 = 1 << 6;
    /// 0x1515 "Charging FETs On" (which also clears `CHARGE_FETS_OFF`). C
    /// V1.43l sets it but nothing reads it.
    pub const CHARGE_FETS_ON: u8 = 1 << 7;
}

/// runtime+0x6B: heat dissipation (`alarms::temperature`, C 0x0800E180).
pub mod cooling {
    /// The highest cell temperature is above cfg+0x98 (cleared below
    /// cfg+0x96), with cfg+0xD7 bit1 "Heat dissipation turned on" and no
    /// low-voltage bit. Turns on the "Temp. regulate" FET.
    pub const ON: u8 = 1 << 0;
}

/// runtime+0x8D: current flowing, from the filtered current (`current.rs`,
/// C 0x0800AAAC): set after 10 ticks beyond 0.20 A, cleared within 0.15 A.
pub mod current_flow {
    pub const DISCHARGING: u8 = 1 << 0;
    pub const CHARGING: u8 = 1 << 1;
    pub const ANY: u8 = DISCHARGING | CHARGING;
}

/// runtime+0xDC: C's task flags. Rust keeps the ones other code reads.
pub mod task {
    /// Re-estimate the SOC from the cell voltage (C sets it with the factory
    /// defaults, 0x080145FE / 0x08014670; 0x0800D83C clears it and runs
    /// 0x08010DE0). FC10 0x1300 answers exception 06 while it is set.
    pub const RELOAD_SOC: u8 = 1 << 3;
    /// The AFE did not answer ten times in a row (C 0x0800877A); failure
    /// 0x69 bit1 follows (`alarms::current`).
    pub const AFE_FAULT: u8 = 1 << 4;
}

/// runtime+0xDD: assorted flags.
pub mod misc {
    /// LEDs: write the pins at the next blink step (`led.rs`).
    pub const LED_REFRESH: u8 = 1 << 2;
    /// A button was held at power-up (`power/key.rs`).
    pub const KEY_AT_STARTUP: u8 = 1 << 3;
    /// High-voltage alarm latch (`alarms::voltage`, C 0x0800CEB0).
    pub const HIGH_VOLTAGE_LATCH: u8 = 1 << 4;
    /// Over-voltage protection latch.
    pub const OVER_VOLTAGE_LATCH: u8 = 1 << 5;
    /// Aerosol level from the bus (Modbus 0x151C, `aerosol.rs`).
    pub const BUS_LEVEL: u8 = 1 << 6;
    /// `BUS_LEVEL` was updated.
    pub const BUS_UPDATED: u8 = 1 << 7;
}

/// runtime+0x6F: which way the current flows, debounced
/// (`protection::faults::update_current_direction`). A current in one direction
/// releases the protections of the other.
pub mod direction {
    /// Discharge current below -1 A for 1 s.
    pub const DISCHARGE: u8 = 1 << 0;
    /// Charge current above +1 A for 1 s.
    pub const CHARGE: u8 = 1 << 1;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn set_bits_touches_only_the_mask() {
        let mut b = voltage::CELL_HIGH | voltage::PACK_OVER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE;
        b.set_bits(voltage::CELL_LOW | voltage::PACK_LOW, true);
        assert_eq!(b, 0b1110_0101);
        b.set_bits(voltage::CELL_HIGH | voltage::PACK_LOW, false);
        assert_eq!(b, 0b1010_0100);
        b.set_bits(voltage::CELL_LOW, true); // already set
        assert_eq!(b, 0b1010_0100);
    }
}
