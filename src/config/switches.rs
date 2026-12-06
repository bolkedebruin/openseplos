//! Named bits of the config enable switches (cfg+0xD4..0xDD).
//!
//! One module per switch byte, named like its `config::offsets::cfg`
//! constant (`cfg::VOLTAGE_SWITCHES` -> [`voltage`]). The names follow
//! BMS-Studio's captions (`ProtocolRtu.dat` table SFA, Modbus coils
//! 0x1400.., byte n = cfg+0xD4+n). Where a switch byte enables the alarms of
//! a status byte, it does so bit for bit, and the names are those of
//! `status_bits` (cfg+0xD4 bit2 enables rt+0x61 bit2, both `CELL_LOW`).
//!
//! Bits BMS-Studio calls "Reservation" but C V1.43l uses are named after
//! what C does with them.

/// cfg+0xD4: the voltage alarms and protections, bit for bit
/// `status_bits::voltage` (rt+0x61).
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

/// cfg+0xD5: the cell temperature alarms and protections, bit for bit
/// `status_bits::temperature` (rt+0x62).
pub mod cell_temp {
    pub const CHARGE_HIGH: u8 = 1 << 0;
    pub const CHARGE_OVER_TEMPERATURE: u8 = 1 << 1;
    pub const CHARGE_LOW: u8 = 1 << 2;
    pub const CHARGE_UNDER_TEMPERATURE: u8 = 1 << 3;
    pub const DISCHARGE_HIGH: u8 = 1 << 4;
    pub const DISCHARGE_OVER_TEMPERATURE: u8 = 1 << 5;
    pub const DISCHARGE_LOW: u8 = 1 << 6;
    pub const DISCHARGE_UNDER_TEMPERATURE: u8 = 1 << 7;
}

/// cfg+0xD6: the ambient and power (MOSFET) temperature alarms and
/// protections and the cell heating, bit for bit `status_bits::ambient`
/// (rt+0x63).
pub mod ambient_temp {
    pub const AMBIENT_HIGH: u8 = 1 << 0;
    pub const AMBIENT_OVER_TEMPERATURE: u8 = 1 << 1;
    pub const AMBIENT_LOW: u8 = 1 << 2;
    pub const AMBIENT_UNDER_TEMPERATURE: u8 = 1 << 3;
    pub const MOSFET_HIGH: u8 = 1 << 4;
    pub const MOSFET_OVER_TEMPERATURE: u8 = 1 << 5;
    /// "Cell temperature low heating".
    pub const HEATING: u8 = 1 << 6;
    /// "Cell voltage fault" (not shown by BMS-Studio; not traced in C).
    pub const CELL_VOLTAGE_FAULT: u8 = 1 << 7;
}

/// cfg+0xD7.
pub mod extra {
    /// "Heat dissipation turned on": `status_bits::cooling::ON`.
    pub const HEAT_DISSIPATION: u8 = 1 << 1;
    /// "CapLeds idle display": the capacity LEDs stay lit at rest (`led.rs`).
    pub const CAP_LEDS_IDLE: u8 = 1 << 2;
}

/// cfg+0xD8: the current alarms and protections, bit for bit the low byte
/// of `status_bits::current` (rt+0x64).
pub mod current {
    /// "Charge current alarm".
    pub const CHARGE_HIGH: u8 = 1 << 0;
    pub const CHARGE_OVER_CURRENT: u8 = 1 << 1;
    pub const CHARGE_OVER_CURRENT_SECONDARY: u8 = 1 << 2;
    /// "Discharge current alarm".
    pub const DISCHARGE_HIGH: u8 = 1 << 3;
    pub const DISCHARGE_OVER_CURRENT: u8 = 1 << 4;
    pub const DISCHARGE_OVER_CURRENT_SECONDARY: u8 = 1 << 5;
    /// "Output short-circuit protection".
    pub const SHORT_CIRCUIT: u8 = 1 << 6;
}

/// cfg+0xD9: the locks, bits 0-3 the high byte of `status_bits::current`
/// (rt+0x65).
pub mod lock {
    /// "Output short-circuit lock".
    pub const SHORT_CIRCUIT_LOCK: u8 = 1 << 0;
    /// "Inverse current protection".
    pub const REVERSE_CURRENT: u8 = 1 << 1;
    /// "Secondary charge over current lock".
    pub const CHARGE_OVER_CURRENT_SECONDARY_LOCK: u8 = 1 << 2;
    /// "Secondary discharge over current lock".
    pub const DISCHARGE_OVER_CURRENT_SECONDARY_LOCK: u8 = 1 << 3;
    /// The float charge lock (`alarms::current`, cfg+0x50..0x54).
    /// BMS-Studio: "Reservation".
    pub const FLOAT_LOCK: u8 = 1 << 4;
    /// The zero current is calibrated: set by Modbus 0x150D, kept by the
    /// factory reset and by multi-coil writes (`config/write.rs`). Clear:
    /// `status_bits::current::ZERO_NOT_CALIBRATED`. BMS-Studio: "Reservation".
    pub const ZERO_CALIBRATED: u8 = 1 << 5;
}

/// cfg+0xDA.
pub mod function {
    /// "Low SOC alarm" (`status_bits::soc_balance::SOC_LOW`).
    pub const SOC_LOW_ALARM: u8 = 1 << 0;
    /// "Intermittent charge": below SOC cfg+0xA6 the OV protections release.
    pub const INTERMITTENT_CHARGE: u8 = 1 << 1;
    /// "External switch control".
    pub const EXTERNAL_SWITCH: u8 = 1 << 2;
    /// "Static stand-by sleep": power off after the standby time at rest.
    pub const STANDBY_SLEEP: u8 = 1 << 3;
    /// "History data recording" (`history.rs`).
    pub const HISTORY: u8 = 1 << 4;
    /// "Under SOC protect" (`status_bits::soc_balance::SOC_LOW_PROTECTION`).
    pub const SOC_LOW_PROTECTION: u8 = 1 << 5;
    /// "Active-limited current": charge always runs through the limiter.
    pub const ACTIVE_LIMITER: u8 = 1 << 6;
    /// "Passive-limited current": the limiter runs after an over-current.
    pub const PASSIVE_LIMITER: u8 = 1 << 7;
}

/// cfg+0xDB: balancing, bits as `status_bits::balance` (rt+0x68).
pub mod balance {
    /// "Equilibrium module to open": balancing allowed.
    pub const BALANCING: u8 = 1 << 0;
    /// "Static equilibrium indicate": balance while not charging too.
    pub const STATIC: u8 = 1 << 1;
    /// "Static equilibrium overtime": stop static balancing after cfg+0x9E h.
    pub const STATIC_TIMEOUT: u8 = 1 << 2;
    /// "Equalization temperature limit": no balancing outside the ambient
    /// window cfg+0x9C..0x9A.
    pub const TEMPERATURE_LIMIT: u8 = 1 << 3;
}

/// cfg+0xDC.
pub mod system {
    /// "Buzzer indicator".
    pub const BUZZER: u8 = 1 << 0;
    /// "LCD display": RS485 #2 is the display bus (USART2); the aerosol
    /// level comes from the bus, not the pin.
    pub const LCD: u8 = 1 << 1;
    /// "Manual forced output" (UV override, `alarms::voltage`).
    pub const MANUAL_FORCED_OUTPUT: u8 = 1 << 2;
    /// "Auto forced output".
    pub const AUTO_FORCED_OUTPUT: u8 = 1 << 3;
    /// "Under voltage recover": a UV protection also releases above its
    /// release voltage, without a charge current.
    pub const UV_RECOVER: u8 = 1 << 4;
    /// "Aerosol detection function" (`aerosol.rs`).
    pub const AEROSOL: u8 = 1 << 5;
    /// "Aerosol normally disconnected mode": the contact is active high.
    pub const AEROSOL_ACTIVE_HIGH: u8 = 1 << 6;
    /// "Current detector temperature compensation": the current is corrected
    /// for the power-board temperature, relative to 25 °C, by cfg+0xD2 ppm/K
    /// (`current::temp_comp_ppm`; C does it differently, IMPROVEMENTS.md 23).
    pub const CURRENT_TEMP_COMPENSATION: u8 = 1 << 7;
}

/// cfg+0xDD: the failure checks, bit for bit `status_bits::failure`
/// (rt+0x69).
pub mod failure {
    pub const NTC: u8 = 1 << 0;
    pub const AFE: u8 = 1 << 1;
    pub const CHARGE_MOSFET: u8 = 1 << 2;
    pub const DISCHARGE_MOSFET: u8 = 1 << 3;
    pub const CELL_DIFFERENCE: u8 = 1 << 4;
    /// "Cell break".
    pub const WIRE_BREAK: u8 = 1 << 5;
    pub const KEY: u8 = 1 << 6;
}

#[cfg(test)]
mod tests {
    use crate::config::status_bits as s;

    #[test]
    fn mirrored_bytes_match_the_status_bits() {
        assert_eq!(super::voltage::PACK_UNDER_VOLTAGE, s::voltage::PACK_UNDER_VOLTAGE);
        assert_eq!(super::cell_temp::DISCHARGE_LOW, s::temperature::DISCHARGE_LOW);
        assert_eq!(super::ambient_temp::HEATING, s::ambient::HEATING);
        assert_eq!(super::current::SHORT_CIRCUIT as u16, s::current::SHORT_CIRCUIT);
        assert_eq!((super::lock::DISCHARGE_OVER_CURRENT_SECONDARY_LOCK as u16) << 8, s::current::DISCHARGE_OVER_CURRENT_SECONDARY_LOCK);
        assert_eq!(super::balance::TEMPERATURE_LIMIT, s::balance::TEMPERATURE_LIMIT);
        assert_eq!(super::failure::WIRE_BREAK, s::failure::WIRE_BREAK);
    }
}
