//! Alarm and protection evaluation: the C V1.43l code that sets the fault
//! bytes runtime+0x61..0x66 (and per-cell bitmaps) from measurements and
//! config thresholds. Before this module the Rust port had none of it: the
//! MOSFET fault masks (`protection::faults::evaluate_fault_flags`) always saw zeros.
//!
//! C runs it in the 100 ms protection batch 0x08014BB4 (main loop, runtime
//! +0xDC bit 0x40):
//!
//! 1. 0x08015F94, alarms: voltage 0x0800F640 (0x0800DA5C cell, 0x0800EC2C
//!    pack), temperature 0x0800F334, current 0x0800E1D8.
//! 2. 0x0801B718, protections: voltage 0x0800F64E (0x0800DB8C, 0x0800ECB4,
//!    0x0800E944, 0x0800CDEC), temperature 0x0800F3F8, current 0x0800E328,
//!    SOC 0x0800D83C (its alarm/protection part is [`Alarms::soc`]).
//! 3. 0x08016008, 0x08016E4C, 0x08014720, then 0x0800D0E0 (failures and the
//!    aerosol input, `crate::protection::aerosol`), then 0x08014900.
//!
//! The code works on the runtime and config structs ([`Regs`]), the status
//! bits by name (`config::status_bits`). Bit meanings (BMS-Studio names):
//! - 0x61: b0 cell high-V alarm, b1 cell OV prot, b2 cell low-V alarm, b3 cell
//!   UV prot, b4 pack high-V alarm, b5 pack OV prot, b6 pack low-V alarm, b7
//!   pack UV prot.
//! - 0x62: b0/b1 charge high temp alarm/prot, b2/b3 charge low temp
//!   alarm/prot, b4/b5 discharge high temp alarm/prot, b6/b7 discharge low
//!   temp alarm/prot.
//! - 0x63: b0/b1 ambient high alarm/prot, b2/b3 ambient low alarm/prot,
//!   b4/b5 power (MOSFET) temp alarm/prot, b6 cell low temp heating.
//! - 0x64: b0 charge current alarm, b1 charge OC prot, b2 secondary charge
//!   OC prot, b3 discharge current alarm, b4 discharge OC prot, b5 secondary
//!   discharge OC prot, b6 output short circuit.
//! - 0x65: b0 short-circuit lock, b1 inverse current prot, b2/b3 secondary
//!   charge/discharge OC lock, b6 zero point uncalibrated.
//! - 0x66: b0 full (set by C's SOC code at an OV protection; not ported,
//!   see `current`), b1 (cleared with the UV protections by a charge
//!   current), b2 SOC alarm, b3 SOC prot, b4 cell diff alarm, b5 set by an
//!   OV protection, cleared below SOC cfg+0xA6.
//! - 0x69: b0 NTC, b1 AFE, b2 charge MOSFET, b3 discharge MOSFET, b4 cell
//!   diff, b5 break line, b6 key failure, b7 aerosol.

pub mod current;
pub mod temperature;
pub mod voltage;

pub use crate::config::status_bits::SetBits;
use crate::config::types::{BmsConfig, BmsRuntimeState};

/// The C runtime struct (RAM 0x200033C0) and config (0x200032D0), as the
/// alarm, protection and output code reads and writes them: typed fields
/// (`config::types`, packed as in C, so read and written by value), the
/// status bits by name with [`SetBits`].
pub struct Regs<'a> {
    pub rt: &'a mut BmsRuntimeState,
    pub cfg: &'a BmsConfig,
}

/// All alarm/protection state, run in C order every 100 ms.
pub struct Alarms {
    pub voltage: voltage::VoltageState,
    pub temperature: temperature::TemperatureState,
    pub current: current::CurrentState,
}

impl Alarms {
    pub const fn new() -> Self {
        Self {
            voltage: voltage::VoltageState::new(),
            temperature: temperature::TemperatureState::new(),
            current: current::CurrentState::new(),
        }
    }

    /// One 100 ms protection tick, steps 1 and 2 of the C batch.
    pub fn tick(&mut self, r: &mut Regs) {
        // 1. alarms (0x08015F94)
        self.voltage.alarms(r);
        self.temperature.alarms(r);
        self.current.alarms(r);
        // 2. protections (0x0801B718)
        self.voltage.protections(r);
        self.temperature.protections(r);
        self.current.protections(r);
    }

    /// The last step of the protection pass: the SOC alarm and protection
    /// (C 0x0800D83C -> 0x0800F184). The caller runs the cells-full checks
    /// and the discharge counter first, which C does inside 0x0800D83C
    /// before it (0x0800EEF8). `soc_known`: the SOC is an estimate
    /// (`soc::system::ESTIMATED`).
    pub fn soc(&mut self, r: &mut Regs, soc_known: bool) {
        self.current.soc(r, soc_known);
    }
}

#[cfg(test)]
pub(crate) mod test_util {
    use crate::config::types::{BmsConfig, BmsRuntimeState};

    /// A zeroed runtime struct and config.
    pub fn structs() -> (BmsRuntimeState, BmsConfig) {
        (crate::shared::zeroed(), crate::shared::zeroed())
    }
}

/// The alarm pattern C writes out for every threshold: disabled clears
/// `mask`; enabled, `set` sets it, else `release` clears it, else it keeps
/// (hysteresis). The callers keep C's comparisons (strict `>`/`<`) and any
/// extra release condition in `set`/`release`.
pub(crate) fn hysteresis(flags: &mut u8, mask: u8, enabled: bool, set: bool, release: bool) {
    if !enabled {
        flags.set_bits(mask, false);
    } else if set {
        flags.set_bits(mask, true);
    } else if release {
        flags.set_bits(mask, false);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::defaults::C_FACTORY_PRIMARY;
    use crate::config::write::config_from_bytes;
    use crate::config::status_bits::{failure, state, temperature};
    use crate::measure::temp_filter::TempFilter;

    /// IMPROVEMENTS.md 22: a sensor count above the board's four NTC inputs.
    /// With C's clamp to 8, sensors 5-8 read 0 K: both under-temperature
    /// protections and the NTC failure stop the pack. Rust clamps to 4.
    #[test]
    fn five_sensors_configured_do_not_stop_the_pack() {
        let mut cfg = config_from_bytes(&C_FACTORY_PRIMARY);
        cfg.temp_sensor_count = 5; // as written by BMS-Studio
        cfg.failure_switches = 0x6F; // the development pack: NTC failure check on
        let mut rt: BmsRuntimeState = crate::shared::zeroed();
        crate::config::apply::apply_config_changes(&mut cfg, &mut rt);
        assert_eq!({ cfg.temp_sensor_count }, 4);

        let mut rt: BmsRuntimeState = crate::shared::zeroed();
        rt.pack_state = state::IDLE;
        rt.min_cell_voltage = 3300;
        for ch in 0..crate::measure::temp_filter::CELL_NTCS {
            rt.raw_cell_temperatures[ch] = 2981; // 25 °C
        }
        rt.raw_ambient_temp = 2981;
        rt.raw_power_temp = 2981;
        let (mut filter, mut alarms) = (TempFilter::new(), Alarms::new());
        for _ in 0..100 {
            let mut r = Regs { rt: &mut rt, cfg: &cfg };
            filter.tick(&mut r);
            alarms.tick(&mut r);
            alarms.current.failures(&mut r);
        }
        assert_eq!({ rt.min_temperature }, 2981);
        assert_eq!(rt.temperature_flags & (temperature::CHARGE_UNDER_TEMPERATURE | temperature::DISCHARGE_UNDER_TEMPERATURE), 0);
        assert_eq!({ rt.ntc_fault_map }, 0);
        assert_eq!(rt.failure_flags & failure::NTC, 0);
    }
}
