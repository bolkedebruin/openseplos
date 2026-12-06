use super::switches::{function, lock, system};
use super::types::{BmsConfig, BmsRuntimeState};
use crate::config::status_bits::{current, request};

/// Ticks of the 100 ms protection loop per hour.
pub const TICKS_PER_HOUR: u32 = 36_000;

/// Apply the configuration to the runtime state, as C `apply_config_changes`
/// 0x0801448C (system init 0x08009CC4, and after config writes).
///
/// Ported:
/// - rt+0x81 = cfg+0xB6 ("Stand-by time", h) in ticks: the standby timeout
///   of 0x0800D798.
/// - rt+0x7D = cfg+0x9E ("Static equalization timing", h) in ticks.
/// - rt+0x65 bit5 = NOT cfg+0xD9 bit5.
/// - cfg+0x00 (NTC count) clamped to 4, the board's cell NTC inputs. C clamps
///   to 8; sensors 5-8 then read 0 K and stop the pack (IMPROVEMENTS.md 22).
/// - cfg+0xDC bit3 cleared (and bit2 with it, dead after that); rt+0x8E = 0.
/// - cfg+0xDA: bit7 cleared when bit6 and bit7 are both set.
///
/// - cfg+0xDA bit4 clear (history off): runtime+0x6A bit4 cleared.
/// - cfg+0xB8 clamped to 3000 (0x08014576).
///
/// Done by the callers: 0x0800A894 (capacity and SOC from the capacity
/// record; after a Modbus write `modbus::task` hands changed capacities to
/// the SOC task), the history ring reset 0x080144F4, the serial prefix
/// check 0x080144FE (`secondary::fix_serial_prefix`) and the RS485-2 mode
/// 0x080104BC (Rust: at start-up only).
///
/// An earlier version filled 0x7D/0x81 from the capacity fields, clamped
/// the cell count and toggled 0x66; it was never called.
pub fn apply_config_changes(config: &mut BmsConfig, runtime: &mut BmsRuntimeState) {
    runtime.standby_timeout_ticks = config.standby_time_h as u32 * TICKS_PER_HOUR;
    runtime.static_balance_ticks = config.static_balance_time_h as u32 * TICKS_PER_HOUR;

    if config.lock_switches & lock::ZERO_CALIBRATED != 0 {
        runtime.current_flags &= !current::ZERO_NOT_CALIBRATED;
    } else {
        runtime.current_flags |= current::ZERO_NOT_CALIBRATED;
    }

    // Deliberate difference (IMPROVEMENTS.md 22): C clamps to 8. And at
    // least 1 (IMPROVEMENTS.md 29): with 0, C (V1.43l and V1.5D, emulator
    // 2026-12-06) checks no sensor, so no temperature alarm, protection or
    // NTC failure ever sets, and active ones clear.
    let ntcs = crate::measure::temp_filter::CELL_NTCS as u16;
    config.temp_sensor_count = config.temp_sensor_count.clamp(1, ntcs);

    // 0x080144E2: history disabled -> timed recording off (the ring reset
    // that follows in C is done where the RTC block is loaded, main.rs).
    if config.function_switches & function::HISTORY == 0 {
        runtime.request_flags &= !request::TIMED_RECORDING;
    }

    config.system_switches &= !system::AUTO_FORCED_OUTPUT;
    if config.system_switches & system::AUTO_FORCED_OUTPUT == 0 {
        runtime.forced_output_count = 0; // rt+0x8E (alarms::voltage)
    }

    // Both limiter modes: the active one wins.
    let both = function::ACTIVE_LIMITER | function::PASSIVE_LIMITER;
    if config.function_switches & both == both {
        config.function_switches &= !function::PASSIVE_LIMITER;
    }

    if config.forced_output_delay > 3000 {
        config.forced_output_delay = 3000;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn zeroed_config() -> BmsConfig {
        crate::shared::zeroed()
    }

    fn zeroed_runtime() -> BmsRuntimeState {
        crate::shared::zeroed()
    }

    #[test]
    fn timers_in_ticks() {
        let (mut config, mut runtime) = (zeroed_config(), zeroed_runtime());
        config.standby_time_h = 48; // factory
        config.static_balance_time_h = 10;
        apply_config_changes(&mut config, &mut runtime);
        assert_eq!({ runtime.standby_timeout_ticks }, 1_728_000);
        assert_eq!({ runtime.static_balance_ticks }, 360_000);
    }

    #[test]
    fn clamps_ntc_count_not_cells() {
        let (mut config, mut runtime) = (zeroed_config(), zeroed_runtime());
        config.temp_sensor_count = 10;
        config.cells_in_series = 16;
        apply_config_changes(&mut config, &mut runtime);
        assert_eq!({ config.temp_sensor_count }, 4);
        assert_eq!({ config.cells_in_series }, 16);
        for n in 1..=4 {
            config.temp_sensor_count = n;
            apply_config_changes(&mut config, &mut runtime);
            assert_eq!({ config.temp_sensor_count }, n);
        }
        config.temp_sensor_count = 0;
        apply_config_changes(&mut config, &mut runtime);
        assert_eq!({ config.temp_sensor_count }, 1, "0 would check no sensor");
    }

    #[test]
    fn comm_and_advanced_flags() {
        let (mut config, mut runtime) = (zeroed_config(), zeroed_runtime());
        config.function_switches = 0xC0;
        config.system_switches = 0x0F;
        apply_config_changes(&mut config, &mut runtime);
        assert_eq!(config.function_switches, 0x40);
        assert_eq!(config.system_switches, 0x07);
    }

    #[test]
    fn uv_window_clamped() {
        let (mut config, mut runtime) = (zeroed_config(), zeroed_runtime());
        config.forced_output_delay = 3001;
        apply_config_changes(&mut config, &mut runtime);
        assert_eq!({ config.forced_output_delay }, 3000);
    }

    #[test]
    fn rt65_bit5_is_inverse_of_d9_bit5() {
        let (mut config, mut runtime) = (zeroed_config(), zeroed_runtime());
        apply_config_changes(&mut config, &mut runtime);
        assert_eq!({ runtime.current_flags } >> 8 & 0x20, 0x20);
        config.lock_switches = 1 << 5;
        apply_config_changes(&mut config, &mut runtime);
        assert_eq!({ runtime.current_flags } >> 8 & 0x20, 0);
    }
}
