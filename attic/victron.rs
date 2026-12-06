//! Victron CAN telemetry protocol implementation.
//!
//! Replicates the `victron_can_telemetry_send` function from the original firmware.
//! Sends 4 CAN frames in rotation every 250ms; alarm byte recomputed every 1000ms.

use crate::config::types::{BmsRuntimeState, InverterFeedback};

// ---------------------------------------------------------------------------
// CAN IDs
// ---------------------------------------------------------------------------

/// Battery charge/discharge limits frame
pub const VICTRON_LIMITS: u16 = 0x351;
/// SOC / SOH frame
pub const VICTRON_SOC: u16 = 0x355;
/// Battery status (voltage, current, temperature) frame
pub const VICTRON_STATUS: u16 = 0x356;
/// Alarm / enable flags frame
pub const VICTRON_ALARMS: u16 = 0x35A;

// ---------------------------------------------------------------------------
// CAN frame type
// ---------------------------------------------------------------------------

/// A raw CAN 2.0 frame (standard 11-bit ID).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CanFrame {
    pub id: u16,
    pub dlc: u8,
    pub data: [u8; 8],
}

// ---------------------------------------------------------------------------
// Helper: read packed fields safely
// ---------------------------------------------------------------------------

/// Read a field from a packed struct by copying it first.
/// All fields in `BmsRuntimeState` are `repr(C, packed)`, so direct
/// reference-taking is UB; we use `ptr::read_unaligned` via this macro.
macro_rules! read_packed {
    ($runtime:expr, $field:ident) => {
        unsafe { core::ptr::addr_of!((*core::ptr::addr_of!(*$runtime)).$field).read_unaligned() }
    };
}

// ---------------------------------------------------------------------------
// Frame builders
// ---------------------------------------------------------------------------

/// Frame 0 -- Battery Limits (0x351)
///
/// Pylon CAN spec units: CVL/DVL in 0.1V, CCL/DCL in 0.1A.
/// The C firmware reads from a pre-computed Victron buffer with pack-level
/// values already in CAN units. The Rust firmware has per-cell mV in
/// `charge_voltage_limit` and `min_cell_voltage`, so we must convert to
/// pack-level 0.1V. `can_charge_limit` and `can_discharge_limit` are
/// already in 0.1A from the BMS processing task.
///
/// | Bytes | Field | Unit |
/// |-------|-------|------|
/// | 0-1   | CVL   | 0.1V (pack) |
/// | 2-3   | CCL   | 0.1A |
/// | 4-5   | DCL   | 0.1A |
/// | 6-7   | DVL   | 0.1V (pack) |
pub fn build_limits_frame(
    runtime: &BmsRuntimeState,
    num_cells: u16,
    cell_uvp_mv: u16,
) -> CanFrame {
    // CVL: charge_voltage_limit holds cell_ov_alarm_release_mv from config
    // — the safe charge target below the hard OVP cutoff.
    let cvl_cell_mv = read_packed!(runtime, charge_voltage_limit) as u32;
    let cvl = ((cvl_cell_mv * num_cells as u32) / 100) as i16;

    let ccl = read_packed!(runtime, can_charge_limit) as i16;
    let dcl = read_packed!(runtime, can_discharge_limit) as i16;

    // DVL: cell UVP threshold from config — discharge cutoff voltage.
    let dvl = ((cell_uvp_mv as u32 * num_cells as u32) / 100) as i16;

    let mut data = [0u8; 8];
    data[0..2].copy_from_slice(&cvl.to_le_bytes());
    data[2..4].copy_from_slice(&ccl.to_le_bytes());
    data[4..6].copy_from_slice(&dcl.to_le_bytes());
    data[6..8].copy_from_slice(&dvl.to_le_bytes());

    CanFrame {
        id: VICTRON_LIMITS,
        dlc: 8,
        data,
    }
}

/// Frame 1 -- Alarms / Status (0x35A)
///
/// | Byte | Meaning |
/// |------|---------|
/// | 0    | Error flag: cell_alarm_flags != 0 -> 1 |
/// | 1    | 0 |
/// | 2    | Cell imbalance: protection_enable_status bit 3 |
/// | 3    | 0 |
/// | 4    | Charge enable: mosfet_control_flags bit 4 |
/// | 5    | 0 |
/// | 6    | Discharge enable: mosfet_control_flags bit 5 |
/// | 7    | 0 |
pub fn build_alarms_frame(runtime: &BmsRuntimeState) -> CanFrame {
    let cell_alarm_flags = read_packed!(runtime, cell_alarm_flags);
    let protection_enable_status = read_packed!(runtime, protection_enable_status);
    let mosfet_control_flags = read_packed!(runtime, mosfet_control_flags);

    let error_flag: u8 = if cell_alarm_flags != 0 { 1 } else { 0 };
    let imbalance_flag: u8 = (protection_enable_status >> 3) & 1;
    let charge_enable: u8 = (mosfet_control_flags >> 4) & 1;
    let discharge_enable: u8 = (mosfet_control_flags >> 5) & 1;

    CanFrame {
        id: VICTRON_ALARMS,
        dlc: 8,
        data: [
            error_flag,
            0,
            imbalance_flag,
            0,
            charge_enable,
            0,
            discharge_enable,
            0,
        ],
    }
}

/// Frame 2 -- Battery Status (0x356)
///
/// Pylon CAN spec units: voltage in 0.01V, current in 0.1A, temp in 0.1°C.
///
/// | Bytes | Field | Unit |
/// |-------|-------|------|
/// | 0-1   | Voltage | 0.01V (= 10mV, same as pack_voltage) |
/// | 2-3   | Current | 0.1A (raw pack_current) |
/// | 4-5   | Temp    | 0.1°C (avg_temperature converted from K×10) |
/// | 6     | alarm_byte | precomputed alarm byte |
/// | 7     | 0 |
pub fn build_status_frame(runtime: &BmsRuntimeState, alarm_byte: u8) -> CanFrame {
    // pack_voltage is already in 10mV = Pylon 0.01V — send raw
    let voltage = read_packed!(runtime, pack_voltage) as u16;
    // pack_current in 0.1A — send raw
    let current = read_packed!(runtime, pack_current) as i16;
    // avg_temperature is K×10, Pylon expects °C×10: subtract 2730
    let temp_k10 = read_packed!(runtime, avg_temperature) as i16;
    let temp = temp_k10 - 2730;

    let mut data = [0u8; 8];
    data[0..2].copy_from_slice(&voltage.to_le_bytes());
    data[2..4].copy_from_slice(&current.to_le_bytes());
    data[4..6].copy_from_slice(&temp.to_le_bytes());
    data[6] = alarm_byte;
    data[7] = 0;

    CanFrame {
        id: VICTRON_STATUS,
        dlc: 8,
        data,
    }
}

/// Frame 3 -- SOC / SOH (0x355)
///
/// | Bytes | Field | Unit |
/// |-------|-------|------|
/// | 0     | SOC % | soc_permille / 10 |
/// | 1     | 0 |
/// | 2     | SOH % | (soc_percent_byte + 5) / 10 (firmware pattern: rounded /10 on a pre-computed field) |
/// | 3     | 0 |
/// | 4-5   | SOC permille * 10, LE u16 |
/// | 6-7   | 0 |
pub fn build_soc_frame(runtime: &BmsRuntimeState) -> CanFrame {
    let soc_permille = read_packed!(runtime, soc_permille);
    let soh_permille = read_packed!(runtime, soh_permille_can);

    let soc_percent = (soc_permille / 10) as u8;
    // SOH from capacity tracker: learned capacity / nominal capacity × 1000.
    // Starts at 1000 (100%) and decreases as battery ages.
    let soh_percent = (soh_permille / 10) as u8;
    let soc_permille_x10 = (soc_permille as u16).wrapping_mul(10);

    let mut data = [0u8; 8];
    data[0] = soc_percent;
    data[1] = 0;
    data[2] = soh_percent;
    data[3] = 0;
    data[4..6].copy_from_slice(&soc_permille_x10.to_le_bytes());
    data[6] = 0;
    data[7] = 0;

    CanFrame {
        id: VICTRON_SOC,
        dlc: 8,
        data,
    }
}

// ---------------------------------------------------------------------------
// Alarm byte computation (every 1000ms)
// ---------------------------------------------------------------------------

/// Compute the alarm byte from runtime fault/protection flags.
///
/// | Bit | Meaning | Source |
/// |-----|---------|--------|
/// | 0   | OV/UV | fault_flags_1 & 0x22 |
/// | 1   | OC    | fault_flags_1 & 0x88 |
/// | 2   | Protection action | protection_action_flags & 0x0406 |
/// | 3   | General (if no charge cutoff) | protection_action_flags & 0x0B70 |
/// | 4   | Temp fault | fault_flags_2 & 0x11 |
/// | 5   | Temp warning | fault_flags_2 & 0x44 |
/// | 6   | Charge cutoff | protection_enable_status bit0 OR protection_action_flags bit6 |
/// | 7   | Cell alarm | cell_alarm_flags != 0 |
pub fn compute_alarm_byte(runtime: &BmsRuntimeState) -> u8 {
    let ff1 = read_packed!(runtime, fault_flags_1);
    let ff2 = read_packed!(runtime, fault_flags_2);
    let paf = read_packed!(runtime, protection_action_flags);
    let pes = read_packed!(runtime, protection_enable_status);
    let caf = read_packed!(runtime, cell_alarm_flags);

    let mut alarm: u8 = 0;

    // bit 0: OV/UV
    if ff1 & 0x22 != 0 {
        alarm |= 1 << 0;
    }
    // bit 1: Over-current
    if ff1 & 0x88 != 0 {
        alarm |= 1 << 1;
    }
    // bit 2: Protection action
    if paf & 0x0406 != 0 {
        alarm |= 1 << 2;
    }
    // bit 6: Charge cutoff (computed before bit 3 since bit 3 depends on it)
    let charge_cutoff = (pes & 0x01 != 0) || (paf & (1 << 6) != 0);
    if charge_cutoff {
        alarm |= 1 << 6;
    }
    // bit 3: General (only if no charge cutoff)
    if !charge_cutoff && (paf & 0x0B70 != 0) {
        alarm |= 1 << 3;
    }
    // bit 4: Temperature fault
    if ff2 & 0x11 != 0 {
        alarm |= 1 << 4;
    }
    // bit 5: Temperature warning
    if ff2 & 0x44 != 0 {
        alarm |= 1 << 5;
    }
    // bit 7: Cell alarm
    if caf != 0 {
        alarm |= 1 << 7;
    }

    alarm
}

// ---------------------------------------------------------------------------
// RX CAN IDs (inverter/GX → BMS)
// ---------------------------------------------------------------------------

/// GX keepalive frame (sent periodically by Victron GX device)
pub const VICTRON_GX_KEEPALIVE: u16 = 0x305;
/// Charge/discharge request flags from inverter/GX
pub const VICTRON_CHARGE_REQUEST: u16 = 0x35C;
/// Manufacturer name frame (GX sends "PYLON " or similar)
pub const VICTRON_MANUFACTURER_ID: u16 = 0x35E;

// ---------------------------------------------------------------------------
// RX frame processing
// ---------------------------------------------------------------------------

/// Process a received CAN frame and update inverter feedback state.
///
/// Returns true if the frame was recognized and processed.
pub fn process_rx_frame(id: u16, data: &[u8; 8], feedback: &mut InverterFeedback) -> bool {
    match id {
        VICTRON_CHARGE_REQUEST => {
            feedback.handle_charge_request(data);
            true
        }
        VICTRON_GX_KEEPALIVE => {
            feedback.handle_keepalive();
            true
        }
        VICTRON_MANUFACTURER_ID => {
            // Acknowledged but no state change needed — presence confirms Victron protocol
            true
        }
        _ => false,
    }
}

// ---------------------------------------------------------------------------
// Embassy async task (HAL-only)
// ---------------------------------------------------------------------------

#[cfg(feature = "hal")]
mod hal_task {
    use super::*;
    use embassy_stm32::can::{
        filter::Mask32, frame::Frame, Can, Fifo, Id,
    };
    use embassy_time::{Duration, Timer};

    /// Victron CAN bidirectional task.
    ///
    /// TX: Sends 4 CAN frames in rotation every 250 ms (one frame per wake).
    ///     Alarm byte is recomputed every 4th iteration (1000 ms).
    ///
    /// RX: Checks for incoming frames on every iteration (non-blocking).
    ///     Processes 0x305 (keepalive), 0x35C (charge/discharge request),
    ///     0x35E (manufacturer ID).
    ///
    /// Watchdog: Ticks the inverter feedback timer every 250ms to detect
    ///     GX communication loss (10-minute timeout per Victron spec).
    #[embassy_executor::task]
    pub async fn victron_can_task(
        mut can: Can<'static>,
        runtime: &'static BmsRuntimeState,
        feedback: &'static mut InverterFeedback,
        num_cells: u16,
        cell_uvp_mv: u16,
    ) {
        // Accept-all filter on bank 0 / FIFO 0
        can.modify_filters().enable_bank(0, Fifo::Fifo0, Mask32::accept_all());

        // 500 kbps bit rate
        can.set_bitrate(500_000);
        can.enable().await;

        defmt::info!("Victron CAN task started (500 kbps, bidirectional)");

        let mut state: u8 = 0;
        let mut alarm_byte: u8 = 0;

        loop {
            Timer::after(Duration::from_millis(250)).await;

            // --- RX: drain all pending frames (non-blocking) ---
            while let Ok(envelope) = can.try_read() {
                let frame = &envelope.frame;
                if let Id::Standard(id) = frame.id() {
                    let raw_id = id.as_raw();
                    let mut data = [0u8; 8];
                    let len = frame.data().len().min(8);
                    data[..len].copy_from_slice(&frame.data()[..len]);
                    process_rx_frame(raw_id, &data, feedback);
                }
            }

            // --- Watchdog: tick inverter feedback timer ---
            let comm_loss = feedback.tick(250);
            if comm_loss {
                defmt::warn!("Victron GX communication lost (count: {})", feedback.comm_loss_count);
            }

            // --- TX: send one telemetry frame per iteration ---

            // Recompute alarm byte every 4th iteration (state 0 → every 1000 ms)
            if state == 0 {
                alarm_byte = compute_alarm_byte(runtime);
            }

            let our_frame = match state {
                0 => build_limits_frame(runtime, num_cells, cell_uvp_mv),
                1 => build_alarms_frame(runtime),
                2 => build_status_frame(runtime, alarm_byte),
                _ => build_soc_frame(runtime),
            };

            // Convert our CanFrame → Embassy Frame
            let frame = Frame::new_standard(our_frame.id, &our_frame.data[..our_frame.dlc as usize])
                .unwrap();

            can.write(&frame).await;

            state = (state + 1) & 3;
        }
    }
}

#[cfg(feature = "hal")]
pub use hal_task::victron_can_task;

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::MaybeUninit;

    /// Create a zeroed `BmsRuntimeState` for testing.
    fn zeroed_runtime() -> BmsRuntimeState {
        unsafe { MaybeUninit::zeroed().assume_init() }
    }

    /// Helper to write a field into a packed struct safely.
    macro_rules! set_packed {
        ($rt:expr, $field:ident, $val:expr) => {
            unsafe {
                core::ptr::addr_of_mut!((*core::ptr::addr_of_mut!($rt)).$field)
                    .write_unaligned($val);
            }
        };
    }

    // -----------------------------------------------------------------------
    // Limits frame (0x351)
    // -----------------------------------------------------------------------

    #[test]
    fn test_limits_frame_id_and_dlc() {
        let rt = zeroed_runtime();
        let f = build_limits_frame(&rt, 16, 2900);
        assert_eq!(f.id, 0x351);
        assert_eq!(f.dlc, 8);
    }

    #[test]
    fn test_limits_frame_values() {
        let mut rt = zeroed_runtime();
        // charge_voltage_limit holds cell_ov_alarm_release_mv (safe charge target)
        set_packed!(rt, charge_voltage_limit, 3500u16);
        // can_charge_limit / can_discharge_limit are already in 0.1A
        set_packed!(rt, can_charge_limit, 500u16);   // 50.0A
        set_packed!(rt, can_discharge_limit, 500u16); // 50.0A

        // cell_uvp_mv = 2700 (from config, discharge cutoff per cell)
        let f = build_limits_frame(&rt, 16, 2900);
        let cvl = i16::from_le_bytes([f.data[0], f.data[1]]);
        let ccl = i16::from_le_bytes([f.data[2], f.data[3]]);
        let dcl = i16::from_le_bytes([f.data[4], f.data[5]]);
        let dvl = i16::from_le_bytes([f.data[6], f.data[7]]);

        // CVL: 3500mV × 16 / 100 = 560 (0.1V) = 56.0V
        assert_eq!(cvl, 560);
        assert_eq!(ccl, 500);
        assert_eq!(dcl, 500);
        // DVL: 2900mV × 16 / 100 = 464 (0.1V) = 46.4V
        assert_eq!(dvl, 464);
    }

    #[test]
    fn test_limits_frame_zero_cvl_nonzero_dvl() {
        // Even with zero runtime fields, DVL comes from config UV alarm release
        let rt = zeroed_runtime();
        let f = build_limits_frame(&rt, 16, 2900);
        let dvl = i16::from_le_bytes([f.data[6], f.data[7]]);
        assert_eq!(dvl, 464); // UV alarm release always present
    }

    // -----------------------------------------------------------------------
    // Alarms frame (0x35A)
    // -----------------------------------------------------------------------

    #[test]
    fn test_alarms_frame_id_and_dlc() {
        let rt = zeroed_runtime();
        let f = build_alarms_frame(&rt);
        assert_eq!(f.id, 0x35A);
        assert_eq!(f.dlc, 8);
    }

    #[test]
    fn test_alarms_frame_all_clear() {
        let rt = zeroed_runtime();
        let f = build_alarms_frame(&rt);
        assert_eq!(f.data, [0; 8]);
    }

    #[test]
    fn test_alarms_frame_error_flag() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, cell_alarm_flags, 0x01u8);
        let f = build_alarms_frame(&rt);
        assert_eq!(f.data[0], 1); // error flag set
    }

    #[test]
    fn test_alarms_frame_imbalance() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, protection_enable_status, 0x08u8); // bit 3
        let f = build_alarms_frame(&rt);
        assert_eq!(f.data[2], 1); // imbalance flag
    }

    #[test]
    fn test_alarms_frame_charge_discharge_enable() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, mosfet_control_flags, 0x30u8); // bits 4 and 5
        let f = build_alarms_frame(&rt);
        assert_eq!(f.data[4], 1); // charge enable
        assert_eq!(f.data[6], 1); // discharge enable
    }

    #[test]
    fn test_alarms_frame_only_charge_enable() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, mosfet_control_flags, 0x10u8); // only bit 4
        let f = build_alarms_frame(&rt);
        assert_eq!(f.data[4], 1);
        assert_eq!(f.data[6], 0);
    }

    #[test]
    fn test_alarms_frame_odd_bytes_always_zero() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, cell_alarm_flags, 0xFFu8);
        set_packed!(rt, protection_enable_status, 0xFFu8);
        set_packed!(rt, mosfet_control_flags, 0xFFu8);
        let f = build_alarms_frame(&rt);
        assert_eq!(f.data[1], 0);
        assert_eq!(f.data[3], 0);
        assert_eq!(f.data[5], 0);
        assert_eq!(f.data[7], 0);
    }

    // -----------------------------------------------------------------------
    // Status frame (0x356)
    // -----------------------------------------------------------------------

    #[test]
    fn test_status_frame_id_and_dlc() {
        let rt = zeroed_runtime();
        let f = build_status_frame(&rt, 0);
        assert_eq!(f.id, 0x356);
        assert_eq!(f.dlc, 8);
    }

    #[test]
    fn test_status_frame_voltage() {
        let mut rt = zeroed_runtime();
        // pack_voltage is in 10mV = Pylon 0.01V — sent raw
        set_packed!(rt, pack_voltage, 5310u16); // 53.10V
        let f = build_status_frame(&rt, 0);
        let v = u16::from_le_bytes([f.data[0], f.data[1]]);
        assert_eq!(v, 5310); // decoder: 5310/100 = 53.10V
    }

    #[test]
    fn test_status_frame_current() {
        let mut rt = zeroed_runtime();
        // Firmware writes pack_current raw — no scaling
        set_packed!(rt, pack_current, 500i16);
        let f = build_status_frame(&rt, 0);
        let c = i16::from_le_bytes([f.data[2], f.data[3]]);
        assert_eq!(c, 500);
    }

    #[test]
    fn test_status_frame_negative_current() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, pack_current, -1000i16);
        let f = build_status_frame(&rt, 0);
        let c = i16::from_le_bytes([f.data[2], f.data[3]]);
        assert_eq!(c, -1000);
    }

    #[test]
    fn test_status_frame_temperature() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, avg_temperature, 2980u16); // 298.0K = 25.0°C
        let f = build_status_frame(&rt, 0);
        let t = i16::from_le_bytes([f.data[4], f.data[5]]);
        // Pylon expects °C×10: 2980 - 2730 = 250 → decoder: 250/10 = 25.0°C
        assert_eq!(t, 250);
    }

    #[test]
    fn test_status_frame_alarm_byte() {
        let rt = zeroed_runtime();
        let f = build_status_frame(&rt, 0xAB);
        assert_eq!(f.data[6], 0xAB);
        assert_eq!(f.data[7], 0);
    }

    // -----------------------------------------------------------------------
    // SOC frame (0x355)
    // -----------------------------------------------------------------------

    #[test]
    fn test_soc_frame_id_and_dlc() {
        let rt = zeroed_runtime();
        let f = build_soc_frame(&rt);
        assert_eq!(f.id, 0x355);
        assert_eq!(f.dlc, 8);
    }

    #[test]
    fn test_soc_frame_full_charge_full_health() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, soc_permille, 1000i16);      // 100.0% SOC
        set_packed!(rt, soh_permille_can, 1000u16);   // 100.0% SOH

        let f = build_soc_frame(&rt);
        assert_eq!(f.data[0], 100); // SOC%
        assert_eq!(f.data[1], 0);
        assert_eq!(f.data[2], 100); // SOH%
        assert_eq!(f.data[3], 0);
        let pm10 = u16::from_le_bytes([f.data[4], f.data[5]]);
        assert_eq!(pm10, 10000); // 1000 * 10
        assert_eq!(f.data[6], 0);
        assert_eq!(f.data[7], 0);
    }

    #[test]
    fn test_soc_frame_half_charge_degraded() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, soc_permille, 500i16);        // 50.0% SOC
        set_packed!(rt, soh_permille_can, 800u16);    // 80.0% SOH (aged battery)

        let f = build_soc_frame(&rt);
        assert_eq!(f.data[0], 50);  // SOC%
        assert_eq!(f.data[2], 80);  // SOH%
        let pm10 = u16::from_le_bytes([f.data[4], f.data[5]]);
        assert_eq!(pm10, 5000);
    }

    #[test]
    fn test_soc_frame_zero() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, soc_permille, 0i16);
        set_packed!(rt, soh_permille_can, 0u16);

        let f = build_soc_frame(&rt);
        assert_eq!(f.data[0], 0);
        assert_eq!(f.data[2], 0);
    }

    // -----------------------------------------------------------------------
    // Alarm byte
    // -----------------------------------------------------------------------

    #[test]
    fn test_alarm_byte_all_clear() {
        let rt = zeroed_runtime();
        assert_eq!(compute_alarm_byte(&rt), 0);
    }

    #[test]
    fn test_alarm_byte_ov_uv() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, fault_flags_1, 0x02u8); // bit 1 of 0x22
        assert_eq!(compute_alarm_byte(&rt) & 0x01, 1);

        set_packed!(rt, fault_flags_1, 0x20u8); // bit 5 of 0x22
        assert_eq!(compute_alarm_byte(&rt) & 0x01, 1);
    }

    #[test]
    fn test_alarm_byte_oc() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, fault_flags_1, 0x08u8);
        assert_eq!(compute_alarm_byte(&rt) & 0x02, 0x02);

        set_packed!(rt, fault_flags_1, 0x80u8);
        assert_eq!(compute_alarm_byte(&rt) & 0x02, 0x02);
    }

    #[test]
    fn test_alarm_byte_protection_action() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, protection_action_flags, 0x0400u16);
        assert_eq!(compute_alarm_byte(&rt) & 0x04, 0x04);

        set_packed!(rt, protection_action_flags, 0x0006u16);
        assert_eq!(compute_alarm_byte(&rt) & 0x04, 0x04);
    }

    #[test]
    fn test_alarm_byte_general_no_cutoff() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, protection_action_flags, 0x0100u16); // within 0x0B70
        assert_eq!(compute_alarm_byte(&rt) & 0x08, 0x08);
    }

    #[test]
    fn test_alarm_byte_general_suppressed_by_cutoff() {
        let mut rt = zeroed_runtime();
        // Set general condition
        set_packed!(rt, protection_action_flags, 0x0170u16); // 0x0170 & 0x0B70 != 0, also bit6 set (0x40)
        // bit6 of paf => charge cutoff, so general should be suppressed
        assert_eq!(compute_alarm_byte(&rt) & 0x08, 0x00);
        // but cutoff should be set
        assert_eq!(compute_alarm_byte(&rt) & 0x40, 0x40);
    }

    #[test]
    fn test_alarm_byte_temp_fault() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, fault_flags_2, 0x01u8);
        assert_eq!(compute_alarm_byte(&rt) & 0x10, 0x10);

        set_packed!(rt, fault_flags_2, 0x10u8);
        assert_eq!(compute_alarm_byte(&rt) & 0x10, 0x10);
    }

    #[test]
    fn test_alarm_byte_temp_warning() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, fault_flags_2, 0x04u8);
        assert_eq!(compute_alarm_byte(&rt) & 0x20, 0x20);

        set_packed!(rt, fault_flags_2, 0x40u8);
        assert_eq!(compute_alarm_byte(&rt) & 0x20, 0x20);
    }

    #[test]
    fn test_alarm_byte_charge_cutoff_from_pes() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, protection_enable_status, 0x01u8); // bit 0
        assert_eq!(compute_alarm_byte(&rt) & 0x40, 0x40);
    }

    #[test]
    fn test_alarm_byte_charge_cutoff_from_paf() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, protection_action_flags, 0x0040u16); // bit 6
        assert_eq!(compute_alarm_byte(&rt) & 0x40, 0x40);
    }

    #[test]
    fn test_alarm_byte_cell_alarm() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, cell_alarm_flags, 0x80u8);
        assert_eq!(compute_alarm_byte(&rt) & 0x80, 0x80);
    }

    #[test]
    fn test_alarm_byte_all_faults() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, fault_flags_1, 0xAAu8); // has 0x22 and 0x88 bits
        set_packed!(rt, fault_flags_2, 0x55u8); // has 0x11 and 0x44 bits
        set_packed!(rt, protection_action_flags, 0x0F76u16); // has 0x0406, 0x0B70, and bit6
        set_packed!(rt, protection_enable_status, 0x01u8);
        set_packed!(rt, cell_alarm_flags, 0xFFu8);

        let alarm = compute_alarm_byte(&rt);
        // bit0: ff1 & 0x22 => 0xAA & 0x22 = 0x22 != 0 => set
        assert_ne!(alarm & 0x01, 0);
        // bit1: ff1 & 0x88 => 0xAA & 0x88 = 0x88 != 0 => set
        assert_ne!(alarm & 0x02, 0);
        // bit2: paf & 0x0406 => 0x0F76 & 0x0406 = 0x0406 != 0 => set
        assert_ne!(alarm & 0x04, 0);
        // bit3: suppressed because charge_cutoff is true (bit6 of paf + pes bit0)
        assert_eq!(alarm & 0x08, 0);
        // bit4: ff2 & 0x11 => 0x55 & 0x11 = 0x11 != 0 => set
        assert_ne!(alarm & 0x10, 0);
        // bit5: ff2 & 0x44 => 0x55 & 0x44 = 0x44 != 0 => set
        assert_ne!(alarm & 0x20, 0);
        // bit6: charge cutoff
        assert_ne!(alarm & 0x40, 0);
        // bit7: cell alarm
        assert_ne!(alarm & 0x80, 0);
    }

    // -----------------------------------------------------------------------
    // CAN ID constants
    // -----------------------------------------------------------------------

    #[test]
    fn test_can_id_constants() {
        assert_eq!(VICTRON_LIMITS, 0x351);
        assert_eq!(VICTRON_SOC, 0x355);
        assert_eq!(VICTRON_STATUS, 0x356);
        assert_eq!(VICTRON_ALARMS, 0x35A);
        assert_eq!(VICTRON_GX_KEEPALIVE, 0x305);
        assert_eq!(VICTRON_CHARGE_REQUEST, 0x35C);
        assert_eq!(VICTRON_MANUFACTURER_ID, 0x35E);
    }

    // -----------------------------------------------------------------------
    // RX frame processing
    // -----------------------------------------------------------------------

    #[test]
    fn test_rx_keepalive() {
        let mut fb = InverterFeedback::new();
        let data = [0u8; 8];
        assert!(process_rx_frame(VICTRON_GX_KEEPALIVE, &data, &mut fb));
        assert!(fb.gx_alive);
        assert!(fb.has_received_keepalive);
    }

    #[test]
    fn test_rx_charge_request_both_enable() {
        let mut fb = InverterFeedback::new();
        let data = [0xC0, 0, 0, 0, 0, 0, 0, 0];
        assert!(process_rx_frame(VICTRON_CHARGE_REQUEST, &data, &mut fb));
        assert!(fb.charge_allowed());
        assert!(fb.discharge_allowed());
        assert!(!fb.force_charge_request);
    }

    #[test]
    fn test_rx_charge_request_charge_only() {
        let mut fb = InverterFeedback::new();
        let data = [0x80, 0, 0, 0, 0, 0, 0, 0];
        assert!(process_rx_frame(VICTRON_CHARGE_REQUEST, &data, &mut fb));
        assert!(fb.charge_allowed());
        assert!(!fb.discharge_allowed());
    }

    #[test]
    fn test_rx_charge_request_discharge_only() {
        let mut fb = InverterFeedback::new();
        let data = [0x40, 0, 0, 0, 0, 0, 0, 0];
        assert!(process_rx_frame(VICTRON_CHARGE_REQUEST, &data, &mut fb));
        assert!(!fb.charge_allowed());
        assert!(fb.discharge_allowed());
    }

    #[test]
    fn test_rx_charge_request_force_charge() {
        let mut fb = InverterFeedback::new();
        let data = [0xD0, 0, 0, 0, 0, 0, 0, 0]; // 0x80 | 0x40 | 0x10
        assert!(process_rx_frame(VICTRON_CHARGE_REQUEST, &data, &mut fb));
        assert!(fb.force_charge_request);
    }

    #[test]
    fn test_rx_manufacturer_id() {
        let mut fb = InverterFeedback::new();
        let data = *b"PYLON   ";
        assert!(process_rx_frame(VICTRON_MANUFACTURER_ID, &data, &mut fb));
        // No state change, just acknowledged
        assert!(!fb.has_received_control);
    }

    #[test]
    fn test_rx_unknown_id() {
        let mut fb = InverterFeedback::new();
        let data = [0u8; 8];
        assert!(!process_rx_frame(0x123, &data, &mut fb));
    }

    #[test]
    fn test_rx_keepalive_resets_timer() {
        let mut fb = InverterFeedback::new();
        let data = [0u8; 8];

        process_rx_frame(VICTRON_GX_KEEPALIVE, &data, &mut fb);
        fb.tick(300_000); // 5 minutes
        assert!(fb.gx_alive);

        process_rx_frame(VICTRON_GX_KEEPALIVE, &data, &mut fb);
        assert_eq!(fb.last_heartbeat_ms, 0);
    }

    #[test]
    fn test_rx_sequence_keepalive_then_control() {
        let mut fb = InverterFeedback::new();

        // GX comes online
        process_rx_frame(VICTRON_GX_KEEPALIVE, &[0; 8], &mut fb);
        assert!(fb.gx_alive);
        assert!(!fb.has_received_control);

        // GX sends charge request
        process_rx_frame(VICTRON_CHARGE_REQUEST, &[0xC0, 0, 0, 0, 0, 0, 0, 0], &mut fb);
        assert!(fb.has_received_control);
        assert!(fb.charge_allowed());
        assert!(fb.discharge_allowed());

        // GX disables charge
        process_rx_frame(VICTRON_CHARGE_REQUEST, &[0x40, 0, 0, 0, 0, 0, 0, 0], &mut fb);
        assert!(!fb.charge_allowed());
        assert!(fb.discharge_allowed());
    }
}
