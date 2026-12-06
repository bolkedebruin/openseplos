//! XZH-LCD / Seplos ASCII RS485 display protocol.
//!
//! Implements the "Voltronic 485 Protocol" (entry #13 in the protocol dispatch table).
//! This is NOT Modbus — it uses the Seplos proprietary ASCII frame format over RS485
//! at 19200 baud.
//!
//! Frame format: `~VV AA CC DD 00 LLLL [hex data] CCCC \r`
//! - SOF: 0x7E (`~`)
//! - VV: version "20"
//! - AA: device address (2 hex chars)
//! - CC: CID1 "46"
//! - DD: CID2 = command byte in request, "00" in response
//! - LLLL: nibble-checksummed 12-bit data length
//! - hex data: binary payload encoded as uppercase hex pairs
//! - CCCC: 16-bit negated sum checksum (4 hex chars)
//! - CR: 0x0D

use crate::config::types::{BmsConfig, BmsRuntimeState};

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

const SOF: u8 = 0x7E; // '~'
const EOF: u8 = 0x0D; // CR
const CID1: u8 = 0x46; // 'F' — always 0x46 in Seplos V2

/// Maximum binary payload size (command 'a' telemetry = 49 bytes).
const MAX_PAYLOAD: usize = 49;

/// Maximum TX frame size: 13 header + 98 hex data + 4 checksum + 1 CR = 116.
const MAX_TX_FRAME: usize = 128;

/// Maximum RX frame size (firmware limit: 0x9F = 159).
pub const MAX_RX_FRAME: usize = 160;

// ---------------------------------------------------------------------------
// Helper: read packed fields safely
// ---------------------------------------------------------------------------

macro_rules! read_packed {
    ($ptr:expr, $field:ident) => {
        unsafe { core::ptr::addr_of!((*core::ptr::addr_of!(*$ptr)).$field).read_unaligned() }
    };
}

// ---------------------------------------------------------------------------
// Hex / checksum utilities
// ---------------------------------------------------------------------------

/// Convert a 4-bit nibble to an uppercase ASCII hex character.
fn nibble_to_hex(n: u8) -> u8 {
    let n = n & 0x0F;
    if n < 10 {
        b'0' + n
    } else {
        b'A' + (n - 10)
    }
}

/// Convert an ASCII hex character to a 4-bit nibble. Returns 0 for invalid chars.
fn hex_to_nibble(c: u8) -> u8 {
    match c {
        b'0'..=b'9' => c - b'0',
        b'A'..=b'F' => c - b'A' + 10,
        b'a'..=b'f' => c - b'a' + 10,
        _ => 0,
    }
}

/// Encode a byte as two uppercase hex ASCII characters (high nibble first).
fn byte_to_hex(b: u8) -> [u8; 2] {
    [nibble_to_hex(b >> 4), nibble_to_hex(b & 0x0F)]
}

/// Decode two hex ASCII characters into a byte.
fn hex_to_byte(hi: u8, lo: u8) -> u8 {
    (hex_to_nibble(hi) << 4) | hex_to_nibble(lo)
}

/// Seplos checksum: negate the sum of all bytes (two's complement, 16-bit).
/// Called on the frame bytes from position 1 (after SOF) through end of hex data.
fn checksum(data: &[u8]) -> u16 {
    let sum: u16 = data.iter().fold(0u16, |acc, &b| acc.wrapping_add(b as u16));
    (!sum).wrapping_add(1)
}

/// Encode the LENGTH field: nibble checksum in top nibble + 12-bit data length.
/// Returns 4 ASCII hex characters.
fn encode_length(data_len: u16) -> [u8; 4] {
    let n0 = (data_len & 0x0F) as u8;
    let n1 = ((data_len >> 4) & 0x0F) as u8;
    let n2 = ((data_len >> 8) & 0x0F) as u8;
    let chk = (0x10u8.wrapping_sub(n0.wrapping_add(n1).wrapping_add(n2))) & 0x0F;
    [
        nibble_to_hex(chk),
        nibble_to_hex(n2),
        nibble_to_hex(n1),
        nibble_to_hex(n0),
    ]
}

/// Decode and validate the LENGTH field. Returns the 12-bit data length, or None
/// if the nibble checksum is invalid.
fn decode_length(chars: &[u8; 4]) -> Option<u16> {
    let chk = hex_to_nibble(chars[0]);
    let n2 = hex_to_nibble(chars[1]);
    let n1 = hex_to_nibble(chars[2]);
    let n0 = hex_to_nibble(chars[3]);
    let sum = (chk.wrapping_add(n2).wrapping_add(n1).wrapping_add(n0)) & 0x0F;
    if sum != 0 {
        return None;
    }
    Some(((n2 as u16) << 8) | ((n1 as u16) << 4) | (n0 as u16))
}

// ---------------------------------------------------------------------------
// Frame errors
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    TooShort,
    BadStartMarker,
    BadEndMarker,
    BadLengthChecksum,
    BadFrameChecksum,
    AddressMismatch,
    BadCid1,
}

// ---------------------------------------------------------------------------
// Parsed request
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SeplosRequest {
    pub address: u8,
    pub cid2: u8, // command: 'O'=ping, 'a'=telemetry, 'b'=version, 'c'=config
}

// ---------------------------------------------------------------------------
// Frame parser
// ---------------------------------------------------------------------------

/// Parse a complete Seplos ASCII frame from a received buffer.
///
/// Expected wire format:
/// ```text
/// ~ 2 0 AA CC DD 0 0 LLLL [hex data] CCCC \r
/// 0 1 2 34 56 78 9 10 1112 13..        ..  N
/// ```
pub fn parse_frame(buf: &[u8], expected_addr: u8) -> Result<SeplosRequest, FrameError> {
    // Minimum frame: SOF(1) + header(12) + checksum(4) + CR(1) = 18
    if buf.len() < 18 {
        return Err(FrameError::TooShort);
    }

    // SOF
    if buf[0] != SOF {
        return Err(FrameError::BadStartMarker);
    }

    // CR at end
    if buf[buf.len() - 1] != EOF {
        return Err(FrameError::BadEndMarker);
    }

    // Address (positions 3-4)
    let addr = hex_to_byte(buf[3], buf[4]);
    if addr != expected_addr {
        return Err(FrameError::AddressMismatch);
    }

    // CID1 (positions 5-6) must be "46"
    let cid1 = hex_to_byte(buf[5], buf[6]);
    if cid1 != CID1 {
        return Err(FrameError::BadCid1);
    }

    // CID2 (positions 7-8) = command
    let cid2 = hex_to_byte(buf[7], buf[8]);

    // Length field (positions 11-14, after "00" padding at 9-10)
    let len_chars: [u8; 4] = [buf[11], buf[12], buf[13], buf[14]];
    let data_len = decode_length(&len_chars).ok_or(FrameError::BadLengthChecksum)?;

    // Header is 15 bytes (positions 0-14), then hex data, then 4 checksum + CR
    let expected_len = 15 + data_len as usize + 4 + 1;
    if buf.len() < expected_len {
        return Err(FrameError::TooShort);
    }

    // Verify checksum: sum bytes 1..(15 + data_len), compare to 4-char checksum field
    let chk_start = 15 + data_len as usize;
    let computed = checksum(&buf[1..chk_start]);
    let received = ((hex_to_nibble(buf[chk_start]) as u16) << 12)
        | ((hex_to_nibble(buf[chk_start + 1]) as u16) << 8)
        | ((hex_to_nibble(buf[chk_start + 2]) as u16) << 4)
        | (hex_to_nibble(buf[chk_start + 3]) as u16);

    if computed != received {
        return Err(FrameError::BadFrameChecksum);
    }

    Ok(SeplosRequest { address: addr, cid2 })
}

// ---------------------------------------------------------------------------
// Frame builder
// ---------------------------------------------------------------------------

/// Build a Seplos ASCII response frame.
///
/// `addr`: device address (0-255)
/// `payload`: binary data bytes (will be hex-encoded)
/// `out`: output buffer (must be large enough: 13 + payload.len()*2 + 4 + 1)
///
/// Returns the number of bytes written to `out`.
pub fn build_response(addr: u8, payload: &[u8], out: &mut [u8]) -> usize {
    let hex_data_len = (payload.len() * 2) as u16;

    // Header (13 bytes)
    out[0] = SOF;
    out[1] = b'2';
    out[2] = b'0';
    let addr_hex = byte_to_hex(addr);
    out[3] = addr_hex[0];
    out[4] = addr_hex[1];
    out[5] = b'4'; // CID1 = 0x46
    out[6] = b'6';
    out[7] = b'0'; // CID2 = 0x00 (success)
    out[8] = b'0';
    out[9] = b'0'; // padding
    out[10] = b'0';
    let len_field = encode_length(hex_data_len);
    out[11] = len_field[0];
    out[12] = len_field[1];
    out[13] = len_field[2];
    out[14] = len_field[3];

    // Hex-encoded data
    let mut pos = 15;
    for &b in payload {
        let hex = byte_to_hex(b);
        out[pos] = hex[0];
        out[pos + 1] = hex[1];
        pos += 2;
    }

    // Checksum over bytes 1..(15 + hex_data_len)
    let chk = checksum(&out[1..pos]);
    out[pos] = nibble_to_hex((chk >> 12) as u8);
    out[pos + 1] = nibble_to_hex((chk >> 8) as u8);
    out[pos + 2] = nibble_to_hex((chk >> 4) as u8);
    out[pos + 3] = nibble_to_hex(chk as u8);
    pos += 4;

    // EOF
    out[pos] = EOF;
    pos += 1;

    pos
}

// ---------------------------------------------------------------------------
// Command handlers
// ---------------------------------------------------------------------------

/// Handle a parsed Seplos request and build the response frame.
/// Returns the number of bytes written to `out`.
pub fn handle_command(
    req: &SeplosRequest,
    runtime: &BmsRuntimeState,
    config: &BmsConfig,
    out: &mut [u8],
) -> usize {
    let mut payload = [0u8; MAX_PAYLOAD];
    let payload_len = match req.cid2 {
        b'O' => 0, // Ping: empty response
        b'a' => build_telemetry_payload(runtime, &mut payload),
        b'b' => build_version_payload(config, &mut payload),
        b'c' => build_config_payload(config, &mut payload),
        _ => return 0, // Unknown command: no response
    };
    build_response(req.address, &payload[..payload_len], out)
}

/// Build telemetry payload (command 'a'): 49 binary bytes.
///
/// All multi-byte values are big-endian. Matches the firmware's response format.
fn build_telemetry_payload(runtime: &BmsRuntimeState, out: &mut [u8]) -> usize {
    let pack_voltage = read_packed!(runtime, pack_voltage);
    let pack_current = read_packed!(runtime, pack_current) as u16;
    let soc_permille = read_packed!(runtime, soc_permille);
    let remaining_cap = read_packed!(runtime, remaining_capacity_wh);
    let full_cap = read_packed!(runtime, full_charge_capacity_wh);
    let charge_state = read_packed!(runtime, charge_discharge_state);
    let cycle_count = read_packed!(runtime, cycle_count);
    let max_cell_v = read_packed!(runtime, max_cell_voltage);
    let min_cell_v = read_packed!(runtime, min_cell_voltage);
    let charge_limit = read_packed!(runtime, can_charge_limit);
    let discharge_limit = read_packed!(runtime, can_discharge_limit);

    // Find max/min cell voltage indices (1-based)
    let cell_voltages = read_packed!(runtime, cell_voltages);
    let max_cell_idx = find_max_index(&cell_voltages) as u16 + 1;
    let min_cell_idx = find_min_index(&cell_voltages) as u16 + 1;

    // Temperature data
    let ntc_temperatures = read_packed!(runtime, ntc_temperatures);
    let temp_sensor_count = read_packed!(runtime, temp_sensor_count);

    // SOC as percentage byte
    let soc_pct = (soc_permille / 10) as u8;

    let mut i = 0;

    // [0-1] Pack voltage (BE)
    put_be16(out, &mut i, pack_voltage);
    // [2-3] Pack current (BE)
    put_be16(out, &mut i, pack_current);
    // [4] SOC percent
    out[i] = soc_pct;
    i += 1;
    // [5-6] Remaining capacity (BE)
    put_be16(out, &mut i, remaining_cap);
    // [7-8] Full charge capacity (BE)
    put_be16(out, &mut i, full_cap);
    // [9] Charge/discharge state
    out[i] = charge_state;
    i += 1;
    // [10] Cycle count (low byte)
    out[i] = cycle_count as u8;
    i += 1;
    // [11-12] Max cell voltage (BE)
    put_be16(out, &mut i, max_cell_v);
    // [13-14] Max cell voltage index (BE, 1-based)
    put_be16(out, &mut i, max_cell_idx);
    // [15-16] Min cell voltage (BE)
    put_be16(out, &mut i, min_cell_v);
    // [17-18] Min cell voltage index (BE, 1-based)
    put_be16(out, &mut i, min_cell_idx);
    // [19-20] Charge current limit (BE)
    put_be16(out, &mut i, charge_limit);
    // [21-22] Discharge current limit (BE)
    put_be16(out, &mut i, discharge_limit);
    // [23-24] Temp sensor index 1 (BE, 1-based)
    put_be16(out, &mut i, 1);
    // [25-26] Temp value 1 (BE)
    put_be16(out, &mut i, ntc_temperatures[0] as u16);
    // [27-28] Temp sensor index 2 (BE, 1-based)
    put_be16(out, &mut i, 2);
    // [29-30] Temp value 2 (BE)
    put_be16(out, &mut i, ntc_temperatures[1] as u16);
    // [31-32] Temp value 3 (BE)
    put_be16(out, &mut i, ntc_temperatures[2] as u16);
    // [33-34] Temp/cell index 3 (BE, 1-based)
    put_be16(out, &mut i, 3);
    // [35-36] Temp value 4 (BE)
    put_be16(out, &mut i, ntc_temperatures[3] as u16);
    // [37-38] Temp/cell index 4 or sensor count (BE)
    put_be16(out, &mut i, temp_sensor_count);

    // [39-48] Repeat of charge/discharge limits + temp indices (firmware pattern)
    put_be16(out, &mut i, charge_limit);
    put_be16(out, &mut i, discharge_limit);
    put_be16(out, &mut i, 1);
    put_be16(out, &mut i, ntc_temperatures[0] as u16);
    put_be16(out, &mut i, 2);

    debug_assert_eq!(i, 49);
    i
}

/// Build version payload (command 'b'): 4 binary bytes from config+0x1E..0x21.
/// +0x1E = cell_uv_alarm_release_mv, +0x20 = cell_uv_alarm2_mv (reinterpreted as version)
fn build_version_payload(config: &BmsConfig, out: &mut [u8]) -> usize {
    let v1 = read_packed!(config, cell_uv_alarm_release_mv);  // config+0x1E
    let v2 = read_packed!(config, cell_uv_alarm2_mv);         // config+0x20
    out[0] = (v1 & 0xFF) as u8;         // major
    out[1] = ((v1 >> 8) & 0xFF) as u8;  // minor
    out[2] = (v2 & 0xFF) as u8;         // patch
    out[3] = ((v2 >> 8) & 0xFF) as u8;  // build
    4
}

/// Build config summary payload (command 'c'): 9 binary bytes.
///
/// | Bytes | Source | Description |
/// |-------|--------|-------------|
/// | 0-1   | config+0x16 | Cell OV alarm release (BE) |
/// | 2-3   | config+0x18 | Cell OV alarm 2 (BE) |
/// | 4-5   | config+0x1C | Cell UV alarm (BE) |
/// | 6-7   | config+0x1A | Cell OV threshold (BE) |
/// | 8     | config+0x22 | Cell UV threshold low byte |
fn build_config_payload(config: &BmsConfig, out: &mut [u8]) -> usize {
    let ovp_threshold = read_packed!(config, cell_ov_alarm_release_mv); // config+0x16
    let ovp_release = read_packed!(config, cell_ov_alarm2_mv);         // config+0x18
    let uvp_threshold = read_packed!(config, cell_uv_alarm_mv);        // config+0x1C
    let uvp_release = read_packed!(config, cell_ov_threshold_mv);      // config+0x1A
    let cell_count = (read_packed!(config, cell_uv_threshold_mv) & 0xFF) as u8; // config+0x22

    let mut i = 0;
    put_be16(out, &mut i, ovp_threshold);
    put_be16(out, &mut i, ovp_release);
    put_be16(out, &mut i, uvp_threshold);
    put_be16(out, &mut i, uvp_release);
    out[i] = cell_count;
    i += 1;

    debug_assert_eq!(i, 9);
    i
}

// ---------------------------------------------------------------------------
// Utility helpers
// ---------------------------------------------------------------------------

/// Write a u16 in big-endian to `out[*pos]`, advancing `*pos` by 2.
fn put_be16(out: &mut [u8], pos: &mut usize, val: u16) {
    out[*pos] = (val >> 8) as u8;
    out[*pos + 1] = val as u8;
    *pos += 2;
}

/// Find the index of the maximum value in a u16 array.
fn find_max_index(arr: &[u16; 16]) -> usize {
    let mut max_idx = 0;
    for i in 1..8 {
        if arr[i] > arr[max_idx] {
            max_idx = i;
        }
    }
    max_idx
}

/// Find the index of the minimum non-zero value in a u16 array.
/// If all values are zero, returns 0.
fn find_min_index(arr: &[u16; 16]) -> usize {
    let mut min_idx = 0;
    for i in 1..8 {
        if arr[i] != 0 && (arr[min_idx] == 0 || arr[i] < arr[min_idx]) {
            min_idx = i;
        }
    }
    min_idx
}

// ---------------------------------------------------------------------------
// Embassy async task (HAL-only)
// ---------------------------------------------------------------------------

#[cfg(feature = "hal")]
mod hal_task {
    use super::*;
    use embassy_stm32::mode::Async;
    use embassy_stm32::usart::Uart;

    /// XZH-LCD display protocol task.
    ///
    /// Listens for Seplos ASCII requests on USART2 (RS485 #2) at 19200 baud
    /// and responds with telemetry, version, or config data.
    #[embassy_executor::task]
    pub async fn xzh_lcd_task(
        mut uart: Uart<'static, Async>,
        runtime: &'static BmsRuntimeState,
        config: &'static BmsConfig,
        slave_addr: u8,
    ) {
        let mut rx_buf = [0u8; MAX_RX_FRAME];
        let mut tx_buf = [0u8; MAX_TX_FRAME];

        loop {
            match uart.read_until_idle(&mut rx_buf).await {
                Ok(n) if n >= 18 => {
                    let req = match parse_frame(&rx_buf[..n], slave_addr) {
                        Ok(req) => req,
                        Err(FrameError::AddressMismatch) => continue,
                        Err(_) => continue,
                    };
                    let tx_len = handle_command(&req, runtime, config, &mut tx_buf);
                    if tx_len > 0 {
                        let _ = uart.write(&tx_buf[..tx_len]).await;
                    }
                }
                _ => continue,
            }
        }
    }
}

#[cfg(feature = "hal")]
pub use hal_task::xzh_lcd_task;

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::MaybeUninit;

    fn zeroed_runtime() -> BmsRuntimeState {
        unsafe { MaybeUninit::zeroed().assume_init() }
    }

    fn zeroed_config() -> BmsConfig {
        unsafe { MaybeUninit::zeroed().assume_init() }
    }

    macro_rules! set_packed {
        ($obj:expr, $field:ident, $val:expr) => {
            unsafe {
                core::ptr::addr_of_mut!((*core::ptr::addr_of_mut!($obj)).$field)
                    .write_unaligned($val);
            }
        };
    }

    // -------------------------------------------------------------------
    // Hex utilities
    // -------------------------------------------------------------------

    #[test]
    fn test_nibble_to_hex() {
        assert_eq!(nibble_to_hex(0), b'0');
        assert_eq!(nibble_to_hex(9), b'9');
        assert_eq!(nibble_to_hex(10), b'A');
        assert_eq!(nibble_to_hex(15), b'F');
    }

    #[test]
    fn test_hex_to_nibble() {
        assert_eq!(hex_to_nibble(b'0'), 0);
        assert_eq!(hex_to_nibble(b'9'), 9);
        assert_eq!(hex_to_nibble(b'A'), 10);
        assert_eq!(hex_to_nibble(b'F'), 15);
        assert_eq!(hex_to_nibble(b'a'), 10);
        assert_eq!(hex_to_nibble(b'f'), 15);
    }

    #[test]
    fn test_byte_to_hex() {
        assert_eq!(byte_to_hex(0x00), [b'0', b'0']);
        assert_eq!(byte_to_hex(0xFF), [b'F', b'F']);
        assert_eq!(byte_to_hex(0xAB), [b'A', b'B']);
        assert_eq!(byte_to_hex(0x3C), [b'3', b'C']);
    }

    #[test]
    fn test_hex_to_byte() {
        assert_eq!(hex_to_byte(b'0', b'0'), 0x00);
        assert_eq!(hex_to_byte(b'F', b'F'), 0xFF);
        assert_eq!(hex_to_byte(b'A', b'B'), 0xAB);
    }

    // -------------------------------------------------------------------
    // Checksum
    // -------------------------------------------------------------------

    #[test]
    fn test_checksum_zero() {
        assert_eq!(checksum(&[]), 0);
    }

    #[test]
    fn test_checksum_single() {
        // ~(0x41) + 1 = ~65 + 1 = 0xFF3F + 1 - wait, u16:
        // !0x0041 = 0xFFBE, +1 = 0xFFBF
        assert_eq!(checksum(&[0x41]), 0xFFBF);
    }

    #[test]
    fn test_checksum_negation() {
        // sum of bytes = S, checksum = (-S) & 0xFFFF
        // so sum + checksum = 0 (mod 2^16)
        let data = b"20004600008062";
        let chk = checksum(data);
        let total: u16 = data.iter().fold(0u16, |a, &b| a.wrapping_add(b as u16));
        assert_eq!(total.wrapping_add(chk), 0);
    }

    // -------------------------------------------------------------------
    // Length field encoding/decoding
    // -------------------------------------------------------------------

    #[test]
    fn test_encode_length_zero() {
        let enc = encode_length(0);
        // nibbles: 0, 0, 0; chk = (16 - 0) & 0xF = 0
        // So top nibble = 0, giving "0000"
        assert_eq!(enc, [b'0', b'0', b'0', b'0']);
    }

    #[test]
    fn test_encode_decode_roundtrip() {
        for len in [0u16, 8, 0x12, 0x62, 0x100, 0xFFF] {
            let enc = encode_length(len);
            let dec = decode_length(&enc).unwrap();
            assert_eq!(dec, len, "roundtrip failed for {:#06X}", len);
        }
    }

    #[test]
    fn test_encode_length_0x62() {
        // 0x62: n0=2, n1=6, n2=0, sum=8, chk=(16-8)&F=8
        let enc = encode_length(0x62);
        assert_eq!(enc, [b'8', b'0', b'6', b'2']);
    }

    #[test]
    fn test_decode_length_bad_checksum() {
        // "1234" — nibbles 1,2,3,4 sum = 10 != 0
        assert_eq!(decode_length(b"1234"), None);
    }

    // -------------------------------------------------------------------
    // Frame builder
    // -------------------------------------------------------------------

    #[test]
    fn test_build_response_ping() {
        let mut out = [0u8; MAX_TX_FRAME];
        let n = build_response(0x01, &[], &mut out);

        // Header: ~20014600 00 + length(0000) + checksum + CR
        assert_eq!(out[0], SOF);
        assert_eq!(&out[1..3], b"20");
        assert_eq!(&out[3..5], b"01"); // address
        assert_eq!(&out[5..7], b"46"); // CID1
        assert_eq!(&out[7..9], b"00"); // CID2 = success
        assert_eq!(&out[9..11], b"00"); // padding
        // Length = 0 hex chars → encode_length(0)
        assert_eq!(out[n - 1], EOF);
        assert!(n >= 20); // header(15) + checksum(4) + CR(1)
    }

    #[test]
    fn test_build_response_data() {
        let mut out = [0u8; MAX_TX_FRAME];
        let payload = [0xAB, 0xCD];
        let n = build_response(0x00, &payload, &mut out);

        // Hex data should be "ABCD" at positions 15-18
        assert_eq!(&out[15..19], b"ABCD");
        assert_eq!(out[n - 1], EOF);
    }

    #[test]
    fn test_build_response_checksum_valid() {
        let mut out = [0u8; MAX_TX_FRAME];
        let payload = [0x42];
        let n = build_response(0x01, &payload, &mut out);

        // Verify checksum: sum bytes 1..chk_start should negate to the checksum field
        let chk_start = n - 5; // 4 checksum chars + 1 CR
        let computed = checksum(&out[1..chk_start]);
        let received = ((hex_to_nibble(out[chk_start]) as u16) << 12)
            | ((hex_to_nibble(out[chk_start + 1]) as u16) << 8)
            | ((hex_to_nibble(out[chk_start + 2]) as u16) << 4)
            | (hex_to_nibble(out[chk_start + 3]) as u16);
        assert_eq!(computed, received);
    }

    // -------------------------------------------------------------------
    // Frame parser
    // -------------------------------------------------------------------

    /// Build a request frame for testing.
    fn build_test_request(addr: u8, cid2: u8) -> ([u8; MAX_RX_FRAME], usize) {
        let mut buf = [0u8; MAX_RX_FRAME];
        buf[0] = SOF;
        buf[1] = b'2';
        buf[2] = b'0';
        let ah = byte_to_hex(addr);
        buf[3] = ah[0];
        buf[4] = ah[1];
        buf[5] = b'4'; // CID1
        buf[6] = b'6';
        let ch = byte_to_hex(cid2);
        buf[7] = ch[0];
        buf[8] = ch[1];
        buf[9] = b'0'; // padding
        buf[10] = b'0';
        let len = encode_length(0);
        buf[11] = len[0];
        buf[12] = len[1];
        buf[13] = len[2];
        buf[14] = len[3];
        // Checksum over bytes 1..15
        let chk = checksum(&buf[1..15]);
        buf[15] = nibble_to_hex((chk >> 12) as u8);
        buf[16] = nibble_to_hex((chk >> 8) as u8);
        buf[17] = nibble_to_hex((chk >> 4) as u8);
        buf[18] = nibble_to_hex(chk as u8);
        buf[19] = EOF;
        (buf, 20)
    }

    #[test]
    fn test_parse_ping_request() {
        let (buf, n) = build_test_request(0x01, b'O');
        let req = parse_frame(&buf[..n], 0x01).unwrap();
        assert_eq!(req.address, 0x01);
        assert_eq!(req.cid2, b'O');
    }

    #[test]
    fn test_parse_telemetry_request() {
        let (buf, n) = build_test_request(0x00, b'a');
        let req = parse_frame(&buf[..n], 0x00).unwrap();
        assert_eq!(req.cid2, b'a');
    }

    #[test]
    fn test_parse_address_mismatch() {
        let (buf, n) = build_test_request(0x01, b'a');
        assert_eq!(
            parse_frame(&buf[..n], 0x02),
            Err(FrameError::AddressMismatch)
        );
    }

    #[test]
    fn test_parse_too_short() {
        assert_eq!(parse_frame(&[SOF; 5], 0x00), Err(FrameError::TooShort));
    }

    #[test]
    fn test_parse_bad_start() {
        let mut buf = [0u8; 20];
        buf[0] = b'X';
        buf[19] = EOF;
        assert_eq!(parse_frame(&buf, 0x00), Err(FrameError::BadStartMarker));
    }

    #[test]
    fn test_parse_bad_checksum() {
        let (mut buf, n) = build_test_request(0x01, b'a');
        buf[16] ^= 0xFF; // corrupt checksum
        assert_eq!(
            parse_frame(&buf[..n], 0x01),
            Err(FrameError::BadFrameChecksum)
        );
    }

    // -------------------------------------------------------------------
    // Command handler
    // -------------------------------------------------------------------

    #[test]
    fn test_handle_ping() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let req = SeplosRequest {
            address: 0x01,
            cid2: b'O',
        };
        let mut out = [0u8; MAX_TX_FRAME];
        let n = handle_command(&req, &rt, &cfg, &mut out);
        assert!(n > 0);
        assert_eq!(out[0], SOF);
        assert_eq!(out[n - 1], EOF);
        // Empty payload → length field should encode 0
    }

    #[test]
    fn test_handle_telemetry() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, pack_voltage, 5120u16);
        set_packed!(rt, pack_current, 100i16);
        set_packed!(rt, soc_permille, 850i16);

        let cfg = zeroed_config();
        let req = SeplosRequest {
            address: 0x01,
            cid2: b'a',
        };
        let mut out = [0u8; MAX_TX_FRAME];
        let n = handle_command(&req, &rt, &cfg, &mut out);
        assert!(n > 0);
        assert_eq!(out[0], SOF);
        assert_eq!(out[n - 1], EOF);

        // 49 binary bytes → 98 hex chars → length field = 0x62
        // Verify length field encodes 0x62
        let len_chars: [u8; 4] = [out[11], out[12], out[13], out[14]];
        let data_len = decode_length(&len_chars).unwrap();
        assert_eq!(data_len, 0x62);

        // First 2 hex chars = pack_voltage BE = 0x1400 → "1400"
        assert_eq!(&out[15..19], b"1400");
    }

    #[test]
    fn test_handle_version() {
        let mut cfg = zeroed_config();
        // Version at config+0x1E (cell_uv_alarm_release_mv) and +0x20 (cell_uv_alarm2_mv)
        cfg.cell_uv_alarm_release_mv = 0x0401;  // major=0x01, minor=0x04
        cfg.cell_uv_alarm2_mv = 0x0C03;         // patch=0x03, build=0x0C

        let rt = zeroed_runtime();
        let req = SeplosRequest {
            address: 0x00,
            cid2: b'b',
        };
        let mut out = [0u8; MAX_TX_FRAME];
        let n = handle_command(&req, &rt, &cfg, &mut out);
        assert!(n > 0);

        // 4 binary bytes → 8 hex chars
        let len_chars: [u8; 4] = [out[11], out[12], out[13], out[14]];
        assert_eq!(decode_length(&len_chars).unwrap(), 8);

        // Data: "0104030C"
        assert_eq!(&out[15..23], b"0104030C");
    }

    #[test]
    fn test_handle_config() {
        let mut cfg = zeroed_config();
        // config+0x16 = cell_ov_alarm_release_mv = OVP threshold
        cfg.cell_ov_alarm_release_mv = 0x0FD0; // 4048
        // config+0x22 = cell_uv_threshold_mv low byte = cell count
        cfg.cell_uv_threshold_mv = 4;

        let rt = zeroed_runtime();
        let req = SeplosRequest {
            address: 0x00,
            cid2: b'c',
        };
        let mut out = [0u8; MAX_TX_FRAME];
        let n = handle_command(&req, &rt, &cfg, &mut out);
        assert!(n > 0);

        // 9 binary bytes → 18 hex chars = 0x12
        let len_chars: [u8; 4] = [out[11], out[12], out[13], out[14]];
        assert_eq!(decode_length(&len_chars).unwrap(), 0x12);

        // First 2 bytes = OVP threshold BE: 0x0FD0 → "0FD0"
        assert_eq!(&out[15..19], b"0FD0");

        // Last byte = cell count: 4 → "04"
        // Position: 15 + 16 (8 u16 values = 16 hex chars) = 31
        assert_eq!(&out[31..33], b"04");
    }

    #[test]
    fn test_handle_unknown_command() {
        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let req = SeplosRequest {
            address: 0x00,
            cid2: b'Z',
        };
        let mut out = [0u8; MAX_TX_FRAME];
        let n = handle_command(&req, &rt, &cfg, &mut out);
        assert_eq!(n, 0);
    }

    // -------------------------------------------------------------------
    // Roundtrip: build request → parse → handle → verify response
    // -------------------------------------------------------------------

    #[test]
    fn test_roundtrip_ping() {
        let (buf, n) = build_test_request(0x01, b'O');
        let req = parse_frame(&buf[..n], 0x01).unwrap();

        let rt = zeroed_runtime();
        let cfg = zeroed_config();
        let mut out = [0u8; MAX_TX_FRAME];
        let tx_n = handle_command(&req, &rt, &cfg, &mut out);
        assert!(tx_n > 0);

        // Verify response frame integrity: SOF, CR, valid checksum
        assert_eq!(out[0], SOF);
        assert_eq!(out[tx_n - 1], EOF);

        let len_chars: [u8; 4] = [out[11], out[12], out[13], out[14]];
        let data_len = decode_length(&len_chars).unwrap();
        assert_eq!(data_len, 0); // ping = empty

        let chk_start = 15 + data_len as usize;
        let computed = checksum(&out[1..chk_start]);
        let received = ((hex_to_nibble(out[chk_start]) as u16) << 12)
            | ((hex_to_nibble(out[chk_start + 1]) as u16) << 8)
            | ((hex_to_nibble(out[chk_start + 2]) as u16) << 4)
            | (hex_to_nibble(out[chk_start + 3]) as u16);
        assert_eq!(computed, received);
    }

    // -------------------------------------------------------------------
    // Telemetry payload details
    // -------------------------------------------------------------------

    #[test]
    fn test_telemetry_payload_size() {
        let rt = zeroed_runtime();
        let mut payload = [0u8; MAX_PAYLOAD];
        let n = build_telemetry_payload(&rt, &mut payload);
        assert_eq!(n, 49);
    }

    #[test]
    fn test_telemetry_payload_voltage_current() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, pack_voltage, 0x1400u16); // 51.2V
        set_packed!(rt, pack_current, 0x0064i16); // 1A

        let mut payload = [0u8; MAX_PAYLOAD];
        build_telemetry_payload(&rt, &mut payload);

        // Bytes 0-1: pack_voltage BE
        assert_eq!(payload[0], 0x14);
        assert_eq!(payload[1], 0x00);
        // Bytes 2-3: pack_current BE
        assert_eq!(payload[2], 0x00);
        assert_eq!(payload[3], 0x64);
    }

    #[test]
    fn test_telemetry_payload_soc() {
        let mut rt = zeroed_runtime();
        set_packed!(rt, soc_permille, 850i16);

        let mut payload = [0u8; MAX_PAYLOAD];
        build_telemetry_payload(&rt, &mut payload);

        assert_eq!(payload[4], 85); // 850 / 10 = 85%
    }

    #[test]
    fn test_telemetry_max_min_cell_index() {
        let mut rt = zeroed_runtime();
        let mut voltages = [3300u16; 16];
        voltages[2] = 3500; // max at index 2
        voltages[5] = 3100; // min at index 5
        set_packed!(rt, cell_voltages, voltages);
        set_packed!(rt, max_cell_voltage, 3500u16);
        set_packed!(rt, min_cell_voltage, 3100u16);

        let mut payload = [0u8; MAX_PAYLOAD];
        build_telemetry_payload(&rt, &mut payload);

        // Max cell index at bytes 13-14 (BE, 1-based) = 3
        let max_idx = u16::from_be_bytes([payload[13], payload[14]]);
        assert_eq!(max_idx, 3); // index 2 + 1

        // Min cell index at bytes 17-18 (BE, 1-based) = 6
        let min_idx = u16::from_be_bytes([payload[17], payload[18]]);
        assert_eq!(min_idx, 6); // index 5 + 1
    }

    // -------------------------------------------------------------------
    // find_max_index / find_min_index
    // -------------------------------------------------------------------

    #[test]
    fn test_find_max_index() {
        let arr = [100, 200, 300, 250, 150, 50, 275, 300, 0, 0, 0, 0, 0, 0, 0, 0];
        assert_eq!(find_max_index(&arr), 2); // first 300 at index 2
    }

    #[test]
    fn test_find_min_index_nonzero() {
        let arr = [100, 200, 50, 250, 150, 0, 275, 300, 0, 0, 0, 0, 0, 0, 0, 0];
        assert_eq!(find_min_index(&arr), 2); // 50 at index 2 (skips 0 at 5)
    }

    #[test]
    fn test_find_min_index_all_zero() {
        let arr = [0u16; 16];
        assert_eq!(find_min_index(&arr), 0);
    }
}
