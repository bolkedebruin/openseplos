use crate::comms::modbus::crc::modbus_crc16;

/// Parsed Modbus RTU request.
#[derive(Debug, PartialEq)]
pub struct ModbusRequest<'a> {
    pub slave_addr: u8,
    pub function_code: u8,
    pub register_addr: u16,
    pub register_count: u16,
    pub data: &'a [u8], // FC10/FC0F write payload (empty for reads)
}

/// Modbus RTU frame errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "hal", derive(defmt::Format))]
pub enum RtuError {
    TooShort,
    CrcMismatch,
    AddressMismatch,
    UnsupportedFc,
    InvalidFrame,
}

/// Checks the CRC and the slave address and splits a request frame.
///
/// Accepts frames addressed to `slave_addr` only. 0xE0 is not a broadcast:
/// in C it is the display bus's fixed address (USART2), which that port's
/// task passes as `slave_addr`; the PC port (UART4) ignores it (C byte
/// parser 0x080136C8).
///
/// Frames (big endian, CRC little endian):
/// - FC01 / FC04 (read): `addr fc start(2) count(2) crc(2)`
/// - FC0F / FC10 (write): `addr fc start(2) count(2) bytes(1) data... crc(2)`
pub fn parse_request(buf: &[u8], slave_addr: u8) -> Result<ModbusRequest<'_>, RtuError> {
    if buf.len() < 4 {
        return Err(RtuError::TooShort);
    }
    let payload = &buf[..buf.len() - 2];
    let received_crc = u16::from_le_bytes([buf[buf.len() - 2], buf[buf.len() - 1]]);
    if received_crc != modbus_crc16(payload) {
        return Err(RtuError::CrcMismatch);
    }
    if buf[0] != slave_addr {
        return Err(RtuError::AddressMismatch);
    }
    use crate::comms::modbus::map::fc::*;
    let fc = buf[1];
    let data: &[u8] = match fc {
        READ_COILS | READ_INPUT_REGISTERS if payload.len() >= 6 => &[],
        WRITE_COILS | WRITE_REGISTERS if payload.len() >= 7 => {
            let n = buf[6] as usize;
            // The byte count must cover the registers (coils) written. C
            // reads its receive buffer past a short count, the bytes of an
            // earlier frame; zeros instead would let one short frame with a
            // valid CRC zero the config page and save it. Dropped like a
            // bad frame (no reply).
            let count = u16::from_be_bytes([buf[4], buf[5]]) as usize;
            let needed = if fc == WRITE_REGISTERS { 2 * count } else { count.div_ceil(8) };
            if n < needed {
                return Err(RtuError::InvalidFrame);
            }
            payload.get(7..7 + n).ok_or(RtuError::InvalidFrame)?
        }
        READ_COILS | READ_INPUT_REGISTERS | WRITE_COILS | WRITE_REGISTERS => return Err(RtuError::InvalidFrame),
        _ => return Err(RtuError::UnsupportedFc),
    };
    Ok(ModbusRequest {
        slave_addr: buf[0],
        function_code: fc,
        register_addr: u16::from_be_bytes([buf[2], buf[3]]),
        register_count: u16::from_be_bytes([buf[4], buf[5]]),
        data,
    })
}

/// Build a read response: [addr][fc][byte_count][data...][crc_lo][crc_hi]
/// Returns the number of bytes written to `out`.
/// Data that does not fit (a byte count above 255, or `out`) answers
/// exception 04 instead: no reader returns that much today (the largest
/// reply is 250 bytes), but a slice past `out` would be a panic and a
/// count above 255 a wrong frame.
pub fn build_read_response(slave_addr: u8, fc: u8, data: &[u8], out: &mut [u8]) -> usize {
    let len = 3 + data.len() + 2; // header + data + CRC
    if data.len() > 255 || out.len() < len {
        return build_error_response(slave_addr, fc, crate::comms::modbus::map::exception::SLAVE_FAILURE, out);
    }

    out[0] = slave_addr;
    out[1] = fc;
    out[2] = data.len() as u8;
    out[3..3 + data.len()].copy_from_slice(data);

    let crc = modbus_crc16(&out[..3 + data.len()]);
    let crc_pos = 3 + data.len();
    out[crc_pos] = crc as u8; // low byte first
    out[crc_pos + 1] = (crc >> 8) as u8;

    len
}

/// Build a write response echo: [addr][fc][addr_hi][addr_lo][count_hi][count_lo][crc_lo][crc_hi]
/// Returns the number of bytes written to `out`.
pub fn build_write_response(
    slave_addr: u8,
    fc: u8,
    reg_addr: u16,
    reg_count: u16,
    out: &mut [u8],
) -> usize {
    debug_assert!(out.len() >= 8);

    out[0] = slave_addr;
    out[1] = fc;
    out[2] = (reg_addr >> 8) as u8;
    out[3] = reg_addr as u8;
    out[4] = (reg_count >> 8) as u8;
    out[5] = reg_count as u8;

    let crc = modbus_crc16(&out[..6]);
    out[6] = crc as u8;
    out[7] = (crc >> 8) as u8;

    8
}

/// Build an error response: [addr][fc|0x80][error_code][crc_lo][crc_hi]
/// Returns the number of bytes written to `out`.
pub fn build_error_response(slave_addr: u8, fc: u8, error_code: u8, out: &mut [u8]) -> usize {
    debug_assert!(out.len() >= 5);

    out[0] = slave_addr;
    out[1] = fc | crate::comms::modbus::map::fc::EXCEPTION;
    out[2] = error_code;

    let crc = modbus_crc16(&out[..3]);
    out[3] = crc as u8;
    out[4] = (crc >> 8) as u8;

    5
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Helper: append CRC to a frame payload and return full frame.
    fn frame_with_crc(payload: &[u8]) -> Vec<u8> {
        let mut frame = payload.to_vec();
        let crc = modbus_crc16(payload);
        frame.push(crc as u8);
        frame.push((crc >> 8) as u8);
        frame
    }

    // ── parse_request ──────────────────────────────────────────────────

    #[test]
    fn test_parse_fc04_read_input_registers() {
        // Slave 1, FC04, start 0x1000, count 0x0012
        let frame = frame_with_crc(&[0x01, 0x04, 0x10, 0x00, 0x00, 0x12]);
        let req = parse_request(&frame, 1).unwrap();
        assert_eq!(req.slave_addr, 1);
        assert_eq!(req.function_code, 0x04);
        assert_eq!(req.register_addr, 0x1000);
        assert_eq!(req.register_count, 0x0012);
        assert!(req.data.is_empty());
    }

    #[test]
    fn test_parse_fc01_read_coils() {
        let frame = frame_with_crc(&[0x01, 0x01, 0x12, 0x00, 0x00, 0x10]);
        let req = parse_request(&frame, 1).unwrap();
        assert_eq!(req.function_code, 0x01);
        assert_eq!(req.register_addr, 0x1200);
        assert_eq!(req.register_count, 0x0010);
    }

    #[test]
    fn test_parse_fc10_write_registers() {
        // Slave 1, FC10, start 0x1300, count 2, 4 bytes data
        let frame = frame_with_crc(&[0x01, 0x10, 0x13, 0x00, 0x00, 0x02, 0x04, 0xAA, 0xBB, 0xCC, 0xDD]);
        let req = parse_request(&frame, 1).unwrap();
        assert_eq!(req.function_code, 0x10);
        assert_eq!(req.register_addr, 0x1300);
        assert_eq!(req.register_count, 2);
        assert_eq!(req.data, &[0xAA, 0xBB, 0xCC, 0xDD]);
    }

    #[test]
    fn test_parse_fc0f_write_coils() {
        // Slave 1, FC0F, start 0x1400, count 8, 1 byte data
        let frame = frame_with_crc(&[0x01, 0x0F, 0x14, 0x00, 0x00, 0x08, 0x01, 0xFF]);
        let req = parse_request(&frame, 1).unwrap();
        assert_eq!(req.function_code, 0x0F);
        assert_eq!(req.register_addr, 0x1400);
        assert_eq!(req.register_count, 8);
        assert_eq!(req.data, &[0xFF]);
    }

    #[test]
    fn test_e0_only_where_it_is_the_address() {
        let frame = frame_with_crc(&[0xE0, 0x04, 0x10, 0x00, 0x00, 0x12]);
        // PC port (pack address 1): not for us, as C's UART4 context.
        assert_eq!(parse_request(&frame, 1), Err(RtuError::AddressMismatch));
        // Display bus (USART2): its fixed address.
        assert_eq!(parse_request(&frame, 0xE0).unwrap().slave_addr, 0xE0);
    }

    #[test]
    fn test_parse_too_short() {
        assert_eq!(parse_request(&[0x01, 0x04, 0x10], 1), Err(RtuError::TooShort));
    }

    #[test]
    fn test_parse_crc_mismatch() {
        let mut frame = frame_with_crc(&[0x01, 0x04, 0x10, 0x00, 0x00, 0x12]);
        let last = frame.len() - 1;
        frame[last] ^= 0xFF; // corrupt CRC
        assert_eq!(parse_request(&frame, 1), Err(RtuError::CrcMismatch));
    }

    #[test]
    fn test_parse_address_mismatch() {
        let frame = frame_with_crc(&[0x02, 0x04, 0x10, 0x00, 0x00, 0x12]);
        assert_eq!(parse_request(&frame, 1), Err(RtuError::AddressMismatch));
    }

    #[test]
    fn test_parse_unsupported_fc() {
        let frame = frame_with_crc(&[0x01, 0x03, 0x10, 0x00, 0x00, 0x12]);
        assert_eq!(parse_request(&frame, 1), Err(RtuError::UnsupportedFc));
    }

    #[test]
    fn test_parse_fc10_invalid_byte_count() {
        // byte_count says 10 but only 4 bytes of data
        let frame = frame_with_crc(&[0x01, 0x10, 0x13, 0x00, 0x00, 0x02, 0x0A, 0xAA, 0xBB, 0xCC, 0xDD]);
        assert_eq!(parse_request(&frame, 1), Err(RtuError::InvalidFrame));
    }

    #[test]
    fn test_parse_write_byte_count_short_of_the_count() {
        // FC10 0x1300, 0x6A registers, byte count 0: would zero the config.
        let frame = frame_with_crc(&[0x01, 0x10, 0x13, 0x00, 0x00, 0x6A, 0x00]);
        assert_eq!(parse_request(&frame, 1), Err(RtuError::InvalidFrame));
        // 2 registers, 3 bytes.
        let frame = frame_with_crc(&[0x01, 0x10, 0x13, 0x00, 0x00, 0x02, 0x03, 1, 2, 3]);
        assert_eq!(parse_request(&frame, 1), Err(RtuError::InvalidFrame));
        // FC0F 9 coils need 2 bytes.
        let frame = frame_with_crc(&[0x01, 0x0F, 0x14, 0x00, 0x00, 0x09, 0x01, 0xFF]);
        assert_eq!(parse_request(&frame, 1), Err(RtuError::InvalidFrame));
        let frame = frame_with_crc(&[0x01, 0x0F, 0x14, 0x00, 0x00, 0x09, 0x02, 0xFF, 0x01]);
        assert_eq!(parse_request(&frame, 1).unwrap().data, &[0xFF, 0x01]);
    }

    #[test]
    fn test_read_response_too_long_is_an_exception() {
        let mut out = [0u8; 256];
        assert_eq!(build_read_response(1, 4, &[0; 252], &mut out), 5);
        assert_eq!(out[1..3], [0x84, 0x04]);
        let mut small = [0u8; 16];
        assert_eq!(build_read_response(1, 4, &[0; 12], &mut small), 5);
    }

    // ── build_read_response ────────────────────────────────────────────

    #[test]
    fn test_build_read_response() {
        let data = [0x00, 0x64]; // 1 register = 100
        let mut out = [0u8; 32];
        let n = build_read_response(0x01, 0x04, &data, &mut out);
        assert_eq!(n, 7); // addr + fc + byte_count + 2 data + 2 CRC

        assert_eq!(out[0], 0x01); // addr
        assert_eq!(out[1], 0x04); // fc
        assert_eq!(out[2], 0x02); // byte count
        assert_eq!(out[3], 0x00); // data hi
        assert_eq!(out[4], 0x64); // data lo

        // Verify CRC
        let crc = modbus_crc16(&out[..5]);
        assert_eq!(out[5], crc as u8);
        assert_eq!(out[6], (crc >> 8) as u8);
    }

    // ── build_write_response ───────────────────────────────────────────

    #[test]
    fn test_build_write_response() {
        let mut out = [0u8; 16];
        let n = build_write_response(0x01, 0x10, 0x1300, 0x0002, &mut out);
        assert_eq!(n, 8);

        assert_eq!(out[0], 0x01);
        assert_eq!(out[1], 0x10);
        assert_eq!(out[2], 0x13);
        assert_eq!(out[3], 0x00);
        assert_eq!(out[4], 0x00);
        assert_eq!(out[5], 0x02);

        let crc = modbus_crc16(&out[..6]);
        assert_eq!(out[6], crc as u8);
        assert_eq!(out[7], (crc >> 8) as u8);
    }

    // ── build_error_response ───────────────────────────────────────────

    #[test]
    fn test_build_error_response() {
        let mut out = [0u8; 8];
        let n = build_error_response(0x01, 0x04, 0x02, &mut out);
        assert_eq!(n, 5);

        assert_eq!(out[0], 0x01);
        assert_eq!(out[1], 0x84); // 0x04 | 0x80
        assert_eq!(out[2], 0x02);

        let crc = modbus_crc16(&out[..3]);
        assert_eq!(out[3], crc as u8);
        assert_eq!(out[4], (crc >> 8) as u8);
    }

    #[test]
    fn test_roundtrip_parse_then_respond() {
        // Parse a FC04 request, build a response, verify CRC integrity
        let frame = frame_with_crc(&[0x01, 0x04, 0x10, 0x00, 0x00, 0x02]);
        let req = parse_request(&frame, 1).unwrap();

        let data = [0x12, 0x34, 0x56, 0x78];
        let mut out = [0u8; 32];
        let n = build_read_response(req.slave_addr, req.function_code, &data, &mut out);

        // Verify the response has valid CRC
        let resp_crc = modbus_crc16(&out[..n - 2]);
        assert_eq!(out[n - 2], resp_crc as u8);
        assert_eq!(out[n - 1], (resp_crc >> 8) as u8);
    }
}
