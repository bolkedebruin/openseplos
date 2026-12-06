//! Modbus RTU CRC-16 (polynomial 0xA001 reflected, start 0xFFFF; sent low
//! byte first).

/// Lookup table, built at compile time.
pub const MODBUS_CRC_TABLE: [u16; 256] = {
    let mut table = [0u16; 256];
    let mut i = 0u16;
    while i < 256 {
        let mut crc = i;
        let mut j = 0;
        while j < 8 {
            if crc & 1 != 0 {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
            j += 1;
        }
        table[i as usize] = crc;
        i += 1;
    }
    table
};

/// The CRC of `data`.
pub fn modbus_crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        let index = (crc ^ byte as u16) & 0xFF;
        crc = (crc >> 8) ^ MODBUS_CRC_TABLE[index as usize];
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_crc_known_vector() {
        // CRC-16/MODBUS of a read reply: 01 04 02 FF FF.
        assert_eq!(modbus_crc16(&[0x01, 0x04, 0x02, 0xFF, 0xFF]), 0x80B8);
    }

    #[test]
    fn test_crc_empty() {
        assert_eq!(modbus_crc16(&[]), 0xFFFF);
    }

    #[test]
    fn test_crc_single_byte() {
        assert_eq!(modbus_crc16(&[0x00]), 0x40BF);
    }

    #[test]
    fn test_crc_standard_query() {
        // Modbus request: slave 1, FC04 read input registers, start 0x0000, count 0x0001
        let frame = [0x01, 0x04, 0x00, 0x00, 0x00, 0x01];
        let crc = modbus_crc16(&frame);
        assert_eq!(crc, 0xCA31);
    }

    #[test]
    fn test_crc_table_first_entries() {
        assert_eq!(MODBUS_CRC_TABLE[0], 0x0000);
        assert_eq!(MODBUS_CRC_TABLE[1], 0xC0C1);
        assert_eq!(MODBUS_CRC_TABLE[2], 0xC181);
    }
}
