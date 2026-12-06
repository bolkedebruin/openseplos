//! The inverter protocol table's bus per entry (config+0xD0), as C V1.43l's
//! protocol start-up reads it (0x080116E6: byte +2 of the entry's flash
//! config, 1 = CAN; the first word, byte-swapped, is the CAN bit rate in
//! kbit/s or the RS485 baud). Index >= 21 falls back to entry 0, as C
//! (0x08011696).
//!
//! CAN: entries 0-7, 16, 19, 20 (16 runs at 100 kbit/s, the others 500).
//! RS485: 8-12, 14, 15, 17, 18 at 9600; 13 ("XZH-LCD", Modbus RTU) at 19200.
//! With a CAN entry C stops UART5 and pulls PC12/PD2 down (0x0800B320);
//! with an RS485 entry it stops CAN (0x08011654) and opens UART5 (0x0800B3B0).

/// What an entry runs on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bus {
    /// CAN2 at this many kbit/s.
    Can(u16),
    /// UART5 (RS485) at this baud.
    Rs485(u32),
}

/// C V1.43l's entry for `config.protocol_index`.
pub fn bus(protocol_index: u16) -> Bus {
    match if protocol_index >= 21 { 0 } else { protocol_index } {
        8..=12 | 14 | 15 | 17 | 18 => Bus::Rs485(9600),
        13 => Bus::Rs485(19200),
        16 => Bus::Can(100),
        _ => Bus::Can(500),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn entries_as_c() {
        assert_eq!(bus(5), Bus::Can(500)); // the development pack (Victron)
        assert_eq!(bus(0), Bus::Can(500));
        assert_eq!(bus(16), Bus::Can(100));
        assert_eq!(bus(8), Bus::Rs485(9600));
        assert_eq!(bus(13), Bus::Rs485(19200));
        assert_eq!(bus(21), Bus::Can(500)); // out of range: entry 0
    }
}
