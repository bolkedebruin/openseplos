//! Pylon CAN protocol (Pylontech low-voltage CAN), C firmware V1.43l
//! protocol 0 ("SUN-3.6K-SG03P1-EU", "Pylon CAN Protocol" v20), the C
//! default. Every `config.protocol_index` other than 5 (Victron) runs it.
//!
//! # Timing
//!
//! One frame every 71 ms, 14 slots per cycle (0.994 s). The flag bytes
//! ([`PylonFlags`]) are recomputed once per cycle.
//!
//! C sends a slot's frame when its 1 ms counter (TIM2 tick 0x08016E0C,
//! RAM 0x2000031C) has passed 70, then clears it (0x08016A16: `cmp #70;
//! bls`): 71 ms from frame to frame. C polls it from its main loop, so a
//! busy main loop delays a frame and the frames after it (in the
//! emulator, two frames a cycle by about 3 ms, which locks C's cycle to
//! its 500 ms tasks at 1.000 s). OpenSeplos sends on fixed 71 ms
//! deadlines (`task.rs`): the cycle stays 994 ms.
//!
//! | Slot | ID | Content |
//! |---|---|---|
//! | 0 | 0x359 | protections and warnings, modules (1), capacity |
//! | 1 | 0x351 | charge voltage, current limits, discharge voltage (`frames.rs`) |
//! | 2 | 0x355 | SOC, SOH (`frames.rs`) |
//! | 3 | 0x356 | pack voltage, current, temperature (`frames.rs`) |
//! | 4 | 0x35C | charge and discharge enable, charge requests |
//! | 5 | 0x35E | "PYLON   " |
//! | 6 | 0x35A | constant A8 AA AA 02, then zeros |
//! | 7 | 0x372 | number of modules (`frames.rs`) |
//! | 8 | 0x373 | lowest and highest cell voltage and temperature (`frames.rs`) |
//! | 9-12 | 0x374-0x377 | module of each extreme, "0101" (`frames.rs`) |
//! | 13 | 0x379 | capacity (`frames.rs`) |
//!
//! A Victron GX reads these frames too (`VICTRON_GX.md`). C leaves out the
//! "PN" in 0x359, so the GX does not treat the pack as a Pylontech
//! (ProductId 0xB004, no Pylontech quirks).
//!
//! # C reference (V1.43l)
//!
//! Telemetry 0x080168AC, slot counter 0x08016E0C, flag bytes at RAM
//! 0x2000032A..0x20000332 updated by 0x080168C8..0x08016A12. The RX handler
//! 0x08016E08 is empty. Protocol 20 (`pylon_can2_tx_state_machine`,
//! 0x08015B8C, "Pylon CAN v1.0") is a different, Seplos-specific
//! 0x350-0x357 layout; OpenSeplos does not implement it.

use super::frames::{self, capacity_ah, frame, CanFrame, CellIdStyle};
use crate::config::types::{BmsConfig, BmsRuntimeState};
use crate::config::status_bits::{current, failure, temperature, voltage};

/// Time between two frames: C's counter passes 70 (0x08016A16).
pub const SLOT_MS: u64 = 71;
/// Slots (and frames) per cycle.
pub const SLOTS: u8 = 14;

/// CAN IDs.
pub mod id {
    pub const PROTECTION: u16 = 0x359;
    pub const ALARMS: u16 = 0x35A;
    pub const REQUEST: u16 = 0x35C;
    pub const MANUFACTURER: u16 = 0x35E;
}

/// 0x35E: C's "PYLON" brand table entry (RAM 0x20000322).
pub(crate) const MANUFACTURER: [u8; 8] = *b"PYLON   ";

/// 0x359 has a protection half (bytes 0-1) and a warning half (bytes 2-3),
/// each a little-endian u16 with these bits (Pylon spec; the GX reads the
/// same bits, `VICTRON_GX.md`).
pub mod item {
    pub const HIGH_CELL_VOLTAGE: u16 = 1 << 1;
    pub const LOW_VOLTAGE: u16 = 1 << 2;
    pub const HIGH_TEMPERATURE: u16 = 1 << 3;
    pub const LOW_TEMPERATURE: u16 = 1 << 4;
    pub const HIGH_DISCHARGE_CURRENT: u16 = 1 << 7;
    pub const HIGH_CHARGE_CURRENT: u16 = 1 << 8;
    pub const INTERNAL_FAILURE: u16 = 1 << 11;
    pub const CELL_IMBALANCE: u16 = 1 << 12;
}

/// 0x35C byte 0.
pub mod request {
    /// Not sent by C: the last full charge is the requested number of days
    /// ago (`storage::settings`, Modbus 0xA000).
    pub const FULL_CHARGE: u8 = 1 << 3;
    /// Force charge II: SOC below 9.0 %, until above 13.0 %.
    pub const FORCE_CHARGE_2: u8 = 1 << 4;
    /// Force charge I: SOC below 5.0 %, until above 10.0 %.
    pub const FORCE_CHARGE_1: u8 = 1 << 5;
    /// The discharge current limit is not 0.
    pub const DISCHARGE_ENABLE: u8 = 1 << 6;
    /// The charge current limit is not 0.
    pub const CHARGE_ENABLE: u8 = 1 << 7;
}

/// The flag bytes C keeps between cycles.
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct PylonFlags {
    /// 0x359 bytes 0-3: protection u16, warning u16.
    pub protection: [u8; 4],
    /// 0x35C byte 0 ([`request`]).
    pub request: u8,
    /// 0x35A bytes 0-3.
    pub alarms: [u8; 4],
}

impl PylonFlags {
    /// One update, as C. C reports a single protection and six warnings:
    ///
    /// | 0x359 item | Level | Set by |
    /// |---|---|---|
    /// | HighCellVoltage | protection | cell or pack over-voltage **and** the charge-MOSFET failure |
    /// | LowVoltage | warning | cell or pack voltage low |
    /// | HighTemperature | warning | charge or discharge temperature high |
    /// | LowTemperature | warning | charge or discharge temperature low |
    /// | HighDischargeCurrent | warning | discharge current high, or any discharge-side protection |
    /// | HighChargeCurrent | warning | charge current high, or any charge-side protection |
    /// | CellImbalance | warning | cell difference failure |
    ///
    /// The force-charge requests in 0x35C switch with hysteresis; the
    /// enables follow the current limits. 0x35A is constant.
    pub fn update(&mut self, rt: &BmsRuntimeState) {
        let v = rt.voltage_flags;
        let t = rt.temperature_flags;
        let i = rt.current_flags;
        let fail = rt.failure_flags;
        let soc = rt.soc_permille as u16; // C: ldrh, so a negative SOC is large
        let ccl = rt.charge_current_limit;
        let dcl = rt.discharge_current_limit;

        let mut protection = 0u16;
        if v & (voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE) != 0 && fail & failure::CHARGE_MOSFET != 0 {
            protection |= item::HIGH_CELL_VOLTAGE;
        }
        let mut warning = 0u16;
        let mut warn = |on: bool, bit: u16| {
            if on {
                warning |= bit;
            }
        };
        warn(v & (voltage::CELL_LOW | voltage::PACK_LOW) != 0, item::LOW_VOLTAGE);
        warn(t & (temperature::CHARGE_HIGH | temperature::DISCHARGE_HIGH) != 0, item::HIGH_TEMPERATURE);
        warn(t & (temperature::CHARGE_LOW | temperature::DISCHARGE_LOW) != 0, item::LOW_TEMPERATURE);
        warn(
            i & (current::DISCHARGE_HIGH | current::DISCHARGE_PROTECTIONS) != 0,
            item::HIGH_DISCHARGE_CURRENT,
        );
        warn(i & (current::CHARGE_HIGH | current::CHARGE_PROTECTIONS) != 0, item::HIGH_CHARGE_CURRENT);
        warn(fail & failure::CELL_DIFFERENCE != 0, item::CELL_IMBALANCE);
        let (p, w) = (protection.to_le_bytes(), warning.to_le_bytes());
        self.protection = [p[0], p[1], w[0], w[1]];

        let mut r = self.request;
        let hysteresis = |r: &mut u8, bit: u8, on_below: u16, off_above: u16| {
            if *r & bit != 0 {
                if soc > off_above {
                    *r &= !bit;
                }
            } else if soc < on_below {
                *r |= bit;
            }
        };
        hysteresis(&mut r, request::FORCE_CHARGE_2, 90, 130);
        hysteresis(&mut r, request::FORCE_CHARGE_1, 50, 100);
        let set = |r: &mut u8, bit: u8, on: bool| if on { *r |= bit } else { *r &= !bit };
        set(&mut r, request::DISCHARGE_ENABLE, dcl != 0);
        set(&mut r, request::CHARGE_ENABLE, ccl != 0);
        self.request = r;

        self.alarms = [0xA8, 0xAA, 0xAA, 0x02];
    }

    /// The enables from the limits 0x351 carries (DVCC's, after the hard
    /// stops), not C's rt+0x1E/0x20: with DVCC tapering CCL to 0 (the
    /// temperature window, a cell stop) 0x35C still said "charge enabled".
    /// Bank mode feeds its limits the same way (`bank_link::bank_runtime`).
    pub fn set_enables(&mut self, charge: bool, discharge: bool) {
        let set = |r: &mut u8, bit: u8, on: bool| if on { *r |= bit } else { *r &= !bit };
        set(&mut self.request, request::CHARGE_ENABLE, charge);
        set(&mut self.request, request::DISCHARGE_ENABLE, discharge);
    }
}

/// 0x359: [`PylonFlags::protection`] (bytes 0-3), modules online (byte 4,
/// always 1), capacity in Ah (bytes 5-6). The Pylon spec has "PN" in bytes
/// 5-6; C sends the capacity there.
pub fn build_protection_frame(flags: &PylonFlags, cfg: &BmsConfig) -> CanFrame {
    let c = capacity_ah(cfg).to_le_bytes();
    let p = flags.protection;
    frame(id::PROTECTION, [p[0], p[1], p[2], p[3], 1, c[0], c[1], 0])
}

/// 0x35C: [`PylonFlags::request`] in byte 0.
pub fn build_request_frame(flags: &PylonFlags) -> CanFrame {
    frame(id::REQUEST, [flags.request, 0, 0, 0, 0, 0, 0, 0])
}

/// 0x35A: [`PylonFlags::alarms`] in bytes 0-3.
pub fn build_alarms_frame(flags: &PylonFlags) -> CanFrame {
    let a = flags.alarms;
    frame(id::ALARMS, [a[0], a[1], a[2], a[3], 0, 0, 0, 0])
}

/// The frame for `slot` (0..14). `limits` builds the 0x351 frame (C limits
/// or DVCC); the caller decides which.
pub fn build_slot_frame(
    slot: u8,
    rt: &BmsRuntimeState,
    cfg: &BmsConfig,
    flags: &PylonFlags,
    limits: impl FnOnce() -> CanFrame,
) -> CanFrame {
    match slot {
        0 => build_protection_frame(flags, cfg),
        1 => limits(),
        2 => frames::build_soc_frame(rt, false),
        3 => frames::build_measurements_frame(rt),
        4 => build_request_frame(flags),
        5 => frame(id::MANUFACTURER, MANUFACTURER),
        6 => build_alarms_frame(flags),
        7 => frames::build_modules_frame(),
        8 => frames::build_cell_extremes_frame(rt, true),
        9..=12 => frames::build_cell_id_frame(rt, cfg, slot - 9, CellIdStyle::Pylon),
        _ => frames::build_capacity_frame(cfg),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::can::frames::build_limits_frame;
    use crate::comms::can::frames::tests::{c_config, c_runtime, hex};

    /// Every frame of one cycle against the C V1.43l emulator capture with
    /// the default protocol (0).
    #[test]
    fn cycle_matches_c_firmware() {
        let (rt, cfg) = (c_runtime(), c_config());
        let mut flags = PylonFlags::default();
        flags.update(&rt);
        let expect = [
            (0x359, "0000000001c80000"),
            (0x351, "400220032003d001"),
            (0x355, "4b00640000000000"),
            (0x356, "bd140000fb000000"),
            (0x35C, "c000000000000000"),
            (0x35E, "50594c4f4e202020"),
            (0x35A, "a8aaaa0200000000"),
            (0x372, "0100000000000000"),
            (0x373, "ee0cfd0c2a012a01"),
            (0x374, "3031303100000000"),
            (0x375, "3031303100000000"),
            (0x376, "3031303100000000"),
            (0x377, "3031303100000000"),
            (0x379, "c800000000000000"),
        ];
        assert_eq!(expect.len(), SLOTS as usize);
        for (slot, (id, data)) in expect.iter().enumerate() {
            let f = build_slot_frame(slot as u8, &rt, &cfg, &flags, || build_limits_frame(&rt, 4640));
            assert_eq!(f.id, *id, "slot {}", slot);
            assert_eq!(f.data, hex(data), "slot {} id {:#x}", slot, id);
        }
    }

    /// 0x35C force-charge requests with C's hysteresis, enables from the
    /// current limits.
    #[test]
    fn request_flags_like_c() {
        use request::*;
        let mut rt = c_runtime();
        let mut f = PylonFlags::default();
        let mut at = |soc: i16, f: &mut PylonFlags| {
            rt.soc_permille = soc;
            f.update(&rt);
            f.request & (FORCE_CHARGE_1 | FORCE_CHARGE_2)
        };
        let both = FORCE_CHARGE_1 | FORCE_CHARGE_2;
        assert_eq!(at(95, &mut f), 0);
        assert_eq!(at(89, &mut f), FORCE_CHARGE_2);
        assert_eq!(at(49, &mut f), both);
        assert_eq!(at(100, &mut f), both); // force charge I holds up to 10.0 %
        assert_eq!(at(101, &mut f), FORCE_CHARGE_2);
        assert_eq!(at(130, &mut f), FORCE_CHARGE_2); // force charge II holds up to 13.0 %
        assert_eq!(at(131, &mut f), 0);
        rt.charge_current_limit = 0;
        f.update(&rt);
        assert_eq!(f.request & (CHARGE_ENABLE | DISCHARGE_ENABLE), DISCHARGE_ENABLE);
    }

    /// The protection and warnings of 0x359, byte for byte as C.
    #[test]
    fn protection_bits_like_c() {
        let mut rt = c_runtime();
        rt.voltage_flags = voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE | voltage::PACK_LOW;
        rt.failure_flags = failure::CHARGE_MOSFET | failure::CELL_DIFFERENCE;
        rt.temperature_flags = temperature::CHARGE_HIGH | temperature::CHARGE_LOW;
        // A lock on each side: C reports both as "current high".
        rt.current_flags =
            current::CHARGE_OVER_CURRENT_SECONDARY_LOCK | current::SHORT_CIRCUIT_LOCK;
        let mut f = PylonFlags::default();
        f.update(&rt);
        let d = build_protection_frame(&f, &c_config()).data;
        assert_eq!(&d[..4], &[0x02, 0x00, 0x04 | 0x08 | 0x10 | 0x80, 0x01 | 0x10]);
    }

    /// The enables can follow the limits 0x351 carries (DVCC), over C's.
    #[test]
    fn enables_follow_the_sent_limits() {
        let mut rt = c_runtime();
        rt.charge_current_limit = 100;
        rt.discharge_current_limit = 100;
        let mut f = PylonFlags::default();
        f.update(&rt);
        let both = request::CHARGE_ENABLE | request::DISCHARGE_ENABLE;
        assert_eq!(f.request & both, both);
        f.set_enables(false, true);
        assert_eq!(f.request & both, request::DISCHARGE_ENABLE);
        f.set_enables(true, false);
        assert_eq!(f.request & both, request::CHARGE_ENABLE);
    }
}
