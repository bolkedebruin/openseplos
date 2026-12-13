//! Victron CAN-bus BMS protocol, as a Victron GX (Cerbo, Venus OS) reads it.
//!
//! This is protocol 5 in the C firmware's protocol table ("MultiPlus-II
//! 48/3000/35", "Victron Can Protocol" v10), at 500 kbit/s. It runs when
//! `config.protocol_index` is 5. The development pack uses it.
//!
//! # Timing
//!
//! One frame goes out every 50 ms. A cycle has 20 slots (1 s): slots 0-15
//! carry the frames below, and slots 16-19 are silent in C (OpenSeplos uses
//! them for frames C does not send). The alarm bytes (0x35A) are recomputed
//! once per cycle.
//!
//! | Slot | ID | Content |
//! |---|---|---|
//! | 0 | 0x35A | alarms and warnings ([`update_alarms`]) |
//! | 1 | 0x351 | charge voltage, current limits, discharge voltage (`frames.rs`, `limits.rs`) |
//! | 2 | 0x355 | SOC, SOH, SOC in 0.01 % (`frames.rs`) |
//! | 3 | 0x356 | pack voltage, current, temperature (`frames.rs`) |
//! | 4 | 0x35E | manufacturer |
//! | 5 | 0x35F | firmware version, capacity |
//! | 6, 7 | 0x370, 0x371 | product name, 16 characters |
//! | 8 | 0x372 | number of modules (`frames.rs`) |
//! | 9 | 0x373 | lowest and highest cell voltage and temperature (`frames.rs`) |
//! | 10-13 | 0x374-0x377 | module of each extreme, "Pack-01#" (`frames.rs`) |
//! | 14 | 0x378 | charged and discharged energy |
//! | 15 | 0x379 | installed capacity (`frames.rs`) |
//! | 16 | 0x383 | "OpenSeplos ab351" (name and build id), first half (not in C); 0x360 instead while DVCC asks for a full charge |
//! | 17, 18 | 0x380, 0x381 | serial number (not in C) |
//! | 19 | 0x384 | "OpenSeplos ab351", second half (not in C) |
//!
//! `task.rs` sends the frames. What the GX does with each frame, and every
//! deliberate difference from C: `VICTRON_GX.md`.
//!
//! # C reference (V1.43l)
//!
//! Telemetry 0x0801CCDC, slot counter 0x0801D2C0. The RX handler 0x0801D2BC
//! is empty: C ignores everything the GX sends. The values come from the
//! CAN telemetry snapshot (0x0800C16C, RAM 0x20003D4F); this module reads
//! the runtime and config fields that the snapshot copies.

use super::frames::{self, frame, CanFrame, CellIdStyle};
use crate::config::types::{BmsConfig, BmsRuntimeState};
use crate::config::status_bits::{ambient, current, failure, soc_balance, temperature, voltage};

/// `config.protocol_index` of this protocol.
pub const VICTRON_PROTOCOL_INDEX: u16 = 5;

/// Time between two frames.
pub const SLOT_MS: u64 = 50;
/// Slots per cycle.
pub const SLOTS: u8 = 20;
/// Slots with a C frame; the slots from here to [`SLOTS`] are silent in C.
pub const FRAMES: u8 = 16;

/// CAN IDs of the Victron-only frames (the shared ones: `frames::id`).
pub mod id {
    pub const CHARGE_REQUEST: u16 = 0x360;
    pub const ALARMS: u16 = 0x35A;
    pub const MANUFACTURER: u16 = 0x35E;
    pub const BATTERY_INFO: u16 = 0x35F;
    pub const NAME_1: u16 = 0x370;
    pub const NAME_2: u16 = 0x371;
    pub const ENERGY: u16 = 0x378;
    /// 0x380 and 0x381.
    pub const SERIAL: u16 = 0x380;
    /// 0x383 and 0x384.
    pub const CONNECTION_INFO: u16 = 0x383;
}

/// 0x383/0x384: the firmware name and the start of the build id,
/// "OpenSeplos ab351" ([`crate::FW_NAME`], `FW_BUILD_ID`: the git commit,
/// `build.rs`), for the GX's /ConnectionInformation (Battery > Details >
/// "Connection information", shown only once a battery sends it; gui-v2
/// PageBatteryDetails.qml). No version: a build between two releases
/// carries the last release's version, the commit tells them apart. The
/// version is the GX's Firmware version field (0x35F, [`crate::FW_VERSION`],
/// major and minor only, shown as v2.2). Not sent by C. See
/// [`connection_info`] for the 16 characters.
pub const CONNECTION_INFO: [u8; 16] = connection_info(crate::FW_NAME, env!("FW_BUILD_ID"));

/// The 16 characters of 0x383/0x384: the name, a space and as much of the
/// build id as fits ("OpenSeplos ab351": 5 of its 7 hex digits, enough for
/// git to find the commit). A build from a changed tree ends in "+"
/// ("OpenSeplos ab35+"). The rest is NUL (Venus stops the string there, as
/// for /Serial). A name longer than 15 characters is cut at 16.
pub const fn connection_info(name: &str, build: &str) -> [u8; 16] {
    let mut t = [0u8; 16];
    let (n, b) = (name.as_bytes(), build.as_bytes());
    let mut at = 0;
    while at < n.len() && at < 16 {
        t[at] = n[at];
        at += 1;
    }
    if at + 1 >= 16 || b.is_empty() {
        return t;
    }
    t[at] = b' ';
    at += 1;
    let dirty = b[b.len() - 1] == b'+';
    let hex = if dirty { b.len() - 1 } else { b.len() };
    let room = 16 - at - dirty as usize;
    let mut i = 0;
    while i < hex && i < room {
        t[at] = b[i];
        at += 1;
        i += 1;
    }
    if dirty {
        t[at] = b'+';
    }
    t
}

/// 0x35E: the GX shows it as /Manufacturer.
///
/// C sends "Victron " here (the inverter's brand, from its brand table at
/// RAM 0x2000039C). OpenSeplos sends the BMS maker. "Seplos" is not a brand
/// Venus knows, so the GX keeps its default ProductId 0xB004, as under C.
/// A brand Venus knows (BYD, Sony, DYNESS, PYTES, BSLBATT) would change the
/// ProductId and switch on that brand's quirks.
pub const MANUFACTURER: [u8; 8] = *b"Seplos  ";

/// Where the product name starts in the secondary config (Modbus 0x170A,
/// "part model").
pub const NAME_OFFSET: usize = crate::config::secondary::MODEL;
const _: () = assert!(NAME_OFFSET == 0x3C);

/// Where the serial number starts in the secondary config. C keeps two
/// firmware-version characters at 0x50, in front of it; they are left out.
pub const SERIAL_OFFSET: usize = crate::config::secondary::SERIAL + 2;
const _: () = assert!(SERIAL_OFFSET == 0x52);

/// The 0x35A bytes before the first update. They come from C's brand table
/// (the 8 bytes after "Victron ", RAM 0x200003A4). [`update_alarms`]
/// overwrites most pairs; the pairs it does not use keep these values.
pub const ALARMS_INIT: [u8; 8] = [0xAA, 0xAA, 0xAA, 0x02, 0xAA, 0xAA, 0xAA, 0x0A];

// ---------------------------------------------------------------------------
// 0x35A alarms
// ---------------------------------------------------------------------------

/// The items of 0x35A, by their pair number. Each item has two bits in the
/// alarm half (bytes 0-3) and two in the warning half (bytes 4-7):
/// 01 = active, 10 = ok. Pair n is bits 2n and 2n+1 of each half (little
/// endian u32). The GX shows each item as /Alarms/<name>: 0 ok, 1 warning,
/// 2 alarm.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Item {
    HighCellVoltage = 1,
    LowVoltage = 2,
    HighTemperature = 3,
    LowTemperature = 4,
    HighChargeTemperature = 5,
    LowChargeTemperature = 6,
    HighDischargeCurrent = 7,
    HighChargeCurrent = 8,
    /// Venus ignores this pair.
    ShortCircuit = 10,
    InternalFailure = 11,
    CellImbalance = 12,
}
// Not used: 0 (general), 9 (contactor), 13-15. They keep the ALARMS_INIT
// values, except warning pair 13 (see `update_alarms`).

/// Pair value: 01 active, 10 ok.
const fn pair(active: bool) -> u8 {
    if active { 0b01 } else { 0b10 }
}

/// Writes pair `n` of the 4-byte half `half`.
fn put_pair(half: &mut [u8], n: usize, value: u8) {
    let (byte, shift) = (n / 4, n % 4 * 2);
    half[byte] = (half[byte] & !(0b11 << shift)) | value << shift;
}

/// Recomputes the 0x35A bytes from the BMS status bits.
///
/// Each item is reported at two levels:
/// - **alarm**: a BMS protection or failure is active (a MOSFET is off or
///   the hardware is faulty);
/// - **warning**: a BMS alarm is active (a limit is near).
///
/// | Item | Alarm | Warning |
/// |---|---|---|
/// | HighCellVoltage | cell or pack over-voltage | cell or pack voltage high |
/// | LowVoltage | cell or pack under-voltage | cell or pack voltage low |
/// | HighTemperature | discharge, ambient or MOSFET over-temperature | the same temperatures high |
/// | LowTemperature | discharge or ambient under-temperature | the same temperatures low |
/// | HighChargeTemperature | charge over-temperature | charge temperature high |
/// | LowChargeTemperature | charge under-temperature | charge temperature low |
/// | HighDischargeCurrent | discharge over-current, short circuit, reverse current, their locks | discharge current high |
/// | HighChargeCurrent | charge over-current and its lock | charge current high |
/// | ShortCircuit | short circuit or its lock | — |
/// | InternalFailure | NTC, AFE, MOSFET, wire break, key or aerosol failure | current zero point not calibrated |
/// | CellImbalance | cell difference failure | cell difference high |
///
/// **Difference from C** (deliberate, `VICTRON_GX.md`): C (0x0801CCF4..
/// 0x0801CEA2) raises only one alarm: HighCellVoltage, and only when an
/// over-voltage protection and the charge-MOSFET failure are both active.
/// All its other items are warnings, set from the BMS alarms. So under C
/// the GX never saw an under-voltage, temperature or over-current
/// protection, or a hardware failure, as an alarm. The warnings follow
/// C's, with the differences in `VICTRON_GX.md`: HighTemperature also
/// takes the ambient and MOSFET alarms, the current warnings leave out
/// C's "or any protection", CellImbalance comes from the cell-difference
/// alarm, and InternalFailure has a warning (C sets none).
pub fn update_alarms(a: &mut [u8; 8], rt: &BmsRuntimeState) {
    let (alarms, warnings) = a.split_at_mut(4);
    for (item, alarm, warning) in items(rt) {
        put_pair(alarms, item as usize, pair(alarm));
        put_pair(warnings, item as usize, pair(warning));
    }
    // C sets warning pair 13 to 01 ("active"). Venus ignores pair 13; kept
    // so the frame stays byte-equal to C's.
    put_pair(warnings, 13, 0b01);
}

/// Each 0x35A item: (item, alarm, warning), from the BMS status bits. The
/// bank's alarm and protection bits are the same split
/// (`bank_link::alarm_bits`), so there is one table.
pub fn items(rt: &BmsRuntimeState) -> [(Item, bool, bool); 11] {
    let v = rt.voltage_flags;
    let t = rt.temperature_flags;
    let amb = rt.ambient_flags;
    let i = rt.current_flags;
    let bal = rt.soc_balance_flags;
    let fail = rt.failure_flags;
    let any = |bits: u8, mask: u8| bits & mask != 0;
    let any16 = |bits: u16, mask: u16| bits & mask != 0;

    // (item, alarm, warning)
    let items = [
        (
            Item::HighCellVoltage,
            any(v, voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE),
            any(v, voltage::CELL_HIGH | voltage::PACK_HIGH),
        ),
        (
            Item::LowVoltage,
            any(v, voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE),
            any(v, voltage::CELL_LOW | voltage::PACK_LOW),
        ),
        (
            Item::HighTemperature,
            any(t, temperature::DISCHARGE_OVER_TEMPERATURE)
                || any(amb, ambient::AMBIENT_OVER_TEMPERATURE | ambient::MOSFET_OVER_TEMPERATURE),
            any(t, temperature::DISCHARGE_HIGH) || any(amb, ambient::AMBIENT_HIGH | ambient::MOSFET_HIGH),
        ),
        (
            Item::LowTemperature,
            any(t, temperature::DISCHARGE_UNDER_TEMPERATURE) || any(amb, ambient::AMBIENT_UNDER_TEMPERATURE),
            any(t, temperature::DISCHARGE_LOW) || any(amb, ambient::AMBIENT_LOW),
        ),
        (
            Item::HighChargeTemperature,
            any(t, temperature::CHARGE_OVER_TEMPERATURE),
            any(t, temperature::CHARGE_HIGH),
        ),
        (
            Item::LowChargeTemperature,
            any(t, temperature::CHARGE_UNDER_TEMPERATURE),
            any(t, temperature::CHARGE_LOW),
        ),
        (Item::HighDischargeCurrent, any16(i, current::DISCHARGE_PROTECTIONS), any16(i, current::DISCHARGE_HIGH)),
        (Item::HighChargeCurrent, any16(i, current::CHARGE_PROTECTIONS), any16(i, current::CHARGE_HIGH)),
        (Item::ShortCircuit, any16(i, current::SHORT_CIRCUIT | current::SHORT_CIRCUIT_LOCK), false),
        (
            Item::InternalFailure,
            any(fail, !failure::CELL_DIFFERENCE),
            any16(i, current::ZERO_POINT_UNCALIBRATED),
        ),
        (
            Item::CellImbalance,
            any(fail, failure::CELL_DIFFERENCE),
            any(bal, soc_balance::CELL_DIFFERENCE_HIGH),
        ),
    ];
    items
}

// ---------------------------------------------------------------------------
// The other frames
// ---------------------------------------------------------------------------

/// 0x35F: firmware version (bytes 2-3, big endian: major, minor) and
/// capacity in Ah (bytes 4-5). The GX shows them as /FirmwareVersion and
/// /Capacity ("Available capacity", next to 0x379's "Installed capacity").
///
/// C sends version 00 01 and the rated capacity here, as in 0x379 (the
/// "online capacity" of the protocol), so the GX showed 290 / 290.
/// OpenSeplos sends [`crate::FW_VERSION`], so the GX and VRM show which
/// firmware runs, and the remaining capacity (runtime+0x04, rounded to
/// whole Ah): how many Ah are left (the maintainer's choice, 2026-12-03; as
/// dbus-serialbattery fills /Capacity). On the GX /Capacity is shown only:
/// the one rule that reads it, the Pylontech quirk's CCL floor of
/// capacity/4, needs "PN" in 0x359, which OpenSeplos never sends
/// (`VICTRON_GX.md`).
pub fn build_battery_info_frame(rt: &BmsRuntimeState) -> CanFrame {
    let c = frames::remaining_ah(rt).to_le_bytes();
    let v = crate::FW_VERSION;
    frame(id::BATTERY_INFO, [0, 0, v[0], v[1], c[0], c[1], 0, 0])
}

/// The serial as the GX gets it: from [`SERIAL_OFFSET`] (after the version
/// prefix), at most 16 characters, up to the first space, NUL, CR or LF.
/// Also the bank's NAME (`bank_link::name_of`).
pub fn serial(secondary: &[u8]) -> &[u8] {
    let s = secondary.get(SERIAL_OFFSET..).unwrap_or(&[]);
    let s = &s[..s.len().min(16)];
    let len = s.iter().position(|b| matches!(b, b' ' | 0 | b'\r' | b'\n')).unwrap_or(s.len());
    &s[..len]
}

/// 0x380 (`half` 0) and 0x381 (`half` 1): the serial number, 8 + 8
/// characters, for the GX's /Serial. Not sent by C.
///
/// The serial ends at the first space, NUL, CR or LF (at most 16
/// characters), and the rest of the 16 bytes is NUL. Venus keeps trailing
/// spaces in /Serial but stops at a NUL.
pub fn build_serial_frame(secondary: &[u8], half: usize) -> CanFrame {
    let s = serial(secondary);
    let mut serial = [0u8; 16];
    serial[..s.len()].copy_from_slice(s);
    let mut d = [0u8; 8];
    d.copy_from_slice(&serial[8 * half..8 * half + 8]);
    frame(id::SERIAL + half as u16, d)
}

/// 0x383 (`half` 0) and 0x384 (`half` 1): [`CONNECTION_INFO`].
pub fn build_connection_info_frame(half: usize) -> CanFrame {
    let mut d = [0u8; 8];
    d.copy_from_slice(&CONNECTION_INFO[8 * half..8 * half + 8]);
    frame(id::CONNECTION_INFO + half as u16, d)
}

/// 0x370 (`half` 0) and 0x371 (`half` 1): the product name, 8 + 8
/// characters. The name ends at the first NUL; the rest is spaces.
pub fn build_name_frame(secondary: &[u8], half: usize) -> CanFrame {
    let name = secondary.get(NAME_OFFSET..).unwrap_or(&[]);
    let len = name.iter().position(|&b| b == 0).unwrap_or(name.len());
    let mut d = [b' '; 8];
    for (i, b) in d.iter_mut().enumerate() {
        let k = half * 8 + i;
        if k < len {
            *b = name[k];
        }
    }
    frame(if half == 0 { id::NAME_1 } else { id::NAME_2 }, d)
}

/// 0x378: charged and discharged energy, u32 each, in 100 Wh.
///
/// C has no energy counter. It derives both values from the discharge
/// counter in the EEPROM (`runtime.total_discharge_10ah`, 10 Ah units):
/// discharged = counter / 10, charged = discharged × 1.02.
pub fn build_energy_frame(rt: &BmsRuntimeState) -> CanFrame {
    let discharged = rt.total_discharge_10ah as u32 / 10;
    let charged = discharged * 102 / 100;
    let mut d = [0u8; 8];
    d[0..4].copy_from_slice(&charged.to_le_bytes());
    d[4..8].copy_from_slice(&discharged.to_le_bytes());
    frame(id::ENERGY, d)
}

/// 0x360 with byte 0 = 0xFF: the GX sets /Info/ChargeRequest for 30 s
/// (shown as "Recharge"; what ESS does with it is hub4control's, most
/// likely a grid charge, `VICTRON_CVL.md`). Not sent by C. The CAN task
/// sends it in slot 16 while the last full charge is the requested number
/// of days ago (`storage::settings`, Modbus 0xA000).
pub fn build_charge_request_frame() -> CanFrame {
    frame(id::CHARGE_REQUEST, [0xFF, 0, 0, 0, 0, 0, 0, 0])
}

/// The frame for `slot`, or `None` for a silent slot. `limits` builds the
/// 0x351 frame (C limits or DVCC); the caller decides which.
///
/// Slot 16 (the charge request) is the caller's: it is sent only on
/// request, see [`build_charge_request_frame`].
pub fn build_slot_frame(
    slot: u8,
    rt: &BmsRuntimeState,
    cfg: &BmsConfig,
    secondary: &[u8],
    alarms: &[u8; 8],
    limits: impl FnOnce() -> CanFrame,
) -> Option<CanFrame> {
    Some(match slot {
        0 => frame(id::ALARMS, *alarms),
        1 => limits(),
        2 => frames::build_soc_frame(rt, true),
        3 => frames::build_measurements_frame(rt),
        4 => frame(id::MANUFACTURER, MANUFACTURER),
        5 => build_battery_info_frame(rt),
        6 => build_name_frame(secondary, 0),
        7 => build_name_frame(secondary, 1),
        8 => frames::build_modules_frame(),
        9 => frames::build_cell_extremes_frame(rt, false),
        10..=13 => frames::build_cell_id_frame(rt, cfg, slot - 10, CellIdStyle::Victron),
        14 => build_energy_frame(rt),
        15 => frames::build_capacity_frame(cfg),
        // Slot 16: `task.rs` sends 0x360 instead while DVCC asks for a full
        // charge; the GX keeps the text it has.
        16 => build_connection_info_frame(0),
        17 => build_serial_frame(secondary, 0),
        18 => build_serial_frame(secondary, 1),
        19 => build_connection_info_frame(1),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::can::frames::build_limits_frame;
    use crate::comms::can::frames::tests::{c_config, c_runtime, hex};

    fn c_secondary() -> [u8; crate::config::secondary::SECONDARY_BYTES] {
        let mut s = crate::config::secondary::SECONDARY_DEFAULTS;
        // seplos_emu.py writes this model over the defaults.
        s[NAME_OFFSET..NAME_OFFSET + 20].fill(0);
        s[NAME_OFFSET..NAME_OFFSET + 17].copy_from_slice(b"XZH16S100A-TEST01");
        s
    }

    /// Alarm and warning value of pair `n`.
    fn pair_of(a: &[u8; 8], n: usize) -> (u8, u8) {
        let shift = n % 4 * 2;
        ((a[n / 4] >> shift) & 3, (a[n / 4 + 4] >> shift) & 3)
    }

    /// Every frame of one cycle against the C V1.43l emulator capture
    /// (`seplos_emu.py 48200_APP_V1.43l.hex -p sma`).
    #[test]
    fn cycle_matches_c_firmware() {
        let (rt, cfg, sec) = (c_runtime(), c_config(), c_secondary());
        let mut alarms = ALARMS_INIT;
        update_alarms(&mut alarms, &rt);
        let expect = [
            (0x35A, "aaaaaa02aaaaaa06"),
            (0x351, "400220032003d001"),
            (0x355, "4b0064004c1d0000"),
            (0x356, "bd140000fb000000"),
            (0x35E, "5365706c6f732020"), // C: "Victron " (OpenSeplos: "Seplos")
            // C: version 00 01 and the rated 200 Ah (OpenSeplos: FW_VERSION and
            // the remaining 150 Ah, the GX's available capacity)
            (0x35F, "0000020096000000"),
            (0x370, "585a483136533130"),
            (0x371, "30412d5445535430"),
            (0x372, "0100000000000000"),
            (0x373, "ee0cfd0c2a012a01"),
            (0x374, "5061636b2d303123"),
            (0x375, "5061636b2d303123"),
            (0x376, "5061636b2d303123"),
            (0x377, "5061636b2d303123"),
            (0x378, "0400000004000000"),
            (0x379, "c800000000000000"),
        ];
        for (slot, (id, data)) in expect.iter().enumerate() {
            let f = build_slot_frame(slot as u8, &rt, &cfg, &sec, &alarms, || {
                build_limits_frame(&rt, 4640)
            })
            .unwrap();
            assert_eq!(f.id, *id, "slot {}", slot);
            let mut want = hex(data);
            if *id == 0x35F {
                // The expected bytes are 2.0's; the version is Cargo's.
                assert_eq!(want[2..4], [2, 0]);
                want[2..4].copy_from_slice(&crate::FW_VERSION);
            }
            assert_eq!(f.data, want, "slot {} id {:#x}", slot, id);
        }
        // C sends nothing in slots 16-19; OpenSeplos its name and version
        // (16, 19) and the serial (17, 18).
        let ids: Vec<u16> = (FRAMES..SLOTS)
            .map(|slot| build_slot_frame(slot, &rt, &cfg, &sec, &alarms, || unreachable!()).unwrap().id)
            .collect();
        assert_eq!(ids, [0x383, 0x380, 0x381, 0x384]);
    }

    #[test]
    fn connection_info_frames() {
        // The name and the build id, cut to fit; never the version.
        assert_eq!(&connection_info("OpenSeplos", "ab35154"), b"OpenSeplos ab351");
        assert_eq!(&connection_info("OpenSeplos", "ab35154+"), b"OpenSeplos ab35+");
        assert_eq!(&connection_info("OpenSeplos", "abc"), b"OpenSeplos abc\0\0");
        assert_eq!(&connection_info("OpenSeplos", "nogit"), b"OpenSeplos nogit");
        assert_eq!(&connection_info("OpenSeplos", ""), b"OpenSeplos\0\0\0\0\0\0");
        assert_eq!(&connection_info("ABCDEFGHIJKLMNOPQ", "ab35154"), b"ABCDEFGHIJKLMNOP");
        // This build's: "OpenSeplos " and the start of its build id.
        let id = env!("FW_BUILD_ID");
        assert!(CONNECTION_INFO.starts_with(b"OpenSeplos "));
        assert_eq!(CONNECTION_INFO[11], id.as_bytes()[0]);
        assert!(!CONNECTION_INFO.windows(crate::FW_VERSION_STR.len()).any(|w| w == crate::FW_VERSION_STR.as_bytes()));
        let mut both = [0u8; 16];
        both[..8].copy_from_slice(&build_connection_info_frame(0).data);
        both[8..].copy_from_slice(&build_connection_info_frame(1).data);
        assert_eq!((build_connection_info_frame(0).id, build_connection_info_frame(1).id), (0x383, 0x384));
        assert_eq!(both, CONNECTION_INFO);
    }

    /// A serial in the factory's format: "15SP05B2401010042" in 0x1700, sent without
    /// the version characters.
    #[test]
    fn serial_frames() {
        let mut sec = [0u8; 0x94];
        let serial = crate::config::secondary::SERIAL;
        sec[serial..serial + 17].copy_from_slice(b"15SP05B2401010042");
        assert_eq!(&build_serial_frame(&sec, 0).data, b"SP05B240");
        assert_eq!(&build_serial_frame(&sec, 1).data, b"1010042\0");
        assert_eq!(build_serial_frame(&sec, 1).id, 0x381);
        // A space ends it.
        sec[SERIAL_OFFSET + 4] = b' ';
        assert_eq!(&build_serial_frame(&sec, 0).data, b"SP05\0\0\0\0");
    }

    /// The development pack (290 Ah) as the GX reports it: Capacity 290,
    /// ChargedEnergy 52.9 kWh, DischargedEnergy 51.9 kWh.
    #[test]
    fn energy_and_capacity_like_real_pack() {
        let mut rt = c_runtime();
        rt.total_discharge_10ah = 5190;
        let mut cfg = c_config();
        cfg.rated_capacity_ah100 = 29000;
        let e = build_energy_frame(&rt).data;
        assert_eq!(u32::from_le_bytes([e[0], e[1], e[2], e[3]]), 529);
        assert_eq!(u32::from_le_bytes([e[4], e[5], e[6], e[7]]), 519);
        assert_eq!(&frames::build_capacity_frame(&cfg).data[..2], &290u16.to_le_bytes());
        // Installed: the rated 290 Ah; available: the remaining Ah, rounded.
        let mut rt = rt;
        rt.remaining_capacity_ah100 = 21663;
        assert_eq!(&build_battery_info_frame(&rt).data[4..6], &217u16.to_le_bytes());
        rt.remaining_capacity_ah100 = 21649;
        assert_eq!(&build_battery_info_frame(&rt).data[4..6], &216u16.to_le_bytes());
    }

    /// The warnings are C's: the same bytes for the BMS alarms C reports,
    /// and no alarm.
    #[test]
    fn alarms_quiet_and_c_warnings() {
        let rt = c_runtime();
        let mut a = ALARMS_INIT;
        update_alarms(&mut a, &rt);
        assert_eq!(a, [0xAA, 0xAA, 0xAA, 0x02, 0xAA, 0xAA, 0xAA, 0x06], "all ok");
        let mut rt = c_runtime();
        rt.voltage_flags = voltage::PACK_LOW;
        rt.temperature_flags = temperature::DISCHARGE_HIGH
            | temperature::DISCHARGE_LOW
            | temperature::CHARGE_HIGH
            | temperature::CHARGE_LOW;
        rt.current_flags = current::DISCHARGE_HIGH | current::CHARGE_HIGH;
        update_alarms(&mut a, &rt);
        assert_eq!(&a[4..7], &[0x5A, 0x55, 0xA9]);
        assert_eq!(&a[..4], &[0xAA, 0xAA, 0xAA, 0x02]);
    }

    /// Each protection or failure raises its own item as an alarm, and only
    /// that item (a short circuit raises both ShortCircuit and
    /// HighDischargeCurrent).
    #[test]
    fn alarms_report_protections() {
        const ALARM: (u8, u8) = (0b01, 0b10);
        const WARNING: (u8, u8) = (0b10, 0b01);
        let cases: &[(&str, fn(&mut BmsRuntimeState), Item, (u8, u8))] = &[
            ("cell OV protection", |r| r.voltage_flags = voltage::CELL_OVER_VOLTAGE, Item::HighCellVoltage, ALARM),
            ("cell high alarm", |r| r.voltage_flags = voltage::CELL_HIGH, Item::HighCellVoltage, WARNING),
            ("cell UV protection", |r| r.voltage_flags = voltage::CELL_UNDER_VOLTAGE, Item::LowVoltage, ALARM),
            ("pack UV protection", |r| r.voltage_flags = voltage::PACK_UNDER_VOLTAGE, Item::LowVoltage, ALARM),
            ("MOSFET over-temperature", |r| r.ambient_flags = ambient::MOSFET_OVER_TEMPERATURE, Item::HighTemperature, ALARM),
            ("discharge under-temperature", |r| r.temperature_flags = temperature::DISCHARGE_UNDER_TEMPERATURE, Item::LowTemperature, ALARM),
            ("charge over-temperature", |r| r.temperature_flags = temperature::CHARGE_OVER_TEMPERATURE, Item::HighChargeTemperature, ALARM),
            ("charge under-temperature", |r| r.temperature_flags = temperature::CHARGE_UNDER_TEMPERATURE, Item::LowChargeTemperature, ALARM),
            ("discharge over-current", |r| r.current_flags = current::DISCHARGE_OVER_CURRENT, Item::HighDischargeCurrent, ALARM),
            ("short circuit", |r| r.current_flags = current::SHORT_CIRCUIT, Item::ShortCircuit, ALARM),
            ("charge over-current lock", |r| r.current_flags = current::CHARGE_OVER_CURRENT_SECONDARY_LOCK, Item::HighChargeCurrent, ALARM),
            ("AFE failure", |r| r.failure_flags = failure::AFE, Item::InternalFailure, ALARM),
            ("current not calibrated", |r| r.current_flags = current::ZERO_POINT_UNCALIBRATED, Item::InternalFailure, WARNING),
            ("cell difference failure", |r| r.failure_flags = failure::CELL_DIFFERENCE, Item::CellImbalance, ALARM),
            ("cell difference high", |r| r.soc_balance_flags = soc_balance::CELL_DIFFERENCE_HIGH, Item::CellImbalance, WARNING),
        ];
        let short_circuit = [Item::ShortCircuit as usize, Item::HighDischargeCurrent as usize];
        for &(name, set, item, want) in cases {
            let mut rt = c_runtime();
            set(&mut rt);
            let mut a = ALARMS_INIT;
            update_alarms(&mut a, &rt);
            let n = item as usize;
            assert_eq!(pair_of(&a, n), want, "{name}");
            for m in (1..=12).filter(|&m| m != n && m != 9) {
                if !(short_circuit.contains(&n) && short_circuit.contains(&m)) {
                    assert_eq!(pair_of(&a, m), (0b10, 0b10), "{name}: pair {m}");
                }
            }
        }
    }

    #[test]
    fn name_padding() {
        let mut sec = c_secondary();
        sec[NAME_OFFSET..NAME_OFFSET + 20].fill(0);
        sec[NAME_OFFSET..NAME_OFFSET + 16].copy_from_slice(b"BMS16S200A-SP05B");
        assert_eq!(&build_name_frame(&sec, 0).data, b"BMS16S20");
        assert_eq!(&build_name_frame(&sec, 1).data, b"0A-SP05B");
        sec[NAME_OFFSET + 3] = 0;
        assert_eq!(&build_name_frame(&sec, 0).data, b"BMS     ");
        assert_eq!(&build_name_frame(&sec, 1).data, b"        ");
    }
}
