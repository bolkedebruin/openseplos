//! What a pack says about itself: the heartbeat (type 1) and the six status
//! pages (type 5), with their encodings (`DESIGN.md`, "Heartbeat" and
//! "Status pages"). All little endian.

use super::frame::{le16, le32, put16, put32};
use super::NO_MASTER;

/// The bank's alarm and protection bits (the LIMITS page carries alarms,
/// TEMPS the protections). The firmware maps its runtime flags to them; the
/// master maps the OR back to 0x35A (`comms::can::bank_link`).
pub mod alarm {
    pub const CELL_HIGH: u16 = 1 << 0;
    pub const CELL_LOW: u16 = 1 << 1;
    /// Discharge, ambient or MOSFET temperature.
    pub const TEMP_HIGH: u16 = 1 << 2;
    pub const TEMP_LOW: u16 = 1 << 3;
    pub const CHARGE_OC: u16 = 1 << 4;
    pub const DISCHARGE_OC: u16 = 1 << 5;
    pub const IMBALANCE: u16 = 1 << 6;
    pub const INTERNAL: u16 = 1 << 7;
    /// The charge temperature (Victron has items of its own for it).
    pub const CHARGE_TEMP_HIGH: u16 = 1 << 8;
    pub const CHARGE_TEMP_LOW: u16 = 1 << 9;
    /// Protections only: a short circuit or its lock.
    pub const SHORT_CIRCUIT: u16 = 1 << 10;
    /// LIMITS only: this pack's DVCC asks the inverter for a full charge
    /// (Victron 0x360, Pylon 0x35C bit 3); the master sends it while any
    /// pack does.
    pub const FULL_CHARGE_REQUEST: u16 = 1 << 15;
    /// LIMITS only, a state rather than an alarm: the pack's charge path is
    /// its current limiter (limiter FET on, charge FET off): it takes at
    /// most what the limiter circuit passes, which the firmware does not
    /// know (`aggregate`, "limited").
    pub const CHARGE_LIMITED: u16 = 1 << 14;
}

/// The pack's own values, from the firmware (the node's input).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct PackStatus {
    /// Charge voltage limit, 10 mV.
    pub cvl_10mv: u16,
    /// Charge current limit, 0.1 A.
    pub ccl_da: u16,
    /// Discharge current limit, 0.1 A.
    pub dcl_da: u16,
    pub alarms: u16,
    pub protections: u16,
    /// Pack voltage, 10 mV.
    pub voltage_10mv: u16,
    /// Current, 0.1 A, + = charge.
    pub current_da: i16,
    /// 0.1 %.
    pub soc_permille: u16,
    /// 0.1 %.
    pub soh_permille: u16,
    pub cell_min_mv: u16,
    pub cell_max_mv: u16,
    pub cell_min_idx: u8,
    pub cell_max_idx: u8,
    /// Full capacity, 0.1 Ah.
    pub capacity_dah: u16,
    /// 0.1 °C.
    pub temp_min_dc: i16,
    pub temp_max_dc: i16,
    pub temp_min_idx: u8,
    pub temp_max_idx: u8,
    /// The charge path is open: the charge FET (full) or the current
    /// limiter (limited, `charge_limited`). Both off: blocked.
    pub charge_on: bool,
    /// The charge path is the current limiter (the charge FET off).
    pub charge_limited: bool,
    /// Discharge MOSFET on.
    pub discharge_on: bool,
}

/// A heartbeat's role field.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum HbRole {
    /// Listening, or a candidate: follows no master.
    #[default]
    None,
    Follower,
    Master,
}

/// The heartbeat (type 1).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Heartbeat {
    pub role: HbRole,
    /// Hears the inverter (0x305/0x307), stable.
    pub inv: bool,
    /// Could become master.
    pub eligible: bool,
    pub charge_on: bool,
    pub discharge_on: bool,
    /// Its block differs from the master's, or it was never synced.
    pub unsynced: bool,
    /// A block of its own was replaced (foreign, newer or conflicting).
    pub config_flag: bool,
    /// A master for `SETTLED` or longer (role code 3).
    pub settled: bool,
    /// The master it follows; its own address when master; `NO_MASTER`.
    pub master: u8,
    /// NAME bits 16..63.
    pub rank_name: u64,
}

impl Default for Heartbeat {
    fn default() -> Self {
        Heartbeat {
            role: HbRole::None,
            inv: false,
            eligible: false,
            charge_on: false,
            discharge_on: false,
            unsynced: false,
            config_flag: false,
            settled: false,
            master: NO_MASTER,
            rank_name: 0,
        }
    }
}

impl Heartbeat {
    pub fn encode(&self) -> [u8; 8] {
        let role = match self.role {
            HbRole::None => 0,
            HbRole::Follower => 1,
            HbRole::Master => 2 + self.settled as u8,
        };
        let flags = role
            | (self.inv as u8) << 2
            | (self.eligible as u8) << 3
            | (self.charge_on as u8) << 4
            | (self.discharge_on as u8) << 5
            | (self.unsynced as u8) << 6
            | (self.config_flag as u8) << 7;
        let n = (self.rank_name & 0xFFFF_FFFF_FFFF).to_le_bytes();
        [flags, self.master, n[0], n[1], n[2], n[3], n[4], n[5]]
    }

    /// Every 8 bytes decode (no reserved bits to reject).
    pub fn decode(d: &[u8; 8]) -> Heartbeat {
        let role = match d[0] & 3 {
            0 => HbRole::None,
            1 => HbRole::Follower,
            _ => HbRole::Master,
        };
        let mut n = [0u8; 8];
        n[..6].copy_from_slice(&d[2..8]);
        Heartbeat {
            role,
            inv: d[0] & 1 << 2 != 0,
            eligible: d[0] & 1 << 3 != 0,
            charge_on: d[0] & 1 << 4 != 0,
            discharge_on: d[0] & 1 << 5 != 0,
            unsynced: d[0] & 1 << 6 != 0,
            config_flag: d[0] & 1 << 7 != 0,
            settled: d[0] & 3 == 3,
            master: d[1],
            rank_name: u64::from_le_bytes(n),
        }
    }
}

/// The status pages (the aux byte of a STATUS frame).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Page {
    Limits = 0,
    Meas = 1,
    Cells = 2,
    Temps = 3,
    Config = 4,
    System = 5,
}

impl Page {
    pub fn from_u8(v: u8) -> Option<Page> {
        Some(match v {
            0 => Page::Limits,
            1 => Page::Meas,
            2 => Page::Cells,
            3 => Page::Temps,
            4 => Page::Config,
            5 => Page::System,
            _ => return None,
        })
    }
}

/// One page per heartbeat, in this order: LIMITS every other heartbeat
/// (400 ms), the rest every 2 s, the config pages first after a claim.
pub const ROTATION: [Page; 10] = [
    Page::Limits,
    Page::Config,
    Page::Limits,
    Page::System,
    Page::Limits,
    Page::Meas,
    Page::Limits,
    Page::Cells,
    Page::Limits,
    Page::Temps,
];

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Limits {
    pub cvl_10mv: u16,
    pub ccl_da: u16,
    pub dcl_da: u16,
    pub alarms: u16,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Meas {
    pub voltage_10mv: u16,
    pub current_da: i16,
    pub soc_permille: u16,
    pub soh_permille: u16,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Cells {
    pub min_mv: u16,
    pub max_mv: u16,
    pub min_idx: u8,
    pub max_idx: u8,
    pub capacity_dah: u16,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Temps {
    pub min_dc: i16,
    pub max_dc: i16,
    pub min_idx: u8,
    pub max_idx: u8,
    pub protections: u16,
}

/// The block a pack holds: its `(epoch, CRC)` ...
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct CfgPage {
    pub epoch: u32,
    pub crc: u32,
}

/// ... and its lineage, and where the pack sits in the chain (bytes 5-7:
/// position, count, then flags and status: `chain::ChainInfo::to_bits`,
/// 0 = `Off`; `DESIGN.md`, "The chain position").
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SysPage {
    pub system_id: u32,
    pub version: u8,
    /// `ChainInfo::to_bits` (its low 24 bits).
    pub chain: u32,
}

impl SysPage {
    pub fn chain(&self) -> super::chain::ChainInfo {
        super::chain::ChainInfo::from_bits(self.chain)
    }
}

/// A decoded page.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PageData {
    Limits(Limits),
    Meas(Meas),
    Cells(Cells),
    Temps(Temps),
    Config(CfgPage),
    System(SysPage),
}

impl PageData {
    pub fn page(&self) -> Page {
        match self {
            PageData::Limits(_) => Page::Limits,
            PageData::Meas(_) => Page::Meas,
            PageData::Cells(_) => Page::Cells,
            PageData::Temps(_) => Page::Temps,
            PageData::Config(_) => Page::Config,
            PageData::System(_) => Page::System,
        }
    }

    pub fn encode(&self) -> [u8; 8] {
        let mut d = [0u8; 8];
        match *self {
            PageData::Limits(l) => {
                put16(&mut d, 0, l.cvl_10mv);
                put16(&mut d, 2, l.ccl_da);
                put16(&mut d, 4, l.dcl_da);
                put16(&mut d, 6, l.alarms);
            }
            PageData::Meas(m) => {
                put16(&mut d, 0, m.voltage_10mv);
                put16(&mut d, 2, m.current_da as u16);
                put16(&mut d, 4, m.soc_permille);
                put16(&mut d, 6, m.soh_permille);
            }
            PageData::Cells(c) => {
                put16(&mut d, 0, c.min_mv);
                put16(&mut d, 2, c.max_mv);
                d[4] = c.min_idx;
                d[5] = c.max_idx;
                put16(&mut d, 6, c.capacity_dah);
            }
            PageData::Temps(t) => {
                put16(&mut d, 0, t.min_dc as u16);
                put16(&mut d, 2, t.max_dc as u16);
                d[4] = t.min_idx;
                d[5] = t.max_idx;
                put16(&mut d, 6, t.protections);
            }
            PageData::Config(c) => {
                put32(&mut d, 0, c.epoch);
                put32(&mut d, 4, c.crc);
            }
            PageData::System(s) => {
                put32(&mut d, 0, s.system_id);
                d[4] = s.version;
                d[5] = (s.chain >> 8) as u8;
                d[6] = (s.chain >> 16) as u8;
                d[7] = s.chain as u8;
            }
        }
        d
    }

    pub fn decode(page: Page, d: &[u8; 8]) -> PageData {
        match page {
            Page::Limits => PageData::Limits(Limits {
                cvl_10mv: le16(d, 0),
                ccl_da: le16(d, 2),
                dcl_da: le16(d, 4),
                alarms: le16(d, 6),
            }),
            Page::Meas => PageData::Meas(Meas {
                voltage_10mv: le16(d, 0),
                current_da: le16(d, 2) as i16,
                soc_permille: le16(d, 4),
                soh_permille: le16(d, 6),
            }),
            Page::Cells => PageData::Cells(Cells {
                min_mv: le16(d, 0),
                max_mv: le16(d, 2),
                min_idx: d[4],
                max_idx: d[5],
                capacity_dah: le16(d, 6),
            }),
            Page::Temps => PageData::Temps(Temps {
                min_dc: le16(d, 0) as i16,
                max_dc: le16(d, 2) as i16,
                min_idx: d[4],
                max_idx: d[5],
                protections: le16(d, 6),
            }),
            Page::Config => PageData::Config(CfgPage { epoch: le32(d, 0), crc: le32(d, 4) }),
            Page::System => PageData::System(SysPage {
                system_id: le32(d, 0),
                version: d[4],
                chain: d[7] as u32 | (d[5] as u32) << 8 | (d[6] as u32) << 16,
            }),
        }
    }
}

impl PackStatus {
    pub fn limits(&self) -> Limits {
        let limited = if self.charge_on && self.charge_limited { alarm::CHARGE_LIMITED } else { 0 };
        Limits { cvl_10mv: self.cvl_10mv, ccl_da: self.ccl_da, dcl_da: self.dcl_da, alarms: self.alarms | limited }
    }

    pub fn meas(&self) -> Meas {
        Meas {
            voltage_10mv: self.voltage_10mv,
            current_da: self.current_da,
            soc_permille: self.soc_permille,
            soh_permille: self.soh_permille,
        }
    }

    pub fn cells(&self) -> Cells {
        Cells {
            min_mv: self.cell_min_mv,
            max_mv: self.cell_max_mv,
            min_idx: self.cell_min_idx,
            max_idx: self.cell_max_idx,
            capacity_dah: self.capacity_dah,
        }
    }

    pub fn temps(&self) -> Temps {
        Temps {
            min_dc: self.temp_min_dc,
            max_dc: self.temp_max_dc,
            min_idx: self.temp_min_idx,
            max_idx: self.temp_max_idx,
            protections: self.protections,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heartbeat_round_trips() {
        let hb = Heartbeat {
            role: HbRole::Master,
            inv: true,
            eligible: true,
            charge_on: false,
            discharge_on: true,
            unsynced: false,
            config_flag: true,
            settled: false,
            master: 7,
            rank_name: 0xABCD_EF01_2345,
        };
        assert_eq!(Heartbeat::decode(&hb.encode()), hb);
        let settled = Heartbeat { settled: true, ..hb };
        assert_eq!(settled.encode()[0] & 3, 3);
        assert_eq!(Heartbeat::decode(&settled.encode()), settled);
    }

    #[test]
    fn pages_round_trip() {
        let s = PackStatus {
            cvl_10mv: 5600,
            ccl_da: 1000,
            dcl_da: 1500,
            alarms: alarm::CELL_HIGH,
            protections: alarm::TEMP_LOW,
            voltage_10mv: 5321,
            current_da: -1234,
            soc_permille: 875,
            soh_permille: 990,
            cell_min_mv: 3301,
            cell_max_mv: 3345,
            cell_min_idx: 3,
            cell_max_idx: 15,
            capacity_dah: 2000,
            temp_min_dc: -55,
            temp_max_dc: 312,
            temp_min_idx: 1,
            temp_max_idx: 4,
            charge_on: true,
            charge_limited: false,
            discharge_on: true,
        };
        for p in [
            PageData::Limits(s.limits()),
            PageData::Meas(s.meas()),
            PageData::Cells(s.cells()),
            PageData::Temps(s.temps()),
            PageData::Config(CfgPage { epoch: 0xDEAD_BEEF, crc: 0x1234_5678 }),
            PageData::System(SysPage { system_id: 42, version: 1, chain: 0 }),
            PageData::System(SysPage {
                system_id: 42,
                version: 1,
                chain: crate::bank::chain::ChainInfo {
                    above: true,
                    below: false,
                    position: Some(16),
                    count: Some(16),
                    top: false,
                    status: crate::bank::chain::Status::Ready,
                }
                .to_bits(),
            }),
        ] {
            assert_eq!(PageData::decode(p.page(), &p.encode()), p);
        }
    }

    #[test]
    fn the_rotation_sends_limits_every_other_heartbeat_and_config_first() {
        assert!(ROTATION.iter().step_by(2).all(|p| *p == Page::Limits));
        assert_eq!(ROTATION[1], Page::Config);
        assert_eq!(ROTATION[3], Page::System);
        for p in [Page::Meas, Page::Cells, Page::Temps, Page::Config, Page::System] {
            assert_eq!(ROTATION.iter().filter(|q| **q == p).count(), 1);
        }
    }
}
