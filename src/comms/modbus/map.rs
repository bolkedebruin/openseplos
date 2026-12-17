//! The Modbus register map by name: function codes, exception codes, the
//! register groups and the single registers. `REGISTERS.md` has what each
//! one holds and the C references; BMS-Studio's names are in the comments.

/// Function codes.
pub mod fc {
    pub const READ_COILS: u8 = 0x01;
    pub const READ_INPUT_REGISTERS: u8 = 0x04;
    pub const WRITE_COILS: u8 = 0x0F;
    pub const WRITE_REGISTERS: u8 = 0x10;
    /// Set in a reply's function code when it is an exception.
    pub const EXCEPTION: u8 = 0x80;
}

/// Exception codes (the byte after the function code in an exception reply).
pub mod exception {
    pub const ILLEGAL_FUNCTION: u8 = 0x01;
    pub const ILLEGAL_DATA_ADDRESS: u8 = 0x02;
    /// C sends no reply at all instead of this one on its RS485 ports
    /// (`task.rs`).
    pub const ILLEGAL_DATA_VALUE: u8 = 0x03;
    /// The bootloader update channel refused the request; its status
    /// register says why (`platform::bl_update`, not in C).
    pub const SLAVE_FAILURE: u8 = 0x04;
    pub const SLAVE_BUSY: u8 = 0x06;
}

/// A register's group: its high byte.
pub const fn group_of(addr: u16) -> u16 {
    addr & 0xFF00
}

/// A register's position in its group: its low byte.
pub const fn offset_in_group(addr: u16) -> usize {
    (addr & 0x00FF) as usize
}

/// The register groups.
pub mod group {
    /// FC04 "PIA": pack voltage, current, capacities, limits (`registers`).
    pub const TELEMETRY: u16 = 0x1000;
    /// FC04 "PIB": cell voltages and temperatures (`registers`).
    pub const CELLS: u16 = 0x1100;
    /// FC01 "PIC": the status, alarm and protection bits.
    pub const STATUS_BITS: u16 = 0x1200;
    /// FC04 / FC10 "SPA": the config (`registers`, `config::write`).
    pub const CONFIG: u16 = 0x1300;
    /// FC01 / FC0F "SFA": the config switch bits.
    pub const SWITCHES: u16 = 0x1400;
    /// FC04 / FC10: the clock, the history schedule, calibrations, commands
    /// ([`super::command`]).
    pub const COMMANDS: u16 = 0x1500;
    /// FC04: history records (`task.rs` answers them).
    pub const HISTORY: u16 = 0x1600;
    /// FC04 / FC10: the product identity.
    pub const IDENTITY: u16 = 0x1700;
    /// FC04 / FC10: the inverter protocol (`pcs`).
    pub const PROTOCOL: u16 = 0x1800;
    /// FC04: the system snapshot (`system`).
    pub const SYSTEM: u16 = 0x2000;
    /// FC04: the extremes part of the snapshot.
    pub const EXTREMES: u16 = 0x2100;
    /// FC01: the snapshot's status bits.
    pub const SYSTEM_STATUS: u16 = 0x2200;
    /// FC04: the SOC state (`system`).
    pub const SOC_STATE: u16 = 0x2900;
    /// FC04 0x8000 and up: the firmware log and crash record (OpenSeplos
    /// only, `platform::debug_log`).
    pub const LOG: u16 = 0x8000;
    /// FC04 / FC10: OpenSeplos settings and status (not in C,
    /// [`super::openseplos`]).
    pub const OPENSEPLOS: u16 = 0xA000;
    // 0xB000..0xEFFF, the bootloader update channel: `platform::bl_update::reg`.
}

/// FC10 registers in [`group::COMMANDS`].
pub mod command {
    /// "Set / Synchronize Time".
    pub const CLOCK: u16 = 0x1500;
    /// History timed recording: start, end, interval.
    pub const HISTORY_SCHEDULE: u16 = 0x1504;
    /// Zero-current calibration.
    pub const ZERO_CURRENT: u16 = 0x150D;
    /// Current gain calibration: the real current, 10 mA.
    pub const CURRENT_GAIN: u16 = 0x150E;
    /// Cell voltage calibration: the real cell voltage, mV.
    pub const CELL_VOLTAGE: u16 = 0x150F;
    /// "Discharging FETs Off" / "On".
    pub const DISCHARGE_FETS: u16 = 0x1510;
    /// "Charging FETs Off".
    pub const CHARGE_FETS_OFF: u16 = 0x1511;
    /// "Current Limit FETs Off".
    pub const LIMITER_FETS_OFF: u16 = 0x1512;
    /// "Precharging FETs On" (hidden in BMS-Studio).
    pub const PRECHARGE_FETS_ON: u16 = 0x1513;
    /// "Heater FETs On".
    pub const HEATER_FETS_ON: u16 = 0x1514;
    /// "Charging FETs On".
    pub const CHARGE_FETS_ON: u16 = 0x1515;
    /// "Running Data Clear": total discharge and cycles to 0.
    pub const RUNNING_DATA_CLEAR: u16 = 0x1516;
    /// "System Power Off".
    pub const POWER_OFF: u16 = 0x1517;
    /// "System Reset".
    pub const SYSTEM_RESET: u16 = 0x1518;
    /// UpdateBMS "Online Upgrade": reset into the bootloader.
    pub const ONLINE_UPGRADE: u16 = 0x1519;
    /// The three "off" tests at once (not in BMS-Studio).
    pub const MAINTENANCE: u16 = 0x151A;
    /// "Parameter Reset": factory defaults.
    pub const PARAMETER_RESET: u16 = 0x151B;
    /// The aerosol contact level from the display bus.
    pub const AEROSOL_LEVEL: u16 = 0x151C;
    /// One buzzer beep.
    pub const BUZZER: u16 = 0x151D;
    /// The value most commands take.
    pub const ENABLE: u16 = 0x55AA;
    /// The value that undoes a MOSFET test (and a few other meanings).
    pub const DISABLE: u16 = 0xAA55;
}

/// FC10 registers in [`group::PROTOCOL`].
pub mod protocol {
    /// Select the inverter protocol (cfg+0xD0).
    pub const SELECT: u16 = 0x1800;
    /// The display's protocol-list query.
    pub const LCD_QUERY: u16 = 0x1823;
}

/// FC04 registers in [`group::CONFIG`] that C answers with live values, not
/// the stored config: the full and the remaining capacity (Ah x 100).
pub mod live_config {
    pub const FULL_CAPACITY: usize = 0x59;
    pub const REMAINING_CAPACITY: usize = 0x5A;
}

/// FC04 / FC10 registers in [`group::OPENSEPLOS`] (not in C).
pub mod openseplos {
    /// R/W: ask the inverter for a full charge after this many days without
    /// one, 0 = never (`storage::settings`).
    pub const FULL_CHARGE_REQUEST_DAYS: u16 = 0xA000;
    /// R: whole days since the last full charge (0xFFFF: not known yet).
    pub const DAYS_SINCE_FULL: u16 = 0xA001;
    /// R: 1 while the BMS asks the inverter for a full charge.
    pub const REQUEST_ACTIVE: u16 = 0xA002;
    /// R/W: a manual full-charge trigger (`storage::full_charge`): write 1
    /// to start it, 0 to stop it; reads 1 until the full charge it asks for
    /// ends (in float it waits for the re-bulk; [`REQUEST_ACTIVE`] says
    /// when it goes out). Not kept across a restart.
    pub const MANUAL_REQUEST: u16 = 0xA003;
    /// R: DVCC's phase (`charge::dvcc_log`): 0 bulk, 1 absorption, 2 float;
    /// 0xFFFF while DVCC does not run.
    pub const DVCC_PHASE: u16 = 0xA004;
    /// R: why the last float started: 0 none yet, 1 balanced, 2 absorption
    /// time, 3 cell stop, 4 tail current, 5 top-cell tail.
    pub const FLOAT_REASON: u16 = 0xA005;
    /// R/W: bank mode (`storage::settings`): 0 off, 1 on (CAN), 3 on
    /// (RS485); saved, in force at the next start.
    pub const BANK_MODE: u16 = 0xA006;
    /// The RS485 bank's slots: 0 (16) or 2-16, from the next start.
    pub const BANK_SLOTS: u16 = 0xA007;
    /// R/W: the UART4 baud / 100 (`storage::settings`): 192 (19200, the
    /// default) or 1152 (115200); saved, in force at the next start. Safe
    /// mode runs 19200 whatever it says.
    pub const UART4_BAUD: u16 = 0xA008;
    /// R/W: what replaces the backstop on the raw voltage
    /// (`charge::ccl::IrMode`): 0 auto (the backstop less I x R and the
    /// state-of-power limit, while the resistance is believed), 1 off (the
    /// backstop on the raw voltage), 2 the compensated curve only, 3 the
    /// state-of-power limit only. Saved (`charge::ccl::Record`), in force
    /// at once.
    pub const IR_MODE: u16 = 0xA009;
    /// R/W: the cold C-rate limit (`charge::ccl::COLD_CRATE`): 0 on (the
    /// default), 1 off. Saved, in force at once.
    pub const COLD_MODE: u16 = 0xA00A;
    /// W: 1 forgets the learned resistances (per cell and per band, and
    /// the baselines), e.g. after a busbar repair; reads 0.
    pub const RESET_RESISTANCE: u16 = 0xA00B;
    /// R: this firmware's version (`crate::fw_version_words`), 4 words:
    /// major, minor, patch, flags (bit 0 a pre-release). The Cargo version
    /// (`crate::FW_VERSION_STR`); the build is in the log header (0x8000).
    /// Builds before 2.0.0 read 0 here.
    pub const FW_VERSION: u16 = 0xA00C;
    /// R: the bank status (`comms::can::bank_link::STATUS`), 0xA010..
    /// [`BANK_FIELDS`]: role (0 bank mode off, 1 listening, 2 follower, 3
    /// candidate, 4 master), own address (0 none yet, 0xFE none free), NAME
    /// (4 words, high first), the master's address (0 none), packs online,
    /// offline, the block's epoch, CRC and system id (2 words each, high
    /// first), flags (`bank_link::flag`), the last settings write's result
    /// (`bank_link::write_code`), the bank's CVL (10 mV), CCL, DCL (0.1 A)
    /// and SOC (0.1 %), alarms (`bank_link::alarm_bit`).
    pub const BANK_STATUS: u16 = 0xA010;
    /// R: the inverter on CAN (`power::shutdown::inverter_word`): bit 0
    /// connected (its keepalive 0x305/0x307 within 10 minutes; the standby
    /// time waits), bit 1 heard since the start.
    pub const INVERTER: u16 = 0xA02A;
    /// R/W: the system block's fields 0-12 (`bank::sysconfig::field`; 0 the
    /// layout version, read only). A write goes to the bank's master
    /// (`Inputs::write`); its result shows in 0xA020. Bank mode only.
    pub const BANK_FIELDS: u16 = 0xA030;
    /// One past the last settings/status register: the system block's
    /// fields end it.
    pub const END: u16 = BANK_FIELDS + crate::bank::sysconfig::FIELDS as u16;
    const _: () = assert!(END == 0xA03D);
    /// R: what the SOC estimator learned (`soc::learn`), 0xA040..
    /// [`SOC_LEARNED_END`]: version; the standby drain counted (mA), its
    /// estimates, the last estimate (mA, i16), the count's error at that
    /// full sync (10 mAh, i16, + = SOC read high) and its interval (0.1 h);
    /// the open interval: 1 open / 0 none, running time (0.1 h), charge
    /// counted (10 mAh, i16), discharge (Ah); capacity estimates, the last
    /// one (Ah x 100, 0 none), the last anchor's SOC (0.1 %, 0xFFFF none)
    /// and the charge counted since it (10 mAh, i16); 0; what this start
    /// restored (0 not yet, 1 defaults, 2 learned values only, 3 all).
    /// 0x8000 = none in the i16 words.
    pub const SOC_LEARNED: u16 = 0xA040;
    pub const SOC_LEARNED_END: u16 = 0xA050;
    /// R: the state of health (`soc::soh::Report::word`), 0xA050..
    /// [`SOH_END`]: version; the SOH reported (0.1 %, as 0x1006), its source
    /// (0 the model, 1 the anchor estimates, 2 the plateau step), the cycle
    /// model's SOH, the measured SOH (0 not yet); the anchor estimates'
    /// capacity (their span-weighted median, Ah x 100, 0 none), qualified estimates, estimates in the median, estimates not
    /// qualified (temperature); the last qualified estimate (Ah x 100), its
    /// span's lowest temperature (0.1 °C, i16, 0x8000 none), days since it
    /// (0xFFFF none); 0 (was the equivalent full cycles, now 0x1007's
    /// count), 0, 0; what the start found (0
    /// read failed, 1 no record, 2 restored, 3 another rated capacity).
    pub const SOH: u16 = 0xA050;
    pub const SOH_END: u16 = 0xA060;
    /// R: the charge current limit and its limiters (`charge::ccl::report`,
    /// layout in REGISTERS.md "Charge current limit"), 0xA060..[`CCL_END`];
    /// all 0 while DVCC does not run (and with `c-limits`).
    pub const CCL: u16 = 0xA060;
    pub const CCL_END: u16 = CCL + crate::charge::ccl::REPORT_LEN as u16;
    /// R: the state of health's parts (`soc::soh::Report::part`, layout in
    /// REGISTERS.md "State of health: its parts"), 0xA0C0..[`SOH_PARTS_END`]:
    /// the plateau step's results and `Q_low`, the anchors' weighted
    /// median, the model (calendar, cycles), the resistance growth, the
    /// confidence word. One word written: [`IN_SERVICE`].
    pub const SOH_PARTS: u16 = 0xA0C0;
    pub const SOH_PARTS_END: u16 = SOH_PARTS + crate::soc::soh::PARTS_LEN;
    /// R/W: "in service since" (days since 2000-01-01, 0 not set; at most
    /// today): the calendar model's age before this build's first start.
    pub const IN_SERVICE: u16 = SOH_PARTS + 0x1E;
    const _: () = assert!(CCL_END <= SOH_PARTS && SOH_PARTS_END <= LEARNED);
    /// R: balancing learned per pack (`outputs::balance_learn`), 0xA100..
    /// [`LEARNED_END`]: version, cells, resistance windows, knee charges,
    /// pairs, balance current (mA), last knee charge (RTC s since 2000, u32
    /// high word first); the average cell's resistance: 0xA108 its windows,
    /// 0xA109 the last window's (µΩ, 0 = none yet), 0xA10A that window's
    /// mean temperature (0.1 °C, i16), 0xA10B..0xA10F 0; per cell from
    /// 0xA110 the relative resistance (µΩ, i16), from 0xA120 the last knee
    /// lag (mAh, 0xFFFF did not cross), from 0xA130 the bleed minutes since,
    /// from 0xA140 the relative leakage (µA, i16); 0x8000 = not known. Per
    /// 5 °C temperature band (`balance_learn::t_band`: band k is [5k, 5k+5)
    /// °C, the first and last open) from 0xA150 the average cell's
    /// resistance (µΩ, 0 = not known), from 0xA158 its windows.
    pub const LEARNED: u16 = 0xA100;
    pub const LEARNED_END: u16 = 0xA160;
}
