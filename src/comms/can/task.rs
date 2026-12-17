//! The inverter CAN task on CAN2: sends the selected protocol's frames and
//! reads what the inverter sends.
//!
//! `config.protocol_index` selects the protocol, as in C's protocol table:
//! 5 runs Victron (`victron.rs`: 20 slots of 50 ms), any other index runs
//! Pylon (`pylon.rs`: 14 slots of 71 ms). A config write that changes the
//! index switches the protocol at the next cycle start, as C's protocol
//! scheduler does (0x0801172C -> 0x0801168C).
//!
//! Each slot sends one frame. 0x351 carries DVCC's limits (`limits.rs`), or
//! C's with `--features c-limits`.
//!
//! Slots run on fixed deadlines, one slot length apart, so a slot's work
//! does not add up over a cycle: Victron's is 1.000 s and Pylon's 0.994 s,
//! as C's slot counters count them in TIM2's 1 ms ticks (C clears its
//! counter when it sends; it is late only when its main loop is). A slot
//! that is already overdue goes at once and the deadlines count on from
//! it ([`next_deadline`]), as C's counter does: no burst of missed slots.
//!
//! Received frames: C ignores the inverter in both protocols. OpenSeplos
//! counts the inverter's keepalive frames (0x305, 0x307) into
//! `InverterFeedback`; DVCC lowers the limits when they stop.

use crate::config::types::InverterFeedback;

/// CAN bit rate of both protocols.
pub const BITRATE: u32 = 500_000;

/// [`BITRATE`] on CAN2 (APB1, 24 MHz): what embassy's
/// `can::util::calc_can_timings(24 MHz, 500 000)` returns, as constants:
/// 48 clocks per bit = prescaler 3 x 16 quanta (1 + seg1 13 + seg2 2,
/// sample point 87.5 %), SJW 1; BTR BRP=2 TS1=12 TS2=1 SJW=0. Not
/// `Can::set_bitrate`: its `unwrap` of the calculation pulls core::fmt
/// (the error's `Debug`) into the image, ~3.5 KB with the rest of it.
/// Must change with the APB1 clock (`main.rs` clock_config).
#[cfg(feature = "hal")]
pub fn set_bit_timing(can: &mut embassy_stm32::can::Can<'_>) {
    use core::num::{NonZeroU16, NonZeroU8};
    const fn nz8(v: u8) -> NonZeroU8 {
        match NonZeroU8::new(v) {
            Some(v) => v,
            None => panic!(),
        }
    }
    const TIMING: embassy_stm32::can::util::NominalBitTiming = embassy_stm32::can::util::NominalBitTiming {
        prescaler: match NonZeroU16::new(3) {
            Some(v) => v,
            None => panic!(),
        },
        seg1: nz8(13),
        seg2: nz8(2),
        sync_jump_width: nz8(1),
    };
    const _: () = assert!(24_000_000 / (3 * (1 + 13 + 2)) == BITRATE);
    can.modify_config().set_bit_timing(TIMING);
}

/// Frames the inverter sends.
pub mod rx_id {
    /// Pylon inverters' keepalive; a Victron GX sends it too.
    pub const KEEPALIVE: u16 = 0x305;
    /// A BMS frame (0x35C, charge and discharge enable), seen when another
    /// BMS shares the bus.
    pub const BMS_REQUEST: u16 = 0x35C;
    /// A Victron GX's "...VIC" frame, about once a second (`VICTRON_GX.md`).
    /// Not 0x35E: that is a BMS's own manufacturer frame (no source says an
    /// inverter echoes it), so another BMS on the bus would hide a lost
    /// inverter (emulator 2026-12-06; bank mode counts the same two IDs).
    pub const GX_HELLO: u16 = 0x307;
}

/// The next slot's deadline: one slot length after the last one (`last`).
/// If that has passed already (the task was held up longer than a slot),
/// `now`: the late slot goes at once and the schedule counts on from it,
/// as C's counter does after a late frame, with no burst of missed slots.
/// In time-driver ticks.
pub fn next_deadline(last: u64, slot: u64, now: u64) -> u64 {
    let next = last + slot;
    if next < now { now } else { next }
}

/// Handles a received frame. Returns true if it was an inverter keepalive.
pub fn process_rx_frame(id: u16, _data: &[u8; 8], feedback: &mut InverterFeedback) -> bool {
    match id {
        // Another BMS on the bus must not switch our charging off.
        rx_id::BMS_REQUEST => false,
        rx_id::KEEPALIVE | rx_id::GX_HELLO => {
            feedback.handle_keepalive();
            true
        }
        _ => false,
    }
}

#[cfg(feature = "hal")]
mod hal_task {
    use super::*;
    use core::sync::atomic::Ordering;
    use crate::comms::can::frames::CanFrame;
    #[cfg(feature = "c-limits")]
    use crate::comms::can::frames::build_limits_frame;
    #[cfg(not(feature = "c-limits"))]
    use crate::comms::can::{
        frames::{build_limits_frame_values, pack_10mv_to_dv},
        limits::{dvcc_config, dvcc_inputs, gate_limits},
    };
    #[cfg(not(feature = "c-limits"))]
    use crate::charge::dvcc::{DvccConfig, DvccState};
    use crate::comms::can::{pylon, victron};
    use crate::config::types::{BmsConfig, BmsRuntimeState};
    use crate::shared::Shared;
    #[cfg(not(feature = "c-limits"))]
    use crate::config::status_bits::mosfet;
    use embassy_stm32::can::{frame::Frame, Can, Id};
    use embassy_time::{Duration, Instant, Timer};

    /// Makes CAN2 receive every frame: filter bank 14, 32-bit mask 0,
    /// FIFO 0.
    ///
    /// The F105's filter banks exist only in CAN1's register block
    /// (0x40006400 + 0x200); CAN1_FMR.CAN2SB splits them, and the banks from
    /// CAN2SB on belong to CAN2. embassy gives CAN2 no filter banks of its
    /// own, so `modify_filters()` on CAN2 wrote to CAN2's block, where
    /// nothing is implemented (0 banks and a panic in its bounds check, or a
    /// filter for CAN1). The emulator models a filter block per CAN, so it
    /// never showed there. C sets no filter at all, so its CAN2 receives
    /// nothing.
    ///
    /// Only the CAN task touches the filter registers; CAN1 is clocked
    /// (main) and never started.
    fn can2_accept_all() {
        use embassy_stm32::pac::{can::regs, CAN1};
        const BANK: usize = 14;
        CAN1.fmr().modify(|w| {
            w.set_can2sb(BANK as u8);
            w.set_finit(true);
        });
        CAN1.fa1r().modify(|w| w.set_fact(BANK, false)); // inactive while it changes
        CAN1.fm1r().modify(|w| w.set_fbm(BANK, false)); // mask mode
        CAN1.fs1r().modify(|w| w.set_fsc(BANK, true)); // 32-bit
        CAN1.fb(BANK).fr1().write_value(regs::Fr1(0)); // id
        CAN1.fb(BANK).fr2().write_value(regs::Fr2(0)); // mask 0 = any id
        CAN1.ffa1r().modify(|w| w.set_ffa(BANK, false)); // FIFO 0
        CAN1.fa1r().modify(|w| w.set_fact(BANK, true)); // active
        CAN1.fmr().modify(|w| w.set_finit(false)); // leave init
    }

    /// The protocol running and its per-cycle state: Victron for
    /// cfg+0xD0 = 5, Pylon for every other value.
    struct Protocol {
        victron: bool,
        /// Slot length and slots per cycle.
        slot_ms: u64,
        slots: u8,
        /// Victron: the 0x35A alarm bytes, recomputed at each cycle start.
        alarms: [u8; 8],
        /// Pylon: the 0x35C request flags, recomputed at each cycle start.
        flags: pylon::PylonFlags,
    }

    impl Protocol {
        fn for_index(protocol_index: u16) -> Self {
            let victron = protocol_index == victron::VICTRON_PROTOCOL_INDEX;
            let (slot_ms, slots) = if victron {
                (victron::SLOT_MS, victron::SLOTS)
            } else {
                (pylon::SLOT_MS, pylon::SLOTS)
            };
            Self { victron, slot_ms, slots, alarms: victron::ALARMS_INIT, flags: pylon::PylonFlags::default() }
        }

        fn name(&self) -> &'static str {
            if self.victron { "Victron" } else { "Pylon" }
        }

        /// The frame for `slot`. `limits` builds 0x351; it is called only
        /// in that frame's slot, so DVCC updates once per cycle.
        fn frame(
            &mut self,
            slot: u8,
            runtime: &BmsRuntimeState,
            config: &BmsConfig,
            secondary: &[u8],
            full_charge_request: bool,
            enables: Option<(bool, bool)>,
            limits: impl FnOnce() -> CanFrame,
        ) -> Option<CanFrame> {
            if self.victron {
                if slot == 0 {
                    victron::update_alarms(&mut self.alarms, runtime);
                }
                if slot == victron::FRAMES && full_charge_request {
                    Some(victron::build_charge_request_frame())
                } else {
                    victron::build_slot_frame(slot, runtime, config, secondary, &self.alarms, limits)
                }
            } else {
                if slot == 0 {
                    self.flags.update(runtime);
                    if let Some((charge, discharge)) = enables {
                        self.flags.set_enables(charge, discharge);
                    }
                    if full_charge_request {
                        self.flags.request |= pylon::request::FULL_CHARGE;
                    }
                }
                Some(pylon::build_slot_frame(slot, runtime, config, &self.flags, limits))
            }
        }
    }

    /// What 0x351 carries: DVCC's limits (`charge::dvcc`, `limits.rs`), or
    /// C's with `--features c-limits`; and the cached config both use. Bank
    /// mode (`bank_task`) runs the same DVCC for the pack's own limits
    /// ([`Limits::own`]).
    pub(crate) struct Limits {
        #[cfg(not(feature = "c-limits"))]
        dvcc_cfg: DvccConfig,
        #[cfg(not(feature = "c-limits"))]
        dvcc: DvccState,
        /// DVCC's phase changes for the log (`charge::dvcc_log`).
        #[cfg(not(feature = "c-limits"))]
        watch: crate::charge::dvcc_log::Watch,
        /// The CCL and DCL the last 0x351 carried (0.1 A), for Pylon's
        /// 0x35C enables ([`Limits::enables`]).
        #[cfg(not(feature = "c-limits"))]
        sent: (u16, u16),
        /// What replaces C's charge curve (`charge::ccl`) and the rated
        /// capacity it scales with (cfg+0xB0).
        #[cfg(not(feature = "c-limits"))]
        ccl: crate::charge::ccl::Runner,
        #[cfg(not(feature = "c-limits"))]
        rated_ah100: u16,
        /// cfg+0x0E, the DVL source.
        dvl_pack_10mv: u16,
    }

    impl Limits {
        #[allow(unused_variables)]
        pub(crate) fn new(config: &BmsConfig, dvl_pack_10mv: u16) -> Self {
            #[cfg(not(feature = "c-limits"))]
            let dvcc_cfg = dvcc_config(config, &crate::storage::settings::get());
            #[cfg(not(feature = "c-limits"))]
            let dvcc = {
                let mut st = DvccState::new();
                st.init(&dvcc_cfg);
                st
            };
            Self {
                #[cfg(not(feature = "c-limits"))]
                dvcc_cfg,
                #[cfg(not(feature = "c-limits"))]
                dvcc,
                #[cfg(not(feature = "c-limits"))]
                watch: crate::charge::dvcc_log::Watch::new(),
                #[cfg(not(feature = "c-limits"))]
                sent: (0, 0),
                #[cfg(not(feature = "c-limits"))]
                ccl: crate::charge::ccl::Runner::new(),
                #[cfg(not(feature = "c-limits"))]
                rated_ah100: config.rated_capacity_ah100,
                dvl_pack_10mv,
            }
        }

        /// After a Modbus config or settings write (`config::GENERATION`).
        /// (C reads its config afresh for every frame.)
        pub(crate) fn reload(&mut self, config: &BmsConfig) {
            #[cfg(not(feature = "c-limits"))]
            {
                self.dvcc_cfg = dvcc_config(config, &crate::storage::settings::get());
                self.rated_ah100 = config.rated_capacity_ah100;
            }
            self.dvl_pack_10mv = config.pack_low_alarm_10mv;
        }

        /// Pylon's 0x35C charge / discharge enables: whether the last 0x351
        /// carried a CCL / DCL above 0 (`PylonFlags::set_enables`). With
        /// `c-limits` None: C's own, from rt+0x1E/0x20.
        pub(crate) fn enables(&self) -> Option<(bool, bool)> {
            #[cfg(not(feature = "c-limits"))]
            return Some((self.sent.0 > 0, self.sent.1 > 0));
            #[cfg(feature = "c-limits")]
            return None;
        }

        /// The last full charge is the requested number of days ago
        /// (`storage::settings`; DVCC only).
        pub(crate) fn full_charge_request(&self) -> bool {
            #[cfg(not(feature = "c-limits"))]
            return self.dvcc.full_charge_request(&self.dvcc_cfg);
            #[cfg(feature = "c-limits")]
            return false;
        }

        /// One DVCC step, once a cycle: the restored interval and the manual
        /// trigger, the update (after the start-up window: before the first
        /// cell and temperature readings it would see 0 mV and 0 K and then
        /// ramp up from 0 for 36 s; gate_limits sends 0 / 0 until then, as
        /// V1.5D), its log, a full charge's time to the EEPROM, the status
        /// for Modbus, and the hard stops. (CVL 0.1 V, CCL, DCL 0.1 A, the
        /// full-charge request.) Inlined in both callers, so the single
        /// pack's code and its CAN timing stay as they were.
        #[cfg(not(feature = "c-limits"))]
        #[inline(always)]
        fn step(&mut self, runtime: &BmsRuntimeState, feedback: &InverterFeedback) -> (u16, u16, u16, bool) {
            let dvcc = &mut self.dvcc;
            if let Some(secs) = crate::storage::full_charge::take_restore() {
                dvcc.restore_since_full(secs, &self.dvcc_cfg);
            }
            if let Some(on) = crate::storage::full_charge::take_request_cmd() {
                defmt::info!("Full-charge manual trigger: {}", if on { "started" } else { "stopped" });
                dvcc.set_manual_request(on, &self.dvcc_cfg);
            }
            let afe_stale = crate::measure::afe::STALE.load(Ordering::Acquire);
            if runtime.mosfet_flags & mosfet::STARTUP_COMPLETE != 0 {
                let before = dvcc.secs_since_full;
                let inputs = ccl_step(&mut self.ccl, runtime, &self.dvcc_cfg, self.rated_ah100, afe_stale)
                    .apply(dvcc_inputs(runtime, feedback));
                dvcc.update(&self.dvcc_cfg, &inputs);
                for e in self.watch.step(dvcc, &self.dvcc_cfg, &inputs).into_iter().flatten() {
                    log_dvcc(e);
                }
                crate::charge::dvcc_log::publish(dvcc);
                // A full charge ended: its time goes to the EEPROM.
                if dvcc.secs_since_full == 0 && before > 0 {
                    crate::storage::full_charge::SAVE_REQ.store(true, Ordering::Release);
                }
            }
            let request = dvcc.full_charge_request(&self.dvcc_cfg);
            {
                use crate::storage::full_charge::{REQUEST_ACTIVE, MANUAL_REQUEST, SINCE_FULL_SECS};
                SINCE_FULL_SECS.store(dvcc.secs_since_full, Ordering::Relaxed);
                REQUEST_ACTIVE.store(request, Ordering::Relaxed);
                MANUAL_REQUEST.store(dvcc.manual_request, Ordering::Relaxed);
            }
            let (ccl, dcl) = gate_limits(runtime, dvcc.ccl, dvcc.dcl, afe_stale);
            if runtime.mosfet_flags & mosfet::STARTUP_COMPLETE != 0 {
                ccl_publish(&self.ccl, &dvcc.ccl_parts, ccl);
            }
            (dvcc.cvl, ccl, dcl, request)
        }

        /// The 0x351 frame; with DVCC one update step.
        #[allow(unused_variables)]
        fn frame(&mut self, runtime: &BmsRuntimeState, feedback: &InverterFeedback) -> CanFrame {
            #[cfg(not(feature = "c-limits"))]
            {
                let (cvl, ccl, dcl, _) = self.step(runtime, feedback);
                self.sent = (ccl, dcl);
                build_limits_frame_values(cvl, ccl, dcl, pack_10mv_to_dv(self.dvl_pack_10mv))
            }
            #[cfg(feature = "c-limits")]
            build_limits_frame(runtime, self.dvl_pack_10mv)
        }

        /// Bank mode: the system block's DVCC fields over the derived
        /// config (`limits::apply_dvcc_block`); again after every
        /// `reload`, which derives it afresh. With `c-limits` nothing.
        #[allow(unused_variables)]
        pub(crate) fn apply_block(&mut self, fields: &[u16; crate::bank::sysconfig::FIELDS]) {
            #[cfg(not(feature = "c-limits"))]
            crate::comms::can::limits::apply_dvcc_block(&mut self.dvcc_cfg, fields);
        }

        /// The discharge voltage limit in 0x351 (0.1 V).
        pub(crate) fn dvl_dv(&self) -> u16 {
            crate::comms::can::frames::pack_10mv_to_dv(self.dvl_pack_10mv)
        }

        /// Bank mode: one step of what [`Limits::frame`] does (DVCC, its
        /// full-charge bookkeeping, the hard stops), once a second, and the
        /// pack's own limits it would put in 0x351. With `c-limits`, C's.
        #[allow(unused_variables)]
        pub(crate) fn own(&mut self, runtime: &BmsRuntimeState, feedback: &InverterFeedback) -> super::super::bank_link::OwnLimits {
            #[cfg(not(feature = "c-limits"))]
            {
                let (cvl, ccl, dcl, request) = self.step(runtime, feedback);
                super::super::bank_link::OwnLimits { cvl_10mv: cvl * 10, ccl_da: ccl, dcl_da: dcl, full_charge_request: request }
            }
            #[cfg(feature = "c-limits")]
            {
                use crate::comms::can::frames::amps_to_da;
                super::super::bank_link::OwnLimits {
                    cvl_10mv: runtime.charge_voltage_limit_10mv,
                    ccl_da: amps_to_da(runtime.charge_current_limit),
                    dcl_da: amps_to_da(runtime.discharge_current_limit as u16),
                    full_charge_request: false,
                }
            }
        }
    }

    /// `charge::ccl`'s step (not inlined: `Limits::step` is, twice), and
    /// its changes in the log.
    #[cfg(not(feature = "c-limits"))]
    #[inline(never)]
    fn ccl_step<'a>(
        ccl: &'a mut crate::charge::ccl::Runner,
        runtime: &BmsRuntimeState,
        d: &DvccConfig,
        rated_ah100: u16,
        afe_stale: bool,
    ) -> &'a crate::charge::ccl::Runner {
        use crate::charge::ccl::state;
        use crate::outputs::balance_learn::T_BANDS as T_BANDS_PUB;
        let l = crate::outputs::balance_learn::REPORT.get();
        let mode = ccl.out.mode;
        let pol = crate::soc::system::POLARIZATION.load(Ordering::Relaxed);
        // The baselines only once their record was read (a save must not
        // overwrite one not read).
        let loaded = crate::charge::ccl::LOADED.load(Ordering::Acquire);
        let changed = crate::charge::ccl::BASELINE.with(|b| ccl.step(runtime, &l, d, rated_ah100, afe_stale, pol, loaded.then_some(b)));
        if changed {
            crate::charge::ccl::SAVE_REQ.store(true, Ordering::Release);
        }
        for (i, st, why) in ccl.model.changes() {
            let name = match st {
                state::ACTIVE => "active",
                state::REJECTED => "rejected",
                _ => "learning",
            };
            if i < T_BANDS_PUB {
                defmt::info!("Resistance learning: band {}-{} °C {=str} (reasons {=u8:#x})", 5 * i, 5 * i + 5, name, why);
            } else {
                defmt::info!("Resistance learning: cell {} {=str} (reasons {=u8:#x})", i - T_BANDS_PUB + 1, name, why);
            }
        }
        if ccl.out.mode != mode {
            defmt::info!("Charge limit: {=str} (band {}, R {}-{} µΩ)",
                match ccl.out.mode {
                    crate::charge::ccl::mode::RAW => "the backstop on the raw voltage",
                    crate::charge::ccl::mode::COMPENSATED => "the curve less I x R",
                    crate::charge::ccl::mode::SOP => "state of power",
                    _ => "the curve less I x R and state of power",
                },
                ccl.out.band, ccl.out.r_lo, ccl.out.r_hi);
        }
        ccl
    }

    /// `charge::ccl`'s report for Modbus 0xA060, after the hard stops.
    #[cfg(not(feature = "c-limits"))]
    #[inline(never)]
    fn ccl_publish(ccl: &crate::charge::ccl::Runner, parts: &[u16; crate::charge::dvcc::CCL_PARTS], sent: u16) {
        use crate::charge::ccl;
        let l = crate::outputs::balance_learn::REPORT.get();
        ccl::REPORT.set(ccl::report(ccl, parts, sent, &l, &ccl::BASELINE.get()));
    }

    /// One DVCC phase change in the firmware log (`charge::dvcc_log`).
    #[cfg(not(feature = "c-limits"))]
    fn log_dvcc(e: crate::charge::dvcc_log::Event) {
        use crate::charge::dvcc_log::Event;
        match e {
            Event::Absorption { cell_max_mv, soc_permille } => {
                defmt::info!("DVCC: absorption (highest cell {} mV, SOC {}‰)", cell_max_mv, soc_permille)
            }
            Event::Regulating { cvl_dv, cell_max_mv } => {
                defmt::info!("DVCC: top-cell regulation, CVL {} dV (highest cell {} mV)", cvl_dv, cell_max_mv)
            }
            Event::Float { reason, absorbed_secs, spread_mv, lowest_cvl_dv, full } => defmt::info!(
                "DVCC: float, {} after {} min absorption (spread {} mV, lowest CVL {} dV){}",
                reason.name(), absorbed_secs / 60, spread_mv, lowest_cvl_dv,
                if full { ", full charge" } else { "" }
            ),
            Event::Rebulk { soc_permille } => defmt::info!("DVCC: re-bulk at SOC {}‰", soc_permille),
            Event::Due => defmt::info!("DVCC: full charge due (long absorption)"),
            Event::Request { on, manual } => defmt::info!(
                "Full-charge request {}{}", if on { "sent" } else { "ended" }, if manual { " (manual trigger)" } else { "" }
            ),
        }
    }

    /// CAN2 ready to send: a parallel slave waits (it has no inverter
    /// protocol), then the filter, the bit rate, and enable.
    ///
    /// CAN starts at boot, as V1.5D (the firmware the development pack ran before:
    /// CAN init 0x0800AA9C at system init, first Victron frame 0.42 s after
    /// the start in the emulator, current limits 0 until the MOSFETs are
    /// on). V1.43l's protocol scheduler (0x0801172C) started it only 5 s
    /// after boot; with the 1 s boot window that was about 6.5 s of silence
    /// after every reset, past the GX's 5 s battery timeout. (2026-12-06,
    /// current engine: V1.5D's first frame too came 5.1 s after the reset,
    /// Pylon and Victron alike, 4.7 s after its first cell read; the 0.42 s
    /// was measured on an older engine.) The first frame waits for the
    /// first measurements (`bms_task::FIRST_PASS_DONE`). A parallel
    /// slave (pack address rt+0x70 >= 2) has no inverter protocol
    /// (0x080117A2).
    async fn start(can: &mut Can<'static>, runtime: &Shared<BmsRuntimeState>) {
        while runtime.with(|rt| rt.pack_address) >= 2 {
            crate::platform::watchdog::alive(crate::platform::watchdog::Task::Can);
            Timer::after(Duration::from_millis(100)).await;
        }
        can2_accept_all();
        super::set_bit_timing(can);
        // Leaving init mode waits for 11 recessive bits (an idle bus). Keep
        // feeding the watchdog meanwhile: a stuck bus (dominant, a bad
        // transceiver) must mean "no CAN", not watchdog resets into safe
        // mode, which would disconnect the pack over a CAN fault (C's
        // CAN_Init gives up after its INAK timeout and carries on).
        use embassy_futures::select::{select, Either};
        let ticker = async {
            let mut n = 0u32;
            loop {
                crate::platform::watchdog::alive(crate::platform::watchdog::Task::Can);
                Timer::after(Duration::from_millis(100)).await;
                n += 1;
                if n == 50 {
                    defmt::error!("CAN2: bus not idle after 5 s (stuck bus?), still waiting");
                }
            }
        };
        if let Either::Second(()) = select(can.enable(), ticker).await {
            unreachable!()
        }
    }

    /// Everything the inverter sent since the last slot: its keepalives
    /// into `feedback`.
    fn read_inverter(can: &mut Can<'static>, feedback: &mut InverterFeedback) {
        while let Ok(envelope) = can.try_read() {
            if let Id::Standard(id) = envelope.frame.id() {
                let mut data = [0u8; 8];
                let len = envelope.frame.data().len().min(8);
                data[..len].copy_from_slice(&envelope.frame.data()[..len]);
                process_rx_frame(id.as_raw(), &data, feedback);
            }
        }
    }

    /// Sends without waiting for a mailbox: with no inverter acknowledging,
    /// the three TX mailboxes stay full (frames retry in hardware, bus-off
    /// recovers via ABOM, which embassy sets) and an awaited write would
    /// stop the task. The frame is skipped instead; the next cycle sends
    /// fresh data. (C's can_send_message also just loads a mailbox.)
    struct Tx {
        skipped: u32,
    }

    impl Tx {
        fn send(&mut self, can: &mut Can<'static>, f: CanFrame) {
            let Ok(frame) = Frame::new_standard(f.id, &f.data[..f.dlc as usize]) else {
                return;
            };
            if can.try_write(&frame).is_err() {
                self.skipped = self.skipped.wrapping_add(1);
                if self.skipped == 1 || self.skipped % 1000 == 0 {
                    defmt::warn!("CAN: TX mailboxes full (no ACK?), {} frames skipped", self.skipped);
                }
            } else if self.skipped != 0 {
                defmt::info!("CAN: TX resumed after {} skipped frames", self.skipped);
                self.skipped = 0;
            }
        }
    }

    /// The CAN task: start CAN2, then one frame per slot of the running
    /// protocol, reading the inverter's keepalives in between.
    #[embassy_executor::task]
    pub async fn can_task(
        mut can: Can<'static>,
        runtime: &'static Shared<BmsRuntimeState>,
        feedback: &'static mut InverterFeedback,
        config: &'static Shared<BmsConfig>,
        secondary: &'static Shared<[u8; crate::config::secondary::SECONDARY_BYTES]>,
        dvl_pack_10mv: u16,
    ) {
        let mut limits = Limits::new(&config.get(), dvl_pack_10mv);
        let mut generation = crate::config::GENERATION.load(Ordering::Acquire);
        start(&mut can, runtime).await;
        // Nothing before the first measurements (`bms_task::FIRST_PASS_DONE`,
        // about 0.5 s after the start): C V1.43l and V1.5D send their first
        // frame ~4.7 s after their first cell read (emulator, 2026-12-06),
        // never one without readings.
        while !crate::bms_task::FIRST_PASS_DONE.load(Ordering::Acquire) {
            crate::platform::watchdog::alive(crate::platform::watchdog::Task::Can);
            Timer::after(Duration::from_millis(10)).await;
        }

        let mut protocol = Protocol::for_index(config.with(|c| c.protocol_index));
        defmt::info!("CAN2 {} protocol at {} bit/s", protocol.name(), BITRATE);
        let mut tx = Tx { skipped: 0 };
        let mut slot: u8 = 0;
        let mut deadline = Instant::now();

        loop {
            // The next slot's deadline: one slot length after this one's, so
            // the cycle does not drift with the work below (it used to wait
            // a slot length after that work: Victron's cycle 1.005 s,
            // Pylon's 0.984 s).
            let slot_len = Duration::from_millis(protocol.slot_ms).as_ticks();
            deadline = Instant::from_ticks(next_deadline(deadline.as_ticks(), slot_len, Instant::now().as_ticks()));
            Timer::at(deadline).await;
            crate::platform::watchdog::alive(crate::platform::watchdog::Task::Can);
            // This slot works on copies (`shared`), dropped before the next
            // await.
            let (rt, cfg, sec) = (runtime.get(), config.get(), secondary.get());
            let (runtime, config, secondary) = (&rt, &cfg, &sec[..]);

            // After a Modbus config write (`config::GENERATION`), re-read
            // what is cached here, at a cycle start; a new protocol starts
            // its cycle with the next slot.
            let g = crate::config::GENERATION.load(Ordering::Acquire);
            if slot == 0 && g != generation {
                generation = g;
                limits.reload(config);
                let next = Protocol::for_index(config.protocol_index);
                if next.victron != protocol.victron {
                    protocol = next;
                    defmt::info!("CAN2 protocol switched to {}", protocol.name());
                    continue;
                }
            }

            read_inverter(&mut can, feedback);
            if feedback.tick(protocol.slot_ms as u32) {
                defmt::warn!("CAN: inverter keepalive lost (count={})", feedback.comm_loss_count);
            }
            // The standby time waits while an inverter is connected
            // (`power::shutdown`).
            if crate::power::shutdown::set_inverter(feedback.gx_alive, feedback.has_received_keepalive) == Some(true) {
                defmt::info!("CAN: inverter connected (keepalive), the standby time waits");
            }

            let full_charge_request = limits.full_charge_request();
            let enables = limits.enables();
            let frame = protocol.frame(slot, runtime, config, secondary, full_charge_request, enables, || {
                limits.frame(runtime, feedback)
            });
            if let Some(f) = frame {
                tx.send(&mut can, f);
            }
            slot = (slot + 1) % protocol.slots;
        }
    }
}

#[cfg(feature = "hal")]
pub use hal_task::can_task;
#[cfg(feature = "hal")]
pub(crate) use hal_task::Limits;

#[cfg(test)]
mod tests {

    /// The keepalive: 0x305 and 0x307, not a BMS's 0x35E or 0x35C.
    #[test]
    fn keepalive_ids() {
        let mut fb = InverterFeedback::new();
        for (id, alive) in [(0x305, true), (0x307, true), (0x35E, false), (0x35C, false), (0x351, false)] {
            assert_eq!(process_rx_frame(id, &[0; 8], &mut fb), alive, "{id:#x}");
        }
    }
    use super::{next_deadline, process_rx_frame, InverterFeedback};

    #[test]
    fn slots_do_not_drift_with_their_work() {
        // Pylon: 14 slots of 71 ms, each woken 0.3 ms late and working
        // 0.3 ms: the cycle is still 14 x 71 ms.
        let (slot, mut d) = (71_000u64, 0u64);
        for _ in 0..14 {
            let woke = d + 300;
            d = next_deadline(d, slot, woke + 300);
        }
        assert_eq!(d, 14 * 71_000);
    }

    #[test]
    fn an_overdue_slot_goes_at_once_and_the_schedule_counts_from_it() {
        // 50 ms slots, the task held up 120 ms: the overdue slot at once,
        // the next 50 ms after it; not the missed slots back to back.
        let d = next_deadline(1_000_000, 50_000, 1_120_000);
        assert_eq!(d, 1_120_000);
        assert_eq!(next_deadline(d, 50_000, d + 200), 1_170_000);
        // Exactly due, or not yet: the fixed deadline.
        assert_eq!(next_deadline(1_000_000, 50_000, 1_050_000), 1_050_000);
        assert_eq!(next_deadline(1_000_000, 50_000, 1_049_000), 1_050_000);
    }
}
