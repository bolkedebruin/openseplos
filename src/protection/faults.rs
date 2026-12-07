//! Which MOSFETs the protection forces off, and the pack state.
//!
//! Every 100 ms (`bms_task`), after the alarm code has set the status bits
//! (`crate::alarms`, `crate::config::status_bits`):
//!
//! 1. [`emergency_shutdown_check`]: a power-off request (power button or
//!    Modbus) or the external switch (`power::key`) switches the pack off.
//! 2. [`evaluate_fault_flags`]: forces the charge and/or discharge MOSFET
//!    off while a fault of that side is active (runtime+0x67 bits 4 and 5).
//! 3. Later in the same tick: [`update_charge_state`] (idle, charging,
//!    discharging) and [`update_current_direction`] (runtime+0x6F).
//!
//! Which MOSFETs are on, and the pins, are `crate::outputs::mosfet_drive`.
//!
//! C (V1.43l): the fault evaluation 0x08014720 (with emergency_shutdown_check
//! 0x0800EB9C), the state machine 0x0800AB64 and the current direction
//! 0x0800A9FC, all in the 100 ms protection batch 0x08014BB4.

use crate::config::status_bits::{
    ambient, current, direction, failure, mosfet, request, shutdown, soc_balance, state, temperature, voltage,
};

// ---------------------------------------------------------------------------
// runtime+0x67
// ---------------------------------------------------------------------------

/// The part of runtime+0x67 the fault evaluation owns.
///
/// runtime+0x67 (BMS-Studio coils 0x1278..):
/// - bits 0-3: discharge, charge, current-limit and heater MOSFET on
///   (`mosfet_drive`);
/// - bit 4 / 5: charge / discharge forced off (here);
/// - bit 6: start-up window over (`crate::power::key`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MosfetState {
    pub charge_fault: bool,
    pub discharge_fault: bool,
    /// Until the start-up window is over, both sides stay forced off.
    pub startup_complete: bool,
    /// Bits 0-3 and 7, passed through unchanged.
    pub other_bits: u8,
}

const OTHER_BITS: u8 = !(mosfet::CHARGE_FORCED_OFF | mosfet::DISCHARGE_FORCED_OFF | mosfet::STARTUP_COMPLETE);

impl MosfetState {
    pub const fn new() -> Self {
        Self { charge_fault: false, discharge_fault: false, startup_complete: false, other_bits: 0 }
    }

    /// Decodes runtime+0x67.
    pub fn from_register(reg: u8) -> Self {
        Self {
            charge_fault: reg & mosfet::CHARGE_FORCED_OFF != 0,
            discharge_fault: reg & mosfet::DISCHARGE_FORCED_OFF != 0,
            startup_complete: reg & mosfet::STARTUP_COMPLETE != 0,
            other_bits: reg & OTHER_BITS,
        }
    }

    /// Encodes runtime+0x67.
    pub fn to_register(&self) -> u8 {
        let mut reg = self.other_bits & OTHER_BITS;
        if self.charge_fault {
            reg |= mosfet::CHARGE_FORCED_OFF;
        }
        if self.discharge_fault {
            reg |= mosfet::DISCHARGE_FORCED_OFF;
        }
        if self.startup_complete {
            reg |= mosfet::STARTUP_COMPLETE;
        }
        reg
    }
}

// ---------------------------------------------------------------------------
// Inputs
// ---------------------------------------------------------------------------

/// The runtime bytes the protection reads, and the ones it changes
/// (`bms_task` writes those back).
pub struct ProtectionInputs {
    /// runtime+0x60, [`state`]. Changed by the emergency shutdown.
    pub pack_state: u8,
    /// runtime+0x61, [`voltage`].
    pub voltage_flags: u8,
    /// runtime+0x62, [`temperature`].
    pub temperature_flags: u8,
    /// runtime+0x63, [`ambient`].
    pub ambient_flags: u8,
    /// runtime+0x64..0x65, [`current`].
    pub current_flags: u16,
    /// runtime+0x66, [`soc_balance`].
    pub soc_balance_flags: u8,
    /// runtime+0x67, [`mosfet`]. Changed by the fault evaluation.
    pub mosfet_flags: u8,
    /// runtime+0x69, [`failure`].
    pub failure_flags: u8,
    /// runtime+0x6A, [`request`]. The power-off request is consumed.
    pub request_flags: u8,
    /// Power-button long-press request (C 0x20000554, `crate::power::key`).
    /// Consumed.
    pub power_key_request: u8,
    /// runtime+0xDE, [`shutdown`]. Changed by the emergency shutdown.
    pub shutdown_flags: u8,
    /// The under-voltage override window is open (rt+0x87 < cfg+0xB8,
    /// `alarms::voltage`, C 0x0800E944): a cell or pack under-voltage
    /// protection does not force the discharge MOSFET off.
    pub uv_override_open: bool,
}

/// One protection tick: the emergency shutdown, then the fault evaluation.
/// Updates `inputs` in place.
pub fn tick(inputs: &mut ProtectionInputs) {
    emergency_shutdown_check(
        &mut inputs.pack_state,
        &mut inputs.shutdown_flags,
        inputs.voltage_flags,
        &mut inputs.request_flags,
        &mut inputs.power_key_request,
    );
    let mut m = MosfetState::from_register(inputs.mosfet_flags);
    evaluate_fault_flags(inputs, &mut m);
    inputs.mosfet_flags = m.to_register();
}

// ---------------------------------------------------------------------------
// Emergency shutdown (C 0x0800EB9C)
// ---------------------------------------------------------------------------

/// Switches the pack off (state [`state::SHUTDOWN`], shutdown and deep-sleep
/// bits in runtime+0xDE); the fault evaluation then forces both MOSFETs off.
/// Returns true if it did.
///
/// - **Power-off request** (power button long press, or Modbus 0x1517)
///   while discharging or idle. During a cell or pack under-voltage
///   protection the request waits; otherwise it is consumed, also when not acted on
///   (C 0x0800EBE2..0x0800EBEC).
/// - **External switch** off (rt+0xDE bit2, `power::key`) while not
///   charging. Charging clears the request.
///
/// (The external alarm input is the aerosol input, `crate::protection::aerosol`; it
/// acts through a failure bit, not here.)
pub fn emergency_shutdown_check(
    pack_state: &mut u8,
    shutdown_flags: &mut u8,
    voltage_flags: u8,
    request_flags: &mut u8,
    power_key_request: &mut u8,
) -> bool {
    let mut off = false;
    let mut switch_off = |st: &mut u8, sf: &mut u8| {
        *st = state::SHUTDOWN;
        *sf |= shutdown::SHUTDOWN | shutdown::DEEP_SLEEP;
        off = true;
    };

    if voltage_flags & (voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE) == 0 {
        let requested = *power_key_request == 1 || *request_flags & request::POWER_OFF != 0;
        if *pack_state & (state::DISCHARGING | state::IDLE) != 0 && requested {
            switch_off(pack_state, shutdown_flags);
        }
        *request_flags &= !request::POWER_OFF;
        *power_key_request = 0;
    }

    let charging = *pack_state & state::CHARGING != 0;
    if !charging && *shutdown_flags & shutdown::EXTERNAL_SWITCH_OFF != 0 {
        switch_off(pack_state, shutdown_flags);
    } else if charging {
        *shutdown_flags &= !shutdown::EXTERNAL_SWITCH_OFF;
    }
    off
}

// ---------------------------------------------------------------------------
// Fault evaluation (C 0x08014720)
// ---------------------------------------------------------------------------

/// Ambient and MOSFET protections stop both sides.
const AMBIENT_PROTECTIONS: u8 =
    ambient::AMBIENT_OVER_TEMPERATURE | ambient::AMBIENT_UNDER_TEMPERATURE | ambient::MOSFET_OVER_TEMPERATURE;

/// Sets or clears the forced-off bits (runtime+0x67 bits 4 and 5).
///
/// Each side, in this order:
/// 1. Pack off ([`state::SHUTDOWN`]) or start-up not complete: forced off.
/// 2. That side can flow (discharge: idle or discharging; charge: idle or
///    charging): forced off while one of its faults is active, else
///    released.
/// 3. The other direction flows: released; but (not in C) the charge side
///    stays forced off for a cell or pack over-voltage protection while
///    discharging (IMPROVEMENTS.md 48).
///
/// | Fault | Discharge side | Charge side |
/// |---|---|---|
/// | voltage | cell or pack under-voltage, unless the UV override window is open | cell or pack over-voltage |
/// | cell temperature | discharge over- or under-temperature | charge over- or under-temperature |
/// | ambient, MOSFET | ambient over- or under-temperature, MOSFET over-temperature | the same |
/// | current | discharge over-current, short circuit, reverse current, their locks | charge over-current and its lock |
/// | SOC | SOC low protection | — |
/// | failures | all except the charge-MOSFET failure | all except the discharge-MOSFET failure |
pub fn evaluate_fault_flags(inputs: &ProtectionInputs, mosfet: &mut MosfetState) {
    let st = inputs.pack_state;
    let off_or_starting = st == state::SHUTDOWN || !mosfet.startup_complete;

    // C 0x0801474E.
    mosfet.discharge_fault = if off_or_starting {
        true
    } else if st == state::IDLE || st == state::DISCHARGING {
        (inputs.voltage_flags & (voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE) != 0
            && !inputs.uv_override_open)
            || inputs.temperature_flags
                & (temperature::DISCHARGE_OVER_TEMPERATURE | temperature::DISCHARGE_UNDER_TEMPERATURE)
                != 0
            || inputs.ambient_flags & AMBIENT_PROTECTIONS != 0
            || inputs.current_flags & current::DISCHARGE_PROTECTIONS != 0
            || inputs.soc_balance_flags & soc_balance::SOC_LOW_PROTECTION != 0
            || inputs.failure_flags & !failure::CHARGE_MOSFET != 0
    } else {
        false // C 0x08014768
    };

    // C 0x080147C2.
    mosfet.charge_fault = if off_or_starting {
        true
    } else if st == state::IDLE || st == state::CHARGING {
        inputs.voltage_flags & (voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE) != 0
            || inputs.temperature_flags
                & (temperature::CHARGE_OVER_TEMPERATURE | temperature::CHARGE_UNDER_TEMPERATURE)
                != 0
            || inputs.ambient_flags & AMBIENT_PROTECTIONS != 0
            || inputs.current_flags & current::CHARGE_PROTECTIONS != 0
            || inputs.failure_flags & !failure::DISCHARGE_MOSFET != 0
    } else {
        // C 0x080147D8 releases the charge side here. Not in C
        // (IMPROVEMENTS.md 48): an over-voltage protection still forces it
        // off; it stands in this state only while the voltage stays above
        // the protection threshold (`alarms::current::CurrentState::soc`),
        // which a real discharge ends within the cell filter's 2 s.
        inputs.voltage_flags & (voltage::CELL_OVER_VOLTAGE | voltage::PACK_OVER_VOLTAGE) != 0
    };
}

// ---------------------------------------------------------------------------
// Pack state (C 0x0800AB64) and current direction (C 0x0800A9FC)
// ---------------------------------------------------------------------------

/// The failures that force both MOSFETs off in idle (`evaluate_fault_flags`):
/// all but the charge- and discharge-MOSFET ones.
pub const BOTH_SIDES_FAILURES: u8 = !(failure::CHARGE_MOSFET | failure::DISCHARGE_MOSFET);

/// Debounce counters of [`update_charge_state`], C RAM 0x20000005 (charge)
/// and 0x20000006 (discharge).
#[derive(Default, Clone, Copy)]
pub struct ChargeStateCounters {
    pub charge: u8,
    pub discharge: u8,
}

/// Moves `state` between idle, charging and discharging by the filtered
/// pack current (10 mA):
///
/// - charging after 10 ticks above +0.50 A; back to idle below +0.40 A;
/// - discharging after 10 ticks below -0.50 A (not when switched off); back
///   to idle above -0.40 A;
/// - any failure (runtime+0x69) freezes the state; but (not in C) a
///   failure that forces both sides off ([`BOTH_SIDES_FAILURES`]) still lets
///   charging or discharging fall back to idle at the same thresholds.
///
/// C boots in [`state::IDLE`] (system_init, 0x08009CF4).
///
/// Deliberate difference: C (0x0800AB64) returns at once during a failure.
/// A failure that starts while discharging then holds the state there: the
/// fault evaluation weighs only the discharge side, and the charge MOSFET
/// stays on (`mosfet_drive::control`, so the discharge current does not run
/// through its body diode) for as long as the failure lasts, up to the
/// shutdown 60 s later (`power::shutdown`, C 0x0800D798); a charger could
/// charge through it, with the temperatures (NTC failure) or the cell
/// voltages (AFE failure) unknown. Likewise the discharge MOSFET while
/// charging. Here the state leaves charging or discharging once the current
/// says so (below +0.40 A / above -0.40 A, the usual release), and idle then
/// forces both MOSFETs off. Safe for the body diodes: the failure already
/// opened the MOSFET of the flowing direction (the fault evaluation weighs
/// that side in its own state), and the other one opens only after that
/// current has stopped; with both open nothing flows. The charge- and
/// discharge-MOSFET failures keep C's freeze: each leaves one side
/// allowed, and idle would open the MOSFET the remaining current needs.
pub fn update_charge_state(
    st: &mut u8,
    filtered_current_10ma: i16,
    failure_flags: u8,
    ctr: &mut ChargeStateCounters,
) {
    if failure_flags != 0 {
        if failure_flags & BOTH_SIDES_FAILURES != 0 {
            let i = filtered_current_10ma;
            if (*st == state::CHARGING && i < 40) || (*st == state::DISCHARGING && i > -40) {
                *st = state::IDLE;
            }
        }
        return;
    }
    use crate::measure::current::{debounce, Debounced};
    let i = filtered_current_10ma;

    match debounce(&mut ctr.charge, 9, i > 50, i < 40) {
        Debounced::Set => *st = state::CHARGING,
        Debounced::Clear if *st & state::CHARGING != 0 => *st = state::IDLE,
        _ => {}
    }
    match debounce(&mut ctr.discharge, 9, i < -50, i > -40) {
        Debounced::Set if *st & state::SHUTDOWN == 0 => *st = state::DISCHARGING,
        Debounced::Clear if *st & state::DISCHARGING != 0 => *st = state::IDLE,
        _ => {}
    }
}

/// runtime+0x6F ([`direction`]): charge current seen (above +1 A for 10
/// ticks, cleared below +0.8 A), discharge current seen (below -1 A for 10
/// ticks, cleared above -0.4 A). Both clear while any failure (runtime+0x69)
/// is active. `ctr`: C 0x20000004 +3 (charge) / +4 (discharge).
pub fn update_current_direction(flags: &mut u8, failures: u8, current_10ma: i16, ctr: &mut [u8; 2]) {
    if failures != 0 {
        *ctr = [0, 0];
        *flags &= !(direction::CHARGE | direction::DISCHARGE);
        return;
    }
    use crate::measure::current::{debounce, Debounced};
    let [c, d] = ctr;
    for (ctr, bit, on, off) in [
        (c, direction::CHARGE, current_10ma > 100, current_10ma < 80),
        (d, direction::DISCHARGE, current_10ma < -100, current_10ma > -40),
    ] {
        match debounce(ctr, 9, on, off) {
            Debounced::Set => *flags |= bit,
            Debounced::Clear => *flags &= !bit,
            Debounced::Hold => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FORCED: u8 = mosfet::CHARGE_FORCED_OFF | mosfet::DISCHARGE_FORCED_OFF;

    fn inputs(mosfet_flags: u8, st: u8) -> ProtectionInputs {
        ProtectionInputs {
            pack_state: st,
            voltage_flags: 0,
            temperature_flags: 0,
            ambient_flags: 0,
            current_flags: 0,
            soc_balance_flags: 0,
            mosfet_flags: mosfet_flags,
            failure_flags: 0,
            request_flags: 0,
            power_key_request: 0,
            shutdown_flags: 0,
            uv_override_open: false,
        }
    }

    fn eval(i: &ProtectionInputs) -> MosfetState {
        let mut m = MosfetState::from_register(i.mosfet_flags);
        evaluate_fault_flags(i, &mut m);
        m
    }

    // --- update_charge_state ---

    fn run(st: &mut u8, ctr: &mut ChargeStateCounters, i: i16, n: usize) {
        for _ in 0..n {
            update_charge_state(st, i, 0, ctr);
        }
    }

    #[test]
    fn charge_state_needs_ten_ticks_to_enter_charging() {
        let (mut st, mut c) = (state::IDLE, ChargeStateCounters::default());
        run(&mut st, &mut c, 51, 9);
        assert_eq!(st, state::IDLE);
        run(&mut st, &mut c, 51, 1);
        assert_eq!(st, state::CHARGING);
        run(&mut st, &mut c, 39, 1);
        assert_eq!(st, state::IDLE);
    }

    #[test]
    fn charge_state_hysteresis_band_holds() {
        let (mut st, mut c) = (state::CHARGING, ChargeStateCounters::default());
        run(&mut st, &mut c, 45, 20); // between 0.40 A and 0.50 A
        assert_eq!(st, state::CHARGING);
        let (mut st, mut c) = (state::DISCHARGING, ChargeStateCounters::default());
        run(&mut st, &mut c, -45, 20);
        assert_eq!(st, state::DISCHARGING);
    }

    #[test]
    fn charge_state_discharge_and_return_to_idle() {
        let (mut st, mut c) = (state::IDLE, ChargeStateCounters::default());
        run(&mut st, &mut c, -51, 10);
        assert_eq!(st, state::DISCHARGING);
        run(&mut st, &mut c, -39, 1);
        assert_eq!(st, state::IDLE);
    }

    #[test]
    fn charge_state_shutdown_blocks_discharging_and_failure_freezes() {
        let (mut st, mut c) = (state::SHUTDOWN, ChargeStateCounters::default());
        run(&mut st, &mut c, -100, 20);
        assert_eq!(st, state::SHUTDOWN);
        let (mut st, mut c) = (state::IDLE, ChargeStateCounters::default());
        for _ in 0..20 {
            update_charge_state(&mut st, 100, failure::NTC, &mut c);
        }
        assert_eq!(st, state::IDLE);
        assert_eq!(c.charge, 0);
    }

    /// Not in C: a failure that forces both sides off lets charging or
    /// discharging fall back to idle once the current stopped (C freezes
    /// the state); the MOSFET failures keep C's freeze; nothing enters a
    /// state during a failure.
    #[test]
    fn failure_lets_the_state_fall_back_to_idle() {
        for (from, flowing, stopped) in [(state::DISCHARGING, -100, -39), (state::CHARGING, 100, 39)] {
            for f in [failure::NTC, failure::AFE, failure::AEROSOL, failure::CELL_DIFFERENCE] {
                let (mut st, mut c) = (from, ChargeStateCounters::default());
                update_charge_state(&mut st, flowing, f, &mut c);
                assert_eq!(st, from, "still flowing");
                update_charge_state(&mut st, stopped, f, &mut c);
                assert_eq!(st, state::IDLE, "failure {f:#04x}");
                update_charge_state(&mut st, flowing, f, &mut c);
                assert_eq!(st, state::IDLE, "no new state during a failure");
            }
            for f in [failure::CHARGE_MOSFET, failure::DISCHARGE_MOSFET] {
                let (mut st, mut c) = (from, ChargeStateCounters::default());
                update_charge_state(&mut st, 0, f, &mut c);
                assert_eq!(st, from, "C's freeze for {f:#04x}");
            }
        }
        // In idle both sides are then forced off.
        let mut i = inputs(mosfet::STARTUP_COMPLETE, state::IDLE);
        i.failure_flags = failure::NTC;
        let m = eval(&i);
        assert!(m.charge_fault && m.discharge_fault);
    }

    #[test]
    fn current_direction_like_c() {
        let (mut f, mut c) = (0u8, [0u8; 2]);
        for _ in 0..9 {
            update_current_direction(&mut f, 0, 150, &mut c);
        }
        assert_eq!(f, 0);
        update_current_direction(&mut f, 0, 150, &mut c);
        assert_eq!(f, direction::CHARGE);
        update_current_direction(&mut f, 0, 90, &mut c); // hysteresis band
        assert_eq!(f, direction::CHARGE);
        update_current_direction(&mut f, 0, 70, &mut c);
        assert_eq!(f, 0);
        for _ in 0..10 {
            update_current_direction(&mut f, 0, -150, &mut c);
        }
        assert_eq!(f, direction::DISCHARGE);
        update_current_direction(&mut f, 0, -50, &mut c);
        assert_eq!(f, direction::DISCHARGE);
        update_current_direction(&mut f, failure::AEROSOL, -150, &mut c);
        assert_eq!(f, 0);
    }

    // --- evaluate_fault_flags ---

    #[test]
    fn no_faults_nothing_forced_off() {
        for st in [state::CHARGING, state::DISCHARGING, state::IDLE] {
            let m = eval(&inputs(mosfet::STARTUP_COMPLETE, st));
            assert!(!m.charge_fault && !m.discharge_fault, "state {st:#x}");
        }
    }

    #[test]
    fn shutdown_forces_both_off() {
        let m = eval(&inputs(mosfet::STARTUP_COMPLETE, state::SHUTDOWN));
        assert!(m.charge_fault && m.discharge_fault);
    }

    /// C 0x08014752 / 0x080147CA: until the start-up window is over, both
    /// sides stay forced off.
    #[test]
    fn before_startup_both_off() {
        let m = eval(&inputs(0, state::IDLE));
        assert!(m.charge_fault && m.discharge_fault);
        let mut i = inputs(0, state::DISCHARGING);
        i.failure_flags = failure::AEROSOL;
        tick(&mut i);
        assert_eq!(i.mosfet_flags & FORCED, FORCED);
    }

    #[test]
    fn each_side_stops_on_its_own_faults() {
        let mut i = inputs(mosfet::STARTUP_COMPLETE, state::CHARGING);
        i.voltage_flags = voltage::CELL_OVER_VOLTAGE;
        assert!(eval(&i).charge_fault);
        let mut i = inputs(mosfet::STARTUP_COMPLETE, state::DISCHARGING);
        i.voltage_flags = voltage::PACK_UNDER_VOLTAGE;
        assert!(eval(&i).discharge_fault);
        let mut i = inputs(mosfet::STARTUP_COMPLETE, state::IDLE);
        i.current_flags = current::SHORT_CIRCUIT_LOCK;
        let m = eval(&i);
        assert!(m.discharge_fault && !m.charge_fault);
        // A charge-MOSFET failure stops charging only.
        i.current_flags = 0;
        i.failure_flags = failure::CHARGE_MOSFET;
        let m = eval(&i);
        assert!(m.charge_fault && !m.discharge_fault);
    }

    /// C 0x08014768 / 0x080147D8: while charging, the discharge side is
    /// released even with a discharge fault, and the other way round.
    #[test]
    fn other_direction_released() {
        let mut i = inputs(mosfet::STARTUP_COMPLETE | mosfet::DISCHARGE_FORCED_OFF, state::CHARGING);
        i.temperature_flags = temperature::DISCHARGE_OVER_TEMPERATURE | temperature::DISCHARGE_UNDER_TEMPERATURE;
        assert!(!eval(&i).discharge_fault);
        let mut i = inputs(mosfet::STARTUP_COMPLETE | mosfet::CHARGE_FORCED_OFF, state::DISCHARGING);
        i.temperature_flags = temperature::CHARGE_OVER_TEMPERATURE | temperature::CHARGE_UNDER_TEMPERATURE;
        i.current_flags = current::CHARGE_PROTECTIONS;
        assert!(!eval(&i).charge_fault);
    }

    /// Not in C (IMPROVEMENTS.md 48): while discharging, a cell or pack
    /// over-voltage protection still forces the charge side off (a current
    /// reading offset toward discharge holds that state while a charge
    /// current flows); the start-up window forces it off in any state.
    #[test]
    fn over_voltage_forces_charge_off_while_discharging() {
        for ov in [voltage::CELL_OVER_VOLTAGE, voltage::PACK_OVER_VOLTAGE] {
            let mut i = inputs(mosfet::STARTUP_COMPLETE, state::DISCHARGING);
            i.voltage_flags = ov;
            let m = eval(&i);
            assert!(m.charge_fault && !m.discharge_fault);
        }
        let i = inputs(0, state::DISCHARGING);
        let m = eval(&i);
        assert!(m.charge_fault && m.discharge_fault);
    }

    #[test]
    fn uv_override_window_allows_discharge() {
        let mut i = inputs(mosfet::STARTUP_COMPLETE, state::DISCHARGING);
        i.voltage_flags = voltage::CELL_UNDER_VOLTAGE | voltage::PACK_UNDER_VOLTAGE;
        i.uv_override_open = true;
        assert!(!eval(&i).discharge_fault);
    }

    #[test]
    fn ambient_protection_stops_both_sides() {
        let mut i = inputs(mosfet::STARTUP_COMPLETE, state::IDLE);
        i.ambient_flags = ambient::MOSFET_OVER_TEMPERATURE;
        let m = eval(&i);
        assert!(m.charge_fault && m.discharge_fault);
    }

    /// The aerosol alarm (`crate::protection::aerosol`) opens both MOSFETs through the
    /// failure masks. In idle: while discharging C evaluates only the
    /// discharge side.
    #[test]
    fn aerosol_alarm_opens_both_mosfets() {
        let mut i = inputs(mosfet::STARTUP_COMPLETE, state::IDLE);
        tick(&mut i);
        assert_eq!(i.mosfet_flags & FORCED, 0, "baseline: allowed");
        let mut i = inputs(mosfet::STARTUP_COMPLETE, state::IDLE);
        i.failure_flags = crate::config::status_bits::failure::AEROSOL;
        tick(&mut i);
        assert_eq!(i.mosfet_flags & FORCED, FORCED);
    }

    #[test]
    fn mosfet_register_round_trip_keeps_other_bits() {
        for reg in [0x00u8, 0x8F, 0x5A, 0xFF] {
            assert_eq!(MosfetState::from_register(reg).to_register(), reg);
        }
    }

    // --- emergency_shutdown_check ---

    #[test]
    fn emergency_nothing_requested() {
        let (mut st, mut sf, mut ee, mut key) = (state::DISCHARGING, 0u8, 0u8, 0u8);
        assert!(!emergency_shutdown_check(&mut st, &mut sf, 0, &mut ee, &mut key));
        assert_eq!(st, state::DISCHARGING);
    }

    /// A power-button long press (or Modbus 0x1517) while discharging or
    /// idle switches off and consumes the request (C 0x0800EB9C).
    #[test]
    fn emergency_power_off_request() {
        let (mut st, mut sf, mut ee, mut key) = (state::DISCHARGING, 0u8, 0u8, 1u8);
        assert!(emergency_shutdown_check(&mut st, &mut sf, 0, &mut ee, &mut key));
        assert_eq!(st, state::SHUTDOWN);
        assert_eq!(sf, shutdown::SHUTDOWN | shutdown::DEEP_SLEEP);
        assert_eq!(key, 0);
        let (mut st, mut sf, mut ee, mut key) = (state::IDLE, 0u8, request::POWER_OFF | 0x04, 0u8);
        assert!(emergency_shutdown_check(&mut st, &mut sf, 0, &mut ee, &mut key));
        assert_eq!(ee, 0x04, "only the request bit is cleared");
    }

    /// During an under-voltage protection the request waits.
    #[test]
    fn emergency_request_waits_during_under_voltage() {
        let (mut st, mut sf, mut ee, mut key) = (state::DISCHARGING, 0u8, 0u8, 1u8);
        assert!(!emergency_shutdown_check(&mut st, &mut sf, voltage::CELL_UNDER_VOLTAGE, &mut ee, &mut key));
        assert_eq!((st, key), (state::DISCHARGING, 1));
        assert!(emergency_shutdown_check(&mut st, &mut sf, 0, &mut ee, &mut key));
        assert_eq!((st, key), (state::SHUTDOWN, 0));
    }

    #[test]
    fn emergency_external_switch() {
        let (mut st, mut sf, mut ee, mut key) = (state::IDLE, shutdown::EXTERNAL_SWITCH_OFF, 0u8, 0u8);
        assert!(emergency_shutdown_check(&mut st, &mut sf, 0, &mut ee, &mut key));
        assert_eq!(st, state::SHUTDOWN);
        // Charging clears the fault instead.
        let (mut st, mut sf) = (state::CHARGING, shutdown::EXTERNAL_SWITCH_OFF);
        assert!(!emergency_shutdown_check(&mut st, &mut sf, 0, &mut ee, &mut key));
        assert_eq!((st, sf), (state::CHARGING, 0));
    }
}
