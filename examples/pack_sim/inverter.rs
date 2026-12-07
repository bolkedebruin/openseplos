//! The inverter/charger on the CAN bus, as a Victron with DVCC behaves:
//! it takes CVL/CCL/DCL from 0x351 once a second (after a dead time),
//! charges with a current loop at or below CCL and a voltage loop that
//! holds its own measurement of the battery at CVL, discharges at or below
//! DCL, and moves its current with a first-order lag. It cannot push
//! current the MOSFETs do not pass.
//!
//! Misbehaviour knobs: ignore CCL (charge at its own maximum), ignore CVL
//! (no voltage loop), ignore DCL (serve any load from the battery), a
//! voltage offset (it regulates above CVL), and lost CAN (it keeps the last
//! limits it received; no keepalive reaches the BMS).

use std::collections::VecDeque;

/// The limits as 0x351 carries them: CVL 0.1 V, CCL and DCL 0.1 A.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Limits {
    pub cvl_dv: u16,
    pub ccl_da: u16,
    pub dcl_da: u16,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Behaviour {
    pub ignore_ccl: bool,
    pub ignore_cvl: bool,
    pub ignore_dcl: bool,
    /// It regulates this far above CVL (V).
    pub cvl_offset_v: f64,
    /// CAN lost from this time (s): no new limits, no keepalive.
    pub can_lost_at: Option<f64>,
    /// A charger with its own voltage setting (V) in place of CVL, and no
    /// link to the BMS (it ignores CCL too).
    pub own_cv_v: Option<f64>,
}

impl Behaviour {
    /// It follows every limit (until the CAN is lost).
    pub fn obeys(&self) -> bool {
        !self.ignore_ccl && !self.ignore_cvl && !self.ignore_dcl && self.cvl_offset_v <= 0.05 && self.can_lost_at.is_none() && self.own_cv_v.is_none()
    }
}

pub struct Inverter {
    pub b: Behaviour,
    /// Its own maximum charge / discharge current (A).
    pub max_charge_a: f64,
    pub max_discharge_a: f64,
    /// Limits in force, and those on their way (dead time, 1 s steps).
    pub limits: Limits,
    queue: VecDeque<Limits>,
    /// Any limits received yet (before the first, it does nothing).
    pub received: bool,
    /// The current it drives (A, + = into the battery), its lag (s).
    pub i_cmd: f64,
    pub lag_s: f64,
    /// The voltage loop's current ceiling (A).
    cv_i: f64,
}

impl Inverter {
    pub fn new(b: Behaviour, max_charge_a: f64, max_discharge_a: f64, dead_s: usize, lag_s: f64) -> Self {
        Self {
            b,
            max_charge_a,
            max_discharge_a,
            limits: Limits::default(),
            queue: VecDeque::from(vec![Limits::default(); dead_s]),
            received: false,
            i_cmd: 0.0,
            lag_s,
            cv_i: 0.0,
        }
    }

    pub fn can_up(&self, t: f64) -> bool {
        self.b.can_lost_at.is_none_or(|at| t < at)
    }

    /// Once a second: the BMS's 0x351 (if the CAN is up).
    pub fn receive(&mut self, t: f64, l: Limits) {
        if !self.can_up(t) {
            return;
        }
        self.queue.push_back(l);
        if let Some(l) = self.queue.pop_front() {
            self.limits = l;
            self.received = true;
        }
    }

    /// One 100 ms step: `want` (A, + = the battery could take this much
    /// from the supply, - = the load wants this much from the battery),
    /// `v_bat` its measurement of the battery (V). Returns the current it
    /// drives now.
    pub fn step(&mut self, want: f64, v_bat: f64) -> f64 {
        let dt = 0.1;
        if !self.received {
            self.i_cmd = 0.0;
            return 0.0;
        }
        let l = self.limits;
        let target = if want > 0.0 {
            let ccl = if self.b.ignore_ccl { self.max_charge_a } else { l.ccl_da as f64 / 10.0 };
            let cc = want.min(ccl).min(self.max_charge_a);
            if self.b.ignore_cvl {
                cc
            } else {
                // The voltage loop: integral, 20 A/s per volt off CVL.
                let cvl = self.b.own_cv_v.unwrap_or(l.cvl_dv as f64 / 10.0 + self.b.cvl_offset_v);
                self.cv_i = (self.cv_i + 200.0 * (cvl - v_bat) * dt).clamp(0.0, cc.max(0.0));
                cc.min(self.cv_i)
            }
        } else {
            self.cv_i = self.cv_i.min(self.i_cmd.max(0.0));
            let dcl = if self.b.ignore_dcl { self.max_discharge_a } else { l.dcl_da as f64 / 10.0 };
            -(-want).min(dcl).min(self.max_discharge_a)
        };
        let a = 1.0 - (-dt / self.lag_s.max(0.01)).exp();
        self.i_cmd += (target - self.i_cmd) * a;
        // A drop to (near) zero is immediate: a Multi stops at once.
        if target.abs() < 0.5 && self.i_cmd.abs() < 2.0 {
            self.i_cmd = target;
        }
        self.i_cmd
    }
}
