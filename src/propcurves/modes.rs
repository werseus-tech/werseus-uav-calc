// SPDX-License-Identifier: AGPL-3.0-or-later
//! Flight time and speed estimates for hover, aggressive manoeuvring and cruise, plus the
//! maximum speed. Model estimates, not flight-test data.
//!
//! Assumptions (also shown in the UI):
//!
//! * **Hover** (multirotor, VTOL lift motors): throttle is solved so that the static thrust per
//!   motor carries the weight. A fixed wing has no hover; the row is marked not applicable.
//! * **Aggressive manoeuvring**: an average-throttle assumption. Multirotor / VTOL lift:
//!   `max(0.65, 1.25 x hover throttle)`, capped at 1, held statically (no forward-flight
//!   benefit). Fixed wing: `max(0.70, 1.15 x cruise throttle)`, capped at 1, evaluated at the
//!   highest steady level-flight speed the propeller can hold at that throttle against the
//!   drag polar.
//! * **Cruise**: fixed wing: throttle is solved so that thrust equals drag at the project's
//!   cruise speed. Multirotor: the existing forward-flight power model supplies the power and
//!   time (it is not duplicated here); the throttle and current are found by inverting the
//!   propeller model for that power. A VTOL cruises on its forward propeller (lift motors off).
//! * **Maximum speed**: fixed wing: highest speed where full-throttle thrust still equals drag.
//!   Multirotor: the speed where the tilted thrust vector balances weight and parasite drag at
//!   full throttle, limited to 90 % of the propeller's zero-thrust (pitch) speed; attitude
//!   limits are ignored; the rotor inflow at the tilted attitude is included.
//! * Hotel load (avionics and payload power) is added to every mode. The time is a
//!   constant-power discharge of the pack from full down to the depth of discharge, over the
//!   open-circuit voltage curve of the cell chemistry with the pack resistance
//!   ([`crate::physics::battery`]), so the pack resistance loss is included. The operating
//!   point (throttle, current) itself is solved at the nominal pack voltage.

use super::model::PropUnit;
use super::setup::Setup;
use crate::calc::Model;
use crate::calc::performance;
use crate::project::{DroneType, Project};

/// Lower bound of the average throttle assumed for aggressive fixed-wing flight.
pub const AGGRESSIVE_THROTTLE_FW_MIN: f64 = 0.70;
/// Multiple of the cruise throttle assumed for aggressive fixed-wing flight.
pub const AGGRESSIVE_CRUISE_FACTOR: f64 = 1.15;
/// Lower bound of the average throttle assumed for aggressive multirotor flight.
pub const AGGRESSIVE_THROTTLE_MR_MIN: f64 = 0.65;
/// Multiple of the hover throttle assumed for aggressive multirotor flight.
pub const AGGRESSIVE_HOVER_FACTOR: f64 = 1.25;
/// Fraction of the propeller pitch speed that bounds the multirotor maximum speed.
pub const PITCH_SPEED_FRACTION: f64 = 0.9;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModeKind {
    Hover,
    Aggressive,
    Cruise,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModeStatus {
    Ok,
    /// The mode does not exist for this vehicle (hover of a fixed wing).
    NotApplicable,
    /// The propulsion cannot produce the required thrust or power.
    Unreachable,
}

/// Where the flight time of a row comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimeBasis {
    /// Power from the propeller / motor / battery model of this module.
    PropCurves,
    /// Power and time from the existing forward-flight power model of the multirotor code.
    ExistingModel,
}

#[derive(Clone, Copy, Debug)]
pub struct ModeResult {
    pub kind: ModeKind,
    pub status: ModeStatus,
    pub throttle: Option<f64>,
    pub airspeed_ms: Option<f64>,
    /// Battery current of all propulsion motors in this mode [A].
    pub current_a: Option<f64>,
    /// Total electrical power including the hotel load [W].
    pub power_w: Option<f64>,
    pub time_min: Option<f64>,
    /// The existing calculation's time for the same condition, for comparison.
    pub reference_time_min: Option<f64>,
    pub basis: TimeBasis,
}

impl ModeResult {
    fn blank(kind: ModeKind, status: ModeStatus) -> Self {
        Self {
            kind,
            status,
            throttle: None,
            airspeed_ms: None,
            current_a: None,
            power_w: None,
            time_min: None,
            reference_time_min: None,
            basis: TimeBasis::PropCurves,
        }
    }
}

#[derive(Clone, Debug)]
pub struct FlightSummary {
    /// Hover, aggressive, cruise (always in this order).
    pub modes: Vec<ModeResult>,
    /// Estimated maximum airspeed [m/s].
    pub v_max_ms: Option<f64>,
}

/// Minutes the pack (resistance of `unit`) holds the constant load power `p_w` [W] down to
/// the depth of discharge `dod`.
fn minutes(m: &Model, unit: &PropUnit, dod: f64, p_w: f64) -> Option<f64> {
    let pack = crate::physics::battery::PackModel {
        r_ohm: unit.pack.r_ohm,
        ..m.battery
    };
    let t = pack.constant_power_hours(p_w, dod.clamp(0.0, 1.0)) * 60.0;
    (t.is_finite() && t > 0.0).then_some(t)
}

/// Fill in a mode from a solved throttle on `unit` at airspeed `v`.
fn solved(
    kind: ModeKind,
    m: &Model,
    dod: f64,
    unit: &PropUnit,
    throttle: f64,
    v: f64,
    hotel_w: f64,
) -> ModeResult {
    let op = unit.operating_point(throttle, v);
    let n = unit.n_motors as f64;
    let power = n * op.p_elec_w + hotel_w;
    let mut r = ModeResult::blank(kind, ModeStatus::Ok);
    r.throttle = Some(throttle);
    r.airspeed_ms = Some(v);
    r.current_a = Some(n * op.i_bat_a);
    r.power_w = Some(power);
    // Motors and hotel load draw a constant power from the bus; the pack delivers it over its
    // OCV curve minus the sag, so the resistive loss in the pack is included.
    r.time_min = minutes(m, unit, dod, power);
    r
}

/// Highest airspeed at or above `v_start` where `throttle` still gives thrust >= drag.
/// `None` if the thrust is short of the drag everywhere on the scanned range. The drag of a
/// fixed wing is U-shaped (induced drag near the stall speed), so the whole grid is scanned
/// rather than stopping at the first shortfall.
pub(super) fn level_speed(
    unit: &PropUnit,
    throttle: f64,
    drag: &dyn Fn(f64) -> f64,
    v_start: f64,
) -> Option<f64> {
    let excess = |v: f64| unit.operating_point(throttle, v).thrust_n - drag(v);
    let ok = |v: f64| {
        let e = excess(v);
        e.is_finite() && e >= 0.0
    };
    let v0 = v_start.max(1.0);
    let mut best: Option<f64> = None;
    let mut v = v0;
    while v <= 250.0 {
        if ok(v) {
            best = Some(v);
        }
        v += 1.0;
    }
    let lo0 = best?;
    let (mut lo, mut hi) = (lo0, lo0 + 1.0);
    if lo0 >= 250.0 || ok(hi) {
        return Some(lo0);
    }
    for _ in 0..25 {
        let mid = 0.5 * (lo + hi);
        if ok(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(lo)
}

/// Multirotor maximum speed [m/s] with the rotor inflow at the tilted attitude. At speed `v`
/// the required thrust is `sqrt(W^2 + D^2)` (`D` the parasite drag) with the rotor axis tilted
/// by `sin(alpha) = D / T`; the axial inflow `v sin(alpha)` unloads the rotors. Returns the
/// highest speed where full-throttle thrust still meets the requirement, limited to
/// [`PITCH_SPEED_FRACTION`] of the propeller pitch speed at that point.
pub(super) fn multirotor_v_max(lift: &PropUnit, weight_n: f64, f_area: f64) -> Option<f64> {
    let n = lift.n_motors as f64;
    let need = |v: f64| {
        let d = 0.5 * lift.rho * f_area * v * v;
        let t = (weight_n * weight_n + d * d).sqrt();
        (t, d / t)
    };
    let op_at = |v: f64| {
        let (t, sin_a) = need(v);
        (t, lift.operating_point(1.0, v * sin_a))
    };
    let feasible = |v: f64| {
        let (t, op) = op_at(v);
        n * op.thrust_n >= t && PITCH_SPEED_FRACTION * op.rpm / 60.0 * lift.prop.pitch_m >= v
    };
    if !feasible(0.0) {
        return None;
    }
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    while hi < 250.0 && feasible(hi) {
        lo = hi;
        hi *= 2.0;
    }
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if feasible(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(lo)
}

/// Hover of the lift group alone: throttle solved so that the static thrust per motor carries
/// the weight (see the module notes). Much cheaper than [`flight_summary`], which also scans
/// the maximum speed; used by sweeps that need many evaluations.
pub fn lift_hover(p: &Project, m: &Model, lift: &PropUnit) -> ModeResult {
    match lift.throttle_for_thrust(m.mr.t_hover_motor, 0.0) {
        Some(d) => {
            let mut r = solved(ModeKind::Hover, m, p.dod, lift, d, 0.0, p.p_hotel.max(0.0));
            r.reference_time_min = Some(m.mr.hover_endurance_min);
            r
        }
        None => ModeResult::blank(ModeKind::Hover, ModeStatus::Unreachable),
    }
}

/// Fixed-wing cruise on the forward propeller alone: throttle solved so that thrust equals the
/// drag-polar drag at the project's cruise speed. Cheaper than [`flight_summary`].
pub fn forward_cruise(p: &Project, m: &Model, fwd: &PropUnit) -> ModeResult {
    forward_cruise_with(p, m, &m.perf_in, fwd)
}

/// [`forward_cruise`] with the polar `perf` (e.g. the design polar at another air density);
/// the reference time is the constant-efficiency estimate for the same polar.
pub fn forward_cruise_with(
    p: &Project,
    m: &Model,
    perf: &performance::PerfIn,
    fwd: &PropUnit,
) -> ModeResult {
    let t_req = perf.w / performance::at_speed(p.v_cr, perf).ld;
    match fwd.throttle_for_thrust(t_req, p.v_cr) {
        Some(d) => {
            let mut r = solved(
                ModeKind::Cruise,
                m,
                p.dod,
                fwd,
                d,
                p.v_cr,
                p.p_hotel.max(0.0),
            );
            r.reference_time_min = Some(performance::at_speed(p.v_cr, perf).endurance_min());
            r
        }
        None => ModeResult::blank(ModeKind::Cruise, ModeStatus::Unreachable),
    }
}

/// Compute the three flight modes and the maximum speed for the project's vehicle.
pub fn flight_summary(p: &Project, m: &Model, setup: &Setup) -> FlightSummary {
    let hotel = p.p_hotel.max(0.0);
    let mut hover = ModeResult::blank(ModeKind::Hover, ModeStatus::NotApplicable);
    let mut aggr = ModeResult::blank(ModeKind::Aggressive, ModeStatus::Unreachable);
    let mut cruise = ModeResult::blank(ModeKind::Cruise, ModeStatus::Unreachable);
    let mut v_max = None;

    // Lift group: hover, and for a pure multirotor also aggressive, cruise and maximum speed.
    if let (true, Some(lift)) = (p.drone_type.is_multirotor(), setup.lift.as_ref()) {
        let n = lift.n_motors as f64;
        hover = lift_hover(p, m, lift);
        let d_hover = hover.throttle;
        if p.drone_type == DroneType::Multirotor {
            if let Some(dh) = d_hover {
                let d_a = (AGGRESSIVE_HOVER_FACTOR * dh).clamp(AGGRESSIVE_THROTTLE_MR_MIN, 1.0);
                aggr = solved(ModeKind::Aggressive, m, p.dod, lift, d_a, 0.0, hotel);
            }
            // Cruise: existing forward-flight power, throttle by inverting the model.
            let p_motors = m.mr.p_total_cruise - hotel;
            cruise = match lift.throttle_for_power(p_motors / n, 0.0) {
                Some(d) if p_motors > 0.0 => {
                    let op = lift.operating_point(d, 0.0);
                    let mut r = ModeResult::blank(ModeKind::Cruise, ModeStatus::Ok);
                    r.throttle = Some(d);
                    r.airspeed_ms = Some(p.mr_v_cruise);
                    r.current_a = Some(n * op.i_bat_a);
                    r.power_w = Some(m.mr.p_total_cruise);
                    r.time_min = Some(m.mr.cruise_endurance_min);
                    r.reference_time_min = Some(m.mr.cruise_endurance_min);
                    r.basis = TimeBasis::ExistingModel;
                    r
                }
                _ => ModeResult::blank(ModeKind::Cruise, ModeStatus::Unreachable),
            };
            // Maximum speed: tilted full-throttle thrust vs weight and parasite drag.
            let f_area = if p.mr_flat_plate_area > 0.0 {
                p.mr_flat_plate_area
            } else {
                0.01
            };
            v_max = multirotor_v_max(lift, m.mr.w, f_area);
        }
    }

    // Forward group: fixed wing and VTOL cruise propeller.
    if let (true, Some(fwd)) = (p.drone_type.is_fixed_wing(), setup.forward.as_ref()) {
        let drag = |v: f64| m.weight.w / performance::at_speed(v, &m.perf_in).ld;
        let v_start = m.cons.v_stall.max(1.0);
        cruise = forward_cruise(p, m, fwd);
        let d_cruise = cruise.throttle.unwrap_or(1.0);
        let d_a = (AGGRESSIVE_CRUISE_FACTOR * d_cruise).clamp(AGGRESSIVE_THROTTLE_FW_MIN, 1.0);
        if let Some(v) = level_speed(fwd, d_a, &drag, v_start) {
            aggr = solved(ModeKind::Aggressive, m, p.dod, fwd, d_a, v, hotel);
        }
        v_max = level_speed(fwd, 1.0, &drag, v_start);
    }

    FlightSummary {
        modes: vec![hover, aggr, cruise],
        v_max_ms: v_max,
    }
}

/// The main flight time of a vehicle (fixed-wing cruise, multirotor hover) from both models:
/// the constant-efficiency estimate of the Endurance / Multirotor tabs and the motor /
/// propeller / battery model of this module (the value the optimizer uses), plus the operating
/// point quantities that explain the difference.
#[derive(Clone, Copy, Debug)]
pub struct EnduranceCompare {
    /// Cruise for a fixed wing or VTOL, hover for a multirotor.
    pub kind: ModeKind,
    /// Constant-efficiency estimate [min] (Endurance tab cruise row / Multirotor tab hover).
    pub constant_eff_min: f64,
    /// Motor / propeller / battery model [min]; `None` if the propulsion cannot reach it.
    pub prop_model_min: Option<f64>,
    /// Real propeller efficiency `T V / P_shaft` at cruise (fixed wing only).
    pub eta_prop: Option<f64>,
    /// Propeller efficiency input of the constant model (fixed wing only).
    pub eta_prop_input: Option<f64>,
    /// Real motor efficiency (shaft power / motor electrical input) at this throttle.
    pub eta_motor: Option<f64>,
    /// Motor efficiency input of the constant model.
    pub eta_motor_input: f64,
    /// Open-circuit over loaded pack voltage: the extra cell power lost in the pack resistance.
    pub sag_factor: Option<f64>,
}

/// Flight time of the main condition by both models (see [`EnduranceCompare`]). `None` when
/// the inputs are invalid or the vehicle has no propulsion group for that condition.
pub fn endurance_compare(p: &Project, m: &Model) -> Option<EnduranceCompare> {
    if !m.inputs_ok {
        return None;
    }
    let setup = super::setup::build(p, m, &[Default::default(); 2]);
    let (kind, unit, constant, mode, v) = if p.drone_type == DroneType::Multirotor {
        let u = setup.lift.as_ref()?;
        (
            ModeKind::Hover,
            u,
            m.mr.hover_endurance_min,
            lift_hover(p, m, u),
            0.0,
        )
    } else if p.drone_type.is_fixed_wing() {
        let u = setup.forward.as_ref()?;
        (
            ModeKind::Cruise,
            u,
            m.perf_cr.endurance_min(),
            forward_cruise(p, m, u),
            p.v_cr,
        )
    } else {
        return None;
    };
    let mut out = EnduranceCompare {
        kind,
        constant_eff_min: constant,
        prop_model_min: None,
        eta_prop: None,
        eta_prop_input: (kind == ModeKind::Cruise).then_some(p.eta_p_cr),
        eta_motor: None,
        eta_motor_input: p.eta_mot,
        sag_factor: None,
    };
    let (ModeStatus::Ok, Some(d)) = (mode.status, mode.throttle) else {
        return Some(out);
    };
    let op = unit.operating_point(d, v);
    let pos = |x: f64| (x.is_finite() && x > 0.0).then_some(x);
    out.prop_model_min = mode.time_min;
    if kind == ModeKind::Cruise {
        out.eta_prop = pos(op.thrust_n * v / op.p_shaft_w);
    }
    out.eta_motor = pos(op.p_shaft_w / (d * op.v_bus * op.i_motor_a));
    out.sag_factor = pos(unit.pack.v_oc / op.v_bus);
    Some(out)
}
