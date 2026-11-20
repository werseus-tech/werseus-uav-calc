// SPDX-License-Identifier: AGPL-3.0-or-later
//! Measurement-based calibration for propulsion, aerodynamics, and battery capacity.
//!
//! Pure least-squares fitting and prediction comparison helpers; nothing here modifies the
//! project unless the user explicitly confirms and applies the suggested calibration.

pub mod flightlog;
pub mod thruststand;

use crate::calc::{Library, Model, evaluate};
use crate::project::Project;
use serde::{Deserialize, Serialize};

/// Origin of an applied calibration.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum CalibrationKind {
    #[default]
    ThrustStand,
    FlightLog,
}

/// Metadata identifying the measurement file that produced an applied calibration.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct CalibrationSource {
    pub file_name: String,
    pub date_utc: String,
    pub kind: CalibrationKind,
}

/// Multiplicative / additive correction factors stored on the project.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CalibrationFactors {
    /// Static/hover thrust coefficient scale (`CT_cal = ct_scale * CT_model`).
    pub ct_scale: f64,
    /// Static thrust scale at throttle (`T_max_cal = thrust_scale * T_max_model`).
    pub thrust_scale: f64,
    /// Figure-of-merit scale (`FM_cal = fm_scale * FM_model`).
    pub fm_scale: f64,
    /// Motor/ESC efficiency scale (`eta_mot_cal = motor_eff_scale * eta_mot`).
    pub motor_eff_scale: f64,
    /// Per-motor quiescent/standby current offset [A].
    pub current_offset_a: f64,
    /// Cruise/hover total power scale from flight logs (multirotor / VTOL lift).
    pub power_scale: f64,
    /// Fixed-wing zero-lift drag coefficient scale (`CD0_cal = cd0_scale * CD0_model`).
    pub cd0_scale: f64,
    /// Usable battery energy scale (`E_usable_cal = battery_capacity_scale * E_usable_model`).
    pub battery_capacity_scale: f64,
}

impl Default for CalibrationFactors {
    fn default() -> Self {
        Self {
            ct_scale: 1.0,
            thrust_scale: 1.0,
            fm_scale: 1.0,
            motor_eff_scale: 1.0,
            current_offset_a: 0.0,
            power_scale: 1.0,
            cd0_scale: 1.0,
            battery_capacity_scale: 1.0,
        }
    }
}

impl CalibrationFactors {
    /// Returns true when every factor equals the uncalibrated identity.
    pub fn is_identity(&self) -> bool {
        (self.ct_scale - 1.0).abs() < 1e-12
            && (self.thrust_scale - 1.0).abs() < 1e-12
            && (self.fm_scale - 1.0).abs() < 1e-12
            && (self.motor_eff_scale - 1.0).abs() < 1e-12
            && self.current_offset_a.abs() < 1e-12
            && (self.power_scale - 1.0).abs() < 1e-12
            && (self.cd0_scale - 1.0).abs() < 1e-12
            && (self.battery_capacity_scale - 1.0).abs() < 1e-12
    }

    /// Returns a copy with every factor limited to its physically plausible range
    /// (non-finite values fall back to the identity).
    pub fn sanitized(&self) -> Self {
        let id = Self::default();
        let lim = |v: f64, fallback: f64, (lo, hi): (f64, f64)| {
            if v.is_finite() {
                v.clamp(lo, hi)
            } else {
                fallback
            }
        };
        Self {
            ct_scale: lim(self.ct_scale, id.ct_scale, RANGE_CT),
            thrust_scale: lim(self.thrust_scale, id.thrust_scale, RANGE_THRUST),
            fm_scale: lim(self.fm_scale, id.fm_scale, RANGE_FM),
            motor_eff_scale: lim(self.motor_eff_scale, id.motor_eff_scale, RANGE_MOTOR_EFF),
            current_offset_a: lim(
                self.current_offset_a,
                id.current_offset_a,
                RANGE_CURRENT_OFFSET_A,
            ),
            power_scale: lim(self.power_scale, id.power_scale, RANGE_POWER),
            cd0_scale: lim(self.cd0_scale, id.cd0_scale, RANGE_CD0),
            battery_capacity_scale: lim(
                self.battery_capacity_scale,
                id.battery_capacity_scale,
                RANGE_BATTERY,
            ),
        }
    }
}

/// Plausible range of the thrust-coefficient scale.
pub const RANGE_CT: (f64, f64) = (0.5, 2.0);
/// Plausible range of the static-thrust scale.
pub const RANGE_THRUST: (f64, f64) = (0.5, 2.0);
/// Plausible range of the figure-of-merit scale.
pub const RANGE_FM: (f64, f64) = (0.5, 1.5);
/// Plausible range of the motor/ESC efficiency scale.
pub const RANGE_MOTOR_EFF: (f64, f64) = (0.5, 1.5);
/// Plausible per-motor idle current offset [A].
pub const RANGE_CURRENT_OFFSET_A: (f64, f64) = (0.0, 5.0);
/// Plausible range of the steady-flight power scale.
pub const RANGE_POWER: (f64, f64) = (0.5, 2.0);
/// Plausible range of the zero-lift drag scale.
pub const RANGE_CD0: (f64, f64) = (0.5, 3.0);
/// Plausible range of the usable battery energy scale.
pub const RANGE_BATTERY: (f64, f64) = (0.5, 1.5);

/// Below this R² a fit is reported to the user as poor.
pub const POOR_FIT_R2: f64 = 0.9;

/// Standby power [W] from a measured per-motor idle current, by flight phase.
///
/// The calculation and the simulator both use this, so they cannot drift apart:
/// - `cruise_w`: forward flight on the winged path (fixed wing and VTOL cruise). The
///   calculation adds the offset of one forward motor.
/// - `hover_w`: rotor-borne flight (multirotor, VTOL hover). The offset of every lift motor.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StandbyPower {
    pub cruise_w: f64,
    pub hover_w: f64,
}

/// [`StandbyPower`] for `current_offset_a` [A per motor] at `pack_voltage` [V] with
/// `n_lift_motors` lift motors. Non-finite inputs give zero.
pub fn standby_power(
    current_offset_a: f64,
    pack_voltage: f64,
    n_lift_motors: usize,
) -> StandbyPower {
    let per_motor = current_offset_a * pack_voltage;
    if !per_motor.is_finite() {
        return StandbyPower::default();
    }
    StandbyPower {
        cruise_w: per_motor,
        hover_w: per_motor * n_lift_motors as f64,
    }
}

/// Limits `v` to `range`; the flag is true when the value had to be changed.
pub fn clamp_to(v: f64, (lo, hi): (f64, f64)) -> (f64, bool) {
    let c = v.clamp(lo, hi);
    (c, c != v)
}

/// Project copy whose thrust-stand factors are reset (flight-log factors kept), used as the
/// baseline for a new thrust-stand fit so a re-fit does not compound an applied calibration.
pub fn baseline_for_thrust_stand(p: &Project) -> Project {
    let mut q = p.clone();
    thruststand::reset_thrust_stand(&mut q.calibration);
    q
}

/// Project copy whose flight-log factors are reset (thrust-stand factors kept), used as the
/// baseline for a new flight-log fit.
pub fn baseline_for_flight_log(p: &Project) -> Project {
    let mut q = p.clone();
    flightlog::reset_flight_log(&mut q.calibration);
    q
}

/// Persisted calibration state inside [`Project`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct AppliedCalibration {
    pub applied: bool,
    pub factors: CalibrationFactors,
    pub thrust_stand_source: Option<CalibrationSource>,
    pub flight_log_source: Option<CalibrationSource>,
}

impl AppliedCalibration {
    /// Calculations only apply calibration factors when explicitly confirmed (`applied == true`).
    pub fn is_active(&self) -> bool {
        self.applied
    }

    /// Resets all applied calibration factors and source metadata back to uncalibrated defaults.
    pub fn reset_all(&mut self) {
        *self = Self::default();
    }
}

/// Goodness-of-fit statistics comparing predictions before and after calibration.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FitStats {
    pub r2: f64,
    pub rms_before: f64,
    pub rms_after: f64,
    pub n: usize,
}

impl FitStats {
    /// True when the data explain the model poorly (low R² or fewer than three points).
    pub fn is_poor(&self) -> bool {
        !(self.r2.is_finite() && self.r2 >= POOR_FIT_R2) || self.n < 3
    }
}

/// Fits `y = scale * x` via (optionally weighted) least squares through the origin.
pub fn fit_scale_through_origin(xs: &[f64], ys: &[f64], weights: Option<&[f64]>) -> Option<f64> {
    if xs.len() != ys.len() || xs.is_empty() {
        return None;
    }
    let (mut num, mut den) = (0.0, 0.0);
    let mut count = 0usize;
    for (idx, (&x, &y)) in xs.iter().zip(ys).enumerate() {
        let w = weights.and_then(|ws| ws.get(idx).copied()).unwrap_or(1.0);
        if !(x.is_finite() && y.is_finite() && w.is_finite() && w > 0.0) {
            continue;
        }
        num += w * x * y;
        den += w * x * x;
        count += 1;
    }
    if count == 0 || den <= 1e-18 {
        return None;
    }
    let scale = num / den;
    scale.is_finite().then_some(scale)
}

/// Fits `y = slope * x + intercept` via centered ordinary least squares.
pub fn fit_linear(xs: &[f64], ys: &[f64]) -> Option<(f64, f64)> {
    if xs.len() != ys.len() || xs.len() < 2 {
        return None;
    }
    let pts: Vec<(f64, f64)> = xs
        .iter()
        .zip(ys)
        .filter(|(x, y)| x.is_finite() && y.is_finite())
        .map(|(&x, &y)| (x, y))
        .collect();
    if pts.len() < 2 {
        return None;
    }
    let n = pts.len() as f64;
    let mx = pts.iter().map(|p| p.0).sum::<f64>() / n;
    let my = pts.iter().map(|p| p.1).sum::<f64>() / n;
    let (mut sxx, mut sxy) = (0.0, 0.0);
    for &(x, y) in &pts {
        let dx = x - mx;
        sxx += dx * dx;
        sxy += dx * (y - my);
    }
    if sxx <= 1e-18 {
        return None;
    }
    let slope = sxy / sxx;
    let intercept = my - slope * mx;
    (slope.is_finite() && intercept.is_finite()).then_some((slope, intercept))
}

/// Computes R² (for `pred_after`) and before/after RMS error against `measured`.
pub fn compute_fit_stats(
    measured: &[f64],
    pred_before: &[f64],
    pred_after: &[f64],
    weights: Option<&[f64]>,
) -> Option<FitStats> {
    if measured.len() != pred_before.len() || measured.len() != pred_after.len() {
        return None;
    }
    let mut sum_w = 0.0;
    let mut sum_wy = 0.0;
    let mut count = 0usize;
    for (idx, ((&y, &yb), &ya)) in measured.iter().zip(pred_before).zip(pred_after).enumerate() {
        let w = weights.and_then(|ws| ws.get(idx).copied()).unwrap_or(1.0);
        if y.is_finite() && yb.is_finite() && ya.is_finite() && w.is_finite() && w > 0.0 {
            sum_w += w;
            sum_wy += w * y;
            count += 1;
        }
    }
    if count == 0 || sum_w <= 0.0 {
        return None;
    }
    let y_mean = sum_wy / sum_w;
    let (mut ss_tot, mut ss_res_after, mut ss_res_before) = (0.0, 0.0, 0.0);
    for (idx, ((&y, &yb), &ya)) in measured.iter().zip(pred_before).zip(pred_after).enumerate() {
        let w = weights.and_then(|ws| ws.get(idx).copied()).unwrap_or(1.0);
        if y.is_finite() && yb.is_finite() && ya.is_finite() && w.is_finite() && w > 0.0 {
            ss_tot += w * (y - y_mean).powi(2);
            ss_res_before += w * (y - yb).powi(2);
            ss_res_after += w * (y - ya).powi(2);
        }
    }
    let r2 = if ss_tot > 1e-18 {
        1.0 - ss_res_after / ss_tot
    } else if ss_res_after <= 1e-18 {
        1.0
    } else {
        0.0
    };
    Some(FitStats {
        r2,
        rms_before: (ss_res_before / sum_w).sqrt(),
        rms_after: (ss_res_after / sum_w).sqrt(),
        n: count,
    })
}

/// Key design predictions surfaced in the calibration confirmation flow.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PredictionSnapshot {
    /// Primary flight endurance [min] (hover for multirotor, cruise for fixed-wing/VTOL).
    pub endurance_min: Option<f64>,
    /// Cruise electrical power [W].
    pub cruise_power_w: Option<f64>,
    /// Hover throttle [%] (multirotor / VTOL).
    pub hover_throttle_pct: Option<f64>,
    /// Maximum total static thrust [N].
    pub max_thrust_n: Option<f64>,
}

/// Before/after comparison of key design predictions for a candidate calibration.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PredictionComparison {
    pub before: PredictionSnapshot,
    pub after: PredictionSnapshot,
}

fn finite_pos(x: f64) -> Option<f64> {
    (x.is_finite() && x > 0.0).then_some(x)
}

/// Extracts the key predictions from an evaluated [`Model`].
pub fn snapshot_from_model(p: &Project, m: &Model) -> PredictionSnapshot {
    if p.drone_type == crate::project::DroneType::Multirotor {
        PredictionSnapshot {
            endurance_min: finite_pos(m.mr.hover_endurance_min),
            cruise_power_w: finite_pos(m.mr.p_total_cruise),
            hover_throttle_pct: finite_pos(m.mr.hover_throttle * 100.0),
            max_thrust_n: finite_pos(m.mr.t_max_total),
        }
    } else if p.drone_type == crate::project::DroneType::VtolQuadplane {
        PredictionSnapshot {
            endurance_min: finite_pos(m.perf_cr.endurance_min()),
            cruise_power_w: finite_pos(m.perf_cr.p_total),
            hover_throttle_pct: finite_pos(m.mr.hover_throttle * 100.0),
            max_thrust_n: finite_pos(m.mr.t_max_total),
        }
    } else {
        PredictionSnapshot {
            endurance_min: finite_pos(m.perf_cr.endurance_min()),
            cruise_power_w: finite_pos(m.perf_cr.p_total),
            hover_throttle_pct: None,
            max_thrust_n: finite_pos(m.prop.t_static),
        }
    }
}

/// Evaluates key predictions for the current project vs. a candidate `proposed` calibration.
pub fn compare_predictions(
    p: &Project,
    m_current: &Model,
    lib: &Library,
    proposed: &AppliedCalibration,
) -> PredictionComparison {
    let before = snapshot_from_model(p, m_current);
    let mut p_after = p.clone();
    p_after.calibration = proposed.clone();
    let m_after = evaluate(&p_after, lib);
    let after = snapshot_from_model(&p_after, &m_after);
    PredictionComparison { before, after }
}

/// Current UTC date formatted as `YYYY-MM-DD`.
pub fn current_date_utc() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs();
    let (y, m, d) = civil_from_days((secs / 86_400) as i64);
    format!("{:04}-{:02}-{:02}", y, m, d)
}

/// Converts days since 1970-01-01 into a proleptic Gregorian `(year, month, day)`.
/// Pure integer arithmetic (H. Hinnant's `civil_from_days`), valid for negative days too.
pub fn civil_from_days(days: i64) -> (i64, u32, u32) {
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = z - era * 146_097; // [0, 146096]
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365; // [0, 399]
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100); // [0, 365]
    let mp = (5 * doy + 2) / 153; // [0, 11]
    let d = doy - (153 * mp + 2) / 5 + 1; // [1, 31]
    let m = if mp < 10 { mp + 3 } else { mp - 9 }; // [1, 12]
    let y = if m <= 2 { y + 1 } else { y };
    (y, m as u32, d as u32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::DroneType;

    #[test]
    fn old_project_json_loads_with_inactive_identity_calibration() {
        let p = Project::from_json(r#"{"name":"Legacy"}"#).unwrap();
        assert!(!p.calibration.is_active());
        assert!(p.calibration.factors.is_identity());
        assert!(p.calibration.thrust_stand_source.is_none());
        assert!(p.calibration.flight_log_source.is_none());
    }

    #[test]
    fn uncalibrated_and_unapplied_factors_produce_identical_predictions() {
        let lib = Library::embedded();
        for dt in DroneType::ALL {
            let mut p_base = Project::default();
            p_base.set_drone_type(dt);
            let m_base = evaluate(&p_base, &lib);

            let mut p_unapplied = p_base.clone();
            p_unapplied.calibration.applied = false;
            p_unapplied.calibration.factors = CalibrationFactors {
                ct_scale: 1.35,
                thrust_scale: 0.82,
                fm_scale: 1.15,
                motor_eff_scale: 0.78,
                current_offset_a: 0.9,
                power_scale: 1.25,
                cd0_scale: 1.4,
                battery_capacity_scale: 0.85,
            };
            let m_unapplied = evaluate(&p_unapplied, &lib);

            assert_eq!(m_base.aero.cd0.to_bits(), m_unapplied.aero.cd0.to_bits());
            assert_eq!(
                m_base.perf_cr.p_total.to_bits(),
                m_unapplied.perf_cr.p_total.to_bits()
            );
            assert_eq!(
                m_base.perf_cr.endurance_s.to_bits(),
                m_unapplied.perf_cr.endurance_s.to_bits()
            );
            assert_eq!(
                m_base.prop.t_static.to_bits(),
                m_unapplied.prop.t_static.to_bits()
            );
            assert_eq!(
                m_base.mr.p_total_hover.to_bits(),
                m_unapplied.mr.p_total_hover.to_bits()
            );
            assert_eq!(
                m_base.mr.p_total_cruise.to_bits(),
                m_unapplied.mr.p_total_cruise.to_bits()
            );
            assert_eq!(
                m_base.mr.hover_throttle.to_bits(),
                m_unapplied.mr.hover_throttle.to_bits()
            );
            assert_eq!(
                m_base.mr.hover_endurance_min.to_bits(),
                m_unapplied.mr.hover_endurance_min.to_bits()
            );
            assert_eq!(
                m_base.mr.t_max_total.to_bits(),
                m_unapplied.mr.t_max_total.to_bits()
            );
        }
    }

    fn invariant_projects() -> Vec<(String, Project)> {
        let mut out = Vec::new();
        for f in [
            "fixed_wing_2kg_1600mm.json",
            "flying_wing_1200mm.json",
            "hexa_550_x.json",
            "quad_250_x.json",
            "quad_275_x.json",
            "vtol_quadplane.json",
        ] {
            out.push((f.to_string(), crate::project::load_example(f).unwrap()));
        }
        for dt in DroneType::ALL {
            let mut p = Project::default();
            p.set_drone_type(dt);
            out.push((format!("{dt:?}"), p));
        }
        out
    }

    fn full_dump(p: &Project, lib: &Library) -> String {
        let m = evaluate(p, lib);
        let setup = crate::propcurves::setup::build(p, &m, &Default::default());
        format!(
            "{m:?}
{setup:?}"
        )
    }

    /// Every number of the evaluated model and propulsion setup (Debug prints the shortest
    /// round-trip form of each f64) must not depend on calibration data that is not applied,
    /// nor on an applied calibration whose factors are all identity.
    #[test]
    fn whole_model_is_unchanged_without_applied_calibration() {
        let lib = Library::embedded();
        for (name, p) in invariant_projects() {
            assert!(!p.calibration.is_active(), "{name}");
            let base = full_dump(&p, &lib);

            let mut unapplied = p.clone();
            unapplied.calibration.factors = CalibrationFactors {
                ct_scale: 1.7,
                thrust_scale: 0.6,
                fm_scale: 1.3,
                motor_eff_scale: 0.7,
                current_offset_a: 2.0,
                power_scale: 1.8,
                cd0_scale: 2.5,
                battery_capacity_scale: 0.6,
            };
            assert_eq!(base, full_dump(&unapplied, &lib), "{name}: unapplied");

            let mut identity = p.clone();
            identity.calibration.applied = true;
            assert_eq!(base, full_dump(&identity, &lib), "{name}: identity");

            let mut reset = unapplied.clone();
            reset.calibration.applied = true;
            reset.calibration.reset_all();
            assert_eq!(base, full_dump(&reset, &lib), "{name}: reset");
        }
    }

    #[test]
    fn calibration_round_trips_through_project_json() {
        let mut p = Project::default();
        p.calibration.applied = true;
        p.calibration.factors.cd0_scale = 1.3;
        p.calibration.flight_log_source = Some(CalibrationSource {
            file_name: "log.csv".into(),
            date_utc: "2026-11-20".into(),
            kind: CalibrationKind::FlightLog,
        });
        let back = Project::from_json(&p.to_json().unwrap()).unwrap();
        assert_eq!(back.calibration, p.calibration);

        // Partial calibration objects (older or hand-edited files) fill in defaults.
        let partial = Project::from_json(
            r#"{"name":"x","calibration":{"applied":true,"factors":{"cd0_scale":1.2}}}"#,
        )
        .unwrap();
        assert!(partial.calibration.is_active());
        assert_eq!(partial.calibration.factors.cd0_scale, 1.2);
        assert_eq!(partial.calibration.factors.power_scale, 1.0);
    }

    #[test]
    fn sanitized_limits_factors_and_replaces_non_finite() {
        let f = CalibrationFactors {
            ct_scale: 100.0,
            thrust_scale: -3.0,
            fm_scale: f64::NAN,
            motor_eff_scale: f64::INFINITY,
            current_offset_a: -4.0,
            power_scale: 0.0,
            cd0_scale: 1e9,
            battery_capacity_scale: 1.1,
        }
        .sanitized();
        assert_eq!(f.ct_scale, RANGE_CT.1);
        assert_eq!(f.thrust_scale, RANGE_THRUST.0);
        assert_eq!(f.fm_scale, 1.0);
        assert_eq!(f.motor_eff_scale, 1.0);
        assert_eq!(f.current_offset_a, RANGE_CURRENT_OFFSET_A.0);
        assert_eq!(f.power_scale, RANGE_POWER.0);
        assert_eq!(f.cd0_scale, RANGE_CD0.1);
        assert_eq!(f.battery_capacity_scale, 1.1);
        assert_eq!(
            CalibrationFactors::default().sanitized(),
            CalibrationFactors::default()
        );
    }

    #[test]
    fn extreme_applied_factors_keep_results_finite() {
        let lib = Library::embedded();
        for (name, mut p) in invariant_projects() {
            p.calibration.applied = true;
            p.calibration.factors = CalibrationFactors {
                ct_scale: 1e9,
                thrust_scale: 1e-9,
                fm_scale: 1e9,
                motor_eff_scale: -1.0,
                current_offset_a: 1e9,
                power_scale: 1e9,
                cd0_scale: -5.0,
                battery_capacity_scale: 1e9,
            };
            let m = evaluate(&p, &lib);
            let snap = snapshot_from_model(&p, &m);
            for v in [
                snap.endurance_min,
                snap.cruise_power_w,
                snap.hover_throttle_pct,
                snap.max_thrust_n,
            ]
            .into_iter()
            .flatten()
            {
                assert!(v.is_finite(), "{name}: {snap:?}");
            }
        }
    }

    #[test]
    fn least_squares_helpers_reject_degenerate_input() {
        let nan = f64::NAN;
        // Empty, mismatched, single point, all-zero x, non-finite.
        assert!(fit_scale_through_origin(&[], &[], None).is_none());
        assert!(fit_scale_through_origin(&[1.0], &[1.0, 2.0], None).is_none());
        assert!(fit_scale_through_origin(&[0.0, 0.0], &[1.0, 2.0], None).is_none());
        assert!(fit_scale_through_origin(&[nan, nan], &[1.0, 2.0], None).is_none());
        assert!(fit_scale_through_origin(&[1.0, 2.0], &[1.0, 2.0], Some(&[0.0, -1.0])).is_none());
        assert_eq!(
            fit_scale_through_origin(&[2.0, nan], &[4.0, 1.0], None),
            Some(2.0)
        );
        assert!(fit_linear(&[], &[]).is_none());
        assert!(fit_linear(&[1.0], &[1.0]).is_none());
        assert!(fit_linear(&[3.0, 3.0, 3.0], &[1.0, 2.0, 3.0]).is_none());
        assert!(fit_linear(&[1.0, nan, nan], &[1.0, 2.0, 3.0]).is_none());
        let (a, b) = fit_linear(&[1.0, 2.0, 3.0], &[-1.0, -3.0, -5.0]).unwrap();
        assert!((a + 2.0).abs() < 1e-12 && (b - 1.0).abs() < 1e-12);
        assert!(compute_fit_stats(&[], &[], &[], None).is_none());
        assert!(compute_fit_stats(&[nan], &[1.0], &[1.0], None).is_none());
        let s = compute_fit_stats(&[2.0, 2.0], &[1.0, 1.0], &[2.0, 2.0], None).unwrap();
        assert_eq!(s.r2, 1.0);
        assert!(s.is_poor(), "two points are not enough to trust a fit");
    }

    #[test]
    fn civil_from_days_matches_known_dates() {
        let cases: [(i64, (i64, u32, u32)); 12] = [
            (0, (1970, 1, 1)),
            (-1, (1969, 12, 31)),
            (11_016, (2000, 2, 29)),
            (19_782, (2024, 2, 29)),
            (20_777, (2026, 11, 20)),
            (20_875, (2027, 2, 26)),
            (20_876, (2027, 2, 27)),
            (20_877, (2027, 2, 28)),
            (20_878, (2027, 3, 1)),
            (47_540, (2100, 2, 28)),
            (47_541, (2100, 3, 1)),
            (-719_468, (0, 3, 1)),
        ];
        for (days, ymd) in cases {
            assert_eq!(civil_from_days(days), ymd, "days = {days}");
        }
    }

    #[test]
    fn civil_from_days_agrees_with_day_by_day_calendar() {
        fn is_leap(y: i64) -> bool {
            (y % 4 == 0 && y % 100 != 0) || y % 400 == 0
        }
        fn month_len(y: i64, m: u32) -> u32 {
            match m {
                2 if is_leap(y) => 29,
                2 => 28,
                4 | 6 | 9 | 11 => 30,
                _ => 31,
            }
        }
        // Walk every day from 1900-01-01 to 2500-12-31 and compare.
        let mut ymd = (1900_i64, 1_u32, 1_u32);
        let start = -25_567_i64; // 1900-01-01
        let mut days = start;
        while ymd.0 <= 2500 {
            assert_eq!(civil_from_days(days), ymd, "days = {days}");
            days += 1;
            ymd.2 += 1;
            if ymd.2 > month_len(ymd.0, ymd.1) {
                ymd.2 = 1;
                ymd.1 += 1;
                if ymd.1 > 12 {
                    ymd.1 = 1;
                    ymd.0 += 1;
                }
            }
        }
    }

    #[test]
    fn current_date_string_has_iso_shape() {
        let d = current_date_utc();
        assert_eq!(d.len(), 10);
        assert_eq!(&d[4..5], "-");
        assert_eq!(&d[7..8], "-");
    }

    /// Fixed wing: a power calibration also moves the values derived from peak power (peak
    /// current, C-rate, motor suggestion and the current / installed-power checks).
    #[test]
    fn fixed_wing_calibration_updates_peak_current_and_checks() {
        let lib = Library::embedded();
        let p = Project::default();
        assert!(!p.drone_type.is_multirotor());
        let base = evaluate(&p, &lib);

        let mut q = p.clone();
        q.calibration.applied = true;
        q.calibration.factors.power_scale = 1.3;
        let m = evaluate(&q, &lib);
        let ratio = m.prop.i_peak / base.prop.i_peak;
        assert!((ratio - 1.3).abs() < 1e-9, "i_peak ratio {ratio}");
        assert!((m.prop.c_rate / base.prop.c_rate - 1.3).abs() < 1e-9);
        assert!((m.prop.p_motor_suggest / base.prop.p_motor_suggest - 1.3).abs() < 1e-9);
        // Peak current follows the calibrated static/design power, not the raw one.
        let peak_w = m.prop.i_peak * m.weight.pack_voltage;
        assert!(peak_w + 1e-9 >= m.prop.p_elec_static, "{peak_w}");

        // A standby current adds its power (and so its current) to the peak.
        let mut r = p.clone();
        r.calibration.applied = true;
        r.calibration.factors.current_offset_a = 2.0;
        let m = evaluate(&r, &lib);
        assert!(
            (m.prop.i_peak - base.prop.i_peak - 2.0).abs() < 1e-9,
            "{}",
            m.prop.i_peak
        );

        // Installed power that covers the model peak but not the calibrated one fails the check.
        let mut s = p.clone();
        s.p_max_elec = base.prop.i_peak * base.weight.pack_voltage * 1.05;
        let m_raw = evaluate(&s, &lib);
        assert!(m_raw.prop.installed_ok);
        s.calibration.applied = true;
        s.calibration.factors.power_scale = 1.3;
        let m = evaluate(&s, &lib);
        assert!(!m.prop.installed_ok);
    }

    #[test]
    fn applied_calibration_updates_key_predictions_and_resets_cleanly() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        let m_base = evaluate(&p, &lib);

        let mut cal = AppliedCalibration::default();
        cal.applied = true;
        cal.factors.thrust_scale = 0.85;
        cal.factors.power_scale = 1.25;
        cal.factors.battery_capacity_scale = 0.90;
        let cmp = compare_predictions(&p, &m_base, &lib, &cal);

        assert!(cmp.after.max_thrust_n.unwrap() < cmp.before.max_thrust_n.unwrap());
        assert!(cmp.after.hover_throttle_pct.unwrap() > cmp.before.hover_throttle_pct.unwrap());
        assert!(cmp.after.cruise_power_w.unwrap() > cmp.before.cruise_power_w.unwrap());
        assert!(cmp.after.endurance_min.unwrap() < cmp.before.endurance_min.unwrap());

        p.calibration = cal;
        p.calibration.reset_all();
        let m_reset = evaluate(&p, &lib);
        assert_eq!(
            m_base.mr.hover_endurance_min.to_bits(),
            m_reset.mr.hover_endurance_min.to_bits()
        );
    }
}
