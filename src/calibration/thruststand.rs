// SPDX-License-Identifier: AGPL-3.0-or-later
//! Thrust-stand calibration: fits propulsion model correction factors from measured CSV samples.

use super::{
    AppliedCalibration, CalibrationKind, CalibrationSource, FitStats, RANGE_CT,
    RANGE_CURRENT_OFFSET_A, RANGE_MOTOR_EFF, RANGE_THRUST, clamp_to, compute_fit_stats, fit_linear,
    fit_scale_through_origin,
};
use crate::calc::Model;
use crate::physics::constants::{CT_DEFAULT, RHO0};
use crate::physics::momentum;
use crate::project::Project;
use crate::thruststand::csv::Sample;

/// Per-sample before/after prediction comparison for a thrust-stand measurement row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThrustPointComparison {
    pub index: usize,
    pub throttle: Option<f64>,
    pub rpm: Option<f64>,
    pub measured_thrust_n: f64,
    pub pred_thrust_before_n: Option<f64>,
    pub pred_thrust_after_n: Option<f64>,
    pub measured_curr_a: Option<f64>,
    pub pred_curr_before_a: Option<f64>,
    pub pred_curr_after_a: Option<f64>,
    pub measured_power_w: Option<f64>,
    pub pred_power_before_w: Option<f64>,
    pub pred_power_after_w: Option<f64>,
}

impl ThrustPointComparison {
    pub fn thrust_error_before_n(&self) -> Option<f64> {
        self.pred_thrust_before_n
            .map(|p| p - self.measured_thrust_n)
    }

    pub fn thrust_error_after_n(&self) -> Option<f64> {
        self.pred_thrust_after_n.map(|p| p - self.measured_thrust_n)
    }

    pub fn power_error_before_w(&self) -> Option<f64> {
        match (self.pred_power_before_w, self.measured_power_w) {
            (Some(p), Some(m)) => Some(p - m),
            _ => None,
        }
    }

    pub fn power_error_after_w(&self) -> Option<f64> {
        match (self.pred_power_after_w, self.measured_power_w) {
            (Some(p), Some(m)) => Some(p - m),
            _ => None,
        }
    }
}

/// Fitted thrust-stand calibration factors, fit quality, and point-by-point error breakdown.
#[derive(Clone, Debug, Default)]
pub struct ThrustStandFit {
    /// Fitted thrust coefficient ratio (`CT_measured / CT_model`) when RPM is available.
    pub ct_scale: Option<f64>,
    pub ct_measured: Option<f64>,
    pub ct_stats: Option<FitStats>,
    /// Fitted static thrust scale at throttle (`T_meas / T_model(throttle)`).
    /// Falls back to `ct_scale` if throttle is absent and RPM is present, or `1.0`.
    pub thrust_scale: f64,
    pub thrust_stats: Option<FitStats>,
    /// Fitted motor/ESC efficiency scale factor (`1 / slope` of `I_meas` vs `I_model`).
    pub motor_eff_scale: f64,
    /// Fitted per-motor quiescent/idle current offset [A].
    pub current_offset_a: f64,
    pub current_stats: Option<FitStats>,
    pub power_stats: Option<FitStats>,
    pub points: Vec<ThrustPointComparison>,
    pub n_samples: usize,
    pub can_apply: bool,
    /// True when at least one fitted factor was limited to its plausible range.
    pub clamped: bool,
}

impl ThrustStandFit {
    /// True when any of the fits behind the suggested factors explains the data poorly.
    pub fn is_poor(&self) -> bool {
        let poor = |s: Option<FitStats>| s.is_some_and(|s| s.is_poor());
        (self.ct_scale.is_some() && poor(self.ct_stats))
            || poor(self.thrust_stats)
            || poor(self.power_stats.or(self.current_stats))
    }
}

fn d_prop_for(p: &Project) -> f64 {
    if p.drone_type.is_multirotor() {
        p.mr_d_prop
    } else {
        p.d_prop
    }
}

fn t_max_motor_for(p: &Project, m: &Model) -> f64 {
    if p.drone_type.is_multirotor() {
        if p.mr_t_max_motor > 0.0 {
            p.mr_t_max_motor
        } else {
            2.0 * m.mr.t_hover_motor
        }
    } else {
        m.prop.t_static
    }
}

/// Fits thrust-stand correction factors against the app's baseline propulsion model.
pub fn fit_thrust_stand(samples: &[Sample], p: &Project, m: &Model) -> ThrustStandFit {
    let rho = if m.atmo.rho > 0.1 { m.atmo.rho } else { RHO0 };
    let d_prop = d_prop_for(p).max(1e-3);
    let d4 = d_prop * d_prop * d_prop * d_prop;
    let a_disk = momentum::disk_area(0.5 * d_prop);
    let fm = p.fm.clamp(0.1, 1.0);
    let eta_el = (p.eta_mot * p.eta_esc).clamp(0.05, 1.0);
    let t_max_ref = t_max_motor_for(p, m).max(1e-6);
    let v_nom = m.weight.pack_voltage.max(1.0);

    // 1. Fit Ct scale from (RPM, thrust)
    let mut rpm_t_model = Vec::new();
    let mut rpm_t_meas = Vec::new();
    for s in samples {
        if let Some(rpm) = s.rpm.filter(|r| r.is_finite() && *r > 10.0) {
            if s.thrust_n.is_finite() && s.thrust_n >= 0.0 {
                let n = rpm / 60.0;
                let t_mod = CT_DEFAULT * rho * n * n * d4;
                if t_mod > 1e-9 {
                    rpm_t_model.push(t_mod);
                    rpm_t_meas.push(s.thrust_n);
                }
            }
        }
    }
    let mut clamped = false;
    let mut limit = |v: f64, range: (f64, f64)| {
        let (c, was) = clamp_to(v, range);
        clamped |= was;
        c
    };
    let ct_scale = if rpm_t_model.len() >= 2 {
        fit_scale_through_origin(&rpm_t_model, &rpm_t_meas, None)
            .filter(|s| s.is_finite() && *s > 0.05 && *s < 10.0)
            .map(|s| limit(s, RANGE_CT))
    } else {
        None
    };

    // 2. Fit throttle thrust scale from (throttle, thrust)
    let mut thr_t_model = Vec::new();
    let mut thr_t_meas = Vec::new();
    for s in samples {
        if let Some(thr) = s.throttle.filter(|t| t.is_finite() && *t > 0.02) {
            if s.thrust_n.is_finite() && s.thrust_n > 0.01 {
                let t_mod = t_max_ref * thr * thr;
                if t_mod > 1e-9 {
                    thr_t_model.push(t_mod);
                    thr_t_meas.push(s.thrust_n);
                }
            }
        }
    }
    let thrust_scale_thr = if thr_t_model.len() >= 2 {
        fit_scale_through_origin(&thr_t_model, &thr_t_meas, None)
            .filter(|s| s.is_finite() && *s > 0.05 && *s < 10.0)
            .map(|s| limit(s, RANGE_THRUST))
    } else {
        None
    };

    let thrust_scale = limit(thrust_scale_thr.or(ct_scale).unwrap_or(1.0), RANGE_THRUST);

    // 3. Fit motor/propulsion efficiency scale and current offset from I_meas = (1/eff)*I_model + I_off
    let model_current = |thrust_n: f64, volt: f64| -> f64 {
        let p_ideal = momentum::ideal_power_hover(thrust_n.max(0.0), rho, a_disk);
        let p_elec = p_ideal / (fm * eta_el);
        p_elec / volt.max(0.5)
    };

    let mut i_mod_vec = Vec::new();
    let mut i_meas_vec = Vec::new();
    for s in samples {
        if let Some(curr) = s.curr.filter(|c| c.is_finite() && *c >= 0.0) {
            if s.thrust_n.is_finite() && s.thrust_n >= 0.0 {
                let v = s
                    .volt
                    .filter(|v| v.is_finite() && *v > 1.0)
                    .unwrap_or(v_nom);
                i_mod_vec.push(model_current(s.thrust_n, v));
                i_meas_vec.push(curr);
            }
        }
    }

    let (motor_eff_scale, current_offset_a, power_fitted) = if i_mod_vec.len() >= 3 {
        if let Some((slope, intercept)) = fit_linear(&i_mod_vec, &i_meas_vec) {
            if slope > 0.05 && slope < 10.0 && intercept >= 0.0 {
                (1.0 / slope, intercept, true)
            } else if let Some(s) = fit_scale_through_origin(&i_mod_vec, &i_meas_vec, None)
                .filter(|s| *s > 0.05 && *s < 10.0)
            {
                (1.0 / s, 0.0, true)
            } else {
                (1.0, 0.0, false)
            }
        } else {
            (1.0, 0.0, false)
        }
    } else if i_mod_vec.len() >= 2 {
        if let Some(s) = fit_scale_through_origin(&i_mod_vec, &i_meas_vec, None)
            .filter(|s| *s > 0.05 && *s < 10.0)
        {
            (1.0 / s, 0.0, true)
        } else {
            (1.0, 0.0, false)
        }
    } else {
        (1.0, 0.0, false)
    };

    let (motor_eff_scale, current_offset_a) = if power_fitted {
        (
            limit(motor_eff_scale, RANGE_MOTOR_EFF),
            limit(current_offset_a, RANGE_CURRENT_OFFSET_A),
        )
    } else {
        (motor_eff_scale, current_offset_a)
    };

    // 4. Build per-point comparisons and compute R² & RMS before/after
    let mut points = Vec::with_capacity(samples.len());
    let mut ct_meas_all = Vec::new();
    let mut ct_before_all = Vec::new();
    let mut ct_after_all = Vec::new();

    let mut thr_meas_all = Vec::new();
    let mut thr_before_all = Vec::new();
    let mut thr_after_all = Vec::new();

    let mut i_meas_all = Vec::new();
    let mut i_before_all = Vec::new();
    let mut i_after_all = Vec::new();

    let mut p_meas_all = Vec::new();
    let mut p_before_all = Vec::new();
    let mut p_after_all = Vec::new();

    for (index, s) in samples.iter().enumerate() {
        let pred_rpm = s.rpm.filter(|r| r.is_finite() && *r > 10.0).map(|rpm| {
            let n = rpm / 60.0;
            CT_DEFAULT * rho * n * n * d4
        });
        let pred_thr = s
            .throttle
            .filter(|t| t.is_finite() && *t >= 0.0)
            .map(|thr| t_max_ref * thr * thr);

        if let (Some(pb), Some(cs)) = (pred_rpm, ct_scale) {
            if s.thrust_n.is_finite() {
                ct_meas_all.push(s.thrust_n);
                ct_before_all.push(pb);
                ct_after_all.push(pb * cs);
            }
        }

        let (pred_thrust_before_n, pred_thrust_after_n) =
            if let (Some(pb), Some(ts)) = (pred_thr, thrust_scale_thr) {
                (Some(pb), Some(pb * ts))
            } else if let (Some(pb), Some(cs)) = (pred_rpm, ct_scale) {
                (Some(pb), Some(pb * cs))
            } else {
                (None, None)
            };

        if let (Some(pb), Some(pa)) = (pred_thrust_before_n, pred_thrust_after_n) {
            if s.thrust_n.is_finite() {
                thr_meas_all.push(s.thrust_n);
                thr_before_all.push(pb);
                thr_after_all.push(pa);
            }
        }

        let (pred_curr_before_a, pred_curr_after_a, pred_power_before_w, pred_power_after_w) =
            if let Some(curr) = s.curr.filter(|c| c.is_finite() && *c >= 0.0) {
                if s.thrust_n.is_finite() && s.thrust_n >= 0.0 && power_fitted {
                    let v = s
                        .volt
                        .filter(|v| v.is_finite() && *v > 1.0)
                        .unwrap_or(v_nom);
                    let ib = model_current(s.thrust_n, v);
                    let ia = ib / motor_eff_scale + current_offset_a;
                    i_meas_all.push(curr);
                    i_before_all.push(ib);
                    i_after_all.push(ia);
                    if let Some(v_meas) = s.volt.filter(|v| v.is_finite() && *v > 0.0) {
                        let pm = v_meas * curr;
                        let pb = v_meas * ib;
                        let pa = v_meas * ia;
                        p_meas_all.push(pm);
                        p_before_all.push(pb);
                        p_after_all.push(pa);
                        (Some(ib), Some(ia), Some(pb), Some(pa))
                    } else {
                        (Some(ib), Some(ia), None, None)
                    }
                } else {
                    (None, None, None, None)
                }
            } else {
                (None, None, None, None)
            };

        points.push(ThrustPointComparison {
            index,
            throttle: s.throttle,
            rpm: s.rpm,
            measured_thrust_n: s.thrust_n,
            pred_thrust_before_n,
            pred_thrust_after_n,
            measured_curr_a: s.curr,
            pred_curr_before_a,
            pred_curr_after_a,
            measured_power_w: s.power_w(),
            pred_power_before_w,
            pred_power_after_w,
        });
    }

    let ct_stats = compute_fit_stats(&ct_meas_all, &ct_before_all, &ct_after_all, None);
    let thrust_stats = compute_fit_stats(&thr_meas_all, &thr_before_all, &thr_after_all, None);
    let current_stats = compute_fit_stats(&i_meas_all, &i_before_all, &i_after_all, None);
    let power_stats = compute_fit_stats(&p_meas_all, &p_before_all, &p_after_all, None);
    let can_apply = ct_scale.is_some() || thrust_scale_thr.is_some() || power_fitted;

    ThrustStandFit {
        ct_scale,
        ct_measured: ct_scale.map(|s| s * CT_DEFAULT),
        ct_stats,
        thrust_scale,
        thrust_stats,
        motor_eff_scale,
        current_offset_a,
        current_stats,
        power_stats,
        points,
        n_samples: samples.len(),
        can_apply,
        clamped,
    }
}

/// Writes fitted thrust-stand factors and provenance into an [`AppliedCalibration`].
pub fn apply_thrust_stand_fit(
    cal: &mut AppliedCalibration,
    fit: &ThrustStandFit,
    file_name: &str,
    date_utc: &str,
) {
    if let Some(cs) = fit.ct_scale {
        cal.factors.ct_scale = cs;
    }
    cal.factors.thrust_scale = fit.thrust_scale;
    cal.factors.motor_eff_scale = fit.motor_eff_scale;
    cal.factors.current_offset_a = fit.current_offset_a;
    cal.applied = true;
    cal.thrust_stand_source = Some(CalibrationSource {
        file_name: file_name.to_string(),
        date_utc: date_utc.to_string(),
        kind: CalibrationKind::ThrustStand,
    });
}

/// Resets only the thrust-stand factors, preserving flight-log calibration if present.
pub fn reset_thrust_stand(cal: &mut AppliedCalibration) {
    cal.factors.ct_scale = 1.0;
    cal.factors.thrust_scale = 1.0;
    cal.factors.fm_scale = 1.0;
    cal.factors.motor_eff_scale = 1.0;
    cal.factors.current_offset_a = 0.0;
    cal.thrust_stand_source = None;
    if cal.flight_log_source.is_none() {
        cal.applied = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::project::DroneType;

    fn synthetic_thrust_stand_samples(
        p: &Project,
        m: &Model,
        true_ct_scale: f64,
        true_thrust_scale: f64,
        true_eff_scale: f64,
        true_i_offset: f64,
        noise_frac: f64,
    ) -> Vec<Sample> {
        let rho = m.atmo.rho;
        let d_prop = d_prop_for(p);
        let d4 = d_prop * d_prop * d_prop * d_prop;
        let a_disk = momentum::disk_area(0.5 * d_prop);
        let t_max = t_max_motor_for(p, m);
        let fm = p.fm;
        let eta_el = p.eta_mot * p.eta_esc;

        (0..=10)
            .map(|k| {
                let thr = k as f64 * 0.1;
                let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
                let jitter = 1.0 + sign * noise_frac;
                let thrust_clean = true_thrust_scale * t_max * thr * thr;
                let thrust_n = if k == 0 { 0.0 } else { thrust_clean * jitter };
                let rpm = if k == 0 {
                    0.0
                } else {
                    let n = (thrust_n / (true_ct_scale * CT_DEFAULT * rho * d4)).sqrt();
                    n * 60.0
                };
                let volt = 16.0 - 0.15 * k as f64;
                let p_ideal = momentum::ideal_power_hover(thrust_n, rho, a_disk);
                let curr_clean = p_ideal / (fm * eta_el * true_eff_scale) / volt + true_i_offset;
                let curr = if k == 0 {
                    true_i_offset
                } else {
                    curr_clean * (1.0 - sign * noise_frac * 0.5)
                };
                Sample {
                    thrust_n,
                    rpm: Some(rpm),
                    volt: Some(volt),
                    curr: Some(curr),
                    throttle: Some(thr),
                }
            })
            .collect()
    }

    #[test]
    fn recovers_known_synthetic_factors_within_two_percent() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        let m = evaluate(&p, &lib);

        let true_ct = 1.18;
        let true_thrust = 0.87;
        let true_eff = 0.84;
        let true_ioff = 0.42;

        // Noiseless synthetic data: exact recovery
        let clean =
            synthetic_thrust_stand_samples(&p, &m, true_ct, true_thrust, true_eff, true_ioff, 0.0);
        let fit_clean = fit_thrust_stand(&clean, &p, &m);
        assert!(fit_clean.can_apply);
        assert!((fit_clean.ct_scale.unwrap() - true_ct).abs() / true_ct < 1e-6);
        assert!((fit_clean.thrust_scale - true_thrust).abs() / true_thrust < 1e-6);
        assert!((fit_clean.motor_eff_scale - true_eff).abs() / true_eff < 1e-6);
        assert!((fit_clean.current_offset_a - true_ioff).abs() < 1e-6);
        assert!(fit_clean.thrust_stats.unwrap().r2 > 0.99999);
        assert!(fit_clean.power_stats.unwrap().r2 > 0.99999);
        assert!(fit_clean.power_stats.unwrap().rms_after < 1e-6);

        // Noisy synthetic data: recovered within 2 % and RMS drops sharply
        let noisy = synthetic_thrust_stand_samples(
            &p,
            &m,
            true_ct,
            true_thrust,
            true_eff,
            true_ioff,
            0.008,
        );
        let fit_noisy = fit_thrust_stand(&noisy, &p, &m);
        assert!(
            (fit_noisy.ct_scale.unwrap() - true_ct).abs() / true_ct < 0.02,
            "ct_scale={:?}",
            fit_noisy.ct_scale
        );
        assert!(
            (fit_noisy.thrust_scale - true_thrust).abs() / true_thrust < 0.02,
            "thrust_scale={}",
            fit_noisy.thrust_scale
        );
        assert!(
            (fit_noisy.motor_eff_scale - true_eff).abs() / true_eff < 0.02,
            "motor_eff_scale={}",
            fit_noisy.motor_eff_scale
        );
        assert!(
            (fit_noisy.current_offset_a - true_ioff).abs() < 0.05,
            "current_offset_a={}",
            fit_noisy.current_offset_a
        );
        let ps = fit_noisy.power_stats.unwrap();
        assert!(ps.rms_after < ps.rms_before);
        let ts = fit_noisy.thrust_stats.unwrap();
        assert!(ts.rms_after < ts.rms_before);
    }

    fn assert_finite_fit(fit: &ThrustStandFit) {
        assert!(fit.thrust_scale.is_finite() && fit.thrust_scale > 0.0);
        assert!(fit.motor_eff_scale.is_finite() && fit.motor_eff_scale > 0.0);
        assert!(fit.current_offset_a.is_finite());
        assert!(fit.ct_scale.is_none_or(|c| c.is_finite() && c > 0.0));
    }

    #[test]
    fn degenerate_samples_never_produce_factors() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        let m = evaluate(&p, &lib);
        let s = |thrust_n: f64, thr: Option<f64>, rpm: Option<f64>, curr: Option<f64>| Sample {
            thrust_n,
            rpm,
            volt: Some(16.0),
            curr,
            throttle: thr,
        };
        let nan = f64::NAN;
        let cases: Vec<Vec<Sample>> = vec![
            vec![],
            vec![s(5.0, Some(0.5), Some(8000.0), Some(3.0))],
            vec![s(nan, Some(nan), Some(nan), Some(nan)); 5],
            vec![s(-2.0, Some(-0.5), Some(-100.0), Some(-1.0)); 5],
            vec![s(0.0, Some(0.0), Some(0.0), Some(0.0)); 5],
            vec![
                s(
                    f64::INFINITY,
                    Some(0.5),
                    Some(f64::INFINITY),
                    Some(f64::INFINITY)
                );
                5
            ],
        ];
        for (k, samples) in cases.iter().enumerate() {
            let fit = fit_thrust_stand(samples, &p, &m);
            assert!(!fit.can_apply, "case {k}");
            assert_finite_fit(&fit);
        }
        // Constant throttle: the throttle fit still has a scale, the linear current fit is
        // degenerate (constant model current) and falls back without NaN.
        let constant = vec![s(4.0, Some(0.5), None, Some(3.0)); 6];
        let fit = fit_thrust_stand(&constant, &p, &m);
        assert_finite_fit(&fit);
    }

    #[test]
    fn implausible_measurements_are_clamped_and_flagged() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        let m = evaluate(&p, &lib);
        // Thrust 3x the model and a large negative current intercept.
        let mut samples = synthetic_thrust_stand_samples(&p, &m, 1.0, 3.0, 1.0, 0.0, 0.0);
        for s in &mut samples {
            if let Some(c) = s.curr.as_mut() {
                *c = (*c - 2.0).max(0.0);
            }
        }
        let fit = fit_thrust_stand(&samples, &p, &m);
        assert!(fit.can_apply);
        assert!(fit.clamped);
        assert_eq!(fit.thrust_scale, super::super::RANGE_THRUST.1);
        assert!(fit.current_offset_a >= 0.0);
        assert_finite_fit(&fit);
    }

    #[test]
    fn refit_after_apply_reproduces_the_same_factors() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        let m = evaluate(&p, &lib);
        let samples = synthetic_thrust_stand_samples(&p, &m, 1.18, 0.87, 0.84, 0.42, 0.0);
        let fit1 = fit_thrust_stand(&samples, &p, &m);
        apply_thrust_stand_fit(&mut p.calibration, &fit1, "bench.csv", "2026-11-20");

        let p_base = super::super::baseline_for_thrust_stand(&p);
        assert!(!p_base.calibration.is_active());
        let m_base = evaluate(&p_base, &lib);
        let fit2 = fit_thrust_stand(&samples, &p_base, &m_base);
        assert!((fit2.thrust_scale - fit1.thrust_scale).abs() < 1e-12);
        assert!((fit2.motor_eff_scale - fit1.motor_eff_scale).abs() < 1e-12);
        assert!((fit2.current_offset_a - fit1.current_offset_a).abs() < 1e-12);
    }

    #[test]
    fn apply_and_reset_preserves_flight_log_provenance() {
        let mut cal = AppliedCalibration::default();
        cal.factors.cd0_scale = 1.25;
        cal.flight_log_source = Some(CalibrationSource {
            file_name: "flight.csv".into(),
            date_utc: "2026-11-20".into(),
            kind: CalibrationKind::FlightLog,
        });
        let fit = ThrustStandFit {
            ct_scale: Some(1.1),
            thrust_scale: 0.95,
            motor_eff_scale: 0.9,
            current_offset_a: 0.25,
            can_apply: true,
            ..Default::default()
        };
        apply_thrust_stand_fit(&mut cal, &fit, "bench.csv", "2026-11-20");
        assert!(cal.is_active());
        assert_eq!(cal.factors.cd0_scale, 1.25);
        assert_eq!(cal.factors.thrust_scale, 0.95);

        reset_thrust_stand(&mut cal);
        assert!(cal.is_active()); // flight log still active
        assert_eq!(cal.factors.thrust_scale, 1.0);
        assert_eq!(cal.factors.cd0_scale, 1.25);
    }
}
