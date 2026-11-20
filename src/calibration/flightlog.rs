// SPDX-License-Identifier: AGPL-3.0-or-later
//! Flight-log calibration: fits steady-flight power scale, fixed-wing CD0 scale,
//! and usable battery capacity factor from imported flight logs.

use super::{
    AppliedCalibration, CalibrationKind, CalibrationSource, FitStats, RANGE_BATTERY, RANGE_CD0,
    RANGE_POWER, clamp_to, compute_fit_stats, fit_scale_through_origin,
};
use crate::calc::{Model, aero, multirotor, performance};
use crate::flightlog::csv::Log;
use crate::flightlog::segments::{self, Analysis, SegKind};
use crate::project::Project;

/// Compact summary of battery discharge extracted from a [`Log`] without keeping all samples.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BatteryDischargeSummary {
    pub has_power: bool,
    pub used_wh: f64,
    pub v_oc_start: f64,
    pub v_oc_end: f64,
}

/// Before/after prediction comparison for one steady-state flight segment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegmentComparison {
    pub kind: SegKind,
    pub t0: f64,
    pub t1: f64,
    pub duration_s: f64,
    pub speed_ms: f64,
    pub measured_power_w: f64,
    pub pred_power_before_w: f64,
    pub pred_power_after_w: f64,
}

impl SegmentComparison {
    pub fn error_before_w(&self) -> f64 {
        self.pred_power_before_w - self.measured_power_w
    }

    pub fn error_after_w(&self) -> f64 {
        self.pred_power_after_w - self.measured_power_w
    }
}

/// Fitted flight-log calibration factors, fit quality, and per-segment comparisons.
#[derive(Clone, Debug, Default)]
pub struct FlightLogFit {
    /// Duration-weighted scale factor (`P_measured / P_model`) across steady segments.
    pub power_scale: Option<f64>,
    pub power_stats: Option<FitStats>,
    /// Fixed-wing zero-lift drag scale (`CD0_measured / CD0_model`) from cruise segments.
    pub cd0_scale: Option<f64>,
    pub cd0_before: Option<f64>,
    pub cd0_after: Option<f64>,
    /// Estimated usable battery capacity multiplier (`E_usable_est / E_usable_design`).
    pub battery_capacity_scale: Option<f64>,
    pub used_wh: f64,
    pub design_usable_wh: f64,
    pub estimated_usable_wh: Option<f64>,
    pub ocv_drop_v: Option<f64>,
    pub segments: Vec<SegmentComparison>,
    pub n_segments: usize,
    pub can_apply: bool,
    /// True when at least one fitted factor was limited to its plausible range.
    pub clamped: bool,
}

impl FlightLogFit {
    /// True when the steady-segment power fit explains the measurements poorly.
    pub fn is_poor(&self) -> bool {
        self.power_stats.is_some_and(|s| s.is_poor())
    }
}

/// Idle-current power [W] per motor already contained in the baseline model when a
/// thrust-stand calibration with a current offset is active.
fn offset_power_per_motor_w(p: &Project, m: &Model) -> f64 {
    if p.calibration.is_active() {
        p.calibration.factors.sanitized().current_offset_a * m.weight.pack_voltage
    } else {
        0.0
    }
}

/// Extracts start/end IR-compensated open-circuit voltage and energy drawn from a [`Log`].
pub fn summarize_battery(log: &Log, analysis: &Analysis) -> BatteryDischargeSummary {
    if !log.has_power() || log.len() < 4 {
        return BatteryDischargeSummary::default();
    }
    let r_ohm = analysis.resistance.map(|r| r.r_ohm).unwrap_or(0.0);
    let win = (log.len() / 20).clamp(1, 10);
    let mut start_vals = Vec::with_capacity(win);
    let mut end_vals = Vec::with_capacity(win);
    for k in 0..log.len() {
        let v = log.v_at(k);
        let i = log.i_at(k);
        if v.is_finite() && i.is_finite() && v > 0.5 {
            let v_oc = v + r_ohm * i;
            if start_vals.len() < win {
                start_vals.push(v_oc);
            }
        }
    }
    for k in (0..log.len()).rev() {
        let v = log.v_at(k);
        let i = log.i_at(k);
        if v.is_finite() && i.is_finite() && v > 0.5 {
            let v_oc = v + r_ohm * i;
            if end_vals.len() < win {
                end_vals.push(v_oc);
            }
        }
    }
    if start_vals.is_empty() || end_vals.is_empty() {
        return BatteryDischargeSummary::default();
    }
    let v_oc_start = start_vals.iter().sum::<f64>() / start_vals.len() as f64;
    let v_oc_end = end_vals.iter().sum::<f64>() / end_vals.len() as f64;
    BatteryDischargeSummary {
        has_power: true,
        used_wh: analysis.overall.used_wh,
        v_oc_start,
        v_oc_end,
    }
}

fn baseline_segment_power(seg: &segments::Segment, p: &Project, m: &Model) -> Option<f64> {
    match seg.kind {
        SegKind::Hover if p.drone_type.is_multirotor() => {
            let pw = m.mr.p_total_hover;
            (pw.is_finite() && pw > 0.0).then_some(pw)
        }
        SegKind::Cruise if p.drone_type.is_fixed_wing() => {
            let v = if seg.mean_speed.is_finite() && seg.mean_speed > 1.0 {
                seg.mean_speed
            } else {
                m.perf_cr.v
            };
            let pw = performance::at_speed(v, &m.perf_in).p_total + offset_power_per_motor_w(p, m);
            (pw.is_finite() && pw > 0.0).then_some(pw)
        }
        SegKind::Cruise if p.drone_type.is_multirotor() => {
            let v = if seg.mean_speed.is_finite() && seg.mean_speed > 0.5 {
                seg.mean_speed
            } else {
                p.mr_v_cruise
            };
            let mut mr_in = m.mr_in.clone();
            mr_in.v_cruise = v;
            let pw = multirotor::evaluate_multirotor(&mr_in).p_total_cruise
                + m.mr.n_motors.max(1) as f64 * offset_power_per_motor_w(p, m);
            (pw.is_finite() && pw > 0.0).then_some(pw)
        }
        _ => None,
    }
}

/// Convenience wrapper that analyzes `log` and fits calibration factors against `(p, m)`.
pub fn fit_flight_log(log: &Log, p: &Project, m: &Model) -> FlightLogFit {
    let analysis = segments::analyze(log);
    let batt = summarize_battery(log, &analysis);
    fit_flight_log_from_analysis(&analysis, Some(&batt), p, m)
}

/// Fits calibration factors from pre-computed flight-log [`Analysis`] and optional battery summary.
pub fn fit_flight_log_from_analysis(
    analysis: &Analysis,
    batt: Option<&BatteryDischargeSummary>,
    p: &Project,
    m: &Model,
) -> FlightLogFit {
    let mut seg_rows = Vec::new();
    let mut p_pred_vec = Vec::new();
    let mut p_meas_vec = Vec::new();
    let mut weights_vec = Vec::new();

    // For VTOL, lift hover segments inform `power_scale` while forward cruise segments inform `cd0_scale`.
    let mut hover_pred = Vec::new();
    let mut hover_meas = Vec::new();
    let mut hover_w = Vec::new();

    let mut cd0_model_vec = Vec::new();
    let mut cd0_meas_vec = Vec::new();
    let mut cd0_w_vec = Vec::new();

    let eta_pt = performance::eta_pt(&m.perf_in);

    for seg in &analysis.segments {
        let dur = seg.duration();
        if !(dur > 0.0 && seg.mean_p.is_finite() && seg.mean_p > 0.0) {
            continue;
        }
        let Some(p_pred) = baseline_segment_power(seg, p, m) else {
            continue;
        };
        seg_rows.push((*seg, p_pred));
        p_pred_vec.push(p_pred);
        p_meas_vec.push(seg.mean_p);
        weights_vec.push(dur);

        if seg.kind == SegKind::Hover && p.drone_type.is_multirotor() {
            hover_pred.push(p_pred);
            hover_meas.push(seg.mean_p);
            hover_w.push(dur);
        }

        if seg.kind == SegKind::Cruise
            && p.drone_type.is_fixed_wing()
            && m.aero.cd0 > 1e-6
            && m.weight.w > 0.0
            && m.atmo.rho > 0.1
            && eta_pt > 0.05
        {
            let v = if seg.mean_speed.is_finite() && seg.mean_speed > 1.0 {
                seg.mean_speed
            } else {
                m.perf_cr.v
            };
            let cl = aero::cl_for(m.ws, m.atmo.rho, v);
            let p_prop_elec =
                (seg.mean_p - m.perf_in.p_hotel - offset_power_per_motor_w(p, m)).max(0.0);
            let p_aero = p_prop_elec * eta_pt;
            let cd_meas = (p_aero / (m.weight.w * v)) * cl;
            let cd0_meas = cd_meas - m.aero.k * cl * cl;
            if cd0_meas.is_finite() && cd0_meas > 0.0 {
                cd0_model_vec.push(m.aero.cd0);
                cd0_meas_vec.push(cd0_meas);
                cd0_w_vec.push(dur);
            }
        }
    }

    let power_scale_source = if p.drone_type == crate::project::DroneType::VtolQuadplane {
        // For VTOL, power_scale applies to hover/lift propulsion.
        if !hover_pred.is_empty() {
            fit_scale_through_origin(&hover_pred, &hover_meas, Some(&hover_w))
        } else {
            None
        }
    } else if !p_pred_vec.is_empty() {
        fit_scale_through_origin(&p_pred_vec, &p_meas_vec, Some(&weights_vec))
    } else {
        None
    };

    let mut clamped = false;
    let mut limit = |v: f64, range: (f64, f64)| {
        let (c, was) = clamp_to(v, range);
        clamped |= was;
        c
    };
    let power_scale = power_scale_source
        .filter(|s| s.is_finite() && *s > 0.1 && *s < 5.0)
        .map(|s| limit(s, RANGE_POWER));

    let cd0_scale = if !cd0_model_vec.is_empty() {
        fit_scale_through_origin(&cd0_model_vec, &cd0_meas_vec, Some(&cd0_w_vec))
            .filter(|s| s.is_finite() && *s > 0.1 && *s < 5.0)
            .map(|s| limit(s, RANGE_CD0))
    } else {
        None
    };

    // Build per-segment before/after comparisons
    let mut perf_after = m.perf_in.clone();
    if let Some(cs) = cd0_scale {
        perf_after.cd0 *= cs;
    }

    let mut segments_out = Vec::with_capacity(seg_rows.len());
    let mut after_vec = Vec::with_capacity(seg_rows.len());
    for (seg, p_before) in &seg_rows {
        let p_after = match seg.kind {
            SegKind::Cruise if p.drone_type.is_fixed_wing() && cd0_scale.is_some() => {
                let v = if seg.mean_speed.is_finite() && seg.mean_speed > 1.0 {
                    seg.mean_speed
                } else {
                    m.perf_cr.v
                };
                performance::at_speed(v, &perf_after).p_total + offset_power_per_motor_w(p, m)
            }
            _ => p_before * power_scale.unwrap_or(1.0),
        };
        after_vec.push(p_after);
        segments_out.push(SegmentComparison {
            kind: seg.kind,
            t0: seg.t0,
            t1: seg.t1,
            duration_s: seg.duration(),
            speed_ms: seg.mean_speed,
            measured_power_w: seg.mean_p,
            pred_power_before_w: *p_before,
            pred_power_after_w: p_after,
        });
    }

    let power_stats = if !segments_out.is_empty() {
        compute_fit_stats(&p_meas_vec, &p_pred_vec, &after_vec, Some(&weights_vec))
    } else {
        None
    };

    // Battery usable capacity estimation from the OCV drop and the integrated Wh: the rested
    // pack voltages at the start and end of the log are mapped to states of charge on the
    // open-circuit voltage curve of the cell chemistry (`crate::physics::battery`); the share
    // of the usable OCV energy between them is the fraction of the usable energy that was used.
    let design_usable_wh = if p.drone_type == crate::project::DroneType::Multirotor {
        m.mr.e_usable_wh
    } else {
        performance::e_usable_j(&m.perf_in) / 3600.0
    };
    let mut used_wh = analysis.overall.used_wh;
    let mut estimated_usable_wh = None;
    let mut battery_capacity_scale = None;
    let mut ocv_drop_v = None;

    if let Some(b) = batt.filter(|b| b.has_power) {
        used_wh = b.used_wh;
        if b.used_wh > 0.0 && design_usable_wh > 0.0 {
            let pack = m.battery;
            let dod = p.dod.clamp(0.05, 1.0);
            let soc_start = pack.soc_at_ocv(b.v_oc_start);
            let soc_end = pack.soc_at_ocv(b.v_oc_end);
            let e_window = pack.usable_ocv_wh(dod);
            let e_used_ocv = pack.ocv_energy_wh(soc_end, soc_start);
            let dv = b.v_oc_start - b.v_oc_end;
            ocv_drop_v = Some(dv);
            if soc_start - soc_end >= 0.10 * dod
                && e_window > 0.0
                && b.used_wh >= 0.05 * design_usable_wh
            {
                let frac = (e_used_ocv / e_window).clamp(0.05, 1.5);
                let est = b.used_wh / frac;
                estimated_usable_wh = Some(est);
                battery_capacity_scale = Some(limit(est / design_usable_wh, RANGE_BATTERY));
            } else if b.used_wh > design_usable_wh {
                estimated_usable_wh = Some(b.used_wh);
                battery_capacity_scale = Some(limit(b.used_wh / design_usable_wh, RANGE_BATTERY));
            }
        }
    }

    let can_apply =
        power_scale.is_some() || cd0_scale.is_some() || battery_capacity_scale.is_some();

    FlightLogFit {
        power_scale,
        power_stats,
        cd0_scale,
        cd0_before: p.drone_type.is_fixed_wing().then_some(m.aero.cd0),
        cd0_after: cd0_scale.map(|s| m.aero.cd0 * s),
        battery_capacity_scale,
        used_wh,
        design_usable_wh,
        estimated_usable_wh,
        ocv_drop_v,
        n_segments: segments_out.len(),
        segments: segments_out,
        can_apply,
        clamped,
    }
}

/// Writes fitted flight-log factors and provenance into an [`AppliedCalibration`].
pub fn apply_flight_log_fit(
    cal: &mut AppliedCalibration,
    fit: &FlightLogFit,
    file_name: &str,
    date_utc: &str,
    is_fixed_wing: bool,
    is_multirotor: bool,
) {
    if is_fixed_wing {
        if let Some(cs) = fit.cd0_scale {
            cal.factors.cd0_scale = cs;
        }
        // Only apply power_scale if multirotor lift also exists (VTOL) or cd0_scale was not fitted.
        if is_multirotor || fit.cd0_scale.is_none() {
            if let Some(ps) = fit.power_scale {
                cal.factors.power_scale = ps;
            }
        } else {
            cal.factors.power_scale = 1.0;
        }
    } else if let Some(ps) = fit.power_scale {
        cal.factors.power_scale = ps;
    }

    if let Some(bs) = fit.battery_capacity_scale {
        cal.factors.battery_capacity_scale = bs;
    }
    cal.applied = true;
    cal.flight_log_source = Some(CalibrationSource {
        file_name: file_name.to_string(),
        date_utc: date_utc.to_string(),
        kind: CalibrationKind::FlightLog,
    });
}

/// Resets only the flight-log factors, preserving thrust-stand calibration if present.
pub fn reset_flight_log(cal: &mut AppliedCalibration) {
    cal.factors.power_scale = 1.0;
    cal.factors.cd0_scale = 1.0;
    cal.factors.battery_capacity_scale = 1.0;
    cal.flight_log_source = None;
    if cal.thrust_stand_source.is_none() {
        cal.applied = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::flightlog::segments::tests::synth;
    use crate::project::DroneType;

    #[test]
    fn recovers_multirotor_power_scale_and_battery_factor() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        let m = evaluate(&p, &lib);

        let true_power_scale = 1.22;
        let true_cap_scale = 0.80;
        let p_hover = m.mr.p_total_hover * true_power_scale;
        let p_cruise = m.mr.p_total_cruise * true_power_scale;

        // The real pack has `true_cap_scale` of the design capacity; its rested voltage
        // follows the OCV curve of the cell chemistry at the state of charge reached.
        let pack_true = crate::physics::battery::PackModel {
            capacity_ah: m.battery.capacity_ah * true_cap_scale,
            ..m.battery
        };
        let v_rest = |e_used: f64| {
            let (mut lo, mut hi) = (0.0, 1.0);
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if pack_true.ocv_energy_wh(mid, 1.0) > e_used {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            pack_true.ocv(0.5 * (lo + hi))
        };

        // 120 s hover + 180 s cruise at p.mr_v_cruise (~20% battery discharge)
        let mut log = synth(300.0, |t| {
            let (pw, gs) = if t < 120.0 {
                (p_hover, 0.05)
            } else {
                (p_cruise, p.mr_v_cruise)
            };
            let e_used = if t < 120.0 {
                p_hover * t / 3600.0
            } else {
                (p_hover * 120.0 + p_cruise * (t - 120.0)) / 3600.0
            };
            let v = v_rest(e_used);
            (v, pw / v, gs, 25.0)
        });
        // Add airspeed matching cruise speed for cruise detection
        log.asp = log.gs.clone();

        let fit = fit_flight_log(&log, &p, &m);
        assert!(fit.can_apply);
        let ps = fit.power_scale.expect("power_scale");
        assert!(
            (ps - true_power_scale).abs() / true_power_scale < 0.02,
            "ps={ps} vs {true_power_scale}"
        );
        let bs = fit.battery_capacity_scale.expect("battery_capacity_scale");
        assert!(
            (bs - true_cap_scale).abs() / true_cap_scale < 0.02,
            "bs={bs} vs {true_cap_scale}"
        );
        let stats = fit.power_stats.unwrap();
        assert!(stats.rms_after < 5.0, "rms_after={}", stats.rms_after);
        assert!(stats.rms_after < stats.rms_before);
    }

    #[test]
    fn recovers_fixed_wing_cd0_scale_within_two_percent() {
        let lib = Library::embedded();
        let p = Project::default();
        let m = evaluate(&p, &lib);

        let true_cd0_scale = 1.35;
        let mut perf_true = m.perf_in.clone();
        perf_true.cd0 *= true_cd0_scale;
        let p1 = performance::at_speed(16.0, &perf_true).p_total;
        let p2 = performance::at_speed(20.0, &perf_true).p_total;

        // 0..30s at 16 m/s, 30..35s accel, 35..65s at 20 m/s
        let mut log = synth(65.0, |t| {
            let (pw, v) = if t < 30.0 {
                (p1, 16.0)
            } else if t < 35.0 {
                (0.5 * (p1 + p2), 16.0 + (t - 30.0) * 0.8)
            } else {
                (p2, 20.0)
            };
            (14.8, pw / 14.8, v, 50.0)
        });
        log.asp = log.gs.clone();

        let fit = fit_flight_log(&log, &p, &m);
        assert!(fit.can_apply);
        let cs = fit.cd0_scale.expect("cd0_scale");
        assert!(
            (cs - true_cd0_scale).abs() / true_cd0_scale < 0.02,
            "cd0_scale={cs} vs {true_cd0_scale}"
        );
        let stats = fit.power_stats.unwrap();
        assert!(stats.rms_after < 2.0, "rms_after={}", stats.rms_after);
        assert!(stats.rms_after < stats.rms_before * 0.2);
    }

    #[test]
    fn empty_and_degenerate_logs_yield_no_factors() {
        let lib = Library::embedded();
        for dt in DroneType::ALL {
            let mut p = Project::default();
            p.set_drone_type(dt);
            let m = evaluate(&p, &lib);
            let fit = fit_flight_log(&Log::default(), &p, &m);
            assert!(!fit.can_apply, "{dt:?}");
            let one = synth(0.0, |_| (14.8, 10.0, 0.0, 10.0));
            assert!(!fit_flight_log(&one, &p, &m).can_apply, "{dt:?}");
            let nan = synth(30.0, |_| (f64::NAN, f64::NAN, f64::NAN, f64::NAN));
            let fit = fit_flight_log(&nan, &p, &m);
            assert!(!fit.can_apply, "{dt:?}");
            let neg = synth(30.0, |_| (-14.8, -10.0, -3.0, -10.0));
            let fit = fit_flight_log(&neg, &p, &m);
            assert!(fit.power_scale.is_none_or(|s| s.is_finite()), "{dt:?}");
            assert!(fit.battery_capacity_scale.is_none(), "{dt:?}");
        }
    }

    #[test]
    fn refit_after_apply_reproduces_the_same_power_scale() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        p.calibration.applied = true;
        p.calibration.factors.current_offset_a = 0.5;
        p.calibration.thrust_stand_source = Some(CalibrationSource::default());
        let m = evaluate(&p, &lib);
        let p_hover = m.mr.p_total_hover * 1.2;
        let mut log = synth(120.0, |_| (14.8, p_hover / 14.8, 0.05, 20.0));
        log.asp = log.gs.clone();
        let fit1 = fit_flight_log(&log, &p, &m);
        let ps1 = fit1.power_scale.expect("power_scale");
        assert!((ps1 - 1.2).abs() < 0.01, "ps1={ps1}");
        apply_flight_log_fit(
            &mut p.calibration,
            &fit1,
            "f.csv",
            "2026-11-20",
            false,
            true,
        );

        let p_base = super::super::baseline_for_flight_log(&p);
        assert!(p_base.calibration.is_active(), "thrust-stand part stays");
        assert_eq!(p_base.calibration.factors.power_scale, 1.0);
        let m_base = evaluate(&p_base, &lib);
        let ps2 = fit_flight_log(&log, &p_base, &m_base).power_scale.unwrap();
        assert!((ps2 - ps1).abs() < 1e-12);
    }

    #[test]
    fn short_flat_flight_does_not_fabricate_battery_scale() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        let m = evaluate(&p, &lib);

        let mut log = synth(20.0, |_| (14.8, 10.0, 0.1, 15.0));
        log.asp = log.gs.clone();
        let fit = fit_flight_log(&log, &p, &m);
        assert!(fit.battery_capacity_scale.is_none());
    }
}
