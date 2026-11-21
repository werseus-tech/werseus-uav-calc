// SPDX-License-Identifier: AGPL-3.0-or-later
//! Maximum out-and-back mission radius in a steady wind (wind triangle).
//!
//! The aircraft flies out along a straight track and back along the same track at a constant
//! airspeed `V`, for the battery time `T` at that airspeed. A steady wind of speed `W` blows
//! from the direction `theta`, measured from the outbound track (0 deg = headwind on the way
//! out, 90 deg = crosswind, 180 deg = tailwind on the way out). With the crosswind component
//! `Wc = W sin(theta)` and the along-track component `Wa = W cos(theta)` (against the
//! outbound leg), the aircraft crabs into the crosswind and its ground speeds are
//!
//! ```text
//! V' = sqrt(V^2 - Wc^2)       G_out = V' - Wa       G_back = V' + Wa
//! ```
//!
//! The radius `R` follows from `R / G_out + R / G_back = T`:
//!
//! ```text
//! R = T G_out G_back / (G_out + G_back) = T (V'^2 - Wa^2) / (2 V')
//! ```
//!
//! In still air this is `T V / 2`, half the still-air range. Any wind shortens the radius;
//! along-track wind costs more than the same crosswind. When `W >= V` in the relevant
//! direction the aircraft cannot return and the radius is zero. Climb, descent, turns and
//! a reserve are not included (the depth of discharge is the reserve).
//!
//! Reference: the wind triangle and the radius-of-action relation are standard flight-planning
//! material (e.g. FAA, *Pilot's Handbook of Aeronautical Knowledge*, FAA-H-8083-25, ch. 16
//! "Navigation", wind triangle).

use super::Model;
use super::performance;
use crate::project::{DroneType, Project};

/// Radius [m] of an out-and-back flight at airspeed `v_air` [m/s] for battery time `t_s` [s]
/// in a wind of `wind_ms` [m/s] from `wind_from_deg` relative to the outbound track.
pub fn out_and_back_radius(v_air: f64, t_s: f64, wind_ms: f64, wind_from_deg: f64) -> f64 {
    if !(v_air.is_finite() && v_air > 0.0 && t_s.is_finite() && t_s > 0.0) {
        return 0.0;
    }
    let w = if wind_ms.is_finite() {
        wind_ms.max(0.0)
    } else {
        0.0
    };
    let th = if wind_from_deg.is_finite() {
        wind_from_deg.to_radians()
    } else {
        0.0
    };
    let (wc, wa) = (w * th.sin(), w * th.cos());
    let vp_sq = v_air * v_air - wc * wc;
    if vp_sq <= 0.0 {
        return 0.0;
    }
    let vp = vp_sq.sqrt();
    if vp <= wa.abs() {
        return 0.0;
    }
    t_s * (vp_sq - wa * wa) / (2.0 * vp)
}

/// Mission radius results for the project's main flight condition.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WindRadius {
    /// Airspeed of the main condition (fixed-wing cruise or multirotor cruise) [m/s].
    pub v_cruise: f64,
    /// Battery time at that airspeed [s].
    pub t_cruise_s: f64,
    /// Radius at cruise speed in still air [m] (half the still-air range).
    pub still_air_m: f64,
    /// Radius at cruise speed in the given wind and direction [m].
    pub at_direction_m: f64,
    /// Radius at cruise speed with the wind along the track (worst direction) [m].
    pub along_track_m: f64,
    /// Radius at cruise speed with a pure crosswind [m].
    pub crosswind_m: f64,
    /// Fixed wing: the best radius over airspeed in the given wind and direction [m] and the
    /// airspeed that gives it [m/s] (flying faster into wind pays). `None` for a multirotor,
    /// whose power-speed curve is only evaluated at its cruise speed.
    pub best_m: Option<f64>,
    pub best_v: Option<f64>,
}

/// Mission radius of the project in its wind (`mission_wind_ms` from `mission_wind_dir_deg`).
pub fn wind_radius(p: &Project, m: &Model) -> WindRadius {
    let (w, dir) = (p.mission_wind_ms, p.mission_wind_dir_deg);
    let (v, t_s, best) = if p.drone_type == DroneType::Multirotor {
        (p.mr_v_cruise, m.mr.cruise_endurance_min * 60.0, None)
    } else {
        let v = m.perf_cr.v;
        let t = m.perf_cr.endurance_s;
        // Scan the airspeed from the lowest loiter speed to three times the cruise speed.
        let v_lo = m.aero.v_min_loiter.max(1.0);
        let v_hi = (3.0 * v).max(v_lo + 1.0);
        let r_cruise = out_and_back_radius(v, t, w, dir);
        let mut best: Option<(f64, f64)> = if r_cruise.is_finite() {
            Some((r_cruise, v))
        } else {
            None
        };
        let cal_active = p.calibration.is_active();
        let cal = p.calibration.factors.sanitized();
        let p_off = if cal_active {
            crate::calibration::standby_power(cal.current_offset_a, m.weight.pack_voltage, 0)
                .cruise_w
        } else {
            0.0
        };
        let fw_power_scale = if cal_active && !p.drone_type.is_multirotor() {
            cal.power_scale.clamp(0.1, 5.0)
        } else {
            1.0
        };
        let apply_cal = cal_active && (p_off.abs() > 1e-12 || (fw_power_scale - 1.0).abs() > 1e-12);
        let steps = 200;
        for k in 0..=steps {
            let vk = v_lo + (v_hi - v_lo) * k as f64 / steps as f64;
            let pt = performance::at_speed(vk, &m.perf_in);
            let t_k = if apply_cal {
                let raw_prop = (pt.p_prop_elec + p_off).max(0.0);
                let p_tot = ((raw_prop + m.perf_in.p_hotel) * fw_power_scale).max(1e-6);
                performance::endurance_s(&m.perf_in, p_tot)
            } else {
                pt.endurance_s
            };
            let r = out_and_back_radius(vk, t_k, w, dir);
            if r.is_finite() && best.is_none_or(|(rb, _)| r > rb) {
                best = Some((r, vk));
            }
        }
        (v, t, best)
    };
    WindRadius {
        v_cruise: v,
        t_cruise_s: t_s,
        still_air_m: out_and_back_radius(v, t_s, 0.0, 0.0),
        at_direction_m: out_and_back_radius(v, t_s, w, dir),
        along_track_m: out_and_back_radius(v, t_s, w, 0.0),
        crosswind_m: out_and_back_radius(v, t_s, w, 90.0),
        best_m: best.map(|b| b.0),
        best_v: best.map(|b| b.1),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::project::load_example;

    #[test]
    fn still_air_radius_is_half_the_range() {
        for f in [
            "fixed_wing_2kg_1600mm.json",
            "flying_wing_1200mm.json",
            "vtol_quadplane.json",
            "quad_250_x.json",
            "hexa_550_x.json",
        ] {
            let p = load_example(f).unwrap();
            let m = evaluate(&p, &Library::embedded());
            assert_eq!(p.mission_wind_ms, 0.0, "{f}: examples have no wind");
            let r = wind_radius(&p, &m);
            let range_m = if p.drone_type == DroneType::Multirotor {
                m.mr.range_km * 1000.0
            } else {
                m.perf_cr.range_m
            };
            assert!(
                (r.still_air_m - range_m / 2.0).abs() < 1e-6 * range_m,
                "{f}"
            );
            assert_eq!(r.at_direction_m, r.still_air_m, "{f}");
            assert_eq!(r.along_track_m, r.still_air_m, "{f}");
            assert_eq!(r.crosswind_m, r.still_air_m, "{f}");
        }
    }

    #[test]
    fn wind_triangle_closed_forms() {
        let (v, t) = (20.0, 3600.0);
        // Headwind and tailwind out give the same radius: T (V^2 - W^2) / 2V.
        let head = out_and_back_radius(v, t, 5.0, 0.0);
        let tail = out_and_back_radius(v, t, 5.0, 180.0);
        assert!((head - t * (400.0 - 25.0) / 40.0).abs() < 1e-9);
        assert!((head - tail).abs() < 1e-9);
        // Crosswind: T sqrt(V^2 - W^2) / 2.
        let cross = out_and_back_radius(v, t, 5.0, 90.0);
        assert!((cross - t * (375.0f64).sqrt() / 2.0).abs() < 1e-9);
        // Along-track wind is the worst direction, still air the best.
        assert!(head < cross && cross < out_and_back_radius(v, t, 0.0, 0.0));
        for d in 0..360 {
            let r = out_and_back_radius(v, t, 5.0, d as f64);
            assert!(r >= head - 1e-9 && r <= cross + 1e-9, "{d}");
        }
        // Wind as fast as the aircraft: no return.
        assert_eq!(out_and_back_radius(v, t, 20.0, 0.0), 0.0);
        assert_eq!(out_and_back_radius(v, t, 25.0, 90.0), 0.0);
        // Check the definition: out and back times add up to T.
        let r = out_and_back_radius(v, t, 6.0, 30.0);
        let th = 30f64.to_radians();
        let vp = (v * v - (6.0 * th.sin()).powi(2)).sqrt();
        let (g_out, g_back) = (vp - 6.0 * th.cos(), vp + 6.0 * th.cos());
        assert!((r / g_out + r / g_back - t).abs() < 1e-6);
    }

    #[test]
    fn fixed_wing_flies_faster_into_wind_and_best_beats_cruise() {
        let mut p = load_example("fixed_wing_2kg_1600mm.json").unwrap();
        let m0 = evaluate(&p, &Library::embedded());
        let calm = wind_radius(&p, &m0);
        p.mission_wind_ms = 8.0;
        let m = evaluate(&p, &Library::embedded());
        let r = wind_radius(&p, &m);
        assert!(r.at_direction_m < calm.still_air_m);
        let (best, best_v) = (r.best_m.unwrap(), r.best_v.unwrap());
        assert!(best >= r.at_direction_m);
        // The best-radius speed rises with the wind.
        assert!(
            best_v > calm.best_v.unwrap(),
            "{best_v} vs {:?}",
            calm.best_v
        );
    }

    #[test]
    fn degenerate_inputs() {
        assert_eq!(out_and_back_radius(f64::NAN, 10.0, 0.0, 0.0), 0.0);
        assert_eq!(out_and_back_radius(10.0, -1.0, 0.0, 0.0), 0.0);
        assert!((out_and_back_radius(10.0, 10.0, f64::NAN, f64::NAN) - 50.0).abs() < 1e-12);
    }

    #[test]
    fn calibrated_fixed_wing_best_radius_matches_calibration() {
        let mut p = load_example("fixed_wing_2kg_1600mm.json").unwrap();
        p.mission_wind_ms = 5.0;
        let m_uncal = evaluate(&p, &Library::embedded());
        let r_uncal = wind_radius(&p, &m_uncal);

        p.calibration.applied = true;
        p.calibration.factors.power_scale = 1.4;
        p.calibration.factors.current_offset_a = 1.5;
        let m_cal = evaluate(&p, &Library::embedded());
        let r_cal = wind_radius(&p, &m_cal);

        assert!(r_cal.best_m.unwrap() >= r_cal.at_direction_m - 1e-6);
        assert!(
            r_cal.best_m.unwrap() < r_uncal.best_m.unwrap(),
            "higher calibrated power must reduce best radius"
        );
    }
}
