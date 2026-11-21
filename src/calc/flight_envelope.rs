// SPDX-License-Identifier: AGPL-3.0-or-later
//! V-n flight envelope (maneuver + Pratt gust) and 21-station Schrenk spanwise lift & bending.
use super::aero::AeroOut;
use super::atmosphere::Atmo;
use super::geometry::WingOut;
use super::structure::StructOut;
use super::weight::WeightOut;
use crate::physics::constants::G0;
use crate::project::{DroneType, Project};
use std::f64::consts::PI;

/// Reference gust velocity U_de [m/s] (typical light UAV / FAR 23 rough-air gust).
const U_DE_MS: f64 = 7.5;
/// Number of half-span Schrenk stations (0 = root, N-1 = tip).
const SPAN_STATIONS: usize = 21;
/// Negative stall CL_max ratio relative to positive CL_max.
const NEG_CL_MAX_RATIO: f64 = 0.70;

/// Single station along the half-span (y_frac in 0..=1).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SpanStation {
    pub y_frac: f64,
    pub cl_local: f64,
    pub lift_per_m: f64,
    pub bending_nm: f64,
    pub stress_ratio: f64,
}

/// V-n flight envelope and Schrenk spanwise loading summary.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FlightEnvelope {
    pub valid: bool,
    pub v_stall_1g: f64,
    pub v_a: f64,
    pub v_cr: f64,
    pub v_ne: f64,
    pub n_pos: f64,
    pub n_neg: f64,
    pub n_ult_pos: f64,
    pub n_ult_neg: f64,
    pub gust_fps_pos: Vec<[f64; 2]>,
    pub gust_fps_neg: Vec<[f64; 2]>,
    pub pos_stall_curve: Vec<[f64; 2]>,
    pub neg_stall_curve: Vec<[f64; 2]>,
    pub span_stations: Vec<SpanStation>,
}

/// Evaluates the V-n flight envelope and 21-station Schrenk spanwise lift & bending distribution.
pub fn evaluate(
    p: &Project,
    atmo: &Atmo,
    weight: &WeightOut,
    wing: &WingOut,
    aero: &AeroOut,
    st: &StructOut,
) -> FlightEnvelope {
    if p.drone_type == DroneType::Multirotor {
        return FlightEnvelope::default();
    }
    let finite_pos = |x: f64| x.is_finite() && x > 0.0;
    if !(finite_pos(weight.w)
        && finite_pos(atmo.rho)
        && finite_pos(p.s)
        && finite_pos(p.b)
        && finite_pos(aero.cl_max)
        && finite_pos(wing.mac)
        && finite_pos(p.n_limit)
        && finite_pos(p.fs))
    {
        return FlightEnvelope::default();
    }

    let ws = weight.w / p.s;
    let v_stall_1g = if finite_pos(aero.v_stall) {
        aero.v_stall
    } else {
        (2.0 * ws / (atmo.rho * aero.cl_max)).sqrt()
    };
    if !finite_pos(v_stall_1g) {
        return FlightEnvelope::default();
    }

    let n_pos = p.n_limit.clamp(1.5, 12.0);
    let n_neg = -0.4 * n_pos;
    let fs = p.fs.clamp(1.0, 5.0);
    let n_ult_pos = n_pos * fs;
    let n_ult_neg = n_neg * fs;

    let v_a = v_stall_1g * n_pos.sqrt();
    let v_cr = if finite_pos(p.v_cr) {
        p.v_cr.max(v_a * 0.9)
    } else {
        v_a * 1.1
    };
    let v_ne = (v_cr * 1.4).max(v_a * 1.15);

    // Positive aerodynamic stall boundary: n = (V / V_stall_1g)^2 from 0 to V_A
    let n_curve_pts = 24usize;
    let pos_stall_curve: Vec<[f64; 2]> = (0..=n_curve_pts)
        .map(|i| {
            let v = v_a * (i as f64 / n_curve_pts as f64);
            let n = (v / v_stall_1g).powi(2).min(n_pos);
            [v, n]
        })
        .collect();

    // Negative aerodynamic stall boundary: n = -NEG_CL_MAX_RATIO * (V / V_stall_1g)^2
    let v_neg_corner = (v_stall_1g * (n_neg.abs() / NEG_CL_MAX_RATIO).sqrt()).min(v_ne);
    let neg_stall_curve: Vec<[f64; 2]> = (0..=n_curve_pts)
        .map(|i| {
            let v = v_neg_corner * (i as f64 / n_curve_pts as f64);
            let n = -(NEG_CL_MAX_RATIO * (v / v_stall_1g).powi(2)).min(n_neg.abs());
            [v, n]
        })
        .collect();

    // Pratt gust load factor:
    //   mu_g = 2 (W/S) / (rho * MAC * C_L_alpha * g)
    //   K_g  = 0.88 * mu_g / (5.3 + mu_g)
    //   dn(V) = rho * V * C_L_alpha * K_g * U_de / (2 * W/S)
    let cla = if finite_pos(aero.cla_w) {
        aero.cla_w
    } else {
        2.0 * PI
    };
    let mu_g = (2.0 * ws) / (atmo.rho * wing.mac * cla * G0);
    let k_g = (0.88 * mu_g) / (5.3 + mu_g);
    let dn_at = |v: f64| (atmo.rho * v * cla * k_g * U_DE_MS) / (2.0 * ws);

    let gust_fps_pos = vec![
        [0.0, 1.0],
        [v_cr, 1.0 + dn_at(v_cr)],
        [v_ne, 1.0 + dn_at(v_ne)],
    ];
    let gust_fps_neg = vec![
        [0.0, 1.0],
        [v_cr, 1.0 - dn_at(v_cr)],
        [v_ne, 1.0 - dn_at(v_ne)],
    ];

    // 21-station Schrenk spanwise lift & bending distribution (half-span y in 0..=b/2)
    let half_b = 0.5 * p.b;
    let dy = half_b / (SPAN_STATIONS - 1) as f64;
    let cl_1g_cr = ws / (0.5 * atmo.rho * v_cr * v_cr).max(1e-6);

    let mut y_fracs = [0.0_f64; SPAN_STATIONS];
    let mut cl_locals = [0.0_f64; SPAN_STATIONS];
    let mut lift_per_m = [0.0_f64; SPAN_STATIONS];

    for i in 0..SPAN_STATIONS {
        let yf = i as f64 / (SPAN_STATIONS - 1) as f64;
        y_fracs[i] = yf;
        let c_planform = (wing.c_r + (wing.c_t - wing.c_r) * yf).max(1e-6);
        let c_elliptic = (4.0 * p.s / (PI * p.b)) * (1.0 - yf * yf).max(0.0).sqrt();
        let c_schrenk = 0.5 * (c_planform + c_elliptic);
        cl_locals[i] = cl_1g_cr * (c_schrenk / c_planform);
        // Lift per unit span [N/m] at positive limit load n_pos
        lift_per_m[i] = (n_pos * ws) * c_schrenk;
    }

    // Integrate lift_per_m twice from tip to root via trapezoidal rule
    let mut shear = [0.0_f64; SPAN_STATIONS];
    let mut bending = [0.0_f64; SPAN_STATIONS];
    for i in (0..(SPAN_STATIONS - 1)).rev() {
        shear[i] = shear[i + 1] + 0.5 * (lift_per_m[i] + lift_per_m[i + 1]) * dy;
    }
    for i in (0..(SPAN_STATIONS - 1)).rev() {
        bending[i] = bending[i + 1] + 0.5 * (shear[i] + shear[i + 1]) * dy;
    }

    let m_root = bending[0].max(1e-9);
    let root_stress_ratio =
        if st.sigma_max.is_finite() && p.sigma_allow.is_finite() && p.sigma_allow > 0.0 {
            st.sigma_max / p.sigma_allow.max(1.0)
        } else {
            0.0
        };

    let span_stations = (0..SPAN_STATIONS)
        .map(|i| SpanStation {
            y_frac: y_fracs[i],
            cl_local: cl_locals[i],
            lift_per_m: lift_per_m[i],
            bending_nm: bending[i],
            stress_ratio: (bending[i] / m_root) * root_stress_ratio,
        })
        .collect();

    FlightEnvelope {
        valid: true,
        v_stall_1g,
        v_a,
        v_cr,
        v_ne,
        n_pos,
        n_neg,
        n_ult_pos,
        n_ult_neg,
        gust_fps_pos,
        gust_fps_neg,
        pos_stall_curve,
        neg_stall_curve,
        span_stations,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate as eval_model};
    use crate::project::load_example;

    #[test]
    fn multirotor_returns_invalid_default() {
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        let m = eval_model(&p, &Library::embedded());
        assert!(!m.envelope.valid);
        assert!(m.envelope.span_stations.is_empty());
        assert!(m.envelope.pos_stall_curve.is_empty());
    }

    #[test]
    fn fixed_wing_envelope_speeds_loads_and_schrenk() {
        let p = load_example("fixed_wing_2kg_1600mm.json").unwrap();
        let m = eval_model(&p, &Library::embedded());
        let env = &m.envelope;
        assert!(env.valid);
        assert!(env.v_stall_1g > 0.0 && env.v_stall_1g.is_finite());
        assert!(env.v_a > env.v_stall_1g);
        assert!(env.v_ne > env.v_cr);
        assert!((env.n_pos - p.n_limit.clamp(1.5, 12.0)).abs() < 1e-12);
        assert!((env.n_neg - (-0.4 * env.n_pos)).abs() < 1e-12);
        assert!((env.n_ult_pos - env.n_pos * p.fs).abs() < 1e-12);
        assert!((env.n_ult_neg - env.n_neg * p.fs).abs() < 1e-12);

        // Gust lines start at 1g at V=0 and diverge symmetrically
        assert_eq!(env.gust_fps_pos[0], [0.0, 1.0]);
        assert_eq!(env.gust_fps_neg[0], [0.0, 1.0]);
        assert!(env.gust_fps_pos.last().unwrap()[1] > 1.0);
        assert!(env.gust_fps_neg.last().unwrap()[1] < 1.0);

        // 21 stations, monotonic bending moment from root (max) to tip (0)
        assert_eq!(env.span_stations.len(), 21);
        assert!((env.span_stations[0].y_frac - 0.0).abs() < 1e-12);
        assert!((env.span_stations[20].y_frac - 1.0).abs() < 1e-12);
        assert!((env.span_stations[20].bending_nm).abs() < 1e-12);
        assert!(env.span_stations[0].bending_nm > 0.0);
        for w in env.span_stations.windows(2) {
            assert!(w[0].bending_nm >= w[1].bending_nm - 1e-9);
        }

        // Root stress ratio matches spar sigma_max / sigma_allow
        let expected_sr = m.st.sigma_max / p.sigma_allow.max(1.0);
        assert!((env.span_stations[0].stress_ratio - expected_sr).abs() < 1e-9);
    }

    #[test]
    fn invalid_inputs_return_default() {
        let mut p = Project::default();
        p.b = 0.0;
        let m = eval_model(&p, &Library::embedded());
        assert!(!m.envelope.valid);
    }
}
