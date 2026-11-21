// SPDX-License-Identifier: AGPL-3.0-or-later
//! First-order control-surface effectiveness from the project's control surfaces
//! ([`Project::effective_control_surfaces`]): roll authority of the ailerons (or elevons) and
//! the pitch control power of the elevator (or ruddervators / elevons).
//!
//! * **Flap effectiveness** of a plain trailing-edge surface of chord ratio `cf = c_f / c`,
//!   thin-airfoil theory: `theta_f = acos(2 cf - 1)`,
//!   `tau = 1 - (theta_f - sin theta_f) / pi` (J. D. Anderson, *Fundamentals of Aerodynamics*,
//!   ch. 4, thin-airfoil theory of a flapped airfoil). This is the ideal value; real hinged
//!   surfaces lose some of it at large deflections, so the results are upper estimates.
//! * **Roll**: strip theory on the straight-tapered wing. The rolling-moment derivative of a
//!   pair of ailerons from `eta1` to `eta2` of the half span is
//!   `Cl_da = 2 CLa tau c_r (b/2)^2 / (S b) * [eta^2/2 - k eta^3/3]_{eta1}^{eta2}`, `k = 1 - lambda`;
//!   the roll damping is `Cl_p = -CLa (1 + 3 lambda) / (12 (1 + lambda))` (R. C. Nelson,
//!   *Flight Stability and Automatic Control*, 2nd ed., ch. 5, strip-theory estimates). The
//!   steady roll rate at full aileron is the helix angle `p b / 2V = -Cl_da delta_a / Cl_p`;
//!   D. P. Raymer, *Aircraft Design: A Conceptual Approach*, ch. 16 (roll performance), quotes
//!   about 0.07 as the classic minimum for cargo / transport aircraft and 0.09 for fighters.
//! * **Pitch**: `Cm_de = -CLa_h eta_h V_H tau_e f_e` with the tail volume
//!   `V_H = S_h l_h / (S c_mac)` and `f_e` the share of the tail half span covered by the
//!   elevator (Nelson ch. 2). For elevons the moment arm is the distance from the elevon's
//!   quarter-chord hinge area to the wing aerodynamic centre, which this first-order estimate
//!   does not resolve; only roll is reported for a flying wing.

use super::Model;
use crate::calc::geometry::TailKind;
use crate::control_surface::{ControlSurfaceKind, ControlSurfaceSide, ControlSurfaceSpec};
use crate::project::Project;

/// Rough minimum steady roll helix angle `p b / 2V` at full aileron (Raymer ch. 16, cargo /
/// transport class); small aircraft usually exceed it comfortably.
pub const PB2V_MIN: f64 = 0.07;

/// Thin-airfoil flap effectiveness `d alpha_0 / d delta` of a plain flap of chord ratio `cf`.
pub fn flap_effectiveness(cf: f64) -> f64 {
    if !cf.is_finite() || cf <= 0.0 {
        return 0.0;
    }
    if cf >= 1.0 {
        return 1.0;
    }
    let th = (2.0 * cf - 1.0).clamp(-1.0, 1.0).acos();
    1.0 - (th - th.sin()) / std::f64::consts::PI
}

/// Strip-theory rolling-moment derivative [1/rad] of a symmetric pair of ailerons from
/// `eta1` to `eta2` of the half span on a wing of span `b`, area `s`, root chord `c_r`, taper
/// `lambda` and lift slope `cla` [1/rad], with flap effectiveness `tau`.
#[allow(clippy::too_many_arguments)]
pub fn cl_delta_a(
    cla: f64,
    tau: f64,
    s: f64,
    b: f64,
    c_r: f64,
    lambda: f64,
    eta1: f64,
    eta2: f64,
) -> f64 {
    let k = 1.0 - lambda;
    let f = |e: f64| e * e / 2.0 - k * e * e * e / 3.0;
    2.0 * cla * tau * c_r * (0.25 * b * b) / (s * b) * (f(eta2) - f(eta1))
}

/// Strip-theory roll damping derivative [1/rad] of a straight-tapered wing.
pub fn cl_p(cla: f64, lambda: f64) -> f64 {
    -cla * (1.0 + 3.0 * lambda) / (12.0 * (1.0 + lambda))
}

/// Control-surface effectiveness estimates for one project.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ControlAuthority {
    /// Roll control derivative of the ailerons / elevons [1/rad].
    pub cl_delta_a: Option<f64>,
    /// Roll damping derivative [1/rad].
    pub cl_p: f64,
    /// Steady roll helix angle `p b / 2V` at full aileron deflection.
    pub pb2v: Option<f64>,
    /// Steady roll rate at full aileron at the cruise speed [deg/s].
    pub roll_rate_cruise_dps: Option<f64>,
    /// Pitch control power of the elevator / ruddervators [1/rad].
    pub cm_delta_e: Option<f64>,
}

/// The right-hand (or the only) spec of `kinds` on the wing or tail.
fn pick(specs: &[ControlSurfaceSpec], kinds: &[ControlSurfaceKind]) -> Option<ControlSurfaceSpec> {
    let ok: Vec<&ControlSurfaceSpec> = specs
        .iter()
        .filter(|s| kinds.contains(&s.kind) && s.validate().is_ok())
        .collect();
    ok.iter()
        .find(|s| s.side == ControlSurfaceSide::Right)
        .or(ok.first())
        .map(|s| **s)
}

/// Roll and pitch effectiveness of the project's control surfaces. `None` entries where the
/// vehicle has no such surface (multirotor, no ailerons, no elevator) or the inputs are
/// invalid.
pub fn control_authority(p: &Project, m: &Model) -> ControlAuthority {
    let fin = |x: f64| x.is_finite() && x > 0.0;
    let lambda = p.taper.clamp(0.0, 1.0);
    let cla = m.aero.cla_w;
    let mut out = ControlAuthority {
        cl_p: cl_p(cla, lambda),
        ..Default::default()
    };
    if !p.drone_type.has_wing() || !(fin(cla) && fin(p.s) && fin(p.b) && fin(m.wing.c_r)) {
        return out;
    }
    let specs = p.effective_control_surfaces();
    use ControlSurfaceKind as K;
    if let Some(a) = pick(&specs, &[K::Aileron, K::Elevon]) {
        let tau = flap_effectiveness(a.chord_frac);
        let cda = cl_delta_a(
            cla,
            tau,
            p.s,
            p.b,
            m.wing.c_r,
            lambda,
            a.span_start,
            a.span_end,
        );
        let pb2v = -cda * a.max_deflection_deg.to_radians() / out.cl_p;
        out.cl_delta_a = Some(cda);
        if pb2v.is_finite() {
            out.pb2v = Some(pb2v);
            if fin(p.v_cr) {
                out.roll_rate_cruise_dps = Some((pb2v * 2.0 * p.v_cr / p.b).to_degrees());
            }
        }
    }
    let tail_kind = if p.drone_type == crate::project::DroneType::FlyingWing {
        TailKind::FlyingWing
    } else {
        p.tail_kind
    };
    let elevator = match tail_kind {
        TailKind::Conventional => pick(&specs, &[K::Elevator]),
        TailKind::VTail => pick(&specs, &[K::Ruddervator]),
        TailKind::FlyingWing => None,
    };
    if let Some(e) = elevator {
        let v_h = m.tail.s_h_eff * p.l_h / (p.s * m.wing.mac);
        let cmde = -p.cla_h
            * p.eta_h
            * v_h
            * flap_effectiveness(e.chord_frac)
            * (e.span_end - e.span_start);
        if cmde.is_finite() && v_h > 0.0 {
            out.cm_delta_e = Some(cmde);
        }
    }
    out
}

/// Relative roll power of one aileron / elevon spec: the strip-theory `Cl_da` integral on a
/// unit wing ([`cl_delta_a`] with unit area, span, root chord and lift slope) times the flap
/// effectiveness and the full deflection.
fn roll_power(a: &ControlSurfaceSpec, lambda: f64) -> f64 {
    flap_effectiveness(a.chord_frac)
        * cl_delta_a(1.0, 1.0, 1.0, 1.0, 1.0, lambda, a.span_start, a.span_end)
        * a.max_deflection_deg.to_radians()
}

/// Relative power of a tail (or elevon pitch) surface: flap effectiveness times the share of
/// the span it covers (the `tau_e f_e` factor of `Cm_de`) times the full deflection.
fn tail_power(e: &ControlSurfaceSpec) -> f64 {
    flap_effectiveness(e.chord_frac)
        * (e.span_end - e.span_start)
        * e.max_deflection_deg.to_radians()
}

/// How strong the project's control surfaces are compared with the textbook defaults of the
/// same platform ([`crate::control_surface::defaults_for_project`]), per axis. `1.0` means
/// "same as the default surfaces", so a model calibrated for the default layout (the 6-DOF
/// simulator) can scale its control derivatives without re-deriving any physics.
///
/// Uses the same formulas as [`control_authority`]: roll by the strip-theory aileron integral,
/// pitch and yaw by `tau * span share`; each also scales with the maximum deflection. When the
/// project lists no valid surface for an axis (or the platform's defaults have none, e.g. no
/// rudder on a flying wing) that axis stays at `1.0`, i.e. the model keeps its built-in
/// estimate instead of losing the axis. Results are clamped to `[0.05, 5]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceScale {
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

impl Default for SurfaceScale {
    fn default() -> Self {
        Self {
            roll: 1.0,
            pitch: 1.0,
            yaw: 1.0,
        }
    }
}

pub fn surface_scale(p: &Project) -> SurfaceScale {
    if !p.drone_type.has_wing() {
        return SurfaceScale::default();
    }
    let lambda = p.taper.clamp(0.0, 1.0);
    let specs = p.effective_control_surfaces();
    let defaults = crate::control_surface::defaults_for_project(p);
    let ratio = |kinds: &[ControlSurfaceKind], power: &dyn Fn(&ControlSurfaceSpec) -> f64| match (
        pick(&specs, kinds),
        pick(&defaults, kinds),
    ) {
        (Some(a), Some(d)) => {
            let (pa, pd) = (power(&a), power(&d));
            let r = pa / pd;
            if r.is_finite() && pd > 0.0 {
                r.clamp(0.05, 5.0)
            } else {
                1.0
            }
        }
        _ => 1.0,
    };
    use ControlSurfaceKind as K;
    let tail_kind = if p.drone_type == crate::project::DroneType::FlyingWing {
        TailKind::FlyingWing
    } else {
        p.tail_kind
    };
    let (pitch_kinds, yaw_kinds): (&[K], &[K]) = match tail_kind {
        TailKind::Conventional => (&[K::Elevator], &[K::Rudder]),
        TailKind::VTail => (&[K::Ruddervator], &[K::Ruddervator]),
        TailKind::FlyingWing => (&[K::Elevon], &[]),
    };
    SurfaceScale {
        roll: ratio(&[K::Aileron, K::Elevon], &|a| roll_power(a, lambda)),
        pitch: ratio(pitch_kinds, &tail_power),
        yaw: ratio(yaw_kinds, &tail_power),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::project::{DroneType, load_example};

    #[test]
    fn flap_effectiveness_matches_thin_airfoil_values() {
        // Anderson / Abbott & von Doenhoff ideal values: cf 0.25 -> 0.609, cf 0.5 -> 0.818.
        assert!((flap_effectiveness(0.25) - 0.609).abs() < 2e-3);
        assert!((flap_effectiveness(0.5) - 0.818).abs() < 2e-3);
        assert_eq!(flap_effectiveness(0.0), 0.0);
        assert_eq!(flap_effectiveness(1.0), 1.0);
        let mut last = 0.0;
        for k in 1..100 {
            let t = flap_effectiveness(k as f64 / 100.0);
            assert!(t > last);
            last = t;
        }
    }

    #[test]
    fn strip_theory_closed_forms() {
        // Rectangular wing (lambda = 1): Cl_p = -CLa / 6; full-span ailerons give
        // Cl_da = CLa tau / 4 (2 c (b/2)^2 / (S b) * 1/2 with S = b c).
        let cla = 5.0;
        assert!((cl_p(cla, 1.0) + cla / 6.0).abs() < 1e-12);
        let cda = cl_delta_a(cla, 0.6, 2.0, 2.0, 1.0, 1.0, 0.0, 1.0);
        assert!((cda - cla * 0.6 / 4.0).abs() < 1e-12);
        // Outboard ailerons are worth more than the same span inboard.
        let inb = cl_delta_a(cla, 0.6, 2.0, 2.0, 1.0, 1.0, 0.0, 0.4);
        let out = cl_delta_a(cla, 0.6, 2.0, 2.0, 1.0, 1.0, 0.6, 1.0);
        assert!(out > inb);
    }

    #[test]
    fn examples_have_plausible_roll_and_pitch_authority() {
        let lib = Library::embedded();
        for f in [
            "fixed_wing_2kg_1600mm.json",
            "flying_wing_1200mm.json",
            "vtol_quadplane.json",
        ] {
            let p = load_example(f).unwrap();
            let m = evaluate(&p, &lib);
            let a = control_authority(&p, &m);
            let pb2v = a.pb2v.expect(f);
            // Default ailerons (25 % chord, 50-90 % span, 20 deg) on small UAVs: well above
            // the 0.07 transport minimum. The wide default elevons (30-95 % span, 25 deg) of
            // the flying wing give about 0.34 (strip theory without tip loss: an upper value).
            eprintln!(
                "{f}: pb/2V {pb2v:.3} roll {:?} Cm_de {:?}",
                a.roll_rate_cruise_dps, a.cm_delta_e
            );
            assert!(pb2v > PB2V_MIN && pb2v < 0.4, "{f}: pb/2V {pb2v}");
            assert!(a.roll_rate_cruise_dps.unwrap() > 60.0, "{f}");
            if p.drone_type == DroneType::FlyingWing {
                assert!(a.cm_delta_e.is_none());
            } else {
                let cm = a.cm_delta_e.expect(f);
                // Typical light aircraft Cm_de: -0.5 ... -2 per rad (Nelson table 2.x).
                assert!((-3.0..-0.2).contains(&cm), "{f}: Cm_de {cm}");
            }
        }
        let mr = load_example("quad_250_x.json").unwrap();
        let a = control_authority(&mr, &evaluate(&mr, &lib));
        assert!(a.pb2v.is_none() && a.cm_delta_e.is_none());
    }

    #[test]
    fn bigger_ailerons_roll_faster() {
        let lib = Library::embedded();
        let mut p = load_example("fixed_wing_2kg_1600mm.json").unwrap();
        let m = evaluate(&p, &lib);
        let base = control_authority(&p, &m).pb2v.unwrap();
        p.control_surfaces = p.effective_control_surfaces();
        for s in &mut p.control_surfaces {
            if s.kind == ControlSurfaceKind::Aileron {
                s.chord_frac = 0.35;
            }
        }
        let bigger = control_authority(&p, &m).pb2v.unwrap();
        assert!(bigger > base * 1.1, "{bigger} vs {base}");
    }
}
