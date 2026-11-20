// SPDX-License-Identifier: AGPL-3.0-or-later
//! Actuator-disk momentum theory: hover, axial, and forward-flight induced velocity and ideal
//! power (SI units).
//!
//! References:
//! - Leishman, J. G., *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge UP, 2006, Ch. 2.
//! - McCormick, B. W., *Aerodynamics, Aeronautics, and Flight Mechanics*, 2nd ed., Wiley, 1995, Ch. 6.

use std::f64::consts::PI;

/// Rotor disk area `A = pi * R^2` [m²] from radius `r` [m].
pub fn disk_area(r: f64) -> f64 {
    if r.is_finite() && r > 0.0 {
        PI * r * r
    } else {
        0.0
    }
}

/// Hover induced velocity `v_i = sqrt(T / (2 * rho * A))` [m/s].
///
/// Returns `0.0` for non-positive or non-finite inputs.
pub fn induced_velocity_hover(thrust: f64, rho: f64, area: f64) -> f64 {
    if !(thrust.is_finite() && rho.is_finite() && area.is_finite()) {
        return 0.0;
    }
    if thrust <= 0.0 || rho <= 0.0 || area <= 0.0 {
        return 0.0;
    }
    (thrust / (2.0 * rho * area)).sqrt()
}

/// Axial-flight induced velocity from hover induced velocity `v_h` and axial airspeed `v >= 0`:
/// `v_i = -v/2 + sqrt(v^2 / 4 + v_h^2)` [m/s].
pub fn induced_velocity_axial_from_vh(v_h: f64, v: f64) -> f64 {
    if !v_h.is_finite() || v_h <= 0.0 {
        return 0.0;
    }
    let v = if v.is_finite() { v.max(0.0) } else { 0.0 };
    -0.5 * v + (0.25 * v * v + v_h * v_h).sqrt()
}

/// Axial-flight induced velocity [m/s]: `T = 2 * rho * A * (V + v_i) * v_i`.
///
/// Equals `induced_velocity_hover` when `v = 0`.
pub fn induced_velocity_axial(thrust: f64, v: f64, rho: f64, area: f64) -> f64 {
    let vh = induced_velocity_hover(thrust, rho, area);
    induced_velocity_axial_from_vh(vh, v)
}

/// Ideal (induced) hover power `P_i = T^1.5 / sqrt(2 * rho * A) = T * v_h` [W].
pub fn ideal_power_hover(thrust: f64, rho: f64, area: f64) -> f64 {
    if !(thrust.is_finite() && thrust > 0.0) {
        return 0.0;
    }
    thrust * induced_velocity_hover(thrust, rho, area)
}

/// Ideal (induced) axial power `P_i = T * (V + v_i)` [W].
pub fn ideal_power(thrust: f64, v: f64, rho: f64, area: f64) -> f64 {
    if !(thrust.is_finite() && thrust > 0.0) {
        return 0.0;
    }
    let v = if v.is_finite() { v.max(0.0) } else { 0.0 };
    thrust * (v + induced_velocity_axial(thrust, v, rho, area))
}

/// Glauert forward-flight induced velocity [m/s] with forward speed `v_fwd` and axial speed
/// `v_c >= 0`: solves `v_i * sqrt(v_fwd^2 + (v_c + v_i)^2) = v_h^2` by bisection on `[0, v_h]`.
pub fn induced_velocity_forward(v_h: f64, v_fwd: f64, v_c: f64) -> f64 {
    if !(v_h.is_finite() && v_h > 0.0 && v_fwd.is_finite() && v_c.is_finite()) {
        return 0.0;
    }
    let vc = v_c.max(0.0);
    let f = |v: f64| v * (v_fwd * v_fwd + (vc + v).powi(2)).sqrt() - v_h * v_h;
    let (mut lo, mut hi) = (0.0, v_h);
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if f(mid) > 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Same Glauert solution as [`induced_velocity_forward`], by Newton iteration instead of
/// bisection (for real-time use). The residual `v (v_fwd^2 + (v_c + v)^2)^0.5 - v_h^2` is
/// increasing and convex in `v`, so Newton started above the root (at the axial solution)
/// converges monotonically from above.
pub fn induced_velocity_forward_fast(v_h: f64, v_fwd: f64, v_c: f64) -> f64 {
    if !(v_h.is_finite() && v_h > 0.0 && v_fwd.is_finite() && v_c.is_finite()) {
        return 0.0;
    }
    let vc = v_c.max(0.0);
    let mut v = induced_velocity_axial_from_vh(v_h, vc);
    for _ in 0..30 {
        let s = (v_fwd * v_fwd + (vc + v).powi(2)).sqrt().max(1e-12);
        let f = v * s - v_h * v_h;
        let df = s + v * (vc + v) / s;
        let step = f / df.max(1e-12);
        v = (v - step).max(0.0);
        if step.abs() <= 1e-12 * v_h {
            break;
        }
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::constants::RHO0;

    #[test]
    fn fast_forward_flight_solution_matches_bisection() {
        for &(vh, vf, vc) in &[
            (8.975, 12.0, 2.0),
            (5.0, 0.0, 0.0),
            (5.0, 30.0, 0.0),
            (12.0, 3.0, 10.0),
            (0.4, 25.0, 1.0),
        ] {
            let a = induced_velocity_forward(vh, vf, vc);
            let b = induced_velocity_forward_fast(vh, vf, vc);
            assert!(
                (a - b).abs() < 1e-9 * vh.max(1.0),
                "{vh} {vf} {vc}: {a} vs {b}"
            );
        }
    }

    #[test]
    fn hover_and_ideal_power_match_closed_form() {
        let a = disk_area(0.127);
        let t = 10.0;
        let rho = RHO0;
        let expected_vi = (t / (2.0 * rho * a)).sqrt();
        let expected_p = t.powf(1.5) / (2.0 * rho * a).sqrt();
        assert!((induced_velocity_hover(t, rho, a) - expected_vi).abs() < 1e-12);
        assert!((ideal_power_hover(t, rho, a) - expected_p).abs() < 1e-12);
        assert!((ideal_power(t, 0.0, rho, a) - expected_p).abs() < 1e-12);
        assert_eq!(induced_velocity_hover(-1.0, rho, a), 0.0);
        assert_eq!(induced_velocity_hover(f64::NAN, rho, a), 0.0);
    }

    #[test]
    fn axial_matches_momentum_balance_and_alternative_form() {
        let (t, rho, a, v) = (6.0, 1.2, disk_area(0.127), 18.0);
        let vi = induced_velocity_axial(t, v, rho, a);
        let legacy_ir = 0.5 * (-v + (v * v + 2.0 * t / (rho * a)).sqrt());
        assert!((vi - legacy_ir).abs() < 1e-12, "{vi} vs {legacy_ir}");
        assert!((2.0 * rho * a * (v + vi) * vi - t).abs() < 1e-9);
    }

    #[test]
    fn forward_flight_satisfies_glauert_equation() {
        let vh = 8.975;
        let v_fwd = 12.0;
        let vc = 2.0;
        let vi = induced_velocity_forward(vh, v_fwd, vc);
        let residual = vi * (v_fwd * v_fwd + (vc + vi).powi(2)).sqrt() - vh * vh;
        assert!(residual.abs() < 1e-11, "residual={residual}");
        assert!((induced_velocity_forward(vh, 0.0, 0.0) - vh).abs() < 1e-12);
        assert!(
            (induced_velocity_forward(vh, 0.0, vc) - induced_velocity_axial_from_vh(vh, vc)).abs()
                < 1e-11
        );
    }
}
