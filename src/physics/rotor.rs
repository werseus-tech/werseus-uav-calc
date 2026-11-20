// SPDX-License-Identifier: AGPL-3.0-or-later
//! Propeller and motor rotation-speed relations (SI units unless stated otherwise).

/// Propeller rotation speed [RPM] from static thrust `T = Ct * rho * n^2 * D^4`.
///
/// Returns `None` if any input is non-finite or non-positive, or if the resulting RPM is not
/// finite and positive.
pub fn rpm_from_thrust(thrust_n: f64, rho: f64, diameter_m: f64, ct: f64) -> Option<f64> {
    if !(thrust_n.is_finite()
        && rho.is_finite()
        && diameter_m.is_finite()
        && ct.is_finite()
        && thrust_n > 0.0
        && rho > 0.0
        && diameter_m > 0.0
        && ct > 0.0)
    {
        return None;
    }
    let n_sq = thrust_n / (ct * rho * diameter_m.powi(4));
    if !n_sq.is_finite() || n_sq <= 0.0 {
        return None;
    }
    let rpm = n_sq.sqrt() * 60.0;
    if rpm.is_finite() && rpm > 0.0 {
        Some(rpm)
    } else {
        None
    }
}

/// Ideal no-load brushless motor speed [RPM] from velocity constant `kv` [RPM/V] and `volts` [V].
///
/// Returns `0.0` for non-positive or non-finite inputs.
pub fn rpm_from_kv(kv: f64, volts: f64) -> f64 {
    if kv.is_finite() && kv > 0.0 && volts.is_finite() && volts > 0.0 {
        let rpm = kv * volts;
        if rpm.is_finite() { rpm } else { 0.0 }
    } else {
        0.0
    }
}

/// Rotation speed [RPM] at which the blade tips of a propeller of diameter `diameter_m` [m]
/// move at `v_tip` [m/s]: `rpm = 60 v_tip / (pi D)`.
///
/// Returns `0.0` for non-positive or non-finite inputs.
pub fn rpm_at_tip_speed(v_tip: f64, diameter_m: f64) -> f64 {
    if v_tip.is_finite() && v_tip > 0.0 && diameter_m.is_finite() && diameter_m > 0.0 {
        60.0 * v_tip / (std::f64::consts::PI * diameter_m)
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::constants::{CT_DEFAULT, RHO0};

    #[test]
    fn rpm_from_thrust_matches_reference_formula() {
        let t = 10.0;
        let rho = RHO0;
        let d = 0.254;
        let ct = CT_DEFAULT;
        let expected = (t / (ct * rho * d * d * d * d)).sqrt() * 60.0;
        let actual = rpm_from_thrust(t, rho, d, ct).expect("valid inputs");
        assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
    }

    #[test]
    fn rpm_from_thrust_rejects_invalid_inputs() {
        assert_eq!(rpm_from_thrust(0.0, 1.225, 0.254, 0.10), None);
        assert_eq!(rpm_from_thrust(-1.0, 1.225, 0.254, 0.10), None);
        assert_eq!(rpm_from_thrust(10.0, 0.0, 0.254, 0.10), None);
        assert_eq!(rpm_from_thrust(10.0, 1.225, 0.0, 0.10), None);
        assert_eq!(rpm_from_thrust(10.0, 1.225, 0.254, 0.0), None);
        assert_eq!(rpm_from_thrust(f64::NAN, 1.225, 0.254, 0.10), None);
        assert_eq!(rpm_from_thrust(f64::INFINITY, 1.225, 0.254, 0.10), None);
    }

    #[test]
    fn rpm_at_tip_speed_matches_circumference() {
        let rpm = rpm_at_tip_speed(200.0, 0.254);
        assert!((rpm / 60.0 * std::f64::consts::PI * 0.254 - 200.0).abs() < 1e-9);
        assert_eq!(rpm_at_tip_speed(200.0, 0.0), 0.0);
        assert_eq!(rpm_at_tip_speed(f64::NAN, 0.254), 0.0);
    }

    #[test]
    fn rpm_from_kv_matches_no_load_product() {
        assert!((rpm_from_kv(920.0, 14.8) - 13616.0).abs() < 1e-12);
        assert_eq!(rpm_from_kv(0.0, 14.8), 0.0);
        assert_eq!(rpm_from_kv(920.0, -1.0), 0.0);
        assert_eq!(rpm_from_kv(f64::NAN, 14.8), 0.0);
    }
}
