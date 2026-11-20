// SPDX-License-Identifier: AGPL-3.0-or-later
//! Motor winding temperature: copper resistance versus temperature and a single-node (lumped)
//! thermal model of the winding, shared by the propulsion curves (steady state) and the
//! simulator (first-order transient).
//!
//! * Resistance: `R(T) = R20 (1 + alpha (T - 20 degC))` with the copper temperature coefficient
//!   `alpha` = [`COPPER_ALPHA`] (0.00393 / K, IEC 60228 / annealed copper).
//! * Heat balance of one lumped node: `C dT/dt = P_loss - (T - T_amb) / R_th`, so the steady
//!   state is `T_ss = T_amb + P_loss R_th` and a step change settles as
//!   `T(t) = T_ss + (T0 - T_ss) exp(-t / tau)` with `tau = R_th C`.
//! * Cooling: `R_th = R_th0 / (1 + K_FLOW v_air)`, `v_air` the airspeed plus the propeller's
//!   induced velocity over the motor.
//!
//! The thermal time constant is **an assumption**, [`WINDING_TAU_S`] = 120 s for every motor
//! size: hobby outrunner manufacturers publish no thermal time constants, and industrial
//! brushless motor datasheets of similar size list winding time constants of tens of seconds
//! and whole-motor time constants of several minutes; one node of 2 minutes sits between the
//! two. All copper and iron loss is assumed to heat the winding.

/// Copper temperature coefficient of resistance [1/K], reference 20 degC.
pub use super::wire::ALPHA_CU as COPPER_ALPHA;

/// Cooling gain per m/s of air speed over the motor [s/m].
pub const K_FLOW: f64 = 0.08;

/// Thermal time constant of the lumped winding node [s] (assumption, see the module notes).
pub const WINDING_TAU_S: f64 = 120.0;

/// Highest winding temperature the models report [degC] (numerical guard, far above any
/// magnet or insulation limit).
pub const T_GUARD_C: f64 = 400.0;

/// Winding resistance [ohm] at `temp_c` from its 20 degC value `r20` (never below half of it).
pub fn hot_resistance(r20: f64, temp_c: f64) -> f64 {
    r20 * (1.0 + COPPER_ALPHA * (temp_c - 20.0)).max(0.5)
}

/// Winding-to-ambient thermal resistance [K/W] with air speed `v_air` [m/s] over the motor.
pub fn thermal_resistance(rth_still: f64, v_air: f64) -> f64 {
    rth_still / (1.0 + K_FLOW * v_air.max(0.0))
}

/// Steady-state winding temperature [degC] for loss `p_loss_w` and thermal resistance `rth`.
pub fn steady_temp(t_amb_c: f64, p_loss_w: f64, rth: f64) -> f64 {
    (t_amb_c + p_loss_w.max(0.0) * rth.max(0.0)).min(T_GUARD_C)
}

/// Winding temperature [degC] after `dt` seconds of first-order approach from `temp_c`
/// towards the steady state `t_ss_c` with time constant `tau_s` (exact for a constant loss).
pub fn step_temp(temp_c: f64, t_ss_c: f64, dt: f64, tau_s: f64) -> f64 {
    if !(temp_c.is_finite() && t_ss_c.is_finite()) {
        return if t_ss_c.is_finite() { t_ss_c } else { temp_c };
    }
    let a = if tau_s > 0.0 {
        1.0 - (-dt.max(0.0) / tau_s).exp()
    } else {
        1.0
    };
    temp_c + (t_ss_c - temp_c) * a
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn copper_resistance_rises_0_393_percent_per_kelvin() {
        assert!((hot_resistance(1.0, 20.0) - 1.0).abs() < 1e-12);
        assert!((hot_resistance(1.0, 120.0) - 1.393).abs() < 1e-12);
        assert!((hot_resistance(0.05, 60.0) / 0.05 - (1.0 + 0.00393 * 40.0)).abs() < 1e-12);
    }

    #[test]
    fn first_order_step_reaches_63_percent_after_one_time_constant() {
        let mut t = 25.0;
        let dt = 0.01;
        for _ in 0..(WINDING_TAU_S / dt) as usize {
            t = step_temp(t, 85.0, dt, WINDING_TAU_S);
        }
        let frac = (t - 25.0) / 60.0;
        assert!((frac - (1.0 - (-1.0f64).exp())).abs() < 1e-6, "{frac}");
        // Many time constants: steady state.
        assert!((step_temp(25.0, 85.0, 50.0 * WINDING_TAU_S, WINDING_TAU_S) - 85.0).abs() < 1e-9);
    }

    #[test]
    fn steady_state_and_cooling() {
        assert!((steady_temp(25.0, 20.0, 2.0) - 65.0).abs() < 1e-12);
        assert!(thermal_resistance(2.0, 10.0) < thermal_resistance(2.0, 0.0));
        assert_eq!(steady_temp(25.0, 1e9, 1.0), T_GUARD_C);
        assert_eq!(step_temp(f64::NAN, 50.0, 1.0, 10.0), 50.0);
    }
}
