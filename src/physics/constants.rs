// SPDX-License-Identifier: AGPL-3.0-or-later
//! Fundamental physical and reference constants (SI units).

/// Standard gravitational acceleration at sea level [m/s²] (ISO 80000-3).
pub const G0: f64 = 9.80665;

/// Standard ISA sea-level air density [kg/m³].
pub const RHO0: f64 = 1.225;

/// Standard ISA sea-level kinematic viscosity of air [m²/s] (`mu0 / rho0`).
pub const NU0: f64 = crate::calc::atmosphere::MU0 / RHO0;

/// One inch [m] (propeller sizes are quoted in inches).
pub const INCH: f64 = 0.0254;

/// Default static propeller thrust coefficient (`T = Ct * rho * n^2 * D^4`).
pub const CT_DEFAULT: f64 = 0.10;

/// Wheel rolling-resistance coefficient on asphalt or concrete (Raymer, *Aircraft Design*,
/// table 17.1: 0.03-0.05).
pub const ROLLING_MU_PAVED: f64 = 0.035;

/// Wheel rolling-resistance coefficient on short grass (Raymer table 17.1: 0.05-0.10).
pub const ROLLING_MU_GRASS: f64 = 0.085;
