// SPDX-License-Identifier: AGPL-3.0-or-later
//! ISA troposfer (0-11000 m), Sutherland viskozitesi, Reynolds sayısı. SI birimleri.

pub const T0: f64 = 288.15;
pub const P0: f64 = 101_325.0;
pub const RHO0: f64 = crate::physics::constants::RHO0;
pub const LAPSE: f64 = 0.0065;
pub const G: f64 = crate::physics::constants::G0;
pub const R_AIR: f64 = 287.05287;
pub const MU0: f64 = 1.7894e-5;
pub const S_MU: f64 = 110.4;
pub const GAMMA: f64 = 1.4;

#[derive(Clone, Copy, Debug, Default)]
pub struct Atmo {
    pub h: f64,
    pub t: f64,
    pub p: f64,
    pub rho: f64,
    pub mu: f64,
    pub nu: f64,
    pub a: f64,
}

/// ISA değerleri. h [0, 11000] m aralığına kısıtlanır; NaN girişte NaN döner.
pub fn isa(h: f64) -> Atmo {
    let h = h.clamp(0.0, 11_000.0);
    let t = T0 - LAPSE * h;
    let p = P0 * (1.0 - LAPSE * h / T0).powf(G / (R_AIR * LAPSE));
    let rho = p / (R_AIR * t);
    let mu = MU0 * (t / T0).powf(1.5) * (T0 + S_MU) / (t + S_MU);
    Atmo {
        h,
        t,
        p,
        rho,
        mu,
        nu: mu / rho,
        a: (GAMMA * R_AIR * t).sqrt(),
    }
}

/// ISA with a temperature offset `dt_k` [K] (hot or cold day): the pressure follows the
/// standard atmosphere at altitude `h` (pressure altitude), the temperature is the ISA value
/// plus `dt_k`, and density, viscosity and speed of sound follow from that temperature.
/// `dt_k = 0` gives exactly [`isa`]. The offset is clamped to ±60 K.
pub fn isa_dt(h: f64, dt_k: f64) -> Atmo {
    let base = isa(h);
    let dt = if dt_k.is_finite() {
        dt_k.clamp(-60.0, 60.0)
    } else {
        0.0
    };
    if dt == 0.0 {
        return base;
    }
    let t = base.t + dt;
    let rho = base.p / (R_AIR * t);
    let mu = MU0 * (t / T0).powf(1.5) * (T0 + S_MU) / (t + S_MU);
    Atmo {
        t,
        rho,
        mu,
        nu: mu / rho,
        a: (GAMMA * R_AIR * t).sqrt(),
        ..base
    }
}

/// Density altitude [m]: the ISA altitude whose density equals `rho` (troposphere law,
/// not clamped, so a cold day at sea level gives a negative value).
pub fn density_altitude(rho: f64) -> f64 {
    if !(rho.is_finite() && rho > 0.0) {
        return f64::NAN;
    }
    let rho_sl = P0 / (R_AIR * T0);
    let n = G / (R_AIR * LAPSE) - 1.0;
    T0 / LAPSE * (1.0 - (rho / rho_sl).powf(1.0 / n))
}

pub fn reynolds(rho: f64, v: f64, c: f64, mu: f64) -> f64 {
    rho * v * c / mu
}

pub fn mach(v: f64, a: f64) -> f64 {
    v / a
}

#[cfg(test)]
mod tests {
    use super::*;
    fn near(a: f64, b: f64, tol: f64) {
        assert!(((a - b) / b).abs() < tol, "{a} vs {b}");
    }
    #[test]
    fn isa_500m() {
        let a = isa(500.0);
        near(a.t, 284.9, 0.01);
        near(a.p, 9.55e4, 0.01);
        near(a.rho, 1.16727, 0.005);
        near(a.mu, 1.77e-5, 0.01);
        near(a.nu, 1.52e-5, 0.01);
        near(reynolds(a.rho, 18.0, 0.2042, a.mu), 2.42e5, 0.01);
        near(mach(18.0, a.a), 0.053, 0.02);
    }
    #[test]
    fn isa_msl() {
        let a = isa(0.0);
        near(a.rho, 1.225, 0.001);
        near(a.mu, 1.79e-5, 0.01);
    }
    #[test]
    fn temperature_offset_and_density_altitude() {
        // Standard day: offset 0 is plain ISA and the density altitude is the altitude.
        let std = isa_dt(1500.0, 0.0);
        near(std.rho, isa(1500.0).rho, 1e-12);
        near(density_altitude(std.rho), 1500.0, 1e-6);
        // Hot day (+20 K) at 1500 m: same pressure, lower density, higher density altitude.
        let hot = isa_dt(1500.0, 20.0);
        near(hot.p, std.p, 1e-12);
        near(hot.t, std.t + 20.0, 1e-12);
        near(hot.rho / std.rho, std.t / (std.t + 20.0), 1e-12);
        let da = density_altitude(hot.rho);
        // Rule of thumb: about 36 m (120 ft) of density altitude per kelvin.
        assert!((2100.0..2400.0).contains(&da), "density altitude {da}");
        // Cold day at sea level: denser than ISA, negative density altitude.
        let cold = isa_dt(0.0, -30.0);
        assert!(cold.rho > 1.3 && density_altitude(cold.rho) < -900.0);
        // About 26 % less air at 3000 m than at sea level.
        near(isa(3000.0).rho / isa(0.0).rho, 0.742, 0.005);
    }

    #[test]
    fn isa_nan_safe() {
        assert!(isa(f64::NAN).rho.is_nan());
    }
}
