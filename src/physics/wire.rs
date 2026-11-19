// SPDX-License-Identifier: AGPL-3.0-or-later
//! Shared American Wire Gauge (AWG) copper conductor geometry, temperature-dependent resistance,
//! ampacity, and linear mass density.

/// Copper resistivity at 20 °C [Ω·m].
pub const RHO_CU_20C: f64 = 1.724e-8;
/// Temperature coefficient of copper resistance [1/K] referenced to 20 °C.
pub const ALPHA_CU: f64 = 0.00393;
/// Copper density [kg/m³].
pub const CU_DENSITY_KG_M3: f64 = 8960.0;
/// Reference temperature for `RHO_CU_20C` [°C].
pub const T_REF_C: f64 = 20.0;
/// Default harness conductor operating temperature [°C].
pub const T_HARNESS_DEFAULT_C: f64 = 50.0;
/// Thickest AWG in the shared table.
pub const AWG_MIN: u8 = 4;
/// Thinnest AWG in the shared table.
pub const AWG_MAX: u8 = 28;

/// Standard silicone-insulated UAV wire table: `(awg, typical_ampacity_a, insulation_g_per_m)`.
pub const AWG_TABLE: [(u8, f64, f64); 13] = [
    (28, 3.0, 0.18),
    (26, 4.0, 0.25),
    (24, 6.0, 0.35),
    (22, 9.0, 0.50),
    (20, 12.0, 0.70),
    (18, 20.0, 1.00),
    (16, 30.0, 1.50),
    (14, 45.0, 2.10),
    (12, 65.0, 3.00),
    (10, 95.0, 4.40),
    (8, 130.0, 6.50),
    (6, 180.0, 9.50),
    (4, 250.0, 14.0),
];

/// Bare copper conductor diameter [m], clamped to `AWG_MIN..=AWG_MAX` (4..=28).
pub fn awg_diameter_m(awg: u32) -> f64 {
    let a = awg.clamp(AWG_MIN as u32, AWG_MAX as u32) as f64;
    0.127e-3 * 92f64.powf((36.0 - a) / 39.0)
}

/// Bare copper cross-sectional area [m²].
pub fn awg_area_m2(awg: u32) -> f64 {
    let d = awg_diameter_m(awg);
    std::f64::consts::FRAC_PI_4 * d * d
}

/// Resistance per metre of a single copper conductor [Ω/m].
///
/// Uses `T_REF_C` (20 °C) when `temp_c` is `None` or non-finite.
pub fn resistance_per_m(awg: u32, temp_c: Option<f64>) -> f64 {
    let t = match temp_c {
        Some(t) if t.is_finite() => t,
        _ => T_REF_C,
    };
    let factor = (1.0 + ALPHA_CU * (t - T_REF_C)).max(0.1);
    RHO_CU_20C * factor / awg_area_m2(awg)
}

/// Bare copper mass per metre of a single conductor [kg/m].
pub fn mass_per_m_kg(awg: u32) -> f64 {
    CU_DENSITY_KG_M3 * awg_area_m2(awg)
}

/// Looks up `(awg, ampacity_a, insulation_g_per_m)` in `AWG_TABLE`, falling back to the
/// thickest entry (`4 AWG`) if `awg` is not an even entry in the table.
pub fn table_row(awg: u8) -> (u8, f64, f64) {
    AWG_TABLE
        .iter()
        .copied()
        .find(|r| r.0 == awg)
        .unwrap_or(AWG_TABLE[AWG_TABLE.len() - 1])
}

/// Typical continuous current rating [A] for silicone-insulated UAV wire.
pub fn ampacity_a(awg: u8) -> f64 {
    table_row(awg).1
}

/// Single-conductor mass per metre including silicone insulation [g/m].
pub fn insulated_mass_per_m_g(awg: u8) -> f64 {
    awg_area_m2(awg as u32) * 1e6 * (CU_DENSITY_KG_M3 / 1000.0) + table_row(awg).2
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resistance_matches_legacy_20c_and_50c_values() {
        // Legacy 20 °C table check (12 AWG)
        let d12 = 0.127e-3 * 92f64.powf((36.0 - 12.0) / 39.0);
        let a12 = std::f64::consts::FRAC_PI_4 * d12 * d12;
        let expected_20 = 1.724e-8 / a12;
        assert!((resistance_per_m(12, None) - expected_20).abs() < 1e-12);
        assert!((resistance_per_m(12, Some(20.0)) - expected_20).abs() < 1e-12);

        // Legacy 50 °C harness check (12 AWG, 30 A, 0.5 m, loop = 2)
        let expected_50 = 1.724e-8 * (1.0 + 0.00393 * 30.0) / a12;
        let r50 = resistance_per_m(12, Some(T_HARNESS_DEFAULT_C));
        assert!((r50 - expected_50).abs() < 1e-12);
        let drop = 30.0 * r50 * 0.5 * 2.0;
        assert!((drop - 0.1748).abs() < 0.002, "{drop}");
    }

    #[test]
    fn wider_gauge_range_covers_4_to_28_awg() {
        assert_eq!(AWG_MIN, 4);
        assert_eq!(AWG_MAX, 28);
        assert!(awg_diameter_m(4) > awg_diameter_m(8));
        assert!(awg_diameter_m(26) > awg_diameter_m(28));
        assert_eq!(ampacity_a(4), 250.0);
        assert_eq!(ampacity_a(28), 3.0);
    }
}
