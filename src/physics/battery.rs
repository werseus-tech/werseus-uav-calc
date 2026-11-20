// SPDX-License-Identifier: AGPL-3.0-or-later
//! Battery pack model: chemistry-specific open-circuit voltage (OCV) versus state of charge,
//! terminal voltage under load and constant-power discharge time. Single source for every
//! battery voltage in the calculations, the propulsion curves, the mission energy budget, the
//! power-system sag report, the flight-log capacity estimate and the simulator.
//!
//! # Model
//!
//! The pack is the simplest equivalent circuit that still has a state-of-charge dependent
//! voltage (the "R0" or "internal resistance" model, Plett, *Battery Management Systems,
//! Vol. I: Battery Modeling*, Artech House 2015, ch. 2.1-2.3):
//!
//! ```text
//! V_term = OCV(SoC) - I * R0          SoC = 1 - (charge drawn) / (capacity)
//! ```
//!
//! No RC (diffusion) branches, no hysteresis, no temperature or ageing dependence of OCV or
//! R0 and no Peukert capacity loss. At a constant load power `P` the cell current at each state
//! of charge is the smaller root of `R0 I^2 - OCV I + P = 0`, and the discharge time between
//! two states of charge is `t = Q * integral(dSoC / I(SoC))` ([`PackModel::constant_power_hours`]).
//!
//! # OCV curves (cell volts at 21 points, SoC 0, 0.05, ... 1)
//!
//! **These are representative textbook-level curves, not a measurement of one cell.** They are
//! rested (no-load) values, typical to about +-30-50 mV in the middle of the curve and worse
//! near empty, where OCV depends strongly on the cut-off voltage, rest time and temperature.
//! The shapes follow the published behaviour of each chemistry:
//!
//! * **LiPo** (LiCoO2 / graphite pouch, 4.20 V charge limit): the widely circulated hobby
//!   "LiPo resting voltage per state of charge" chart (4.20 V full, about 3.84 V at 50 %,
//!   3.73 V at 20 %, 3.27 V empty). The mid-range shape agrees with the fitted OCV curve of
//!   a Li-ion polymer cell in M. Chen, G. A. Rincon-Mora, "Accurate electrical battery model
//!   capable of predicting runtime and I-V performance", *IEEE Trans. Energy Conversion*
//!   21(2), 504-511, 2006 (that cell is charged only to about 4.1 V, so its top end is lower).
//! * **LiHV** (high-voltage LiPo, 4.35 V charge limit): **no published table was used.** The
//!   LiPo curve is stretched linearly from its empty point (3.27 V) to the 4.35 V charge limit.
//!   This is a modelling assumption that keeps the LiPo shape.
//! * **Li-ion NMC** (cylindrical 18650 / 21700 power cells such as Molicel P42A, 2.5-4.2 V):
//!   monotone, fairly steep curve without a plateau (about 3.73 V at 50 %, 3.54 V at 20 %,
//!   4.18 V full after rest), the shape reported for NMC / graphite cells in R. Zhang et al.,
//!   "A Comparative Study on Open Circuit Voltage Models for Lithium-ion Batteries",
//!   *Chinese Journal of Mechanical Engineering* 31, 65 (2018), and visible in low-rate
//!   manufacturer discharge curves. Measured OCV data for such cells is openly available from
//!   the CALCE battery group (University of Maryland, <https://calce.umd.edu/data>).
//! * **LiFePO4** (LFP / graphite, 3.6 V charge limit): the characteristic flat plateau
//!   (3.25-3.33 V between 20 % and 85 %) with steep knees at both ends (Zhang et al. 2018;
//!   A123 / LFP manufacturer curves). Because of the plateau, voltage tells little about the
//!   state of charge in the middle of the range.
//!
//! When a cell's nominal voltage differs from the chemistry's usual nominal (e.g. a custom
//! cell entered with 3.85 V on a LiPo curve), the whole curve is scaled by the ratio, so the
//! user's nominal voltage is respected.
//!
//! # Internal resistance
//!
//! When the cell record has no measured resistance, `R0` is set so that the cell sags by
//! [`CELL_SAG_AT_MAX`] of its nominal voltage at its continuous current limit (a rough rule;
//! power cells sag 5-15 % at their rated current).

use crate::library::Chemistry;

/// Cell sag at the cell's continuous current limit, as a fraction of the nominal cell voltage,
/// used when no cell internal resistance is known.
pub const CELL_SAG_AT_MAX: f64 = 0.10;

/// Number of midpoint-rule slices used for the discharge integrals.
const SLICES: usize = 100;

/// SoC grid step of the OCV tables.
const STEP: f64 = 0.05;

/// LiPo (LiCoO2) rested cell OCV [V] at SoC 0, 0.05, ... 1 (see the module notes).
pub const OCV_LIPO: [f64; 21] = [
    3.27, 3.61, 3.69, 3.71, 3.73, 3.75, 3.77, 3.79, 3.80, 3.82, 3.84, 3.85, 3.87, 3.91, 3.95, 3.98,
    4.02, 4.08, 4.11, 4.15, 4.20,
];

/// Li-ion NMC (18650 / 21700) rested cell OCV [V] at SoC 0, 0.05, ... 1.
pub const OCV_NMC: [f64; 21] = [
    3.00, 3.30, 3.43, 3.49, 3.54, 3.58, 3.61, 3.64, 3.67, 3.70, 3.73, 3.77, 3.81, 3.85, 3.89, 3.93,
    3.98, 4.02, 4.07, 4.12, 4.18,
];

/// LiFePO4 rested cell OCV [V] at SoC 0, 0.05, ... 1.
pub const OCV_LFP: [f64; 21] = [
    2.50, 3.00, 3.17, 3.20, 3.22, 3.24, 3.25, 3.26, 3.27, 3.28, 3.285, 3.29, 3.30, 3.305, 3.31,
    3.32, 3.325, 3.33, 3.34, 3.35, 3.45,
];

/// Charge limit of a LiHV cell [V]; the LiPo curve is stretched to it.
pub const LIHV_FULL_V: f64 = 4.35;

/// Chemistry from the free-text field of a cell or pack record ("LiPo", "Li-ion", "LiFePO4",
/// "LiHV", ...). Unknown or empty text falls back to LiPo, the default chemistry of new
/// custom cells and packs.
pub fn chemistry_from_text(text: &str) -> Chemistry {
    let t = text.trim().to_lowercase();
    if t.contains("fe") || t.contains("lfp") {
        Chemistry::LiFePo4
    } else if t.contains("hv") {
        Chemistry::LiHv
    } else if t.contains("ion")
        || t.contains("nmc")
        || t.contains("nca")
        || t.contains("18650")
        || t.contains("21700")
        || t.contains("solid")
    {
        Chemistry::LiIon
    } else {
        Chemistry::LiPo
    }
}

fn interp(table: &[f64; 21], soc: f64) -> f64 {
    let s = if soc.is_finite() {
        soc.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let x = s / STEP;
    let i = (x.floor() as usize).min(19);
    let f = x - i as f64;
    table[i] + (table[i + 1] - table[i]) * f
}

/// Rested open-circuit voltage of one cell [V] of `chem` at state of charge `soc` in [0, 1].
pub fn cell_ocv(chem: Chemistry, soc: f64) -> f64 {
    match chem {
        Chemistry::LiPo => interp(&OCV_LIPO, soc),
        Chemistry::LiHv => {
            let lo = OCV_LIPO[0];
            let v = interp(&OCV_LIPO, soc);
            lo + (v - lo) * (LIHV_FULL_V - lo) / (OCV_LIPO[20] - lo)
        }
        Chemistry::LiIon => interp(&OCV_NMC, soc),
        Chemistry::LiFePo4 => interp(&OCV_LFP, soc),
    }
}

/// Default cell internal resistance [ohm] from the nominal voltage and the continuous current
/// limit ([`CELL_SAG_AT_MAX`] sag at the limit).
pub fn default_cell_r0_ohm(nominal_v: f64, max_cont_a: f64) -> f64 {
    CELL_SAG_AT_MAX * nominal_v.max(0.0) / max_cont_a.max(0.1)
}

/// Cell current [A] that delivers `p_w` at the terminals with open-circuit voltage `ocv` and
/// resistance `r`: the smaller root of `r I^2 - ocv I + p = 0`. `None` if the source cannot
/// deliver that power (`p > ocv^2 / 4r`).
pub fn current_for_power(ocv: f64, r: f64, p_w: f64) -> Option<f64> {
    if !(ocv.is_finite() && ocv > 0.0 && p_w.is_finite()) {
        return None;
    }
    let p = p_w.max(0.0);
    let r = if r.is_finite() { r.max(0.0) } else { 0.0 };
    if r < 1e-12 {
        return Some(p / ocv);
    }
    let disc = ocv * ocv - 4.0 * r * p;
    (disc >= 0.0).then(|| 2.0 * p / (ocv + disc.sqrt()))
}

/// A battery pack: chemistry curve, series count, capacity and internal resistance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PackModel {
    pub chemistry: Chemistry,
    /// Cells in series.
    pub n_series: f64,
    /// Scale of the chemistry curve (cell nominal over the chemistry's nominal, normally 1).
    pub ocv_scale: f64,
    /// Pack capacity [Ah].
    pub capacity_ah: f64,
    /// Pack internal resistance [ohm].
    pub r_ohm: f64,
}

impl Default for PackModel {
    fn default() -> Self {
        Self::new(Chemistry::LiPo, 4.0, 3.7, 5.0, 0.0)
    }
}

impl PackModel {
    /// Pack of `n_series` cells of chemistry `chem` with nominal cell voltage `cell_nominal_v`,
    /// pack capacity `capacity_ah` [Ah] and pack resistance `r_ohm` [ohm].
    pub fn new(
        chem: Chemistry,
        n_series: f64,
        cell_nominal_v: f64,
        capacity_ah: f64,
        r_ohm: f64,
    ) -> Self {
        let fin = |x: f64, d: f64| if x.is_finite() && x > 0.0 { x } else { d };
        let scale =
            (fin(cell_nominal_v, chem.nominal_cell_v()) / chem.nominal_cell_v()).clamp(0.5, 1.5);
        PackModel {
            chemistry: chem,
            n_series: fin(n_series, 1.0).max(1.0),
            ocv_scale: scale,
            capacity_ah: fin(capacity_ah, 0.0),
            r_ohm: if r_ohm.is_finite() {
                r_ohm.max(0.0)
            } else {
                0.0
            },
        }
    }

    /// Nominal pack voltage [V] (series count x scaled chemistry nominal).
    pub fn nominal_v(&self) -> f64 {
        self.n_series * self.ocv_scale * self.chemistry.nominal_cell_v()
    }

    /// Open-circuit pack voltage [V] at state of charge `soc`.
    pub fn ocv(&self, soc: f64) -> f64 {
        self.n_series * self.ocv_scale * cell_ocv(self.chemistry, soc)
    }

    /// Terminal voltage [V] at state of charge `soc` and pack current `i` [A] (discharge > 0).
    pub fn terminal_voltage(&self, soc: f64, i: f64) -> f64 {
        self.ocv(soc) - i * self.r_ohm
    }

    /// State of charge whose open-circuit voltage is `v` (clamped to [0, 1]; on a flat part of
    /// the curve the lowest such state of charge).
    pub fn soc_at_ocv(&self, v: f64) -> f64 {
        if !v.is_finite() || v <= self.ocv(0.0) {
            return 0.0;
        }
        if v >= self.ocv(1.0) {
            return 1.0;
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..50 {
            let mid = 0.5 * (lo + hi);
            if self.ocv(mid) < v {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    /// State of charge at which the open-circuit voltage equals the nominal pack voltage (the
    /// voltage the design calculations quote).
    pub fn nominal_soc(&self) -> f64 {
        self.soc_at_ocv(self.nominal_v())
    }

    /// Open-circuit energy [Wh] between states of charge `soc_lo` and `soc_hi`:
    /// `Q * integral(OCV dSoC)` (no resistive loss).
    pub fn ocv_energy_wh(&self, soc_lo: f64, soc_hi: f64) -> f64 {
        let (a, b) = (soc_lo.clamp(0.0, 1.0), soc_hi.clamp(0.0, 1.0));
        if b <= a {
            return 0.0;
        }
        let h = (b - a) / SLICES as f64;
        let sum: f64 = (0..SLICES)
            .map(|k| self.ocv(a + (k as f64 + 0.5) * h))
            .sum();
        self.capacity_ah * sum * h
    }

    /// Open-circuit energy [Wh] of the top `dod` of the charge (full pack down to `1 - dod`).
    pub fn usable_ocv_wh(&self, dod: f64) -> f64 {
        let d = if dod.is_finite() {
            dod.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.ocv_energy_wh(1.0 - d, 1.0)
    }

    /// Discharge time [h] at a constant terminal power `p_load_w` [W] from full down to
    /// `1 - dod`. Stops early (shorter time) where the pack can no longer deliver the power.
    /// Zero or negative power gives infinity.
    pub fn constant_power_hours(&self, p_load_w: f64, dod: f64) -> f64 {
        if !p_load_w.is_finite() || p_load_w <= 0.0 {
            return f64::INFINITY;
        }
        let d = if dod.is_finite() {
            dod.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let h = d / SLICES as f64;
        let mut t = 0.0;
        for k in 0..SLICES {
            let soc = 1.0 - (k as f64 + 0.5) * h;
            match current_for_power(self.ocv(soc), self.r_ohm, p_load_w) {
                Some(i) if i > 0.0 => t += self.capacity_ah * h / i,
                _ => break,
            }
        }
        t
    }

    /// Energy delivered to the load [Wh] at constant power `p_load_w` from full down to
    /// `1 - dod` (open-circuit energy minus the resistive loss in the pack).
    pub fn delivered_wh(&self, p_load_w: f64, dod: f64) -> f64 {
        let t = self.constant_power_hours(p_load_w, dod);
        if t.is_finite() {
            p_load_w * t
        } else {
            self.usable_ocv_wh(dod)
        }
    }

    /// Pack current [A] that delivers `p_load_w` at state of charge `soc`.
    pub fn current_at(&self, soc: f64, p_load_w: f64) -> Option<f64> {
        current_for_power(self.ocv(soc), self.r_ohm, p_load_w)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL: [Chemistry; 4] = Chemistry::ALL;

    #[test]
    fn curves_are_monotone_and_span_the_published_windows() {
        for c in ALL {
            let mut last = 0.0;
            for k in 0..=200 {
                let v = cell_ocv(c, k as f64 / 200.0);
                assert!(v >= last, "{c:?} not monotone at {k}");
                last = v;
            }
        }
        assert!((cell_ocv(Chemistry::LiPo, 1.0) - 4.20).abs() < 1e-12);
        assert!((cell_ocv(Chemistry::LiHv, 1.0) - 4.35).abs() < 1e-12);
        assert!((cell_ocv(Chemistry::LiHv, 0.0) - 3.27).abs() < 1e-12);
        assert!(cell_ocv(Chemistry::LiIon, 1.0) <= 4.2 && cell_ocv(Chemistry::LiIon, 0.0) >= 2.5);
        // LFP plateau: less than 0.12 V between 20 % and 85 %.
        let plateau = cell_ocv(Chemistry::LiFePo4, 0.85) - cell_ocv(Chemistry::LiFePo4, 0.2);
        assert!(plateau < 0.12, "{plateau}");
        // NMC has no plateau: at least 0.35 V between 20 % and 85 %.
        let nmc = cell_ocv(Chemistry::LiIon, 0.85) - cell_ocv(Chemistry::LiIon, 0.2);
        assert!(nmc > 0.35, "{nmc}");
    }

    #[test]
    fn nominal_voltage_lies_inside_the_curve() {
        for c in ALL {
            let p = PackModel::new(c, 4.0, c.nominal_cell_v(), 5.0, 0.0);
            let s = p.nominal_soc();
            assert!(s > 0.02 && s < 0.6, "{c:?} nominal soc {s}");
            assert!((p.ocv(s) - p.nominal_v()).abs() < 1e-6);
            // The rested curve lies above nominal on average (nominal is a loaded mean).
            assert!(p.ocv_energy_wh(0.0, 1.0) > p.nominal_v() * 5.0 * 0.98);
        }
    }

    #[test]
    fn chemistry_text_parsing() {
        assert_eq!(chemistry_from_text("LiPo"), Chemistry::LiPo);
        assert_eq!(chemistry_from_text("Li-ion"), Chemistry::LiIon);
        assert_eq!(chemistry_from_text("Li-ion Solid"), Chemistry::LiIon);
        assert_eq!(chemistry_from_text("LiFePO4"), Chemistry::LiFePo4);
        assert_eq!(chemistry_from_text("LiHV"), Chemistry::LiHv);
        assert_eq!(chemistry_from_text(""), Chemistry::LiPo);
        assert_eq!(chemistry_from_text("unknown"), Chemistry::LiPo);
    }

    #[test]
    fn terminal_voltage_and_current_for_power() {
        let p = PackModel::new(Chemistry::LiPo, 4.0, 3.7, 5.0, 0.02);
        let i = p.current_at(0.5, 200.0).unwrap();
        let v = p.terminal_voltage(0.5, i);
        assert!((v * i - 200.0).abs() < 1e-9);
        assert!((p.ocv(0.5) - v - i * 0.02).abs() < 1e-12);
        // Beyond the maximum power transfer point nothing is delivered.
        let p_max = p.ocv(0.5).powi(2) / (4.0 * 0.02);
        assert!(p.current_at(0.5, 1.01 * p_max).is_none());
    }

    #[test]
    fn constant_power_time_without_resistance_is_ocv_energy_over_power() {
        let p = PackModel::new(Chemistry::LiIon, 6.0, 3.6, 4.2, 0.0);
        let e = p.usable_ocv_wh(0.8);
        let t = p.constant_power_hours(100.0, 0.8);
        // Midpoint rule on 1/OCV vs OCV: equal to well within 0.5 %.
        assert!((t * 100.0 / e - 1.0).abs() < 5e-3, "{t} {e}");
        // Resistance only shortens the time.
        let r = PackModel { r_ohm: 0.05, ..p };
        assert!(r.constant_power_hours(100.0, 0.8) < t);
        assert!(r.delivered_wh(100.0, 0.8) < e);
    }

    #[test]
    fn ocv_energy_matches_an_analytic_linear_check() {
        // Over 0.5..1 the LiPo table is piecewise linear; trapezoid by hand.
        let p = PackModel::new(Chemistry::LiPo, 1.0, 3.7, 1.0, 0.0);
        let mut trap = 0.0;
        for k in 10..20 {
            trap += 0.5 * (OCV_LIPO[k] + OCV_LIPO[k + 1]) * STEP;
        }
        assert!((p.ocv_energy_wh(0.5, 1.0) - trap).abs() < 1e-3);
    }

    #[test]
    fn scaled_custom_nominal_scales_the_curve() {
        let p = PackModel::new(Chemistry::LiPo, 1.0, 3.7 * 1.02, 1.0, 0.0);
        assert!((p.ocv(1.0) - 4.2 * 1.02).abs() < 1e-9);
    }

    #[test]
    fn degenerate_inputs_are_safe() {
        let p = PackModel::new(Chemistry::LiPo, f64::NAN, f64::NAN, f64::NAN, f64::NAN);
        assert!(p.ocv(0.5).is_finite());
        assert_eq!(p.constant_power_hours(0.0, 0.8), f64::INFINITY);
        assert_eq!(p.constant_power_hours(10.0, 0.8), 0.0);
        assert_eq!(p.soc_at_ocv(f64::NAN), 0.0);
    }
}
