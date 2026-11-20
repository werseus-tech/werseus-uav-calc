// SPDX-License-Identifier: AGPL-3.0-or-later
//! Central registry of engineering formulas, symbols, units, substitutions, and metadata.

use super::markup;
use crate::calc::{Model, performance};
use crate::project::Project;

/// Logical section under which a formula is grouped in the formula viewer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FormulaSection {
    Mission,
    Weight,
    Geometry,
    Aero,
    DesignPoint,
    Endurance,
    Propulsion,
    Stability,
    Structure,
    MrFrame,
    MrPropulsion,
    MrBattery,
    MrCg,
}

/// Metadata for one symbol appearing in a formula.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SymbolDoc {
    pub symbol: &'static str,
    pub meaning_key: &'static str,
    pub unit: &'static str,
}

/// Complete documentation and numeric substitution builder for a formula.
pub struct Formula {
    pub id: &'static str,
    pub section: FormulaSection,
    pub name_key: &'static str,
    pub plain_key: &'static str,
    /// Plain one-line Unicode form of the formula.
    pub formula: &'static str,
    /// Textbook markup of the formula (see [`markup`]); lines separated by a double backslash.
    pub tex: &'static str,
    pub result_unit: &'static str,
    pub symbols: &'static [SymbolDoc],
    pub assumptions_key: &'static str,
    pub limits_key: &'static str,
    pub source_key: &'static str,
    /// Optional practical design target or everyday tip, shown from Advanced upwards.
    pub tip_key: Option<&'static str>,
    /// Optional formula-heavy extra explanation, shown at Expert level only.
    pub deep_key: Option<&'static str>,
    /// Builds the numeric substitution as markup (see [`markup`]).
    pub substitute_markup: fn(&Project, &Model) -> String,
}

impl Formula {
    /// Numeric substitution as one line of plain Unicode text.
    pub fn substitute(&self, p: &Project, m: &Model) -> String {
        markup::plain_of(&(self.substitute_markup)(p, m))
    }
}

const SYM_F01: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "T₀",
        meaning_key: "formula.f01.sym.0",
        unit: "K",
    },
    SymbolDoc {
        symbol: "L",
        meaning_key: "formula.f01.sym.1",
        unit: "K/m",
    },
    SymbolDoc {
        symbol: "h",
        meaning_key: "formula.f01.sym.2",
        unit: "m",
    },
    SymbolDoc {
        symbol: "T",
        meaning_key: "formula.f01.sym.3",
        unit: "K",
    },
];

const SYM_F02: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "p₀",
        meaning_key: "formula.f02.sym.0",
        unit: "Pa",
    },
    SymbolDoc {
        symbol: "g/(R·L)",
        meaning_key: "formula.f02.sym.1",
        unit: "-",
    },
    SymbolDoc {
        symbol: "p",
        meaning_key: "formula.f02.sym.2",
        unit: "Pa",
    },
];

const SYM_F03: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "R",
        meaning_key: "formula.f03.sym.0",
        unit: "J/(kg·K)",
    },
    SymbolDoc {
        symbol: "ρ",
        meaning_key: "formula.f03.sym.1",
        unit: "kg/m³",
    },
];

const SYM_F04: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "μ₀, S_μ",
        meaning_key: "formula.f04.sym.0",
        unit: "Pa·s, K",
    },
    SymbolDoc {
        symbol: "μ",
        meaning_key: "formula.f04.sym.1",
        unit: "Pa·s",
    },
];

const SYM_F05: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "γ",
        meaning_key: "formula.f05.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "a, M",
        meaning_key: "formula.f05.sym.1",
        unit: "m/s",
    },
];

const SYM_F06: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "ρ",
        meaning_key: "formula.f06.sym.0",
        unit: "kg/m³",
    },
    SymbolDoc {
        symbol: "V",
        meaning_key: "formula.f06.sym.1",
        unit: "m/s",
    },
    SymbolDoc {
        symbol: "c",
        meaning_key: "formula.f06.sym.2",
        unit: "m",
    },
    SymbolDoc {
        symbol: "μ",
        meaning_key: "formula.f06.sym.3",
        unit: "Pa·s",
    },
];

const SYM_F07: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "N_cells",
        meaning_key: "formula.f07.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "k_overhead",
        meaning_key: "formula.f07.sym.1",
        unit: "-",
    },
    SymbolDoc {
        symbol: "DoD",
        meaning_key: "formula.f07.sym.2",
        unit: "-",
    },
];

const SYM_F08: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "S",
        meaning_key: "formula.f08.sym.0",
        unit: "m²",
    },
    SymbolDoc {
        symbol: "t/c",
        meaning_key: "formula.f08.sym.1",
        unit: "-",
    },
    SymbolDoc {
        symbol: "A_wet,w",
        meaning_key: "formula.f08.sym.2",
        unit: "m²",
    },
];

const SYM_F09: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "t_wall",
        meaning_key: "formula.f09.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "ρ_mat",
        meaning_key: "formula.f09.sym.1",
        unit: "kg/m³",
    },
    SymbolDoc {
        symbol: "k_int",
        meaning_key: "formula.f09.sym.2",
        unit: "-",
    },
];

const SYM_F10: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "d_out, d_in",
        meaning_key: "formula.f10.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "l_spar",
        meaning_key: "formula.f10.sym.1",
        unit: "m",
    },
    SymbolDoc {
        symbol: "ρ_cf",
        meaning_key: "formula.f10.sym.2",
        unit: "kg/m³",
    },
];

const SYM_F11: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "W",
        meaning_key: "formula.f11.sym.0",
        unit: "N",
    },
    SymbolDoc {
        symbol: "f_batt",
        meaning_key: "formula.f11.sym.1",
        unit: "-",
    },
];

const SYM_F12: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "b",
        meaning_key: "formula.f12.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "S",
        meaning_key: "formula.f12.sym.1",
        unit: "m²",
    },
    SymbolDoc {
        symbol: "AR",
        meaning_key: "formula.f12.sym.2",
        unit: "-",
    },
];

const SYM_F13: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "λ",
        meaning_key: "formula.f13.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "c_r, c_t",
        meaning_key: "formula.f13.sym.1",
        unit: "m",
    },
];

const SYM_F14: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "MAC",
        meaning_key: "formula.f14.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "y_mac",
        meaning_key: "formula.f14.sym.1",
        unit: "m",
    },
];

const SYM_F15: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "W",
        meaning_key: "formula.f15.sym.0",
        unit: "N",
    },
    SymbolDoc {
        symbol: "W/S",
        meaning_key: "formula.f15.sym.1",
        unit: "N/m²",
    },
];

const SYM_F16: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "S_h, S_v",
        meaning_key: "formula.f16.sym.0",
        unit: "m²",
    },
    SymbolDoc {
        symbol: "l_h, l_v",
        meaning_key: "formula.f16.sym.1",
        unit: "m",
    },
    SymbolDoc {
        symbol: "V_H, V_V",
        meaning_key: "formula.f16.sym.2",
        unit: "-",
    },
];

const SYM_F17: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "Clα",
        meaning_key: "formula.f17.sym.0",
        unit: "1/rad",
    },
    SymbolDoc {
        symbol: "AR",
        meaning_key: "formula.f17.sym.1",
        unit: "-",
    },
    SymbolDoc {
        symbol: "CLα",
        meaning_key: "formula.f17.sym.2",
        unit: "1/rad",
    },
];

const SYM_F18: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "e",
        meaning_key: "formula.f18.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "k",
        meaning_key: "formula.f18.sym.1",
        unit: "-",
    },
];

const SYM_F19: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "Re",
        meaning_key: "formula.f19.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "Cf",
        meaning_key: "formula.f19.sym.1",
        unit: "-",
    },
];

const SYM_F20: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "FF",
        meaning_key: "formula.f20.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "Q",
        meaning_key: "formula.f20.sym.1",
        unit: "-",
    },
    SymbolDoc {
        symbol: "CD_misc",
        meaning_key: "formula.f20.sym.2",
        unit: "-",
    },
];

const SYM_F21: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "(L/D)_max",
        meaning_key: "formula.f21.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "CL_cr",
        meaning_key: "formula.f21.sym.1",
        unit: "-",
    },
];

const SYM_F22: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "CL_max",
        meaning_key: "formula.f22.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "(W/S)_max",
        meaning_key: "formula.f22.sym.1",
        unit: "N/m²",
    },
];

const SYM_F23: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "η_prop",
        meaning_key: "formula.f23.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "(P/W)_cr",
        meaning_key: "formula.f23.sym.1",
        unit: "W/N",
    },
];

const SYM_F24: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "R/C",
        meaning_key: "formula.f24.sym.0",
        unit: "m/s",
    },
    SymbolDoc {
        symbol: "V_y",
        meaning_key: "formula.f24.sym.1",
        unit: "m/s",
    },
];

const SYM_F25: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "n",
        meaning_key: "formula.f25.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "φ",
        meaning_key: "formula.f25.sym.1",
        unit: "°",
    },
];

const SYM_F26: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "a_launch",
        meaning_key: "formula.f26.sym.0",
        unit: "m/s²",
    },
    SymbolDoc {
        symbol: "γ",
        meaning_key: "formula.f26.sym.1",
        unit: "°",
    },
    SymbolDoc {
        symbol: "(L/D)_launch",
        meaning_key: "formula.f26.sym.2",
        unit: "-",
    },
];

const SYM_F27: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "E_usable",
        meaning_key: "formula.f27.sym.0",
        unit: "J",
    },
    SymbolDoc {
        symbol: "η_total",
        meaning_key: "formula.f27.sym.1",
        unit: "-",
    },
    SymbolDoc {
        symbol: "P_hotel",
        meaning_key: "formula.f27.sym.2",
        unit: "W",
    },
    SymbolDoc {
        symbol: "W",
        meaning_key: "formula.f27.sym.3",
        unit: "N",
    },
];

const SYM_F28: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "P_prop_elec",
        meaning_key: "formula.f28.sym.0",
        unit: "W",
    },
    SymbolDoc {
        symbol: "t",
        meaning_key: "formula.f28.sym.1",
        unit: "h",
    },
];

const SYM_F29: &[SymbolDoc] = &[SymbolDoc {
    symbol: "V_range",
    meaning_key: "formula.f29.sym.0",
    unit: "m/s",
}];

const SYM_F30: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "V_loiter",
        meaning_key: "formula.f30.sym.0",
        unit: "m/s",
    },
    SymbolDoc {
        symbol: "V_stall",
        meaning_key: "formula.f30.sym.1",
        unit: "m/s",
    },
];

const SYM_F31: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "T",
        meaning_key: "formula.f31.sym.0",
        unit: "N",
    },
    SymbolDoc {
        symbol: "A_prop",
        meaning_key: "formula.f31.sym.1",
        unit: "m²",
    },
    SymbolDoc {
        symbol: "FM",
        meaning_key: "formula.f31.sym.2",
        unit: "-",
    },
];

const SYM_F32: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "η_mot, η_esc",
        meaning_key: "formula.f32.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "I_peak",
        meaning_key: "formula.f32.sym.1",
        unit: "A",
    },
];

const SYM_F33: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "M_tip,max",
        meaning_key: "formula.f33.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "a, D_prop",
        meaning_key: "formula.f33.sym.1",
        unit: "m/s, m",
    },
];

const SYM_F34: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "pitch",
        meaning_key: "formula.f34.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "slip",
        meaning_key: "formula.f34.sym.1",
        unit: "-",
    },
];

const SYM_F35: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "m_i",
        meaning_key: "formula.f35.sym.0",
        unit: "kg",
    },
    SymbolDoc {
        symbol: "x_i",
        meaning_key: "formula.f35.sym.1",
        unit: "m",
    },
];

const SYM_F36: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "x_ac,w",
        meaning_key: "formula.f36.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "dε/dα",
        meaning_key: "formula.f36.sym.1",
        unit: "-",
    },
    SymbolDoc {
        symbol: "x_np",
        meaning_key: "formula.f36.sym.2",
        unit: "m",
    },
];

const SYM_F37: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "SM",
        meaning_key: "formula.f37.sym.0",
        unit: "%",
    },
    SymbolDoc {
        symbol: "band",
        meaning_key: "formula.f37.sym.1",
        unit: "%",
    },
];

const SYM_F38: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "x_cg,target",
        meaning_key: "formula.f38.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "x_batt",
        meaning_key: "formula.f38.sym.1",
        unit: "m",
    },
];

const SYM_F39: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "n_ult",
        meaning_key: "formula.f39.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "W, b",
        meaning_key: "formula.f39.sym.1",
        unit: "N, m",
    },
    SymbolDoc {
        symbol: "b/(3π)",
        meaning_key: "formula.f39.sym.2",
        unit: "m",
    },
];

const SYM_F40: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "d_out, d_in",
        meaning_key: "formula.f40.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "Z",
        meaning_key: "formula.f40.sym.1",
        unit: "m³",
    },
    SymbolDoc {
        symbol: "σ",
        meaning_key: "formula.f40.sym.2",
        unit: "Pa",
    },
];

const SYM_F41: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "σ_allow",
        meaning_key: "formula.f41.sym.0",
        unit: "Pa",
    },
    SymbolDoc {
        symbol: "MS",
        meaning_key: "formula.f41.sym.1",
        unit: "-",
    },
];

const SYM_F43: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "D_frame",
        meaning_key: "formula.f43.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "n",
        meaning_key: "formula.f43.sym.1",
        unit: "-",
    },
    SymbolDoc {
        symbol: "S_adj",
        meaning_key: "formula.f43.sym.2",
        unit: "m",
    },
];

const SYM_F44: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "δ_clearance",
        meaning_key: "formula.f44.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "D_prop,max",
        meaning_key: "formula.f44.sym.1",
        unit: "m",
    },
];

const SYM_F45: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "R_plate",
        meaning_key: "formula.f45.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "L_arm",
        meaning_key: "formula.f45.sym.1",
        unit: "m",
    },
];

const SYM_F46: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "T_kol",
        meaning_key: "formula.f46.sym.0",
        unit: "N",
    },
    SymbolDoc {
        symbol: "A",
        meaning_key: "formula.f46.sym.1",
        unit: "m²",
    },
    SymbolDoc {
        symbol: "κ_int",
        meaning_key: "formula.f46.sym.2",
        unit: "-",
    },
];

const SYM_F47: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "FM",
        meaning_key: "formula.f47.sym.0",
        unit: "-",
    },
    SymbolDoc {
        symbol: "η_mot, η_esc",
        meaning_key: "formula.f47.sym.1",
        unit: "-",
    },
    SymbolDoc {
        symbol: "Throttle_hover",
        meaning_key: "formula.f47.sym.2",
        unit: "%",
    },
];

const SYM_F48: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "E_usable",
        meaning_key: "formula.f48.sym.0",
        unit: "Wh",
    },
    SymbolDoc {
        symbol: "P_hover_elec",
        meaning_key: "formula.f48.sym.1",
        unit: "W",
    },
    SymbolDoc {
        symbol: "P_avionics",
        meaning_key: "formula.f48.sym.2",
        unit: "W",
    },
];

const SYM_F49: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "v_i(V)",
        meaning_key: "formula.f49.sym.0",
        unit: "m/s",
    },
    SymbolDoc {
        symbol: "f",
        meaning_key: "formula.f49.sym.1",
        unit: "m²",
    },
    SymbolDoc {
        symbol: "P_cruise",
        meaning_key: "formula.f49.sym.2",
        unit: "W",
    },
];

const SYM_F50: &[SymbolDoc] = &[
    SymbolDoc {
        symbol: "x_geom, y_geom",
        meaning_key: "formula.f50.sym.0",
        unit: "m",
    },
    SymbolDoc {
        symbol: "x_cg, y_cg",
        meaning_key: "formula.f50.sym.1",
        unit: "m",
    },
    SymbolDoc {
        symbol: "Δ_cg",
        meaning_key: "formula.f50.sym.2",
        unit: "m",
    },
];

// Markup builders for the numeric substitutions (see `crate::formulas::markup`).

fn frac(num: impl AsRef<str>, den: impl AsRef<str>) -> String {
    format!(r"\frac{{{}}}{{{}}}", num.as_ref(), den.as_ref())
}

fn sqrt(x: impl AsRef<str>) -> String {
    format!(r"\sqrt{{{}}}", x.as_ref())
}

fn pow(base: impl AsRef<str>, exp: impl AsRef<str>) -> String {
    format!("{}^{{{}}}", base.as_ref(), exp.as_ref())
}

fn paren(x: impl AsRef<str>) -> String {
    format!("({})", x.as_ref())
}

/// A unit after a number, separated by a thin space.
fn unit(u: &str) -> String {
    format!(r"\,\text{{{}}}", markup::escape_text(u))
}

/// Upright text.
fn txt(s: impl AsRef<str>) -> String {
    format!(r"\text{{{}}}", markup::escape_text(s.as_ref()))
}

/// A remark after a result, e.g. "(15.0 min)".
fn note(s: impl AsRef<str>) -> String {
    format!(r"\;{}", txt(s))
}

/// Scientific notation as "1.234 × 10^-5" markup.
fn sci(x: f64, decimals: usize) -> String {
    let s = format!("{x:.decimals$e}");
    match s.split_once('e') {
        Some((mant, "0")) => mant.to_string(),
        Some((mant, exp)) => format!(r"{mant} \times 10^{{{exp}}}"),
        None => s,
    }
}

/// Fixed-decimals number that never shows a negative zero ("-0.0").
fn num(x: f64, decimals: usize) -> String {
    let s = format!("{x:.decimals$}");
    if s.starts_with('-') && s.chars().all(|c| matches!(c, '-' | '0' | '.')) {
        s[1..].to_string()
    } else {
        s
    }
}

fn sub_f01(p: &Project, m: &Model) -> String {
    let a = &m.atmo;
    format!(
        r"T = 288.15 - 0.0065 \cdot {:.0} = {:.1}{}{}",
        p.h,
        a.t,
        unit("K"),
        note(format!("({:.1} °C)", a.t - 273.15))
    )
}

fn sub_f02(p: &Project, m: &Model) -> String {
    let a = &m.atmo;
    let inner = paren(format!(
        "1 - {}",
        frac(format!(r"0.0065 \cdot {:.0}", p.h), "288.15")
    ));
    format!(
        r"p = 101325 \cdot {} = {:.0}{}",
        pow(inner, "5.256"),
        a.p,
        unit("Pa")
    )
}

fn sub_f03(_p: &Project, m: &Model) -> String {
    let a = &m.atmo;
    format!(
        "ρ = {} = {:.4}{}",
        frac(format!("{:.0}", a.p), format!(r"287.05 \cdot {:.1}", a.t)),
        a.rho,
        unit("kg/m³")
    )
}

fn sub_f04(_p: &Project, m: &Model) -> String {
    let a = &m.atmo;
    format!(
        r"μ = {} \cdot {} \cdot {} = {}{}",
        sci(1.7894e-5, 4),
        pow(paren(frac(format!("{:.1}", a.t), "288.15")), "1.5"),
        frac("398.55", format!("{:.1} + 110.4", a.t)),
        sci(a.mu, 3),
        unit("Pa·s")
    )
}

fn sub_f05(p: &Project, m: &Model) -> String {
    let a = &m.atmo;
    format!(
        r"a = {} = {:.1}{} \\ M = {} = {:.3}",
        sqrt(format!(r"1.4 \cdot 287.05 \cdot {:.1}", a.t)),
        a.a,
        unit("m/s"),
        frac(format!("{:.1}", p.v_cr), format!("{:.1}", a.a)),
        m.aero.mach
    )
}

fn sub_f06(p: &Project, m: &Model) -> String {
    let a = &m.atmo;
    format!(
        "Re = {} = {}",
        frac(
            format!(r"{:.4} \cdot {:.1} \cdot {:.4}", a.rho, p.v_cr, m.wing.mac),
            sci(a.mu, 3)
        ),
        sci(m.aero.re_wing, 2)
    )
}

fn sub_f07(p: &Project, m: &Model) -> String {
    let w = &m.weight;
    format!(
        r"m_{{batt}} = {} \cdot {:.3}{} \cdot {:.2} = {:.3}{}{} \\ E_{{usable}} = {:.1}{} \cdot {:.2} = {:.1}{}",
        w.n_cells,
        m.cell.mass_g / 1000.0,
        unit("kg"),
        p.pack_overhead,
        w.m_battery,
        unit("kg"),
        note(format!("({} g)", (w.m_battery * 1000.0) as i64)),
        w.pack_wh,
        unit("Wh"),
        p.dod,
        performance::e_usable_j(&m.perf_in) / 3600.0,
        unit("Wh")
    )
}

fn sub_f08(p: &Project, m: &Model) -> String {
    format!(
        r"A_{{wet,w}} = 2 \cdot {:.3} \cdot (1 + 0.2 \cdot {:.2}) = {:.3}{}",
        p.s,
        p.tc_w,
        m.weight.a_wet_w,
        unit("m²")
    )
}

fn sub_f09(p: &Project, m: &Model) -> String {
    let w = &m.weight;
    format!(
        r"m_{{shell}} = {:.3} \cdot {:.5} \cdot {:.0} \cdot {:.2} = {:.3}{}{}",
        w.a_wet_w,
        p.t_wall,
        p.rho_mat,
        p.k_infill,
        w.m_shell,
        unit("kg"),
        note(format!("({} g)", (w.m_shell * 1000.0) as i64))
    )
}

fn sub_f10(p: &Project, m: &Model) -> String {
    let w = &m.weight;
    format!(
        r"m_{{spar}} = {} \cdot ({} - {}) \cdot {:.3} \cdot {:.0} = {:.3}{}{}",
        frac("π", "4"),
        pow(format!("{:.3}", p.d_spar_o), "2"),
        pow(format!("{:.3}", p.d_spar_i), "2"),
        p.l_spar,
        p.rho_cf,
        w.m_spar,
        unit("kg"),
        note(format!("({:.1} g)", w.m_spar * 1000.0))
    )
}

/// Formats a percentage the way the active language writes it: "%12.5" (Turkish) or "12.5%" (English).
fn pct(value: f64, decimals: usize) -> String {
    match crate::i18n::current_lang() {
        crate::i18n::Lang::Tr => format!("%{}", num(value, decimals)),
        crate::i18n::Lang::En => format!("{}%", num(value, decimals)),
    }
}

fn sub_f11(p: &Project, m: &Model) -> String {
    let w = &m.weight;
    format!(
        "MTOW = {:.3} + {:.3} + {:.3} + {:.3} + {:.3} + {:.3} = {:.3}{}{}",
        p.m_payload,
        p.m_avionics,
        p.m_propulsion,
        p.m_fuse_tail,
        w.m_wing,
        w.m_battery,
        w.m_mtow,
        unit("kg"),
        note(format!(
            "(W = {:.2} N, f_batt = {})",
            w.w,
            pct(w.f_batt * 100.0, 1)
        ))
    )
}

fn sub_f12(p: &Project, m: &Model) -> String {
    format!(
        "AR = {} = {:.2}",
        frac(pow(format!("{:.3}", p.b), "2"), format!("{:.3}", p.s)),
        m.wing.ar
    )
}

fn sub_f13(p: &Project, m: &Model) -> String {
    let w = &m.wing;
    format!(
        r"c_r = {} = {:.3}{}{} \\ c_t = {:.2} \cdot {:.3} = {:.3}{}{}",
        frac(
            format!(r"2 \cdot {:.3}", p.s),
            format!(r"{:.2} \cdot (1 + {:.2})", p.b, p.taper)
        ),
        w.c_r,
        unit("m"),
        note(format!("({} mm)", (w.c_r * 1000.0) as i64)),
        p.taper,
        w.c_r,
        w.c_t,
        unit("m"),
        note(format!("({} mm)", (w.c_t * 1000.0) as i64))
    )
}

fn sub_f14(p: &Project, m: &Model) -> String {
    let w = &m.wing;
    format!(
        r"MAC = {} \cdot {:.3} \cdot {} = {:.4}{}{} \\ y_{{mac}} = {}{}",
        frac("2", "3"),
        w.c_r,
        frac(
            format!("1 + {:.2} + {:.3}", p.taper, p.taper * p.taper),
            format!("1 + {:.2}", p.taper)
        ),
        w.mac,
        unit("m"),
        note(format!("({} mm)", (w.mac * 1000.0) as i64)),
        (w.y_mac * 1000.0) as i64,
        unit("mm")
    )
}

fn sub_f15(p: &Project, m: &Model) -> String {
    format!(
        "W/S = {} = {:.1}{}{}",
        frac(format!("{:.2}", m.weight.w), format!("{:.3}", p.s)),
        m.ws,
        unit("N/m²"),
        note(format!(
            "({:.2} kg/m²)",
            m.ws / crate::physics::constants::G0
        ))
    )
}

fn sub_f16(p: &Project, m: &Model) -> String {
    let w = &m.wing;
    let t = &m.tail;
    format!(
        r"V_H = {} = {:.3} \\ V_V = {} = {:.4}",
        frac(
            format!(r"{:.4} \cdot {:.3}", t.s_h_eff, p.l_h),
            format!(r"{:.3} \cdot {:.4}", p.s, w.mac)
        ),
        t.v_h,
        frac(
            format!(r"{:.4} \cdot {:.3}", t.s_v_eff, p.l_v),
            format!(r"{:.3} \cdot {:.2}", p.s, p.b)
        ),
        t.v_v
    )
}

fn sub_f17(p: &Project, m: &Model) -> String {
    let a = &m.aero;
    let ratio = frac(
        format!("{:.3}", p.cl_alpha_2d),
        format!(r"π \cdot {:.1}", m.wing.ar),
    );
    let den = format!(
        "{} + {}",
        sqrt(format!("1 + {}", pow(paren(&ratio), "2"))),
        ratio
    );
    format!(
        r"C_{{L\alpha}} = {} = {:.3}{}{}",
        frac(format!("{:.3}", p.cl_alpha_2d), den),
        a.cla_w,
        unit("1/rad"),
        note(format!("({:.4} 1/°)", a.cla_w.to_radians()))
    )
}

fn sub_f18(_p: &Project, m: &Model) -> String {
    let a = &m.aero;
    format!(
        r"e = {} = {:.3} \\ k = {} = {:.4}",
        frac("1", format!(r"1.05 + 0.007 \cdot π \cdot {:.2}", m.wing.ar)),
        a.e,
        frac("1", format!(r"π \cdot {:.3} \cdot {:.2}", a.e, m.wing.ar)),
        a.k
    )
}

fn sub_f19(_p: &Project, m: &Model) -> String {
    let a = &m.aero;
    format!(
        "C_f = {} = {:.5}",
        frac(
            "0.455",
            pow(paren(format!(r"\log_{{10}} {}", sci(a.re_wing, 2))), "2.58")
        ),
        a.items.first().map(|x| x.cf).unwrap_or(0.0)
    )
}

fn sub_f20(_p: &Project, m: &Model) -> String {
    format!(
        "C_{{D0}} = {:.5}{}",
        m.aero.cd0,
        note(format!(
            "({})",
            crate::i18n::t("formula.eval.parasite_drag")
        ))
    )
}

fn sub_f21(p: &Project, m: &Model) -> String {
    let a = &m.aero;
    format!(
        r"(L/D)_{{max}} = {} = {:.1} \\ C_{{L,cr}} = {} = {:.3}",
        frac(
            "1",
            format!(
                r"2 \cdot {}",
                sqrt(format!(r"{:.4} \cdot {:.4}", a.cd0, a.k))
            )
        ),
        a.ld_max,
        frac(
            format!(r"2 \cdot {:.1}", m.ws),
            format!(
                r"{:.3} \cdot {}",
                m.atmo.rho,
                pow(format!("{:.1}", p.v_cr), "2")
            )
        ),
        2.0 * m.ws / (m.atmo.rho * p.v_cr * p.v_cr)
    )
}

fn sub_f22(p: &Project, m: &Model) -> String {
    let c = &m.cons;
    format!(
        r"V_{{stall}} = {} = {:.2}{}{} \\ (W/S)_{{max}} = 0.5 \cdot {:.3} \cdot {} \cdot {:.3} = {:.1}{}",
        sqrt(frac(
            format!(r"2 \cdot {:.1}", c.ws),
            format!(r"{:.3} \cdot {:.3}", m.atmo.rho, m.aero.cl_max)
        )),
        c.v_stall,
        unit("m/s"),
        note(format!(
            "({} ≤ {:.1})",
            crate::i18n::t("formula.eval.req"),
            p.v_stall_req
        )),
        m.atmo.rho,
        pow(format!("{:.1}", p.v_stall_req), "2"),
        m.aero.cl_max,
        c.ws_max,
        unit("N/m²")
    )
}

fn sub_f23(p: &Project, m: &Model) -> String {
    let c = &m.cons;
    format!(
        r"(P/W)_{{cr}} = {} \cdot ({} + {:.4} \cdot {:.3}) = {:.2}{}",
        frac(format!("{:.1}", p.v_cr), format!("{:.2}", p.eta_p_cr)),
        frac(format!("{:.4}", m.aero.cd0), format!("{:.3}", c.cruise.cl)),
        m.aero.k,
        c.cruise.cl,
        c.cruise.pw,
        unit("W/N")
    )
}

fn sub_f24(p: &Project, m: &Model) -> String {
    let c = &m.cons;
    format!(
        r"(P/W)_{{climb}} = {} \cdot [{:.1} + {:.1} \cdot ({} + {:.4} \cdot {:.2})] = {:.2}{}",
        frac("1", format!("{:.2}", p.eta_p_climb)),
        p.rc,
        p.v_y,
        frac(format!("{:.4}", m.aero.cd0), format!("{:.2}", c.climb.cl)),
        m.aero.k,
        c.climb.cl,
        c.climb.pw,
        unit("W/N")
    )
}

fn sub_f25(p: &Project, m: &Model) -> String {
    let c = &m.cons;
    format!(
        r"(P/W)_{{turn}} = {} \cdot [{} + {:.4} \cdot {} \cdot {:.2}] = {:.2}{}",
        frac(format!("{:.1}", p.v_turn), format!("{:.2}", p.eta_p_cr)),
        frac(format!("{:.4}", m.aero.cd0), format!("{:.2}", c.turn.cl)),
        m.aero.k,
        pow(
            format!("{:.2}", 1.0 / p.phi_turn_deg.to_radians().cos()),
            "2"
        ),
        c.turn.cl,
        c.turn.pw,
        unit("W/N")
    )
}

fn sub_f26(p: &Project, m: &Model) -> String {
    let c = &m.cons;
    format!(
        r"T/W = {} + \sin({:.0}°) + {} = {:.3}{}",
        frac(format!("{:.1}", p.a_launch), "9.81"),
        p.gamma_launch_deg,
        frac("1", format!("{:.1}", c.launch.ld)),
        c.launch_tw,
        note(format!("(P/W = {:.2} W/N)", c.launch.pw))
    )
}

fn sub_f27(p: &Project, m: &Model) -> String {
    format!(
        r"R = {:.0}{} \cdot {:.3} \cdot {} \cdot {} = {:.1}{}",
        performance::e_usable_j(&m.perf_in),
        unit("J"),
        performance::eta_pt(&m.perf_in),
        frac(
            format!("{:.1}", m.perf_cr.ld),
            format!("{:.2}{}", m.weight.w, unit("N"))
        ),
        frac(
            "1",
            format!(
                "1 + {}",
                frac(
                    format!("{:.1}", p.p_hotel),
                    format!("{:.1}", m.perf_cr.p_prop_elec)
                )
            )
        ),
        m.perf_cr.range_km(),
        unit("km")
    )
}

fn sub_f28(p: &Project, m: &Model) -> String {
    format!(
        "t = {} = {:.2}{}{}",
        frac(
            format!(
                "{:.1}{}",
                performance::e_usable_j(&m.perf_in) / 3600.0,
                unit("Wh")
            ),
            format!(
                "{:.1}{} + {:.1}{}",
                m.perf_cr.p_prop_elec,
                unit("W"),
                p.p_hotel,
                unit("W")
            )
        ),
        m.perf_cr.endurance_h(),
        unit(crate::i18n::t("ui.unit.h")),
        note(format!(
            "({:.1} {})",
            m.perf_cr.endurance_h() * 60.0,
            crate::i18n::t("ui.unit.min")
        ))
    )
}

fn sub_f29(_p: &Project, m: &Model) -> String {
    format!(
        "V_{{range}} = {} = {:.1}{}{}",
        sqrt(frac(
            format!(r"2 \cdot {:.1}", m.ws),
            format!(
                r"{:.3} \cdot {}",
                m.atmo.rho,
                sqrt(frac(
                    format!("{:.4}", m.aero.cd0),
                    format!("{:.4}", m.aero.k)
                ))
            )
        )),
        m.aero.v_range,
        unit("m/s"),
        note(format!("({:.1} km/h)", m.aero.v_range * 3.6))
    )
}

fn sub_f30(_p: &Project, m: &Model) -> String {
    format!(
        r"V_{{loiter}} = 1.2 \cdot {:.2} = {:.1}{}{}",
        m.aero.v_stall,
        m.aero.v_end,
        unit("m/s"),
        note(format!(
            "({:.1} km/h) [{}: {:.1} m/s]",
            m.aero.v_end * 3.6,
            crate::i18n::t("formula.eval.free_formula"),
            m.aero.v_end_unclamped
        ))
    )
}

fn sub_f31(p: &Project, m: &Model) -> String {
    let pr = &m.prop;
    format!(
        r"P_{{ideal}} = {} = {:.1}{} \\ P_{{shaft}} = {} = {:.1}{}",
        frac(
            pow(format!("{:.1}", pr.t_static), "1.5"),
            sqrt(format!(r"2 \cdot 1.225 \cdot {:.4}", pr.a_disk))
        ),
        pr.p_ideal,
        unit("W"),
        frac(format!("{:.1}", pr.p_ideal), format!("{:.2}", p.fm)),
        pr.p_shaft_static,
        unit("W")
    )
}

fn sub_f32(p: &Project, m: &Model) -> String {
    let pr = &m.prop;
    format!(
        r"P_{{elec}} = {} = {:.1}{} \\ I_{{peak}} = {} = {:.1}{}{}",
        frac(
            format!("{:.1}", pr.p_shaft_static),
            format!(r"{:.2} \cdot {:.2}", p.eta_mot, p.eta_esc)
        ),
        pr.p_elec_static,
        unit("W"),
        frac(
            format!("{:.1}", pr.p_elec_static),
            format!("{:.1}{}", m.weight.pack_voltage, unit("V"))
        ),
        pr.i_peak,
        unit("A"),
        note(format!(
            "({}: {:.0} A)",
            crate::i18n::t("formula.eval.limit"),
            m.prop_in.pack_max_cont_a
        ))
    )
}

fn sub_f33(p: &Project, m: &Model) -> String {
    format!(
        r"RPM_{{max}} = {} \cdot 60 = {:.0}{}",
        frac(
            format!(r"{:.2} \cdot {:.1}", p.m_tip_max, m.atmo.a),
            format!(r"π \cdot {:.3}", p.d_prop)
        ),
        m.prop.rpm_max,
        unit("RPM")
    )
}

fn sub_f34(p: &Project, m: &Model) -> String {
    format!(
        r"RPM_{{cr}} = {} \cdot 60 = {:.0}{}",
        frac(
            format!("{:.1}", p.v_cr),
            format!(r"{:.3} \cdot (1 - {:.2})", p.prop_pitch, p.prop_slip)
        ),
        m.prop.rpm_cr,
        unit("RPM")
    )
}

fn sub_f35(_p: &Project, m: &Model) -> String {
    let s = &m.stab;
    format!(
        "x_{{cg}} = {} = {:.3}{}{}",
        frac(
            format!("{:.4}{}", s.cg_nose.sum_mx, unit("kg·m")),
            format!("{:.3}{}", s.cg_nose.mass, unit("kg"))
        ),
        s.cg_nose.x,
        unit("m"),
        note(format!(
            "({}: {} mm, MAC: {})",
            crate::i18n::t("formula.eval.from_nose"),
            (s.cg_nose.x * 1000.0) as i64,
            pct(s.x_cg_rel / m.wing.mac * 100.0, 1)
        ))
    )
}

fn sub_f36(p: &Project, m: &Model) -> String {
    let s = &m.stab;
    format!(
        r"x_{{np}} = {:.4} + {} \cdot {:.2} \cdot {} \cdot {:.3} \cdot (1 - {:.3}) = {:.4}{}{}",
        s.np.x_ac_w,
        frac(format!("{:.2}", p.cla_h), format!("{:.2}", m.aero.cla_w)),
        p.eta_h,
        frac(format!("{:.3}", m.tail.s_h_eff), format!("{:.3}", p.s)),
        p.l_h,
        s.np.deps,
        s.np.x_np,
        unit("m"),
        note(format!(
            "({} mm, MAC: {})",
            (s.np.x_np * 1000.0) as i64,
            pct(s.np.x_np / m.wing.mac * 100.0, 1)
        ))
    )
}

fn sub_f37(_p: &Project, m: &Model) -> String {
    let s = &m.stab;
    format!(
        "SM = {} = {}{}",
        frac(
            format!("{:.4} - {:.4}", s.np.x_np, s.x_cg_rel),
            format!("{:.4}", m.wing.mac)
        ),
        pct(s.sm * 100.0, 1),
        note(format!(
            "({} – {})",
            pct(s.band.0 * 100.0, 0),
            pct(s.band.1 * 100.0, 0)
        ))
    )
}

fn sub_f38(_p: &Project, m: &Model) -> String {
    let s = &m.stab;
    format!(
        r"x_{{batt\_rec}} = {}{}{}",
        num(s.batt_x_nose * 1000.0, 0),
        unit("mm"),
        note(format!(
            "({}: {} mm)",
            crate::i18n::t("formula.eval.shift_from_current"),
            num(s.batt_x_shift * 1000.0, 0)
        ))
    )
}

fn sub_f39(p: &Project, m: &Model) -> String {
    let st = &m.st;
    format!(
        r"M_b = {:.2} \cdot {:.2} \cdot {} = {:.2}{}",
        st.n_ult,
        m.weight.w,
        frac(format!("{:.2}", p.b), r"3 \cdot π"),
        st.m_b_ult,
        unit("N·m")
    )
}

fn sub_f40(p: &Project, m: &Model) -> String {
    let st = &m.st;
    format!(
        r"Z = {} = {}{} \\ σ = {} = {:.0}{}",
        frac(
            format!(
                r"π \cdot ({} - {})",
                pow(format!("{:.3}", p.d_spar_o), "4"),
                pow(format!("{:.3}", p.d_spar_i), "4")
            ),
            format!(r"32 \cdot {:.3}", p.d_spar_o)
        ),
        sci(st.z_spar, 3),
        unit("m³"),
        frac(format!("{:.2}", st.m_b_ult), sci(st.z_spar, 3)),
        st.sigma_max / 1e6,
        unit("MPa")
    )
}

fn sub_f41(p: &Project, m: &Model) -> String {
    let st = &m.st;
    format!(
        "MS = {} - 1 = {:+.2}{}",
        frac(
            format!("{:.0}{}", p.sigma_allow / 1e6, unit("MPa")),
            format!("{:.0}{}", st.sigma_max / 1e6, unit("MPa"))
        ),
        st.ms,
        note(format!(
            "({})",
            if st.ms >= 0.0 {
                crate::i18n::t("status.safe")
            } else {
                crate::i18n::t("status.risk_broken")
            }
        ))
    )
}

fn sub_f43(p: &Project, m: &Model) -> String {
    format!(
        r"S_{{adj}} = {:.1}{} \cdot \sin({}) = {:.1}{}",
        p.mr_frame_size * 1000.0,
        unit("mm"),
        frac("π", format!("{}", p.mr_arm_count.max(3))),
        m.mr.s_adj * 1000.0,
        unit("mm")
    )
}

fn sub_f44(p: &Project, m: &Model) -> String {
    let mr = &m.mr;
    format!(
        "D_{{prop,max}} = {:.1}{} - {:.1}{} = {:.1}{}{}",
        mr.s_adj * 1000.0,
        unit("mm"),
        p.mr_prop_clearance * 1000.0,
        unit("mm"),
        mr.d_prop_max * 1000.0,
        unit("mm"),
        note(format!("({:.2} in)", mr.d_prop_max_inch))
    )
}

fn sub_f45(p: &Project, m: &Model) -> String {
    format!(
        "L_{{arm}} = {} - {:.1} = {:.1}{}",
        frac(format!("{:.1}", p.mr_frame_size * 1000.0), "2"),
        p.mr_r_plate * 1000.0,
        m.mr.l_arm * 1000.0,
        unit("mm")
    )
}

fn sub_f46(_p: &Project, m: &Model) -> String {
    let mr = &m.mr;
    format!(
        "P_{{ideal}} = {:.1}{}{}",
        mr.p_ideal_motor,
        unit("W / motor"),
        note(format!("(Σ = {:.1} W)", mr.p_ideal_total))
    )
}

fn sub_f47(_p: &Project, m: &Model) -> String {
    let mr = &m.mr;
    format!(
        r"P_{{elec}} = {:.1}{}{} \\ Throttle_{{hover}} = {}{}",
        mr.p_elec_motor,
        unit("W/motor"),
        note(format!("(Σ = {:.1} W)", mr.p_elec_hover_total)),
        pct(mr.hover_throttle * 100.0, 1),
        note(format!("(T/W = {:.2})", mr.tw_ratio))
    )
}

fn sub_f48(p: &Project, m: &Model) -> String {
    let mr = &m.mr;
    format!(
        r"t_{{hover}} = [{}] \cdot 60 = {:.1}{}{}",
        frac(
            format!("{:.1}{}", mr.e_usable_wh, unit("Wh")),
            format!(
                "{:.1}{} + {:.1}{}",
                mr.p_elec_hover_total,
                unit("W"),
                p.p_hotel,
                unit("W")
            )
        ),
        mr.hover_endurance_min,
        unit(crate::i18n::t("ui.unit.min")),
        note(format!(
            "({:.2} {})",
            mr.hover_endurance_min / 60.0,
            crate::i18n::t("ui.unit.h")
        ))
    )
}

fn sub_f49(_p: &Project, m: &Model) -> String {
    let mr = &m.mr;
    format!(
        r"P_{{cruise}} = {:.1}{}{} \\ {} \\ {}",
        mr.p_total_cruise,
        unit("W"),
        note(format!("({}: {:.1} W)", pct(85.0, 0), mr.p_total_cruise_85)),
        txt(format!(
            "{}: {:.1} {}",
            crate::i18n::t("formula.eval.duration"),
            mr.cruise_endurance_min,
            crate::i18n::t("ui.unit.min")
        )),
        txt(format!(
            "{}: {:.1} km ({}: {:.1} km @ {:.0} m/s)",
            crate::i18n::t("formula.eval.range"),
            mr.range_km,
            crate::i18n::t("formula.eval.best"),
            mr.range_best_km,
            mr.v_best_range
        ))
    )
}

fn sub_f50(_p: &Project, m: &Model) -> String {
    let mr = &m.mr;
    format!(
        r"{} \\ {} \\ {}",
        txt(format!(
            "Geom: ({}, {}) mm",
            num(mr.geom_center_x * 1000.0, 1),
            num(mr.geom_center_y * 1000.0, 1)
        )),
        txt(format!(
            "CG: ({}, {}) mm",
            num(mr.cg_x * 1000.0, 1),
            num(mr.cg_y * 1000.0, 1)
        )),
        txt(format!(
            "{}: {} mm ({} D_frame, {}: {})",
            crate::i18n::t("formula.eval.offset"),
            num(mr.cg_offset_d * 1000.0, 1),
            pct(mr.cg_offset_frac * 100.0, 1),
            crate::i18n::t("formula.eval.limit_3pct"),
            if mr.cg_offset_ok {
                crate::i18n::t("status.suitable")
            } else {
                crate::i18n::t("status.unbalanced")
            }
        ))
    )
}

static FORMULAS: &[Formula] = &[
    Formula {
        id: "f01",
        section: FormulaSection::Mission,
        name_key: "formula.f01.name",
        plain_key: "formula.f01.plain",
        formula: "T = T₀ − L · h",
        tex: r#"T = T_0 - L \cdot h"#,
        result_unit: "K",
        symbols: SYM_F01,
        assumptions_key: "formula.f01.assumptions",
        limits_key: "formula.f01.limits",
        source_key: "formula.f01.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f01,
    },
    Formula {
        id: "f02",
        section: FormulaSection::Mission,
        name_key: "formula.f02.name",
        plain_key: "formula.f02.plain",
        formula: "p = p₀ · (1 − L·h / T₀)^(g / (R·L))",
        tex: r#"p = p_0 \cdot (1 - \frac{L \cdot h}{T_0})^{\frac{g}{R \cdot L}}"#,
        result_unit: "Pa",
        symbols: SYM_F02,
        assumptions_key: "formula.f02.assumptions",
        limits_key: "formula.f02.limits",
        source_key: "formula.f02.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f02,
    },
    Formula {
        id: "f03",
        section: FormulaSection::Mission,
        name_key: "formula.f03.name",
        plain_key: "formula.f03.plain",
        formula: "ρ = p / (R · T)",
        tex: r#"\rho = \frac{p}{R \cdot T}"#,
        result_unit: "kg/m³",
        symbols: SYM_F03,
        assumptions_key: "formula.f03.assumptions",
        limits_key: "formula.f03.limits",
        source_key: "formula.f03.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f03,
    },
    Formula {
        id: "f04",
        section: FormulaSection::Mission,
        name_key: "formula.f04.name",
        plain_key: "formula.f04.plain",
        formula: "μ = μ₀ · (T/T₀)^1.5 · (T₀ + S_μ) / (T + S_μ)",
        tex: r#"\mu = \mu_0 \cdot (\frac{T}{T_0})^{1.5} \cdot \frac{T_0 + S_\mu}{T + S_\mu}"#,
        result_unit: "Pa·s",
        symbols: SYM_F04,
        assumptions_key: "formula.f04.assumptions",
        limits_key: "formula.f04.limits",
        source_key: "formula.f04.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f04,
    },
    Formula {
        id: "f05",
        section: FormulaSection::Mission,
        name_key: "formula.f05.name",
        plain_key: "formula.f05.plain",
        formula: "a = √(γ · R · T)  ,  M = V / a",
        tex: r#"a = \sqrt{\gamma \cdot R \cdot T} \\ M = \frac{V}{a}"#,
        result_unit: "m/s",
        symbols: SYM_F05,
        assumptions_key: "formula.f05.assumptions",
        limits_key: "formula.f05.limits",
        source_key: "formula.f05.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f05,
    },
    Formula {
        id: "f06",
        section: FormulaSection::Mission,
        name_key: "formula.f06.name",
        plain_key: "formula.f06.plain",
        formula: "Re = (ρ · V · c) / μ",
        tex: r#"Re = \frac{\rho \cdot V \cdot c}{\mu}"#,
        result_unit: "",
        symbols: SYM_F06,
        assumptions_key: "formula.f06.assumptions",
        limits_key: "formula.f06.limits",
        source_key: "formula.f06.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f06,
    },
    Formula {
        id: "f07",
        section: FormulaSection::Weight,
        name_key: "formula.f07.name",
        plain_key: "formula.f07.plain",
        formula: "m_batt = N_cells · m_cell · k_overhead  ,  E_usable = E_pack · DoD",
        tex: r#"m_{batt} = N_{cells} \cdot m_{cell} \cdot k_{overhead} \\ E_{usable} = E_{pack} \cdot DoD"#,
        result_unit: "kg",
        symbols: SYM_F07,
        assumptions_key: "formula.f07.assumptions",
        limits_key: "formula.f07.limits",
        source_key: "formula.f07.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f07,
    },
    Formula {
        id: "f08",
        section: FormulaSection::Weight,
        name_key: "formula.f08.name",
        plain_key: "formula.f08.plain",
        formula: "A_wet,w = 2 · S · (1 + 0.2 · (t/c))",
        tex: r#"A_{wet,w} = 2 \cdot S \cdot (1 + 0.2 \cdot \frac{t}{c})"#,
        result_unit: "m²",
        symbols: SYM_F08,
        assumptions_key: "formula.f08.assumptions",
        limits_key: "formula.f08.limits",
        source_key: "formula.f08.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f08,
    },
    Formula {
        id: "f09",
        section: FormulaSection::Weight,
        name_key: "formula.f09.name",
        plain_key: "formula.f09.plain",
        formula: "m_shell = A_wet,w · t_wall · ρ_mat · k_int",
        tex: r#"m_{shell} = A_{wet,w} \cdot t_{wall} \cdot \rho_{mat} \cdot k_{int}"#,
        result_unit: "kg",
        symbols: SYM_F09,
        assumptions_key: "formula.f09.assumptions",
        limits_key: "formula.f09.limits",
        source_key: "formula.f09.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f09,
    },
    Formula {
        id: "f10",
        section: FormulaSection::Weight,
        name_key: "formula.f10.name",
        plain_key: "formula.f10.plain",
        formula: "m_spar = (π/4) · (d_out² − d_in²) · l_spar · ρ_cf",
        tex: r#"m_{spar} = \frac{\pi}{4} \cdot (d_{out}^2 - d_{in}^2) \cdot l_{spar} \cdot \rho_{cf}"#,
        result_unit: "kg",
        symbols: SYM_F10,
        assumptions_key: "formula.f10.assumptions",
        limits_key: "formula.f10.limits",
        source_key: "formula.f10.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f10,
    },
    Formula {
        id: "f11",
        section: FormulaSection::Weight,
        name_key: "formula.f11.name",
        plain_key: "formula.f11.plain",
        formula: "MTOW = m_payload + m_avionics + m_propulsion + m_fuse_tail + m_wing + m_batt",
        tex: r#"MTOW = m_{payload} + m_{avionics} + m_{propulsion} + m_{fuse\_tail} + m_{wing} + m_{batt}"#,
        result_unit: "kg",
        symbols: SYM_F11,
        assumptions_key: "formula.f11.assumptions",
        limits_key: "formula.f11.limits",
        source_key: "formula.f11.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f11,
    },
    Formula {
        id: "f12",
        section: FormulaSection::Geometry,
        name_key: "formula.f12.name",
        plain_key: "formula.f12.plain",
        formula: "AR = b² / S",
        tex: r#"AR = \frac{b^2}{S}"#,
        result_unit: "",
        symbols: SYM_F12,
        assumptions_key: "formula.f12.assumptions",
        limits_key: "formula.f12.limits",
        source_key: "formula.f12.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f12,
    },
    Formula {
        id: "f13",
        section: FormulaSection::Geometry,
        name_key: "formula.f13.name",
        plain_key: "formula.f13.plain",
        formula: "c_r = (2 · S) / (b · (1 + λ))  ,  c_t = λ · c_r",
        tex: r#"c_r = \frac{2 \cdot S}{b \cdot (1 + \lambda)} \\ c_t = \lambda \cdot c_r"#,
        result_unit: "m",
        symbols: SYM_F13,
        assumptions_key: "formula.f13.assumptions",
        limits_key: "formula.f13.limits",
        source_key: "formula.f13.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f13,
    },
    Formula {
        id: "f14",
        section: FormulaSection::Geometry,
        name_key: "formula.f14.name",
        plain_key: "formula.f14.plain",
        formula: "MAC = (2/3) · c_r · (1 + λ + λ²) / (1 + λ)  ,  y_mac = (b/6) · (1 + 2λ) / (1 + λ)",
        tex: r#"MAC = \frac{2}{3} \cdot c_r \cdot \frac{1 + \lambda + \lambda^2}{1 + \lambda} \\ y_{mac} = \frac{b}{6} \cdot \frac{1 + 2\lambda}{1 + \lambda}"#,
        result_unit: "m",
        symbols: SYM_F14,
        assumptions_key: "formula.f14.assumptions",
        limits_key: "formula.f14.limits",
        source_key: "formula.f14.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f14,
    },
    Formula {
        id: "f15",
        section: FormulaSection::Geometry,
        name_key: "formula.f15.name",
        plain_key: "formula.f15.plain",
        formula: "W/S = (MTOW · g) / S",
        tex: r#"W/S = \frac{MTOW \cdot g}{S}"#,
        result_unit: "N/m²",
        symbols: SYM_F15,
        assumptions_key: "formula.f15.assumptions",
        limits_key: "formula.f15.limits",
        source_key: "formula.f15.source",
        tip_key: Some("formula.f15.tip"),
        deep_key: Some("formula.f15.deep"),
        substitute_markup: sub_f15,
    },
    Formula {
        id: "f16",
        section: FormulaSection::Geometry,
        name_key: "formula.f16.name",
        plain_key: "formula.f16.plain",
        formula: "V_H = (S_h · l_h) / (S · MAC)  ,  V_V = (S_v · l_v) / (S · b)",
        tex: r#"V_H = \frac{S_h \cdot l_h}{S \cdot MAC} \\ V_V = \frac{S_v \cdot l_v}{S \cdot b}"#,
        result_unit: "",
        symbols: SYM_F16,
        assumptions_key: "formula.f16.assumptions",
        limits_key: "formula.f16.limits",
        source_key: "formula.f16.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f16,
    },
    Formula {
        id: "f17",
        section: FormulaSection::Aero,
        name_key: "formula.f17.name",
        plain_key: "formula.f17.plain",
        formula: "CLα = Clα / (√(1 + (Clα / (π·AR))²) + Clα / (π·AR))",
        tex: r#"C_{L\alpha} = \frac{C_{l\alpha}}{\sqrt{1 + (\frac{C_{l\alpha}}{\pi \cdot AR})^2} + \frac{C_{l\alpha}}{\pi \cdot AR}}"#,
        result_unit: "1/rad",
        symbols: SYM_F17,
        assumptions_key: "formula.f17.assumptions",
        limits_key: "formula.f17.limits",
        source_key: "formula.f17.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f17,
    },
    Formula {
        id: "f18",
        section: FormulaSection::Aero,
        name_key: "formula.f18.name",
        plain_key: "formula.f18.plain",
        formula: "e = 1 / (1.05 + 0.007·π·AR)  ,  k = 1 / (π · e · AR)",
        tex: r#"e = \frac{1}{1.05 + 0.007 \cdot \pi \cdot AR} \\ k = \frac{1}{\pi \cdot e \cdot AR}"#,
        result_unit: "",
        symbols: SYM_F18,
        assumptions_key: "formula.f18.assumptions",
        limits_key: "formula.f18.limits",
        source_key: "formula.f18.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f18,
    },
    Formula {
        id: "f19",
        section: FormulaSection::Aero,
        name_key: "formula.f19.name",
        plain_key: "formula.f19.plain",
        formula: "Cf = 0.455 / (log₁₀ Re)^2.58",
        tex: r#"C_f = \frac{0.455}{(\log_{10} Re)^{2.58}}"#,
        result_unit: "",
        symbols: SYM_F19,
        assumptions_key: "formula.f19.assumptions",
        limits_key: "formula.f19.limits",
        source_key: "formula.f19.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f19,
    },
    Formula {
        id: "f20",
        section: FormulaSection::Aero,
        name_key: "formula.f20.name",
        plain_key: "formula.f20.plain",
        formula: "CD0 = (1/S) · ∑ (Cf_i · FF_i · Q_i · S_wet,i) + CD_misc",
        tex: r#"C_{D0} = \frac{1}{S} \cdot \sum (C_{f,i} \cdot FF_i \cdot Q_i \cdot S_{wet,i}) + C_{D,misc}"#,
        result_unit: "",
        symbols: SYM_F20,
        assumptions_key: "formula.f20.assumptions",
        limits_key: "formula.f20.limits",
        source_key: "formula.f20.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f20,
    },
    Formula {
        id: "f21",
        section: FormulaSection::Aero,
        name_key: "formula.f21.name",
        plain_key: "formula.f21.plain",
        formula: "(L/D)_max = 1 / (2 · √(CD0 · k))  ,  CL_cr = 2 · (W/S) / (ρ · V_cr²)",
        tex: r#"(L/D)_{max} = \frac{1}{2 \cdot \sqrt{C_{D0} \cdot k}} \\ C_{L,cr} = \frac{2 \cdot (W/S)}{\rho \cdot V_{cr}^2}"#,
        result_unit: "",
        symbols: SYM_F21,
        assumptions_key: "formula.f21.assumptions",
        limits_key: "formula.f21.limits",
        source_key: "formula.f21.source",
        tip_key: None,
        deep_key: Some("formula.f21.deep"),
        substitute_markup: sub_f21,
    },
    Formula {
        id: "f22",
        section: FormulaSection::DesignPoint,
        name_key: "formula.f22.name",
        plain_key: "formula.f22.plain",
        formula: "V_stall = √(2 · (W/S) / (ρ · CL_max)) ≤ V_stall_req  =>  (W/S)_max = 0.5 · ρ · V_req² · CL_max",
        tex: r#"V_{stall} = \sqrt{\frac{2 \cdot (W/S)}{\rho \cdot C_{L,max}}} \le V_{stall,req} \\ (W/S)_{max} = 0.5 \cdot \rho \cdot V_{req}^2 \cdot C_{L,max}"#,
        result_unit: "m/s",
        symbols: SYM_F22,
        assumptions_key: "formula.f22.assumptions",
        limits_key: "formula.f22.limits",
        source_key: "formula.f22.source",
        tip_key: Some("formula.f22.tip"),
        deep_key: Some("formula.f22.deep"),
        substitute_markup: sub_f22,
    },
    Formula {
        id: "f23",
        section: FormulaSection::DesignPoint,
        name_key: "formula.f23.name",
        plain_key: "formula.f23.plain",
        formula: "(P/W)_cr = (V_cr / η_prop) · (CD0 / CL_cr + k · CL_cr)",
        tex: r#"(P/W)_{cr} = \frac{V_{cr}}{\eta_{prop}} \cdot (\frac{C_{D0}}{C_{L,cr}} + k \cdot C_{L,cr})"#,
        result_unit: "W/N",
        symbols: SYM_F23,
        assumptions_key: "formula.f23.assumptions",
        limits_key: "formula.f23.limits",
        source_key: "formula.f23.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f23,
    },
    Formula {
        id: "f24",
        section: FormulaSection::DesignPoint,
        name_key: "formula.f24.name",
        plain_key: "formula.f24.plain",
        formula: "(P/W)_climb = (1 / η_climb) · [ R/C + V_y · (CD0 / CL_y + k · CL_y) ]",
        tex: r#"(P/W)_{climb} = \frac{1}{\eta_{climb}} \cdot [R/C + V_y \cdot (\frac{C_{D0}}{C_{L,y}} + k \cdot C_{L,y})]"#,
        result_unit: "W/N",
        symbols: SYM_F24,
        assumptions_key: "formula.f24.assumptions",
        limits_key: "formula.f24.limits",
        source_key: "formula.f24.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f24,
    },
    Formula {
        id: "f25",
        section: FormulaSection::DesignPoint,
        name_key: "formula.f25.name",
        plain_key: "formula.f25.plain",
        formula: "(P/W)_turn = (V_turn / η_prop) · [ CD0 / CL_turn + k · n² · CL_turn ]",
        tex: r#"(P/W)_{turn} = \frac{V_{turn}}{\eta_{prop}} \cdot [\frac{C_{D0}}{C_{L,turn}} + k \cdot n^2 \cdot C_{L,turn}]"#,
        result_unit: "W/N",
        symbols: SYM_F25,
        assumptions_key: "formula.f25.assumptions",
        limits_key: "formula.f25.limits",
        source_key: "formula.f25.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f25,
    },
    Formula {
        id: "f26",
        section: FormulaSection::DesignPoint,
        name_key: "formula.f26.name",
        plain_key: "formula.f26.plain",
        formula: "T/W = (a_launch / g) + sin(γ) + 1 / (L/D)_launch",
        tex: r#"T/W = \frac{a_{launch}}{g} + \sin(\gamma) + \frac{1}{(L/D)_{launch}}"#,
        result_unit: "W/N",
        symbols: SYM_F26,
        assumptions_key: "formula.f26.assumptions",
        limits_key: "formula.f26.limits",
        source_key: "formula.f26.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f26,
    },
    Formula {
        id: "f27",
        section: FormulaSection::Endurance,
        name_key: "formula.f27.name",
        plain_key: "formula.f27.plain",
        formula: "R = E_usable · η_total · ((L/D) / W) · (1 / (1 + P_hotel / P_prop_elec))",
        tex: r#"R = E_{usable} \cdot \eta_{total} \cdot \frac{L/D}{W} \cdot \frac{1}{1 + \frac{P_{hotel}}{P_{prop,elec}}}"#,
        result_unit: "km",
        symbols: SYM_F27,
        assumptions_key: "formula.f27.assumptions",
        limits_key: "formula.f27.limits",
        source_key: "formula.f27.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f27,
    },
    Formula {
        id: "f28",
        section: FormulaSection::Endurance,
        name_key: "formula.f28.name",
        plain_key: "formula.f28.plain",
        formula: "t = E_usable / (P_prop_elec + P_hotel)",
        tex: r#"t = \frac{E_{usable}}{P_{prop,elec} + P_{hotel}}"#,
        result_unit: "h",
        symbols: SYM_F28,
        assumptions_key: "formula.f28.assumptions",
        limits_key: "formula.f28.limits",
        source_key: "formula.f28.source",
        tip_key: Some("formula.f28.tip"),
        deep_key: Some("formula.f28.deep"),
        substitute_markup: sub_f28,
    },
    Formula {
        id: "f29",
        section: FormulaSection::Endurance,
        name_key: "formula.f29.name",
        plain_key: "formula.f29.plain",
        formula: "V_range = √(2 · (W/S) / (ρ · √(CD0 / k)))",
        tex: r#"V_{range} = \sqrt{\frac{2 \cdot (W/S)}{\rho \cdot \sqrt{\frac{C_{D0}}{k}}}}"#,
        result_unit: "m/s",
        symbols: SYM_F29,
        assumptions_key: "formula.f29.assumptions",
        limits_key: "formula.f29.limits",
        source_key: "formula.f29.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f29,
    },
    Formula {
        id: "f30",
        section: FormulaSection::Endurance,
        name_key: "formula.f30.name",
        plain_key: "formula.f30.plain",
        formula: "V_loiter = √(2 · (W/S) / (ρ · √(3·CD0 / k)))  (Limit: ≥ 1.2 · V_stall)",
        tex: r#"V_{loiter} = \sqrt{\frac{2 \cdot (W/S)}{\rho \cdot \sqrt{\frac{3 \cdot C_{D0}}{k}}}} \quad \text{(Limit: } \ge 1.2 \cdot V_{stall}\text{)}"#,
        result_unit: "m/s",
        symbols: SYM_F30,
        assumptions_key: "formula.f30.assumptions",
        limits_key: "formula.f30.limits",
        source_key: "formula.f30.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f30,
    },
    Formula {
        id: "f31",
        section: FormulaSection::Propulsion,
        name_key: "formula.f31.name",
        plain_key: "formula.f31.plain",
        formula: "P_ideal = T^1.5 / √(2 · ρ₀ · A_prop)  ,  P_shaft = P_ideal / FM",
        tex: r#"P_{ideal} = \frac{T^{1.5}}{\sqrt{2 \cdot \rho_0 \cdot A_{prop}}} \\ P_{shaft} = \frac{P_{ideal}}{FM}"#,
        result_unit: "W",
        symbols: SYM_F31,
        assumptions_key: "formula.f31.assumptions",
        limits_key: "formula.f31.limits",
        source_key: "formula.f31.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f31,
    },
    Formula {
        id: "f32",
        section: FormulaSection::Propulsion,
        name_key: "formula.f32.name",
        plain_key: "formula.f32.plain",
        formula: "P_elec = P_shaft / (η_mot · η_esc)  ,  I_peak = P_elec / V_pack",
        tex: r#"P_{elec} = \frac{P_{shaft}}{\eta_{mot} \cdot \eta_{esc}} \\ I_{peak} = \frac{P_{elec}}{V_{pack}}"#,
        result_unit: "W",
        symbols: SYM_F32,
        assumptions_key: "formula.f32.assumptions",
        limits_key: "formula.f32.limits",
        source_key: "formula.f32.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f32,
    },
    Formula {
        id: "f33",
        section: FormulaSection::Propulsion,
        name_key: "formula.f33.name",
        plain_key: "formula.f33.plain",
        formula: "RPM_max = (M_tip,max · a) / (π · D_prop) · 60",
        tex: r#"RPM_{max} = \frac{M_{tip,max} \cdot a}{\pi \cdot D_{prop}} \cdot 60"#,
        result_unit: "RPM",
        symbols: SYM_F33,
        assumptions_key: "formula.f33.assumptions",
        limits_key: "formula.f33.limits",
        source_key: "formula.f33.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f33,
    },
    Formula {
        id: "f34",
        section: FormulaSection::Propulsion,
        name_key: "formula.f34.name",
        plain_key: "formula.f34.plain",
        formula: "RPM_cr = V_cr / (pitch · (1 − slip)) · 60",
        tex: r#"RPM_{cr} = \frac{V_{cr}}{pitch \cdot (1 - slip)} \cdot 60"#,
        result_unit: "RPM",
        symbols: SYM_F34,
        assumptions_key: "formula.f34.assumptions",
        limits_key: "formula.f34.limits",
        source_key: "formula.f34.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f34,
    },
    Formula {
        id: "f35",
        section: FormulaSection::Stability,
        name_key: "formula.f35.name",
        plain_key: "formula.f35.plain",
        formula: "x_cg = (∑ m_i · x_i) / (∑ m_i)",
        tex: r#"x_{cg} = \frac{\sum m_i \cdot x_i}{\sum m_i}"#,
        result_unit: "m",
        symbols: SYM_F35,
        assumptions_key: "formula.f35.assumptions",
        limits_key: "formula.f35.limits",
        source_key: "formula.f35.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f35,
    },
    Formula {
        id: "f36",
        section: FormulaSection::Stability,
        name_key: "formula.f36.name",
        plain_key: "formula.f36.plain",
        formula: "x_np = x_ac,w + (CLα,h / CLα,w) · η_h · (S_h / S) · l_h · (1 − dε/dα)",
        tex: r#"x_{np} = x_{ac,w} + \frac{C_{L\alpha,h}}{C_{L\alpha,w}} \cdot \eta_h \cdot \frac{S_h}{S} \cdot l_h \cdot (1 - \frac{d\varepsilon}{d\alpha})"#,
        result_unit: "m",
        symbols: SYM_F36,
        assumptions_key: "formula.f36.assumptions",
        limits_key: "formula.f36.limits",
        source_key: "formula.f36.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f36,
    },
    Formula {
        id: "f37",
        section: FormulaSection::Stability,
        name_key: "formula.f37.name",
        plain_key: "formula.f37.plain",
        formula: "SM = (x_np − x_cg) / MAC",
        tex: r#"SM = \frac{x_{np} - x_{cg}}{MAC}"#,
        result_unit: "%",
        symbols: SYM_F37,
        assumptions_key: "formula.f37.assumptions",
        limits_key: "formula.f37.limits",
        source_key: "formula.f37.source",
        tip_key: Some("formula.f37.tip"),
        deep_key: Some("formula.f37.deep"),
        substitute_markup: sub_f37,
    },
    Formula {
        id: "f38",
        section: FormulaSection::Stability,
        name_key: "formula.f38.name",
        plain_key: "formula.f38.plain",
        formula: "x_batt = [ (M_fixed + m_batt) · x_cg,target − ∑ m_fixed · x_fixed ] / m_batt",
        tex: r#"x_{batt} = \frac{(M_{fixed} + m_{batt}) \cdot x_{cg,target} - \sum m_{fixed} \cdot x_{fixed}}{m_{batt}}"#,
        result_unit: "mm",
        symbols: SYM_F38,
        assumptions_key: "formula.f38.assumptions",
        limits_key: "formula.f38.limits",
        source_key: "formula.f38.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f38,
    },
    Formula {
        id: "f39",
        section: FormulaSection::Structure,
        name_key: "formula.f39.name",
        plain_key: "formula.f39.plain",
        formula: "M_b = n_ult · W · (b / (3 · π))",
        tex: r#"M_b = n_{ult} \cdot W \cdot \frac{b}{3 \cdot \pi}"#,
        result_unit: "N·m",
        symbols: SYM_F39,
        assumptions_key: "formula.f39.assumptions",
        limits_key: "formula.f39.limits",
        source_key: "formula.f39.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f39,
    },
    Formula {
        id: "f40",
        section: FormulaSection::Structure,
        name_key: "formula.f40.name",
        plain_key: "formula.f40.plain",
        formula: "Z = (π · (d_out⁴ − d_in⁴)) / (32 · d_out)  ,  σ = M_b / Z",
        tex: r#"Z = \frac{\pi \cdot (d_{out}^4 - d_{in}^4)}{32 \cdot d_{out}} \\ \sigma = \frac{M_b}{Z}"#,
        result_unit: "MPa",
        symbols: SYM_F40,
        assumptions_key: "formula.f40.assumptions",
        limits_key: "formula.f40.limits",
        source_key: "formula.f40.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f40,
    },
    Formula {
        id: "f41",
        section: FormulaSection::Structure,
        name_key: "formula.f41.name",
        plain_key: "formula.f41.plain",
        formula: "MS = (σ_allow / σ_max) − 1",
        tex: r#"MS = \frac{\sigma_{allow}}{\sigma_{max}} - 1"#,
        result_unit: "",
        symbols: SYM_F41,
        assumptions_key: "formula.f41.assumptions",
        limits_key: "formula.f41.limits",
        source_key: "formula.f41.source",
        tip_key: Some("formula.f41.tip"),
        deep_key: Some("formula.f41.deep"),
        substitute_markup: sub_f41,
    },
    Formula {
        id: "f43",
        section: FormulaSection::MrFrame,
        name_key: "formula.f43.name",
        plain_key: "formula.f43.plain",
        formula: "S_adj = D_frame · sin(π / n)",
        tex: r#"S_{adj} = D_{frame} \cdot \sin(\frac{\pi}{n})"#,
        result_unit: "mm",
        symbols: SYM_F43,
        assumptions_key: "formula.f43.assumptions",
        limits_key: "formula.f43.limits",
        source_key: "formula.f43.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f43,
    },
    Formula {
        id: "f44",
        section: FormulaSection::MrFrame,
        name_key: "formula.f44.name",
        plain_key: "formula.f44.plain",
        formula: "D_prop,max = S_adj − δ_clearance",
        tex: r#"D_{prop,max} = S_{adj} - \delta_{clearance}"#,
        result_unit: "mm",
        symbols: SYM_F44,
        assumptions_key: "formula.f44.assumptions",
        limits_key: "formula.f44.limits",
        source_key: "formula.f44.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f44,
    },
    Formula {
        id: "f45",
        section: FormulaSection::MrFrame,
        name_key: "formula.f45.name",
        plain_key: "formula.f45.plain",
        formula: "L_arm = (D_frame / 2) − R_plate",
        tex: r#"L_{arm} = \frac{D_{frame}}{2} - R_{plate}"#,
        result_unit: "mm",
        symbols: SYM_F45,
        assumptions_key: "formula.f45.assumptions",
        limits_key: "formula.f45.limits",
        source_key: "formula.f45.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f45,
    },
    Formula {
        id: "f46",
        section: FormulaSection::MrPropulsion,
        name_key: "formula.f46.name",
        plain_key: "formula.f46.plain",
        formula: "P_ideal,kol = [T_kol^1.5 / √(2·ρ·A)] · κ_int",
        tex: r#"P_{ideal,kol} = \frac{T_{kol}^{1.5}}{\sqrt{2 \cdot \rho \cdot A}} \cdot \kappa_{int}"#,
        result_unit: "W",
        symbols: SYM_F46,
        assumptions_key: "formula.f46.assumptions",
        limits_key: "formula.f46.limits",
        source_key: "formula.f46.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f46,
    },
    Formula {
        id: "f47",
        section: FormulaSection::MrPropulsion,
        name_key: "formula.f47.name",
        plain_key: "formula.f47.plain",
        formula: "P_elec = P_ideal / (FM · η_mot · η_esc)  ,  Throttle_hover ≈ √(1 / (T/W))",
        tex: r#"P_{elec} = \frac{P_{ideal}}{FM \cdot \eta_{mot} \cdot \eta_{esc}} \\ Throttle_{hover} \approx \sqrt{\frac{1}{T/W}}"#,
        result_unit: "W",
        symbols: SYM_F47,
        assumptions_key: "formula.f47.assumptions",
        limits_key: "formula.f47.limits",
        source_key: "formula.f47.source",
        tip_key: Some("formula.f47.tip"),
        deep_key: Some("formula.f47.deep"),
        substitute_markup: sub_f47,
    },
    Formula {
        id: "f48",
        section: FormulaSection::MrBattery,
        name_key: "formula.f48.name",
        plain_key: "formula.f48.plain",
        formula: "t_hover = [ E_usable / (P_hover_elec + P_avionics) ] · 60",
        tex: r#"t_{hover} = \frac{E_{usable}}{P_{hover,elec} + P_{avionics}} \cdot 60"#,
        result_unit: "min",
        symbols: SYM_F48,
        assumptions_key: "formula.f48.assumptions",
        limits_key: "formula.f48.limits",
        source_key: "formula.f48.source",
        tip_key: Some("formula.f48.tip"),
        deep_key: None,
        substitute_markup: sub_f48,
    },
    Formula {
        id: "f49",
        section: FormulaSection::MrBattery,
        name_key: "formula.f49.name",
        plain_key: "formula.f49.plain",
        formula: "P(V) = P_induced(V)/FM + ½·ρ·V³·f  ,  Range = V · [E_usable / P_elec(V)] · 3.6",
        tex: r#"P(V) = \frac{P_{induced}(V)}{FM} + \frac{1}{2} \cdot \rho \cdot V^3 \cdot f \\ Range = V \cdot \frac{E_{usable}}{P_{elec}(V)} \cdot 3.6"#,
        result_unit: "W",
        symbols: SYM_F49,
        assumptions_key: "formula.f49.assumptions",
        limits_key: "formula.f49.limits",
        source_key: "formula.f49.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f49,
    },
    Formula {
        id: "f50",
        section: FormulaSection::MrCg,
        name_key: "formula.f50.name",
        plain_key: "formula.f50.plain",
        formula: "x_geom = (1/n) · ∑ x_motor,i  ,  Δ_cg = √((x_cg − x_geom)² + (y_cg − y_geom)²)",
        tex: r#"x_{geom} = \frac{1}{n} \cdot \sum x_{motor,i} \\ \Delta_{cg} = \sqrt{(x_{cg} - x_{geom})^2 + (y_{cg} - y_{geom})^2}"#,
        result_unit: "mm",
        symbols: SYM_F50,
        assumptions_key: "formula.f50.assumptions",
        limits_key: "formula.f50.limits",
        source_key: "formula.f50.source",
        tip_key: None,
        deep_key: None,
        substitute_markup: sub_f50,
    },
];

/// Returns all formulas in the central registry.
pub fn all() -> &'static [Formula] {
    FORMULAS
}

/// Looks up a formula by its stable identifier (e.g. `"f22"`).
pub fn get(id: &str) -> Option<&'static Formula> {
    FORMULAS.iter().find(|f| f.id == id)
}

/// Returns an iterator over formulas belonging to the given UI section.
pub fn by_section(section: FormulaSection) -> impl Iterator<Item = &'static Formula> {
    FORMULAS.iter().filter(move |f| f.section == section)
}
