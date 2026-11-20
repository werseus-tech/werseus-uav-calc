// SPDX-License-Identifier: AGPL-3.0-or-later
//! Standard commercial propeller size catalog and user-defined propeller sizes.
//!
//! Entries describe generic sizes only (diameter, pitch, blade count, vehicle category) — no
//! brand names and no manufacturer performance tables. Standard sizes are loaded from
//! `data/props.json` (`db::EMBEDDED_PROPS`), and users can store extra sizes on their project.

use super::space::Family;
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::sync::OnceLock;

/// Vehicle family a propeller size is intended for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum PropCategory {
    FixedWing,
    Multirotor,
    #[default]
    Both,
}

impl PropCategory {
    pub const ALL: [PropCategory; 3] = [
        PropCategory::FixedWing,
        PropCategory::Multirotor,
        PropCategory::Both,
    ];

    /// Short i18n key for display in the UI.
    pub fn key(self) -> &'static str {
        match self {
            PropCategory::FixedWing => "opt.prop_cat.fixed_wing",
            PropCategory::Multirotor => "opt.prop_cat.multirotor",
            PropCategory::Both => "opt.prop_cat.both",
        }
    }

    pub fn matches_family(self, fam: Family) -> bool {
        match self {
            PropCategory::FixedWing => fam == Family::FixedWing,
            PropCategory::Multirotor => fam == Family::Multirotor,
            PropCategory::Both => true,
        }
    }
}

/// User-entered propeller size stored on the project.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct UserProp {
    pub diameter_in: f64,
    pub pitch_in: f64,
    pub blades: u32,
    #[serde(default)]
    pub category: PropCategory,
}

impl UserProp {
    pub fn label(&self) -> String {
        format_prop_label(self.diameter_in, self.pitch_in, self.blades)
    }

    pub fn is_valid(&self) -> bool {
        self.diameter_in.is_finite()
            && self.diameter_in > 0.0
            && self.pitch_in.is_finite()
            && self.pitch_in > 0.0
            && self.blades >= 1
    }
}

/// One catalog or user propeller entry used by the optimizer sweep.
#[derive(Clone, Debug, PartialEq)]
pub struct CatalogProp {
    pub label: String,
    pub diameter_in: f64,
    pub pitch_in: f64,
    pub blades: u32,
    pub category: PropCategory,
    pub user_added: bool,
}

impl CatalogProp {
    pub fn pitch_ratio(&self) -> f64 {
        if self.diameter_in > 0.0 {
            self.pitch_in / self.diameter_in
        } else {
            0.0
        }
    }

    pub fn matches_family(&self, fam: Family) -> bool {
        self.category.matches_family(fam)
    }

    pub fn from_user(u: &UserProp) -> Option<Self> {
        if !u.is_valid() {
            return None;
        }
        Some(CatalogProp {
            label: u.label(),
            diameter_in: u.diameter_in,
            pitch_in: u.pitch_in,
            blades: u.blades,
            category: u.category,
            user_added: true,
        })
    }
}

fn fmt_inch_dim(x: f64) -> String {
    let s = format!("{x:.2}");
    let trimmed = s.trim_end_matches('0').trim_end_matches('.');
    if trimmed == "-0" {
        "0".to_string()
    } else {
        trimmed.to_string()
    }
}

/// Generic size label such as `"10x6"` (2-blade) or `"5x4.3x3"` (3+ blades).
pub fn format_prop_label(diameter_in: f64, pitch_in: f64, blades: u32) -> String {
    if blades <= 2 {
        format!("{}x{}", fmt_inch_dim(diameter_in), fmt_inch_dim(pitch_in))
    } else {
        format!(
            "{}x{}x{}",
            fmt_inch_dim(diameter_in),
            fmt_inch_dim(pitch_in),
            blades
        )
    }
}

#[derive(Deserialize)]
struct RawPropItem {
    name: String,
    diameter_in: f64,
    pitch_in: f64,
    blades: u32,
    category: PropCategory,
}

static STANDARD_CATALOG: OnceLock<Vec<CatalogProp>> = OnceLock::new();

/// Built-in standard commercial propeller size catalog loaded from `data/props.json`.
pub fn standard_catalog() -> &'static [CatalogProp] {
    STANDARD_CATALOG.get_or_init(|| {
        let parsed: crate::db::DataFile<RawPropItem> =
            serde_json::from_str(crate::db::EMBEDDED_PROPS)
                .expect("embedded data/props.json must parse");
        parsed
            .items
            .into_iter()
            .map(|it| CatalogProp {
                label: it.name,
                diameter_in: it.diameter_in,
                pitch_in: it.pitch_in,
                blades: it.blades,
                category: it.category,
                user_added: false,
            })
            .collect()
    })
}

/// Matching catalog + user entries for `fam`, deduplicated by size label and sorted by size.
pub fn matching_catalog(
    fam: Family,
    d_in_range: (f64, f64),
    pitch_ratio_range: Option<(f64, f64)>,
    user_props: &[CatalogProp],
) -> Vec<CatalogProp> {
    let (d_lo, d_hi) = if d_in_range.0 <= d_in_range.1 {
        (d_in_range.0, d_in_range.1)
    } else {
        (d_in_range.1, d_in_range.0)
    };
    let mut seen = HashSet::new();
    let mut out = Vec::new();
    for prop in standard_catalog().iter().chain(user_props.iter()) {
        if !prop.matches_family(fam) {
            continue;
        }
        if prop.diameter_in < d_lo - 1e-9 || prop.diameter_in > d_hi + 1e-9 {
            continue;
        }
        if let Some((pr_lo, pr_hi)) = pitch_ratio_range {
            let (lo, hi) = if pr_lo <= pr_hi {
                (pr_lo, pr_hi)
            } else {
                (pr_hi, pr_lo)
            };
            let pr = prop.pitch_ratio();
            if pr < lo - 1e-9 || pr > hi + 1e-9 {
                continue;
            }
        }
        if seen.insert(prop.label.clone()) {
            out.push(prop.clone());
        }
    }
    out.sort_by(|a, b| {
        a.diameter_in
            .total_cmp(&b.diameter_in)
            .then(a.pitch_in.total_cmp(&b.pitch_in))
            .then(a.blades.cmp(&b.blades))
    });
    out
}

/// True if `(d_m, pitch_m, blades)` matches an entry in the standard catalog or `user_props`
/// for `fam`.
pub fn is_catalog_or_user_prop(
    d_m: f64,
    pitch_m: f64,
    blades: u32,
    fam: Family,
    user_props: &[UserProp],
) -> bool {
    let d_in = d_m / super::space::INCH;
    let p_in = pitch_m / super::space::INCH;
    let matches = |cat: &CatalogProp| {
        cat.matches_family(fam)
            && cat.blades == blades
            && (cat.diameter_in - d_in).abs() < 1e-6
            && (cat.pitch_in - p_in).abs() < 1e-6
    };
    standard_catalog().iter().any(matches)
        || user_props
            .iter()
            .filter_map(CatalogProp::from_user)
            .any(|c| matches(&c))
}
