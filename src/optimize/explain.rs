// SPDX-License-Identifier: AGPL-3.0-or-later
//! Plain-language "why this design" explanation, as i18n keys with arguments (the UI formats
//! them with `i18n::tf`, so the text follows the language setting).
//!
//! The explanation has four parts:
//! 1. whether the requirements are met, with the numbers;
//! 2. why this design was picked (its role on the Pareto front);
//! 3. the active constraint: the limit with the least margin left, i.e. what stops the
//!    optimizer from going further;
//! 4. trade-offs read straight from the swept grid: what one step more (or less) of battery,
//!    span, aspect ratio, motor or propeller would have given, or which limit it would break.
use super::eval::{Limit, NEAR_LIMIT, Outcome};
use super::pareto::Role;
use super::search::SweepResult;
use super::space::{
    DIM_ASPECT, DIM_PARALLEL, DIM_PITCH, DIM_PROP, DIM_SERIES, DIM_SPAN, DIM_TW, DIMS, Family,
    INCH, Requirements,
};

/// One sentence: i18n key and its `{0}`, `{1}`... arguments. Arguments that are themselves
/// i18n keys are listed in `nested` positions (translated by the UI before formatting).
#[derive(Clone, Debug, PartialEq)]
pub struct Line {
    pub key: &'static str,
    pub args: Vec<Arg>,
}

/// A sentence argument: a ready number / text or another i18n key.
#[derive(Clone, Debug, PartialEq)]
pub enum Arg {
    Text(String),
    Key(&'static str),
}

fn txt(s: String) -> Arg {
    Arg::Text(s)
}

fn f(x: f64, dec: usize) -> String {
    if x.is_finite() {
        format!("{x:.dec$}")
    } else {
        "—".into()
    }
}

fn signed(x: f64, dec: usize) -> String {
    if !x.is_finite() {
        return "—".into();
    }
    let s = format!("{:.dec$}", x.abs());
    if x >= 0.0 {
        format!("+{s}")
    } else {
        format!("−{s}")
    }
}

/// Phrase for a one-step move along a dimension (i18n key).
pub fn dim_key(dim: usize, up: bool) -> Option<&'static str> {
    Some(match (dim, up) {
        (DIM_SPAN, true) => "opt.dim.span_up",
        (DIM_SPAN, false) => "opt.dim.span_down",
        (DIM_ASPECT, true) => "opt.dim.aspect_up",
        (DIM_ASPECT, false) => "opt.dim.aspect_down",
        (DIM_SERIES, true) => "opt.dim.series_up",
        (DIM_SERIES, false) => "opt.dim.series_down",
        (DIM_PARALLEL, true) => "opt.dim.parallel_up",
        (DIM_PARALLEL, false) => "opt.dim.parallel_down",
        (DIM_TW, true) => "opt.dim.tw_up",
        (DIM_TW, false) => "opt.dim.tw_down",
        (DIM_PROP, true) => "opt.dim.prop_up",
        (DIM_PROP, false) => "opt.dim.prop_down",
        (DIM_PITCH, true) => "opt.dim.pitch_up",
        (DIM_PITCH, false) => "opt.dim.pitch_down",
        _ => return None,
    })
}

/// What a one-step move along one dimension changes.
#[derive(Clone, Debug, PartialEq)]
pub struct Neighbour {
    pub dim: usize,
    pub up: bool,
    pub index: usize,
    pub d_endurance_min: f64,
    pub d_mass_kg: f64,
    pub d_cost: f64,
    /// The worst limit the neighbour breaks (that the chosen design does not).
    pub blocked_by: Option<Limit>,
}

/// All grid neighbours of outcome `i` (one step along one swept dimension).
pub fn neighbours(r: &SweepResult, i: usize) -> Vec<Neighbour> {
    let o = &r.outcomes[i];
    let mut out = Vec::new();
    for dim in 0..DIMS {
        if dim_key(dim, true).is_none() {
            continue;
        }
        for up in [true, false] {
            let mut idx = o.idx;
            let v = idx[dim] as i32 + if up { 1 } else { -1 };
            if v < 0 || v >= u16::MAX as i32 {
                continue;
            }
            idx[dim] = v as u16;
            let Some(&j) = r.index.get(&idx) else {
                continue;
            };
            let n = &r.outcomes[j];
            let blocked_by = n
                .violations()
                .into_iter()
                .find(|c| o.slack(c.limit).is_none_or(|s| s >= 0.0))
                .map(|c| c.limit);
            out.push(Neighbour {
                dim,
                up,
                index: j,
                d_endurance_min: n.endurance_min - o.endurance_min,
                d_mass_kg: n.mtow_kg - o.mtow_kg,
                d_cost: n.cost.total - o.cost.total,
                blocked_by,
            });
        }
    }
    out
}

/// One sentence for a neighbour move.
pub fn neighbour_line(n: &Neighbour) -> Option<Line> {
    let dim = Arg::Key(dim_key(n.dim, n.up)?);
    Some(match n.blocked_by {
        Some(l) => Line {
            key: "opt.why.step_blocked",
            args: vec![dim, Arg::Key(l.key())],
        },
        None => Line {
            key: "opt.why.step_trade",
            args: vec![
                dim,
                txt(signed(n.d_endurance_min, 1)),
                txt(signed(n.d_mass_kg * 1000.0, 0)),
                txt(signed(n.d_cost, 0)),
            ],
        },
    })
}

/// Neighbours worth telling a beginner about, most useful first: moves that would give more
/// flight time but break a limit (they show what holds the design back), then the trades with
/// the largest change in flight time.
pub fn key_neighbours(r: &SweepResult, i: usize, max: usize) -> Vec<Neighbour> {
    let mut all = neighbours(r, i);
    let gain = |n: &Neighbour| {
        if n.d_endurance_min.is_finite() {
            n.d_endurance_min
        } else {
            0.0
        }
    };
    all.sort_by(|a, b| {
        let ka = (a.blocked_by.is_none(), -gain(a).abs());
        let kb = (b.blocked_by.is_none(), -gain(b).abs());
        ka.0.cmp(&kb.0).then(ka.1.total_cmp(&kb.1))
    });
    // Blocked moves that would not even help are noise; keep the useful ones.
    all.retain(|n| n.blocked_by.is_none() || gain(n) > 0.0 || !n.d_endurance_min.is_finite());
    let mut seen_dims = Vec::new();
    let mut out = Vec::new();
    for n in all {
        if out.len() >= max {
            break;
        }
        if seen_dims.contains(&n.dim) {
            continue;
        }
        seen_dims.push(n.dim);
        out.push(n);
    }
    out
}

/// Sentences describing the design itself (wing, battery, motor and propeller).
pub fn design_lines(fam: Family, o: &Outcome) -> Vec<Line> {
    let d = &o.design;
    let mut v = Vec::new();
    if fam == Family::FixedWing {
        v.push(Line {
            key: "opt.why.wing",
            args: vec![
                txt(f(d.span_m, 2)),
                txt(f(o.wing_area_m2, 3)),
                txt(f(d.aspect, 1)),
            ],
        });
    }
    v.push(Line {
        key: "opt.why.battery",
        args: vec![
            txt(format!("{}S{}P", d.series, d.parallel)),
            txt(d.cell.clone()),
            txt(f(o.pack_wh, 0)),
            txt(f(o.pack_mass_kg * 1000.0, 0)),
        ],
    });
    let prop = if !d.prop_label.is_empty() {
        d.prop_label.clone()
    } else {
        super::prop_catalog::format_prop_label(
            d.prop_d_m / INCH,
            d.pitch_m / INCH,
            d.prop_blades.max(2),
        )
    };
    v.push(Line {
        key: if fam == Family::FixedWing {
            "opt.why.motor_fw"
        } else {
            "opt.why.motor_mr"
        },
        args: vec![
            txt(f(o.motor_kv, 0)),
            txt(f(o.motor_power_w, 0)),
            txt(prop),
            txt(f(o.throttle * 100.0, 0)),
            txt(o.n_motors.to_string()),
        ],
    });
    v
}

/// The full explanation of outcome `i` in its `role`.
pub fn explain(r: &SweepResult, i: usize, role: Role, req: &Requirements) -> Vec<Line> {
    let o = &r.outcomes[i];
    let mut v = Vec::new();
    if o.feasible() {
        v.push(Line {
            key: "opt.why.meets",
            args: vec![
                txt(f(o.endurance_min, 0)),
                txt(f(req.endurance_min, 0)),
                txt(f(o.mtow_kg, 2)),
                txt(f(req.mtow_max_kg, 2)),
                txt(f(o.cost.total, 0)),
                txt(f(req.cost_max_usd, 0)),
            ],
        });
    } else {
        let names: Vec<Arg> = o
            .violations()
            .into_iter()
            .take(3)
            .map(|c| Arg::Key(c.limit.key()))
            .collect();
        v.push(Line {
            key: match names.len() {
                0 | 1 => "opt.why.misses_1",
                2 => "opt.why.misses_2",
                _ => "opt.why.misses_3",
            },
            args: names,
        });
    }
    v.push(Line {
        key: role.why_key(),
        args: vec![],
    });
    if o.feasible() {
        match o.tightest() {
            Some(c) if c.slack < NEAR_LIMIT => v.push(Line {
                key: c.limit.tight_key(),
                args: vec![txt(f(c.slack * 100.0, 0))],
            }),
            _ => v.push(Line {
                key: "opt.why.no_tight",
                args: vec![],
            }),
        }
    }
    for n in key_neighbours(r, i, 3) {
        if let Some(l) = neighbour_line(&n) {
            v.push(l);
        }
    }
    v.extend(design_lines(r.family, o));
    v
}
