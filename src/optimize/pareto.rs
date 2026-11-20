// SPDX-License-Identifier: AGPL-3.0-or-later
//! Pareto front (minimum mass, maximum endurance, minimum cost) and the recommended picks.
use super::eval::Outcome;

/// Why a design is suggested.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Closest to the ideal point (lightest, longest, cheapest at once) after normalising.
    Balanced,
    Lightest,
    Cheapest,
    Longest,
    /// No design meets every limit; this one misses them by the smallest total amount.
    Closest,
}

impl Role {
    pub fn key(self) -> &'static str {
        match self {
            Role::Balanced => "opt.role.balanced",
            Role::Lightest => "opt.role.lightest",
            Role::Cheapest => "opt.role.cheapest",
            Role::Longest => "opt.role.longest",
            Role::Closest => "opt.role.closest",
        }
    }

    /// Plain explanation of the role (i18n key).
    pub fn why_key(self) -> &'static str {
        match self {
            Role::Balanced => "opt.why.role.balanced",
            Role::Lightest => "opt.why.role.lightest",
            Role::Cheapest => "opt.why.role.cheapest",
            Role::Longest => "opt.why.role.longest",
            Role::Closest => "opt.why.role.closest",
        }
    }
}

/// Objective vector, all minimised: `[mass, -endurance, cost]`.
pub type Objectives = [f64; 3];

pub fn objectives(o: &Outcome) -> Objectives {
    [o.mtow_kg, -o.endurance_min, o.cost.total]
}

/// `a` dominates `b`: no worse in every objective and better in at least one.
pub fn dominates(a: &Objectives, b: &Objectives) -> bool {
    let mut strictly = false;
    for k in 0..3 {
        if a[k] > b[k] {
            return false;
        }
        if a[k] < b[k] {
            strictly = true;
        }
    }
    strictly
}

/// Indices of the non-dominated points (all finite points take part). Sorting by the first
/// objective means a dominating point is always visited before the points it dominates, so
/// each point is only compared with the front found so far: `O(n log n + n F)`.
pub fn front_of(points: &[Objectives]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..points.len())
        .filter(|&i| points[i].iter().all(|x| x.is_finite()))
        .collect();
    order.sort_by(|&a, &b| {
        let (pa, pb) = (&points[a], &points[b]);
        pa[0]
            .total_cmp(&pb[0])
            .then(pa[1].total_cmp(&pb[1]))
            .then(pa[2].total_cmp(&pb[2]))
            .then(a.cmp(&b))
    });
    let mut front: Vec<usize> = Vec::new();
    for i in order {
        let p = &points[i];
        let dominated = front
            .iter()
            .any(|&j| dominates(&points[j], p) || points[j] == *p);
        if !dominated {
            front.push(i);
        }
    }
    front.sort_unstable();
    front
}

/// Pareto front of the feasible outcomes (indices into `outcomes`).
pub fn front(outcomes: &[Outcome]) -> Vec<usize> {
    let feasible: Vec<usize> = (0..outcomes.len())
        .filter(|&i| outcomes[i].feasible() && outcomes[i].endurance_min.is_finite())
        .collect();
    let pts: Vec<Objectives> = feasible.iter().map(|&i| objectives(&outcomes[i])).collect();
    front_of(&pts).into_iter().map(|k| feasible[k]).collect()
}

/// The suggested designs.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Picks {
    pub balanced: Option<usize>,
    pub lightest: Option<usize>,
    pub cheapest: Option<usize>,
    pub longest: Option<usize>,
    /// Only when no design is feasible.
    pub closest: Option<usize>,
}

fn arg_min(idx: &[usize], f: impl Fn(usize) -> f64) -> Option<usize> {
    idx.iter()
        .copied()
        .filter(|&i| f(i).is_finite())
        .min_by(|&a, &b| f(a).total_cmp(&f(b)).then(a.cmp(&b)))
}

/// Pick the suggestions from the front. "Balanced" normalises each objective to `0..1` over
/// the front and takes the point closest (Euclidean) to the ideal corner.
pub fn picks(outcomes: &[Outcome], front: &[usize]) -> Picks {
    if front.is_empty() {
        let valid: Vec<usize> = (0..outcomes.len())
            .filter(|&i| !outcomes[i].model_error())
            .collect();
        // A design that flies (finite endurance) but misses a requirement is always a better
        // starting point than one whose propulsion cannot even reach cruise or hover.
        let flying: Vec<usize> = valid
            .iter()
            .copied()
            .filter(|&i| outcomes[i].endurance_min.is_finite())
            .collect();
        let candidates = if flying.is_empty() { valid } else { flying };
        return Picks {
            closest: arg_min(&candidates, |i| outcomes[i].violation_total()),
            ..Default::default()
        };
    }
    let obj: Vec<Objectives> = front.iter().map(|&i| objectives(&outcomes[i])).collect();
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for o in &obj {
        for k in 0..3 {
            lo[k] = lo[k].min(o[k]);
            hi[k] = hi[k].max(o[k]);
        }
    }
    let norm = |o: &Objectives| -> f64 {
        (0..3)
            .map(|k| {
                let span = hi[k] - lo[k];
                let x = if span > 1e-12 {
                    (o[k] - lo[k]) / span
                } else {
                    0.0
                };
                x * x
            })
            .sum::<f64>()
            .sqrt()
    };
    let pos = |i: usize| front.iter().position(|&j| j == i).unwrap_or(0);
    Picks {
        balanced: arg_min(front, |i| norm(&obj[pos(i)])),
        lightest: arg_min(front, |i| outcomes[i].mtow_kg),
        cheapest: arg_min(front, |i| outcomes[i].cost.total),
        longest: arg_min(front, |i| -outcomes[i].endurance_min),
        closest: None,
    }
}

/// Up to three distinct suggestions for the simple view: balanced, cheapest, longest flight
/// (the lightest fills a slot when two of them coincide). Without a feasible design, the
/// closest miss alone.
pub fn top3(p: &Picks) -> Vec<(Role, usize)> {
    if let Some(c) = p.closest {
        return vec![(Role::Closest, c)];
    }
    let mut out: Vec<(Role, usize)> = Vec::new();
    for (role, i) in [
        (Role::Balanced, p.balanced),
        (Role::Cheapest, p.cheapest),
        (Role::Longest, p.longest),
        (Role::Lightest, p.lightest),
    ] {
        if let Some(i) = i {
            if out.len() < 3 && !out.iter().any(|(_, j)| *j == i) {
                out.push((role, i));
            }
        }
    }
    out
}
