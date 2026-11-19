// SPDX-License-Identifier: AGPL-3.0-or-later
//! Evaluation of one candidate: mass, endurance, cost and the limit checks.
//!
//! Every limit is reported as a relative margin ("slack"): `0.20` means 20 % to spare, a
//! negative value means the limit is broken by that fraction. A design is feasible when no
//! slack is negative.
use super::prices::{CostBreakdown, CostInputs, PriceTable};
use super::space::{Design, Family, GridIdx, INCH, Requirements, Trial, rated_power_w};
use crate::calc::{Library, Model, Sev, Warn, evaluate};
use crate::project::Project;
use crate::propcurves::{self, ModeStatus, Overrides};

/// Highest multirotor hover throttle accepted: above it there is too little thrust left to
/// climb, manoeuvre and hold position in wind.
pub const MAX_HOVER_THROTTLE: f64 = 0.75;
/// A limit with less relative margin than this counts as "the active constraint".
pub const NEAR_LIMIT: f64 = 0.05;

/// Error-level warnings of the main model that the optimizer checks itself (with a margin), so
/// they do not count as a separate model error: stall speed, spar stress, battery current and
/// multirotor thrust reserve.
const COVERED_ERRORS: [&str; 5] = [
    "warn.design_point.stall_not_satisfied",
    "warn.structure.spar_stress_exceeded",
    "warn.propulsion.current_limit_exceeded",
    "warn.mr.hover_current_high",
    "warn.mr.tw_low",
];

/// A checked limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Limit {
    /// Flight time below the target.
    Endurance,
    /// Take-off mass above the maximum.
    Mtow,
    /// Cost above the maximum.
    Cost,
    /// Stall speed above the project's limit (fixed wing).
    Stall,
    /// Spar stress margin (fixed wing).
    Structure,
    /// Static thrust below what launch / take-off needs (fixed wing).
    Launch,
    /// Full-throttle battery current above the pack's continuous limit.
    Current,
    /// Propeller tip speed above the project's tip Mach limit at full throttle.
    TipSpeed,
    /// The propulsion cannot reach cruise (fixed wing) or hover (multirotor) thrust.
    Thrust,
    /// Hover needs more than [`MAX_HOVER_THROTTLE`].
    HoverThrottle,
    /// The main model rejects the inputs (invalid geometry, error warnings).
    Model,
}

impl Limit {
    /// Short name (i18n key).
    pub fn key(self) -> &'static str {
        match self {
            Limit::Endurance => "opt.limit.endurance",
            Limit::Mtow => "opt.limit.mtow",
            Limit::Cost => "opt.limit.cost",
            Limit::Stall => "opt.limit.stall",
            Limit::Structure => "opt.limit.structure",
            Limit::Launch => "opt.limit.launch",
            Limit::Current => "opt.limit.current",
            Limit::TipSpeed => "opt.limit.tip_speed",
            Limit::Thrust => "opt.limit.thrust",
            Limit::HoverThrottle => "opt.limit.hover_throttle",
            Limit::Model => "opt.limit.model",
        }
    }

    /// One plain sentence on what being close to this limit means (i18n key, arg `{0}` = margin
    /// in percent).
    pub fn tight_key(self) -> &'static str {
        match self {
            Limit::Endurance => "opt.tight.endurance",
            Limit::Mtow => "opt.tight.mtow",
            Limit::Cost => "opt.tight.cost",
            Limit::Stall => "opt.tight.stall",
            Limit::Structure => "opt.tight.structure",
            Limit::Launch => "opt.tight.launch",
            Limit::Current => "opt.tight.current",
            Limit::TipSpeed => "opt.tight.tip_speed",
            Limit::Thrust => "opt.tight.thrust",
            Limit::HoverThrottle => "opt.tight.hover_throttle",
            Limit::Model => "opt.tight.model",
        }
    }

    /// The user's own requirements (as opposed to engineering limits of the model).
    pub fn is_requirement(self) -> bool {
        matches!(self, Limit::Endurance | Limit::Mtow | Limit::Cost)
    }
}

/// One checked limit with its relative margin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Check {
    pub limit: Limit,
    pub slack: f64,
}

/// Result of one candidate.
#[derive(Clone, Debug)]
pub struct Outcome {
    pub design: Design,
    /// Grid position (`u16::MAX` everywhere for the user's own design).
    pub idx: GridIdx,
    pub mtow_kg: f64,
    /// Flight time [min] from the motor / propeller model; NaN if it could not be solved.
    pub endurance_min: f64,
    pub cost: CostBreakdown,
    pub wing_area_m2: f64,
    pub pack_wh: f64,
    pub pack_mass_kg: f64,
    pub pack_voltage: f64,
    /// Rated electrical power per motor [W].
    pub motor_power_w: f64,
    /// KV of the motor matched to this propeller, voltage and thrust (NaN if none).
    pub motor_kv: f64,
    pub n_motors: u32,
    /// Throttle in cruise (fixed wing) or hover (multirotor), 0..1; NaN if unreachable.
    pub throttle: f64,
    /// Total battery current at full throttle [A].
    pub current_full_a: f64,
    pub v_stall_ms: f64,
    pub checks: Vec<Check>,
    /// The first error-level warning of the main model that no optimizer check covers.
    pub model_issue: Option<Warn>,
}

impl Outcome {
    pub fn feasible(&self) -> bool {
        self.checks.iter().all(|c| c.slack >= 0.0)
    }

    /// True if the main model rejected the design (it must never be applied).
    pub fn model_error(&self) -> bool {
        self.checks
            .iter()
            .any(|c| c.limit == Limit::Model && c.slack < 0.0)
    }

    /// Broken limits, worst first.
    pub fn violations(&self) -> Vec<Check> {
        let mut v: Vec<Check> = self
            .checks
            .iter()
            .copied()
            .filter(|c| c.slack < 0.0)
            .collect();
        v.sort_by(|a, b| a.slack.total_cmp(&b.slack));
        v
    }

    /// Sum of the relative shortfalls of all broken limits (0 for a feasible design).
    pub fn violation_total(&self) -> f64 {
        self.checks
            .iter()
            .filter(|c| c.slack < 0.0)
            .map(|c| -c.slack)
            .sum()
    }

    /// Smallest margin among the satisfied limits.
    pub fn tightest(&self) -> Option<Check> {
        self.checks
            .iter()
            .copied()
            .filter(|c| c.slack >= 0.0 && c.slack.is_finite())
            .min_by(|a, b| a.slack.total_cmp(&b.slack))
    }

    pub fn slack(&self, l: Limit) -> Option<f64> {
        self.checks.iter().find(|c| c.limit == l).map(|c| c.slack)
    }
}

fn rel(limit: f64, value: f64) -> f64 {
    if !(limit.is_finite() && limit > 0.0) {
        return f64::INFINITY;
    }
    if !value.is_finite() {
        return -1.0;
    }
    (limit - value) / limit
}

/// Cost inputs of an evaluated project (shared by candidates and the user's own design).
pub fn cost_inputs(p: &Project, m: &Model) -> CostInputs {
    let fam = Family::of(p.drone_type);
    let mr = fam == Some(Family::Multirotor);
    let n_motors = if mr { m.mr.n_motors.max(1) } else { 1 };
    let motor_power_w = rated_power_w(p, m);
    let v = m.weight.pack_voltage.max(0.1);
    CostInputs {
        pack_wh: m.weight.pack_wh,
        n_motors,
        motor_power_w,
        esc_current_a: motor_power_w / v,
        prop_d_in: if mr { p.mr_d_prop } else { p.d_prop } / INCH,
        wing_area_m2: p.s,
        spar_len_m: p.l_spar,
        frame_mass_kg: p.mr_m_frame,
        fixed_wing: !mr,
    }
}

/// Evaluate an already built trial project.
pub fn outcome(
    t: &Trial,
    design: Design,
    idx: GridIdx,
    req: &Requirements,
    prices: &PriceTable,
) -> Outcome {
    let p = &t.project;
    let m = &t.model;
    let mr = Family::of(p.drone_type) == Some(Family::Multirotor);
    let mut checks = Vec::with_capacity(10);
    let model_issue = m
        .warnings
        .iter()
        .find(|w| w.sev == Sev::Err && !COVERED_ERRORS.contains(&w.msg_key))
        .cloned();
    let blocked = !m.inputs_ok || model_issue.is_some();
    checks.push(Check {
        limit: Limit::Model,
        slack: if blocked { -1.0 } else { f64::INFINITY },
    });
    let mtow_kg = if mr { m.mr.m_mtow } else { m.weight.m_mtow };
    let ci = cost_inputs(p, m);
    let cost = prices.cost(&ci);
    checks.push(Check {
        limit: Limit::Mtow,
        slack: rel(req.mtow_max_kg, mtow_kg),
    });
    checks.push(Check {
        limit: Limit::Cost,
        slack: rel(req.cost_max_usd, cost.total),
    });
    if !mr {
        checks.push(Check {
            limit: Limit::Stall,
            slack: rel(p.v_stall_req, m.cons.v_stall),
        });
        checks.push(Check {
            limit: Limit::Structure,
            slack: if m.st.ms.is_finite() { m.st.ms } else { -1.0 },
        });
        let need = m.cons.launch_tw;
        checks.push(Check {
            limit: Limit::Launch,
            slack: if need.is_finite() && need > 0.0 {
                (p.tw_static - need) / need
            } else {
                f64::INFINITY
            },
        });
    }

    let mut endurance_min = f64::NAN;
    let mut throttle = f64::NAN;
    let mut motor_kv = f64::NAN;
    let mut current_full_a = f64::NAN;
    if m.inputs_ok {
        let setup = propcurves::build(p, m, &[Overrides::default(); 2]);
        let unit = if mr {
            setup.lift.as_ref()
        } else {
            setup.forward.as_ref()
        };
        if let Some(u) = unit {
            let mode = if mr {
                propcurves::lift_hover(p, m, u)
            } else {
                propcurves::forward_cruise(p, m, u)
            };
            let full = u.operating_point(1.0, 0.0);
            let n = u.n_motors as f64;
            motor_kv = u.motor.kv;
            current_full_a = n * full.i_bat_a;
            checks.push(Check {
                limit: Limit::Current,
                slack: rel(u.pack.max_cont_a, current_full_a),
            });
            checks.push(Check {
                limit: Limit::TipSpeed,
                slack: rel(u.rpm_limit, full.rpm),
            });
            if mode.status == ModeStatus::Ok {
                endurance_min = mode.time_min.unwrap_or(f64::NAN);
                throttle = mode.throttle.unwrap_or(f64::NAN);
                checks.push(Check {
                    limit: Limit::Thrust,
                    slack: f64::INFINITY,
                });
                if mr {
                    checks.push(Check {
                        limit: Limit::HoverThrottle,
                        slack: rel(MAX_HOVER_THROTTLE, throttle),
                    });
                }
            } else {
                checks.push(Check {
                    limit: Limit::Thrust,
                    slack: -1.0,
                });
            }
        }
    }
    checks.push(Check {
        limit: Limit::Endurance,
        slack: if req.endurance_min > 0.0 {
            if endurance_min.is_finite() {
                (endurance_min - req.endurance_min) / req.endurance_min
            } else {
                -1.0
            }
        } else {
            f64::INFINITY
        },
    });

    Outcome {
        design,
        idx,
        mtow_kg,
        endurance_min,
        cost,
        wing_area_m2: if mr { 0.0 } else { p.s },
        pack_wh: m.weight.pack_wh,
        pack_mass_kg: m.weight.m_battery,
        pack_voltage: m.weight.pack_voltage,
        motor_power_w: ci.motor_power_w,
        motor_kv,
        n_motors: ci.n_motors,
        throttle,
        current_full_a,
        v_stall_ms: if mr { f64::NAN } else { m.cons.v_stall },
        checks,
        model_issue,
    }
}

/// Build and evaluate one grid candidate.
pub fn evaluate_design(
    base: &Project,
    req: &Requirements,
    d: &Design,
    idx: GridIdx,
    prices: &PriceTable,
    lib: &Library,
) -> Outcome {
    let t = super::space::trial(base, req, d, lib);
    outcome(&t, d.clone(), idx, req, prices)
}

/// The user's current design, evaluated as it is (no re-sizing), for comparison.
pub fn baseline(base: &Project, req: &Requirements, prices: &PriceTable, lib: &Library) -> Outcome {
    let model = evaluate(base, lib);
    let design = super::space::design_of(base, &model);
    let t = Trial {
        project: base.clone(),
        model,
    };
    outcome(&t, design, [u16::MAX; super::space::DIMS], req, prices)
}
