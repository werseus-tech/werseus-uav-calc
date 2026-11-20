// SPDX-License-Identifier: AGPL-3.0-or-later
//! Evaluation of one candidate: mass, endurance, cost and the limit checks.
//!
//! Every limit is reported as a relative margin ("slack"): `0.20` means 20 % to spare, a
//! negative value means the limit is broken by that fraction. A design is feasible when no
//! slack is negative.
use super::prices::{CostBreakdown, CostInputs, PriceTable};
use super::space::{Design, Family, GridIdx, INCH, Requirements, Trial, rated_power_w};
use crate::calc::performance;
use crate::calc::{Library, Model, Sev, Warn, evaluate};
use crate::project::Project;
use crate::propcurves::{self, ModeStatus, Overrides};

/// Highest multirotor hover throttle accepted: above it there is too little thrust left to
/// climb, manoeuvre and hold position in wind. With thrust rising roughly with the square of
/// throttle this is the usual "T/W of at least 2" rule.
pub const MAX_HOVER_THROTTLE: f64 = 0.70;
/// Lowest multirotor full-throttle thrust / weight accepted (same reserve as
/// [`MAX_HOVER_THROTTLE`], checked on thrust directly).
pub const MR_MIN_TW: f64 = 2.0;
/// Lowest fixed-wing static thrust / weight accepted. Hand-launched and bungee-launched
/// aircraft below about 0.5 sink off the hand before they reach flying speed, whatever the
/// launch formula says for the ideal case.
pub const FW_MIN_STATIC_TW: f64 = 0.5;
/// Lowest accepted ratio of propeller diameter to fuselage diameter: a smaller propeller works
/// mostly in the fuselage wake and blockage.
pub const FW_MIN_PROP_TO_FUSE: f64 = 1.2;
/// Largest accepted ratio of propeller diameter to wing span. The project has no landing gear
/// or tail geometry for an exact check, so this keeps the propeller clear of the ground on a
/// belly landing and of the tail booms on typical layouts.
pub const FW_MAX_PROP_TO_SPAN: f64 = 0.25;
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
    /// Thrust at launch speed below what the launch needs, or static thrust / weight below
    /// [`FW_MIN_STATIC_TW`] (fixed wing).
    Launch,
    /// Full-throttle thrust at the climb speed too low for the project's climb rate (fixed wing).
    Climb,
    /// Motor winding temperature in cruise / hover above its limit, or full-throttle motor
    /// current above the motor or ESC rating.
    Motor,
    /// Propeller too small for the fuselage or too large for the airframe (fixed wing), or
    /// rotors closer than the prop-to-prop clearance of the frame (multirotor).
    Clearance,
    /// The battery would have to sit outside the fuselage to balance the aircraft (fixed wing).
    BatteryFit,
    /// Full-throttle battery current (propulsion plus hotel load) above the pack's continuous
    /// limit.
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
            Limit::Climb => "opt.limit.climb",
            Limit::Motor => "opt.limit.motor",
            Limit::Clearance => "opt.limit.clearance",
            Limit::BatteryFit => "opt.limit.battery_fit",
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
            Limit::Climb => "opt.tight.climb",
            Limit::Motor => "opt.tight.motor",
            Limit::Clearance => "opt.tight.clearance",
            Limit::BatteryFit => "opt.tight.battery_fit",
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
    /// Multirotor frame size (diagonal) [m]; NaN for a fixed wing.
    pub frame_size_m: f64,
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

/// Margin of `value` below the upper limit `limit`. A missing limit (NaN or infinite) is
/// unconstrained; a zero or negative limit can never be met.
fn rel(limit: f64, value: f64) -> f64 {
    if limit.is_nan() || limit == f64::INFINITY {
        return f64::INFINITY;
    }
    if !value.is_finite() || limit <= 0.0 {
        return -1.0;
    }
    (limit - value) / limit
}

/// Margin of `value` above the lower limit `need` (> 0).
fn above(need: f64, value: f64) -> f64 {
    if !(need.is_finite() && need > 0.0) {
        return f64::INFINITY;
    }
    if !value.is_finite() {
        return -1.0;
    }
    (value - need) / need
}

/// Margin of the battery rows inside the fuselage `[0, l_fuse]`, as a fraction of its length
/// (negative when a row sits outside it).
fn battery_fit_slack(p: &Project) -> f64 {
    let l = p.l_fuse;
    if !(l.is_finite() && l > 0.0) {
        return f64::INFINITY;
    }
    p.components
        .iter()
        .filter(|c| c.link == crate::project::Link::Battery)
        .map(|c| {
            if c.x.is_finite() {
                c.x.min(l - c.x) / l
            } else {
                -1.0
            }
        })
        .fold(f64::INFINITY, f64::min)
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
    let fam = Family::of(p.drone_type).unwrap_or(Family::FixedWing);
    // Grid candidates must stay inside the accepted ranges (the user's own design, marked by
    // `u16::MAX` indices, is evaluated as it is).
    let is_candidate = idx != [u16::MAX; super::space::DIMS];
    let out_of_bounds = is_candidate && !design.in_bounds(fam);
    let blocked = !m.inputs_ok || model_issue.is_some() || out_of_bounds;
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
        checks.push(Check {
            limit: Limit::Clearance,
            slack: above(FW_MIN_PROP_TO_FUSE * p.d_fuse, p.d_prop)
                .min(rel(FW_MAX_PROP_TO_SPAN * p.b, p.d_prop)),
        });
        checks.push(Check {
            limit: Limit::BatteryFit,
            slack: battery_fit_slack(p),
        });
    } else {
        // Rotors must keep the prop-to-prop clearance of the frame (the frame only changes when
        // the user allows it, see `Requirements::allow_frame_resize`).
        checks.push(Check {
            limit: Limit::Clearance,
            slack: rel(m.mr.d_prop_max, p.mr_d_prop),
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
            let w = if mr { m.mr.w } else { m.weight.w };
            motor_kv = u.motor.kv;
            // The hotel load (avionics, payload) draws from the same pack.
            current_full_a = n * full.i_bat_a + p.p_hotel.max(0.0) / full.v_bus.max(0.1);
            checks.push(Check {
                limit: Limit::Current,
                slack: rel(u.pack.max_cont_a, current_full_a),
            });
            // Multirotor thrust reserve: real full-throttle T/W and hover throttle together.
            let mut reserve = above(MR_MIN_TW, n * full.thrust_n / w);
            if !mr {
                // Launch: the real thrust at launch speed against the launch formula, and a
                // static T/W floor for a hand launch.
                // An invalid launch speed or climb speed fails its check (it is never treated as
                // "no requirement").
                let valid = |x: f64| x.is_finite() && x > 0.0;
                let launch_slack = if valid(p.v_launch) {
                    let at_launch = u.operating_point(1.0, p.v_launch).thrust_n / w;
                    above(m.cons.launch_tw, at_launch)
                        .min(above(FW_MIN_STATIC_TW, full.thrust_n / w))
                } else {
                    -1.0
                };
                checks.push(Check {
                    limit: Limit::Launch,
                    slack: launch_slack,
                });
                // Climb at v_y with the project's climb rate: T = W (rc / v_y + D / L).
                let v_y = p.v_y;
                let climb_slack = if valid(v_y) {
                    let need =
                        w * (p.rc.max(0.0) / v_y + 1.0 / performance::at_speed(v_y, &m.perf_in).ld);
                    if valid(need) {
                        above(need, u.operating_point(1.0, v_y).thrust_n)
                    } else {
                        -1.0
                    }
                } else {
                    -1.0
                };
                checks.push(Check {
                    limit: Limit::Climb,
                    slack: climb_slack,
                });
            }
            checks.push(Check {
                limit: Limit::TipSpeed,
                slack: rel(u.rpm_limit, full.rpm),
            });
            // Full-throttle motor current within the motor and ESC ratings.
            let i_rating = u.motor.i_max_a.min(if u.esc.i_max_a > 0.0 {
                u.esc.i_max_a
            } else {
                f64::INFINITY
            });
            let mut motor_slack = rel(i_rating, full.i_motor_a);
            if mode.status == ModeStatus::Ok {
                endurance_min = mode.time_min.unwrap_or(f64::NAN);
                throttle = mode.throttle.unwrap_or(f64::NAN);
                // Sustained winding temperature at the cruise / hover point, measured as the
                // margin of the temperature rise over ambient.
                let v_op = if mr { 0.0 } else { p.v_cr };
                let op = u.operating_point(throttle, v_op);
                let rise_limit = u.motor.t_limit_c - crate::propcurves::model::T_AMBIENT_C;
                motor_slack = motor_slack.min(rel(
                    rise_limit,
                    op.temp_c - crate::propcurves::model::T_AMBIENT_C,
                ));
                checks.push(Check {
                    limit: Limit::Thrust,
                    slack: f64::INFINITY,
                });
                reserve = reserve.min(rel(MAX_HOVER_THROTTLE, throttle));
            } else {
                checks.push(Check {
                    limit: Limit::Thrust,
                    slack: -1.0,
                });
            }
            checks.push(Check {
                limit: Limit::Motor,
                slack: motor_slack,
            });
            if mr {
                checks.push(Check {
                    limit: Limit::HoverThrottle,
                    slack: reserve,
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
        frame_size_m: if mr { p.mr_frame_size } else { f64::NAN },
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
