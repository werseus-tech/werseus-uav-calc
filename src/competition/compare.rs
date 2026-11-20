// SPDX-License-Identifier: AGPL-3.0-or-later
//! Side-by-side comparison of two designs (metrics + competition rule evaluation).

use super::CompetitionTemplate;
use super::check::{CheckSummary, RuleResult, check};
use crate::bom;
use crate::calc::{Library, Model, evaluate};
use crate::i18n::{Lang, tf_lang};
use crate::physics::constants::INCH;
use crate::project::{DroneType, Project};
use std::collections::HashMap;

#[derive(Clone)]
pub struct DesignSnapshot {
    pub label: String,
    pub project: Project,
    pub model: Model,
}

impl DesignSnapshot {
    pub fn from_project(label: impl Into<String>, project: Project, lib: &Library) -> Self {
        let model = evaluate(&project, lib);
        Self {
            label: label.into(),
            project,
            model,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BetterSide {
    A,
    B,
    Equal,
    Neutral,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ComparisonRow {
    pub label_key: &'static str,
    pub unit: &'static str,
    pub val_a: String,
    pub val_b: String,
    pub delta: String,
    pub better: BetterSide,
}

#[derive(Clone, Debug)]
pub struct DesignComparison {
    pub rows: Vec<ComparisonRow>,
    pub rules_a: Vec<RuleResult>,
    pub rules_b: Vec<RuleResult>,
    pub summary_a: CheckSummary,
    pub summary_b: CheckSummary,
}

#[derive(Clone, Copy)]
enum Dir {
    HigherBetter,
    LowerBetter,
    Neutral,
}

fn compare_numeric(
    label_key: &'static str,
    unit: &'static str,
    a: Option<f64>,
    b: Option<f64>,
    decimals: usize,
    tol: f64,
    dir: Dir,
) -> ComparisonRow {
    let fmt_opt = |v: Option<f64>| match v {
        Some(x) if x.is_finite() => format!("{x:.decimals$}"),
        _ => "—".to_string(),
    };
    let val_a = fmt_opt(a);
    let val_b = fmt_opt(b);
    let (delta, better) = match (a, b) {
        (Some(va), Some(vb)) if va.is_finite() && vb.is_finite() => {
            let d = vb - va;
            let delta = if d.abs() < tol {
                format!("0.{:0>decimals$}", "", decimals = decimals)
            } else {
                format!("{d:+.decimals$}")
            };
            let better = if d.abs() < tol {
                match dir {
                    Dir::Neutral => BetterSide::Neutral,
                    _ => BetterSide::Equal,
                }
            } else {
                match dir {
                    Dir::HigherBetter => {
                        if vb > va {
                            BetterSide::B
                        } else {
                            BetterSide::A
                        }
                    }
                    Dir::LowerBetter => {
                        if vb < va {
                            BetterSide::B
                        } else {
                            BetterSide::A
                        }
                    }
                    Dir::Neutral => BetterSide::Neutral,
                }
            };
            (delta, better)
        }
        _ => ("—".to_string(), BetterSide::Neutral),
    };
    ComparisonRow {
        label_key,
        unit,
        val_a,
        val_b,
        delta,
        better,
    }
}

fn mtow_of(p: &Project, m: &Model) -> Option<f64> {
    if !m.inputs_ok {
        return None;
    }
    let v = if p.drone_type == DroneType::Multirotor {
        m.mr.m_mtow
    } else {
        m.weight.m_mtow
    };
    v.is_finite().then_some(v)
}

fn cruise_speed_of(p: &Project) -> Option<f64> {
    let v = if p.drone_type == DroneType::Multirotor {
        p.mr_v_cruise
    } else {
        p.v_cr
    };
    (v.is_finite() && v > 0.0).then_some(v)
}

fn endurance_of(p: &Project, m: &Model) -> Option<f64> {
    if !m.inputs_ok {
        return None;
    }
    let v = if p.drone_type == DroneType::Multirotor {
        m.mr.cruise_endurance_min.max(m.mr.hover_endurance_min)
    } else {
        m.perf_end.endurance_min()
    };
    (v.is_finite() && v > 0.0).then_some(v)
}

fn range_of(p: &Project, m: &Model) -> Option<f64> {
    if !m.inputs_ok {
        return None;
    }
    let v = if p.drone_type == DroneType::Multirotor {
        m.mr.range_km.max(m.mr.range_best_km)
    } else {
        m.perf_range.range_km()
    };
    (v.is_finite() && v > 0.0).then_some(v)
}

fn battery_text(p: &Project, m: &Model) -> String {
    let s = match p.battery_source {
        crate::calc::custom_battery::BatterySourceKind::CustomPack => p.custom_pack.s_count.max(1),
        _ => p.n_series,
    };
    let par = match p.battery_source {
        crate::calc::custom_battery::BatterySourceKind::CustomPack => 1,
        _ => p.n_parallel,
    };
    format!(
        "{s}S{par}P · {:.1} V · {:.0} Wh",
        m.weight.pack_voltage, m.weight.pack_wh
    )
}

fn motor_prop_text(p: &Project, m: &Model, lang: Lang) -> String {
    if p.drone_type == DroneType::Multirotor {
        let inch = p.mr_d_prop / INCH;
        tf_lang(
            "competition.cmp.motor_prop_mr_fmt",
            lang,
            &[m.mr.n_motors.to_string(), format!("{inch:.1}")],
        )
    } else if p.drone_type == DroneType::VtolQuadplane {
        let inch_fw = p.d_prop / INCH;
        let inch_mr = p.mr_d_prop / INCH;
        tf_lang(
            "competition.cmp.motor_prop_vtol_fmt",
            lang,
            &[
                format!("{:.0}", p.p_max_elec),
                format!("{inch_fw:.1}"),
                m.mr.n_motors.to_string(),
                format!("{inch_mr:.1}"),
            ],
        )
    } else {
        let inch = p.d_prop / INCH;
        tf_lang(
            "competition.cmp.motor_prop_fw_fmt",
            lang,
            &[format!("{:.0}", p.p_max_elec), format!("{inch:.1}")],
        )
    }
}

fn estimated_cost_usd(p: &Project, m: &Model) -> Option<f64> {
    if !m.inputs_ok {
        return None;
    }
    let lines = bom::build_lines(p, m);
    if lines.is_empty() {
        return None;
    }
    let costed = bom::cost::cost(&lines, &HashMap::new());
    (costed.grand_total.is_finite() && costed.grand_total > 0.0).then_some(costed.grand_total)
}

pub fn compare_designs(
    a: (&Project, &Model),
    b: (&Project, &Model),
    template: &CompetitionTemplate,
    lang: Lang,
) -> DesignComparison {
    let (pa, ma) = a;
    let (pb, mb) = b;

    let opt_wing = |p: &Project, v: f64| {
        if p.drone_type.has_wing() && v.is_finite() && v > 0.0 {
            Some(v)
        } else {
            None
        }
    };

    let sm_a = if pa.drone_type.has_wing() && ma.inputs_ok && ma.stab.sm.is_finite() {
        Some(ma.stab.sm * 100.0)
    } else {
        None
    };
    let sm_b = if pb.drone_type.has_wing() && mb.inputs_ok && mb.stab.sm.is_finite() {
        Some(mb.stab.sm * 100.0)
    } else {
        None
    };
    let mut sm_row = compare_numeric(
        "competition.cmp.static_margin",
        "%",
        sm_a,
        sm_b,
        1,
        0.1,
        Dir::Neutral,
    );
    if pa.drone_type.has_wing() && pb.drone_type.has_wing() && ma.inputs_ok && mb.inputs_ok {
        if ma.stab.in_band && !mb.stab.in_band {
            sm_row.better = BetterSide::A;
        } else if !ma.stab.in_band && mb.stab.in_band {
            sm_row.better = BetterSide::B;
        } else if ma.stab.in_band && mb.stab.in_band {
            let da = (ma.stab.sm - pa.sm_target).abs();
            let db = (mb.stab.sm - pb.sm_target).abs();
            if (da - db).abs() < 0.002 {
                sm_row.better = BetterSide::Equal;
            } else if da < db {
                sm_row.better = BetterSide::A;
            } else {
                sm_row.better = BetterSide::B;
            }
        }
    }

    let wh_a = ma.weight.pack_wh.is_finite().then_some(ma.weight.pack_wh);
    let wh_b = mb.weight.pack_wh.is_finite().then_some(mb.weight.pack_wh);
    let batt_delta = match (wh_a, wh_b) {
        (Some(wa), Some(wb)) => format!("{:+.0} Wh", wb - wa),
        _ => "—".to_string(),
    };

    let rows = vec![
        compare_numeric(
            "competition.cmp.mtow",
            "kg",
            mtow_of(pa, ma),
            mtow_of(pb, mb),
            3,
            0.001,
            Dir::LowerBetter,
        ),
        compare_numeric(
            "competition.cmp.wingspan",
            "m",
            opt_wing(pa, pa.b),
            opt_wing(pb, pb.b),
            3,
            0.001,
            Dir::Neutral,
        ),
        compare_numeric(
            "competition.cmp.wing_area",
            "m²",
            opt_wing(pa, pa.s),
            opt_wing(pb, pb.s),
            3,
            0.001,
            Dir::Neutral,
        ),
        compare_numeric(
            "competition.cmp.aspect_ratio",
            "",
            if pa.drone_type.has_wing() && ma.inputs_ok {
                Some(ma.wing.ar)
            } else {
                None
            },
            if pb.drone_type.has_wing() && mb.inputs_ok {
                Some(mb.wing.ar)
            } else {
                None
            },
            2,
            0.01,
            Dir::Neutral,
        ),
        compare_numeric(
            "competition.cmp.stall_speed",
            "m/s",
            if pa.drone_type.has_wing() && ma.inputs_ok {
                Some(ma.aero.v_stall)
            } else {
                None
            },
            if pb.drone_type.has_wing() && mb.inputs_ok {
                Some(mb.aero.v_stall)
            } else {
                None
            },
            2,
            0.05,
            Dir::LowerBetter,
        ),
        compare_numeric(
            "competition.cmp.cruise_speed",
            "m/s",
            cruise_speed_of(pa),
            cruise_speed_of(pb),
            1,
            0.05,
            Dir::Neutral,
        ),
        compare_numeric(
            "competition.cmp.endurance",
            "min",
            endurance_of(pa, ma),
            endurance_of(pb, mb),
            1,
            0.1,
            Dir::HigherBetter,
        ),
        compare_numeric(
            "competition.cmp.range",
            "km",
            range_of(pa, ma),
            range_of(pb, mb),
            2,
            0.05,
            Dir::HigherBetter,
        ),
        ComparisonRow {
            label_key: "competition.cmp.battery",
            unit: "",
            val_a: battery_text(pa, ma),
            val_b: battery_text(pb, mb),
            delta: batt_delta,
            better: BetterSide::Neutral,
        },
        ComparisonRow {
            label_key: "competition.cmp.motor_prop",
            unit: "",
            val_a: motor_prop_text(pa, ma, lang),
            val_b: motor_prop_text(pb, mb, lang),
            delta: "—".to_string(),
            better: BetterSide::Neutral,
        },
        sm_row,
        compare_numeric(
            "competition.cmp.cost",
            bom::cost::CURRENCY,
            estimated_cost_usd(pa, ma),
            estimated_cost_usd(pb, mb),
            2,
            0.01,
            Dir::LowerBetter,
        ),
    ];

    let rules_a = check(pa, ma, template);
    let rules_b = check(pb, mb, template);
    let summary_a = CheckSummary::from_results(&rules_a);
    let summary_b = CheckSummary::from_results(&rules_b);

    DesignComparison {
        rows,
        rules_a,
        rules_b,
        summary_a,
        summary_b,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::competition::templates::default_template;

    #[test]
    fn compare_two_variants_computes_deltas_better_side_and_rule_checks() {
        let lib = Library::embedded();
        let pa = Project::default();
        let ma = evaluate(&pa, &lib);

        let mut pb = Project::default();
        pb.b = 1.9;
        pb.s = 0.36;
        pb.n_parallel = 3; // heavier MTOW, longer endurance & range
        let mb = evaluate(&pb, &lib);

        let cmp = compare_designs((&pa, &ma), (&pb, &mb), default_template(), Lang::En);
        assert_eq!(cmp.rows.len(), 12);

        let mtow_row = cmp
            .rows
            .iter()
            .find(|r| r.label_key == "competition.cmp.mtow")
            .unwrap();
        assert_eq!(mtow_row.better, BetterSide::A);

        let end_row = cmp
            .rows
            .iter()
            .find(|r| r.label_key == "competition.cmp.endurance")
            .unwrap();
        assert_eq!(end_row.better, BetterSide::B);

        let cost_row = cmp
            .rows
            .iter()
            .find(|r| r.label_key == "competition.cmp.cost")
            .unwrap();
        assert_eq!(cost_row.better, BetterSide::A);
        assert_eq!(cmp.rules_a.len(), cmp.rules_b.len());
    }
}
