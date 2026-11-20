// SPDX-License-Identifier: AGPL-3.0-or-later
//! Pure rule evaluator: `check(&Project, &Model, &CompetitionTemplate) -> Vec<RuleResult>`.

use super::{Comparison, CompetitionRule, CompetitionTemplate, RuleMetric, Severity};
use crate::calc::Model;
use crate::calc::custom_battery::BatterySourceKind;
use crate::project::{DroneType, Project};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RuleStatus {
    Pass,
    Fail,
    NotApplicable,
    Unknown,
}

impl RuleStatus {
    pub fn label_key(self) -> &'static str {
        match self {
            RuleStatus::Pass => "competition.status.pass",
            RuleStatus::Fail => "competition.status.fail",
            RuleStatus::NotApplicable => "competition.status.na",
            RuleStatus::Unknown => "competition.status.unknown",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RuleResult {
    pub rule: CompetitionRule,
    pub measured: Option<f64>,
    pub status: RuleStatus,
    /// Positive when passing, negative when failing (in the metric's base units).
    pub margin: Option<f64>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CheckSummary {
    pub total: usize,
    pub passed: usize,
    pub failed_must: usize,
    pub failed_should: usize,
    pub not_applicable: usize,
    pub unknown: usize,
}

impl CheckSummary {
    pub fn from_results(results: &[RuleResult]) -> Self {
        let mut s = Self {
            total: results.len(),
            ..Default::default()
        };
        for r in results {
            match r.status {
                RuleStatus::Pass => s.passed += 1,
                RuleStatus::Fail => match r.rule.severity {
                    Severity::Must => s.failed_must += 1,
                    Severity::Should => s.failed_should += 1,
                },
                RuleStatus::NotApplicable => s.not_applicable += 1,
                RuleStatus::Unknown => s.unknown += 1,
            }
        }
        s
    }

    pub fn must_ok(&self) -> bool {
        self.failed_must == 0
    }
}

enum MetricSample {
    Value(f64),
    NotApplicable,
    Unknown,
}

fn series_cells(p: &Project) -> u32 {
    match p.battery_source {
        BatterySourceKind::CustomPack => p.custom_pack.s_count.max(1),
        _ => p.n_series,
    }
}

fn mtow_kg(p: &Project, m: &Model) -> f64 {
    if p.drone_type == DroneType::Multirotor {
        m.mr.m_mtow
    } else {
        m.weight.m_mtow
    }
}

fn max_dimension_m(p: &Project) -> f64 {
    let mut dim = 0.0_f64;
    if p.drone_type.has_wing() {
        if p.b.is_finite() {
            dim = dim.max(p.b);
        }
        if p.l_fuse.is_finite() {
            dim = dim.max(p.l_fuse);
        }
    }
    if p.drone_type.is_multirotor() {
        let mr_span = p.mr_frame_size + p.mr_d_prop;
        if mr_span.is_finite() {
            dim = dim.max(mr_span);
        }
    }
    dim
}

fn sample_metric(p: &Project, m: &Model, metric: RuleMetric) -> MetricSample {
    let valid_pos = |x: f64| -> MetricSample {
        if x.is_finite() && x > 0.0 {
            MetricSample::Value(x)
        } else {
            MetricSample::Unknown
        }
    };
    let valid_finite = |x: f64| -> MetricSample {
        if x.is_finite() {
            MetricSample::Value(x)
        } else {
            MetricSample::Unknown
        }
    };

    match metric {
        RuleMetric::IsFixedWing => {
            MetricSample::Value(if p.drone_type.has_wing() { 1.0 } else { 0.0 })
        }
        RuleMetric::IsRotaryWing => MetricSample::Value(if p.drone_type == DroneType::Multirotor {
            1.0
        } else {
            0.0
        }),
        RuleMetric::MtowKg => {
            if !m.inputs_ok {
                MetricSample::Unknown
            } else {
                valid_pos(mtow_kg(p, m))
            }
        }
        RuleMetric::EmptyMassKg => {
            if !m.inputs_ok {
                MetricSample::Unknown
            } else {
                let mtow = mtow_kg(p, m);
                if mtow.is_finite() && p.m_payload.is_finite() {
                    MetricSample::Value((mtow - p.m_payload).max(0.0))
                } else {
                    MetricSample::Unknown
                }
            }
        }
        RuleMetric::PayloadKg => {
            if p.m_payload.is_finite() && p.m_payload >= 0.0 {
                MetricSample::Value(p.m_payload)
            } else {
                MetricSample::Unknown
            }
        }
        RuleMetric::PayloadFraction => {
            if !m.inputs_ok {
                MetricSample::Unknown
            } else {
                let mtow = mtow_kg(p, m);
                if mtow.is_finite() && mtow > 0.0 && p.m_payload.is_finite() && p.m_payload >= 0.0 {
                    MetricSample::Value(p.m_payload / mtow)
                } else {
                    MetricSample::Unknown
                }
            }
        }
        RuleMetric::WingspanM => {
            if !p.drone_type.has_wing() {
                MetricSample::NotApplicable
            } else {
                valid_pos(p.b)
            }
        }
        RuleMetric::WingAreaM2 => {
            if !p.drone_type.has_wing() {
                MetricSample::NotApplicable
            } else {
                valid_pos(p.s)
            }
        }
        RuleMetric::AspectRatio => {
            if !p.drone_type.has_wing() {
                MetricSample::NotApplicable
            } else if !m.inputs_ok {
                MetricSample::Unknown
            } else {
                valid_pos(m.wing.ar)
            }
        }
        RuleMetric::FuselageLengthM => {
            if !p.drone_type.has_wing() {
                MetricSample::NotApplicable
            } else {
                valid_pos(p.l_fuse)
            }
        }
        RuleMetric::MaxDimensionM => valid_pos(max_dimension_m(p)),
        RuleMetric::FrameSizeM => {
            if !p.drone_type.is_multirotor() {
                MetricSample::NotApplicable
            } else {
                valid_pos(p.mr_frame_size)
            }
        }
        RuleMetric::PropDiameterM => {
            if p.drone_type == DroneType::Multirotor {
                valid_pos(p.mr_d_prop)
            } else {
                valid_pos(p.d_prop)
            }
        }
        RuleMetric::MotorCount => {
            if p.drone_type == DroneType::Multirotor {
                if m.mr.n_motors > 0 {
                    MetricSample::Value(m.mr.n_motors as f64)
                } else {
                    MetricSample::Unknown
                }
            } else if p.drone_type == DroneType::VtolQuadplane {
                MetricSample::Value((m.mr.n_motors + 1) as f64)
            } else {
                MetricSample::Value(1.0)
            }
        }
        RuleMetric::BatteryCellsSeries => {
            let s = series_cells(p);
            if s > 0 {
                MetricSample::Value(s as f64)
            } else {
                MetricSample::Unknown
            }
        }
        RuleMetric::BatteryVoltageV => valid_pos(m.weight.pack_voltage),
        RuleMetric::BatteryEnergyWh => valid_pos(m.weight.pack_wh),
        RuleMetric::CruiseSpeedMs => {
            if p.drone_type == DroneType::Multirotor {
                valid_pos(p.mr_v_cruise)
            } else {
                valid_pos(p.v_cr)
            }
        }
        RuleMetric::StallSpeedMs => {
            if !p.drone_type.has_wing() {
                MetricSample::NotApplicable
            } else if !m.inputs_ok {
                MetricSample::Unknown
            } else {
                valid_pos(m.aero.v_stall)
            }
        }
        RuleMetric::EnduranceMin => {
            if !m.inputs_ok {
                MetricSample::Unknown
            } else if p.drone_type == DroneType::Multirotor {
                let end = m.mr.cruise_endurance_min.max(m.mr.hover_endurance_min);
                valid_pos(end)
            } else {
                valid_pos(m.perf_end.endurance_min())
            }
        }
        RuleMetric::RangeKm => {
            if !m.inputs_ok {
                MetricSample::Unknown
            } else if p.drone_type == DroneType::Multirotor {
                valid_pos(m.mr.range_km.max(m.mr.range_best_km))
            } else {
                valid_pos(m.perf_range.range_km())
            }
        }
        RuleMetric::StaticThrustToWeight => {
            if p.drone_type == DroneType::Multirotor {
                if !m.inputs_ok {
                    MetricSample::Unknown
                } else {
                    valid_pos(m.mr.tw_ratio)
                }
            } else {
                valid_pos(p.tw_static)
            }
        }
        RuleMetric::StaticMargin => {
            if !p.drone_type.has_wing() {
                MetricSample::NotApplicable
            } else if !m.inputs_ok {
                MetricSample::Unknown
            } else {
                valid_finite(m.stab.sm)
            }
        }
        RuleMetric::MaxElectricPowerW => {
            if p.drone_type == DroneType::Multirotor {
                if !m.inputs_ok {
                    MetricSample::Unknown
                } else {
                    valid_pos(m.mr.p_total_hover.max(m.mr.p_total_cruise))
                }
            } else {
                valid_pos(p.p_max_elec)
            }
        }
    }
}

fn evaluate_rule(rule: &CompetitionRule, p: &Project, m: &Model) -> RuleResult {
    if !rule.enabled {
        return RuleResult {
            rule: rule.clone(),
            measured: None,
            status: RuleStatus::NotApplicable,
            margin: None,
        };
    }

    let measured = match sample_metric(p, m, rule.metric) {
        MetricSample::Value(v) => v,
        MetricSample::NotApplicable => {
            return RuleResult {
                rule: rule.clone(),
                measured: None,
                status: RuleStatus::NotApplicable,
                margin: None,
            };
        }
        MetricSample::Unknown => {
            return RuleResult {
                rule: rule.clone(),
                measured: None,
                status: RuleStatus::Unknown,
                margin: None,
            };
        }
    };

    if !rule.limit.is_finite() {
        return RuleResult {
            rule: rule.clone(),
            measured: Some(measured),
            status: RuleStatus::Unknown,
            margin: None,
        };
    }

    let (pass, margin) = match rule.comparison {
        Comparison::Max => (measured <= rule.limit, Some(rule.limit - measured)),
        Comparison::Min => (measured >= rule.limit, Some(measured - rule.limit)),
        Comparison::Lt => (measured < rule.limit, Some(rule.limit - measured)),
        Comparison::Gt => (measured > rule.limit, Some(measured - rule.limit)),
        Comparison::Eq => {
            let diff = (measured - rule.limit).abs();
            (diff <= 1e-6, Some(-diff))
        }
        Comparison::Range => {
            let Some(hi) = rule.limit_max.filter(|x| x.is_finite()) else {
                return RuleResult {
                    rule: rule.clone(),
                    measured: Some(measured),
                    status: RuleStatus::Unknown,
                    margin: None,
                };
            };
            let lo = rule.limit.min(hi);
            let hi = rule.limit.max(hi);
            let m_lo = measured - lo;
            let m_hi = hi - measured;
            (measured >= lo && measured <= hi, Some(m_lo.min(m_hi)))
        }
    };

    RuleResult {
        rule: rule.clone(),
        measured: Some(measured),
        status: if pass {
            RuleStatus::Pass
        } else {
            RuleStatus::Fail
        },
        margin,
    }
}

pub fn check(p: &Project, m: &Model, template: &CompetitionTemplate) -> Vec<RuleResult> {
    template
        .rules
        .iter()
        .map(|r| evaluate_rule(r, p, m))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::competition::templates::find_template;

    #[test]
    fn default_fixed_wing_passes_teknofest_fw_example() {
        let p = Project::default(); // 2 kg, 1.6 m span, 0.35 kg payload
        let m = evaluate(&p, &Library::embedded());
        let tpl = find_template("teknofest_fixed_wing").unwrap();
        let results = check(&p, &m, tpl);
        assert_eq!(results.len(), tpl.rules.len());
        let sum = CheckSummary::from_results(&results);
        assert_eq!(
            sum.failed_must, 0,
            "default fixed wing should satisfy Must rules: {results:?}"
        );
        assert_eq!(sum.unknown, 0);
        assert_eq!(sum.not_applicable, 0);
    }

    #[test]
    fn overweight_design_fails_mtow_rule_with_negative_margin() {
        let mut p = Project::default();
        p.m_payload = 3.5; // pushes MTOW > 4.0 kg
        let m = evaluate(&p, &Library::embedded());
        let tpl = find_template("teknofest_fixed_wing").unwrap();
        let results = check(&p, &m, tpl);
        let mtow_res = results
            .iter()
            .find(|r| r.rule.id == "tf_fw_mtow")
            .expect("mtow rule");
        assert_eq!(mtow_res.status, RuleStatus::Fail);
        assert!(mtow_res.margin.unwrap() < 0.0);
    }

    #[test]
    fn multirotor_marks_wing_rules_not_applicable_and_passes_rw_template() {
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        p.n_series = 4;
        p.n_parallel = 2;
        let m = evaluate(&p, &Library::embedded());

        let fw_tpl = find_template("teknofest_fixed_wing").unwrap();
        let fw_res = check(&p, &m, fw_tpl);
        let span = fw_res
            .iter()
            .find(|r| r.rule.metric == RuleMetric::WingspanM)
            .unwrap();
        assert_eq!(span.status, RuleStatus::NotApplicable);
        let stall = fw_res
            .iter()
            .find(|r| r.rule.metric == RuleMetric::StallSpeedMs)
            .unwrap();
        assert_eq!(stall.status, RuleStatus::NotApplicable);
        let is_fw = fw_res
            .iter()
            .find(|r| r.rule.metric == RuleMetric::IsFixedWing)
            .unwrap();
        assert_eq!(is_fw.status, RuleStatus::Fail);

        let rw_tpl = find_template("teknofest_rotary_wing").unwrap();
        let rw_res = check(&p, &m, rw_tpl);
        let rw_sum = CheckSummary::from_results(&rw_res);
        assert_eq!(rw_sum.failed_must, 0);
    }

    #[test]
    fn invalid_inputs_yield_unknown_status_not_panic() {
        let mut p = Project::default();
        p.b = f64::NAN;
        p.s = 0.0;
        let m = evaluate(&p, &Library::embedded());
        assert!(!m.inputs_ok);
        let tpl = find_template("teknofest_fixed_wing").unwrap();
        let results = check(&p, &m, tpl);
        assert!(results.iter().any(|r| r.status == RuleStatus::Unknown));
    }

    #[test]
    fn range_comparison_and_disabled_rule_behave_correctly() {
        let p = Project::default();
        let m = evaluate(&p, &Library::embedded());
        let mut tpl = find_template("teknofest_fixed_wing").unwrap().clone();
        tpl.rules.push(CompetitionRule {
            id: "custom_span_band".into(),
            desc_tr: "Açıklık bandı".into(),
            desc_en: "Span band".into(),
            metric: RuleMetric::WingspanM,
            comparison: Comparison::Range,
            limit: 1.2,
            limit_max: Some(2.0),
            severity: Severity::Should,
            enabled: true,
        });
        tpl.rules[0].enabled = false;

        let res = check(&p, &m, &tpl);
        assert_eq!(res[0].status, RuleStatus::NotApplicable);
        let band = res
            .iter()
            .find(|r| r.rule.id == "custom_span_band")
            .unwrap();
        assert_eq!(band.status, RuleStatus::Pass);
        assert!((band.margin.unwrap() - 0.4).abs() < 1e-6);
    }
}
