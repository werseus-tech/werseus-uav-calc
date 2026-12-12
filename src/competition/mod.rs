// SPDX-License-Identifier: AGPL-3.0-or-later
//! Competition rule templates, rule checking, design comparison, and CAD/aero interoperability
//! (Airfoil .dat Selig/Lednicer, XFLR5 plane XML, AVL geometry).

pub mod check;
pub mod compare;
pub mod interop;
mod sources;
pub mod templates;
pub use sources::RuleSource;

use crate::i18n::Lang;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Severity {
    #[default]
    Must,
    Should,
}

impl Severity {
    pub const ALL: [Severity; 2] = [Severity::Must, Severity::Should];

    pub fn label_key(self) -> &'static str {
        match self {
            Severity::Must => "competition.sev.must",
            Severity::Should => "competition.sev.should",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Comparison {
    /// Measured <= limit
    #[default]
    Max,
    /// Measured >= limit
    Min,
    /// Measured < limit
    Lt,
    /// Measured > limit
    Gt,
    /// Measured == limit (within 1e-6)
    Eq,
    /// limit <= Measured <= limit_max
    Range,
}

impl Comparison {
    pub const ALL: [Comparison; 6] = [
        Comparison::Max,
        Comparison::Min,
        Comparison::Lt,
        Comparison::Gt,
        Comparison::Eq,
        Comparison::Range,
    ];

    pub fn symbol(self) -> &'static str {
        match self {
            Comparison::Max => "≤",
            Comparison::Min => "≥",
            Comparison::Lt => "<",
            Comparison::Gt => ">",
            Comparison::Eq => "=",
            Comparison::Range => "∈",
        }
    }

    pub fn label_key(self) -> &'static str {
        match self {
            Comparison::Max => "competition.cmp.max",
            Comparison::Min => "competition.cmp.min",
            Comparison::Lt => "competition.cmp.lt",
            Comparison::Gt => "competition.cmp.gt",
            Comparison::Eq => "competition.cmp.eq",
            Comparison::Range => "competition.cmp.range",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum RuleMetric {
    #[default]
    MtowKg,
    EmptyMassKg,
    PayloadKg,
    PayloadFraction,
    WingspanM,
    WingAreaM2,
    AspectRatio,
    FuselageLengthM,
    MaxDimensionM,
    FrameSizeM,
    PropDiameterM,
    MotorCount,
    BatteryCellsSeries,
    BatteryVoltageV,
    BatteryEnergyWh,
    CruiseSpeedMs,
    StallSpeedMs,
    EnduranceMin,
    RangeKm,
    StaticThrustToWeight,
    StaticMargin,
    MaxElectricPowerW,
    IsFixedWing,
    IsRotaryWing,
}

impl RuleMetric {
    pub const ALL: [RuleMetric; 24] = [
        RuleMetric::MtowKg,
        RuleMetric::EmptyMassKg,
        RuleMetric::PayloadKg,
        RuleMetric::PayloadFraction,
        RuleMetric::WingspanM,
        RuleMetric::WingAreaM2,
        RuleMetric::AspectRatio,
        RuleMetric::FuselageLengthM,
        RuleMetric::MaxDimensionM,
        RuleMetric::FrameSizeM,
        RuleMetric::PropDiameterM,
        RuleMetric::MotorCount,
        RuleMetric::BatteryCellsSeries,
        RuleMetric::BatteryVoltageV,
        RuleMetric::BatteryEnergyWh,
        RuleMetric::CruiseSpeedMs,
        RuleMetric::StallSpeedMs,
        RuleMetric::EnduranceMin,
        RuleMetric::RangeKm,
        RuleMetric::StaticThrustToWeight,
        RuleMetric::StaticMargin,
        RuleMetric::MaxElectricPowerW,
        RuleMetric::IsFixedWing,
        RuleMetric::IsRotaryWing,
    ];

    pub fn label_key(self) -> &'static str {
        match self {
            RuleMetric::MtowKg => "competition.metric.mtow",
            RuleMetric::EmptyMassKg => "competition.metric.empty_mass",
            RuleMetric::PayloadKg => "competition.metric.payload",
            RuleMetric::PayloadFraction => "competition.metric.payload_frac",
            RuleMetric::WingspanM => "competition.metric.wingspan",
            RuleMetric::WingAreaM2 => "competition.metric.wing_area",
            RuleMetric::AspectRatio => "competition.metric.aspect_ratio",
            RuleMetric::FuselageLengthM => "competition.metric.fuse_length",
            RuleMetric::MaxDimensionM => "competition.metric.max_dim",
            RuleMetric::FrameSizeM => "competition.metric.frame_size",
            RuleMetric::PropDiameterM => "competition.metric.prop_diam",
            RuleMetric::MotorCount => "competition.metric.motor_count",
            RuleMetric::BatteryCellsSeries => "competition.metric.batt_cells",
            RuleMetric::BatteryVoltageV => "competition.metric.batt_voltage",
            RuleMetric::BatteryEnergyWh => "competition.metric.batt_energy",
            RuleMetric::CruiseSpeedMs => "competition.metric.cruise_speed",
            RuleMetric::StallSpeedMs => "competition.metric.stall_speed",
            RuleMetric::EnduranceMin => "competition.metric.endurance",
            RuleMetric::RangeKm => "competition.metric.range",
            RuleMetric::StaticThrustToWeight => "competition.metric.tw_static",
            RuleMetric::StaticMargin => "competition.metric.static_margin",
            RuleMetric::MaxElectricPowerW => "competition.metric.max_power",
            RuleMetric::IsFixedWing => "competition.metric.is_fixed_wing",
            RuleMetric::IsRotaryWing => "competition.metric.is_rotary_wing",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            RuleMetric::MtowKg | RuleMetric::EmptyMassKg | RuleMetric::PayloadKg => "kg",
            RuleMetric::PayloadFraction | RuleMetric::StaticMargin => "%",
            RuleMetric::WingspanM
            | RuleMetric::FuselageLengthM
            | RuleMetric::MaxDimensionM
            | RuleMetric::FrameSizeM
            | RuleMetric::PropDiameterM => "m",
            RuleMetric::WingAreaM2 => "m²",
            RuleMetric::AspectRatio | RuleMetric::MotorCount | RuleMetric::StaticThrustToWeight => {
                ""
            }
            RuleMetric::BatteryCellsSeries => "S",
            RuleMetric::BatteryVoltageV => "V",
            RuleMetric::BatteryEnergyWh => "Wh",
            RuleMetric::CruiseSpeedMs | RuleMetric::StallSpeedMs => "m/s",
            RuleMetric::EnduranceMin => "min",
            RuleMetric::RangeKm => "km",
            RuleMetric::MaxElectricPowerW => "W",
            RuleMetric::IsFixedWing | RuleMetric::IsRotaryWing => "",
        }
    }

    pub fn format_value(self, v: f64) -> String {
        match self {
            RuleMetric::PayloadFraction | RuleMetric::StaticMargin => {
                format!("{:.1}%", v * 100.0)
            }
            RuleMetric::MotorCount | RuleMetric::BatteryCellsSeries => format!("{v:.0}"),
            RuleMetric::IsFixedWing | RuleMetric::IsRotaryWing => {
                if (v - 1.0).abs() < 1e-6 {
                    "1".to_string()
                } else {
                    "0".to_string()
                }
            }
            RuleMetric::BatteryEnergyWh | RuleMetric::MaxElectricPowerW => format!("{v:.0}"),
            RuleMetric::WingAreaM2 | RuleMetric::PropDiameterM => format!("{v:.3}"),
            _ => format!("{v:.2}"),
        }
    }
}

fn default_true() -> bool {
    true
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CompetitionRule {
    pub id: String,
    pub desc_tr: String,
    pub desc_en: String,
    pub metric: RuleMetric,
    pub comparison: Comparison,
    pub limit: f64,
    #[serde(default)]
    pub limit_max: Option<f64>,
    #[serde(default)]
    pub severity: Severity,
    #[serde(default = "default_true")]
    pub enabled: bool,
}

impl CompetitionRule {
    pub fn description(&self, lang: Lang) -> &str {
        match lang {
            Lang::Tr => {
                if self.desc_tr.trim().is_empty() {
                    &self.desc_en
                } else {
                    &self.desc_tr
                }
            }
            Lang::En => {
                if self.desc_en.trim().is_empty() {
                    &self.desc_tr
                } else {
                    &self.desc_en
                }
            }
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CompetitionTemplate {
    pub id: String,
    pub name_tr: String,
    pub name_en: String,
    pub season: String,
    pub category_tr: String,
    pub category_en: String,
    pub rules: Vec<CompetitionRule>,
}

impl CompetitionTemplate {
    pub fn name(&self, lang: Lang) -> &str {
        match lang {
            Lang::Tr => &self.name_tr,
            Lang::En => &self.name_en,
        }
    }

    pub fn category(&self, lang: Lang) -> &str {
        match lang {
            Lang::Tr => &self.category_tr,
            Lang::En => &self.category_en,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RuleOverride {
    pub limit: f64,
    #[serde(default)]
    pub limit_max: Option<f64>,
    #[serde(default = "default_true")]
    pub enabled: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TemplateCustomization {
    pub limit_overrides: HashMap<String, RuleOverride>,
    pub custom_rules: Vec<CompetitionRule>,
    #[serde(skip_serializing_if = "HashMap::is_empty")]
    pub sources: HashMap<String, RuleSource>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ProjectCompetitionConfig {
    pub selected_template_id: String,
    pub customizations: HashMap<String, TemplateCustomization>,
}

impl Default for ProjectCompetitionConfig {
    fn default() -> Self {
        Self {
            selected_template_id: "teknofest_fixed_wing".to_string(),
            customizations: HashMap::new(),
        }
    }
}

impl ProjectCompetitionConfig {
    pub fn effective_template(&self, base: &CompetitionTemplate) -> CompetitionTemplate {
        let mut out = base.clone();
        if let Some(cust) = self.customizations.get(&base.id) {
            for r in &mut out.rules {
                if let Some(ov) = cust.limit_overrides.get(&r.id) {
                    r.limit = ov.limit;
                    r.limit_max = ov.limit_max;
                    r.enabled = ov.enabled;
                }
            }
            for cr in &cust.custom_rules {
                out.rules.push(cr.clone());
            }
        }
        out
    }

    pub fn set_rule_override(
        &mut self,
        template_id: &str,
        rule_id: &str,
        limit: f64,
        limit_max: Option<f64>,
        enabled: bool,
    ) {
        let cust = self
            .customizations
            .entry(template_id.to_string())
            .or_default();
        // A changed threshold must be checked again against the cited edition.
        if let Some(source) = cust.sources.get_mut(rule_id) {
            let previous = cust
                .custom_rules
                .iter()
                .find(|r| r.id == rule_id)
                .map(|r| (r.limit, r.limit_max))
                .or_else(|| {
                    cust.limit_overrides
                        .get(rule_id)
                        .map(|r| (r.limit, r.limit_max))
                })
                .or_else(|| {
                    templates::find_template(template_id)?
                        .rules
                        .iter()
                        .find(|r| r.id == rule_id)
                        .map(|r| (r.limit, r.limit_max))
                });
            if previous != Some((limit, limit_max)) {
                source.checked_on.clear();
            }
        }
        if let Some(cr) = cust.custom_rules.iter_mut().find(|r| r.id == rule_id) {
            cr.limit = limit;
            cr.limit_max = limit_max;
            cr.enabled = enabled;
        } else {
            cust.limit_overrides.insert(
                rule_id.to_string(),
                RuleOverride {
                    limit,
                    limit_max,
                    enabled,
                },
            );
        }
    }

    pub fn add_custom_rule(&mut self, template_id: &str, rule: CompetitionRule) {
        let cust = self
            .customizations
            .entry(template_id.to_string())
            .or_default();
        cust.custom_rules.push(rule);
    }

    pub fn remove_custom_rule(&mut self, template_id: &str, rule_id: &str) {
        if let Some(cust) = self.customizations.get_mut(template_id) {
            cust.custom_rules.retain(|r| r.id != rule_id);
            cust.sources.remove(rule_id);
        }
    }

    pub fn reset_template(&mut self, template_id: &str) {
        self.customizations.remove(template_id);
    }
}
