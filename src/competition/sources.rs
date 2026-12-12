// SPDX-License-Identifier: AGPL-3.0-or-later
//! User-entered citations are local to a project, template and rule.
//! A complete reference does not certify compliance or verify a remote document.

use super::ProjectCompetitionConfig;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct RuleSource {
    pub year: String,
    pub edition: String,
    pub clause: String,
    pub url: String,
    pub checked_on: String,
}

impl RuleSource {
    pub fn is_complete(&self) -> bool {
        let year = self.year.trim();
        let url = self.url.trim();
        let site = url
            .strip_prefix("https://")
            .or_else(|| url.strip_prefix("http://"));
        year.len() == 4
            && year.as_bytes()[0] != b'0'
            && year.bytes().all(|b| b.is_ascii_digit())
            && !self.edition.trim().is_empty()
            && !self.clause.trim().is_empty()
            && site.is_some_and(|s| !s.split(['/', '?', '#']).next().unwrap_or("").is_empty())
            && !url.chars().any(char::is_whitespace)
            && valid_date(self.checked_on.trim())
    }
}

fn valid_date(date: &str) -> bool {
    if date.len() != 10
        || !date.bytes().enumerate().all(|(i, b)| {
            if i == 4 || i == 7 {
                b == b'-'
            } else {
                b.is_ascii_digit()
            }
        })
    {
        return false;
    }
    let y = date[..4].parse::<u32>().unwrap_or_default();
    let m = date[5..7].parse::<u32>().unwrap_or_default();
    let d = date[8..].parse::<u32>().unwrap_or_default();
    let last = match m {
        2 if y.is_multiple_of(400) || (y.is_multiple_of(4) && !y.is_multiple_of(100)) => 29,
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        1..=12 => 31,
        _ => return false,
    };
    y > 0 && (1..=last).contains(&d) && date <= crate::calibration::current_date_utc().as_str()
}

impl ProjectCompetitionConfig {
    pub fn rule_source(&self, template_id: &str, rule_id: &str) -> Option<&RuleSource> {
        self.customizations.get(template_id)?.sources.get(rule_id)
    }

    pub fn set_rule_source(&mut self, template_id: &str, rule_id: &str, source: RuleSource) {
        if source == RuleSource::default() {
            if let Some(c) = self.customizations.get_mut(template_id) {
                c.sources.remove(rule_id);
            }
        } else {
            self.customizations
                .entry(template_id.to_owned())
                .or_default()
                .sources
                .insert(rule_id.to_owned(), source);
        }
    }

    pub fn next_custom_id(&self, template_id: &str) -> String {
        let mut i = 1;
        if let Some(c) = self.customizations.get(template_id) {
            while c.custom_rules.iter().any(|r| r.id == format!("custom_{i}")) {
                i += 1;
            }
        }
        format!("custom_{i}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::competition::templates::default_template;

    fn citation() -> RuleSource {
        RuleSource {
            year: "2024".into(),
            edition: "test".into(),
            clause: "test".into(),
            url: "https://example.invalid/rules".into(),
            checked_on: "2024-02-29".into(),
        }
    }

    #[test]
    fn rejects_missing_or_implausible_reference_fields() {
        assert!(!RuleSource::default().is_complete());
        assert!(citation().is_complete());
        for date in [
            "2024-13-01",
            "2024-04-31",
            "2023-02-29",
            "9999-12-31",
            "abcd-01-02",
            "",
        ] {
            assert!(
                !RuleSource {
                    checked_on: date.into(),
                    ..citation()
                }
                .is_complete()
            );
        }
        for url in [
            "",
            "file:///example",
            "https://",
            "https:///path",
            "https://bad host",
        ] {
            assert!(
                !RuleSource {
                    url: url.into(),
                    ..citation()
                }
                .is_complete()
            );
        }
    }

    #[test]
    fn citations_survive_round_trip_and_limit_changes_require_a_new_check() {
        let tpl = default_template();
        let r = &tpl.rules[0];
        let mut config: ProjectCompetitionConfig =
            serde_json::from_str(r#"{"customizations":{"old":{"custom_rules":[]}}}"#).unwrap();
        assert_eq!(config.rule_source("old", &r.id), None);
        config.set_rule_source(&tpl.id, &r.id, citation());
        let mut loaded: ProjectCompetitionConfig =
            serde_json::from_str(&serde_json::to_string(&config).unwrap()).unwrap();
        assert_eq!(loaded, config);
        loaded.set_rule_override(&tpl.id, &r.id, r.limit, r.limit_max, false);
        assert!(loaded.rule_source(&tpl.id, &r.id).unwrap().is_complete());
        loaded.set_rule_override(&tpl.id, &r.id, r.limit + 1.0, r.limit_max, true);
        let source = loaded.rule_source(&tpl.id, &r.id).unwrap();
        assert_eq!(source.checked_on, "");
        assert_eq!(source.clause, "test");
        loaded.reset_template(&tpl.id);
        assert_eq!(loaded.rule_source(&tpl.id, &r.id), None);
    }

    #[test]
    fn removing_custom_rules_cannot_reassign_citations() {
        let tpl = default_template();
        let mut config = ProjectCompetitionConfig::default();
        for _ in 0..3 {
            let mut r = tpl.rules[0].clone();
            r.id = config.next_custom_id(&tpl.id);
            config.set_rule_source(&tpl.id, &r.id, citation());
            config.add_custom_rule(&tpl.id, r);
        }
        config.remove_custom_rule(&tpl.id, "custom_2");
        assert_eq!(config.next_custom_id(&tpl.id), "custom_2");
        assert_eq!(config.rule_source(&tpl.id, "custom_2"), None);
        assert!(config.rule_source(&tpl.id, "custom_3").is_some());
    }
}
