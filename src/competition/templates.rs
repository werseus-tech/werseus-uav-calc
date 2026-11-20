// SPDX-License-Identifier: AGPL-3.0-or-later
//! Embedded competition rule templates (example values; verify against the official rulebook).

use super::CompetitionTemplate;
use std::sync::OnceLock;

static TEMPLATES_JSON: &str = include_str!("templates.json");
static TEMPLATES: OnceLock<Vec<CompetitionTemplate>> = OnceLock::new();

pub fn all_templates() -> &'static [CompetitionTemplate] {
    TEMPLATES.get_or_init(|| {
        serde_json::from_str(TEMPLATES_JSON).expect("embedded competition templates JSON is valid")
    })
}

pub fn find_template(id: &str) -> Option<&'static CompetitionTemplate> {
    all_templates().iter().find(|t| t.id == id)
}

pub fn default_template() -> &'static CompetitionTemplate {
    &all_templates()[0]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_templates_load_and_have_season_and_rules() {
        let list = all_templates();
        assert_eq!(list.len(), 5);
        for tpl in list {
            assert!(!tpl.id.is_empty());
            assert!(!tpl.season.is_empty());
            assert!(!tpl.name_tr.is_empty());
            assert!(!tpl.name_en.is_empty());
            assert!(
                tpl.rules.len() >= 5,
                "template {} has too few rules",
                tpl.id
            );
            for r in &tpl.rules {
                assert!(!r.id.is_empty());
                assert!(!r.desc_tr.is_empty());
                assert!(!r.desc_en.is_empty());
                assert!(r.limit.is_finite());
            }
        }
    }

    #[test]
    fn rule_descriptions_do_not_hardcode_limits() {
        // Limits are user-editable and shown in their own column; numbers baked into the
        // description text would go stale after an edit and read as official values.
        for tpl in all_templates() {
            for r in &tpl.rules {
                for d in [&r.desc_tr, &r.desc_en] {
                    assert!(
                        !d.chars().any(|c| c.is_ascii_digit()),
                        "{}/{}: {d}",
                        tpl.id,
                        r.id
                    );
                }
            }
        }
    }
}
