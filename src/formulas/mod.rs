// SPDX-License-Identifier: AGPL-3.0-or-later
//! Central formula registry and detail-level definitions.

pub mod level;
pub mod markup;
pub mod registry;

pub use level::{DetailLevel, detail_level_from_settings};
pub use registry::{Formula, FormulaSection, SymbolDoc, all, by_section, get};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::i18n::{Lang, en_table, t_lang, tr_table};
    use crate::project::{DroneType, Project};
    use std::collections::HashSet;

    fn has_slash_between_letters(s: &str) -> bool {
        let chars: Vec<char> = s.chars().collect();
        chars
            .windows(3)
            .any(|w| w[0].is_alphabetic() && w[1] == '/' && w[2].is_alphabetic())
    }

    #[test]
    fn registry_ids_are_unique_and_non_empty() {
        let mut seen = HashSet::new();
        let entries = all();
        assert_eq!(entries.len(), 49);
        for f in entries {
            assert!(!f.id.is_empty());
            assert!(seen.insert(f.id), "duplicate formula id: {}", f.id);
        }
    }

    #[test]
    fn every_formula_has_non_empty_tr_and_en_texts() {
        let tr = tr_table();
        let en = en_table();
        for f in all() {
            let keys = [
                ("name", f.name_key),
                ("plain", f.plain_key),
                ("assumptions", f.assumptions_key),
                ("limits", f.limits_key),
                ("source", f.source_key),
            ];
            for (kind, key) in keys {
                let tr_val = tr
                    .get(key)
                    .unwrap_or_else(|| panic!("{}: missing TR key {key} ({kind})", f.id));
                let en_val = en
                    .get(key)
                    .unwrap_or_else(|| panic!("{}: missing EN key {key} ({kind})", f.id));
                assert!(!tr_val.trim().is_empty(), "{}: empty TR {key}", f.id);
                assert!(!en_val.trim().is_empty(), "{}: empty EN {key}", f.id);
                assert_ne!(t_lang(key, Lang::Tr), key, "{}: fallback TR {key}", f.id);
                assert_ne!(t_lang(key, Lang::En), key, "{}: fallback EN {key}", f.id);
            }
            assert!(!f.symbols.is_empty(), "{}: symbols cannot be empty", f.id);
            for sym in f.symbols {
                let tr_val = tr
                    .get(sym.meaning_key)
                    .unwrap_or_else(|| panic!("{}: missing TR sym key {}", f.id, sym.meaning_key));
                let en_val = en
                    .get(sym.meaning_key)
                    .unwrap_or_else(|| panic!("{}: missing EN sym key {}", f.id, sym.meaning_key));
                assert!(!tr_val.trim().is_empty(), "{}: empty TR sym", f.id);
                assert!(!en_val.trim().is_empty(), "{}: empty EN sym", f.id);
            }
        }
    }

    #[test]
    fn simple_plain_text_contains_no_formula_syntax() {
        let forbidden = ['=', '√', '^', '·'];
        for f in all() {
            for lang in [Lang::Tr, Lang::En] {
                let plain = t_lang(f.plain_key, lang);
                for ch in forbidden {
                    assert!(
                        !plain.contains(ch),
                        "{} ({lang:?}) plain text contains forbidden character '{ch}': {plain}",
                        f.id
                    );
                }
                assert!(
                    !has_slash_between_letters(plain),
                    "{} ({lang:?}) plain text contains '/' between letters: {plain}",
                    f.id
                );
            }
        }
    }

    #[test]
    fn substitutions_produce_finite_numbers_and_units() {
        let lib = Library::embedded();
        for dt in [DroneType::FixedWingConventional, DroneType::Multirotor] {
            let mut p = Project::default();
            p.set_drone_type(dt);
            let m = evaluate(&p, &lib);
            for f in all() {
                let out = f.substitute(&p, &m);
                assert!(!out.trim().is_empty(), "{} ({dt:?}) empty sub", f.id);
                assert!(
                    !out.contains("NaN") && !out.contains("inf") && !out.contains("Inf"),
                    "{} ({dt:?}) non-finite substitution: {out}",
                    f.id
                );
                assert!(
                    out.chars().any(|c| c.is_ascii_digit()),
                    "{} ({dt:?}) substitution lacks numbers: {out}",
                    f.id
                );
                if !f.result_unit.is_empty() {
                    let unit = match f.result_unit {
                        "h" => crate::i18n::t("ui.unit.h"),
                        "min" => crate::i18n::t("ui.unit.min"),
                        other => other,
                    };
                    assert!(
                        out.contains(unit),
                        "{} ({dt:?}) substitution missing unit '{}': {out}",
                        f.id,
                        unit
                    );
                }
            }
        }
    }

    #[test]
    fn every_formula_markup_and_substitution_markup_parses() {
        let lib = Library::embedded();
        for f in all() {
            let nodes = markup::parse(f.tex).unwrap_or_else(|e| panic!("{}: {e}", f.id));
            assert!(!nodes.is_empty(), "{}: empty markup", f.id);
            assert!(!markup::to_plain(&nodes).is_empty());
        }
        for dt in [DroneType::FixedWingConventional, DroneType::Multirotor] {
            let mut p = Project::default();
            p.set_drone_type(dt);
            let m = evaluate(&p, &lib);
            for lang in [Lang::Tr, Lang::En] {
                for f in all() {
                    let sub = crate::i18n::with_lang(lang, || (f.substitute_markup)(&p, &m));
                    markup::parse(&sub).unwrap_or_else(|e| panic!("{} ({dt:?}): {e}: {sub}", f.id));
                    markup::derivation(f.tex, &sub)
                        .unwrap_or_else(|e| panic!("{} ({dt:?}): {e}", f.id));
                }
            }
        }
    }

    fn tip(id: &str, lang: Lang) -> &'static str {
        t_lang(get(id).unwrap().tip_key.expect("tip"), lang)
    }

    fn deep(id: &str, lang: Lang) -> &'static str {
        t_lang(get(id).unwrap().deep_key.expect("deep"), lang)
    }

    #[test]
    fn restored_design_guidance_is_present_in_both_languages() {
        for lang in [Lang::Tr, Lang::En] {
            assert!(tip("f22", lang).contains("1.3"));
            assert!(deep("f22", lang).contains("dV_stall/dS"));
            let ld = t_lang("formula.f21.plain", lang);
            assert!(ld.contains("1400") || ld.contains("1,400"));
            assert!(deep("f21", lang).contains("C_L_range"));
            assert!(tip("f37", lang).contains("8") && tip("f37", lang).contains("12"));
            assert!(deep("f37", lang).contains("C_m_alpha") && deep("f37", lang).contains("V_H"));
            assert!(tip("f47", lang).contains("50-70") && tip("f47", lang).contains("2.0"));
            assert!(tip("f15", lang).contains("40") && tip("f15", lang).contains("80"));
            assert!(tip("f28", lang).contains("30") && tip("f28", lang).contains("45"));
            assert!(tip("f48", lang).contains("45"));
            assert!(deep("f28", lang).contains("Breguet"));
            assert!(tip("f41", lang).contains("1.5"));
            assert!(deep("f41", lang).contains("M_b") && deep("f41", lang).contains('Z'));
        }
    }

    #[test]
    fn substitutions_use_language_correct_units_and_percent() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.set_drone_type(DroneType::FixedWingConventional);
        let m = evaluate(&p, &lib);
        let f28 = get("f28").unwrap();
        let tr = crate::i18n::with_lang(Lang::Tr, || f28.substitute(&p, &m));
        let en = crate::i18n::with_lang(Lang::En, || f28.substitute(&p, &m));
        assert!(tr.contains(" sa ") && tr.contains(" dk)"), "{tr}");
        assert!(en.contains(" h ") && en.contains(" min)"), "{en}");
        let f37 = get("f37").unwrap();
        let tr = crate::i18n::with_lang(Lang::Tr, || f37.substitute(&p, &m));
        let en = crate::i18n::with_lang(Lang::En, || f37.substitute(&p, &m));
        assert!(tr.contains("= %") && !tr.contains("%)"), "{tr}");
        assert!(en.contains("%)") && !en.contains("= %"), "{en}");
    }

    #[test]
    fn get_and_by_section_work() {
        assert!(get("f01").is_some());
        assert!(get("f50").is_some());
        assert!(get("f42").is_none());
        assert_eq!(by_section(FormulaSection::Mission).count(), 6);
        assert_eq!(by_section(FormulaSection::Weight).count(), 5);
        assert_eq!(by_section(FormulaSection::Geometry).count(), 5);
        assert_eq!(by_section(FormulaSection::Aero).count(), 5);
        assert_eq!(by_section(FormulaSection::DesignPoint).count(), 5);
        assert_eq!(by_section(FormulaSection::Endurance).count(), 4);
        assert_eq!(by_section(FormulaSection::Propulsion).count(), 4);
        assert_eq!(by_section(FormulaSection::Stability).count(), 4);
        assert_eq!(by_section(FormulaSection::Structure).count(), 3);
        assert_eq!(by_section(FormulaSection::MrFrame).count(), 3);
        assert_eq!(by_section(FormulaSection::MrPropulsion).count(), 2);
        assert_eq!(by_section(FormulaSection::MrBattery).count(), 2);
        assert_eq!(by_section(FormulaSection::MrCg).count(), 1);
    }
}
