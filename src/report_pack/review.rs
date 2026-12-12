// SPDX-License-Identifier: AGPL-3.0-or-later
//! One localized review for the live panel and every report format.
use super::{Section, Table};
use crate::calc::{Library, Model, Sev, custom_battery::BatterySourceKind, evaluate};
use crate::competition::{compare::compare_designs, templates};
use crate::i18n::{Lang, current_lang, t, with_lang};
use crate::project::{MAX_VARIANTS, Project};
use crate::ui::shell::scorecard;

fn tr(turkish: &'static str, english: &'static str) -> &'static str {
    match current_lang() {
        Lang::Tr => turkish,
        Lang::En => english,
    }
}

pub(crate) fn result_basis(m: &Model) -> &'static str {
    if m.inputs_ok {
        tr("Model tahmini", "Model estimate")
    } else {
        tr("Geçerlilik sınırı dışında", "Outside model limits")
    }
}

pub(crate) fn title() -> &'static str {
    tr("Tasarım incelemesi ve A/B", "Design review and A/B")
}

fn cell_source(p: &Project, m: &Model) -> (&'static str, String) {
    let c = &m.cell;
    match p.battery_source {
        BatterySourceKind::GenericTemplate => (
            tr("Temsilî", "Illustrative"),
            tr("Genel hücre şablonu", "Generic cell template").into(),
        ),
        BatterySourceKind::CustomCell | BatterySourceKind::CustomPack => (
            tr("Kullanıcı girdisi", "User input"),
            tr(
                "Bağımsız doğrulama kaydı yok",
                "No independent verification record",
            )
            .into(),
        ),
        BatterySourceKind::Library
            if c.name != p.cell_name && (c.id.is_empty() || c.id != p.cell_name) =>
        {
            (
                tr("Kayıt bulunamadı", "Entry missing"),
                format!("{} → {}", p.cell_name, c.name),
            )
        }
        BatterySourceKind::Library => {
            let parts = [
                c.source.as_str(),
                c.source_url.as_str(),
                c.source_date.as_str(),
            ];
            let label = if parts.iter().any(|s| s.trim().is_empty()) {
                tr("Kaynak eksik", "Incomplete source")
            } else {
                tr("Referans kayıtlı", "Reference on file")
            };
            let detail = std::iter::once(c.name.as_str())
                .chain(parts)
                .filter(|s| !s.trim().is_empty())
                .collect::<Vec<_>>()
                .join(" · ");
            (label, detail)
        }
    }
}

fn sources(p: &Project, m: &Model) -> Table {
    let (label, detail) = cell_source(p, m);
    let mut rows = vec![
        vec![
            tr("Hücre / paket", "Cell / pack").into(),
            label.into(),
            detail,
        ],
        vec![
            tr("Hesap sonuçları", "Calculated results").into(),
            result_basis(m).into(),
            if m.inputs_ok {
                tr(
                    "Ön tasarım varsayımları ve bilinen sınırlar · docs/accuracy.md",
                    "Preliminary design assumptions and known limits · docs/accuracy.md",
                )
            } else {
                tr("Geçersiz girdileri düzeltin", "Correct invalid inputs")
            }
            .into(),
        ],
    ];
    let cal = &p.calibration;
    if cal.is_active() {
        let sources = [
            (tr("Test standı", "Test stand"), &cal.thrust_stand_source),
            (tr("Uçuş kaydı", "Flight log"), &cal.flight_log_source),
        ];
        let mut recorded = false;
        for (name, source) in sources {
            if let Some(s) = source {
                recorded = true;
                // Never export a local directory path in a shared report.
                let file = s.file_name.rsplit(['/', '\\']).next().unwrap_or("").trim();
                let mode = if file.is_empty() || s.date_utc.trim().is_empty() {
                    tr("Kaynak eksik", "Incomplete source")
                } else {
                    tr("Ölçümle kalibrasyon", "Measurement calibration")
                };
                rows.push(vec![
                    name.into(),
                    mode.into(),
                    format!("{} {}", file, s.date_utc).trim().to_owned(),
                ]);
            }
        }
        if !recorded {
            rows.push(vec![
                tr("Kalibrasyon", "Calibration").into(),
                tr("Kaynak eksik", "Incomplete source").into(),
                tr(
                    "Etkin kalibrasyona bağlı kayıt yok",
                    "No record attached to active calibration",
                )
                .into(),
            ]);
        }
    }
    Table {
        title: tr("Kaynaklar ve varsayımlar", "Sources and assumptions").into(),
        header: vec![
            tr("Alan", "Area").into(),
            tr("Dayanak", "Basis").into(),
            tr("Ayrıntı", "Details").into(),
        ],
        rows,
    }
}

fn health(p: &Project, m: &Model) -> Table {
    Table {
        title: t("health.title").into(),
        header: vec![
            t("rp.col.quantity").into(),
            t("rp.col.value").into(),
            tr("Durum", "Status").into(),
            tr("Dayanak", "Basis").into(),
            tr("Açıklama", "Explanation").into(),
        ],
        rows: scorecard::rows(p, m)
            .into_iter()
            .map(|r| {
                let status = match r.status.label() {
                    "" => tr("Değerlendirilmedi", "Not assessed"),
                    label => label,
                };
                vec![
                    r.label.into(),
                    r.value,
                    status.into(),
                    result_basis(m).into(),
                    r.tip,
                ]
            })
            .collect(),
    }
}

fn diagnostics(m: &Model) -> Table {
    Table {
        title: tr("İncelenecek noktalar", "Items to review").into(),
        header: vec![
            tr("Alan", "Area").into(),
            tr("Durum", "Status").into(),
            tr("Açıklama", "Explanation").into(),
        ],
        rows: m
            .warnings
            .iter()
            .map(|w| {
                let level = match w.sev {
                    Sev::Err => t("ui.status.err"),
                    Sev::Warn => t("ui.status.warn"),
                    Sev::Info => t("ui.status.info"),
                };
                vec![w.area_name().into(), level.into(), w.text()]
            })
            .collect(),
    }
}

/// A is the open project. B is re-evaluated with exactly the same catalogue.
pub(crate) fn comparison(p: &Project, m: &Model, lib: &Library, idx: usize) -> Table {
    let mut table = Table {
        title: tr("A/B · Fark B − A", "A/B · Difference B − A").into(),
        header: vec![
            t("competition.col.metric").into(),
            tr("A · Açık proje", "A · Current project").into(),
            format!("B · {}", p.variants[idx].name),
            "B − A".into(),
        ],
        rows: vec![],
    };
    let invalid = |label: &str| vec![label.to_string(), "—".into(), "—".into(), "—".into()];
    let Ok(other) = p.variant_project(idx) else {
        table
            .rows
            .push(invalid(tr("Varyant okunamadı", "Unreadable variant")));
        return table;
    };
    let other_model = evaluate(&other, lib);
    if !m.inputs_ok || !other_model.inputs_ok {
        table
            .rows
            .push(invalid(tr("Geçersiz girdiler", "Invalid inputs")));
        return table;
    }
    let base = templates::find_template(&p.competition.selected_template_id)
        .unwrap_or_else(|| templates::default_template());
    let tpl = p.competition.effective_template(base);
    let comparison = compare_designs((p, m), (&other, &other_model), &tpl, current_lang());
    // The existing comparison's sample BOM prices do not include local overrides.
    table.rows = comparison
        .rows
        .into_iter()
        .filter(|r| r.label_key != "competition.cmp.cost")
        .map(|r| {
            let mut label = t(r.label_key).to_owned();
            if !r.unit.is_empty() {
                label.push_str(&format!(" [{}]", r.unit));
            }
            vec![label, r.val_a, r.val_b, r.delta]
        })
        .collect();
    table
}

pub(crate) fn overview(p: &Project, m: &Model) -> Section {
    let mut notes = Vec::new();
    if p.calibration.is_active() {
        notes.push(
            tr(
                "Kalibre edilen tahminler için ayrıca bağımsız doğrulama gerekir.",
                "Calibrated estimates still need independent validation.",
            )
            .into(),
        );
    }
    if scorecard::required_endurance(p).is_none() {
        notes.push(t("health.endurance_no_req").into());
    }
    if p.variants.is_empty() {
        notes.push(
            tr(
                "A/B karşılaştırması için bir varyant kaydedin.",
                "Save a variant to compare it with the current project.",
            )
            .into(),
        );
    } else {
        notes.push(tr("Kayıtlı varyantlar aynı katalogla yeniden hesaplanır. Fark B − A olarak gösterilir.",
                      "Saved variants are recalculated with the same catalogue. Differences are shown as B − A.").into());
    }
    let mut tables = vec![sources(p, m), health(p, m)];
    if !m.warnings.is_empty() {
        tables.push(diagnostics(m));
    }
    Section {
        heading: title().into(),
        guide: tr("Karne renkleri tasarım kontrollerini gösterir. Bir sonucun doğruluğu için ölçüm veya referans karşılaştırmasını ayrıca inceleyin.",
                  "Scorecard colours track design checks. Assess accuracy separately against measurements or references.").into(),
        notes, tables, charts: vec![],
    }
}

pub(super) fn section(p: &Project, m: &Model, lib: &Library, lang: Lang) -> Section {
    with_lang(lang, || {
        let mut section = overview(p, m);
        for idx in 0..p.variants.len().min(MAX_VARIANTS) {
            section.tables.push(comparison(p, m, lib, idx));
        }
        section
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::report_pack::{ReportTemplate, build_with_library, to_html, to_markdown};

    #[test]
    fn comparison_is_consistent_across_formats_and_does_not_mutate() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.save_variant("B | <sample>").unwrap();
        p.m_payload += 0.125;
        let before = p.fingerprint();
        let m = evaluate(&p, &lib);
        for lang in [Lang::Tr, Lang::En] {
            let r = build_with_library(
                &lib,
                &p,
                &m,
                lang,
                ReportTemplate::Teknofest,
                &Default::default(),
            );
            let expected = with_lang(lang, title);
            let section = r.sections.iter().find(|s| s.heading == expected).unwrap();
            let table = section.tables.last().unwrap();
            assert!(table.header[2].contains("B | <sample>"));
            assert!(table.rows[0][3].starts_with('-'), "{:?}", table.rows[0]);
            let delta = &table.rows[0][3];
            let html = to_html(&r, lang);
            let md = to_markdown(&r, lang);
            assert!(html.contains("&lt;sample&gt;") && md.contains("B \\| &lt;sample&gt;"));
            for output in [html, md, serde_json::to_string(&r).unwrap()] {
                assert!(output.contains(expected) && output.contains(delta));
            }
        }
        assert_eq!(before, p.fingerprint());
    }

    #[test]
    fn invalid_inputs_and_unreadable_variants_are_not_claimed_as_comparisons() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.save_variant("one").unwrap();
        let mut m = evaluate(&p, &lib);
        m.inputs_ok = false;
        with_lang(Lang::En, || {
            assert_eq!(result_basis(&m), "Outside model limits");
            assert_eq!(comparison(&p, &m, &lib, 0).rows[0][0], "Invalid inputs");
            p.variants[0].json = "{".into();
            assert_eq!(comparison(&p, &m, &lib, 0).rows[0][0], "Unreadable variant");
        });
    }

    #[test]
    fn sources_distinguish_missing_cells_and_calibration_from_validation() {
        let lib = Library::embedded();
        let mut p = Project::default();
        p.cell_name = "nonexistent".into();
        p.calibration.applied = true;
        p.calibration.flight_log_source = Some(crate::calibration::CalibrationSource {
            file_name: "internal/folder/example.csv".into(),
            date_utc: "2026-01-01".into(),
            ..Default::default()
        });
        let m = evaluate(&p, &lib);
        let s = section(&p, &m, &lib, Lang::En);
        let rows = &s.tables[0].rows;
        assert_eq!(rows[0][1], "Entry missing");
        assert_eq!(rows[2][1], "Measurement calibration");
        assert_eq!(rows[2][2], "example.csv 2026-01-01");
        assert!(s.notes.iter().any(|n| n.contains("independent validation")));
        assert_eq!(s.tables[1].rows.len(), 6);
    }
}
