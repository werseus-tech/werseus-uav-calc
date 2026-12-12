// SPDX-License-Identifier: AGPL-3.0-or-later
//! Competition rules check, limit editing, design comparison, and aero/CAD interoperability UI.

use super::components::{self, Status, section_header};
use super::theme::{self, space};
use super::widgets::section;
use crate::calc::{Library, Model};
use crate::competition::check::{CheckSummary, RuleResult, RuleStatus, check};
use crate::competition::compare::{BetterSide, DesignSnapshot, compare_designs};
use crate::competition::interop::{
    AirfoilDatFormat, export_airfoil_dat, export_avl, export_xflr5_plane_xml,
    import_xflr5_plane_xml, parse_airfoil_dat,
};
use crate::competition::templates::{all_templates, default_template, find_template};
use crate::competition::{Comparison, CompetitionRule, CompetitionTemplate, RuleMetric, Severity};
use crate::i18n::{Lang, current_lang, t, tf};
use crate::project::Project;
use egui::{Color32, RichText, Ui};

pub struct CompetitionUiState {
    pub compare_b: Option<DesignSnapshot>,
    source_editor: Option<(String, String)>,
    pub new_rule_desc: String,
    pub new_rule_metric: RuleMetric,
    pub new_rule_cmp: Comparison,
    pub new_rule_limit: f64,
    pub new_rule_limit_max: f64,
    pub new_rule_severity: Severity,
    pub airfoil_fmt: AirfoilDatFormat,
    pub status: Option<(bool, String)>,
}

impl Default for CompetitionUiState {
    fn default() -> Self {
        Self {
            compare_b: None,
            source_editor: None,
            new_rule_desc: String::new(),
            new_rule_metric: RuleMetric::MtowKg,
            new_rule_cmp: Comparison::Max,
            new_rule_limit: 4.0,
            new_rule_limit_max: 6.0,
            new_rule_severity: Severity::Should,
            airfoil_fmt: AirfoilDatFormat::Selig,
            status: None,
        }
    }
}

fn status_color(ui: &Ui, status: RuleStatus) -> Color32 {
    let tk = theme::tokens(ui);
    match status {
        RuleStatus::Pass => tk.success,
        RuleStatus::Fail => tk.danger,
        RuleStatus::NotApplicable => tk.text_weak,
        RuleStatus::Unknown => tk.warning,
    }
}

fn format_measured(r: &RuleResult) -> String {
    match r.measured {
        Some(v) => {
            let unit = r.rule.metric.unit();
            let val = r.rule.metric.format_value(v);
            if unit.is_empty() || val.ends_with('%') {
                val
            } else {
                format!("{val} {unit}")
            }
        }
        None => "—".to_string(),
    }
}

fn format_margin(r: &RuleResult) -> String {
    match r.margin {
        Some(mg) if mg.is_finite() => {
            let unit = r.rule.metric.unit();
            if matches!(
                r.rule.metric,
                RuleMetric::PayloadFraction | RuleMetric::StaticMargin
            ) {
                format!("{:+.1}%", mg * 100.0)
            } else if matches!(
                r.rule.metric,
                RuleMetric::IsFixedWing | RuleMetric::IsRotaryWing
            ) {
                "—".to_string()
            } else if unit.is_empty() {
                format!("{mg:+.2}")
            } else {
                format!("{mg:+.2} {unit}")
            }
        }
        _ => "—".to_string(),
    }
}

pub fn show(ui: &mut Ui, p: &mut Project, m: &Model, lib: &Library, st: &mut CompetitionUiState) {
    let lang = current_lang();
    let tk = theme::tokens(ui);

    section_header(ui, t("competition.tab"));
    components::banner(ui, Status::Warn, t("competition.disclaimer"));
    ui.add_space(space::XS);

    let templates = all_templates();
    let base_tpl =
        find_template(&p.competition.selected_template_id).unwrap_or_else(default_template);
    if p.competition.selected_template_id != base_tpl.id {
        p.competition.selected_template_id = base_tpl.id.clone();
    }

    // Template picker + season badge + reset overrides
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(t("competition.template_label")).strong());
        egui::ComboBox::from_id_salt("comp_template_picker")
            .selected_text(base_tpl.name(lang))
            .width(ui.available_width().clamp(160.0, 340.0))
            .show_ui(ui, |ui| {
                for tpl in templates {
                    let selected = tpl.id == base_tpl.id;
                    if ui.selectable_label(selected, tpl.name(lang)).clicked() {
                        p.competition.selected_template_id = tpl.id.clone();
                    }
                }
            });
        ui.label(
            RichText::new(tf("competition.season_fmt", &[base_tpl.season.as_str()]))
                .color(tk.text_weak),
        );
        let has_custom = p.competition.customizations.contains_key(&base_tpl.id);
        if has_custom && ui.button(t("competition.btn_reset_template")).clicked() {
            p.competition.reset_template(&base_tpl.id);
        }
    });

    let effective_tpl = p.competition.effective_template(base_tpl);
    let results = check(p, m, &effective_tpl);
    let summary = CheckSummary::from_results(&results);

    ui.add_space(space::S);
    summary_bar(ui, &summary);
    ui.add_space(space::S);

    // Rules table with pass/fail colors & inline editable limits
    section(ui, t("competition.rules_heading"));
    rules_table(ui, p, &effective_tpl, &results, lang, st);
    if let Some((template_id, rule_id)) = &st.source_editor {
        if template_id == &effective_tpl.id
            && let Some(rule) = effective_tpl.rules.iter().find(|r| &r.id == rule_id)
        {
            if source_editor(ui, p, template_id, rule, lang) {
                st.source_editor = None;
            }
        } else {
            st.source_editor = None;
        }
    }

    ui.add_space(space::S);
    add_custom_rule_section(ui, p, &effective_tpl.id, st);

    ui.add_space(space::M);
    ui.separator();
    compare_section(ui, p, m, lib, &effective_tpl, st, lang);

    ui.add_space(space::M);
    ui.separator();
    section(ui, t("competition.interop_heading"));
    interop_controls(ui, p, m, &mut st.airfoil_fmt, &mut st.status);

    if let Some((ok, ref msg)) = st.status {
        ui.add_space(space::XS);
        let col = if ok { tk.success } else { tk.danger };
        ui.colored_label(col, msg);
    }
    ui.add_space(space::M);
}

fn summary_bar(ui: &mut Ui, s: &CheckSummary) {
    let tk = theme::tokens(ui);
    ui.horizontal_wrapped(|ui| {
        let overall = if s.failed_must > 0 {
            (t("competition.summary.fail_must"), tk.danger)
        } else if s.failed_should > 0 {
            (t("competition.summary.warn_should"), tk.warning)
        } else if s.unknown > 0 {
            (t("competition.summary.unknown"), tk.warning)
        } else {
            (t("competition.summary.all_ok"), tk.success)
        };
        ui.label(RichText::new(overall.0).color(overall.1).strong());
        ui.separator();
        ui.label(
            RichText::new(tf(
                "competition.summary.counts_fmt",
                &[
                    s.passed.to_string(),
                    s.failed_must.to_string(),
                    s.failed_should.to_string(),
                    s.not_applicable.to_string(),
                    s.unknown.to_string(),
                ],
            ))
            .color(tk.text_weak),
        );
    });
}

fn rules_table(
    ui: &mut Ui,
    p: &mut Project,
    tpl: &CompetitionTemplate,
    results: &[RuleResult],
    lang: Lang,
    st: &mut CompetitionUiState,
) {
    let tk = theme::tokens(ui);
    let custom_ids: Vec<String> = p
        .competition
        .customizations
        .get(&tpl.id)
        .map(|c| c.custom_rules.iter().map(|r| r.id.clone()).collect())
        .unwrap_or_default();

    egui::ScrollArea::horizontal()
        .id_salt("comp_rules_scroll")
        .show(ui, |ui| {
            ui.set_min_width(690.0);
            egui::Grid::new("comp_rules_grid")
                .striped(true)
                .num_columns(7)
                .max_col_width(220.0)
                .spacing([space::M, space::XS])
                .show(ui, |ui| {
                    for hdr in [
                        t("competition.col.enabled"),
                        t("competition.col.status"),
                        t("competition.col.severity"),
                        t("competition.col.rule"),
                        t("competition.col.measured"),
                        t("competition.col.limit"),
                        t("competition.col.margin"),
                    ] {
                        ui.add(egui::Label::new(RichText::new(hdr).strong()).extend());
                    }
                    ui.end_row();

                    for res in results {
                        let mut enabled = res.rule.enabled;
                        if ui.checkbox(&mut enabled, "").changed() {
                            p.competition.set_rule_override(
                                &tpl.id,
                                &res.rule.id,
                                res.rule.limit,
                                res.rule.limit_max,
                                enabled,
                            );
                        }

                        let col = status_color(ui, res.status);
                        ui.label(RichText::new(t(res.status.label_key())).color(col).strong());

                        let sev_col = match res.rule.severity {
                            Severity::Must => tk.accent,
                            Severity::Should => tk.text_weak,
                        };
                        ui.label(RichText::new(t(res.rule.severity.label_key())).color(sev_col));

                        ui.vertical(|ui| {
                            ui.set_width(185.0);
                            ui.label(res.rule.description(lang));
                            let source = p.competition.rule_source(&tpl.id, &res.rule.id);
                            let status = match source {
                                Some(s) if s.is_complete() => t("competition.ref.user"),
                                Some(_) => t("competition.ref.incomplete"),
                                None if custom_ids.contains(&res.rule.id) => {
                                    t("competition.ref.unknown")
                                }
                                None => t("competition.ref.example"),
                            };
                            if ui
                                .small_button(status)
                                .on_hover_text(t("competition.ref.title"))
                                .clicked()
                            {
                                st.source_editor = Some((tpl.id.clone(), res.rule.id.clone()));
                                ui.ctx().data_mut(|d| {
                                    d.insert_temp(egui::Id::unique("scroll_to_rule_source"), true)
                                });
                            }
                        });
                        ui.label(format_measured(res));

                        // Editable limit cell
                        ui.horizontal(|ui| {
                            ui.label(res.rule.comparison.symbol());
                            let is_pct = matches!(
                                res.rule.metric,
                                RuleMetric::PayloadFraction | RuleMetric::StaticMargin
                            );
                            let scale = if is_pct { 100.0 } else { 1.0 };
                            let suffix = if is_pct {
                                " %".to_string()
                            } else if res.rule.metric.unit().is_empty() {
                                String::new()
                            } else {
                                format!(" {}", res.rule.metric.unit())
                            };
                            let mut val = res.rule.limit * scale;
                            let step = if is_pct { 0.5 } else { 0.1 };
                            let decimals = if matches!(
                                res.rule.metric,
                                RuleMetric::MotorCount
                                    | RuleMetric::BatteryCellsSeries
                                    | RuleMetric::IsFixedWing
                                    | RuleMetric::IsRotaryWing
                                    | RuleMetric::BatteryEnergyWh
                                    | RuleMetric::MaxElectricPowerW
                            ) {
                                0
                            } else {
                                2
                            };
                            let mut limit_changed = ui
                                .add(
                                    egui::DragValue::new(&mut val)
                                        .speed(step)
                                        .fixed_decimals(decimals)
                                        .suffix(suffix.clone()),
                                )
                                .changed();
                            let mut lim_max = res.rule.limit_max;
                            if res.rule.comparison == Comparison::Range {
                                let mut vmax = lim_max.unwrap_or(res.rule.limit) * scale;
                                ui.label("..");
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut vmax)
                                            .speed(step)
                                            .fixed_decimals(decimals)
                                            .suffix(suffix),
                                    )
                                    .changed()
                                {
                                    lim_max = Some(vmax / scale);
                                    limit_changed = true;
                                }
                            }
                            if limit_changed {
                                p.competition.set_rule_override(
                                    &tpl.id,
                                    &res.rule.id,
                                    val / scale,
                                    lim_max,
                                    enabled,
                                );
                            }
                            if custom_ids.contains(&res.rule.id)
                                && ui
                                    .small_button("×")
                                    .on_hover_text(t("competition.btn_delete_rule"))
                                    .clicked()
                            {
                                p.competition.remove_custom_rule(&tpl.id, &res.rule.id);
                            }
                        });

                        ui.label(RichText::new(format_margin(res)).color(col));
                        ui.end_row();
                    }
                });
        });
}

fn source_editor(
    ui: &mut Ui,
    p: &mut Project,
    template: &str,
    rule: &CompetitionRule,
    lang: Lang,
) -> bool {
    let mut source = p
        .competition
        .rule_source(template, &rule.id)
        .cloned()
        .unwrap_or_default();
    let before = source.clone();
    if ui
        .ctx()
        .data_mut(|d| d.remove_temp::<bool>(egui::Id::unique("scroll_to_rule_source")))
        .is_some()
    {
        ui.scroll_to_cursor(Some(egui::Align::Min));
    }
    let mut close = false;
    ui.push_id(("rule_source", template, &rule.id), |ui| {
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            ui.strong(t("competition.ref.title"));
            ui.monospace(&rule.id);
            if ui.small_button(t("competition.ref.close")).clicked() {
                close = true;
            }
        });
        ui.label(rule.description(lang));
        ui.label(RichText::new(t("competition.ref.note")).small());
        egui::Grid::new("source_fields")
            .num_columns(2)
            .show(ui, |ui| {
                for (name, value, hint) in [
                    (t("competition.ref.year"), &mut source.year, "YYYY"),
                    (t("competition.ref.edition"), &mut source.edition, ""),
                    (t("competition.ref.clause"), &mut source.clause, "§"),
                    (t("competition.ref.url"), &mut source.url, "https://"),
                    (
                        t("competition.ref.checked"),
                        &mut source.checked_on,
                        "YYYY-MM-DD",
                    ),
                ] {
                    ui.label(name);
                    ui.add(
                        egui::TextEdit::singleline(value)
                            .hint_text(hint)
                            .desired_width(200.0),
                    );
                    ui.end_row();
                }
            });
        if before.year != source.year
            || before.edition != source.edition
            || before.clause != source.clause
            || before.url != source.url
        {
            source.checked_on.clear();
        }
        if !source.is_complete() {
            ui.colored_label(theme::tokens(ui).warning, t("competition.ref.help"));
        }
        if ui.small_button(t("competition.ref.remove")).clicked() {
            source = Default::default();
        }
    });
    if source != before {
        p.competition.set_rule_source(template, &rule.id, source);
    }
    close
}

fn add_custom_rule_section(
    ui: &mut Ui,
    p: &mut Project,
    template_id: &str,
    st: &mut CompetitionUiState,
) {
    egui::CollapsingHeader::new(RichText::new(t("competition.add_rule_heading")).strong())
        .id_salt("comp_add_rule_hdr")
        .default_open(false)
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(t("competition.new_rule.desc"));
                ui.add(
                    egui::TextEdit::singleline(&mut st.new_rule_desc)
                        .desired_width(ui.available_width().clamp(120.0, 220.0))
                        .hint_text(t("competition.new_rule.desc_hint")),
                );
                ui.label(t("competition.new_rule.metric"));
                egui::ComboBox::from_id_salt("comp_new_metric")
                    .selected_text(t(st.new_rule_metric.label_key()))
                    .show_ui(ui, |ui| {
                        for m in RuleMetric::ALL {
                            ui.selectable_value(&mut st.new_rule_metric, m, t(m.label_key()));
                        }
                    });
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(t("competition.new_rule.cmp"));
                egui::ComboBox::from_id_salt("comp_new_cmp")
                    .selected_text(t(st.new_rule_cmp.label_key()))
                    .show_ui(ui, |ui| {
                        for c in Comparison::ALL {
                            ui.selectable_value(&mut st.new_rule_cmp, c, t(c.label_key()));
                        }
                    });
                ui.label(t("competition.new_rule.limit"));
                ui.add(egui::DragValue::new(&mut st.new_rule_limit).speed(0.1));
                if st.new_rule_cmp == Comparison::Range {
                    ui.label("..");
                    ui.add(egui::DragValue::new(&mut st.new_rule_limit_max).speed(0.1));
                }
                ui.label(t("competition.new_rule.severity"));
                egui::ComboBox::from_id_salt("comp_new_sev")
                    .selected_text(t(st.new_rule_severity.label_key()))
                    .show_ui(ui, |ui| {
                        for s in Severity::ALL {
                            ui.selectable_value(&mut st.new_rule_severity, s, t(s.label_key()));
                        }
                    });
                if ui.button(t("competition.btn_add_rule")).clicked() {
                    let desc = if st.new_rule_desc.trim().is_empty() {
                        format!(
                            "{} {} {:.2}",
                            t(st.new_rule_metric.label_key()),
                            st.new_rule_cmp.symbol(),
                            st.new_rule_limit
                        )
                    } else {
                        st.new_rule_desc.trim().to_string()
                    };
                    let id = p.competition.next_custom_id(template_id);
                    p.competition.add_custom_rule(
                        template_id,
                        CompetitionRule {
                            id,
                            desc_tr: desc.clone(),
                            desc_en: desc,
                            metric: st.new_rule_metric,
                            comparison: st.new_rule_cmp,
                            limit: st.new_rule_limit,
                            limit_max: (st.new_rule_cmp == Comparison::Range)
                                .then_some(st.new_rule_limit_max),
                            severity: st.new_rule_severity,
                            enabled: true,
                        },
                    );
                    st.new_rule_desc.clear();
                }
            });
        });
}

fn compare_section(
    ui: &mut Ui,
    p: &Project,
    m: &Model,
    lib: &Library,
    tpl: &CompetitionTemplate,
    st: &mut CompetitionUiState,
    lang: Lang,
) {
    let tk = theme::tokens(ui);
    section(ui, t("competition.compare_heading"));
    ui.horizontal_wrapped(|ui| {
        if ui.button(t("competition.btn_snapshot_current")).clicked() {
            let label = tf("competition.snapshot_label_fmt", &[p.name.as_str()]);
            st.compare_b = Some(DesignSnapshot {
                label,
                project: p.clone(),
                model: m.clone(),
            });
            st.status = Some((true, t("competition.status.snapshot_taken").to_string()));
        }
        if ui.button(t("competition.btn_load_compare_file")).clicked() {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("WerSeuS Project (*.json)", &["json"])
                .pick_file()
            {
                match std::fs::read_to_string(&path)
                    .map_err(|e| e.to_string())
                    .and_then(|s| Project::from_json(&s))
                {
                    Ok(proj_b) => {
                        let label = path
                            .file_stem()
                            .and_then(|s| s.to_str())
                            .unwrap_or("Design B")
                            .to_string();
                        st.compare_b = Some(DesignSnapshot::from_project(label, proj_b, lib));
                        st.status = Some((
                            true,
                            tf(
                                "competition.status.loaded_b_fmt",
                                &[path.display().to_string()],
                            ),
                        ));
                    }
                    Err(e) => {
                        st.status = Some((false, tf("competition.status.error_fmt", &[e])));
                    }
                }
            }
        }
        if st.compare_b.is_some() && ui.button(t("competition.btn_clear_compare")).clicked() {
            st.compare_b = None;
        }
    });

    let Some(ref snap_b) = st.compare_b else {
        ui.label(RichText::new(t("competition.compare_empty_hint")).color(tk.text_weak));
        return;
    };

    let cmp = compare_designs((p, m), (&snap_b.project, &snap_b.model), tpl, lang);
    ui.add_space(space::XS);
    egui::ScrollArea::horizontal()
        .id_salt("comp_compare_scroll")
        .show(ui, |ui| {
            ui.set_min_width(560.0);
            egui::Grid::new("comp_compare_grid")
                .striped(true)
                .num_columns(5)
                .max_col_width(220.0)
                .spacing([space::M, space::XS])
                .show(ui, |ui| {
                    let h = |ui: &mut egui::Ui, s: String| {
                        ui.add(egui::Label::new(RichText::new(s).strong()).extend());
                    };
                    h(ui, t("competition.col.metric").to_string());
                    h(ui, format!("A: {}", p.name));
                    h(ui, format!("B: {}", snap_b.label));
                    h(ui, t("competition.col.delta").to_string());
                    h(ui, t("competition.col.better").to_string());
                    ui.end_row();

                    for row in &cmp.rows {
                        let label = if row.unit.is_empty() {
                            t(row.label_key).to_string()
                        } else {
                            format!("{} [{}]", t(row.label_key), row.unit)
                        };
                        ui.label(label);
                        let col_a = if row.better == BetterSide::A {
                            tk.success
                        } else {
                            tk.text
                        };
                        let col_b = if row.better == BetterSide::B {
                            tk.success
                        } else {
                            tk.text
                        };
                        ui.label(RichText::new(&row.val_a).color(col_a));
                        ui.label(RichText::new(&row.val_b).color(col_b));
                        ui.label(&row.delta);
                        let better_txt = match row.better {
                            BetterSide::A => ("A", tk.success),
                            BetterSide::B => ("B", tk.success),
                            BetterSide::Equal => ("=", tk.text_weak),
                            BetterSide::Neutral => ("—", tk.text_weak),
                        };
                        ui.label(RichText::new(better_txt.0).color(better_txt.1).strong());
                        ui.end_row();
                    }
                });
        });

    ui.add_space(space::S);
    ui.label(RichText::new(t("competition.compare_rules_heading")).strong());
    egui::ScrollArea::horizontal()
        .id_salt("comp_compare_rules_scroll")
        .show(ui, |ui| {
            ui.set_min_width(480.0);
            egui::Grid::new("comp_compare_rules_grid")
                .striped(true)
                .num_columns(3)
                .spacing([space::M, space::XS])
                .show(ui, |ui| {
                    ui.add(
                        egui::Label::new(RichText::new(t("competition.col.rule")).strong())
                            .extend(),
                    );
                    ui.label(RichText::new("A").strong());
                    ui.label(RichText::new("B").strong());
                    ui.end_row();
                    for (ra, rb) in cmp.rules_a.iter().zip(cmp.rules_b.iter()) {
                        ui.label(ra.rule.description(lang));
                        ui.label(
                            RichText::new(format!(
                                "{} ({})",
                                t(ra.status.label_key()),
                                format_measured(ra)
                            ))
                            .color(status_color(ui, ra.status)),
                        );
                        ui.label(
                            RichText::new(format!(
                                "{} ({})",
                                t(rb.status.label_key()),
                                format_measured(rb)
                            ))
                            .color(status_color(ui, rb.status)),
                        );
                        ui.end_row();
                    }
                });
        });
}

/// Reusable import/export controls for Airfoil `.dat` (Selig & Lednicer), XFLR5 XML, and AVL `.avl`.
pub fn interop_controls(
    ui: &mut Ui,
    p: &mut Project,
    m: &Model,
    fmt: &mut AirfoilDatFormat,
    status: &mut Option<(bool, String)>,
) {
    let lang = current_lang();

    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(t("competition.interop.airfoil_label")).strong());
        if ui.button(t("competition.btn_import_dat")).clicked() {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("Airfoil DAT (*.dat)", &["dat"])
                .pick_file()
            {
                match std::fs::read_to_string(&path)
                    .map_err(|e| e.to_string())
                    .and_then(|s| parse_airfoil_dat(&s, lang))
                {
                    Ok(prof) => {
                        let name = prof.name.clone();
                        p.airfoil = prof;
                        *status = Some((true, tf("competition.status.dat_imported_fmt", &[name])));
                    }
                    Err(e) => {
                        *status = Some((false, e));
                    }
                }
            }
        }
        egui::ComboBox::from_id_salt("comp_airfoil_fmt")
            .selected_text(t(fmt.label_key()))
            .show_ui(ui, |ui| {
                for f in AirfoilDatFormat::ALL {
                    ui.selectable_value(fmt, f, t(f.label_key()));
                }
            });
        if ui.button(t("competition.btn_export_dat")).clicked() {
            match export_airfoil_dat(&p.airfoil, *fmt, lang) {
                Ok(body) => {
                    let def_name = format!("{}.dat", p.airfoil.name.replace(' ', "_"));
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("Airfoil DAT (*.dat)", &["dat"])
                        .set_file_name(&def_name)
                        .save_file()
                    {
                        *status = Some(match std::fs::write(&path, body) {
                            Ok(()) => (
                                true,
                                tf(
                                    "competition.status.saved_fmt",
                                    &[path.display().to_string()],
                                ),
                            ),
                            Err(e) => (false, tf("competition.status.error_fmt", &[e.to_string()])),
                        });
                    }
                }
                Err(e) => *status = Some((false, e)),
            }
        }
    });

    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(t("competition.interop.aero_label")).strong());
        if ui.button(t("competition.btn_export_xflr5")).clicked() {
            match export_xflr5_plane_xml(p, m, lang) {
                Ok(xml) => {
                    let def_name = format!("{}_xflr5.xml", p.name.replace(' ', "_"));
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("XFLR5 Plane XML (*.xml)", &["xml"])
                        .set_file_name(&def_name)
                        .save_file()
                    {
                        *status = Some(match std::fs::write(&path, xml) {
                            Ok(()) => (
                                true,
                                tf(
                                    "competition.status.saved_fmt",
                                    &[path.display().to_string()],
                                ),
                            ),
                            Err(e) => (false, tf("competition.status.error_fmt", &[e.to_string()])),
                        });
                    }
                }
                Err(e) => *status = Some((false, e)),
            }
        }
        if ui.button(t("competition.btn_import_xflr5")).clicked() {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("XFLR5 Plane XML (*.xml)", &["xml"])
                .pick_file()
            {
                match std::fs::read_to_string(&path)
                    .map_err(|e| e.to_string())
                    .and_then(|s| import_xflr5_plane_xml(&s, p, lang))
                {
                    Ok(sum) => {
                        *status = Some((
                            true,
                            tf(
                                "competition.status.xflr5_imported_fmt",
                                &[
                                    format!("{:.3}", sum.wingspan_m),
                                    format!("{:.3}", sum.wing_area_m2),
                                ],
                            ),
                        ));
                    }
                    Err(e) => *status = Some((false, e)),
                }
            }
        }
        if ui.button(t("competition.btn_export_avl")).clicked() {
            match export_avl(p, m, lang) {
                Ok(avl) => {
                    let def_name = format!("{}.avl", p.name.replace(' ', "_"));
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("AVL Geometry (*.avl)", &["avl"])
                        .set_file_name(&def_name)
                        .save_file()
                    {
                        *status = Some(match std::fs::write(&path, avl) {
                            Ok(()) => (
                                true,
                                tf(
                                    "competition.status.saved_fmt",
                                    &[path.display().to_string()],
                                ),
                            ),
                            Err(e) => (false, tf("competition.status.error_fmt", &[e.to_string()])),
                        });
                    }
                }
                Err(e) => *status = Some((false, e)),
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::i18n::{Lang, with_lang};
    use crate::project::DroneType;
    use crate::ui::theme::{self, ThemeChoice};
    use egui::{Pos2, Rect, vec2};

    #[test]
    fn panel_renders_headless_with_and_without_comparison_in_both_themes_and_languages() {
        let lib = Library::embedded();
        for dt in DroneType::ALL {
            let mut p = Project::default();
            p.set_drone_type(dt);
            let m = evaluate(&p, &lib);
            for with_cmp in [false, true] {
                let mut st = CompetitionUiState::default();
                if with_cmp {
                    let mut pb = p.clone();
                    pb.m_payload += 0.2;
                    st.compare_b = Some(DesignSnapshot::from_project("Variant B", pb, &lib));
                }
                for choice in [ThemeChoice::Dark, ThemeChoice::Light] {
                    for lang in [Lang::Tr, Lang::En] {
                        let ctx = egui::Context::default();
                        theme::install(&ctx, choice);
                        with_lang(lang, || {
                            for _ in 0..2 {
                                let mut input = egui::RawInput::default();
                                input.screen_rect =
                                    Some(Rect::from_min_size(Pos2::ZERO, vec2(1100.0, 800.0)));
                                let mut out = ctx.run_ui(input, |ui| {
                                    show(ui, &mut p, &m, &lib, &mut st);
                                });
                                out.textures_delta.clear();
                            }
                        });
                    }
                }
            }
        }
    }

    #[test]
    fn narrow_screen_renders_wide_tables_inside_a_scrolling_page() {
        let lib = Library::embedded();
        let mut p = Project::default();
        let m = evaluate(&p, &lib);
        let mut st = CompetitionUiState::default();
        st.compare_b = Some(DesignSnapshot::from_project("B", p.clone(), &lib));
        let ctx = egui::Context::default();
        for _ in 0..2 {
            let mut input = egui::RawInput::default();
            input.screen_rect = Some(Rect::from_min_size(Pos2::ZERO, vec2(360.0, 640.0)));
            let mut out = ctx.run_ui(input, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| show(ui, &mut p, &m, &lib, &mut st));
            });
            out.textures_delta.clear();
        }
    }

    #[test]
    fn narrow_tall_screen_horizontal_wheel_reveals_margin_header() {
        let lib = Library::embedded();
        let mut p = Project::default();
        let m = evaluate(&p, &lib);
        let mut st = CompetitionUiState::default();
        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, vec2(360.0, 2400.0));
        let mut time = 0.0;
        with_lang(Lang::Tr, || {
            let margin = t("competition.col.margin").to_string();
            let enabled = t("competition.col.enabled").to_string();
            let mut frame = |label: &str, events: Vec<egui::Event>| -> Option<(Rect, Rect)> {
                time += 0.1;
                let input = egui::RawInput {
                    screen_rect: Some(screen),
                    time: Some(time),
                    events,
                    ..Default::default()
                };
                let mut out = ctx.run_ui(input, |ui| show(ui, &mut p, &m, &lib, &mut st));
                out.textures_delta.clear();
                out.shapes.iter().find_map(|c| match &c.shape {
                    egui::Shape::Text(ts) if ts.galley.text() == label => {
                        Some((Rect::from_min_size(ts.pos, ts.galley.size()), c.clip_rect))
                    }
                    _ => None,
                })
            };
            for _ in 0..3 {
                let _ = frame(&margin, vec![]);
            }
            // egui culls text outside the clip rectangle entirely.
            let (left, clip) = frame(&enabled, vec![]).expect("Etkin başlığı");
            assert!(clip.contains(left.center()));
            assert!(frame(&margin, vec![]).is_none_or(|(r, c)| !c.contains_rect(r)));
            let first_header = left.center();
            for _ in 0..40 {
                let _ = frame(
                    &margin,
                    vec![
                        egui::Event::PointerMoved(first_header),
                        egui::Event::MouseWheel {
                            source: egui::MouseWheelSource::Wheel,
                            unit: egui::MouseWheelUnit::Point,
                            delta: vec2(-300.0, 0.0),
                            modifiers: Default::default(),
                            phase: egui::TouchPhase::Move,
                        },
                    ],
                );
            }
            for _ in 0..6 {
                let _ = frame(&margin, vec![]);
            }
            let (r1, clip1) = frame(&margin, vec![]).expect("kaydırma sonrası Pay başlığı");

            assert!(
                clip1.contains_rect(r1),
                "Pay görünür alanda değil: {r1:?} / {clip1:?}"
            );
            assert!(
                screen.contains_rect(r1),
                "Pay ekran dışında: {r1:?} / {screen:?}"
            );
        });
    }
}
