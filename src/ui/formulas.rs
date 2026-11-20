// SPDX-License-Identifier: AGPL-3.0-or-later
//! Step and tab formula rendering backed by the central `formulas` registry.

use crate::calc::Model;
use crate::formulas::{self, DetailLevel, FormulaSection, SymbolDoc};
use crate::i18n::t;
use crate::project::{DroneType, Project};
use crate::ui::panel_kit::surface_frame;
use crate::ui::theme::{self, font, space};
use egui::{RichText, Ui};

fn format_symbol_line(sym: &SymbolDoc) -> String {
    let meaning = t(sym.meaning_key);
    if sym.unit != "-"
        && !sym.unit.is_empty()
        && !meaning.contains(&format!("[{}]", sym.unit))
        && !meaning.contains(sym.unit)
    {
        format!("• {} [{}]: {}", sym.symbol, sym.unit, meaning)
    } else {
        format!("• {meaning}")
    }
}

pub fn render_formulas_section(
    ui: &mut Ui,
    id_salt: &str,
    title: &str,
    section: FormulaSection,
    level: DetailLevel,
    p: &Project,
    m: &Model,
) {
    let tk = theme::tokens(ui);
    ui.add_space(space::S);
    let header = crate::ui::step_ui::short_header(ui, &format!("• {title}"), tk.accent, true);
    egui::CollapsingHeader::new(header)
        .id_salt(id_salt)
        .default_open(false)
        .show(ui, |ui| {
            ui.add_space(space::XS);
            for f in formulas::by_section(section) {
                surface_frame(tk).show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.add(
                        egui::Label::new(RichText::new(t(f.name_key)).strong().color(tk.accent))
                            .wrap(),
                    );
                    if level == DetailLevel::Simple {
                        ui.add_space(space::XS / 2.0);
                        ui.add(
                            egui::Label::new(RichText::new(t(f.plain_key)).color(tk.text)).wrap(),
                        );
                        return;
                    }

                    ui.add_space(space::XS / 2.0);
                    ui.add(
                        egui::Label::new(
                            RichText::new(f.formula)
                                .monospace()
                                .strong()
                                .size(font::BODY)
                                .color(tk.text),
                        )
                        .wrap(),
                    );
                    ui.add_space(space::XS);
                    let evaluation = (f.substitute)(p, m);
                    ui.add(
                        egui::Label::new(
                            RichText::new(format!("{}: {}", t("formula.numeric_eval"), evaluation))
                                .strong()
                                .color(tk.success),
                        )
                        .wrap(),
                    );
                    if let Some(tip) = f.tip_key {
                        ui.add_space(space::XS);
                        ui.add(
                            egui::Label::new(
                                RichText::new(format!("{}: {}", t("formula.ui.tip"), t(tip)))
                                    .color(tk.text),
                            )
                            .wrap(),
                        );
                    }
                    ui.add_space(space::XS);
                    ui.add(
                        egui::Label::new(
                            RichText::new(t("formula.ui.symbols"))
                                .small()
                                .strong()
                                .color(tk.text_weak),
                        )
                        .wrap(),
                    );
                    for sym in f.symbols {
                        ui.add(
                            egui::Label::new(
                                RichText::new(format_symbol_line(sym))
                                    .small()
                                    .color(tk.text_weak),
                            )
                            .wrap(),
                        );
                    }

                    if level == DetailLevel::Expert {
                        if let Some(deep) = f.deep_key {
                            ui.add_space(space::XS);
                            ui.add(
                                egui::Label::new(
                                    RichText::new(format!("{}: {}", t("formula.ui.deep"), t(deep)))
                                        .small()
                                        .color(tk.text_weak),
                                )
                                .wrap(),
                            );
                        }
                        ui.add_space(space::XS);
                        ui.add(
                            egui::Label::new(
                                RichText::new(format!(
                                    "{}: {}",
                                    t("formula.ui.assumptions"),
                                    t(f.assumptions_key)
                                ))
                                .small()
                                .color(tk.text_weak),
                            )
                            .wrap(),
                        );
                        ui.add(
                            egui::Label::new(
                                RichText::new(format!(
                                    "{}: {}",
                                    t("formula.ui.limits"),
                                    t(f.limits_key)
                                ))
                                .small()
                                .color(tk.text_weak),
                            )
                            .wrap(),
                        );
                        ui.add(
                            egui::Label::new(
                                RichText::new(format!(
                                    "{}: {}",
                                    t("formula.ui.source"),
                                    t(f.source_key)
                                ))
                                .small()
                                .color(tk.text_weak),
                            )
                            .wrap(),
                        );
                    }
                });
                ui.add_space(space::XS);
            }
        });
}

/// Görev & Atmosfer Formülleri
pub fn show_mission_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "mission_form",
        t("formula.section.mission"),
        FormulaSection::Mission,
        level,
        p,
        m,
    );
}

/// Ağırlık Dökümü Formülleri
pub fn show_weight_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "weight_form",
        t("formula.section.weight"),
        FormulaSection::Weight,
        level,
        p,
        m,
    );
}

/// Kanat & Kuyruk Geometrisi Formülleri
pub fn show_geometry_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "geom_form",
        t("formula.section.wing_tail"),
        FormulaSection::Geometry,
        level,
        p,
        m,
    );
}

/// Aerodinamik Formülleri
pub fn show_aero_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "aero_form",
        t("formula.section.aero"),
        FormulaSection::Aero,
        level,
        p,
        m,
    );
}

/// Tasarım Noktası Formülleri
pub fn show_design_point_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "dp_form",
        t("formula.section.constraint"),
        FormulaSection::DesignPoint,
        level,
        p,
        m,
    );
}

/// Menzil & Havada Kalma Formülleri
pub fn show_endurance_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "end_form",
        t("formula.section.endurance"),
        FormulaSection::Endurance,
        level,
        p,
        m,
    );
}

/// İtki Sistemi Formülleri
pub fn show_propulsion_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "prop_form",
        t("formula.section.propulsion"),
        FormulaSection::Propulsion,
        level,
        p,
        m,
    );
}

/// Ağırlık Merkezi & Stabilite Formülleri
pub fn show_stability_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "stab_form",
        t("formula.section.stability"),
        FormulaSection::Stability,
        level,
        p,
        m,
    );
}

/// Yapı Formülleri
pub fn show_structure_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "struct_form",
        t("formula.section.structure"),
        FormulaSection::Structure,
        level,
        p,
        m,
    );
}

/// Multirotor Çerçeve Formülleri
pub fn show_mr_frame_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "mr_frame_form",
        t("formula.section.mr_frame"),
        FormulaSection::MrFrame,
        level,
        p,
        m,
    );
}

/// Multirotor Motor & İtki Formülleri
pub fn show_mr_propulsion_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "mr_prop_form",
        t("formula.section.mr_prop"),
        FormulaSection::MrPropulsion,
        level,
        p,
        m,
    );
}

/// Multirotor Pil & Uçuş Süresi Formülleri
pub fn show_mr_battery_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "mr_batt_form",
        t("formula.section.mr_batt"),
        FormulaSection::MrBattery,
        level,
        p,
        m,
    );
}

/// Multirotor AG Formülleri
pub fn show_mr_cg_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    render_formulas_section(
        ui,
        "mr_cg_form",
        t("formula.section.mr_cg"),
        FormulaSection::MrCg,
        level,
        p,
        m,
    );
}

/// Özet Sekmesi Formülleri
pub fn show_summary_formulas(ui: &mut Ui, p: &Project, m: &Model, level: DetailLevel) {
    if p.drone_type == DroneType::Multirotor {
        show_mr_propulsion_formulas(ui, p, m, level);
        show_mr_battery_formulas(ui, p, m, level);
    } else {
        show_geometry_formulas(ui, p, m, level);
        show_aero_formulas(ui, p, m, level);
        show_design_point_formulas(ui, p, m, level);
        show_endurance_formulas(ui, p, m, level);
    }
}
