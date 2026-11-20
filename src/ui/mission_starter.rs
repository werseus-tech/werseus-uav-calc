// SPDX-License-Identifier: AGPL-3.0-or-later
//! Tür seçim penceresindeki isteğe bağlı "Görevden başla" bölümü. Hesap/seçim mantığı
//! `crate::starter` içindedir; burada yalnız form çizilir.
use crate::i18n::{t, tf};
use crate::starter::{self, MissionKind, StarterInput};
use crate::ui::theme::{self, font, space};
use egui::RichText;

pub fn kind_label(k: MissionKind) -> &'static str {
    match k {
        MissionKind::Survey => t("starter.kind.survey"),
        MissionKind::Fpv => t("starter.kind.fpv"),
        MissionKind::Delivery => t("starter.kind.delivery"),
        MissionKind::LongEndurance => t("starter.kind.long_endurance"),
        MissionKind::Competition => t("starter.kind.competition"),
    }
}

fn reason_text(key: &str) -> &'static str {
    match key {
        "starter.reason.vtol" => t("starter.reason.vtol"),
        "starter.reason.survey_fw" => t("starter.reason.survey_fw"),
        "starter.reason.fpv" => t("starter.reason.fpv"),
        "starter.reason.delivery_mr" => t("starter.reason.delivery_mr"),
        "starter.reason.delivery_fw" => t("starter.reason.delivery_fw"),
        "starter.reason.long_fw" => t("starter.reason.long_fw"),
        "starter.reason.comp_rotary" => t("starter.reason.comp_rotary"),
        _ => t("starter.reason.comp_fw"),
    }
}

/// Formu çizer; "Bu görevle başla" tıklanırsa `true`.
pub fn panel(ui: &mut egui::Ui, inp: &mut StarterInput) -> bool {
    let tk = theme::tokens(ui);
    ui.label(RichText::new(t("starter.intro")).size(font::CAPTION));
    ui.add_space(space::XS);
    ui.horizontal_wrapped(|ui| {
        for k in MissionKind::ALL {
            if ui.selectable_label(inp.kind == k, kind_label(k)).clicked() && inp.kind != k {
                *inp = StarterInput::defaults_for(k);
            }
        }
    });
    ui.add_space(space::XS);
    egui::Grid::new("starter_form")
        .num_columns(2)
        .spacing([space::M, space::XS])
        .show(ui, |ui| {
            ui.label(t("starter.payload"));
            ui.add(
                egui::DragValue::new(&mut inp.payload_kg)
                    .range(0.0..=5.0)
                    .speed(0.01)
                    .suffix(" kg"),
            );
            ui.end_row();
            ui.label(t("starter.endurance"));
            ui.add(
                egui::DragValue::new(&mut inp.endurance_min)
                    .range(0.0..=600.0)
                    .speed(1.0)
                    .suffix(format!(" {}", t("ui.unit.min"))),
            );
            ui.end_row();
            ui.label(t("starter.range"));
            ui.add(
                egui::DragValue::new(&mut inp.range_km)
                    .range(0.0..=500.0)
                    .speed(0.5)
                    .suffix(" km"),
            );
            ui.end_row();
            ui.label(t("starter.vertical"));
            ui.checkbox(&mut inp.vertical, t("starter.vertical_desc"));
            ui.end_row();
            if inp.kind == MissionKind::Competition {
                let lang = crate::i18n::current_lang();
                ui.label(t("starter.competition"));
                let cur = crate::competition::templates::find_template(&inp.competition_id)
                    .map(|c| c.name(lang).to_string())
                    .unwrap_or_default();
                egui::ComboBox::from_id_salt("starter_comp")
                    .selected_text(cur)
                    .width(280.0)
                    .show_ui(ui, |ui| {
                        for c in crate::competition::templates::all_templates() {
                            ui.selectable_value(
                                &mut inp.competition_id,
                                c.id.clone(),
                                c.name(lang),
                            );
                        }
                    });
                ui.end_row();
            }
        });
    let plan = starter::plan(inp);
    ui.add_space(space::XS);
    ui.label(
        RichText::new(tf("starter.suggest_fmt", &[plan.drone_type.label()]))
            .strong()
            .color(tk.accent),
    );
    ui.label(RichText::new(reason_text(plan.reason_key)).size(font::CAPTION));
    if inp.kind == MissionKind::Competition {
        ui.label(
            RichText::new(t("starter.competition_note"))
                .size(font::CAPTION)
                .color(tk.text_weak),
        );
    }
    ui.add_space(space::XS);
    ui.button(t("starter.create")).clicked()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panel_renders_every_kind_in_both_languages() {
        for lang in [crate::i18n::Lang::Tr, crate::i18n::Lang::En] {
            crate::i18n::with_lang(lang, || {
                for k in MissionKind::ALL {
                    let ctx = egui::Context::default();
                    let mut inp = StarterInput::defaults_for(k);
                    let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
                        assert!(!panel(ui, &mut inp));
                    });
                    out.textures_delta.clear();
                }
            });
        }
    }
}
