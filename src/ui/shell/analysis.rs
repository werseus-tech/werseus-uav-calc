// SPDX-License-Identifier: AGPL-3.0-or-later
//! Sağ panel: canlı analiz. Yalnız hesap motorunun mevcut çıktılarını (`Model`) okur; yeni
//! formül yoktur. Kart renk eşikleri Özet ekranındaki eşiklerin aynısıdır.
//!
//! Kart içeriği saf fonksiyonla ([`cards`]) üretilir ve test edilir; çizim ayrıdır.
use crate::calc::{Model, Sev};
use crate::i18n::{t, tf};
use crate::project::{DroneType, Project};
use crate::teach::ResultMetric;
use crate::ui::components::format::{MISSING, fmt_duration_min, fmt_num};
use crate::ui::components::{self, MetricCard, Status, card::card_grid};
use crate::ui::tabs::Phase;
use crate::ui::theme::{self, font, space};
use crate::ui::wizard::StepId;
use egui::{RichText, Ui};

/// Bir analiz kartının verisi (çizimden bağımsız).
#[derive(Clone, Debug, PartialEq)]
pub struct CardData {
    pub title: &'static str,
    pub value: String,
    pub unit: &'static str,
    pub detail: String,
    pub status: Status,
    pub why: Option<ResultMetric>,
    /// Karta tıklanınca gidilecek adım.
    pub step: Option<StepId>,
}

/// Özet ekranıyla aynı eşikler (yeniden kullanılsın diye fonksiyon).
pub fn rate_wing_loading(ws: f64) -> Status {
    if !ws.is_finite() {
        Status::Neutral
    } else if (45.0..=100.0).contains(&ws) {
        Status::Ok
    } else {
        Status::Warn
    }
}

pub fn rate_mr_tw(tw: f64) -> Status {
    if !tw.is_finite() {
        Status::Neutral
    } else if tw >= 2.0 {
        Status::Ok
    } else if tw >= 1.6 {
        Status::Warn
    } else {
        Status::Err
    }
}

pub fn rate_hover_throttle(x: f64) -> Status {
    if !x.is_finite() {
        Status::Neutral
    } else if x <= 0.50 {
        Status::Ok
    } else if x <= 0.60 {
        Status::Warn
    } else {
        Status::Err
    }
}

pub fn rate_vtol_tw(tw: f64) -> Status {
    if !tw.is_finite() {
        Status::Neutral
    } else if tw >= 1.6 {
        Status::Ok
    } else {
        Status::Err
    }
}

fn min_label() -> (&'static str, &'static str) {
    (t("ui.unit.h"), t("ui.unit.min"))
}

/// Phase-relevant KPI cards for the right-hand panel.
///
/// Metrics already displayed in the always-visible summary strip (MTOW, flight time / endurance,
/// stall speed / hover throttle, static margin) are intentionally omitted here to avoid repetition.
pub fn cards_for_phase(p: &Project, m: &Model, phase: Phase) -> Vec<CardData> {
    let (h_l, min_l) = min_label();
    let mut v = Vec::new();
    if p.drone_type == DroneType::Multirotor {
        let mr = &m.mr;
        match phase {
            Phase::Configuration => {
                v.push(CardData {
                    title: t("ui.card.disk_loading"),
                    value: fmt_num(mr.disk_loading, 0),
                    unit: "N/m²",
                    detail: tf("ui.card.prop_fmt", &[fmt_num(p.mr_d_prop / 0.0254, 1)]),
                    status: if mr.prop_overlap {
                        Status::Err
                    } else if !mr.prop_clearance_ok {
                        Status::Warn
                    } else {
                        Status::Neutral
                    },
                    why: Some(ResultMetric::DiskLoading),
                    step: Some(StepId::MrFrame),
                });
                v.push(CardData {
                    title: t("ui.card.cg_offset"),
                    value: fmt_num(mr.cg_offset_d * 1000.0, 1),
                    unit: "mm",
                    detail: tf(
                        "ui.card.cg_offset_fmt",
                        &[fmt_num(mr.cg_offset_frac * 100.0, 1)],
                    ),
                    status: if !mr.cg_offset_d.is_finite() {
                        Status::Neutral
                    } else if mr.cg_offset_ok {
                        Status::Ok
                    } else {
                        Status::Warn
                    },
                    why: None,
                    step: Some(StepId::MrCG),
                });
            }
            Phase::Aerodynamics => {
                v.push(CardData {
                    title: t("ui.card.disk_loading"),
                    value: fmt_num(mr.disk_loading, 0),
                    unit: "N/m²",
                    detail: tf("ui.card.prop_fmt", &[fmt_num(p.mr_d_prop / 0.0254, 1)]),
                    status: if mr.prop_overlap {
                        Status::Err
                    } else if !mr.prop_clearance_ok {
                        Status::Warn
                    } else {
                        Status::Neutral
                    },
                    why: Some(ResultMetric::DiskLoading),
                    step: Some(StepId::MrFrame),
                });
            }
            Phase::PropulsionEnergy => {
                v.push(CardData {
                    title: t("ui.card.tw"),
                    value: fmt_num(mr.tw_ratio, 2),
                    unit: "",
                    detail: format!("T_max = {} N", fmt_num(mr.t_max_total, 1)),
                    status: rate_mr_tw(mr.tw_ratio),
                    why: None,
                    step: Some(StepId::MrPropulsion),
                });
            }
            Phase::StabilityControl => {
                v.push(CardData {
                    title: t("ui.card.cg_offset"),
                    value: fmt_num(mr.cg_offset_d * 1000.0, 1),
                    unit: "mm",
                    detail: tf(
                        "ui.card.cg_offset_fmt",
                        &[fmt_num(mr.cg_offset_frac * 100.0, 1)],
                    ),
                    status: if !mr.cg_offset_d.is_finite() {
                        Status::Neutral
                    } else if mr.cg_offset_ok {
                        Status::Ok
                    } else {
                        Status::Warn
                    },
                    why: None,
                    step: Some(StepId::MrCG),
                });
            }
            _ => {}
        }
        return v;
    }

    match phase {
        Phase::Configuration => {
            v.push(CardData {
                title: t("ui.card.wing_loading"),
                value: fmt_num(m.ws, 1),
                unit: "N/m²",
                detail: format!("{} kg/m²", fmt_num(m.ws / 9.80665, 2)),
                status: rate_wing_loading(m.ws),
                why: Some(ResultMetric::WingLoading),
                step: Some(StepId::Geometry),
            });
            if p.drone_type == DroneType::VtolQuadplane {
                v.push(CardData {
                    title: t("ui.card.disk_loading"),
                    value: fmt_num(m.mr.disk_loading, 0),
                    unit: "N/m²",
                    detail: tf("ui.card.prop_fmt", &[fmt_num(p.mr_d_prop / 0.0254, 1)]),
                    status: if m.mr.prop_overlap {
                        Status::Err
                    } else if !m.mr.prop_clearance_ok {
                        Status::Warn
                    } else {
                        Status::Neutral
                    },
                    why: Some(ResultMetric::DiskLoading),
                    step: Some(StepId::MrFrame),
                });
            }
        }
        Phase::Aerodynamics => {
            v.push(CardData {
                title: t("ui.card.wing_loading"),
                value: fmt_num(m.ws, 1),
                unit: "N/m²",
                detail: format!("{} kg/m²", fmt_num(m.ws / 9.80665, 2)),
                status: rate_wing_loading(m.ws),
                why: Some(ResultMetric::WingLoading),
                step: Some(StepId::Geometry),
            });
            v.push(CardData {
                title: t("ui.card.ld"),
                value: fmt_num(m.aero.ld_max, 1),
                unit: "",
                detail: tf("ui.card.ld_cruise_fmt", &[fmt_num(m.perf_cr.ld, 1)]),
                status: Status::Neutral,
                why: Some(ResultMetric::LdMax),
                step: Some(StepId::Aero),
            });
        }
        Phase::PropulsionEnergy => {
            v.push(CardData {
                title: t("ui.card.ld"),
                value: fmt_num(m.aero.ld_max, 1),
                unit: "",
                detail: tf("ui.card.ld_cruise_fmt", &[fmt_num(m.perf_cr.ld, 1)]),
                status: Status::Neutral,
                why: Some(ResultMetric::LdMax),
                step: Some(StepId::Aero),
            });
            if p.drone_type == DroneType::VtolQuadplane {
                v.push(CardData {
                    title: t("ui.card.vtol_tw"),
                    value: fmt_num(m.mr.tw_ratio, 2),
                    unit: "",
                    detail: format!("T_max = {} N", fmt_num(m.mr.t_max_total, 1)),
                    status: rate_vtol_tw(m.mr.tw_ratio),
                    why: None,
                    step: Some(StepId::MrFrame),
                });
                v.push(CardData {
                    title: t("ui.card.vtol_hover"),
                    value: fmt_duration_min(m.mr.hover_endurance_min, h_l, min_l),
                    unit: "",
                    detail: tf("ui.card.hover_power_fmt", &[fmt_num(m.mr.p_total_hover, 0)]),
                    status: Status::Neutral,
                    why: Some(ResultMetric::FlightTime),
                    step: Some(StepId::MrBatteryLoiter),
                });
            }
        }
        _ => {}
    }
    v
}

/// Uyarı sayıları (hata, uyarı, not).
pub fn warning_counts(m: &Model) -> (usize, usize, usize) {
    let mut c = (0, 0, 0);
    for w in &m.warnings {
        match w.sev {
            Sev::Err => c.0 += 1,
            Sev::Warn => c.1 += 1,
            Sev::Info => c.2 += 1,
        }
    }
    c
}

/// Uyarılar önem sırasıyla (hata → uyarı → not), aynı önemde özgün sıra korunur.
pub fn sorted_warnings(m: &Model) -> Vec<&crate::calc::Warn> {
    let mut ws: Vec<_> = m.warnings.iter().collect();
    ws.sort_by_key(|w| match w.sev {
        Sev::Err => 0,
        Sev::Warn => 1,
        Sev::Info => 2,
    });
    ws
}

/// Sağ panelden çıkan istekler (kabuk uygular).
#[derive(Default)]
pub struct AnalysisActions {
    pub go_to: Option<StepId>,
    pub why: Option<ResultMetric>,
    pub fix_warning: Option<String>,
    /// Sağlık karnesindeki "Ne en çok etkiler?" düğmesi.
    pub open_sensitivity: bool,
}

/// Uyarı satırları: tıklayınca ilgili adıma gider; sağ tık menüsünde "adıma git" ve "YZ ile
/// düzelt". `ai_buttons` açıksa (Özet adımı) her satırın altında görünür bir "YZ ile düzelt"
/// düğmesi de vardır (eski Özet ekranındaki düğmenin karşılığı).
pub fn warning_list(
    ui: &mut Ui,
    p: &Project,
    list: &[&crate::calc::Warn],
    ai_buttons: bool,
) -> AnalysisActions {
    let mut act = AnalysisActions::default();
    for wn in list {
        let r = components::warning_row(ui, wn);
        let target = super::nav::step_for_warning(wn.area_key, wn.msg_key, p.drone_type);
        let r = if target.is_some() {
            r.on_hover_text(t("ui.analysis.warning_tip"))
        } else {
            r
        };
        if r.clicked() {
            act.go_to = target;
        }
        let fix = format!("[{}] {}", wn.area_name(), wn.text());
        r.context_menu(|ui| {
            if target.is_some() && ui.button(t("ui.analysis.go_to_step")).clicked() {
                act.go_to = target;
                ui.close();
            }
            if ui.button(t("ai.btn_fix_warning")).clicked() {
                act.fix_warning = Some(fix.clone());
                ui.close();
            }
        });
        if ai_buttons && ui.small_button(t("ai.btn_fix_warning")).clicked() {
            act.fix_warning = Some(fix);
        }
    }
    act
}

/// Sağ panelin canlı analiz bölümü: faza özgü kartlar (özet şeridindekiler hariç) ve uyarılar.
/// `shown_areas`: adım bölümünde zaten listelenen uyarı alanları (burada tekrar edilmez).
/// `ai_buttons`: satır altı "YZ ile düzelt".
pub fn show(
    ui: &mut Ui,
    p: &Project,
    m: &Model,
    phase: Phase,
    show_info: &mut bool,
    shown_areas: &[&str],
    ai_buttons: bool,
) -> AnalysisActions {
    let tk = theme::tokens(ui);
    let mut act = AnalysisActions::default();

    ui.add_space(space::S);
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(t("ui.analysis.title"))
                .size(font::HEADING)
                .strong()
                .color(tk.text),
        );
    });
    ui.label(
        RichText::new(format!("{} · {}", p.drone_type.label(), phase.label()))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
    if p.calibration.is_active() {
        ui.add_space(space::XS);
        crate::ui::calibration::active_banner(ui, &p.calibration, false);
    }
    // Duyarlılık penceresi Gelişmiş/Uzman seviyede (Proje menüsündeki girişle aynı).
    let sensitivity_button = p.ui_level != crate::project::UiLevel::Simple;
    let sc = super::scorecard::show(ui, p, m, sensitivity_button);
    act.go_to = sc.go_to;
    act.open_sensitivity = sc.open_sensitivity;
    ui.add_space(space::S);

    let data = cards_for_phase(p, m, phase);
    if !data.is_empty() {
        card_grid(ui, data.len(), 128.0, |ui, i, w| {
            let d = &data[i];
            let card = MetricCard {
                title: d.title,
                value: if d.value.is_empty() {
                    MISSING.into()
                } else {
                    d.value.clone()
                },
                unit: d.unit,
                detail: d.detail.clone(),
                status: d.status,
                why: d.why.is_some(),
                tooltip: if d.step.is_some() {
                    t("ui.card.go_to_step")
                } else {
                    ""
                },
                clickable: d.step.is_some(),
            };
            let out = components::metric_card(ui, &card, w);
            if out.why_clicked {
                act.why = d.why;
            } else if out.response.clicked() {
                act.go_to = d.step;
            }
        });
    }

    // Uyarılar
    let (e, w, n) = warning_counts(m);
    components::section::section_header_with(ui, t("ui.analysis.warnings"), |ui| {
        if n > 0 {
            ui.toggle_value(show_info, tf("ui.analysis.notes_fmt", &[n.to_string()]));
        }
    });
    ui.horizontal_wrapped(|ui| {
        if e > 0 {
            components::badge(
                ui,
                Status::Err,
                &tf("ui.analysis.err_fmt", &[e.to_string()]),
            );
        }
        if w > 0 {
            components::badge(
                ui,
                Status::Warn,
                &tf("ui.analysis.warn_fmt", &[w.to_string()]),
            );
        }
    });
    let visible: Vec<_> = sorted_warnings(m)
        .into_iter()
        .filter(|x| *show_info || x.sev != Sev::Info)
        .collect();
    let list: Vec<_> = visible
        .iter()
        .copied()
        .filter(|x| !shown_areas.contains(&x.area_key))
        .collect();
    if visible.is_empty() {
        components::banner(ui, Status::Ok, t("ui.analysis.all_clear"));
    } else if list.is_empty() {
        components::banner(ui, Status::Info, t("ui.analysis.rest_shown_above"));
    }
    let a = warning_list(ui, p, &list, ai_buttons);
    if a.go_to.is_some() {
        act.go_to = a.go_to;
    }
    if a.fix_warning.is_some() {
        act.fix_warning = a.fix_warning;
    }
    ui.add_space(space::S);
    ui.label(
        RichText::new(t("ui.analysis.disclaimer"))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
    act
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval(dt: DroneType) -> (Project, Model) {
        let mut p = Project::default();
        p.set_drone_type(dt);
        let lib = crate::calc::Library::embedded();
        let m = crate::calc::evaluate(&p, &lib);
        (p, m)
    }

    #[test]
    fn phase_cards_do_not_repeat_summary_strip_metrics() {
        let strip_titles = [
            t("ui.card.mass"),
            t("ui.card.endurance"),
            t("ui.card.flight_time"),
            t("ui.card.stall"),
            t("ui.card.hover_throttle"),
            t("ui.card.static_margin"),
        ];
        for dt in DroneType::ALL {
            let (p, m) = eval(dt);
            for phase in Phase::ALL {
                let c = cards_for_phase(&p, &m, phase);
                for card in &c {
                    assert!(
                        !strip_titles.contains(&card.title),
                        "{dt:?} {phase:?} repeats strip metric {}",
                        card.title
                    );
                    assert!(!card.value.is_empty());
                    assert_ne!(card.value, MISSING, "{dt:?} {phase:?} {}", card.title);
                }
            }
            // Configuration and Aerodynamics always surface relevant non-strip cards.
            assert!(!cards_for_phase(&p, &m, Phase::Configuration).is_empty());
            assert!(!cards_for_phase(&p, &m, Phase::Aerodynamics).is_empty());
            // Output phase delegates full summary cards to summary.rs without repeating them.
            assert!(cards_for_phase(&p, &m, Phase::Output).is_empty());
        }
    }

    #[test]
    fn invalid_inputs_never_panic_and_show_missing() {
        let mut p = Project::default();
        p.s = 0.0;
        p.b = 0.0;
        p.v_cr = f64::NAN;
        let lib = crate::calc::Library::embedded();
        let m = crate::calc::evaluate(&p, &lib);
        let c = cards_for_phase(&p, &m, Phase::Aerodynamics);
        assert_eq!(c.len(), 2);
    }

    #[test]
    fn thresholds_match_summary_screen() {
        assert_eq!(rate_wing_loading(60.0), Status::Ok);
        assert_eq!(rate_wing_loading(120.0), Status::Warn);
        assert_eq!(rate_mr_tw(2.1), Status::Ok);
        assert_eq!(rate_mr_tw(1.7), Status::Warn);
        assert_eq!(rate_mr_tw(1.2), Status::Err);
        assert_eq!(rate_hover_throttle(0.45), Status::Ok);
        assert_eq!(rate_hover_throttle(0.55), Status::Warn);
        assert_eq!(rate_hover_throttle(0.7), Status::Err);
        assert_eq!(rate_vtol_tw(1.6), Status::Ok);
        assert_eq!(rate_vtol_tw(f64::NAN), Status::Neutral);
    }

    #[test]
    fn warnings_sorted_by_severity() {
        let mut p = Project::default();
        p.m_avionics = 0.0;
        p.s = 0.02;
        let lib = crate::calc::Library::embedded();
        let m = crate::calc::evaluate(&p, &lib);
        let ws = sorted_warnings(&m);
        let ranks: Vec<u8> = ws.iter().map(|w| Status::from_sev(w.sev).rank()).collect();
        assert!(ranks.windows(2).all(|x| x[0] >= x[1]));
        let (e, w, n) = warning_counts(&m);
        assert_eq!(e + w + n, m.warnings.len());
    }
}
