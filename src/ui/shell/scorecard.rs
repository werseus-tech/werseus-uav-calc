// SPDX-License-Identifier: AGPL-3.0-or-later
//! Tasarım sağlık karnesi: altı satırlık trafik ışığı (kütle payı, itki/ağırlık, statik marj /
//! CG, batarya akımı, yapı payı, görev süresi). Yeni fizik ya da yeni eşik yoktur: her satır
//! mevcut kontrolleri ve Özet ekranındaki eşikleri yeniden kullanır. Satıra tıklayınca ilgili
//! adıma gidilir. Satırlar saf fonksiyonla üretilir ve test edilir; çizim ayrıdır.
use crate::calc::Model;
use crate::calc::aero_presets::Rating;
use crate::competition::check::RuleStatus;
use crate::competition::{RuleMetric, templates};
use crate::i18n::{t, tf};
use crate::project::{DroneType, Project};
use crate::ui::components::Status;
use crate::ui::components::format::{MISSING, fmt_num};
use crate::ui::shell::analysis::{rate_mr_tw, rate_vtol_tw};
use crate::ui::step_ui;
use crate::ui::theme::{self, font, space};
use crate::ui::wizard::StepId;
use egui::{RichText, Ui};

/// Karnenin bir satırı.
#[derive(Clone, Debug, PartialEq)]
pub struct HealthRow {
    pub label: &'static str,
    pub value: String,
    pub status: Status,
    /// Fareyle üzerine gelince açıklama.
    pub tip: String,
    pub step: Option<StepId>,
}

/// Seçili yarışma şablonunun MTOW kuralı (şablon bu türe uyuyorsa).
fn mtow_rule(p: &Project, m: &Model) -> Option<crate::competition::check::RuleResult> {
    let base = templates::find_template(&p.competition.selected_template_id)?;
    let tpl = p.competition.effective_template(base);
    let res = crate::competition::check::check(p, m, &tpl);
    let type_ok = res
        .iter()
        .filter(|r| {
            matches!(
                r.rule.metric,
                RuleMetric::IsFixedWing | RuleMetric::IsRotaryWing
            )
        })
        .all(|r| r.status != RuleStatus::Fail);
    if !type_ok {
        return None;
    }
    res.into_iter().find(|r| {
        r.rule.enabled
            && r.rule.metric == RuleMetric::MtowKg
            && matches!(r.status, RuleStatus::Pass | RuleStatus::Fail)
    })
}

fn from_rating(r: Rating) -> Status {
    match r {
        Rating::Good => Status::Ok,
        Rating::Ok => Status::Warn,
        Rating::Bad => Status::Err,
    }
}

/// İstenen havada kalma süresi [dk]: önce "Görevden başla" gereksinimi, yoksa basit mod görev
/// cevabı (adım cevaplandıysa). Belirtilmemişse `None`.
pub fn required_endurance(p: &Project) -> Option<f64> {
    let r = p.requirements.endurance_min;
    if r.is_finite() && r > 0.0 {
        return Some(r);
    }
    if p.simple
        .is_active(crate::calc::presets::SimpleStep::Mission)
    {
        return Some(p.simple.mission.target_minutes());
    }
    None
}

/// Karne satırları (her zaman altı satır).
pub fn rows(p: &Project, m: &Model) -> Vec<HealthRow> {
    let mr = p.drone_type == DroneType::Multirotor;
    let lifts = p.drone_type.is_multirotor();
    let min_l = t("ui.unit.min");
    let mut v = Vec::with_capacity(6);

    // 1. Kütle payı: seçili yarışma şablonunun MTOW sınırına göre (kuralın kendi sonucu).
    let mtow = if mr { m.mr.m_mtow } else { m.weight.m_mtow };
    let mass_step = Some(if mr { StepId::MrFrame } else { StepId::Weight });
    v.push(match mtow_rule(p, m) {
        Some(r) => {
            let limit = r.rule.limit;
            let margin = r.margin.unwrap_or(f64::NAN);
            let status = match r.status {
                RuleStatus::Fail => Status::Err,
                _ if limit > 0.0 && margin < 0.05 * limit => Status::Warn,
                _ => Status::Ok,
            };
            HealthRow {
                label: t("health.mass"),
                value: format!("{} / {} kg", fmt_num(mtow, 2), fmt_num(limit, 2)),
                status,
                tip: tf(
                    "health.mass_tip_fmt",
                    &[r.rule.description(crate::i18n::current_lang()).to_string()],
                ),
                step: mass_step,
            }
        }
        None => HealthRow {
            label: t("health.mass"),
            value: format!("{} kg", fmt_num(mtow, 2)),
            status: Status::Neutral,
            tip: t("health.mass_no_limit").to_string(),
            step: mass_step,
        },
    });

    // 2. İtki / ağırlık (Özet ve analiz panelindeki eşiklerle aynı).
    v.push(if lifts {
        let tw = m.mr.tw_ratio;
        HealthRow {
            label: t("health.tw"),
            value: fmt_num(tw, 2),
            status: if mr { rate_mr_tw(tw) } else { rate_vtol_tw(tw) },
            tip: t("health.tw_tip_mr").to_string(),
            step: Some(StepId::MrPropulsion),
        }
    } else {
        let tw = m.prop.t_static / m.weight.w;
        HealthRow {
            label: t("health.tw"),
            value: fmt_num(tw, 2),
            status: if tw.is_finite() {
                step_ui::ok(m.prop.installed_ok)
            } else {
                Status::Neutral
            },
            tip: t("health.tw_tip_fw").to_string(),
            step: Some(StepId::Propulsion),
        }
    });

    // 3. Statik marj (multirotorda CG kaçıklığı).
    v.push(if mr {
        HealthRow {
            label: t("health.cg"),
            value: format!("{} mm", fmt_num(m.mr.cg_offset_d * 1000.0, 1)),
            status: if !m.mr.cg_offset_d.is_finite() {
                Status::Neutral
            } else if m.mr.cg_offset_ok {
                Status::Ok
            } else {
                Status::Warn
            },
            tip: t("health.cg_tip").to_string(),
            step: Some(StepId::MrCG),
        }
    } else {
        let sm = m.stab.sm;
        HealthRow {
            label: t("health.sm"),
            value: format!("%{}", fmt_num(sm * 100.0, 1)),
            status: if !sm.is_finite() {
                Status::Neutral
            } else if sm < 0.0 {
                Status::Err
            } else if m.stab.in_band {
                Status::Ok
            } else {
                // Negatif olmayan ama bant dışı marj: uyarı (negatif marj kararsızdır: hata).
                Status::Warn
            },
            tip: tf(
                "health.sm_tip_fmt",
                &[
                    fmt_num(m.stab.band.0 * 100.0, 0),
                    fmt_num(m.stab.band.1 * 100.0, 0),
                ],
            ),
            step: Some(StepId::Stability),
        }
    });

    // 4. Batarya akımı (askıda/tepe akım ↔ paketin sürekli akım sınırı).
    v.push(if lifts {
        let lim = m.mr_in.pack_max_cont_a;
        HealthRow {
            label: t("health.current"),
            value: format!("{} / {} A", fmt_num(m.mr.i_hover, 1), fmt_num(lim, 0)),
            status: if m.mr.i_hover.is_finite() {
                step_ui::ok(m.mr.i_hover_ok)
            } else {
                Status::Neutral
            },
            tip: t("health.current_tip_mr").to_string(),
            step: Some(StepId::MrBatteryLoiter),
        }
    } else {
        HealthRow {
            label: t("health.current"),
            value: format!(
                "{} / {} A ({}C)",
                fmt_num(m.prop.i_peak, 1),
                fmt_num(m.prop_in.pack_max_cont_a, 0),
                fmt_num(m.prop.c_rate, 1)
            ),
            status: if m.prop.i_peak.is_finite() {
                step_ui::ok(m.prop.current_ok)
            } else {
                Status::Neutral
            },
            tip: t("health.current_tip_fw").to_string(),
            step: Some(StepId::Propulsion),
        }
    });

    // 5. Yapı payı (kanat kirişi ya da kol; Özet ekranındaki eşik: ≥0.2 iyi, ≥0 sınırda).
    let (ms, step) = if mr {
        (m.mr_st.ms, StepId::MrStructure)
    } else {
        (m.st.ms, StepId::Structure)
    };
    v.push(HealthRow {
        label: t("health.structure"),
        value: fmt_num(ms, 2),
        status: if ms.is_finite() {
            step_ui::tri(ms, 0.2, 0.0)
        } else {
            Status::Neutral
        },
        tip: t("health.structure_tip").to_string(),
        step: Some(step),
    });

    // 6. Görev süresi ↔ gereksinim (basit mod görev derecesi: ≥%100 iyi, ≥%80 orta).
    let endurance = if mr {
        m.mr.hover_endurance_min
    } else {
        m.perf_end.endurance_min()
    };
    let end_step = Some(if mr {
        StepId::MrBatteryLoiter
    } else {
        StepId::Endurance
    });
    v.push(match required_endurance(p) {
        Some(req) => HealthRow {
            label: t("health.endurance"),
            value: format!("{} / {} {min_l}", fmt_num(endurance, 0), fmt_num(req, 0)),
            status: if endurance.is_finite() {
                from_rating(crate::calc::presets::endurance::rating(endurance, req))
            } else {
                Status::Neutral
            },
            tip: t("health.endurance_tip").to_string(),
            step: end_step,
        },
        None => HealthRow {
            label: t("health.endurance"),
            value: format!("{} {min_l}", fmt_num(endurance, 0)),
            status: Status::Neutral,
            tip: t("health.endurance_no_req").to_string(),
            step: end_step,
        },
    });
    v
}

/// Çizim çıktısı.
#[derive(Default)]
pub struct ScorecardOut {
    pub go_to: Option<StepId>,
    pub open_sensitivity: bool,
}

/// Karneyi çizer. `sensitivity`: başlıkta "Ne en çok etkiler?" düğmesi gösterilsin mi.
pub fn show(ui: &mut Ui, p: &Project, m: &Model, sensitivity: bool) -> ScorecardOut {
    let tk = theme::tokens(ui);
    let mut out = ScorecardOut::default();
    let data = rows(p, m);
    let worst = data
        .iter()
        .fold(Status::Neutral, |acc, r| acc.worst(r.status));
    crate::ui::components::section::section_header_with(ui, t("health.title"), |ui| {
        if sensitivity
            && ui
                .small_button(t("health.sensitivity"))
                .on_hover_text(t("menu_sensitivity_tip"))
                .clicked()
        {
            out.open_sensitivity = true;
        }
    });
    egui::Frame::new()
        .stroke(egui::Stroke::new(
            1.0,
            if worst == Status::Neutral {
                tk.border
            } else {
                theme::status_color(tk, worst)
            },
        ))
        .corner_radius(4.0)
        .inner_margin(egui::Margin::symmetric(6, 4))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            for r in &data {
                let resp = ui
                    .horizontal(|ui| {
                        let (rect, _) =
                            ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
                        let col = if r.status == Status::Neutral {
                            tk.text_weak
                        } else {
                            theme::status_color(tk, r.status)
                        };
                        ui.painter().circle_filled(rect.center(), 4.0, col);
                        ui.label(RichText::new(r.label).size(font::CAPTION));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            let txt = if r.value.is_empty() {
                                MISSING.to_string()
                            } else {
                                r.value.clone()
                            };
                            ui.add(
                                egui::Label::new(RichText::new(txt).size(font::CAPTION).strong())
                                    .truncate(),
                            );
                        });
                    })
                    .response;
                let tip = if r.status == Status::Neutral {
                    r.tip.clone()
                } else {
                    format!("{} — {}", r.status.label(), r.tip)
                };
                let resp = resp
                    .interact(egui::Sense::click())
                    .on_hover_text(format!("{tip}\n{}", t("ui.card.go_to_step")));
                if resp.clicked() {
                    out.go_to = r.step;
                }
            }
        });
    ui.add_space(space::XS);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval(p: &Project) -> Model {
        crate::calc::evaluate(p, &crate::calc::Library::embedded())
    }

    #[test]
    fn six_rows_with_steps_for_every_type() {
        for dt in DroneType::ALL {
            let mut p = Project::default();
            p.set_drone_type(dt);
            let r = rows(&p, &eval(&p));
            assert_eq!(r.len(), 6, "{dt:?}");
            assert!(r.iter().all(|x| x.step.is_some()), "{dt:?}");
            assert!(r.iter().all(|x| !x.value.is_empty()), "{dt:?}");
        }
    }

    #[test]
    fn rows_follow_existing_checks() {
        let p = Project::default();
        let m = eval(&p);
        let r = rows(&p, &m);
        assert_eq!(r[1].status, step_ui::ok(m.prop.installed_ok));
        assert_eq!(r[3].status, step_ui::ok(m.prop.current_ok));
        assert_eq!(r[4].status, step_ui::tri(m.st.ms, 0.2, 0.0));
        // No requirement set → neutral endurance row.
        assert_eq!(r[5].status, Status::Neutral);
    }

    #[test]
    fn endurance_against_requirement() {
        let mut p = Project::default();
        let m = eval(&p);
        let e = m.perf_end.endurance_min();
        p.requirements.endurance_min = e * 0.5;
        assert_eq!(rows(&p, &m)[5].status, Status::Ok);
        p.requirements.endurance_min = e * 1.1;
        assert_eq!(rows(&p, &m)[5].status, Status::Warn);
        p.requirements.endurance_min = e * 2.0;
        assert_eq!(rows(&p, &m)[5].status, Status::Err);
    }

    #[test]
    fn mass_row_uses_competition_mtow_rule() {
        let mut p = Project::default();
        p.competition.selected_template_id = "teknofest_fixed_wing".into();
        let m = eval(&p);
        let r = &rows(&p, &m)[0];
        if mtow_rule(&p, &m).is_some() {
            assert!(r.value.contains('/'));
            assert_ne!(r.status, Status::Neutral);
        }
        // Heavy design fails the limit.
        p.m_payload = 20.0;
        let m = eval(&p);
        if let Some(rule) = mtow_rule(&p, &m) {
            assert_eq!(rule.status, RuleStatus::Fail);
            assert_eq!(rows(&p, &m)[0].status, Status::Err);
        }
        // A rotary template does not apply to a fixed wing: neutral.
        p.competition.selected_template_id = "teknofest_rotary_wing".into();
        assert_eq!(rows(&p, &eval(&p))[0].status, Status::Neutral);
    }

    #[test]
    fn invalid_inputs_do_not_panic() {
        let mut p = Project::default();
        p.s = 0.0;
        p.b = f64::NAN;
        p.n_parallel = 0;
        let _ = rows(&p, &eval(&p));
    }
}
