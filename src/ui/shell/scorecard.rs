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
use crate::report_pack::review;
use crate::ui::components::Status;
use crate::ui::components::format::{MISSING, fmt_num};
use crate::ui::shell::analysis::{rate_mr_tw, rate_vtol_tw};
use crate::ui::step_ui;
use crate::ui::theme::{self, font, radius, space};
use crate::ui::wizard::StepId;
use egui::Ui;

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
    let outer_border = if worst == Status::Neutral {
        tk.border
    } else {
        theme::status_color(tk, worst).gamma_multiply(0.55)
    };
    egui::Frame::new()
        .fill(tk.surface)
        .stroke(egui::Stroke::new(1.0, outer_border))
        .corner_radius(theme::corner(radius::M))
        .inner_margin(egui::Margin::same(6))
        .show(ui, |ui| {
            let row_w = ui.available_width();
            ui.set_width(row_w);
            ui.spacing_mut().item_spacing.y = 3.0;
            for r in &data {
                let col = if r.status == Status::Neutral {
                    tk.text_weak
                } else {
                    theme::status_color(tk, r.status)
                };
                let pill_bg = theme::status_soft(tk, r.status);
                let pill_border = if r.status == Status::Neutral {
                    tk.border
                } else {
                    col.gamma_multiply(0.45)
                };
                let txt = if r.value.is_empty() {
                    MISSING.to_string()
                } else {
                    r.value.clone()
                };
                let (rect, resp) =
                    ui.allocate_exact_size(egui::vec2(row_w, 26.0), egui::Sense::click());
                if ui.is_rect_visible(rect) {
                    let p = ui.painter();
                    if resp.hovered() {
                        p.rect_filled(rect, theme::corner(radius::S), tk.surface_alt);
                        p.rect_stroke(
                            rect,
                            theme::corner(radius::S),
                            egui::Stroke::new(1.0, tk.border_strong),
                            egui::StrokeKind::Inside,
                        );
                    }
                    // Left colored status bar + indicator dot
                    let bar = egui::Rect::from_min_max(
                        rect.left_top() + egui::vec2(2.0, 5.0),
                        egui::pos2(rect.left() + 5.0, rect.bottom() - 5.0),
                    );
                    p.rect_filled(bar, theme::corner(2), col);
                    let dot_c = egui::pos2(rect.left() + 13.0, rect.center().y);
                    p.circle_filled(dot_c, 3.0, col);

                    // Right-aligned status-tinted pill badge with monospace value
                    let val_color = if r.status == Status::Neutral {
                        tk.text
                    } else {
                        col
                    };
                    let val_font = egui::FontId::monospace(font::CAPTION);
                    let mut val_job = egui::text::LayoutJob::single_section(
                        txt,
                        egui::TextFormat::simple(val_font, val_color),
                    );
                    let max_val_w = (row_w * 0.52).max(40.0);
                    val_job.wrap.max_width = max_val_w;
                    val_job.wrap.max_rows = 1;
                    val_job.wrap.break_anywhere = true;
                    let val_g = p.layout_job(val_job);
                    let pill_w = val_g.size().x + 12.0;
                    let pill_h = (val_g.size().y + 5.0).min(rect.height() - 4.0);
                    let pill_rect = egui::Rect::from_min_size(
                        egui::pos2(rect.right() - pill_w - 4.0, rect.center().y - pill_h * 0.5),
                        egui::vec2(pill_w, pill_h),
                    );
                    p.rect_filled(pill_rect, theme::corner(radius::L), pill_bg);
                    p.rect_stroke(
                        pill_rect,
                        theme::corner(radius::L),
                        egui::Stroke::new(1.0, pill_border),
                        egui::StrokeKind::Inside,
                    );
                    p.galley(
                        egui::pos2(
                            pill_rect.center().x - val_g.size().x * 0.5,
                            pill_rect.center().y - val_g.size().y * 0.5,
                        ),
                        val_g,
                        val_color,
                    );

                    // Left label
                    let lbl_x = rect.left() + 21.0;
                    let lbl_max_w = (pill_rect.left() - lbl_x - 6.0).max(16.0);
                    let lbl_col = if resp.hovered() {
                        tk.text
                    } else {
                        tk.text_weak
                    };
                    let mut lbl_job = egui::text::LayoutJob::single_section(
                        r.label.to_string(),
                        egui::TextFormat::simple(
                            egui::FontId::proportional(font::CAPTION),
                            lbl_col,
                        ),
                    );
                    lbl_job.wrap.max_width = lbl_max_w;
                    lbl_job.wrap.max_rows = 1;
                    lbl_job.wrap.break_anywhere = true;
                    let lbl_g = p.layout_job(lbl_job);
                    p.galley(
                        egui::pos2(lbl_x, rect.center().y - lbl_g.size().y * 0.5),
                        lbl_g,
                        lbl_col,
                    );
                }
                let tip = if r.status == Status::Neutral {
                    r.tip.clone()
                } else {
                    format!("{} — {}", r.status.label(), r.tip)
                };
                let resp = resp
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .on_hover_text(format!(
                        "{tip}\n{}\n{}",
                        review::result_basis(m),
                        t("ui.card.go_to_step")
                    ));
                if resp.clicked() {
                    out.go_to = r.step;
                }
            }
        });
    ui.add_space(space::XS);
    out
}

/// Keep the right panel compact. Snapshots are only decoded for expanded comparisons.
pub(super) fn show_review(ui: &mut Ui, p: &Project, m: &Model, lib: &crate::calc::Library) {
    egui::CollapsingHeader::new(review::title())
        .id_salt("design_review")
        .show(ui, |ui| {
            let section = review::overview(p, m);
            ui.small(section.guide);
            for note in section.notes {
                ui.label(egui::RichText::new(note).size(font::CAPTION));
            }
            for table in section.tables {
                ui.collapsing(&table.title, |ui| {
                    for row in &table.rows {
                        ui.strong(&row[0]);
                        ui.label(row[1..].join(" · "));
                    }
                });
            }
            for (i, variant) in p
                .variants
                .iter()
                .take(crate::project::MAX_VARIANTS)
                .enumerate()
            {
                egui::CollapsingHeader::new(format!("B · {}", variant.name))
                    .id_salt(("ab", i))
                    .show(ui, |ui| {
                        let table = review::comparison(p, m, lib, i);
                        ui.strong(&table.header[1]);
                        for row in table.rows {
                            ui.label(&row[0]);
                            ui.monospace(format!("{} → {}  (Δ {})", row[1], row[2], row[3]));
                        }
                    });
            }
        });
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
