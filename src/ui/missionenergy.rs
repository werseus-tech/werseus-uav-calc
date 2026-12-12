// SPDX-License-Identifier: AGPL-3.0-or-later
//! Ortam ve görev enerji bütçesi sekmesi. Girdiler egui belleğinde durur (proje dosyası
//! değişmez); hesap `missionenergy` modülündedir, burada yalnızca giriş ve çizim vardır.
use super::components::{self, Status, section_header};
use super::theme::{self, font, space};
use super::widgets::{fmt, section};
use crate::calc::Model;
use crate::i18n::{t, tf};
use crate::missionenergy::{
    Env, Kind, Leg, LegKind, MissionResult, TempMode, Vehicle, battery_derate, default_legs,
    simulate,
};
use crate::physics::winding;
use crate::project::{DroneType, Project};
use egui::{
    Align2, Color32, FontId, Id, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, Ui, pos2, vec2,
};

#[derive(Clone)]
struct MeState {
    env: Env,
    legs: Vec<Leg>,
    /// Proje DoD'sine ek rezerv [%].
    reserve_pct: f64,
    kind: Kind,
    prev_v_cruise: f64,
    prev_payload_kg: f64,
}

fn kind_label(k: LegKind) -> &'static str {
    match k {
        LegKind::Climb => t("missionenergy.leg.climb"),
        LegKind::Cruise => t("missionenergy.leg.cruise"),
        LegKind::Loiter => t("missionenergy.leg.loiter"),
        LegKind::Descent => t("missionenergy.leg.descent"),
        LegKind::Landing => t("missionenergy.leg.landing"),
        LegKind::Drop => t("missionenergy.leg.drop"),
        LegKind::Transition => t("missionenergy.leg.transition"),
    }
}

fn kind_offered(veh: &Vehicle, k: LegKind) -> bool {
    k != LegKind::Transition || veh.kind == Kind::Vtol
}

fn new_state(p: &Project, veh: &Vehicle) -> MeState {
    MeState {
        env: Env {
            alt_msl_m: if p.h.is_finite() { p.h.max(0.0) } else { 0.0 },
            ..Env::default()
        },
        legs: default_legs(veh),
        reserve_pct: 0.0,
        kind: veh.kind,
        prev_v_cruise: veh.v_cruise,
        prev_payload_kg: veh.payload_kg,
    }
}

fn sync_leg_defaults(legs: &mut [Leg], old_v: f64, new_v: f64, old_pay: f64, new_pay: f64) {
    if (old_v - new_v).abs() > 1e-9 {
        for leg in legs.iter_mut() {
            if (leg.airspeed_ms - old_v).abs() < 1e-6 {
                leg.airspeed_ms = new_v;
            }
        }
    }
    if (old_pay - new_pay).abs() > 1e-9 {
        for leg in legs.iter_mut() {
            if leg.kind == LegKind::Drop && (leg.drop_kg - old_pay).abs() < 1e-6 {
                leg.drop_kg = new_pay;
            }
        }
    }
}

fn drag(ui: &mut Ui, v: &mut f64, speed: f64, lo: f64, hi: f64, suffix: &str) -> bool {
    ui.add(
        egui::DragValue::new(v)
            .speed(speed)
            .range(lo..=hi)
            .suffix(suffix),
    )
    .changed()
}

pub fn show(ui: &mut Ui, p: &Project, m: &Model) {
    let veh = Vehicle::from_model(p, m);
    let id = Id::unique("missionenergy_state");
    let mut st = ui
        .ctx()
        .data_mut(|d| d.get_temp::<MeState>(id))
        .unwrap_or_else(|| new_state(p, &veh));
    if st.kind != veh.kind {
        st.legs = default_legs(&veh);
        st.kind = veh.kind;
    } else {
        sync_leg_defaults(
            &mut st.legs,
            st.prev_v_cruise,
            veh.v_cruise,
            st.prev_payload_kg,
            veh.payload_kg,
        );
    }
    st.prev_v_cruise = veh.v_cruise;
    st.prev_payload_kg = veh.payload_kg;
    let tk = theme::tokens(ui);

    section_header(ui, t("tab_missionenergy"));
    components::banner(ui, Status::Info, t("missionenergy.disclaimer"));
    ui.add_space(space::XS);

    env_inputs(ui, &mut st.env);
    env_effects(ui, &veh, &st.env);

    section(ui, t("missionenergy.mission.title"));
    ui.horizontal(|ui| {
        ui.label(t("missionenergy.reserve"));
        drag(ui, &mut st.reserve_pct, 0.5, 0.0, 80.0, " %");
    });
    ui.label(
        egui::RichText::new(tf(
            "missionenergy.reserve_help",
            &[fmt(veh.dod * 100.0, 0), fmt(veh.pack_wh, 1)],
        ))
        .color(tk.text_weak)
        .size(font::CAPTION),
    );
    leg_editor(ui, &veh, &mut st.legs);

    let res = simulate(&veh, &st.env, &st.legs, st.reserve_pct / 100.0);
    results_table(ui, &res);
    summary(ui, &res);
    chart(ui, &res);
    timeline_chart(ui, &res, &st.legs, &st.env, p, m);

    ui.ctx().data_mut(|d| d.insert_temp(id, st));
}

fn env_inputs(ui: &mut Ui, env: &mut Env) {
    section(ui, t("missionenergy.env.title"));
    egui::Grid::new("me_env")
        .num_columns(2)
        .spacing([space::M, space::XS])
        .show(ui, |ui| {
            ui.label(t("missionenergy.env.alt"));
            drag(ui, &mut env.alt_msl_m, 10.0, 0.0, 6000.0, " m");
            ui.end_row();

            ui.label(t("missionenergy.env.temp_mode"));
            ui.horizontal(|ui| {
                ui.selectable_value(
                    &mut env.temp_mode,
                    TempMode::IsaOffset,
                    t("missionenergy.env.temp_isa"),
                );
                ui.selectable_value(
                    &mut env.temp_mode,
                    TempMode::Absolute,
                    t("missionenergy.env.temp_abs"),
                );
            });
            ui.end_row();

            match env.temp_mode {
                TempMode::IsaOffset => {
                    ui.label(t("missionenergy.env.isa_offset"));
                    drag(ui, &mut env.isa_offset_k, 0.5, -60.0, 60.0, " K");
                }
                TempMode::Absolute => {
                    ui.label(t("missionenergy.env.temp_abs_c"));
                    drag(ui, &mut env.temp_abs_c, 0.5, -50.0, 60.0, " °C");
                }
            }
            ui.end_row();

            ui.label(t("missionenergy.env.wind"));
            drag(ui, &mut env.wind_speed, 0.1, 0.0, 40.0, " m/s");
            ui.end_row();

            ui.label(t("missionenergy.env.wind_dir"));
            drag(ui, &mut env.wind_from_deg, 1.0, 0.0, 360.0, "°");
            ui.end_row();

            ui.label(t("missionenergy.env.gust"));
            drag(ui, &mut env.gust, 0.1, 0.0, 20.0, " m/s");
            ui.end_row();

            ui.label(t("missionenergy.env.batt_override"));
            ui.horizontal(|ui| {
                ui.checkbox(&mut env.batt_override, "");
                if env.batt_override {
                    drag(ui, &mut env.batt_temp_c, 0.5, -40.0, 60.0, " °C");
                }
            });
            ui.end_row();
        });
}

fn env_effects(ui: &mut Ui, veh: &Vehicle, env: &Env) {
    let tk = theme::tokens(ui);
    section(ui, t("missionenergy.eff.title"));
    let rho = env.rho_at(env.alt_msl_m);
    let rho0 = crate::calc::atmosphere::RHO0;
    ui.label(tf(
        "missionenergy.eff.density",
        &[
            fmt(env.density_alt_m(), 0),
            fmt(rho, 3),
            fmt((rho / rho0 - 1.0) * 100.0, 1),
        ],
    ));
    let pct = |a: f64, b: f64| fmt((a / b - 1.0) * 100.0, 1);
    if let Some(h_env) = veh.hover_w(rho, 0.0) {
        let h0 = veh.hover_w(rho0, 0.0).unwrap_or(f64::NAN);
        ui.label(tf(
            "missionenergy.eff.hover",
            &[fmt(h_env, 0), fmt(h0, 0), pct(h_env, h0)],
        ));
    } else {
        ui.label(egui::RichText::new(t("missionenergy.eff.no_hover")).color(tk.text_weak));
    }
    let c_env = veh.level_w(rho, 0.0, veh.v_cruise);
    let c0 = veh.level_w(rho0, 0.0, veh.v_cruise);
    ui.label(tf(
        "missionenergy.eff.cruise",
        &[
            fmt(veh.v_cruise, 1),
            fmt(c_env, 0),
            fmt(c0, 0),
            pct(c_env, c0),
        ],
    ));
    let d = battery_derate(env.battery_temp_c());
    ui.label(tf(
        "missionenergy.eff.battery",
        &[
            fmt(env.battery_temp_c(), 0),
            fmt(d.capacity * 100.0, 0),
            fmt(d.resistance, 2),
            fmt(d.energy_factor * 100.0, 0),
        ],
    ));
    ui.label(
        egui::RichText::new(t("missionenergy.eff.curve_note"))
            .color(tk.text_weak)
            .size(font::CAPTION),
    );
}

fn leg_editor(ui: &mut Ui, veh: &Vehicle, legs: &mut Vec<Leg>) {
    let mut remove = None;
    let mut swap_up = None;
    let n = legs.len();
    let mut in_hover = veh.has_hover();
    egui::Grid::new("me_legs")
        .num_columns(4)
        .spacing([space::S, space::XS])
        .show(ui, |ui| {
            for (i, leg) in legs.iter_mut().enumerate() {
                ui.label(format!("{}", i + 1));
                let mut kind = leg.kind;
                egui::ComboBox::from_id_salt(("me_kind", i))
                    .selected_text(kind_label(kind))
                    .show_ui(ui, |ui| {
                        for k in LegKind::ALL {
                            if kind_offered(veh, k) {
                                ui.selectable_value(&mut kind, k, kind_label(k));
                            }
                        }
                    });
                if kind != leg.kind {
                    *leg = Leg::new(kind, veh);
                }
                ui.horizontal(|ui| leg_params(ui, leg, !in_hover));
                if veh.kind == Kind::Vtol && leg.kind == LegKind::Transition {
                    in_hover = !in_hover;
                }
                ui.horizontal(|ui| {
                    if ui.add_enabled(i > 0, egui::Button::new("↑")).clicked() {
                        swap_up = Some(i);
                    }
                    if ui.add_enabled(i + 1 < n, egui::Button::new("↓")).clicked() {
                        swap_up = Some(i + 1);
                    }
                    if ui
                        .button("×")
                        .on_hover_text(t("missionenergy.remove"))
                        .clicked()
                    {
                        remove = Some(i);
                    }
                });
                ui.end_row();
            }
        });
    if let Some(i) = swap_up {
        legs.swap(i - 1, i);
    }
    if let Some(i) = remove {
        legs.remove(i);
    }
    ui.horizontal(|ui| {
        ui.label(t("missionenergy.add"));
        for k in LegKind::ALL {
            if kind_offered(veh, k) && ui.small_button(kind_label(k)).clicked() {
                legs.push(Leg::new(k, veh));
            }
        }
    });
}

fn leg_params(ui: &mut Ui, leg: &mut Leg, wing_borne: bool) {
    match leg.kind {
        LegKind::Climb | LegKind::Descent => {
            ui.label(t("missionenergy.p.height"));
            drag(ui, &mut leg.height_m, 1.0, 0.0, 5000.0, " m");
            ui.label(t("missionenergy.p.rate"));
            drag(ui, &mut leg.rate_ms, 0.1, 0.1, 20.0, " m/s");
            if wing_borne {
                ui.label(t("missionenergy.p.airspeed"));
                drag(ui, &mut leg.airspeed_ms, 0.2, 1.0, 80.0, " m/s");
            }
        }
        LegKind::Cruise => {
            ui.label(t("missionenergy.p.distance"));
            drag(ui, &mut leg.distance_m, 50.0, 0.0, 200_000.0, " m");
            ui.label(t("missionenergy.p.airspeed"));
            drag(ui, &mut leg.airspeed_ms, 0.2, 1.0, 80.0, " m/s");
            ui.label(t("missionenergy.p.heading"));
            drag(ui, &mut leg.heading_deg, 1.0, 0.0, 360.0, "°");
        }
        LegKind::Loiter | LegKind::Landing | LegKind::Transition => {
            ui.label(t("missionenergy.p.duration"));
            drag(ui, &mut leg.duration_s, 1.0, 0.0, 7200.0, " s");
        }
        LegKind::Drop => {
            ui.label(t("missionenergy.p.drop_kg"));
            drag(ui, &mut leg.drop_kg, 0.01, 0.0, 50.0, " kg");
            ui.label(t("missionenergy.p.duration"));
            drag(ui, &mut leg.duration_s, 1.0, 0.0, 600.0, " s");
        }
    }
}

fn results_table(ui: &mut Ui, res: &MissionResult) {
    let tk = theme::tokens(ui);
    section(ui, t("missionenergy.results.title"));
    egui::Grid::new("me_results")
        .num_columns(8)
        .striped(true)
        .spacing([space::M, space::XS])
        .show(ui, |ui| {
            for h in [
                "missionenergy.col.leg",
                "missionenergy.col.type",
                "missionenergy.col.time",
                "missionenergy.col.gs",
                "missionenergy.col.power",
                "missionenergy.col.energy",
                "missionenergy.col.remaining",
                "missionenergy.col.note",
            ] {
                ui.label(egui::RichText::new(t(h)).strong());
            }
            ui.end_row();
            for (i, l) in res.legs.iter().enumerate() {
                ui.label(format!("{}", i + 1));
                ui.label(kind_label(l.kind));
                ui.label(fmt(l.time_s, 0));
                if l.ground_speed > 0.0 {
                    ui.label(fmt(l.ground_speed, 1));
                } else {
                    ui.label("—");
                }
                ui.label(fmt(l.power_w, 0));
                ui.label(fmt(l.energy_wh, 2));
                let rem_color = if l.remaining_pct < 0.0 {
                    tk.danger
                } else {
                    tk.text
                };
                ui.label(egui::RichText::new(fmt(l.remaining_pct, 0)).color(rem_color));
                let note = if l.stall_warn {
                    egui::RichText::new(t("missionenergy.note.stall")).color(tk.warning)
                } else if !l.feasible {
                    let key = if matches!(l.kind, LegKind::Climb | LegKind::Descent) {
                        "missionenergy.note.rate_exceeds_airspeed"
                    } else {
                        "missionenergy.note.infeasible"
                    };
                    egui::RichText::new(t(key)).color(tk.danger)
                } else if l.headwind.abs() > 0.05 || l.crosswind.abs() > 0.05 {
                    egui::RichText::new(tf(
                        "missionenergy.note.wind",
                        &[fmt(l.headwind, 1), fmt(l.crosswind.abs(), 1)],
                    ))
                    .color(tk.text_weak)
                } else {
                    egui::RichText::new("")
                };
                ui.label(note);
                ui.end_row();
            }
        });
}

fn summary(ui: &mut Ui, res: &MissionResult) {
    section(ui, t("missionenergy.sum.title"));
    ui.label(tf(
        "missionenergy.sum.totals",
        &[
            fmt(res.total_wh, 1),
            fmt(res.total_time_s / 60.0, 1),
            fmt(res.budget_wh, 1),
            fmt(res.cold_factor * 100.0, 0),
        ],
    ));
    if !res.all_feasible {
        let msg = if res.legs.iter().any(|l| l.stall_warn) {
            t("missionenergy.sum.stall")
        } else if res
            .legs
            .iter()
            .any(|l| !l.feasible && matches!(l.kind, LegKind::Climb | LegKind::Descent))
        {
            t("missionenergy.sum.rate")
        } else {
            t("missionenergy.sum.infeasible")
        };
        components::banner(ui, Status::Err, msg);
    } else if res.pass {
        components::banner(
            ui,
            Status::Ok,
            &tf(
                "missionenergy.sum.pass",
                &[fmt(res.margin_wh, 1), fmt(res.margin_pct, 0)],
            ),
        );
    } else {
        components::banner(
            ui,
            Status::Err,
            &tf(
                "missionenergy.sum.fail",
                &[fmt(-res.margin_wh, 1), fmt(-res.margin_pct, 0)],
            ),
        );
    }
}

/// Bacak başına enerji çubukları (Wh). Bütçeyi aşan bacaklar `danger`, uçulamayanlar `warning`.
fn chart(ui: &mut Ui, res: &MissionResult) {
    let tk = theme::tokens(ui);
    section(ui, t("missionenergy.chart.title"));
    if res.legs.is_empty() {
        return;
    }
    let (resp, painter) =
        ui.allocate_painter(vec2(ui.available_width().max(200.0), 180.0), Sense::hover());
    let r = resp.rect;
    painter.rect_filled(r, theme::corner(theme::radius::M), tk.viewport_bg);
    let plot = Rect::from_min_max(
        pos2(r.left() + 44.0, r.top() + 22.0),
        pos2(r.right() - 10.0, r.bottom() - 22.0),
    );
    let max_e = res
        .legs
        .iter()
        .map(|l| l.energy_wh)
        .fold(0.0_f64, f64::max)
        .max(1e-6);
    let small = FontId::proportional(font::CAPTION);
    painter.line_segment(
        [plot.left_bottom(), plot.right_bottom()],
        Stroke::new(1.0, tk.border_strong),
    );
    painter.text(
        pos2(plot.left() - 4.0, plot.top()),
        Align2::RIGHT_TOP,
        fmt(max_e, 1),
        small.clone(),
        tk.text_weak,
    );
    painter.text(
        pos2(plot.left() - 4.0, plot.bottom()),
        Align2::RIGHT_BOTTOM,
        "0",
        small.clone(),
        tk.text_weak,
    );
    painter.text(
        pos2(r.left() + 6.0, r.top() + 4.0),
        Align2::LEFT_TOP,
        t("missionenergy.chart.axis"),
        small.clone(),
        tk.text_weak,
    );
    let n = res.legs.len() as f32;
    let slot = plot.width() / n;
    let bw = (slot * 0.6).clamp(4.0, 48.0);
    for (i, l) in res.legs.iter().enumerate() {
        let cx = plot.left() + slot * (i as f32 + 0.5);
        let h = (l.energy_wh / max_e) as f32 * plot.height();
        let color = if !l.feasible {
            tk.warning
        } else if l.cum_wh > res.budget_wh {
            tk.danger
        } else {
            tk.accent
        };
        let bar = Rect::from_min_max(
            pos2(cx - bw / 2.0, plot.bottom() - h),
            pos2(cx + bw / 2.0, plot.bottom()),
        );
        painter.rect_filled(bar, 2.0, color);
        if l.kind == LegKind::Transition {
            painter.rect_stroke(bar, 2.0, Stroke::new(2.0, tk.info), StrokeKind::Outside);
        }
        painter.text(
            pos2(cx, bar.top() - 2.0),
            Align2::CENTER_BOTTOM,
            format!("{}%", fmt(l.remaining_pct, 0)),
            small.clone(),
            tk.text_weak,
        );
        painter.text(
            pos2(cx, plot.bottom() + 3.0),
            Align2::CENTER_TOP,
            format!("{}", i + 1),
            small.clone(),
            tk.text,
        );
    }
    for (i, leg) in res
        .legs
        .iter()
        .enumerate()
        .filter(|(_, l)| l.kind == LegKind::Transition)
    {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(tk.info, format!("#{} · {}", i + 1, kind_label(leg.kind)));
            ui.label(format!(
                "{} s · {} W · {} Wh",
                fmt(leg.time_s, 1),
                fmt(leg.power_w, 1),
                fmt(leg.energy_wh, 2)
            ));
            if !leg.feasible {
                ui.colored_label(tk.warning, t("missionenergy.sum.infeasible"));
            }
        });
    }
}

#[derive(Clone, Debug)]
struct TimelineSample {
    t_min: f64,
    alt_m: f64,
    v_term_v: f64,
    current_a: f64,
    winding_temp_c: f64,
    soc_pct: f64,
    leg_idx: usize,
}

#[derive(Clone, Debug)]
struct LegSpan {
    leg_idx: usize,
    kind: LegKind,
    t_start_min: f64,
    t_end_min: f64,
}

#[derive(Clone, Debug, Default)]
struct MissionTimeline {
    samples: Vec<TimelineSample>,
    spans: Vec<LegSpan>,
    total_min: f64,
}

/// Görev bacakları boyunca zaman serisi üretir: irtifa, terminal gerilimi, paket akımı ve sargı sıcaklığı.
fn build_mission_timeline(
    res: &MissionResult,
    legs: &[Leg],
    env: &Env,
    p: &Project,
    m: &Model,
) -> MissionTimeline {
    if res.legs.is_empty() || !res.total_time_s.is_finite() || res.total_time_s <= 0.0 {
        return MissionTimeline::default();
    }

    let derate = battery_derate(env.battery_temp_c());
    let mut pack = m.battery;
    pack.r_ohm = (pack.r_ohm * derate.resistance).max(0.0);
    let pack_wh = if m.weight.pack_wh.is_finite() && m.weight.pack_wh > 0.0 {
        m.weight.pack_wh
    } else {
        pack.ocv_energy_wh(0.0, 1.0).max(1.0)
    };

    let alt_msl = if env.alt_msl_m.is_finite() {
        env.alt_msl_m.max(0.0)
    } else {
        0.0
    };
    let t_amb0_raw = env.temp_k_at(alt_msl) - 273.15;
    let t_amb0 = if t_amb0_raw.is_finite() {
        t_amb0_raw.clamp(-50.0, 60.0)
    } else {
        20.0
    };

    let p_hotel = if p.p_hotel.is_finite() {
        p.p_hotel.max(0.0)
    } else {
        0.0
    };
    let eta_mot = if p.eta_mot.is_finite() {
        p.eta_mot.clamp(0.3, 0.98)
    } else {
        0.85
    };
    let eta_esc = if p.eta_esc.is_finite() {
        p.eta_esc.clamp(0.5, 0.99)
    } else {
        0.95
    };

    let is_mr = p.drone_type == DroneType::Multirotor;
    let is_vtol = p.drone_type == DroneType::VtolQuadplane;
    let n_hover_motors = m.mr.n_motors.max(1) as f64;
    let m_mot_raw = if is_mr {
        p.mr_m_motor
    } else {
        p.m_propulsion * 0.5
    };
    let m_mot_kg = if m_mot_raw.is_finite() && m_mot_raw > 0.01 {
        m_mot_raw
    } else {
        0.1
    };
    let rth_still = (0.8 / m_mot_kg.sqrt()).clamp(0.6, 6.0);

    let mut samples = Vec::new();
    let mut spans = Vec::new();
    let mut in_hover = is_mr || is_vtol;
    let mut cum_t_s = 0.0_f64;
    let mut cum_wh = 0.0_f64;
    let mut alt_agl_m = 0.0_f64;
    let mut winding_temp_c = t_amb0;

    for (leg_idx, lr) in res.legs.iter().enumerate() {
        let leg_in = legs.get(leg_idx);
        let dur_s = if lr.time_s.is_finite() {
            lr.time_s.max(0.0)
        } else {
            0.0
        };
        let energy_wh = if lr.energy_wh.is_finite() {
            lr.energy_wh.max(0.0)
        } else {
            0.0
        };
        let power_w = if lr.power_w.is_finite() {
            lr.power_w.max(0.0)
        } else {
            0.0
        };

        let leg_height = leg_in.map_or(50.0, |l| {
            if l.height_m.is_finite() {
                l.height_m.max(0.0)
            } else {
                0.0
            }
        });
        let alt_end = match lr.kind {
            LegKind::Climb => alt_agl_m + leg_height,
            LegKind::Descent => {
                let dh = leg_in.map_or(alt_agl_m, |l| {
                    if l.height_m.is_finite() {
                        l.height_m.max(0.0)
                    } else {
                        0.0
                    }
                });
                (alt_agl_m - dh).max(0.0)
            }
            LegKind::Landing => 0.0,
            LegKind::Cruise | LegKind::Loiter | LegKind::Drop | LegKind::Transition => alt_agl_m,
        };

        if dur_s > 0.0 {
            let t_start_min = cum_t_s / 60.0;
            let steps = ((dur_s / 5.0).ceil() as usize).clamp(4, 48);
            let dt_s = dur_s / steps as f64;
            let n_motors = if in_hover { n_hover_motors } else { 1.0 };
            let p_mot_in = ((power_w - p_hotel).max(0.0) * eta_esc) / n_motors;
            let p_loss_w = p_mot_in * (1.0 - eta_mot);
            let v_air = if lr.airspeed.is_finite() {
                lr.airspeed.max(3.0)
            } else {
                3.0
            };
            let rth = winding::thermal_resistance(rth_still, v_air);

            for k in 0..=steps {
                let frac = k as f64 / steps as f64;
                let t_s = cum_t_s + dur_s * frac;
                let alt_m = alt_agl_m + (alt_end - alt_agl_m) * frac;
                let wh_now = cum_wh + energy_wh * frac;
                let soc = (1.0 - wh_now / pack_wh).clamp(0.0, 1.0);
                let ocv = pack.ocv(soc);
                let current_a = pack
                    .current_at(soc, power_w)
                    .unwrap_or_else(|| power_w / ocv.max(1.0));
                let v_term_v = pack.terminal_voltage(soc, current_a).max(0.0);

                if k > 0 {
                    let t_amb_raw = env.temp_k_at(alt_msl + alt_m) - 273.15;
                    let t_amb = if t_amb_raw.is_finite() {
                        t_amb_raw.clamp(-60.0, 70.0)
                    } else {
                        t_amb0
                    };
                    let t_ss = winding::steady_temp(t_amb, p_loss_w, rth);
                    winding_temp_c =
                        winding::step_temp(winding_temp_c, t_ss, dt_s, winding::WINDING_TAU_S)
                            .clamp(-60.0, winding::T_GUARD_C);
                }

                samples.push(TimelineSample {
                    t_min: t_s / 60.0,
                    alt_m,
                    v_term_v,
                    current_a,
                    winding_temp_c,
                    soc_pct: soc * 100.0,
                    leg_idx,
                });
            }

            cum_t_s += dur_s;
            spans.push(LegSpan {
                leg_idx,
                kind: lr.kind,
                t_start_min,
                t_end_min: cum_t_s / 60.0,
            });
        }

        cum_wh += energy_wh;
        alt_agl_m = alt_end;
        if is_vtol && lr.kind == LegKind::Transition {
            in_hover = !in_hover;
        }
    }

    MissionTimeline {
        samples,
        spans,
        total_min: cum_t_s / 60.0,
    }
}

fn draw_dashed_vline(
    painter: &egui::Painter,
    x: f32,
    y0: f32,
    y1: f32,
    dash: f32,
    gap: f32,
    stroke: Stroke,
) {
    let mut y = y0;
    let step = (dash + gap).max(1.0);
    while y < y1 {
        let seg_end = (y + dash).min(y1);
        painter.line_segment([pos2(x, y), pos2(x, seg_end)], stroke);
        y += step;
    }
}

fn legend_item(ui: &mut Ui, color: Color32, label: &str, range: String) {
    let tk = theme::tokens(ui);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        let (rect, _) = ui.allocate_exact_size(vec2(12.0, 12.0), Sense::hover());
        ui.painter().line_segment(
            [
                pos2(rect.left(), rect.center().y),
                pos2(rect.right(), rect.center().y),
            ],
            Stroke::new(2.5, color),
        );
        ui.label(
            egui::RichText::new(label)
                .size(font::CAPTION)
                .strong()
                .color(tk.text),
        );
        ui.label(
            egui::RichText::new(range)
                .size(font::CAPTION)
                .color(tk.text_weak),
        );
    });
}

/// Senkronize 4-eğrili görev profili zaman çizelgesi (İrtifa, V_term, Akım, Sargı Sıcaklığı).
fn timeline_chart(
    ui: &mut Ui,
    res: &MissionResult,
    legs: &[Leg],
    env: &Env,
    p: &Project,
    m: &Model,
) {
    let tl = build_mission_timeline(res, legs, env, p, m);
    if tl.samples.len() < 2 || tl.total_min <= 0.0 {
        return;
    }
    let tk = theme::tokens(ui);

    let (mut alt_max, mut v_min, mut v_max, mut i_max, mut t_min, mut t_max) = (
        0.0_f64,
        f64::INFINITY,
        f64::NEG_INFINITY,
        0.0_f64,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for s in &tl.samples {
        alt_max = alt_max.max(s.alt_m);
        v_min = v_min.min(s.v_term_v);
        v_max = v_max.max(s.v_term_v);
        i_max = i_max.max(s.current_a);
        t_min = t_min.min(s.winding_temp_c);
        t_max = t_max.max(s.winding_temp_c);
    }

    let alt_lo = 0.0;
    let alt_hi = alt_max.max(1.0) * 1.05;
    let v_pad = ((v_max - v_min) * 0.15).max(0.4);
    let v_lo = (v_min - v_pad).max(0.0);
    let v_hi = (v_max + v_pad).max(v_lo + 0.5);
    let i_lo = 0.0;
    let i_hi = i_max.max(1.0) * 1.08;
    let temp_lo = t_min - 2.0;
    let temp_hi = (t_max + 3.0).max(temp_lo + 5.0);

    ui.add_space(space::S);
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = space::M;
        legend_item(ui, tk.accent, "Alt [m]", format!("0–{}", fmt(alt_max, 0)));
        legend_item(
            ui,
            tk.success,
            "V_term [V]",
            format!("{}–{}", fmt(v_min, 1), fmt(v_max, 1)),
        );
        legend_item(ui, tk.warning, "I [A]", format!("0–{}", fmt(i_max, 1)));
        legend_item(
            ui,
            tk.danger,
            "T_wind [°C]",
            format!("{}–{}", fmt(t_min, 0), fmt(t_max, 0)),
        );
    });
    ui.add_space(space::XS);

    let (resp, painter) =
        ui.allocate_painter(vec2(ui.available_width().max(240.0), 220.0), Sense::hover());
    let r = resp.rect;
    painter.rect_filled(r, theme::corner(theme::radius::M), tk.viewport_bg);
    painter.rect_stroke(
        r,
        theme::corner(theme::radius::M),
        Stroke::new(1.0, tk.border),
        StrokeKind::Inside,
    );

    let plot = Rect::from_min_max(
        pos2(r.left() + 14.0, r.top() + 24.0),
        pos2(r.right() - 14.0, r.bottom() - 22.0),
    );
    if plot.width() <= 4.0 || plot.height() <= 4.0 {
        return;
    }

    let x_of = |t_m: f64| -> f32 {
        let f = (t_m / tl.total_min).clamp(0.0, 1.0) as f32;
        plot.left() + f * plot.width()
    };
    let y_of = |val: f64, lo: f64, hi: f64| -> f32 {
        let f = ((val - lo) / (hi - lo).max(1e-6)).clamp(0.0, 1.0) as f32;
        plot.bottom() - f * plot.height()
    };
    let small = FontId::proportional(font::CAPTION);

    // Yatay ızgara çizgileri (%0, %25, %50, %75, %100).
    for k in 0..=4 {
        let frac = k as f32 / 4.0;
        let y = plot.bottom() - frac * plot.height();
        let stroke = if k == 0 {
            Stroke::new(1.0, tk.border_strong)
        } else {
            Stroke::new(1.0, tk.viewport_grid)
        };
        painter.line_segment([pos2(plot.left(), y), pos2(plot.right(), y)], stroke);
    }

    // Bacak sınırları (kesikli düşey çizgiler) ve üst bacak etiketleri.
    for (idx, span) in tl.spans.iter().enumerate() {
        let x0 = x_of(span.t_start_min);
        let x1 = x_of(span.t_end_min);
        if idx > 0 {
            draw_dashed_vline(
                &painter,
                x0,
                plot.top(),
                plot.bottom(),
                4.0,
                3.0,
                Stroke::new(1.0, tk.viewport_grid_major),
            );
        }
        let span_w = x1 - x0;
        if span_w >= 32.0 {
            let cx = 0.5 * (x0 + x1);
            let lbl = if span_w >= 64.0 {
                format!("#{} {}", span.leg_idx + 1, kind_label(span.kind))
            } else {
                format!("#{}", span.leg_idx + 1)
            };
            painter.text(
                pos2(cx, r.top() + 5.0),
                Align2::CENTER_TOP,
                lbl,
                small.clone(),
                tk.text_weak,
            );
        }
    }

    // Zaman ekseni işaretleri (dakika).
    for k in 0..=4 {
        let frac = k as f64 / 4.0;
        let t_tick = tl.total_min * frac;
        let x = x_of(t_tick);
        let align = if k == 0 {
            Align2::LEFT_TOP
        } else if k == 4 {
            Align2::RIGHT_TOP
        } else {
            Align2::CENTER_TOP
        };
        let label = if k == 4 {
            format!("{} min", fmt(t_tick, 1))
        } else {
            fmt(t_tick, 1)
        };
        painter.text(
            pos2(x, plot.bottom() + 4.0),
            align,
            label,
            small.clone(),
            tk.text_weak,
        );
    }

    // 4 normalize eğri: İrtifa (Cyan), V_term (Emerald), Akım (Amber), Sargı Sıcaklığı (Coral).
    let mut pts_alt: Vec<Pos2> = Vec::with_capacity(tl.samples.len());
    let mut pts_v: Vec<Pos2> = Vec::with_capacity(tl.samples.len());
    let mut pts_i: Vec<Pos2> = Vec::with_capacity(tl.samples.len());
    let mut pts_t: Vec<Pos2> = Vec::with_capacity(tl.samples.len());
    for s in &tl.samples {
        let x = x_of(s.t_min);
        pts_alt.push(pos2(x, y_of(s.alt_m, alt_lo, alt_hi)));
        pts_v.push(pos2(x, y_of(s.v_term_v, v_lo, v_hi)));
        pts_i.push(pos2(x, y_of(s.current_a, i_lo, i_hi)));
        pts_t.push(pos2(x, y_of(s.winding_temp_c, temp_lo, temp_hi)));
    }
    painter.add(Shape::line(pts_alt, Stroke::new(2.0, tk.accent)));
    painter.add(Shape::line(pts_v, Stroke::new(1.8, tk.success)));
    painter.add(Shape::line(pts_i, Stroke::new(1.8, tk.warning)));
    painter.add(Shape::line(pts_t, Stroke::new(1.8, tk.danger)));

    // Etkileşimli imleç (hover crosshair) + anlık telemetri kartı.
    if let Some(ptr) = resp.hover_pos()
        && plot.x_range().contains(ptr.x)
        && r.y_range().contains(ptr.y)
    {
        let t_hover = ((ptr.x - plot.left()) / plot.width()) as f64 * tl.total_min;
        let best = tl
            .samples
            .iter()
            .min_by(|a, b| {
                (a.t_min - t_hover)
                    .abs()
                    .total_cmp(&(b.t_min - t_hover).abs())
            })
            .unwrap_or(&tl.samples[0]);

        let cx = x_of(best.t_min);
        painter.line_segment(
            [pos2(cx, plot.top()), pos2(cx, plot.bottom())],
            Stroke::new(1.0, tk.text_weak),
        );

        let markers = [
            (y_of(best.alt_m, alt_lo, alt_hi), tk.accent),
            (y_of(best.v_term_v, v_lo, v_hi), tk.success),
            (y_of(best.current_a, i_lo, i_hi), tk.warning),
            (y_of(best.winding_temp_c, temp_lo, temp_hi), tk.danger),
        ];
        for (my, col) in markers {
            painter.circle_filled(pos2(cx, my), 3.5, col);
            painter.circle_stroke(pos2(cx, my), 3.5, Stroke::new(1.0, tk.viewport_bg));
        }

        let leg_kind = res
            .legs
            .get(best.leg_idx)
            .map_or(LegKind::Cruise, |l| l.kind);
        let card_w = 186.0_f32.min(plot.width() - 12.0).max(120.0);
        let card_h = 92.0_f32;
        let card_x = if cx + 10.0 + card_w <= plot.right() {
            cx + 10.0
        } else {
            (cx - 10.0 - card_w).max(plot.left() + 2.0)
        };
        let card_y = (plot.top() + 6.0).min(plot.bottom() - card_h - 4.0);
        let card = Rect::from_min_size(pos2(card_x, card_y), vec2(card_w, card_h));

        painter.rect_filled(card, theme::corner(theme::radius::S), tk.surface);
        painter.rect_stroke(
            card,
            theme::corner(theme::radius::S),
            Stroke::new(1.0, tk.border_strong),
            StrokeKind::Inside,
        );

        let tx = card.left() + 8.0;
        let mut ty = card.top() + 6.0;
        let line_h = 15.5_f32;
        painter.text(
            pos2(tx, ty),
            Align2::LEFT_TOP,
            format!(
                "t {} min · #{} {}",
                fmt(best.t_min, 2),
                best.leg_idx + 1,
                kind_label(leg_kind)
            ),
            small.clone(),
            tk.text,
        );
        ty += line_h + 2.0;

        let rows = [
            (tk.accent, format!("Alt: {} m", fmt(best.alt_m, 1))),
            (
                tk.success,
                format!(
                    "V_term: {} V  (SoC {}%)",
                    fmt(best.v_term_v, 2),
                    fmt(best.soc_pct, 0)
                ),
            ),
            (tk.warning, format!("I: {} A", fmt(best.current_a, 1))),
            (
                tk.danger,
                format!("T_wind: {} °C", fmt(best.winding_temp_c, 1)),
            ),
        ];
        for (col, text) in rows {
            painter.circle_filled(pos2(tx + 3.0, ty + 6.0), 2.5, col);
            painter.text(
                pos2(tx + 10.0, ty),
                Align2::LEFT_TOP,
                text,
                small.clone(),
                tk.text,
            );
            ty += line_h;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};

    #[test]
    fn sync_leg_defaults_updates_unedited_fields_and_preserves_custom() {
        let mut p = Project::default();
        p.set_drone_type(DroneType::FixedWingConventional);
        let m = evaluate(&p, &Library::embedded());
        let veh = Vehicle::from_model(&p, &m);
        let mut legs = default_legs(&veh);
        // İlk seyir bacağı varsayılan hızı kullanır; ikinciye özel hız verelim.
        legs[3].airspeed_ms = veh.v_cruise + 5.0;
        let old_v = veh.v_cruise;
        let old_pay = veh.payload_kg;
        sync_leg_defaults(&mut legs, old_v, old_v + 3.0, old_pay, old_pay + 0.5);
        assert!((legs[0].airspeed_ms - (old_v + 3.0)).abs() < 1e-9);
        assert!((legs[1].airspeed_ms - (old_v + 3.0)).abs() < 1e-9);
        assert!((legs[3].airspeed_ms - (old_v + 5.0)).abs() < 1e-9);
        assert!((legs[2].drop_kg - (old_pay + 0.5)).abs() < 1e-9);
    }

    #[test]
    fn mission_timeline_produces_finite_monotonic_samples_for_default_legs() {
        let lib = Library::embedded();
        for dt in [
            DroneType::Multirotor,
            DroneType::FixedWingConventional,
            DroneType::VtolQuadplane,
        ] {
            let mut p = Project::default();
            p.set_drone_type(dt);
            let m = evaluate(&p, &lib);
            let veh = Vehicle::from_model(&p, &m);
            let legs = default_legs(&veh);
            let env = Env::default();
            let res = simulate(&veh, &env, &legs, 0.0);
            let tl = build_mission_timeline(&res, &legs, &env, &p, &m);

            assert!(tl.samples.len() >= 2, "{dt:?}: expected timeline samples");
            assert!(
                tl.total_min.is_finite() && tl.total_min > 0.0,
                "{dt:?}: total_min={}",
                tl.total_min
            );
            let expected_spans = res.legs.iter().filter(|l| l.time_s > 0.0).count();
            assert_eq!(tl.spans.len(), expected_spans, "{dt:?}: leg span count");

            let mut max_alt = 0.0_f64;
            for s in &tl.samples {
                assert!(
                    s.t_min.is_finite()
                        && s.alt_m.is_finite()
                        && s.v_term_v.is_finite()
                        && s.current_a.is_finite()
                        && s.winding_temp_c.is_finite()
                        && s.soc_pct.is_finite(),
                    "{dt:?}: non-finite sample {s:?}"
                );
                assert!(s.alt_m >= 0.0, "{dt:?}: negative alt {}", s.alt_m);
                assert!(
                    s.v_term_v > 0.0,
                    "{dt:?}: non-positive V_term {}",
                    s.v_term_v
                );
                assert!(
                    s.current_a >= 0.0,
                    "{dt:?}: negative current {}",
                    s.current_a
                );
                assert!(
                    (0.0..=100.0).contains(&s.soc_pct),
                    "{dt:?}: SoC out of range {}",
                    s.soc_pct
                );
                max_alt = max_alt.max(s.alt_m);
            }
            assert!(max_alt > 0.0, "{dt:?}: climb should raise altitude");
            assert!(
                tl.samples.last().unwrap().alt_m.abs() < 1e-9,
                "{dt:?}: landing should return to ground"
            );

            for w in tl.samples.windows(2) {
                assert!(
                    w[1].t_min >= w[0].t_min,
                    "{dt:?}: time not monotonic: {} -> {}",
                    w[0].t_min,
                    w[1].t_min
                );
                assert!(
                    w[1].soc_pct <= w[0].soc_pct + 1e-9,
                    "{dt:?}: SoC increased: {} -> {}",
                    w[0].soc_pct,
                    w[1].soc_pct
                );
            }
            assert!(
                tl.samples.last().unwrap().t_min > tl.samples.first().unwrap().t_min,
                "{dt:?}: timeline duration should advance"
            );
        }
    }
}
