// SPDX-License-Identifier: AGPL-3.0-or-later
//! Adım 9 / Sekme 9: Yapı: yük, malzeme ve kiriş girdileri sol panel, eğilme dayanımı
//! sonuçları sağ panel. Alanlar, aralıklar ve ondalıklar eski `fld` satırlarıyla birebir aynıdır.
use super::components::{NumberInput, Status, number_row, section::section_header};
use super::step_ui::{self, CardExt, card, cards};
use super::theme::{self, font, space};
use super::widgets::*;
use crate::calc::Model;
use crate::i18n::{t, tf};
use crate::project::Project;
use egui::{RichText, Ui};
use egui_plot::{Legend, Line, LineStyle, Plot, PlotBounds, PlotPoints, VLine};

/// Yaygın karbon boru ölçüleri: (dış, iç) mm
const TUBES: [(f64, f64); 7] = [
    (8.0, 6.0),
    (10.0, 8.0),
    (10.0, 9.0),
    (12.0, 10.0),
    (12.0, 11.0),
    (14.0, 12.0),
    (16.0, 14.0),
];

/// Sol panel: yük/malzeme ve kanat kirişi girdileri.
pub fn inputs(ui: &mut Ui, p: &mut Project, _m: &Model) {
    section_header(ui, t("struct.section_load_material"));
    number_row(
        ui,
        NumberInput::new(t("struct.input.n_limit"), &mut p.n_limit)
            .unit("g")
            .range(1.5, 8.0)
            .decimals(2)
            .help(t("struct.input.n_limit.desc")),
    );
    number_row(
        ui,
        NumberInput::new(t("struct.input.fs"), &mut p.fs)
            .unit("×")
            .range(1.0, 3.0)
            .decimals(2)
            .help(t("struct.input.fs.desc")),
    );
    number_row(
        ui,
        NumberInput::new(t("struct.input.sigma_allow"), &mut p.sigma_allow)
            .scale(1e-6)
            .unit("MPa")
            .range(100.0, 1500.0)
            .decimals(0)
            .help(t("struct.input.sigma_allow.desc")),
    );

    section_header(ui, t("struct.section_spar"));
    step_ui::info_box(
        ui,
        "spar_guide",
        t("struct.spar_guide_heading"),
        &[t("struct.spar_guide_text")],
    );
    let cur = format!("{:.0} × {:.0} mm", p.d_spar_o * 1000.0, p.d_spar_i * 1000.0);
    step_ui::field_label(ui, t("struct.preset_size_label"), "");
    egui::ComboBox::from_id_salt("struct_tube_preset")
        .selected_text(cur)
        .width((ui.available_width() - 8.0).max(40.0))
        .show_ui(ui, |ui| {
            for (o, i) in TUBES {
                let lbl = tf(
                    "struct.tube_format",
                    &[format!("{o:.0}"), format!("{i:.0}")],
                );
                if ui.selectable_label(false, lbl).clicked() {
                    p.d_spar_o = o / 1000.0;
                    p.d_spar_i = i / 1000.0;
                }
            }
        });
    number_row(
        ui,
        NumberInput::new(t("struct.input.d_spar_o"), &mut p.d_spar_o)
            .scale(1000.0)
            .unit("mm")
            .range(4.0, 30.0)
            .decimals(1)
            .help(t("struct.input.d_spar_o.desc")),
    );
    number_row(
        ui,
        NumberInput::new(t("struct.input.d_spar_i"), &mut p.d_spar_i)
            .scale(1000.0)
            .unit("mm")
            .range(0.0, 28.0)
            .decimals(1)
            .help(t("struct.input.d_spar_i.desc")),
    );
    if p.d_spar_i >= p.d_spar_o {
        step_ui::status_text(ui, Status::Err, t("struct.id_lt_od_err"));
    }
}

/// Sağ panel: eğilme ve dayanım sonuçları.
pub fn results(ui: &mut Ui, _p: &mut Project, m: &Model) {
    section_header(ui, t("struct.section_bending_strength"));
    let s = &m.st;
    cards(
        ui,
        &[
            card(
                t("struct.out.n_ult"),
                fmt(s.n_ult, 2),
                "g",
                t("struct.out.n_ult.desc"),
            ),
            card(
                t("struct.out.m_b_limit"),
                fmt(s.m_b_limit, 1),
                "N·m",
                t("struct.out.m_b_limit.desc"),
            ),
            card(
                t("struct.out.m_b_ult"),
                fmt(s.m_b_ult, 1),
                "N·m",
                t("struct.out.m_b_ult.desc"),
            ),
            card(
                t("struct.out.i_spar"),
                fmt_sci(s.i_spar, 3),
                "m⁴",
                t("struct.out.i_spar.desc"),
            ),
            card(
                t("struct.out.z_spar"),
                fmt_sci(s.z_spar, 3),
                "m³",
                t("struct.out.z_spar.desc"),
            ),
            card(
                t("struct.out.sigma_max"),
                fmt(s.sigma_max / 1e6, 0),
                "MPa",
                t("struct.out.sigma_max.desc"),
            ),
            card(
                t("struct.out.ms"),
                fmt(s.ms, 2),
                "",
                t("struct.out.ms.desc"),
            )
            .d(t("struct.out.ms_req"))
            .s(step_ui::tri(s.ms, 0.2, 0.0)),
        ],
    );

    if m.envelope.valid {
        flight_envelope_section(ui, m);
    }
}

/// V-n uçuş zarfı (manevra + Pratt sağanak) ve Schrenk açıklık yük/moment grafikleri.
fn flight_envelope_section(ui: &mut Ui, m: &Model) {
    let env = &m.envelope;
    let tk = theme::tokens(ui);

    ui.add_space(space::M);
    section_header(ui, t("struct.section_flight_envelope"));

    // Özet şerit
    ui.label(
        RichText::new(tf(
            "struct.env.summary_fmt",
            &[
                fmt(env.v_stall_1g, 1),
                fmt(env.v_a, 1),
                fmt(env.v_cr, 1),
                fmt(env.v_ne, 1),
                fmt(env.n_pos, 1),
                fmt(env.n_neg, 1),
                fmt(env.n_ult_pos, 1),
                fmt(env.n_ult_neg, 1),
            ],
        ))
        .size(font::CAPTION)
        .color(tk.text_weak),
    );
    ui.add_space(space::XS);

    egui::CollapsingHeader::new(t("struct.env.vn_title"))
        .id_salt("struct_vn_envelope_plot")
        .default_open(true)
        .show(ui, |ui| {
            let x_hi = (env.v_ne * 1.15).max(10.0);
            let gust_max = env
                .gust_fps_pos
                .iter()
                .map(|p| p[1])
                .fold(env.n_ult_pos, f64::max);
            let gust_min = env
                .gust_fps_neg
                .iter()
                .map(|p| p[1])
                .fold(env.n_ult_neg, f64::min);
            let y_hi = (gust_max * 1.12).max(env.n_ult_pos + 0.5);
            let y_lo = (gust_min * 1.12).min(env.n_ult_neg - 0.5);

            let v_neg_end = env.neg_stall_curve.last().map(|p| p[0]).unwrap_or(env.v_a);
            let limit_box = vec![
                [env.v_a, env.n_pos],
                [env.v_ne, env.n_pos],
                [env.v_ne, env.n_neg],
                [v_neg_end, env.n_neg],
            ];
            let ult_pos = vec![[0.0, env.n_ult_pos], [env.v_ne, env.n_ult_pos]];
            let ult_neg = vec![[0.0, env.n_ult_neg], [env.v_ne, env.n_ult_neg]];

            Plot::new("struct_vn_plot")
                .height(210.0)
                .x_axis_label("V [m/s]")
                .y_axis_label("n [g]")
                .legend(Legend::default())
                .allow_zoom(false)
                .allow_drag(false)
                .allow_scroll(false)
                .show(ui, |pu| {
                    pu.set_plot_bounds(PlotBounds::from_min_max([0.0, y_lo], [x_hi, y_hi]));
                    pu.line(
                        Line::new(
                            t("struct.env.pos_stall"),
                            PlotPoints::from(env.pos_stall_curve.clone()),
                        )
                        .color(tk.accent)
                        .width(2.0),
                    );
                    pu.line(
                        Line::new(
                            t("struct.env.neg_stall"),
                            PlotPoints::from(env.neg_stall_curve.clone()),
                        )
                        .color(tk.accent.gamma_multiply(0.75))
                        .width(1.6),
                    );
                    pu.line(
                        Line::new(t("struct.env.limit_box"), PlotPoints::from(limit_box))
                            .color(tk.success)
                            .width(2.0),
                    );
                    pu.line(
                        Line::new(t("struct.env.ult_limit"), PlotPoints::from(ult_pos))
                            .color(tk.danger)
                            .style(LineStyle::Dashed { length: 6.0 })
                            .width(1.4),
                    );
                    pu.line(
                        Line::new("", PlotPoints::from(ult_neg))
                            .color(tk.danger)
                            .style(LineStyle::Dashed { length: 6.0 })
                            .width(1.4),
                    );
                    pu.line(
                        Line::new(
                            t("struct.env.gust_pos"),
                            PlotPoints::from(env.gust_fps_pos.clone()),
                        )
                        .color(tk.warning)
                        .style(LineStyle::Dashed { length: 4.0 })
                        .width(1.5),
                    );
                    pu.line(
                        Line::new(
                            t("struct.env.gust_neg"),
                            PlotPoints::from(env.gust_fps_neg.clone()),
                        )
                        .color(tk.warning.gamma_multiply(0.8))
                        .style(LineStyle::Dashed { length: 4.0 })
                        .width(1.5),
                    );
                    pu.vline(
                        VLine::new("V_stall", env.v_stall_1g)
                            .color(tk.text_weak)
                            .style(LineStyle::Dotted { spacing: 4.0 })
                            .width(1.2),
                    );
                    pu.vline(
                        VLine::new("V_A", env.v_a)
                            .color(tk.info)
                            .style(LineStyle::Dotted { spacing: 4.0 })
                            .width(1.2),
                    );
                    pu.vline(
                        VLine::new("V_cr", env.v_cr)
                            .color(tk.success)
                            .style(LineStyle::Dotted { spacing: 4.0 })
                            .width(1.2),
                    );
                    pu.vline(
                        VLine::new("V_NE", env.v_ne)
                            .color(tk.danger)
                            .style(LineStyle::Dotted { spacing: 4.0 })
                            .width(1.4),
                    );
                });
        });

    if !env.span_stations.is_empty() {
        egui::CollapsingHeader::new(t("struct.env.span_title"))
            .id_salt("struct_schrenk_span_plot")
            .default_open(false)
            .show(ui, |ui| {
                let bending_pts: Vec<[f64; 2]> = env
                    .span_stations
                    .iter()
                    .map(|st| [st.y_frac, st.bending_nm])
                    .collect();
                let lift_pts: Vec<[f64; 2]> = env
                    .span_stations
                    .iter()
                    .map(|st| [st.y_frac, st.lift_per_m])
                    .collect();
                let y_hi = bending_pts
                    .iter()
                    .chain(lift_pts.iter())
                    .map(|p| p[1])
                    .filter(|v| v.is_finite())
                    .fold(1.0_f64, f64::max)
                    * 1.1;

                Plot::new("struct_span_plot")
                    .height(170.0)
                    .x_axis_label("y / (b/2)")
                    .y_axis_label("N·m  /  N/m")
                    .legend(Legend::default())
                    .allow_zoom(false)
                    .allow_drag(false)
                    .allow_scroll(false)
                    .show(ui, |pu| {
                        pu.set_plot_bounds(PlotBounds::from_min_max([0.0, 0.0], [1.0, y_hi]));
                        pu.line(
                            Line::new(t("struct.env.bending_curve"), PlotPoints::from(bending_pts))
                                .color(tk.danger)
                                .width(2.0),
                        );
                        pu.line(
                            Line::new(t("struct.env.lift_curve"), PlotPoints::from(lift_pts))
                                .color(tk.info)
                                .width(1.8),
                        );
                    });
            });
    }
}

/// Girdiler + sonuçlar alt alta (başsız testler için).
pub fn show(ui: &mut Ui, p: &mut Project, m: &Model, _lib: &crate::calc::Library) {
    inputs(ui, p, m);
    results(ui, p, m);
}
