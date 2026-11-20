// SPDX-License-Identifier: AGPL-3.0-or-later
//! "Ne en çok etkiler?" penceresi: tek seferde bir girdi ±%10 duyarlılığı ve tornado grafiği.
//! Hesap yalnız "Hesapla" düğmesiyle çalışır (`calc::sensitivity::analyze`); her karede yalnız
//! saklanan sonuç çizilir. Tasarım değişince sonuç "eski" olarak işaretlenir.
use crate::calc::Library;
use crate::calc::sensitivity::{self, SensInput, SensOutput, Sensitivity};
use crate::i18n::{t, tf};
use crate::project::Project;
use crate::ui::theme::{self, font, space};
use egui::RichText;
use egui_plot::{Bar, BarChart, Legend, Plot};

/// Pencere durumu (projeye yazılmaz).
pub struct SensState {
    pub open: bool,
    pub output: SensOutput,
    pub result: Option<Sensitivity>,
    /// Sonucun hesaplandığı tasarımın özeti (proje JSON'unun karması).
    pub result_hash: u64,
}

impl Default for SensState {
    fn default() -> Self {
        Self {
            open: false,
            output: SensOutput::Endurance,
            result: None,
            result_hash: 0,
        }
    }
}

/// Proje JSON'unun karması (sonucun eskiyip eskimediğini anlamak için).
pub fn json_hash(json: &str) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    json.hash(&mut h);
    h.finish()
}

pub fn input_label(i: SensInput) -> &'static str {
    match i {
        SensInput::Battery => t("sens.in.battery"),
        SensInput::Payload => t("sens.in.payload"),
        SensInput::Avionics => t("sens.in.avionics"),
        SensInput::PropulsionMass => t("sens.in.propulsion_mass"),
        SensInput::FuseTailMass => t("sens.in.fuse_tail_mass"),
        SensInput::Span => t("sens.in.span"),
        SensInput::WingArea => t("sens.in.wing_area"),
        SensInput::Cd0 => t("sens.in.cd0"),
        SensInput::PropDiameter => t("sens.in.prop_diameter"),
        SensInput::PropPitch => t("sens.in.prop_pitch"),
        SensInput::PropEfficiency => t("sens.in.prop_efficiency"),
        SensInput::HotelPower => t("sens.in.hotel_power"),
        SensInput::MrFrameMass => t("sens.in.mr_frame_mass"),
        SensInput::MrMotorMass => t("sens.in.mr_motor_mass"),
        SensInput::MrMiscMass => t("sens.in.mr_misc_mass"),
        SensInput::MrPropDiameter => t("sens.in.mr_prop_diameter"),
        SensInput::MrPropPitch => t("sens.in.mr_prop_pitch"),
        SensInput::MrFlatPlate => t("sens.in.mr_flat_plate"),
        SensInput::FigureOfMerit => t("sens.in.figure_of_merit"),
    }
}

pub fn output_label(o: SensOutput) -> &'static str {
    match o {
        SensOutput::Endurance => t("sens.out.endurance"),
        SensOutput::HoverTime => t("sens.out.hover_time"),
        SensOutput::StallSpeed => t("sens.out.stall_speed"),
        SensOutput::Range => t("sens.out.range"),
    }
}

fn unit_label(o: SensOutput) -> &'static str {
    match o.unit() {
        "min" => t("ui.unit.min"),
        u => u,
    }
}

/// Pencereyi çizer. `cur_hash`: mevcut proje JSON'unun karması.
pub fn window(ctx: &egui::Context, st: &mut SensState, p: &Project, lib: &Library, cur_hash: u64) {
    if !st.open {
        return;
    }
    let outputs = SensOutput::for_type(p.drone_type);
    if !outputs.contains(&st.output) {
        st.output = outputs[0];
        st.result = None;
    }
    let mut open = st.open;
    egui::Window::new(t("sens.title"))
        .open(&mut open)
        .default_width(560.0)
        .resizable(true)
        .show(ctx, |ui| {
            let tk = theme::tokens(ui);
            ui.label(RichText::new(t("sens.intro")).size(font::CAPTION));
            ui.add_space(space::XS);
            ui.horizontal_wrapped(|ui| {
                ui.label(t("sens.output_label"));
                for o in &outputs {
                    if ui
                        .selectable_label(st.output == *o, output_label(*o))
                        .clicked()
                        && st.output != *o
                    {
                        st.output = *o;
                        st.result = None;
                    }
                }
                if ui.button(t("sens.run")).clicked() {
                    st.result = sensitivity::analyze(p, lib, st.output, sensitivity::DEFAULT_STEP);
                    st.result_hash = cur_hash;
                }
            });
            ui.separator();
            let Some(r) = &st.result else {
                ui.weak(t("sens.not_run"));
                return;
            };
            if st.result_hash != cur_hash {
                ui.colored_label(tk.warning, t("sens.stale"));
            }
            if r.bars.is_empty() {
                ui.weak(t("sens.no_effect"));
                return;
            }
            let unit = unit_label(r.output);
            ui.label(tf(
                "sens.base_fmt",
                &[
                    output_label(r.output).to_string(),
                    format!("{:.2} {unit}", r.base),
                ],
            ));
            let top = &r.bars[0];
            let better_up = (top.out_high > top.out_low) == r.output.higher_is_better();
            ui.label(
                RichText::new(tf(
                    if better_up {
                        "sens.top_up_fmt"
                    } else {
                        "sens.top_down_fmt"
                    },
                    &[
                        input_label(top.input).to_string(),
                        format!("{:.1}", top.swing() / 2.0 / r.base.abs().max(1e-12) * 100.0),
                    ],
                ))
                .strong(),
            );
            tornado(ui, r, tk);
            ui.add_space(space::XS);
            egui::Grid::new("sens_table")
                .striped(true)
                .num_columns(4)
                .show(ui, |ui| {
                    ui.strong(t("sens.col_input"));
                    ui.strong(format!("−{:.0} %", r.step * 100.0));
                    ui.strong(format!("+{:.0} %", r.step * 100.0));
                    ui.strong(t("sens.col_swing"));
                    ui.end_row();
                    for b in &r.bars {
                        ui.label(input_label(b.input));
                        ui.label(format!("{:.2} ({:+.1} %)", b.out_low, r.pct(b.out_low)));
                        ui.label(format!("{:.2} ({:+.1} %)", b.out_high, r.pct(b.out_high)));
                        ui.label(format!("{:.2} {unit}", b.swing()));
                        ui.end_row();
                    }
                });
            ui.add_space(space::XS);
            ui.label(
                RichText::new(t("sens.note"))
                    .size(font::CAPTION)
                    .color(tk.text_weak),
            );
        });
    st.open = open;
}

/// Yatay tornado grafiği: en etkili girdi en üstte; çubuklar çıktının yüzde değişimi.
fn tornado(ui: &mut egui::Ui, r: &Sensitivity, tk: &theme::Tokens) {
    let n = r.bars.len();
    let y = |i: usize| (n - 1 - i) as f64;
    let low: Vec<Bar> = r
        .bars
        .iter()
        .enumerate()
        .map(|(i, b)| {
            Bar::new(y(i), r.pct(b.out_low))
                .width(0.7)
                .name(input_label(b.input))
        })
        .collect();
    let high: Vec<Bar> = r
        .bars
        .iter()
        .enumerate()
        .map(|(i, b)| {
            Bar::new(y(i), r.pct(b.out_high))
                .width(0.7)
                .name(input_label(b.input))
        })
        .collect();
    let names: Vec<&'static str> = r.bars.iter().rev().map(|b| input_label(b.input)).collect();
    let step = r.step * 100.0;
    Plot::new("sens_tornado")
        .height((24.0 * n as f32).clamp(140.0, 420.0))
        .legend(Legend::default())
        .allow_scroll(false)
        .allow_drag(false)
        .allow_zoom(false)
        .x_axis_label(t("sens.axis_pct"))
        .y_axis_min_width(110.0)
        .y_axis_formatter(move |mark, _| {
            let i = mark.value.round();
            if (mark.value - i).abs() < 1e-6 && i >= 0.0 {
                names
                    .get(i as usize)
                    .map(|s| s.to_string())
                    .unwrap_or_default()
            } else {
                String::new()
            }
        })
        .show(ui, |pu| {
            pu.bar_chart(
                BarChart::new(format!("−{step:.0} %"), low)
                    .horizontal()
                    .color(tk.text_weak),
            );
            pu.bar_chart(
                BarChart::new(format!("+{step:.0} %"), high)
                    .horizontal()
                    .color(tk.accent),
            );
        });
}
