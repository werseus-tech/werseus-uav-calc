// SPDX-License-Identifier: AGPL-3.0-or-later
//! Shared UI widgets for measurement-based calibration confirmation, status, and prediction diff.

use super::components::{self, Status};
use super::theme::{self, space};
use super::widgets::{fmt, section};
use crate::calibration::{AppliedCalibration, PredictionComparison};
use crate::i18n::{t, tf};
use egui::{RichText, Ui};

/// Formats optional metric with fixed decimals or `"—"`.
pub fn fmt_opt(val: Option<f64>, dec: usize, unit: &str) -> String {
    match val {
        Some(v) if v.is_finite() => {
            if unit.is_empty() {
                fmt(v, dec)
            } else {
                format!("{} {unit}", fmt(v, dec))
            }
        }
        _ => "—".to_string(),
    }
}

/// Formats calibration source summary for banners and tooltips.
pub fn source_summary(cal: &AppliedCalibration) -> String {
    let mut parts = Vec::new();
    if let Some(s) = &cal.thrust_stand_source {
        parts.push(tf("cal.source_thrust_fmt", &[&s.file_name, &s.date_utc]));
    }
    if let Some(s) = &cal.flight_log_source {
        parts.push(tf("cal.source_flight_fmt", &[&s.file_name, &s.date_utc]));
    }
    parts.join(" · ")
}

/// Shows the active calibration banner and an optional reset button (`on_reset` returns true).
pub fn active_banner(ui: &mut Ui, cal: &AppliedCalibration, allow_reset: bool) -> bool {
    if !cal.is_active() {
        return false;
    }
    let summary = source_summary(cal);
    let msg = tf("cal.active_banner", &[&summary]);
    components::banner(ui, Status::Ok, &msg);
    if allow_reset {
        ui.add_space(space::XS);
        if ui.button(t("cal.btn_reset")).clicked() {
            return true;
        }
    }
    false
}

/// Warns when the suggested factors rest on a poor fit or were limited to plausible ranges.
pub fn quality_warnings(ui: &mut Ui, poor: bool, clamped: bool) {
    if poor {
        components::banner(ui, Status::Warn, t("cal.poor_fit"));
    }
    if clamped {
        components::banner(ui, Status::Warn, t("cal.clamped"));
    }
}

/// Renders the before/after table of the four key predictions (`endurance`, `cruise power`,
/// `hover throttle`, `max thrust`).
pub fn predictions_table(ui: &mut Ui, id: &str, cmp: &PredictionComparison) {
    ui.label(RichText::new(t("cal.pred_title")).strong());
    egui::Grid::new(id)
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            for h in ["cal.col_metric", "cal.col_before", "cal.col_after"] {
                ui.label(RichText::new(t(h)).strong());
            }
            ui.end_row();

            let rows = [
                (
                    t("cal.metric_endurance"),
                    fmt_opt(cmp.before.endurance_min, 1, t("ui.unit.min")),
                    fmt_opt(cmp.after.endurance_min, 1, t("ui.unit.min")),
                ),
                (
                    t("cal.metric_cruise_power"),
                    fmt_opt(cmp.before.cruise_power_w, 1, "W"),
                    fmt_opt(cmp.after.cruise_power_w, 1, "W"),
                ),
                (
                    t("cal.metric_hover_throttle"),
                    fmt_opt(cmp.before.hover_throttle_pct, 1, "%"),
                    fmt_opt(cmp.after.hover_throttle_pct, 1, "%"),
                ),
                (
                    t("cal.metric_max_thrust"),
                    fmt_opt(cmp.before.max_thrust_n, 2, "N"),
                    fmt_opt(cmp.after.max_thrust_n, 2, "N"),
                ),
            ];
            for (label, before, after) in rows {
                ui.label(label);
                ui.label(before);
                ui.label(RichText::new(after).strong());
                ui.end_row();
            }
        });
}

/// Outcome of the modal calibration confirmation dialog.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfirmOutcome {
    None,
    Confirmed,
    Cancelled,
}

/// Draws a modal confirmation dialog showing proposed factors and before/after key predictions.
pub fn confirm_dialog(
    ctx: &egui::Context,
    id: &str,
    file_name: &str,
    factors: &[(String, String)],
    cmp: &PredictionComparison,
) -> ConfirmOutcome {
    let mut outcome = ConfirmOutcome::None;
    let tk = theme::tokens_ctx(ctx);
    egui::Window::new(t("cal.confirm_title"))
        .id(egui::Id::unique(id))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .default_width(460.0)
        .show(ctx, |ui| {
            ui.label(tf("cal.confirm_msg", &[file_name]));
            ui.add_space(space::XS);
            section(ui, t("cal.factors_title"));
            egui::Grid::new((id, "factors"))
                .num_columns(2)
                .striped(true)
                .show(ui, |ui| {
                    for (k, v) in factors {
                        ui.label(k);
                        ui.label(RichText::new(v).strong().color(tk.accent));
                        ui.end_row();
                    }
                });
            ui.add_space(space::S);
            predictions_table(ui, &format!("{id}_pred"), cmp);
            ui.add_space(space::M);
            ui.horizontal(|ui| {
                if ui
                    .button(RichText::new(t("cal.btn_confirm")).strong())
                    .clicked()
                {
                    outcome = ConfirmOutcome::Confirmed;
                }
                if ui.button(t("cal.btn_cancel")).clicked() {
                    outcome = ConfirmOutcome::Cancelled;
                }
            });
        });
    outcome
}
