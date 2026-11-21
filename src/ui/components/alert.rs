// SPDX-License-Identifier: AGPL-3.0-or-later
//! Durum rozeti, uyarı şeridi ve tıklanabilir uyarı satırı.
use super::Status;
use crate::calc::Warn;
use crate::ui::theme::{self, font, radius, space};
use egui::{Response, RichText, Sense, Ui};

/// Küçük hap biçimli rozet (yumuşak zemin + ince çerçeve + durum renginde metin).
pub fn badge(ui: &mut Ui, status: Status, text: &str) -> Response {
    let tk = theme::tokens(ui);
    let color = theme::status_color(tk, status);
    let border = if status == Status::Neutral {
        tk.border
    } else {
        color.gamma_multiply(0.45)
    };
    egui::Frame::new()
        .fill(theme::status_soft(tk, status))
        .stroke(egui::Stroke::new(1.0, border))
        .corner_radius(theme::corner(radius::L))
        .inner_margin(egui::Margin::symmetric(8, 2))
        .show(ui, |ui| {
            ui.label(
                RichText::new(text)
                    .size(font::CAPTION)
                    .strong()
                    .color(color),
            );
        })
        .response
}

/// Tam genişlikte, sarılan metinli bilgi/uyarı şeridi (3px durum şeridi + yumuşak zemin).
pub fn banner(ui: &mut Ui, status: Status, text: &str) -> Response {
    let tk = theme::tokens(ui);
    let color = theme::status_color(tk, status);
    let border = if status == Status::Neutral {
        tk.border
    } else {
        color.gamma_multiply(0.35)
    };
    let resp = egui::Frame::new()
        .fill(theme::status_soft(tk, status))
        .stroke(egui::Stroke::new(1.0, border))
        .corner_radius(theme::corner(radius::M))
        .inner_margin(egui::Margin {
            left: 14,
            right: 10,
            top: 8,
            bottom: 8,
        })
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.add(egui::Label::new(RichText::new(text).color(tk.text)).wrap());
        })
        .response;
    let r = resp.rect;
    ui.painter().rect_filled(
        egui::Rect::from_min_max(
            r.left_top() + egui::vec2(1.0, 5.0),
            egui::pos2(r.left() + 4.0, r.bottom() - 5.0),
        ),
        theme::corner(2),
        color,
    );
    resp
}

/// Uyarı listesindeki tek satır: durum noktası + alan adı + metin. Tıklanabilir
/// (çağıran taraf ilgili adıma gider). Üzerine gelince zemin vurgulanır.
pub fn warning_row(ui: &mut Ui, w: &Warn) -> Response {
    let tk = theme::tokens(ui);
    let status = Status::from_sev(w.sev);
    let color = theme::status_color(tk, status);
    let width = ui.available_width();
    let text = w.text();
    let galley = ui.painter().layout(
        text,
        egui::FontId::proportional(font::BODY - 0.5),
        tk.text,
        (width - 28.0).max(40.0),
    );
    let area = w.area_name();
    let mut area_job = egui::text::LayoutJob::single_section(
        area.to_string(),
        egui::TextFormat::simple(egui::FontId::proportional(font::CAPTION), tk.text_weak),
    );
    area_job.wrap.max_width = (width - 28.0).max(40.0);
    area_job.wrap.max_rows = 1;
    area_job.wrap.break_anywhere = true;
    let area_g = ui.painter().layout_job(area_job);
    let area_h = area_g.size().y;
    let h = galley.size().y + area_h + space::S + 4.0;
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(width, h), Sense::click());
    if ui.is_rect_visible(rect) {
        let p = ui.painter();
        if resp.hovered() {
            p.rect_filled(rect, theme::corner(radius::S), tk.surface_alt);
            p.rect_stroke(
                rect,
                theme::corner(radius::S),
                egui::Stroke::new(1.0, tk.border),
                egui::StrokeKind::Inside,
            );
        }
        let dot = egui::pos2(rect.left() + 10.0, rect.top() + 4.0 + area_h * 0.5);
        p.circle_filled(dot, 6.0, color.gamma_multiply(0.22));
        p.circle_filled(dot, 3.6, color);
        p.galley(
            egui::pos2(rect.left() + 22.0, rect.top() + 4.0),
            area_g,
            tk.text_weak,
        );
        p.galley(
            egui::pos2(rect.left() + 22.0, rect.top() + 4.0 + area_h + 2.0),
            galley,
            tk.text,
        );
    }
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}
