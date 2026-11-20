// SPDX-License-Identifier: AGPL-3.0-or-later
//! Textbook-style formula rendering on top of egui.
//!
//! Formulas are written in the small markup of [`crate::formulas::markup`], laid out into boxes
//! measured with egui text galleys, and painted with the egui painter: fraction bars, radical
//! signs and tall brackets are drawn as lines, everything else is text. Sizes are in points, so
//! the UI zoom applies automatically; colours come from the caller (theme tokens).

mod layout;

#[cfg(test)]
mod tests;

use crate::formulas::markup::{self, Row};
use egui::{Color32, Response, Sense, Ui, Vec2};

pub use layout::MathBox;

/// Base font size and colours of a rendered formula.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MathStyle {
    /// Font size of the main line in points.
    pub size: f32,
    /// Colour of symbolic formula rows.
    pub color: Color32,
    /// Colour of numeric substitution rows.
    pub sub_color: Color32,
}

/// Smallest scale applied to make a wide formula fit before falling back to scrolling.
const MIN_FIT_SCALE: f32 = 0.72;

/// Lays out rows (without painting); `None` only when the layout produced non-finite sizes.
pub fn layout_rows(ctx: &egui::Context, rows: &[Row], style: &MathStyle) -> Option<MathBox> {
    let b = ctx.fonts_mut(|fonts| layout::rows(fonts, rows, style));
    b.is_finite().then_some(b)
}

/// Paints rows at the cursor, shrinking slightly or scrolling horizontally when too wide.
pub fn show_rows(ui: &mut Ui, rows: &[Row], style: &MathStyle) -> Option<Response> {
    let mut b = layout_rows(ui.ctx(), rows, style)?;
    let avail = ui.available_width().max(1.0);
    if b.width() > avail {
        let scale = (avail / b.width()).max(MIN_FIT_SCALE);
        let small = MathStyle {
            size: style.size * scale,
            ..*style
        };
        b = layout_rows(ui.ctx(), rows, &small)?;
    }
    if b.width() > avail {
        let id = ui.next_auto_id();
        let out = egui::ScrollArea::horizontal()
            .id_salt(id)
            .show(ui, |ui| paint_box(ui, &b));
        Some(out.inner)
    } else {
        Some(paint_box(ui, &b))
    }
}

fn paint_box(ui: &mut Ui, b: &MathBox) -> Response {
    let size = Vec2::new(b.width(), b.height());
    let (rect, response) = ui.allocate_exact_size(size, Sense::hover());
    if ui.is_rect_visible(rect) {
        b.paint(ui.painter(), rect.min);
    }
    response
}

fn fallback(ui: &mut Ui, text: &str, style: &MathStyle) -> Response {
    ui.add(
        egui::Label::new(
            egui::RichText::new(text)
                .monospace()
                .strong()
                .size(style.size)
                .color(style.color),
        )
        .wrap(),
    )
}

/// Shows a formula; when the markup does not parse, `plain` is shown as text instead.
pub fn show_formula(ui: &mut Ui, tex: &str, plain: &str, style: &MathStyle) -> Response {
    match markup::equation_rows(tex) {
        Ok(rows) => match show_rows(ui, &rows, style) {
            Some(r) => r,
            None => fallback(ui, plain, style),
        },
        Err(_) => fallback(ui, plain, style),
    }
}

/// Shows a formula followed by its numeric substitution as aligned `= ... = result` rows.
/// When either markup does not parse, both are shown as plain text.
pub fn show_derivation(
    ui: &mut Ui,
    tex: &str,
    plain: &str,
    substitution: &str,
    style: &MathStyle,
) -> Response {
    if let Ok(rows) = markup::derivation(tex, substitution) {
        if let Some(r) = show_rows(ui, &rows, style) {
            return r;
        }
    }
    let r = fallback(ui, plain, style);
    let sub = MathStyle {
        color: style.sub_color,
        ..*style
    };
    fallback(ui, &markup::plain_of(substitution), &sub).union(r)
}
