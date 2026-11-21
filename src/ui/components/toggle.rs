// SPDX-License-Identifier: AGPL-3.0-or-later
//! Bölmeli seçici (segmented control), aç/kapa çipi ve araç çubuğu düğmesi.
use crate::ui::theme::{self, font, radius};
use egui::{Response, RichText, Ui};

/// Yan yana seçenekler; seçili olan vurgulu. Değişiklik olduysa `true`.
pub fn segmented<T: Copy + PartialEq>(
    ui: &mut Ui,
    current: &mut T,
    options: &[(T, &str, &str)],
) -> bool {
    let tk = theme::tokens(ui);
    let mut changed = false;
    let track_fill = if tk.dark { tk.extreme } else { tk.surface_alt };
    egui::Frame::new()
        .fill(track_fill)
        .stroke(egui::Stroke::new(1.0, tk.border))
        .corner_radius(theme::corner(radius::L))
        .inner_margin(egui::Margin::same(3))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 2.0;
                for (v, label, tip) in options {
                    let sel = *current == *v;
                    let text = if sel {
                        RichText::new(*label)
                            .size(font::BODY - 0.5)
                            .strong()
                            .color(tk.on_accent)
                    } else {
                        RichText::new(*label)
                            .size(font::BODY - 0.5)
                            .color(tk.text_weak)
                    };
                    let mut b = egui::Button::new(text)
                        .corner_radius(theme::corner(radius::M))
                        .frame_when_inactive(sel);
                    if sel {
                        b = b
                            .fill(tk.accent_fill)
                            .stroke(egui::Stroke::new(1.0, tk.accent));
                    }
                    let mut r = ui.add(b).on_hover_cursor(egui::CursorIcon::PointingHand);
                    if !tip.is_empty() {
                        r = r.on_hover_text(*tip);
                    }
                    if r.clicked() && !sel {
                        *current = *v;
                        changed = true;
                    }
                }
            });
        });
    changed
}

/// Aç/kapa çipi (ör. "Ağırlık merkezi", "Pervane").
pub fn toggle_chip(ui: &mut Ui, on: &mut bool, label: &str, tip: &str) -> Response {
    let tk = theme::tokens(ui);
    let text = if *on {
        RichText::new(label)
            .size(font::BODY - 0.5)
            .strong()
            .color(tk.accent)
    } else {
        RichText::new(label)
            .size(font::BODY - 0.5)
            .color(tk.text_weak)
    };
    let mut b = egui::Button::new(text).corner_radius(theme::corner(radius::L));
    b = if *on {
        b.fill(tk.accent_soft)
            .stroke(egui::Stroke::new(1.0, tk.accent))
    } else {
        b.fill(tk.surface).stroke(egui::Stroke::new(1.0, tk.border))
    };
    let mut r = ui.add(b).on_hover_cursor(egui::CursorIcon::PointingHand);
    if r.clicked() {
        *on = !*on;
        r.mark_changed();
    }
    if !tip.is_empty() {
        r = r.on_hover_text(tip);
    }
    r
}

/// Sade araç çubuğu düğmesi.
pub fn tool_button(ui: &mut Ui, label: &str, tip: &str) -> Response {
    let tk = theme::tokens(ui);
    let r = ui
        .add(
            egui::Button::new(RichText::new(label).size(font::BODY - 0.5).color(tk.text))
                .fill(tk.surface)
                .stroke(egui::Stroke::new(1.0, tk.border))
                .corner_radius(theme::corner(radius::S)),
        )
        .on_hover_cursor(egui::CursorIcon::PointingHand);
    if tip.is_empty() {
        r
    } else {
        r.on_hover_text(tip)
    }
}

/// Vurgulu birincil eylem düğmesi (ör. "İleri").
pub fn primary_button(ui: &mut Ui, label: &str, enabled: bool) -> Response {
    let tk = theme::tokens(ui);
    let b = egui::Button::new(RichText::new(label).strong().color(if enabled {
        tk.on_accent
    } else {
        tk.text_weak
    }))
    .fill(if enabled {
        tk.accent_fill
    } else {
        tk.surface_alt
    })
    .stroke(egui::Stroke::new(
        1.0,
        if enabled { tk.accent } else { tk.border },
    ))
    .corner_radius(theme::corner(radius::S))
    .min_size(egui::vec2(88.0, 28.0));
    let r = ui.add_enabled(enabled, b);
    if enabled {
        r.on_hover_cursor(egui::CursorIcon::PointingHand)
    } else {
        r
    }
}
