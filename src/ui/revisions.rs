// SPDX-License-Identifier: AGPL-3.0-or-later
//! Project milestones live in the saved project. Previewing a pair never changes the design.
use super::{App, Tab};
use crate::calc::{Library, evaluate};
use crate::competition::compare::{ComparisonRow, compare_designs};
use crate::competition::templates::default_template;
use crate::i18n::{Lang, current_lang, t, tf};
use crate::project::Project;
use egui::scroll_area::ScrollBarVisibility;
use egui::{ComboBox, Grid, Rect, ScrollArea, TextEdit, Ui, Vec2, vec2};
use serde_json::Value;
use std::collections::BTreeSet;

#[derive(Default)]
pub(super) struct RevisionUi {
    pub(super) open: bool,
    name: String,
    note: String,
    a: usize,
    b: Option<usize>,
    notice: Option<&'static str>,
    preview: Option<Preview>,
}

struct Preview {
    key: (usize, Option<usize>, u64, Lang),
    inputs: Vec<(String, String, String)>,
    results: Vec<ComparisonRow>,
}

/// Keep structured inputs readable by showing only the fields that differ.
fn differences(path: &str, a: &Value, b: &Value, rows: &mut Vec<(String, String, String)>) {
    if a == b {
        return;
    }
    // JSON decoding can shift the least significant bits of a decimal.
    // Keep integer differences exact and never round the saved project itself.
    if let (Value::Number(x), Value::Number(y)) = (a, b)
        && x.is_f64()
        && y.is_f64()
        && let (Some(x), Some(y)) = (x.as_f64(), y.as_f64())
        && (x - y).abs() <= 4.0 * f64::EPSILON * x.abs().max(y.abs())
    {
        return;
    }
    match (a, b) {
        (Value::Object(left), Value::Object(right)) => {
            for key in left.keys().chain(right.keys()).collect::<BTreeSet<_>>() {
                let next = if path.is_empty() {
                    key.clone()
                } else {
                    format!("{path}.{key}")
                };
                differences(&next, &a[key], &b[key], rows);
            }
        }
        (Value::Array(left), Value::Array(right)) => {
            for i in 0..left.len().max(right.len()) {
                differences(&format!("{path}[{i}]"), &a[i], &b[i], rows);
            }
        }
        _ => {
            let display = |v: &Value| match v {
                Value::Null => "—".into(),
                Value::String(s) => s.clone(),
                _ => v.to_string(),
            };
            rows.push((path.to_owned(), display(a), display(b)));
        }
    }
}

/// Fit the window inside the space panels leave free, so it never covers the toolbar.
fn placement(area: Rect) -> (Rect, Vec2) {
    let m = 8.0_f32.min(area.width() / 4.0).min(area.height() / 4.0);
    let inner = area.shrink(m);
    (inner, vec2(610.0, 530.0).min(inner.size()))
}

impl RevisionUi {
    fn preview(&mut self, p: &Project, lib: &Library) -> Result<&Preview, String> {
        let key = (self.a, self.b, p.fingerprint(), current_lang());
        if self.preview.as_ref().is_none_or(|old| old.key != key) {
            let a = p.revision_project(self.a)?;
            let mut b = match self.b {
                Some(i) => p.revision_project(i)?,
                None => p.snapshot_design(),
            };
            // Screen preferences and wizard position are not design inputs.
            b.copy_view_fields_from(&a);
            let mut inputs = Vec::new();
            let as_value = |p: &Project| serde_json::to_value(p).map_err(|e| e.to_string());
            differences("", &as_value(&a)?, &as_value(&b)?, &mut inputs);
            let results = compare_designs(
                (&a, &evaluate(&a, lib)),
                (&b, &evaluate(&b, lib)),
                default_template(),
                current_lang(),
            )
            .rows;
            self.preview = Some(Preview {
                key,
                inputs,
                results,
            });
        }
        self.preview.as_ref().ok_or_else(|| "no preview".to_owned())
    }

    fn selector(&mut self, ui: &mut Ui, p: &Project, left: bool) {
        let side = if left { "A" } else { "B" };
        let mut selected = if left { Some(self.a) } else { self.b };
        let label = |i: usize| format!("#{} · {}", i + 1, p.revisions[i].name);
        ui.horizontal_wrapped(|ui| {
            ui.strong(side);
            ComboBox::from_id_salt(("revision", side))
                .width(ui.available_width().clamp(120.0, 210.0))
                .selected_text(
                    selected
                        .map(label)
                        .unwrap_or_else(|| t("revisions.current").into()),
                )
                .show_ui(ui, |ui| {
                    if !left {
                        ui.selectable_value(&mut selected, None, t("revisions.current"));
                    }
                    for i in (0..p.revisions.len()).rev() {
                        ui.selectable_value(&mut selected, Some(i), label(i));
                    }
                });
            if let Some(i) = selected {
                ui.weak(&p.revisions[i].created_utc);
            }
        });
        if let Some(i) = selected {
            let note = &p.revisions[i].note;
            if !note.is_empty() {
                ui.label(note);
            }
        }
        if left {
            self.a = selected.unwrap_or(0);
        } else {
            self.b = selected;
        }
    }

    fn content(&mut self, ui: &mut Ui, p: &mut Project, lib: &Library) -> bool {
        ui.weak(t("revisions.hint"));
        ui.horizontal_wrapped(|ui| {
            ui.add(TextEdit::singleline(&mut self.name).hint_text(t("revisions.name")));
            if ui
                .add_enabled(
                    !self.name.trim().is_empty(),
                    egui::Button::new(t("revisions.add")),
                )
                .clicked()
            {
                self.notice = Some(if p.save_revision(&self.name, &self.note).is_ok() {
                    self.a = p.revisions.len() - 1;
                    self.b = None;
                    self.name.clear();
                    self.note.clear();
                    "revisions.added"
                } else {
                    "revisions.failed"
                });
            }
        });
        ui.add(
            TextEdit::multiline(&mut self.note)
                .desired_rows(2)
                .desired_width(ui.available_width().min(560.0))
                .hint_text(t("revisions.note")),
        );
        if let Some(key) = self.notice {
            ui.label(t(key));
        }
        if p.revisions.is_empty() {
            return false;
        }
        if self.a >= p.revisions.len() || self.b.is_some_and(|i| i >= p.revisions.len()) {
            self.a = p.revisions.len() - 1;
            self.b = None;
        }
        ui.separator();
        self.selector(ui, p, true);
        self.selector(ui, p, false);
        ui.weak(t("revisions.protect"));
        if ui.button(t("revisions.restore")).clicked() {
            let backup = tf("revisions.before", &[format!("#{}", self.a + 1)]);
            if p.restore_revision(self.a, &backup).is_ok() {
                self.b = Some(p.revisions.len() - 1);
                self.notice = Some("revisions.restored");
                return true;
            }
            self.notice = Some("revisions.failed");
        }
        ui.separator();
        if self.b == Some(self.a) {
            ui.weak(t("revisions.same"));
        } else if let Ok(preview) = self.preview(p, lib) {
            preview.draw(ui);
        } else {
            ui.label(t("revisions.invalid"));
        }
        false
    }
}

impl Preview {
    fn draw(&self, ui: &mut Ui) {
        ui.strong(t("revisions.changes"));
        if self.inputs.is_empty() {
            ui.weak(t("revisions.equal"));
        } else {
            Grid::new("revision_inputs")
                .striped(true)
                .max_col_width(260.0)
                .show(ui, |ui| {
                    ui.strong(t("revisions.field"));
                    ui.strong("A");
                    ui.strong("B");
                    ui.end_row();
                    for (field, a, b) in &self.inputs {
                        ui.monospace(field.replace('.', " › "));
                        ui.label(a);
                        ui.label(b);
                        ui.end_row();
                    }
                });
        }
        ui.separator();
        ui.strong(t("revisions.results"));
        Grid::new("revision_results").striped(true).show(ui, |ui| {
            ui.strong(t("competition.col.metric"));
            ui.strong("A");
            ui.strong("B");
            ui.strong("B − A");
            ui.end_row();
            for row in &self.results {
                let label = t(row.label_key);
                if row.unit.is_empty() {
                    ui.label(label);
                } else {
                    ui.label(format!("{label} [{}]", row.unit));
                }
                ui.label(&row.val_a);
                ui.label(&row.val_b);
                ui.label(&row.delta);
                ui.end_row();
            }
        });
    }
}

impl App {
    pub(super) fn show_revisions(&mut self, ctx: &egui::Context) {
        if !self.revisions.open {
            return;
        }
        let mut open = true;
        let mut restored = false;
        let mut area = ctx.content_rect();
        area.min.y += 40.0_f32.min(area.height() * 0.25);
        if let Some(s) = self.shell.panel_rects.status {
            area.max.y = area.max.y.min(s.top()).max(area.min.y + 1.0);
        }
        let (area, size) = placement(area);
        let st = ctx.global_style();
        let frame = egui::Frame::window(&st).fill(st.visuals.window_fill.to_opaque());
        egui::Window::new(t("revisions.title"))
            .id(egui::Id::unique("project_revisions"))
            .frame(frame)
            .fade_in(false)
            .open(&mut open)
            .constrain_to(area)
            .default_pos(area.min)
            .default_size(size)
            .max_size(area.size())
            .show(ctx, |ui| {
                ui.spacing_mut().scroll = egui::style::ScrollStyle::solid();
                ScrollArea::both()
                    .auto_shrink([false, false])
                    .scroll_bar_visibility(ScrollBarVisibility::VisibleWhenNeeded)
                    .show(ui, |ui| {
                        restored = self.revisions.content(ui, &mut self.project, &self.lib);
                    });
            });
        self.revisions.open = open;
        if restored {
            self.history.break_group();
            self.tab = Tab::Mission;
            self.status = t("revisions.restored").into();
            ctx.request_repaint();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::history::design_key;

    #[test]
    fn comparing_saved_and_live_inputs_preserves_project_and_undo_state() {
        let lib = Library::embedded();
        let mut p = Project::default();
        let first = design_key(&p);
        p.save_revision("one", "").unwrap();
        assert_eq!(design_key(&p), first);
        p.name = "second".into();
        p.save_revision("two", "note").unwrap();
        p.name = "active".into();
        let current = p.to_json().unwrap();
        let mut state = RevisionUi::default();
        let preview = state.preview(&p, &lib).unwrap();
        assert!(!preview.results.is_empty());
        assert!(
            preview
                .inputs
                .iter()
                .any(|(k, _, b)| k == "name" && b == "active")
        );
        state.b = Some(1);
        let preview = state.preview(&p, &lib).unwrap();
        assert!(
            preview
                .inputs
                .iter()
                .any(|(k, _, b)| k == "name" && b == "second")
        );
        assert_eq!(current, p.to_json().unwrap());
    }

    #[test]
    fn renaming_an_example_does_not_change_its_coordinates() {
        let mut p = crate::project::load_example("fixed_wing_2kg_1600mm.json").unwrap();
        p.save_revision("one", "").unwrap();
        p.name = "Renamed".to_owned();
        let mut state = RevisionUi::default();
        let preview = state.preview(&p, &Library::embedded()).unwrap();
        assert_eq!(
            preview
                .inputs
                .iter()
                .map(|r| r.0.as_str())
                .collect::<Vec<_>>(),
            ["name"]
        );
    }

    #[test]
    fn nested_fields_include_added_and_removed_items() {
        let a = serde_json::json!({"data":[{"note":"old"}], "keep":1});
        let b = serde_json::json!({"data":[{"note":"new"}, 42], "keep":1});
        let mut rows = vec![];
        differences("", &a, &b, &mut rows);
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[0].0, "data[0].note");
        assert_eq!(rows[1], ("data[1]".into(), "—".into(), "42".into()));
    }

    #[test]
    fn decimal_noise_is_ignored_but_real_and_integer_changes_are_shown() {
        let mut rows = vec![];
        // 0.1 + 0.2 differs from 0.3 only in the last bits.
        differences(
            "",
            &serde_json::json!({"x": 0.1 + 0.2}),
            &serde_json::json!({"x": 0.3}),
            &mut rows,
        );
        assert!(rows.is_empty(), "{rows:?}");
        differences(
            "",
            &serde_json::json!({"x": 1.0, "n": 9_007_199_254_740_993_u64}),
            &serde_json::json!({"x": 1.001, "n": 9_007_199_254_740_992_u64}),
            &mut rows,
        );
        assert_eq!(
            rows.iter().map(|r| r.0.as_str()).collect::<Vec<_>>(),
            ["n", "x"]
        );
        rows.clear();
        differences(
            "",
            &serde_json::json!(0.0),
            &serde_json::json!(1e-300),
            &mut rows,
        );
        assert_eq!(rows.len(), 1);
    }

    #[test]
    fn window_stays_below_toolbar_and_fits_small_screens() {
        let area = Rect::from_min_max(egui::pos2(0.0, 40.0), egui::pos2(360.0, 500.0));
        let (inner, size) = placement(area);
        assert!(inner.top() >= 40.0 && area.contains_rect(inner));
        assert!(size.x <= inner.width() && size.y <= inner.height());
        let big = Rect::from_min_size(egui::pos2(0.0, 40.0), vec2(1920.0, 1000.0));
        assert_eq!(placement(big).1, vec2(610.0, 530.0));
        let tiny = Rect::from_min_size(egui::Pos2::ZERO, vec2(10.0, 10.0));
        assert!(placement(tiny).0.is_positive());
    }
}
