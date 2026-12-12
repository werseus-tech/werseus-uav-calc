// SPDX-License-Identifier: AGPL-3.0-or-later
//! Üç panelli kabuk: üst çubuk, sol adım paneli + etkin adımın girdileri, merkezde adım başlığı ve
//! canlı görünüm (3D model / 2D şema / adıma özgü grafik), sağda adımın sonuçları + canlı analiz.
//!
//! Tüm adım ekranları bu düzene taşındı (`ui::steps`). Merkezin altında yalnız başka paketin
//! içeriği (Çıktılar, rüzgâr tüneli) ya da dar pencerede/kapalı panelde gösterilemeyen
//! girdi/sonuçlar için bir çalışma alanı açılır.
//!
//! Durum mimarisi:
//! - Proje verisi ve sihirbaz durumu tek kaynaktır (`Project`); gezinme `nav` üzerinden yapılır.
//! - Kabuğa özgü görünüm durumu (`ShellState`: panel tercihleri, 3D kamera) projeye yazılmaz,
//!   böylece kayıt dosyası ve hesaplar etkilenmez.
//! - Paneller bir "istek" listesi döndürür (`ShellActions`), `App` bunları kare sonunda uygular
//!   (öğretmen penceresi, yapay zekâ isteği, adıma gitme). Bu, eski ekranlardaki kalıbın aynısıdır.
pub mod analysis;
pub mod layout;
pub mod nav;
#[cfg(test)]
mod overflow_tests;
pub mod scorecard;

use super::baseline;
use super::components::{self, StepVisual, step_item, step_item_with_tip};
use super::tabs::Phase;
use super::theme::{self, ThemeChoice, font, radius, space};
use super::viewport3d::{self, ViewportState};
use super::wizard::{self, StepId};
use super::{App, Tab};
use crate::calc::Model;
use crate::i18n::{t, tf};
use crate::project::{DroneType, Project, UiLevel};
use egui::{RichText, Ui};
use layout::ShellPrefs;
use std::collections::BTreeMap;

/// Kabuğun oturumluk görünüm durumu.
pub struct ShellState {
    pub prefs: ShellPrefs,
    pub viewport: ViewportState,
    pub show_info_notes: bool,
    pub show_sandbox: bool,
    pub theme: ThemeChoice,
    /// Sol gezinmedeki fazların açık/kapalı durumu (AppSettings ile kalıcıdır).
    pub nav_phases_open: BTreeMap<String, bool>,
    /// Başsız testlerde ayar dosyasına yazmayı önler.
    pub persist_settings: bool,
    /// Son açılan sekme (fazı otomatik açmak için).
    pub last_tab: Option<Tab>,
    /// Son karede sol/sağ panelin dış dikdörtgeni (taşma testleri ve hata ayıklama için).
    /// `inputs`: adım girdileri alanı (sol panelde ya da sol kapalıysa merkezde).
    pub panel_rects: PanelRects,
}

/// Son karedeki panel dikdörtgenleri (yalnız ölçüm; hesaba/kayda girmez).
#[derive(Clone, Copy, Debug, Default)]
pub struct PanelRects {
    pub left: Option<egui::Rect>,
    pub right: Option<egui::Rect>,
    pub inputs: Option<egui::Rect>,
    /// Çalışma alanı başlığındaki "İleri" düğmesi.
    pub next_button: Option<egui::Rect>,
    /// Çalışma alanı kaydırma görüş alanı.
    pub workspace: Option<egui::Rect>,
    /// Alt durum çubuğu (revizyon penceresi bunun üstünde kalır).
    pub status: Option<egui::Rect>,
    /// Çalışma alanı kaydırması (offset.y, en büyük offset.y); gerçek ScrollAreaOutput'tan.
    #[cfg(test)]
    pub workspace_scroll: Option<(f32, f32)>,
}

impl ShellState {
    pub fn new(theme: ThemeChoice) -> Self {
        Self::with_settings(theme, BTreeMap::new(), false)
    }

    pub fn with_settings(
        theme: ThemeChoice,
        nav_phases_open: BTreeMap<String, bool>,
        persist_settings: bool,
    ) -> Self {
        Self {
            prefs: ShellPrefs::default(),
            viewport: ViewportState::default(),
            show_info_notes: false,
            show_sandbox: false,
            theme,
            nav_phases_open,
            persist_settings,
            last_tab: None,
            panel_rects: PanelRects::default(),
        }
    }

    pub fn phase_open(&self, phase: Phase) -> bool {
        self.nav_phases_open
            .get(phase.key())
            .copied()
            .unwrap_or(true)
    }

    pub fn set_phase_open(&mut self, phase: Phase, open: bool) {
        self.nav_phases_open.insert(phase.key().to_string(), open);
        if self.persist_settings {
            let mut s = crate::i18n::load_settings();
            s.nav_phases_open = self.nav_phases_open.clone();
            crate::i18n::save_settings(&s);
        }
    }
}

/// Bu karede panellerden gelen istekler.
#[derive(Default)]
pub struct ShellActions {
    pub go_to: Option<StepId>,
    pub teach_step: Option<StepId>,
    pub teach_why: Option<crate::teach::ResultMetric>,
    pub fix_warning: Option<String>,
}

impl ShellActions {
    /// Uyarı listesinden/analiz panelinden gelen istekleri ekler (boş olanlar mevcutları ezmez).
    pub fn merge(&mut self, a: analysis::AnalysisActions) {
        if a.go_to.is_some() {
            self.go_to = a.go_to;
        }
        if a.why.is_some() {
            self.teach_why = a.why;
        }
        if a.fix_warning.is_some() {
            self.fix_warning = a.fix_warning;
        }
    }
}

/// Merkezde görünümün altında çalışma alanı gerekiyor mu? (başka paketin içeriği ya da
/// dar pencerede/kapalı panelde gösterilemeyen girdi/sonuçlar)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CenterNeeds {
    pub slot: Option<super::steps::CenterSlot>,
    pub inputs: bool,
    pub results: bool,
}

impl CenterNeeds {
    pub fn any(&self) -> bool {
        self.slot.is_some() || self.inputs || self.results
    }
}

/// Alt şeritteki uçuş süresinin ipucu. Sabit kanatta şerit en uzun süre hızındaki süreyi gösterir;
/// diğer sekmeler seyir hızındakini kıyasladığı için ipucu ikisini de verir.
fn endurance_tip(p: &Project, m: &Model) -> String {
    use super::components::format::{fmt_duration_min, fmt_num};
    if p.drone_type == DroneType::Multirotor {
        return t("ui.strip.endurance_tip_mr").to_string();
    }
    tf(
        "ui.strip.endurance_tip_fw",
        &[
            fmt_num(m.perf_end.v, 1),
            fmt_num(m.perf_cr.v, 1),
            fmt_duration_min(m.perf_cr.endurance_min(), t("ui.unit.h"), t("ui.unit.min")),
        ],
    )
}

/// Proje → Örnekler menüsü: `examples/` klasöründeki her dosya ve menü etiketinin çeviri anahtarı.
pub(crate) const EXAMPLE_PROJECTS: [(&str, &str); 6] = [
    ("fixed_wing_2kg_1600mm.json", "example_fixed_wing_label"),
    ("flying_wing_1200mm.json", "example_flying_wing_label"),
    ("quad_250_x.json", "example_quad_250_label"),
    ("quad_275_x.json", "example_quad_275_label"),
    ("hexa_550_x.json", "example_hexa_550_label"),
    ("vtol_quadplane.json", "example_vtol_label"),
];

/// Etkin sekmenin karşılık geldiği çekirdek adım (varsa).
pub fn active_step(p: &Project, tab: Tab) -> Option<StepId> {
    super::simple_steps::step_for_tab(tab, p.drone_type)
}

/// Fark rozetinin rengi: iyileşme yeşil, kötüleşme kırmızı.
fn trend_color(tk: &theme::Tokens, trend: baseline::Trend) -> egui::Color32 {
    match trend {
        baseline::Trend::Better => tk.success,
        baseline::Trend::Worse => tk.danger,
        baseline::Trend::Same => tk.text_weak,
    }
}

/// Şeritteki bir değerin yanına referansa göre fark rozeti (değişim yoksa çizilmez).
fn delta_badge(
    ui: &mut Ui,
    tk: &theme::Tokens,
    metric: baseline::Metric,
    base: &baseline::KeyMetrics,
    cur: &baseline::KeyMetrics,
) {
    let Some(d) = baseline::delta(metric, base, cur) else {
        return;
    };
    if d.trend == baseline::Trend::Same {
        return;
    }
    ui.label(
        RichText::new(format!(
            "({})",
            baseline::fmt_delta(metric, &d, t("ui.unit.min"))
        ))
        .size(font::CAPTION)
        .color(trend_color(tk, d.trend)),
    )
    .on_hover_text(match d.trend {
        baseline::Trend::Better => t("ui.strip.delta_better_tip"),
        _ => t("ui.strip.delta_worse_tip"),
    });
}

impl App {
    /// Üst çubuk: marka, proje menüsü ve adı, araç türü, mod, dil, tema, öğretmen, YZ, dışa aktar.
    pub(crate) fn shell_top_bar(&mut self, ui: &mut Ui, model: &Model) {
        let tk = theme::tokens(ui);
        let compact = layout::topbar_compact(ui.available_width());
        egui::MenuBar::new().ui(ui, |ui| {
            ui.spacing_mut().item_spacing.x = space::S;
            ui.label(
                RichText::new("WerSeuS")
                    .size(font::SUBHEAD)
                    .strong()
                    .color(tk.accent),
            )
            .on_hover_text("WerSeuS – UAV Calc");
            self.project_menu(ui, model);
            if compact {
                self.more_menu(ui);
            }
            ui.add(
                egui::TextEdit::singleline(&mut self.project.name)
                    .desired_width(if compact { 120.0 } else { 170.0 })
                    .hint_text(t("project_name_label")),
            )
            .on_hover_text(t("project_name_label"));
            if ui
                .button(tf("btn_platform_fmt", &[self.project.drone_type.label()]))
                .on_hover_text(t("menu_change_type"))
                .clicked()
            {
                self.show_type_modal = true;
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = space::S - 2.0;
                // Sağdan sola: panel düğmeleri, dışa aktar, YZ, öğretmen, tema, dil, mod.
                components::toggle_chip(
                    ui,
                    &mut self.shell.prefs.right_open,
                    t("ui.top.analysis"),
                    t("ui.top.analysis_tip"),
                );
                components::toggle_chip(
                    ui,
                    &mut self.shell.prefs.left_open,
                    t("ui.top.steps"),
                    t("ui.top.steps_tip"),
                );
                ui.separator();
                ui.menu_button(t("ui.top.export"), |ui| {
                    if ui.button(t("menu_export_markdown")).clicked() {
                        self.export_report_markdown(model);
                        ui.close();
                    }
                    if ui.button(t("menu_export_excel")).clicked() {
                        self.export_report_excel(model);
                        ui.close();
                    }
                    self.report_pack_menu(ui, model);
                    ui.separator();
                    if ui.button(t("ui.top.export_outputs")).clicked() {
                        let mut tab = self.tab;
                        nav::go_to_step(&mut self.project, &mut tab, model, StepId::Outputs);
                        self.tab = tab;
                        ui.close();
                    }
                });
                ui.menu_button(t("menu_ai"), |ui| {
                    if ui.button(t("menu_ai_panel")).clicked() {
                        self.ai_state.is_panel_open = !self.ai_state.is_panel_open;
                        ui.close();
                    }
                    if ui.button(t("menu_ai_settings")).clicked() {
                        crate::ui::settings_page::set_section(
                            ui.ctx(),
                            crate::ui::settings_page::SettingsSection::Ai,
                        );
                        self.show_settings_modal = true;
                        ui.close();
                    }
                });
                if !compact {
                    if ui.button(t("menu_teacher_mode")).clicked() {
                        self.teacher_state.is_open = true;
                    }
                    self.theme_button(ui);
                    self.lang_menu(ui);
                    if ui.button(t("menu_settings")).clicked() {
                        self.show_settings_modal = true;
                    }
                    self.help_menu(ui);
                }
                ui.separator();
                // Mod seçimi tek açılır menü (üç ayrı düğme yerine).
                let mut level = self.project.ui_level;
                let levels = [
                    (
                        UiLevel::Simple,
                        t("ui.level.simple"),
                        t("ui.level.simple_tip"),
                    ),
                    (
                        UiLevel::Advanced,
                        t("ui.level.advanced"),
                        t("ui.level.advanced_tip"),
                    ),
                    (
                        UiLevel::Expert,
                        t("ui.level.expert"),
                        t("ui.level.expert_tip"),
                    ),
                ];
                let current = levels
                    .iter()
                    .find(|(l, _, _)| *l == level)
                    .map_or("", |(_, name, _)| *name);
                let mut picked = false;
                egui::ComboBox::from_id_salt("ui_level_combo")
                    .selected_text(current)
                    .show_ui(ui, |ui| {
                        for (l, name, tip) in levels {
                            if ui
                                .selectable_value(&mut level, l, name)
                                .on_hover_text(tip)
                                .changed()
                            {
                                picked = true;
                            }
                        }
                    })
                    .response
                    .on_hover_text(t("ui.level.combo_tip"));
                if picked && level != self.project.ui_level {
                    self.project.set_ui_level(level);
                    if !Tab::tabs_for_level(self.project.drone_type, level).contains(&self.tab) {
                        self.tab = Tab::Mission;
                    }
                }
            });
        });
    }

    fn project_menu(&mut self, ui: &mut Ui, model: &Model) {
        ui.menu_button(t("menu_project"), |ui| {
            if ui
                .add_enabled(
                    self.history.can_undo(),
                    egui::Button::new(t("menu_undo")).shortcut_text("Ctrl+Z"),
                )
                .clicked()
            {
                self.pending_undo = true;
                ui.ctx().request_repaint();
                ui.close();
            }
            if ui
                .add_enabled(
                    self.history.can_redo(),
                    egui::Button::new(t("menu_redo")).shortcut_text("Ctrl+Y"),
                )
                .clicked()
            {
                self.pending_redo = true;
                ui.ctx().request_repaint();
                ui.close();
            }
            ui.separator();
            if ui.button(t("menu_new")).clicked() {
                self.new_project();
                ui.close();
            }
            if ui.button(t("menu_change_type")).clicked() {
                self.show_type_modal = true;
                ui.close();
            }
            if ui.button(t("menu_open")).clicked() {
                self.open();
                ui.close();
            }
            if ui.button(t("menu_save")).clicked() {
                self.save(false);
                ui.close();
            }
            if ui.button(t("menu_save_as")).clicked() {
                self.save(true);
                ui.close();
            }
            self.project_files_menu(ui);
            if ui.button(t("revisions.title")).clicked() {
                self.revisions.open = true;
                ui.close();
            }
            ui.separator();
            if ui.button(t("menu_export_markdown")).clicked() {
                self.export_report_markdown(model);
                ui.close();
            }
            if ui.button(t("menu_export_excel")).clicked() {
                self.export_report_excel(model);
                ui.close();
            }
            self.report_pack_menu(ui, model);
            if self.project.ui_level != UiLevel::Simple
                && ui
                    .button(t("menu_sensitivity"))
                    .on_hover_text(t("menu_sensitivity_tip"))
                    .clicked()
            {
                self.sens_state.open = true;
                ui.close();
            }
            ui.menu_button(t("menu_examples"), |ui| {
                for (file, key) in EXAMPLE_PROJECTS {
                    if ui.button(t(key)).clicked() {
                        self.load_example_project(file, t(key));
                        ui.close();
                    }
                }
            });
        });
    }

    /// Dışa aktar → yarışma teknik rapor paketi (şablon seçimi).
    fn report_pack_menu(&mut self, ui: &mut Ui, model: &Model) {
        ui.menu_button(t("menu_report_pack"), |ui| {
            ui.label(RichText::new(t("menu_report_pack_tip")).size(font::CAPTION));
            let lang = crate::i18n::current_lang();
            for tpl in crate::report_pack::ReportTemplate::ALL {
                if ui.button(tpl.label(lang)).clicked() {
                    self.export_report_package(model, tpl);
                    ui.close();
                }
            }
        });
    }

    /// Dar pencerede yardım/ayarlar/öğretmen/tema/dil tek menüde.
    fn more_menu(&mut self, ui: &mut Ui) {
        ui.menu_button(t("ui.top.more"), |ui| {
            if ui.button(t("menu_teacher_mode")).clicked() {
                self.teacher_state.is_open = true;
                ui.close();
            }
            if ui.button(t("menu_settings")).clicked() {
                self.show_settings_modal = true;
                ui.close();
            }
            self.theme_button(ui);
            self.lang_menu(ui);
            self.help_menu(ui);
        });
    }

    fn help_menu(&mut self, ui: &mut Ui) {
        ui.menu_button(t("menu_help"), |ui| {
            if ui.button(t("menu_about")).clicked() {
                self.show_about_modal = true;
                ui.close();
            }
            if ui.button(t("menu_report_bug")).clicked() {
                self.show_feedback_modal = true;
                ui.close();
            }
            ui.separator();
            if ui.button(t("menu_uninstall")).clicked() {
                self.uninstall_categories = crate::footprint::scan_footprint();
                self.uninstall_confirm_text.clear();
                self.uninstall_done_msg = None;
                self.show_uninstall_modal = true;
                ui.close();
            }
        });
    }

    fn lang_menu(&mut self, ui: &mut Ui) {
        let cur = crate::i18n::current_lang();
        let label = match cur {
            crate::i18n::Lang::Tr => "TR",
            crate::i18n::Lang::En => "EN",
        };
        ui.menu_button(label, |ui| {
            if ui
                .selectable_label(cur == crate::i18n::Lang::Tr, "Türkçe (TR)")
                .clicked()
            {
                crate::i18n::set_lang(crate::i18n::Lang::Tr);
                ui.close();
            }
            if ui
                .selectable_label(cur == crate::i18n::Lang::En, "English (EN)")
                .clicked()
            {
                crate::i18n::set_lang(crate::i18n::Lang::En);
                ui.close();
            }
        })
        .response
        .on_hover_text(t("ui.top.lang_tip"));
    }

    fn theme_button(&mut self, ui: &mut Ui) {
        let label = match self.shell.theme {
            ThemeChoice::Dark => t("ui.top.theme_light"),
            ThemeChoice::Light => t("ui.top.theme_dark"),
        };
        if ui
            .button(label)
            .on_hover_text(t("ui.top.theme_tip"))
            .clicked()
        {
            self.shell.theme = self.shell.theme.toggled();
            theme::install(ui.ctx(), self.shell.theme);
            let mut s = crate::i18n::load_settings();
            s.theme = self.shell.theme;
            crate::i18n::save_settings(&s);
        }
    }

    /// Sol panel: fazlara göre gruplanmış sekme listesi + etkin adımın girdileri.
    pub(crate) fn shell_left_panel(
        &mut self,
        ui: &mut Ui,
        model: &Model,
        rail: bool,
        act: &mut ShellActions,
    ) {
        let tk = theme::tokens(ui);
        wizard::sync_wizard_steps(&mut self.project, model);
        let sections = nav::nav_sections(&self.project, model, self.tab);

        if self.shell.last_tab != Some(self.tab) {
            let phase = self.tab.phase();
            if !self.shell.phase_open(phase) {
                self.shell.set_phase_open(phase, true);
                let id = ui.make_persistent_id(("nav_phase", phase.key()));
                if let Some(mut st) = egui::collapsing_header::CollapsingState::load(ui.ctx(), id) {
                    st.set_open(true);
                    st.store(ui.ctx());
                }
            }
            self.shell.last_tab = Some(self.tab);
        }

        if rail {
            ui.add_space(space::S);
            egui::ScrollArea::vertical().show(ui, |ui| {
                for sec in &sections {
                    for e in &sec.entries {
                        let r = step_item(ui, e.number, e.title, e.visual, e.selected, true);
                        if r.clicked() && e.clickable {
                            let mut tab = self.tab;
                            nav::select(&mut self.project, &mut tab, model, e.target);
                            self.tab = tab;
                        }
                    }
                }
            });
            return;
        }

        let screen = super::steps::current_screen(&self.project, self.tab);
        if super::steps::has_inputs(screen) {
            // Girdiler paneli: yalnız bu adımın girdileri, tam yükseklikte (adım listesi merkez
            // başlıktaki açılır kutuda; eskiden girdiler listenin altında kalıp gözden kaçıyordu).
            ui.add_space(space::S);
            ui.label(
                RichText::new(t("ui.left.inputs"))
                    .size(font::CAPTION)
                    .strong()
                    .color(tk.text_weak),
            );
            ui.add_space(space::XS);
            let simple_step = active_step(&self.project, self.tab);
            egui::ScrollArea::vertical()
                .id_salt("left_inputs_scroll")
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    let lib = &self.lib;
                    let p = &mut self.project;
                    let resp = ui.scope(|ui| {
                        super::step_ui::fixed_width(ui, |ui| {
                            super::steps::left_panel(ui, screen, simple_step, p, model, lib);
                        });
                    });
                    self.shell.panel_rects.inputs = Some(resp.response.rect);
                    ui.add_space(space::L);
                });
            let _ = act;
            return;
        }

        ui.add_space(space::S);
        let guided = nav::guided_tabs(&self.project);
        let guided_idx = nav::guided_index(&self.project, self.tab);
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(t("ui.left.title"))
                    .size(font::HEADING)
                    .strong()
                    .color(tk.text),
            );
            if let Some(idx) = guided_idx {
                let total = guided.len().max(1);
                let cur = idx + 1;
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    components::badge(ui, components::Status::Info, &format!("{cur} / {total}"));
                });
            }
        });
        if self.project.ui_level == UiLevel::Simple && !guided.is_empty() {
            let done = sections
                .iter()
                .flat_map(|s| s.entries.iter())
                .filter(|e| e.visual == StepVisual::Done)
                .count();
            let frac = (done as f32 / guided.len() as f32).clamp(0.0, 1.0);
            ui.add(
                egui::ProgressBar::new(frac)
                    .desired_height(4.0)
                    .fill(tk.accent),
            );
        }
        if let Some((_, fix_step, err)) = wizard::first_invalid_step(&self.project, model) {
            ui.add_space(space::XS);
            let step_name = nav::strip_step_prefix(fix_step.title());
            components::banner(
                ui,
                components::Status::Warn,
                &tf("ui.nav.locked_banner_fmt", &[step_name, err]),
            );
            if ui
                .small_button(tf("ui.nav.fix_step_fmt", &[step_name]))
                .clicked()
            {
                let mut tab = self.tab;
                nav::go_to_step(&mut self.project, &mut tab, model, fix_step);
                self.tab = tab;
            }
        }
        ui.add_space(space::XS);

        egui::ScrollArea::vertical()
            .id_salt("left_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                for sec in &sections {
                    let id = ui.make_persistent_id(("nav_phase", sec.phase.key()));
                    let default_open = self.shell.phase_open(sec.phase);
                    let state = egui::collapsing_header::CollapsingState::load_with_default_open(
                        ui.ctx(),
                        id,
                        default_open,
                    );
                    let header_resp = state.show_header(ui, |ui| {
                        ui.add(
                            egui::Label::new(
                                RichText::new(sec.title)
                                    .size(font::CAPTION)
                                    .strong()
                                    .color(tk.text_weak),
                            )
                            .truncate(),
                        );
                    });
                    let _ = header_resp.body(|ui| {
                        for e in &sec.entries {
                            let tip = if let Some((fix_step, err)) = e.locked_reason {
                                tf(
                                    "wizard.locked_step_tooltip",
                                    &[nav::strip_step_prefix(fix_step.title()), err],
                                )
                            } else {
                                String::new()
                            };
                            let r = step_item_with_tip(
                                ui, e.number, e.title, e.visual, e.selected, false, &tip,
                            );
                            if r.clicked() && e.clickable {
                                let mut tab = self.tab;
                                nav::select(&mut self.project, &mut tab, model, e.target);
                                self.tab = tab;
                            }
                        }
                    });
                    let now_open = egui::collapsing_header::CollapsingState::load(ui.ctx(), id)
                        .map_or(default_open, |s| s.is_open());
                    if now_open != default_open {
                        self.shell.set_phase_open(sec.phase, now_open);
                    }
                }

                ui.add_space(space::L);
                let _ = act;
            });
    }

    /// Sağ panelin adım bölümü: bu adımın uyarıları + sonuçları (sağ panel ya da yedek alan).
    fn step_results(&mut self, ui: &mut Ui, model: &Model, act: &mut ShellActions) {
        let tk = theme::tokens(ui);
        let screen = super::steps::current_screen(&self.project, self.tab);
        if !super::steps::has_inputs(screen) {
            return;
        }
        ui.add_space(space::S);
        ui.add(
            egui::Label::new(
                RichText::new(tf("ui.right.step_results_fmt", &[self.screen_title()]))
                    .size(font::HEADING)
                    .strong()
                    .color(tk.text),
            )
            .truncate(),
        );
        let areas = super::steps::warning_areas(screen);
        if !areas.is_empty() {
            let list: Vec<_> = analysis::sorted_warnings(model)
                .into_iter()
                .filter(|w| areas.contains(&w.area_key))
                .collect();
            if !list.is_empty() {
                let a = analysis::warning_list(ui, &self.project, &list, false);
                act.merge(a);
            }
        }
        let simple_step = active_step(&self.project, self.tab);
        let mut why = None;
        let (p, lib) = (&mut self.project, &self.lib);
        super::step_ui::fixed_width(ui, |ui| {
            super::steps::right_panel(ui, screen, simple_step, p, model, lib, &mut why);
        });
        if why.is_some() {
            act.teach_why = why;
        }
    }

    /// Etkin ekranın başlığı.
    fn screen_title(&self) -> String {
        self.tab.label().to_string()
    }

    /// Sağ panel: etkin adımın sonuçları, ardından canlı analiz (faza özgü kartlar + kalan uyarılar).
    pub(crate) fn shell_right_panel(&mut self, ui: &mut Ui, model: &Model, act: &mut ShellActions) {
        // Yalnız dikey kaydırma; dış genişlik panel genişliğine sabitlenir. Böylece içerik
        // (ne olursa olsun) paneli büyütemez: taşan şey kırpılır, panel kayıp sağa çıkmaz.
        let w = ui.available_width();
        egui::ScrollArea::vertical()
            .id_salt("right_scroll")
            .auto_shrink([false, false])
            .max_width(w)
            .show(ui, |ui| {
                ui.set_max_width(w);
                self.step_results(ui, model, act);
                let screen = super::steps::current_screen(&self.project, self.tab);
                if super::steps::has_inputs(screen) {
                    ui.add_space(space::M);
                    ui.separator();
                }
                let areas = super::steps::warning_areas(screen);
                let summary = screen == super::steps::Screen::Summary;
                scorecard::show_review(ui, &self.project, model, &self.lib);
                let a = analysis::show(
                    ui,
                    &self.project,
                    model,
                    self.tab.phase(),
                    &mut self.shell.show_info_notes,
                    areas,
                    summary,
                );
                if a.open_sensitivity {
                    self.sens_state.open = true;
                }
                act.merge(a);
            });
    }

    /// Merkez görünümü (3D / 2D / adımın grafiği) verilen alana çizer.
    fn draw_viewport(&mut self, ui: &mut Ui, model: &Model) {
        let screen = super::steps::current_screen(&self.project, self.tab);
        let mut hide = false;
        let mut show_sandbox = self.shell.show_sandbox;
        let proj = &self.project;
        let mut draw = |ui: &mut Ui, h: f32| super::steps::chart(ui, screen, proj, model, h);
        let chart = super::steps::chart_label(screen).map(|l| viewport3d::ChartSpec {
            label: l,
            draw: &mut draw,
        });
        let level = crate::formulas::detail_level_from_settings(self.project.ui_level);
        let mut draw_formulas =
            |ui: &mut Ui| super::steps::formulas(ui, screen, proj, model, level);
        let formulas: Option<&mut dyn FnMut(&mut Ui)> = if super::steps::has_formulas(screen) {
            Some(&mut draw_formulas)
        } else {
            None
        };
        viewport3d::show(
            ui,
            &mut self.shell.viewport,
            proj,
            model,
            chart,
            formulas,
            |ui| {
                if components::tool_button(ui, t("ui.view.hide"), t("ui.view.hide_tip")).clicked() {
                    hide = true;
                }
                components::toggle_chip(
                    ui,
                    &mut show_sandbox,
                    t("ui.view.sandbox"),
                    t("ui.view.sandbox_tip"),
                );
            },
        );
        super::schematic::take_battery_edit(ui.ctx(), &mut self.project);
        self.shell.show_sandbox = show_sandbox;
        if hide {
            self.shell.prefs.viewport_open = false;
        }
    }

    /// Canlı "Ne Olursa?" (What-If) kum havuzu şeridi: temel tasarım parametrelerini anında oynatır.
    fn draw_whatif_sandbox(&mut self, ui: &mut Ui) {
        const INCH_M: f64 = 0.0254;
        let tk = theme::tokens(ui);
        let p = &mut self.project;
        egui::Frame::new()
            .fill(tk.surface)
            .stroke(egui::Stroke::new(1.0, tk.border))
            .corner_radius(theme::corner(radius::M))
            .inner_margin(egui::Margin::symmetric(10, 5))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = space::S;
                    ui.label(
                        RichText::new(t("ui.view.sandbox"))
                            .size(font::CAPTION)
                            .strong()
                            .color(tk.accent),
                    );
                    ui.separator();

                    let lbl = |ui: &mut Ui, key: &'static str| {
                        ui.label(
                            RichText::new(t(key))
                                .size(font::CAPTION)
                                .color(tk.text_weak),
                        );
                    };

                    if p.drone_type == DroneType::Multirotor {
                        lbl(ui, "ui.sandbox.frame");
                        let mut frame_mm = p.mr_frame_size * 1000.0;
                        if ui
                            .add(
                                egui::DragValue::new(&mut frame_mm)
                                    .range(80.0..=2500.0)
                                    .speed(5.0)
                                    .max_decimals(0)
                                    .suffix(" mm"),
                            )
                            .changed()
                        {
                            p.mr_frame_size = frame_mm / 1000.0;
                        }

                        lbl(ui, "ui.sandbox.payload");
                        let mut payload_g = p.m_payload * 1000.0;
                        if ui
                            .add(
                                egui::DragValue::new(&mut payload_g)
                                    .range(0.0..=25000.0)
                                    .speed(10.0)
                                    .max_decimals(0)
                                    .suffix(" g"),
                            )
                            .changed()
                        {
                            p.m_payload = payload_g / 1000.0;
                        }

                        lbl(ui, "ui.sandbox.cells");
                        ui.add(
                            egui::DragValue::new(&mut p.n_series)
                                .range(1..=16)
                                .speed(0.1)
                                .suffix("S"),
                        );

                        lbl(ui, "ui.sandbox.prop");
                        let mut prop_in = p.mr_d_prop / INCH_M;
                        if ui
                            .add(
                                egui::DragValue::new(&mut prop_in)
                                    .range(2.0..=36.0)
                                    .speed(0.1)
                                    .fixed_decimals(1)
                                    .suffix(" in"),
                            )
                            .changed()
                        {
                            p.mr_d_prop = prop_in * INCH_M;
                        }

                        lbl(ui, "ui.sandbox.wind");
                        ui.add(
                            egui::DragValue::new(&mut p.mission_wind_ms)
                                .range(0.0..=25.0)
                                .speed(0.25)
                                .fixed_decimals(1)
                                .suffix(" m/s"),
                        );
                    } else if p.drone_type.has_wing() {
                        lbl(ui, "ui.sandbox.span");
                        ui.add(
                            egui::DragValue::new(&mut p.b)
                                .range(0.3..=8.0)
                                .speed(0.02)
                                .fixed_decimals(2)
                                .suffix(" m"),
                        );

                        lbl(ui, "ui.sandbox.payload");
                        let mut payload_g = p.m_payload * 1000.0;
                        if ui
                            .add(
                                egui::DragValue::new(&mut payload_g)
                                    .range(0.0..=25000.0)
                                    .speed(10.0)
                                    .max_decimals(0)
                                    .suffix(" g"),
                            )
                            .changed()
                        {
                            p.m_payload = payload_g / 1000.0;
                        }

                        lbl(ui, "ui.sandbox.cells");
                        ui.add(
                            egui::DragValue::new(&mut p.n_series)
                                .range(1..=16)
                                .speed(0.1)
                                .suffix("S"),
                        );

                        lbl(ui, "ui.sandbox.prop");
                        let mut prop_in = p.d_prop / INCH_M;
                        if ui
                            .add(
                                egui::DragValue::new(&mut prop_in)
                                    .range(2.0..=36.0)
                                    .speed(0.1)
                                    .fixed_decimals(1)
                                    .suffix(" in"),
                            )
                            .changed()
                        {
                            p.d_prop = prop_in * INCH_M;
                        }

                        lbl(ui, "ui.sandbox.dihedral");
                        // 3D, CAD ve hesapla aynı değer: girilmemişse tipin varsayılanı, aralık
                        // da `effective_dihedral_deg`'in kırptığı [-15, 15]°.
                        let mut dih = p.effective_dihedral_deg();
                        if ui
                            .add(
                                egui::DragValue::new(&mut dih)
                                    .range(-15.0..=15.0)
                                    .speed(0.25)
                                    .fixed_decimals(1)
                                    .suffix("°"),
                            )
                            .changed()
                        {
                            p.wing_dihedral_deg = Some(dih);
                        }

                        lbl(ui, "ui.sandbox.wind");
                        ui.add(
                            egui::DragValue::new(&mut p.mission_wind_ms)
                                .range(0.0..=25.0)
                                .speed(0.25)
                                .fixed_decimals(1)
                                .suffix(" m/s"),
                        );
                    }
                });
            });
    }

    /// Merkez: üstte adım başlığı (İleri/Geri/Öğret, doğrulama), altında görünüm. Görünüm merkezi
    /// tamamen kaplar; yalnız `needs` doluysa (Çıktılar/rüzgâr tüneli yuvası, dar pencerede ya da
    /// kapalı panelde gösterilemeyen girdi/sonuçlar) altta yeniden boyutlanabilen çalışma alanı açılır.
    pub(crate) fn shell_center(
        &mut self,
        ui: &mut Ui,
        model: &Model,
        needs: CenterNeeds,
        act: &mut ShellActions,
    ) {
        let tk = theme::tokens(ui);
        egui::Panel::top("center_step_header")
            .frame(
                egui::Frame::new()
                    .fill(tk.bg)
                    .inner_margin(egui::Margin::symmetric(14, 8)),
            )
            .show(ui, |ui| self.step_header(ui, model, act));

        let view_frame = egui::Frame::new()
            .fill(tk.bg)
            .inner_margin(egui::Margin::symmetric(8, 6));
        if matches!(needs.slot, Some(super::steps::CenterSlot::FlightSim)) {
            // The flight simulator has its own 3D view and controls: it owns the centre.
            egui::CentralPanel::default()
                .frame(view_frame)
                .show(ui, |ui| {
                    super::flightsim::show(ui, &self.project, model, &mut self.flightsim_state)
                });
            return;
        }
        if !self.shell.prefs.viewport_open {
            egui::Panel::top("center_viewport_collapsed")
                .frame(
                    egui::Frame::new()
                        .fill(tk.bg)
                        .inner_margin(egui::Margin::symmetric(8, 4)),
                )
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(viewport3d::summary_text(
                                &self.project,
                                model,
                                self.shell.viewport.scene(),
                            ))
                            .color(tk.text_weak),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if components::tool_button(ui, t("ui.view.show"), "").clicked() {
                                self.shell.prefs.viewport_open = true;
                            }
                        });
                    });
                });
            self.workspace(ui, model, needs, act);
            return;
        }
        if self.shell.show_sandbox {
            egui::Panel::top("center_whatif_sandbox")
                .frame(
                    egui::Frame::new()
                        .fill(tk.bg)
                        .inner_margin(egui::Margin::symmetric(8, 2)),
                )
                .show(ui, |ui| self.draw_whatif_sandbox(ui));
        }
        if !needs.any() {
            egui::CentralPanel::default()
                .frame(view_frame)
                .show(ui, |ui| self.draw_viewport(ui, model));
            return;
        }
        let total_h = ui.available_height();
        let outputs_slot = matches!(needs.slot, Some(super::steps::CenterSlot::Outputs));
        let (id, h, lo, hi) = if outputs_slot {
            // Çıktılar adımı: çalışma alanı asıl içerik; görünüm küçük kalır (kendi boyutunu hatırlar).
            let (def, min, max) = layout::outputs_viewport_limits(total_h);
            ("center_viewport_outputs", def, min, max)
        } else {
            let (h, lo, hi) =
                layout::center_viewport_limits(total_h, self.shell.prefs.viewport_frac);
            ("center_viewport", h, lo, hi)
        };
        let resp = egui::Panel::top(id)
            .resizable(true)
            .default_size(h)
            .size_range(lo..=hi.max(lo))
            .frame(view_frame)
            .show(ui, |ui| self.draw_viewport(ui, model));
        if total_h > 1.0 && !outputs_slot {
            self.shell.prefs.viewport_frac = resp.response.rect.height() / total_h;
        }
        self.workspace(ui, model, needs, act);
    }

    /// Görünümün altındaki çalışma alanı (yalnız gerektiğinde).
    fn workspace(
        &mut self,
        ui: &mut Ui,
        model: &Model,
        needs: CenterNeeds,
        act: &mut ShellActions,
    ) {
        let tk = theme::tokens(ui);
        egui::CentralPanel::default()
            .frame(
                egui::Frame::new()
                    .fill(tk.bg)
                    .inner_margin(egui::Margin::symmetric(14, 8)),
            )
            .show(ui, |ui| {
                // egui 0.37 varsayılanı floating: görünmez kalıyordu; yerel olarak katı çubuk.
                ui.spacing_mut().scroll = egui::style::ScrollStyle::solid();
                let out = egui::ScrollArea::both()
                    .id_salt("workspace_scroll")
                    .auto_shrink([false, false])
                    .scroll_bar_visibility(
                        egui::scroll_area::ScrollBarVisibility::VisibleWhenNeeded,
                    )
                    .show(ui, |ui| {
                        if needs.any() {
                            self.workspace_body(ui, model, needs, act);
                        } else {
                            components::empty_state(
                                ui,
                                t("ui.view.hidden_title"),
                                t("ui.view.hidden_body"),
                            );
                        }
                    });
                self.shell.panel_rects.workspace = Some(out.inner_rect);
                #[cfg(test)]
                {
                    self.shell.panel_rects.workspace_scroll = Some((
                        out.state.clamped_offset().y,
                        (out.content_size.y - out.inner_rect.height()).max(0.0),
                    ));
                }
            });
    }

    /// Çalışma alanı başlığı: faz / adım sayacı, Öğret / Geri / İleri, önkoşul/doğrulama şeridi.
    fn step_header(&mut self, ui: &mut Ui, model: &Model, act: &mut ShellActions) {
        let tk = theme::tokens(ui);
        let guided = nav::guided_tabs(&self.project);
        let guided_idx = nav::guided_index(&self.project, self.tab);
        let step_opt = active_step(&self.project, self.tab);

        ui.horizontal(|ui| {
            ui.vertical(|ui| {
                if let Some(idx) = guided_idx {
                    ui.label(
                        RichText::new(tf(
                            "ui.step.counter_fmt",
                            &[(idx + 1).to_string(), guided.len().max(1).to_string()],
                        ))
                        .size(font::CAPTION)
                        .color(tk.text_weak),
                    );
                } else {
                    ui.label(
                        RichText::new(self.tab.phase().label())
                            .size(font::CAPTION)
                            .color(tk.text_weak),
                    );
                }
                ui.horizontal(|ui| {
                    // Geçerli adım tek blok: tıklanınca tüm adımların listesi açılır.
                    let title = RichText::new(self.tab.label())
                        .size(font::HEADING)
                        .strong()
                        .color(tk.text);
                    let mut go: Option<_> = None;
                    // Açılır kutu: ok işaretini egui çizer (fontta ok glifi yok).
                    egui::ComboBox::from_id_salt("step_list_combo")
                        .height(620.0)
                        .selected_text(title)
                        .show_ui(ui, |ui| {
                            ui.set_min_width(240.0);
                            for sec in nav::nav_sections(&self.project, model, self.tab) {
                                ui.label(
                                    RichText::new(sec.title)
                                        .size(font::CAPTION)
                                        .strong()
                                        .color(tk.text_weak),
                                );
                                for e in &sec.entries {
                                    let label = format!("{}. {}", e.number, e.title);
                                    let r = ui.add_enabled(
                                        e.clickable,
                                        egui::Button::selectable(e.selected, label),
                                    );
                                    if r.clicked() {
                                        go = Some(e.target);
                                        ui.close();
                                    }
                                }
                            }
                        })
                        .response
                        .on_hover_text(t("ui.step.list_tip"));
                    if let Some(target) = go {
                        let mut tab = self.tab;
                        nav::select(&mut self.project, &mut tab, model, target);
                        self.tab = tab;
                    }
                    components::badge(ui, components::Status::Info, self.project.ui_level.label());
                    if self.tab == Tab::Optimizer {
                        components::badge(ui, components::Status::Neutral, t("ui.nav.optional"))
                            .on_hover_text(t("ui.nav.optional_tip"));
                    }
                });
            });
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if let Some(idx) = guided_idx {
                    let can_next = nav::can_go_next(&self.project, model, self.tab);
                    let next = components::primary_button(ui, t("btn_next"), can_next);
                    self.shell.panel_rects.next_button = Some(next.rect);
                    if next.clicked() {
                        let mut tab = self.tab;
                        nav::go_next(&mut self.project, model, &mut tab);
                        self.tab = tab;
                    }
                    if ui
                        .add_enabled(idx > 0, egui::Button::new(t("btn_back")))
                        .clicked()
                    {
                        let mut tab = self.tab;
                        nav::go_back(&mut self.project, &mut tab);
                        self.tab = tab;
                    }
                }
                if let Some(step) = step_opt {
                    if ui
                        .button(t("teach.btn_teach_me"))
                        .on_hover_text(t("ui.step.teach_tip"))
                        .clicked()
                    {
                        act.teach_step = Some(step);
                    }
                }
            });
        });

        if let Some((fix_step, reason)) = nav::tab_prereq_error(self.tab, &self.project, model) {
            let step_name = nav::strip_step_prefix(fix_step.title());
            ui.horizontal_wrapped(|ui| {
                components::banner(
                    ui,
                    components::Status::Err,
                    &tf("ui.nav.locked_banner_fmt", &[step_name, reason]),
                );
                if ui
                    .button(tf("ui.nav.go_to_fix_fmt", &[step_name]))
                    .clicked()
                {
                    let mut tab = self.tab;
                    nav::go_to_step(&mut self.project, &mut tab, model, fix_step);
                    self.tab = tab;
                }
            });
        } else if let Some(step) = step_opt {
            if let Err(reason) = wizard::validate_step(step, &self.project, model) {
                components::banner(
                    ui,
                    components::Status::Err,
                    &format!("{} — {}", t("cannot_advance"), reason),
                );
            }
            if self.project.ui_level == UiLevel::Simple {
                let reqs = wizard::step_required_params_for(step, self.project.drone_type);
                if !reqs.is_empty() {
                    egui::CollapsingHeader::new(
                        RichText::new(t("wizard.card_req_header"))
                            .size(font::CAPTION)
                            .color(tk.text_weak),
                    )
                    .id_salt(("step_reqs", step as u8))
                    .default_open(false)
                    .show(ui, |ui| {
                        for r in reqs {
                            ui.label(
                                RichText::new(format!("• {r}"))
                                    .size(font::CAPTION)
                                    .color(tk.text_weak),
                            );
                        }
                    });
                }
            }
        }
        ui.add_space(space::XS);
        let r = ui.available_rect_before_wrap();
        ui.painter().hline(
            r.left()..=r.right(),
            ui.cursor().top(),
            egui::Stroke::new(1.0, tk.border),
        );
        ui.add_space(space::S);
    }

    /// Çalışma alanı içeriği: başka paketin yuvası (Çıktılar / rüzgâr tüneli) ve panelde
    /// gösterilemeyen girdi/sonuçlar (dar pencere, rail modu, kapatılmış panel).
    fn workspace_body(
        &mut self,
        ui: &mut Ui,
        model: &Model,
        needs: CenterNeeds,
        act: &mut ShellActions,
    ) {
        if needs.inputs {
            let screen = super::steps::current_screen(&self.project, self.tab);
            let simple_step = active_step(&self.project, self.tab);
            // Geniş merkezde okunaklı kalsın diye girdi sütunu en çok ~760 px.
            let resp = ui.scope(|ui| {
                ui.set_max_width(ui.available_width().min(760.0));
                components::section::section_header(ui, t("ui.left.inputs"));
                super::steps::left_panel(
                    ui,
                    screen,
                    simple_step,
                    &mut self.project,
                    model,
                    &self.lib,
                );
            });
            self.shell.panel_rects.inputs = Some(resp.response.rect);
        }
        if needs.results {
            self.step_results(ui, model, act);
        }
        match needs.slot {
            Some(super::steps::CenterSlot::Outputs) => {
                if needs.inputs || needs.results {
                    ui.separator();
                }
                let freecad = self.freecad_install.as_ref();
                super::outputs::show(ui, &mut self.project, model, &mut self.outputs_ui, freecad);
            }
            Some(super::steps::CenterSlot::WindTunnel) => {
                super::windtunnel::show(ui, &self.project, model, &mut self.wt_state);
            }
            Some(super::steps::CenterSlot::FlowTunnel) => {
                let opts = self.shell.viewport.opts;
                super::flow_tunnel::show(
                    ui,
                    &self.project,
                    model,
                    &opts,
                    &mut self.flow_state,
                    &mut self.wt_state,
                );
            }
            Some(super::steps::CenterSlot::FlightSim) => {}
            Some(super::steps::CenterSlot::PropCurves) => {
                super::propcurves::show(ui, &self.project, model);
            }
            Some(super::steps::CenterSlot::StructFea) => {
                super::structfea::show(ui, &self.project, model);
            }
            Some(super::steps::CenterSlot::ComputeBudget) => {
                super::computebudget::show(ui, &self.project, model, &mut self.cb_state);
            }
            Some(super::steps::CenterSlot::Acoustics) => {
                super::acoustics::show(ui, &self.project, model, &mut self.ac_state);
            }
            Some(super::steps::CenterSlot::ThermalPower) => {
                super::thermalpower::show(ui, &self.project, model, &mut self.tp_state);
            }
            Some(super::steps::CenterSlot::Regulation) => {
                super::regulation::show(ui, &self.project, model);
            }
            Some(super::steps::CenterSlot::Competition) => {
                super::competition::show(
                    ui,
                    &mut self.project,
                    model,
                    &self.lib,
                    &mut self.comp_state,
                );
            }
            Some(super::steps::CenterSlot::Library) => {
                super::library::show(ui, &mut self.project, &mut self.library_ui);
            }
            Some(super::steps::CenterSlot::ControlTuning) => {
                super::controltuning::show(ui, &self.project, model);
            }
            Some(super::steps::CenterSlot::Bom) => {
                super::bom::show(ui, &self.project, model, &mut self.bom_state);
            }
            Some(super::steps::CenterSlot::Reliability) => {
                super::reliability::show(ui, &self.project, model, &mut self.rel_state);
            }
            Some(super::steps::CenterSlot::MissionEnergy) => {
                super::missionenergy::show(ui, &self.project, model);
            }
            Some(super::steps::CenterSlot::RfEmi) => {
                super::rfemi::show(ui, &self.project, model);
            }
            Some(super::steps::CenterSlot::FlightLog) => {
                super::flightlog::show(ui, &mut self.project, model, &self.lib);
            }
            Some(super::steps::CenterSlot::SensorFov) => {
                super::sensorfov::show(ui, &self.project, model);
            }
            Some(super::steps::CenterSlot::Downwash) => {
                super::downwash::show(ui, &self.project, model, &mut self.dw_state);
            }
            Some(super::steps::CenterSlot::Wiring) => {
                super::wiring::show(ui, &self.project, model);
            }
            Some(super::steps::CenterSlot::Topology) => {
                super::topology::show(ui, &self.project, model);
            }
            Some(super::steps::CenterSlot::ThrustStand) => {
                super::thruststand::show(ui, &mut self.project, model, &self.lib);
            }
            Some(super::steps::CenterSlot::Swarm) => {
                super::swarm::show(ui, &self.project, model);
            }
            Some(super::steps::CenterSlot::Signature) => {
                super::signature::show(ui, &self.project, model, &mut self.sig_state);
            }
            Some(super::steps::CenterSlot::Optimizer) => {
                super::optimizer::show(
                    ui,
                    &mut self.project,
                    model,
                    &self.lib,
                    &mut self.opt_state,
                );
            }
            None => {}
        }
    }

    /// Kabuğun tamamı (App::ui içinden çağrılır). İstekler kare sonunda uygulanır.
    pub(crate) fn shell_ui(&mut self, ui: &mut Ui, model: &Model) -> ShellActions {
        let tk = theme::tokens(ui);
        let mut act = ShellActions::default();
        // Adım durumlarını her karede eşitle (sol panel gizli olsa bile adım kilidi geçerli).
        wizard::sync_wizard_steps(&mut self.project, model);
        // If the simulator becomes invalid (an edit broke the flight model), leave it cleanly.
        if self.tab == Tab::FlightSim && nav::sim_gate(&self.project, model).is_err() {
            nav::leave_sim(&mut self.tab);
        }
        // Keep current tab within the active level & drone type.
        if !Tab::tabs_for_level(self.project.drone_type, self.project.ui_level).contains(&self.tab)
        {
            self.tab = Tab::Mission;
        }

        egui::Panel::top("topbar")
            .frame(
                egui::Frame::new()
                    .fill(tk.surface)
                    .inner_margin(egui::Margin::symmetric(10, 6))
                    .stroke(egui::Stroke::new(1.0, tk.border)),
            )
            .show(ui, |ui| self.shell_top_bar(ui, model));

        self.shell.panel_rects = PanelRects::default();
        self.status_bar(ui, model);

        let current_step_title = self.tab.label().to_string();
        let ai_action = crate::ui::ai::show_ai_panel(
            ui,
            &mut self.ai_state,
            &mut self.ai_config,
            &mut self.project,
            model,
            &current_step_title,
            &self.cred_store,
        );
        if ai_action.applied_count > 0 {
            self.status = tf(
                "status_ai_applied_fmt",
                &[ai_action.applied_count.to_string()],
            );
        }
        if ai_action.undone {
            self.status = t("status_ai_undone").to_string();
        }

        let lay = layout::compute(ui.available_width(), &self.shell.prefs);
        // Basit mod: kare başı eşitleme + özelleştirme takibi (sol ve sağ panel ve yedek alan
        // boyunca yapılan elle düzenlemeler "özelleştirildi" sayılır).
        let snap = super::simple_steps::frame_begin(ui.ctx(), &mut self.project, model, &self.lib);
        let screen = super::steps::current_screen(&self.project, self.tab);
        let needs = CenterNeeds {
            slot: super::steps::center_slot(screen),
            // Adım girdileri sol panelin tamamını kaplar (en üstte, hemen görünür); sol panel
            // kapalı ya da dar şerit ise merkezde, görünümün altında gösterilir.
            inputs: super::steps::has_inputs(screen) && (!lay.show_left || lay.left_rail),
            results: super::steps::has_inputs(screen) && !lay.show_right,
        };
        let side_frame = egui::Frame::new()
            .fill(tk.surface)
            .inner_margin(egui::Margin::symmetric(10, 4))
            .stroke(egui::Stroke::new(1.0, tk.border));
        if lay.show_left {
            let panel = if lay.left_rail {
                egui::Panel::left("shell_left_rail")
                    .resizable(false)
                    .exact_size(layout::LEFT_RAIL)
            } else {
                egui::Panel::left("shell_left")
                    .resizable(true)
                    .default_size(lay.left_default)
                    .size_range(layout::LEFT_MIN..=lay.left_max)
            };
            let resp = panel.frame(side_frame).show(ui, |ui| {
                self.shell_left_panel(ui, model, lay.left_rail, &mut act)
            });
            self.shell.panel_rects.left = Some(resp.response.rect);
        }
        // Sağ panel kayarak açılıp kapanır ("Analiz" düğmesi); tamamen kapalıyken yer kaplamaz.
        let mut right_expanded = lay.show_right;
        if let Some(resp) = egui::Panel::right("shell_right")
            .resizable(true)
            .default_size(lay.right_default)
            .size_range(layout::RIGHT_MIN..=lay.right_max)
            .frame(side_frame)
            .show_collapsible(ui, &mut right_expanded, |ui| {
                self.shell_right_panel(ui, model, &mut act)
            })
        {
            if lay.show_right {
                self.shell.panel_rects.right = Some(resp.response.rect);
            }
        }
        if lay.show_right && !right_expanded {
            // Kullanıcı kenarı sürükleyerek kapattı.
            self.shell.prefs.right_open = false;
        }
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(tk.bg))
            .show(ui, |ui| self.shell_center(ui, model, needs, &mut act));
        super::simple_steps::frame_end(&mut self.project, &snap);
        act
    }

    /// Always-visible compact summary strip: MTOW, endurance/flight time, V_stall or hover
    /// throttle, static margin (or T/W for multirotors), and design/warning status.
    fn status_bar(&mut self, ui: &mut Ui, model: &Model) {
        use super::components::format::{fmt_duration_min, fmt_mass_kg, fmt_num, fmt_percent};
        let tk = theme::tokens(ui);
        let h_l = t("ui.unit.h");
        let min_l = t("ui.unit.min");
        let resp = egui::Panel::bottom("status")
            .frame(
                egui::Frame::new()
                    .fill(tk.surface)
                    .inner_margin(egui::Margin::symmetric(10, 4))
                    .stroke(egui::Stroke::new(1.0, tk.border)),
            )
            .show(ui, |ui| {
                // Sabitlenmiş referansa göre farklar (yalnız referans varken BOM maliyeti hesaplanır).
                let cur = self.baseline.as_ref().map(|_| {
                    let cost = baseline::bom_cost(&self.project, model, &self.bom_state.overrides);
                    baseline::KeyMetrics::from_model(&self.project, model, cost)
                });
                let base = self.baseline.as_ref().map(|b| b.metrics);
                let badge = |ui: &mut Ui, metric: baseline::Metric| {
                    if let (Some(b), Some(c)) = (base.as_ref(), cur.as_ref()) {
                        delta_badge(ui, tk, metric, b, c);
                    }
                };
                ui.horizontal_wrapped(|ui| {
                    self.pin_controls(ui, model, tk);
                    ui.separator();
                    let (errs, warns, _) = analysis::warning_counts(model);
                    let mtow = if self.project.drone_type == DroneType::Multirotor {
                        model.mr.m_mtow
                    } else {
                        model.weight.m_mtow
                    };
                    ui.label(
                        RichText::new(tf("ui.strip.mtow_fmt", &[fmt_mass_kg(mtow)]))
                            .size(font::CAPTION)
                            .strong(),
                    );
                    badge(ui, baseline::Metric::Mtow);
                    ui.separator();

                    let endurance_min = if self.project.drone_type == DroneType::Multirotor {
                        model.mr.hover_endurance_min
                    } else {
                        model.perf_end.endurance_min()
                    };
                    ui.label(
                        RichText::new(tf(
                            "ui.strip.endurance_fmt",
                            &[fmt_duration_min(endurance_min, h_l, min_l)],
                        ))
                        .size(font::CAPTION),
                    )
                    .on_hover_text(endurance_tip(&self.project, model));
                    badge(ui, baseline::Metric::Endurance);
                    ui.separator();

                    if self.project.drone_type == DroneType::Multirotor {
                        ui.label(
                            RichText::new(tf(
                                "ui.strip.hover_fmt",
                                &[fmt_percent(model.mr.hover_throttle, 0)],
                            ))
                            .size(font::CAPTION),
                        );
                        badge(ui, baseline::Metric::HoverThrottle);
                        ui.separator();
                        ui.label(
                            RichText::new(tf("ui.strip.tw_fmt", &[fmt_num(model.mr.tw_ratio, 2)]))
                                .size(font::CAPTION),
                        );
                    } else {
                        ui.label(
                            RichText::new(tf(
                                "ui.strip.vstall_fmt",
                                &[fmt_num(model.cons.v_stall, 1)],
                            ))
                            .size(font::CAPTION),
                        );
                        badge(ui, baseline::Metric::VStall);
                        ui.separator();
                        ui.label(
                            RichText::new(tf("ui.strip.sm_fmt", &[fmt_percent(model.stab.sm, 1)]))
                                .size(font::CAPTION)
                                .color(if model.stab.in_band {
                                    tk.success
                                } else if model.stab.sm.is_finite() {
                                    tk.warning
                                } else {
                                    tk.text_weak
                                }),
                        );
                        badge(ui, baseline::Metric::StaticMargin);
                    }
                    if let (Some(b), Some(c)) = (base.as_ref(), cur.as_ref()) {
                        if let Some(d) = baseline::delta(baseline::Metric::Cost, b, c) {
                            if d.trend != baseline::Trend::Same {
                                ui.separator();
                                ui.label(
                                    RichText::new(tf(
                                        "ui.strip.cost_delta_fmt",
                                        &[baseline::fmt_delta(baseline::Metric::Cost, &d, "")],
                                    ))
                                    .size(font::CAPTION)
                                    .color(trend_color(tk, d.trend)),
                                )
                                .on_hover_text(t("ui.strip.cost_delta_tip"));
                            }
                        }
                    }
                    ui.separator();

                    if errs == 0 && warns == 0 {
                        ui.label(
                            RichText::new(t("ui.strip.status_ok"))
                                .size(font::CAPTION)
                                .color(tk.success),
                        );
                    } else {
                        ui.label(
                            RichText::new(tf("status_err_count", &[format!("{errs}")]))
                                .size(font::CAPTION)
                                .color(if errs > 0 { tk.danger } else { tk.success }),
                        );
                        ui.label(
                            RichText::new(tf("status_warn_count", &[format!("{warns}")]))
                                .size(font::CAPTION)
                                .color(if warns > 0 { tk.warning } else { tk.success }),
                        );
                    }
                    if !self.status.is_empty() {
                        ui.separator();
                        ui.label(
                            RichText::new(&self.status)
                                .size(font::CAPTION)
                                .color(tk.text_weak),
                        );
                    }
                    // Feragat yalnız sığarsa sağa yaslanır, sığmazsa alt satıra iner: hata/uyarı
                    // sayıları hiçbir genişlikte örtülmez ve feragat de gizlenmez.
                    let disc = RichText::new(t("status_disclaimer"))
                        .size(font::CAPTION)
                        .color(tk.text_weak);
                    let w = egui::WidgetText::from(disc.clone())
                        .into_galley(
                            ui,
                            Some(egui::TextWrapMode::Extend),
                            f32::INFINITY,
                            egui::TextStyle::Small,
                        )
                        .size()
                        .x;
                    if ui.available_size_before_wrap().x >= w + 12.0 {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(disc)
                        });
                    } else {
                        ui.end_row();
                        ui.add(egui::Label::new(disc).wrap());
                    }
                });
            });
        self.shell.panel_rects.status = Some(resp.response.rect);
    }

    /// Şeridin başı: "Mevcut tasarımı sabitle" / referansı kaldır ve (Gelişmiş+) varyant menüsü.
    fn pin_controls(&mut self, ui: &mut Ui, model: &Model, tk: &theme::Tokens) {
        if let Some(b) = &self.baseline {
            ui.label(
                RichText::new(tf("ui.strip.pinned_fmt", &[b.label.as_str()]))
                    .size(font::CAPTION)
                    .color(tk.accent),
            )
            .on_hover_text(t("ui.strip.pinned_tip"));
            if ui
                .small_button(t("ui.strip.unpin"))
                .on_hover_text(t("ui.strip.unpin_tip"))
                .clicked()
            {
                self.baseline = None;
            }
        } else if ui
            .small_button(t("ui.strip.pin"))
            .on_hover_text(t("ui.strip.pin_tip"))
            .clicked()
        {
            self.pin_current(model);
        }
        if self.project.ui_level != UiLevel::Simple {
            self.variants_menu(ui);
        }
    }

    /// Mevcut tasarımı referans olarak sabitler.
    pub(crate) fn pin_current(&mut self, model: &Model) {
        let cost = baseline::bom_cost(&self.project, model, &self.bom_state.overrides);
        self.baseline = Some(baseline::Baseline {
            label: t("ui.strip.pinned_current").to_string(),
            metrics: baseline::KeyMetrics::from_model(&self.project, model, cost),
        });
        self.status = t("status_baseline_pinned").to_string();
    }

    /// Varyant menüsü: mevcut tasarımı adla sakla; kayıtlı varyantı geri yükle, referans yap, sil.
    fn variants_menu(&mut self, ui: &mut Ui) {
        let label = tf(
            "ui.strip.variants_fmt",
            &[self.project.variants.len().to_string()],
        );
        ui.menu_button(RichText::new(label).size(font::CAPTION), |ui| {
            ui.set_min_width(260.0);
            ui.label(RichText::new(t("ui.variants.hint")).size(font::CAPTION));
            ui.horizontal(|ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.variant_name)
                        .desired_width(150.0)
                        .hint_text(t("ui.variants.name_hint")),
                );
                let can = !self.variant_name.trim().is_empty();
                if ui
                    .add_enabled(can, egui::Button::new(t("ui.variants.save")))
                    .clicked()
                {
                    let name = self.variant_name.trim().to_string();
                    match self.project.save_variant(&name) {
                        Ok(()) => {
                            self.status = tf("status_variant_saved", &[name.as_str()]);
                            self.variant_name.clear();
                        }
                        Err(_) => {
                            self.status = tf(
                                "status_variant_full",
                                &[crate::project::MAX_VARIANTS.to_string()],
                            );
                        }
                    }
                }
            });
            if self.project.variants.is_empty() {
                ui.weak(t("ui.variants.empty"));
                return;
            }
            ui.separator();
            let mut restore = None;
            let mut pin = None;
            let mut delete = None;
            for (i, v) in self.project.variants.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.add(egui::Label::new(&v.name).truncate());
                    if ui
                        .small_button(t("ui.variants.restore"))
                        .on_hover_text(t("ui.variants.restore_tip"))
                        .clicked()
                    {
                        restore = Some(i);
                    }
                    if ui
                        .small_button(t("ui.variants.pin"))
                        .on_hover_text(t("ui.variants.pin_tip"))
                        .clicked()
                    {
                        pin = Some(i);
                    }
                    if ui
                        .small_button(t("ui.variants.delete"))
                        .on_hover_text(t("ui.variants.delete_tip"))
                        .clicked()
                    {
                        delete = Some(i);
                    }
                });
            }
            if let Some(i) = restore {
                if let Ok(p) = self.project.variant_project(i) {
                    let name = self.project.variants[i].name.clone();
                    self.project = p;
                    self.status = tf("status_variant_restored", &[name.as_str()]);
                }
                ui.close();
            }
            if let Some(i) = pin {
                if let Ok(p) = self.project.variant_project(i) {
                    let m = crate::calc::evaluate(&p, &self.lib);
                    let cost = baseline::bom_cost(&p, &m, &self.bom_state.overrides);
                    self.baseline = Some(baseline::Baseline {
                        label: self.project.variants[i].name.clone(),
                        metrics: baseline::KeyMetrics::from_model(&p, &m, cost),
                    });
                }
                ui.close();
            }
            if let Some(i) = delete {
                let name = self.project.variants.remove(i).name;
                self.status = tf("status_variant_deleted", &[name.as_str()]);
            }
        });
    }

    /// Kabuk isteklerini uygular.
    pub(crate) fn apply_shell_actions(&mut self, act: ShellActions, model: &Model) {
        if let Some(step) = act.go_to {
            let mut tab = self.tab;
            nav::go_to_step(&mut self.project, &mut tab, model, step);
            self.tab = tab;
        }
        if let Some(step) = act.teach_step {
            self.teacher_state
                .open_for_step(step, self.project.drone_type);
        }
        if let Some(metric) = act.teach_why {
            self.teacher_state
                .open_why(metric, &self.project, model, crate::i18n::current_lang());
        }
        if let Some(warn_msg) = act.fix_warning {
            let lang = crate::i18n::current_lang();
            let prompt =
                crate::ai::prompt::build_fix_warning_prompt(&self.project, model, &warn_msg, lang);
            self.ai_state.is_panel_open = true;
            self.ai_state.start_request(
                &self.ai_config,
                &self.project,
                prompt,
                lang,
                self.cred_store.clone(),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn center_needs_any() {
        assert!(!CenterNeeds::default().any());
        let n = CenterNeeds {
            inputs: true,
            ..Default::default()
        };
        assert!(n.any());
        let n = CenterNeeds {
            slot: Some(crate::ui::steps::CenterSlot::Outputs),
            ..Default::default()
        };
        assert!(n.any());
    }

    /// Every project in `examples/` is offered in the Examples menu, loads, and has a label in
    /// both languages.
    #[test]
    fn examples_menu_lists_every_example_file() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
        let mut on_disk: Vec<String> = std::fs::read_dir(&dir)
            .expect("examples folder")
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|n| n.ends_with(".json"))
            .collect();
        on_disk.sort();
        let mut in_menu: Vec<String> = EXAMPLE_PROJECTS
            .iter()
            .map(|(f, _)| f.to_string())
            .collect();
        in_menu.sort();
        assert_eq!(in_menu, on_disk);
        for (file, key) in EXAMPLE_PROJECTS {
            crate::project::load_example(file).expect(file);
            for lang in [crate::i18n::Lang::Tr, crate::i18n::Lang::En] {
                assert_ne!(crate::i18n::t_lang(key, lang), key, "{key} {lang:?}");
            }
        }
    }

    /// The fixed-wing strip tooltip names both speeds and the cruise flight time.
    #[test]
    fn endurance_tip_explains_both_speeds() {
        let lib = crate::calc::Library::embedded();
        let p = Project::default();
        let m = crate::calc::evaluate(&p, &lib);
        for lang in [crate::i18n::Lang::Tr, crate::i18n::Lang::En] {
            let tip = crate::i18n::with_lang(lang, || endurance_tip(&p, &m));
            assert!(!tip.contains('{'), "{tip}");
            assert!(tip.contains(&super::super::components::format::fmt_num(m.perf_cr.v, 1)));
            assert!(tip.contains(&super::super::components::format::fmt_num(m.perf_end.v, 1)));
        }
        let mut mr = Project::default();
        mr.set_drone_type(DroneType::Multirotor);
        let m = crate::calc::evaluate(&mr, &lib);
        assert!(!endurance_tip(&mr, &m).is_empty());
    }

    #[test]
    fn active_step_maps_core_tabs() {
        let mut p = Project::default();
        assert_eq!(active_step(&p, Tab::Mission), Some(StepId::Mission));
        assert_eq!(active_step(&p, Tab::Aero), Some(StepId::Aero));
        p.set_ui_level(UiLevel::Expert);
        assert_eq!(active_step(&p, Tab::Aero), Some(StepId::Aero));
        assert_eq!(active_step(&p, Tab::WindTunnel), None);
        assert_eq!(active_step(&p, Tab::RfEmi), None);
        assert_eq!(active_step(&p, Tab::Downwash), None);
        assert_eq!(active_step(&p, Tab::Topology), None);
        assert_eq!(active_step(&p, Tab::ThrustStand), None);
        assert_eq!(active_step(&p, Tab::Swarm), None);
        assert_eq!(active_step(&p, Tab::Competition), None);
    }

    #[test]
    fn whatif_sandbox_defaults_off_and_renders_for_both_platforms() {
        let state = ShellState::new(ThemeChoice::Dark);
        assert!(!state.show_sandbox);

        for dt in [DroneType::FixedWingConventional, DroneType::Multirotor] {
            let ctx = egui::Context::default();
            let mut app = App::new_headless(&ctx, dt);
            app.shell.show_sandbox = true;
            let mut input = egui::RawInput::default();
            input.screen_rect = Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1000.0, 200.0),
            ));
            let mut out = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default().show(ui, |ui| app.draw_whatif_sandbox(ui));
            });
            out.textures_delta.clear();
        }
    }
}
