// SPDX-License-Identifier: AGPL-3.0-or-later
//! Tasarım dili: renk, boşluk, köşe ve yazı boyutu tokenları; açık ve koyu tema.
//!
//! Tüm yeni arayüz kodu renkleri doğrudan `Color32::from_rgb` ile değil, buradaki
//! [`Tokens`] üzerinden alır: `let tk = theme::tokens(ui);`. `egui::Style` kurulumu tek yerden
//! ([`install`]) yapılır; iki tema da önceden kurulur, geçiş yalnızca tema tercihini değiştirir.
//! Kontrast oranları birim testlerle denetlenir (WCAG AA: metin ≥ 4.5, büyük metin/simge ≥ 3).
use egui::{Color32, CornerRadius, FontId, Margin, Stroke, TextStyle, Theme};
use serde::{Deserialize, Serialize};

/// Kullanıcının tema seçimi (ayarlarda saklanır).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ThemeChoice {
    #[default]
    Dark,
    Light,
}

impl ThemeChoice {
    pub fn theme(self) -> Theme {
        match self {
            ThemeChoice::Dark => Theme::Dark,
            ThemeChoice::Light => Theme::Light,
        }
    }

    pub fn toggled(self) -> Self {
        match self {
            ThemeChoice::Dark => ThemeChoice::Light,
            ThemeChoice::Light => ThemeChoice::Dark,
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Boşluk, köşe ve yazı boyutu ölçekleri (temadan bağımsız)
// ---------------------------------------------------------------------------------------------

/// 4 px tabanlı boşluk ölçeği.
pub mod space {
    pub const XS: f32 = 4.0;
    pub const S: f32 = 8.0;
    pub const M: f32 = 12.0;
    pub const L: f32 = 16.0;
    pub const XL: f32 = 24.0;
}

/// Köşe yarıçapları (egui 0.37: `CornerRadius` alanları `u8`).
pub mod radius {
    pub const S: u8 = 6;
    pub const M: u8 = 9;
    pub const L: u8 = 12;
}

/// Yazı boyutları (pt).
pub mod font {
    pub const CAPTION: f32 = 11.5;
    pub const BODY: f32 = 13.0;
    pub const SUBHEAD: f32 = 14.5;
    pub const HEADING: f32 = 17.0;
    pub const METRIC: f32 = 21.0;
}

pub fn corner(r: u8) -> CornerRadius {
    CornerRadius::same(r)
}

/// `Margin::same` egui 0.37'de `i8` alır.
pub fn margin(px: f32) -> Margin {
    Margin::same(px.round().clamp(0.0, 127.0) as i8)
}

// ---------------------------------------------------------------------------------------------
// Renk tokenları
// ---------------------------------------------------------------------------------------------

/// Bir temanın anlamsal renkleri. Alan adları kullanım yerini anlatır, renk adını değil.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tokens {
    pub dark: bool,
    /// Pencere/panel zemini.
    pub bg: Color32,
    /// Kart, grup ve açılır pencere yüzeyi.
    pub surface: Color32,
    /// Girdi kutusu, üzerine gelinmiş satır, ikincil yüzey.
    pub surface_alt: Color32,
    /// En koyu/en açık zemin (metin kutusu içi).
    pub extreme: Color32,
    pub border: Color32,
    pub border_strong: Color32,
    pub text: Color32,
    pub text_weak: Color32,
    /// Tek vurgu rengi (seçili adım, bağlantı, odak).
    pub accent: Color32,
    /// Vurgu rengi zemin olarak kullanıldığında (üzerinde `on_accent` metni).
    pub accent_fill: Color32,
    pub on_accent: Color32,
    /// Vurgunun çok açık/çok koyu tonu (seçili satır zemini).
    pub accent_soft: Color32,
    pub success: Color32,
    pub warning: Color32,
    pub danger: Color32,
    pub info: Color32,
    /// Durum renklerinin zemin tonları (rozet/şerit arka planı).
    pub success_soft: Color32,
    pub warning_soft: Color32,
    pub danger_soft: Color32,
    pub info_soft: Color32,
    /// 3D/2D görünüm zemini ve ızgarası.
    pub viewport_bg: Color32,
    pub viewport_grid: Color32,
    pub viewport_grid_major: Color32,
}

/// Aero Carbon Studio (koyu tema): derin karbon-obsidyen zemin, katmanlı kokpit panelleri,
/// soğuk çelik kenarlıklar ve elektrik gök-camgöbeği vurgu.
pub const DARK: Tokens = Tokens {
    dark: true,
    bg: Color32::from_rgb(11, 15, 23),
    surface: Color32::from_rgb(17, 24, 39),
    surface_alt: Color32::from_rgb(22, 32, 51),
    extreme: Color32::from_rgb(7, 10, 16),
    border: Color32::from_rgb(37, 53, 77),
    border_strong: Color32::from_rgb(66, 90, 124),
    text: Color32::from_rgb(241, 245, 249),
    text_weak: Color32::from_rgb(148, 163, 184),
    accent: Color32::from_rgb(56, 189, 248),
    accent_fill: Color32::from_rgb(14, 165, 233),
    on_accent: Color32::from_rgb(7, 12, 20),
    accent_soft: Color32::from_rgb(14, 42, 68),
    success: Color32::from_rgb(52, 211, 153),
    warning: Color32::from_rgb(251, 191, 36),
    danger: Color32::from_rgb(248, 113, 113),
    info: Color32::from_rgb(125, 211, 252),
    success_soft: Color32::from_rgb(12, 48, 38),
    warning_soft: Color32::from_rgb(56, 42, 14),
    danger_soft: Color32::from_rgb(62, 22, 28),
    info_soft: Color32::from_rgb(16, 42, 64),
    viewport_bg: Color32::from_rgb(13, 20, 32),
    viewport_grid: Color32::from_rgb(26, 37, 56),
    viewport_grid_major: Color32::from_rgb(41, 58, 84),
};

/// Aero Daylight Studio (açık tema): soğuk teknik çizim kağıdı zemini, saf beyaz kartlar,
/// rafine arduvaz kenarlıklar ve derin havacılık kobaltı vurgu.
pub const LIGHT: Tokens = Tokens {
    dark: false,
    bg: Color32::from_rgb(242, 246, 251),
    surface: Color32::from_rgb(255, 255, 255),
    surface_alt: Color32::from_rgb(232, 239, 248),
    extreme: Color32::from_rgb(255, 255, 255),
    border: Color32::from_rgb(214, 224, 238),
    border_strong: Color32::from_rgb(138, 154, 176),
    text: Color32::from_rgb(15, 23, 42),
    text_weak: Color32::from_rgb(71, 85, 105),
    accent: Color32::from_rgb(3, 105, 161),
    accent_fill: Color32::from_rgb(3, 105, 161),
    on_accent: Color32::from_rgb(255, 255, 255),
    accent_soft: Color32::from_rgb(224, 242, 254),
    success: Color32::from_rgb(4, 120, 87),
    warning: Color32::from_rgb(154, 82, 0),
    danger: Color32::from_rgb(185, 28, 28),
    info: Color32::from_rgb(29, 98, 168),
    success_soft: Color32::from_rgb(220, 246, 236),
    warning_soft: Color32::from_rgb(254, 243, 218),
    danger_soft: Color32::from_rgb(254, 230, 230),
    info_soft: Color32::from_rgb(224, 238, 252),
    viewport_bg: Color32::from_rgb(235, 241, 248),
    viewport_grid: Color32::from_rgb(212, 223, 236),
    viewport_grid_major: Color32::from_rgb(184, 200, 220),
};

pub fn tokens_for(theme: Theme) -> &'static Tokens {
    match theme {
        Theme::Dark => &DARK,
        Theme::Light => &LIGHT,
    }
}

/// Bu karede etkin temanın tokenları.
pub fn tokens(ui: &egui::Ui) -> &'static Tokens {
    tokens_for(ui.ctx().theme())
}

pub fn tokens_ctx(ctx: &egui::Context) -> &'static Tokens {
    tokens_for(ctx.theme())
}

// ---------------------------------------------------------------------------------------------
// egui Style kurulumu
// ---------------------------------------------------------------------------------------------

/// Verilen tokenlardan tam bir `egui::Style` üretir (saf; testlerde de kullanılır).
pub fn build_style(base: &egui::Style, tk: &Tokens) -> egui::Style {
    let mut s = base.clone();
    s.spacing.item_spacing = egui::vec2(space::S, 5.0);
    s.spacing.button_padding = egui::vec2(8.0, 4.0);
    s.spacing.window_margin = margin(space::M);
    s.spacing.menu_margin = margin(6.0);
    s.spacing.interact_size.y = 22.0;

    s.text_styles
        .insert(TextStyle::Small, FontId::proportional(10.5));
    s.text_styles
        .insert(TextStyle::Body, FontId::proportional(font::BODY));
    s.text_styles
        .insert(TextStyle::Button, FontId::proportional(font::BODY));
    s.text_styles
        .insert(TextStyle::Heading, FontId::proportional(font::HEADING));
    s.text_styles
        .insert(TextStyle::Monospace, FontId::monospace(12.5));

    let mut v = if tk.dark {
        egui::Visuals::dark()
    } else {
        egui::Visuals::light()
    };
    v.dark_mode = tk.dark;
    v.panel_fill = tk.bg;
    v.window_fill = tk.surface;
    v.window_stroke = Stroke::new(1.0, tk.border);
    v.window_corner_radius = corner(radius::L);
    v.menu_corner_radius = corner(radius::M);
    v.faint_bg_color = tk.surface_alt;
    v.extreme_bg_color = tk.extreme;
    v.code_bg_color = tk.surface_alt;
    v.hyperlink_color = tk.accent;
    v.warn_fg_color = tk.warning;
    v.error_fg_color = tk.danger;
    v.striped = true;
    v.selection.bg_fill = tk.accent_soft;
    v.selection.stroke = Stroke::new(1.0, tk.accent);

    let w = &mut v.widgets;
    w.noninteractive.bg_fill = tk.surface;
    w.noninteractive.weak_bg_fill = tk.surface;
    w.noninteractive.bg_stroke = Stroke::new(1.0, tk.border);
    w.noninteractive.fg_stroke = Stroke::new(1.0, tk.text);
    w.noninteractive.corner_radius = corner(radius::M);

    w.inactive.bg_fill = tk.surface_alt;
    w.inactive.weak_bg_fill = tk.surface_alt;
    w.inactive.bg_stroke = Stroke::new(1.0, tk.border);
    w.inactive.fg_stroke = Stroke::new(1.0, tk.text);
    w.inactive.corner_radius = corner(radius::S);

    w.hovered.bg_fill = tk.surface_alt;
    w.hovered.weak_bg_fill = tk.surface_alt;
    w.hovered.bg_stroke = Stroke::new(1.0, tk.border_strong);
    w.hovered.fg_stroke = Stroke::new(1.5, tk.text);
    w.hovered.corner_radius = corner(radius::S);

    w.active.bg_fill = tk.accent_soft;
    w.active.weak_bg_fill = tk.accent_soft;
    w.active.bg_stroke = Stroke::new(1.0, tk.accent);
    w.active.fg_stroke = Stroke::new(1.5, tk.text);
    w.active.corner_radius = corner(radius::S);

    w.open.bg_fill = tk.surface_alt;
    w.open.weak_bg_fill = tk.surface_alt;
    w.open.bg_stroke = Stroke::new(1.0, tk.accent);
    w.open.fg_stroke = Stroke::new(1.0, tk.text);
    w.open.corner_radius = corner(radius::S);

    s.visuals = v;
    s
}

/// İki temanın stilini kurar ve tercihi uygular. Uygulama açılışında ve tema değişince çağrılır.
pub fn install(ctx: &egui::Context, choice: ThemeChoice) {
    let base = ctx.style_of(Theme::Dark);
    ctx.set_style_of(Theme::Dark, build_style(&base, &DARK));
    let base = ctx.style_of(Theme::Light);
    ctx.set_style_of(Theme::Light, build_style(&base, &LIGHT));
    ctx.set_theme(choice.theme());
}

/// Durum (önem) için ön plan rengi.
pub fn status_color(tk: &Tokens, s: crate::ui::components::Status) -> Color32 {
    use crate::ui::components::Status;
    match s {
        Status::Neutral => tk.text,
        Status::Ok => tk.success,
        Status::Warn => tk.warning,
        Status::Err => tk.danger,
        Status::Info => tk.info,
    }
}

/// Durum için zemin rengi (rozet, şerit).
pub fn status_soft(tk: &Tokens, s: crate::ui::components::Status) -> Color32 {
    use crate::ui::components::Status;
    match s {
        Status::Neutral => tk.surface_alt,
        Status::Ok => tk.success_soft,
        Status::Warn => tk.warning_soft,
        Status::Err => tk.danger_soft,
        Status::Info => tk.info_soft,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::components::format::contrast_ratio;

    fn rgb(c: Color32) -> [u8; 3] {
        [c.r(), c.g(), c.b()]
    }

    fn check(tk: &Tokens) {
        let name = if tk.dark { "koyu" } else { "açık" };
        // Gövde metni tüm zeminlerde AA (4.5).
        for (zemin_adi, zemin) in [
            ("bg", tk.bg),
            ("surface", tk.surface),
            ("surface_alt", tk.surface_alt),
        ] {
            let r = contrast_ratio(rgb(tk.text), rgb(zemin));
            assert!(r >= 7.0, "{name}: text/{zemin_adi} = {r:.2}");
            let r = contrast_ratio(rgb(tk.text_weak), rgb(zemin));
            assert!(r >= 4.5, "{name}: text_weak/{zemin_adi} = {r:.2}");
        }
        // Durum renkleri metin olarak kullanılır: kart/panel zemininde AA.
        for (ad, c) in [
            ("accent", tk.accent),
            ("success", tk.success),
            ("warning", tk.warning),
            ("danger", tk.danger),
            ("info", tk.info),
        ] {
            for zemin in [tk.bg, tk.surface] {
                let r = contrast_ratio(rgb(c), rgb(zemin));
                assert!(r >= 4.5, "{name}: {ad} = {r:.2}");
            }
        }
        // Rozetler: durum rengi kendi yumuşak zemininde AA.
        for (ad, c, z) in [
            ("success", tk.success, tk.success_soft),
            ("warning", tk.warning, tk.warning_soft),
            ("danger", tk.danger, tk.danger_soft),
            ("info", tk.info, tk.info_soft),
            ("accent", tk.accent, tk.accent_soft),
        ] {
            let r = contrast_ratio(rgb(c), rgb(z));
            assert!(r >= 4.5, "{name}: {ad}/soft = {r:.2}");
        }
        // Vurgu düğmesi metni.
        let r = contrast_ratio(rgb(tk.on_accent), rgb(tk.accent_fill));
        assert!(r >= 4.5, "{name}: on_accent = {r:.2}");
        // Kenarlık zeminden ayırt edilir (dekoratif, ≥ 1.3).
        let r = contrast_ratio(rgb(tk.border_strong), rgb(tk.bg));
        assert!(r >= 2.0, "{name}: border_strong = {r:.2}");
    }

    #[test]
    fn theme_tokens_meet_contrast_targets() {
        check(&DARK);
        check(&LIGHT);
    }

    #[test]
    fn build_style_applies_tokens_for_both_themes() {
        let base = egui::Style::default();
        let d = build_style(&base, &DARK);
        assert!(d.visuals.dark_mode);
        assert_eq!(d.visuals.panel_fill, DARK.bg);
        assert_eq!(d.visuals.hyperlink_color, DARK.accent);
        let l = build_style(&base, &LIGHT);
        assert!(!l.visuals.dark_mode);
        assert_eq!(l.visuals.panel_fill, LIGHT.bg);
        assert_eq!(l.visuals.widgets.inactive.corner_radius, corner(radius::S));
    }

    #[test]
    fn install_switches_theme() {
        let ctx = egui::Context::default();
        install(&ctx, ThemeChoice::Light);
        assert_eq!(ctx.theme(), Theme::Light);
        assert_eq!(tokens_ctx(&ctx).bg, LIGHT.bg);
        install(&ctx, ThemeChoice::Dark);
        assert_eq!(ctx.theme(), Theme::Dark);
        assert_eq!(ThemeChoice::Dark.toggled(), ThemeChoice::Light);
    }

    #[test]
    fn margin_clamps_to_i8() {
        assert_eq!(margin(8.0), Margin::same(8));
        assert_eq!(margin(500.0), Margin::same(127));
        assert_eq!(margin(-3.0), Margin::same(0));
    }

    #[test]
    fn studio_surfaces_and_radii_are_layered() {
        assert_eq!(radius::S, 6);
        assert_eq!(radius::M, 9);
        assert_eq!(radius::L, 12);
        for tk in [&DARK, &LIGHT] {
            assert_ne!(tk.bg, tk.surface);
            assert_ne!(tk.surface, tk.surface_alt);
        }
    }
}
