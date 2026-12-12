// SPDX-License-Identifier: AGPL-3.0-or-later
//! Başsız taşma ölçümü: sol ve sağ panelde çizilen hiçbir şekil/widget panel dikdörtgeninin
//! dışına çıkmaz (±1 px) ve panel kareler boyunca büyüyüp ekrandan kaçmaz.
//!
//! Hata geçmişi: sağ paneldeki kartların içeriği kart genişliğini aşıyordu; yalnız dikey
//! kaydırılan `ScrollArea` yatayda içeriğe göre genişleyip paneli her karede büyüttü ve panel
//! sağ kenardan taştı (içerik soldan kırpıldı, başlık görünmedi).
use crate::project::{DroneType, UiLevel, WizardStepState};
use crate::ui::wizard;
use crate::ui::{App, Tab};
use egui::{Rect, pos2, vec2};

const TOL: f32 = 1.0;

struct Measured {
    shapes: Vec<egui::epaint::ClippedShape>,
    widgets: Vec<Rect>,
    /// Etkileşimli (tıklanır/sürüklenir, etkin) widget'lar.
    interactive: Vec<Rect>,
    /// Sürüklenebilen (DragValue, kaydırıcı, metin kutusu) etkin widget'lar.
    draggable: Vec<Rect>,
}

/// `frames` kare çizer; son karenin şekillerini ve widget dikdörtgenlerini döndürür.
fn run(app: &mut App, ctx: &egui::Context, size: egui::Vec2, frames: usize) -> Measured {
    let mut last = Measured {
        shapes: Vec::new(),
        widgets: Vec::new(),
        interactive: Vec::new(),
        draggable: Vec::new(),
    };
    // Saat ölçümler arasında ileri akar (geri gitmez); sağ panelin kayma animasyonu gibi kısa
    // geçişler bir karede biter, böylece ölçülen konum son konumdur.
    let t0 = ctx.input(|i| i.time);
    for i in 0..frames {
        let mut input = egui::RawInput::default();
        input.screen_rect = Some(Rect::from_min_size(pos2(0.0, 0.0), size));
        input.time = Some(t0 + (i + 1) as f64 * 0.25);
        let mut out = ctx.run_ui(input, |ui| app.frame_ui(ui));
        out.textures_delta.clear();
        last.shapes = out.shapes;
    }
    let all: Vec<egui::WidgetRect> = ctx.viewport(|v| {
        v.prev_pass
            .widgets
            .layers()
            .flat_map(|(_, rs)| rs.iter().cloned())
            .collect()
    });
    last.widgets = all.iter().map(|w| w.rect).collect();
    last.interactive = all
        .iter()
        .filter(|w| w.enabled && (w.sense.senses_click() || w.sense.senses_drag()))
        .map(|w| w.rect)
        .collect();
    last.draggable = all
        .iter()
        .filter(|w| w.enabled && w.sense.senses_drag())
        .map(|w| w.rect)
        .collect();
    last
}

/// Sol paneldeki girdi alanında gerçek bir girdi var mı? Sürüklenebilen bir denetim (sayı kutusu,
/// kaydırıcı, metin kutusu) ya da dar bir tıklanabilir denetim (seçenek etiketi, düğme, onay
/// kutusu). Tam genişlikteki tıklanabilir şeyler (katlanabilir başlıklar) sayılmaz.
fn has_real_input(inputs: Rect, m: &Measured) -> bool {
    let inside = |r: &Rect| r.width() >= 4.0 && inputs.expand(1.0).contains_rect(*r);
    m.draggable.iter().any(inside)
        || m.interactive
            .iter()
            .any(|r| inside(r) && r.width() <= inputs.width() * 0.7)
}

fn inside(outer: Rect, r: Rect) -> bool {
    inside_x(outer, r) && r.min.y >= outer.min.y - TOL && r.max.y <= outer.max.y + TOL
}

/// Yalnız yatay: paneller dikey kaydırılır, dikey taşma (kaydırılan içerik) olağandır.
fn inside_x(outer: Rect, r: Rect) -> bool {
    r.min.x >= outer.min.x - TOL && r.max.x <= outer.max.x + TOL
}

/// Panelin içindeki hiçbir şey dışarı taşmamalı. Döndürülen liste taşan öğeleri anlatır.
fn overflows(panel: Rect, m: &Measured) -> Vec<String> {
    let mut bad = Vec::new();
    // Şekiller: kırpma alanı panele ait olanlar (panelin kendi çerçevesi/çizgileri hariç).
    for cs in &m.shapes {
        let clip = cs.clip_rect;
        if clip.width() > panel.width() + 2.0 * TOL || !inside(panel.expand(TOL), clip) {
            continue;
        }
        let b = cs.shape.visual_bounding_rect();
        // Tamamen kırpılmış (görünmeyen) şekiller ölçülmez.
        if !b.is_finite() || !clip.is_positive() || !b.intersects(clip) {
            continue;
        }
        if !inside_x(panel, b) {
            bad.push(format!(
                "şekil {b:?} panel {panel:?} {}",
                format!("{:?}", cs.shape)
                    .chars()
                    .take(300)
                    .collect::<String>()
            ));
        }
    }
    // Widget'lar: panelde başlayanlar yatayda tamamen panelde olmalı.
    for w in &m.widgets {
        // Panelin yeniden boyutlandırma tutamacı (6 px) kenarda durur; ölçüme girmez.
        // Merkez çalışma alanındaki geniş içerik (kapsam dışı) panele girmiş sayılmaz: yalnız
        // panelde başlayan widget'lar ölçülür.
        if w.width() >= 8.0
            && !w.contains_rect(panel)
            && w.min.x >= panel.min.x - TOL
            && w.min.x < panel.max.x
            && w.center().y >= panel.min.y
            && w.center().y <= panel.max.y
            && !inside_x(panel, *w)
        {
            bad.push(format!("widget {w:?} panel {panel:?}"));
        }
    }
    bad
}

fn app_for(dt: DroneType, ctx: &egui::Context) -> App {
    let mut app = App::new_headless(ctx, dt);
    // egui only has `Style::debug` with debug assertions.
    #[cfg(debug_assertions)]
    ctx.all_styles_mut(|s| s.debug.show_interactive_widgets = true);
    let n = wizard::steps_for(dt).len();
    app.project.step_states = vec![WizardStepState::Completed; n];
    app
}

fn check_frame(app: &mut App, ctx: &egui::Context, size: egui::Vec2, tag: &str) {
    let _ = run(app, ctx, size, 2);
    let rects_a = app.shell.panel_rects;
    let m = run(app, ctx, size, 1);
    let rects_b = app.shell.panel_rects;

    let right = rects_b.right.expect("sağ panel görünmeli");
    let left = rects_b.left.expect("sol panel görünmeli");
    let screen = Rect::from_min_size(pos2(0.0, 0.0), size);
    assert!(
        inside(screen, right),
        "{tag}: sağ panel ekranda değil {right:?}"
    );
    assert!(
        inside(screen, left),
        "{tag}: sol panel ekranda değil {left:?}"
    );
    assert!(
        (right.width() - super::layout::RIGHT_DEFAULT).abs() <= TOL,
        "{tag}: sağ panel genişliği {} (varsayılan {}) olmalı",
        right.width(),
        super::layout::RIGHT_DEFAULT
    );
    // Kareler arasında büyümez/kaymaz.
    assert_eq!(rects_a.right, rects_b.right, "{tag}: sağ panel kayıyor");
    assert_eq!(rects_a.left, rects_b.left, "{tag}: sol panel kayıyor");

    let bad = overflows(right, &m);
    assert!(
        bad.is_empty(),
        "{tag} SAĞ panel taşıyor: {:#?}",
        &bad[..bad.len().min(6)]
    );
    let bad = overflows(left, &m);
    assert!(
        bad.is_empty(),
        "{tag} SOL panel taşıyor: {:#?}",
        &bad[..bad.len().min(6)]
    );
}

/// Her tür × rehberli sekme × {Basit, Gelişmiş} × {1280, 1600, 1920} px: panik yok, sol ve
/// sağ panelde hiçbir şekil/widget panelden taşmıyor, panel kaymıyor ve girdi olan sekmelerde
/// sol paneldeki girdi alanında en az bir gerçek (etkileşimli) girdi var.
#[test]
fn every_step_fits_panels_and_has_left_inputs_for_every_type_mode_and_width() {
    for dt in DroneType::ALL {
        for level in [UiLevel::Simple, UiLevel::Advanced] {
            for width in [1280.0_f32, 1600.0, 1920.0] {
                let ctx = egui::Context::default();
                let mut app = app_for(dt, &ctx);
                // Çok uyarılı durum (adım kilidini bozmadan): uyarı satırları ve rozetler de
                // ölçülür.
                #[cfg(debug_assertions)]
                ctx.all_styles_mut(|s| s.debug.show_interactive_widgets = false);
                app.project.p_max_elec = 30.0;
                app.project.set_ui_level(level);
                // Core design tabs (those with step inputs); the analysis tabs are measured in
                // `nav_and_tabs_fit_panels_at_every_level`.
                let core: Vec<Tab> = super::nav::guided_tabs(&app.project)
                    .into_iter()
                    .filter(|t| {
                        super::super::steps::has_inputs(super::super::steps::screen_for_tab(*t, dt))
                    })
                    .collect();
                assert!(core.len() >= 4, "{dt:?} {level:?}");
                for tab in core {
                    app.tab = tab;
                    let tag = format!("{dt:?} {level:?} w={width} tab={tab:?}");
                    let size = vec2(width, 900.0);
                    check_frame(&mut app, &ctx, size, &tag);
                    let inputs = app
                        .shell
                        .panel_rects
                        .inputs
                        .unwrap_or_else(|| panic!("{tag}: girdi alanı yok"));
                    let m = run(&mut app, &ctx, size, 1);
                    assert!(
                        has_real_input(inputs, &m),
                        "{tag}: sol panelde etkileşimli girdi yok"
                    );
                    assert_eq!(app.tab, tab, "{tag}: sekme korunmalı");
                }
            }
        }
    }
}

/// Her seviyede (Basit, Gelişmiş, Uzman): gezinme ve görünür tüm sekmeler panik ve taşma olmadan çizilir.
#[test]
fn nav_and_tabs_fit_panels_at_every_level() {
    for dt in DroneType::ALL {
        for level in UiLevel::ALL {
            let ctx = egui::Context::default();
            let mut app = app_for(dt, &ctx);
            app.project.set_ui_level(level);
            for tab in Tab::tabs_for_level(dt, level) {
                app.tab = tab;
                let tag = format!("{dt:?} {level:?} {tab:?}");
                check_frame(&mut app, &ctx, vec2(1600.0, 900.0), &tag);
            }
        }
    }
}

/// Dar panelde tek, geniş panelde iki sütun; kart genişliği sütuna göre bölünür.
#[test]
fn right_panel_width_limits_are_sane() {
    use super::layout::*;
    assert_eq!((RIGHT_MIN, RIGHT_DEFAULT, RIGHT_MAX), (300.0, 360.0, 520.0));
}

/// Uzun sekme adı ("Multirotor (Çerçeve & Motor)") dar listede "…" ile kısalır; tam ad ipucundadır.
#[test]
fn long_step_titles_are_elided_in_the_list() {
    let ctx = egui::Context::default();
    let mut app = app_for(DroneType::Multirotor, &ctx);
    app.tab = Tab::Multirotor;
    // Narrow enough that left panel shrinks toward LEFT_MIN (240 px).
    let m = run(&mut app, &ctx, vec2(900.0, 900.0), 3);
    let mut found = false;
    for cs in &m.shapes {
        if let egui::epaint::Shape::Text(t) = &cs.shape {
            if t.galley.elided && t.galley.text().starts_with("Multirotor") {
                found = true;
            }
        }
    }
    assert!(found, "uzun sekme adı '…' ile kısalmalı");
}

/// Varsayılan tercihlerle (sol adım listesi kapalı) yaygın pencere genişliklerinde sağ analiz
/// paneli görünür ve üst çubuğun hiçbir öğesi ekran dışına taşmaz ("Analiz" düğmesi erişilebilir).
#[test]
fn default_layout_shows_analysis_and_top_bar_fits() {
    for width in [1100.0_f32, 1250.0, 1280.0, 1366.0, 1563.0, 1920.0] {
        for level in UiLevel::ALL {
            let ctx = egui::Context::default();
            let mut app = App::new_headless(&ctx, DroneType::FixedWingConventional);
            app.project.set_ui_level(level);
            let size = vec2(width, 900.0);
            let m = run(&mut app, &ctx, size, 4);
            let tag = format!("w={width} {level:?}");
            assert!(
                app.shell.panel_rects.right.is_some(),
                "{tag}: sağ panel yok"
            );
            let top_bar_overflow: Vec<_> = m
                .widgets
                .iter()
                .filter(|r| r.max.y <= 36.0 && r.width() >= 4.0 && r.max.x > width + 1.0)
                .collect();
            assert!(
                top_bar_overflow.is_empty(),
                "{tag}: üst çubuk taşıyor {top_bar_overflow:?}"
            );
        }
    }
}

const SMALL: [egui::Vec2; 2] = [vec2(1024.0, 600.0), vec2(1280.0, 720.0)];

/// Durum çubuğunda hiçbir metin üst üste binmez; hata sayısı ve feragat ikisi de görünür.
#[test]
fn status_bar_texts_never_overlap_on_small_screens() {
    for size in SMALL {
        let ctx = egui::Context::default();
        let mut app = app_for(DroneType::FixedWingConventional, &ctx);
        #[cfg(debug_assertions)]
        ctx.all_styles_mut(|s| s.debug.show_interactive_widgets = false);
        app.project.p_max_elec = 30.0;
        let m = run(&mut app, &ctx, size, 4);
        let bar = app.shell.panel_rects.status.expect("durum çubuğu");
        let texts: Vec<(String, Rect)> = m
            .shapes
            .iter()
            .filter_map(|cs| match &cs.shape {
                egui::Shape::Text(t) if bar.contains(t.visual_bounding_rect().center()) => {
                    Some((t.galley.text().to_string(), t.visual_bounding_rect()))
                }
                _ => None,
            })
            .collect();
        let disc = super::t("status_disclaimer").to_string();
        assert!(
            texts.iter().any(|(s, _)| *s == disc),
            "{size:?}: feragat yok"
        );
        assert!(
            texts
                .iter()
                .any(|(s, _)| (0..500)
                    .any(|n| *s == super::tf("status_err_count", &[n.to_string()]))),
            "{size:?}: hata sayısı gizlendi"
        );
        for (i, (sa, a)) in texts.iter().enumerate() {
            assert!(
                a.max.x <= size.x + TOL && bar.expand(TOL).contains_rect(*a),
                "{size:?}: '{sa}' taşıyor"
            );
            for (sb, b) in &texts[i + 1..] {
                assert!(
                    !a.shrink(0.5).intersects(b.shrink(0.5)),
                    "{size:?}: '{sa}' ile '{sb}' çakışıyor"
                );
            }
        }
    }
}

/// Gerçek tekerlek olayları: çalışma alanının en alttaki içeriği kaydırınca görüş alanına girer.
#[test]
fn workspace_wheel_scroll_reaches_last_content() {
    for size in SMALL {
        let ctx = egui::Context::default();
        let mut app = app_for(DroneType::FixedWingConventional, &ctx);
        app.project.set_ui_level(UiLevel::Advanced);
        app.tab = Tab::Competition;
        let _ = run(&mut app, &ctx, size, 3);
        let ws = app.shell.panel_rects.workspace.expect("çalışma alanı");
        let (y0, max) = app
            .shell
            .panel_rects
            .workspace_scroll
            .expect("kaydırma ölçümü");
        assert!(max > TOL, "{size:?}: içerik taşmıyor, test anlamsız");
        assert!(y0 <= TOL, "{size:?}: kaydırma baştan başlamalı ({y0})");
        for _ in 0..40 {
            let mut input = egui::RawInput::default();
            input.screen_rect = Some(Rect::from_min_size(pos2(0.0, 0.0), size));
            input.time = Some(ctx.input(|i| i.time) + 0.1);
            input.events = vec![
                egui::Event::PointerMoved(ws.center()),
                egui::Event::MouseWheel {
                    source: egui::MouseWheelSource::Wheel,
                    unit: egui::MouseWheelUnit::Point,
                    delta: vec2(0.0, -300.0),
                    modifiers: Default::default(),
                    phase: egui::TouchPhase::Move,
                },
            ];
            let mut output = ctx.run_ui(input, |ui| app.frame_ui(ui));
            output.textures_delta.clear();
        }
        let _ = run(&mut app, &ctx, size, 6);
        let (y, max) = app
            .shell
            .panel_rects
            .workspace_scroll
            .expect("kaydırma ölçümü");
        assert!(max > TOL, "{size:?}: içerik taşmıyor ({max})");
        assert!(y >= max - TOL, "{size:?}: tekerlek sona ulaşmadı {y}/{max}");
    }
}
