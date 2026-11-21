// SPDX-License-Identifier: AGPL-3.0-or-later
//! Merkez görünüm: aracın canlı 3D modeli (CAD tarzı kamera), 2D şemaya geçiş ve (adım
//! sağlıyorsa) adıma özgü grafik (kısıt diyagramı, polar, güç eğrisi, kütle payları...).
//!
//! - Sahne `geom3d` ile parametrelerden üretilir; proje değişince (yalnız o zaman) yenilenir.
//! - Çizim `gl.rs` içindeki küçük gölgelendiriciyle `egui::PaintCallback` üzerinden yapılır.
//! - Kamera matematiği `camera.rs` içinde saf ve testlidir; burada yalnız fare/dokunmatik
//!   yüzey girdisi kameraya bağlanır.
//! - GL kullanılamazsa (eski sürücü, gölgelendirici hatası) bir sonraki karede 2D şemaya
//!   sessizce düşülür.
pub mod camera;
pub mod gl;

use crate::calc::Model;
use crate::geom3d::{self, AircraftSpec, ControlRole, Mat4, PartKind, Scene, Vec3, ViewOptions};
use crate::i18n::{t, tf};
use crate::project::{DroneType, Project};
use crate::ui::components::format::fmt_length_m;
#[cfg(test)]
use crate::ui::components::format::fmt_mass_kg;
use crate::ui::components::{segmented, tool_button};
use crate::ui::theme::{self, Tokens, font, radius, space};
use camera::{OrbitCamera, Preset, Projection};
use egui::{Color32, Pos2, Rect, RichText, Sense, Stroke, Ui, vec2};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

/// Görünüm türü.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViewMode {
    Model3d,
    Schematic2d,
    /// Etkin adımın grafiği (adımın grafiği yoksa 3D model gösterilir; seçim korunur).
    Chart,
    /// Etkin adımın formülleri ve anlık değerlerle hesapları.
    Formulas,
}

/// Merkez görünüme adımın sağladığı grafik: seçici etiketi ve çizim fonksiyonu
/// (`draw(ui, yükseklik)`).
/// 3D model görünüm biçimi: dış yüzey, saydam yüzey + iç yapı, ya da parçaları ayırarak.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum DisplayStyle {
    #[default]
    Solid,
    Structure,
    Exploded,
}

/// 3D model boya ve yüzey kaplama stili.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Livery {
    #[default]
    Classic,
    Stealth,
    Racing,
    Arctic,
    Tactical,
}

impl Livery {
    pub const ALL: [Livery; 5] = [
        Self::Classic,
        Self::Stealth,
        Self::Racing,
        Self::Arctic,
        Self::Tactical,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Classic => t("ui.view.livery_classic"),
            Self::Stealth => t("ui.view.livery_stealth"),
            Self::Racing => t("ui.view.livery_racing"),
            Self::Arctic => t("ui.view.livery_arctic"),
            Self::Tactical => t("ui.view.livery_tactical"),
        }
    }

    /// Seçicide küçük önizleme noktası için temsilî renk.
    pub fn swatch(self) -> Color32 {
        match self {
            Self::Classic => Color32::from_rgb(158, 176, 202),
            Self::Stealth => Color32::from_rgb(30, 36, 48),
            Self::Racing => Color32::from_rgb(249, 115, 22),
            Self::Arctic => Color32::from_rgb(2, 132, 199),
            Self::Tactical => Color32::from_rgb(75, 86, 65),
        }
    }
}

pub struct ChartSpec<'a> {
    pub label: &'a str,
    pub draw: &'a mut dyn FnMut(&mut Ui, f32),
}

pub struct ViewportState {
    pub mode: ViewMode,
    pub style: DisplayStyle,
    pub livery: Livery,
    pub lighting: gl::LightingPreset,
    pub animate: bool,
    pub turntable: bool,
    pub show_flow: bool,
    anim_time: f32,
    flow_phase: f32,
    pub cam: OrbitCamera,
    goal: Option<OrbitCamera>,
    pub show_cg: bool,
    pub show_props: bool,
    pub show_grid: bool,
    pub show_diagnostics: bool,
    pub opts: ViewOptions,
    scene: Arc<Scene>,
    diagnostics: geom3d::Diagnostics3d,
    scene_version: u64,
    last_spec: Option<AircraftSpec>,
    /// Teşhis katmanının spec dışındaki girdileri (MAC, statik pay); değişirse yeniden kurulur.
    last_diag_key: Option<[u64; 2]>,
    last_type: Option<DroneType>,
    needs_fit: bool,
    grid: Arc<gl::GridData>,
    grid_key: Option<(i32, i32, i32, i32)>,
    renderer: Arc<Mutex<Option<gl::Renderer>>>,
    gl_failed: Arc<AtomicBool>,
    /// GL çizimi en az bir kez başarılı oldu mu (yalnız tanı amaçlı).
    gl_ok: Arc<AtomicBool>,
}

impl Default for ViewportState {
    fn default() -> Self {
        Self {
            mode: ViewMode::Model3d,
            style: DisplayStyle::Solid,
            livery: Livery::Classic,
            lighting: gl::LightingPreset::Studio,
            animate: false,
            turntable: false,
            show_flow: false,
            anim_time: 0.0,
            flow_phase: 0.0,
            cam: OrbitCamera::default(),
            goal: None,
            show_cg: true,
            show_props: true,
            show_grid: true,
            show_diagnostics: false,
            opts: ViewOptions::default(),
            scene: Arc::new(Scene::default()),
            diagnostics: geom3d::Diagnostics3d::default(),
            scene_version: 0,
            last_spec: None,
            last_diag_key: None,
            last_type: None,
            needs_fit: true,
            grid: Arc::new(gl::GridData::default()),
            grid_key: None,
            renderer: Arc::new(Mutex::new(None)),
            gl_failed: Arc::new(AtomicBool::new(false)),
            gl_ok: Arc::new(AtomicBool::new(false)),
        }
    }
}

impl ViewportState {
    pub fn gl_failed(&self) -> bool {
        self.gl_failed.load(Ordering::Relaxed)
    }

    pub fn scene(&self) -> &Scene {
        &self.scene
    }

    /// Proje değiştiyse sahneyi yeniden üretir. Tür değişince kamera yeniden sığdırılır.
    pub fn update_scene(&mut self, p: &Project, m: &Model) {
        let spec = geom3d::from_project(p, m, &self.opts);
        let diag_key = [m.wing.mac.to_bits(), m.stab.sm.to_bits()];
        if self.last_spec.as_ref() != Some(&spec) {
            let scene = geom3d::build(&spec);
            self.diagnostics = geom3d::build_diagnostics(p, m, &spec, &scene);
            self.cam.scene_radius = scene.radius();
            self.cam.sanitize();
            self.scene = Arc::new(scene);
            self.scene_version = self.scene_version.wrapping_add(1);
            self.last_spec = Some(spec);
            self.last_diag_key = Some(diag_key);
        } else if self.last_diag_key != Some(diag_key) {
            if let Some(spec) = self.last_spec.as_ref() {
                self.diagnostics = geom3d::build_diagnostics(p, m, spec, &self.scene);
            }
            self.last_diag_key = Some(diag_key);
        }
        if self.last_type != Some(p.drone_type) {
            self.last_type = Some(p.drone_type);
            self.needs_fit = true;
        }
    }

    fn fitted(&self, base: OrbitCamera, aspect: f32) -> OrbitCamera {
        let mut c = base;
        c.fit(self.scene.center(), self.scene.radius(), aspect);
        c
    }

    /// Hazır görünüme yumuşak geçiş (sığdırarak).
    pub fn go_preset(&mut self, p: Preset, aspect: f32) {
        let base = self.cam.with_preset(p);
        self.goal = Some(self.fitted(base, aspect));
    }

    pub fn fit(&mut self, aspect: f32) {
        self.goal = Some(self.fitted(self.cam, aspect));
    }

    /// Kameranın şu an hangi hazır görünümde olduğu (yaklaşık), araç çubuğu vurgusu için.
    pub fn current_preset(&self) -> Option<Preset> {
        let c = self.goal.unwrap_or(self.cam);
        Preset::ALL.into_iter().find(|p| {
            let (y, pt) = p.angles();
            camera::wrap_angle(c.yaw - y).abs() < 0.02 && (c.pitch - pt).abs() < 0.02
        })
    }

    fn ensure_grid(&mut self) {
        let s = &self.scene;
        let r = s.radius();
        let half = r * 2.2;
        let step = geom3d::grid::nice_step(half * 2.0, 24);
        let c = s.center();
        let z0 = s.bounds_min.z - r * 0.04;
        let key = (
            (c.x / step).round() as i32,
            (c.y / step).round() as i32,
            (half / step).round() as i32,
            (z0 * 1000.0).round() as i32,
        );
        if self.grid_key == Some(key) && !self.grid.minor.is_empty() {
            return;
        }
        let mut g = gl::GridData {
            version: self.grid.version.wrapping_add(1),
            ..Default::default()
        };
        for l in geom3d::grid::grid_lines(c.x, c.y, half, step, z0) {
            let dst = if l.major { &mut g.major } else { &mut g.minor };
            dst.push(l.a);
            dst.push(l.b);
        }
        self.grid = Arc::new(g);
        self.grid_key = Some(key);
    }
}

/// Parça türü renkleri (tema ve boya kaplamasına göre). Dış yüzey türleri
/// `Structure`/`Exploded` biçiminde yarı saydamdır; iç yapı yalnız o biçimlerde görünür.
pub fn part_colors_with_livery(
    tk: &Tokens,
    style: DisplayStyle,
    livery: Livery,
) -> Vec<(PartKind, [f32; 4])> {
    let c = |r, g, b| Color32::from_rgb(r, g, b);
    // Sıra: kanat, kuyruk, gövde, bom/kol, motor, pervane, iniş takımı, tekerlek, kontrol
    // yüzeyi, kaburga, kiriş, çerçeve.
    let (pal, canopy, battery, canopy_solid_a) = match livery {
        Livery::Classic => {
            let pal = if tk.dark {
                [
                    c(158, 176, 202),
                    c(138, 158, 186),
                    c(118, 130, 148),
                    c(96, 106, 122),
                    c(214, 160, 72),
                    c(74, 80, 92),
                    c(150, 158, 170),
                    c(52, 55, 62),
                    c(120, 176, 176),
                    c(222, 190, 128),
                    c(188, 196, 210),
                    c(196, 160, 104),
                ]
            } else {
                [
                    c(198, 210, 228),
                    c(178, 194, 216),
                    c(160, 170, 186),
                    c(124, 134, 150),
                    c(214, 150, 54),
                    c(58, 63, 74),
                    c(118, 126, 140),
                    c(38, 40, 46),
                    c(94, 158, 158),
                    c(190, 150, 84),
                    c(70, 80, 98),
                    c(176, 132, 74),
                ]
            };
            let canopy = if tk.dark {
                c(44, 62, 86)
            } else {
                c(38, 56, 82)
            };
            let battery = if tk.dark {
                c(44, 86, 142)
            } else {
                c(38, 74, 126)
            };
            (pal, canopy, battery, 0.72_f32)
        }
        Livery::Stealth => (
            [
                c(30, 36, 48),    // Wing: matte dark charcoal/carbon (#1E2430)
                c(54, 62, 74),    // Tail: gunmetal
                c(30, 36, 48),    // Body: matte dark charcoal/carbon (#1E2430)
                c(38, 43, 52),    // Boom/Arm: dark carbon
                c(218, 162, 56),  // Motor: amber-gold
                c(38, 42, 50),    // Prop: matte carbon
                c(68, 76, 88),    // Gear: gunmetal
                c(32, 34, 38),    // Wheel: dark rubber
                c(66, 76, 90),    // Control: gunmetal
                c(186, 152, 92),  // Rib
                c(140, 148, 162), // Spar
                c(164, 132, 82),  // Former
            ],
            c(18, 24, 34), // Deep smoked canopy
            c(34, 52, 78), // Dark tactical battery
            0.84_f32,
        ),
        Livery::Racing => (
            [
                c(241, 245, 249), // Wing: crisp competition white (#F1F5F9)
                c(249, 115, 22),  // Tail: vivid international orange (#F97316)
                c(249, 115, 22),  // Body: vivid international orange (#F97316)
                c(44, 48, 56),    // Boom/Arm: carbon
                c(224, 164, 52),  // Motor: anodized gold
                c(40, 44, 52),    // Prop: carbon
                c(146, 154, 166), // Gear: alloy silver
                c(36, 38, 44),    // Wheel: dark rubber
                c(251, 132, 38),  // Control: international orange accent
                c(214, 178, 112), // Rib
                c(82, 92, 108),   // Spar
                c(192, 148, 86),  // Former
            ],
            c(28, 38, 54), // Smoked racing canopy
            c(42, 78, 134),
            0.76_f32,
        ),
        Livery::Arctic => (
            [
                c(232, 238, 245), // Wing: aviation pearl-white (#E8EEF5)
                c(2, 132, 199),   // Tail: cobalt-blue (#0284C7)
                c(232, 238, 245), // Body: aviation pearl-white (#E8EEF5)
                c(172, 184, 198), // Boom/Arm: silver hardware
                c(196, 204, 214), // Motor: brushed silver
                c(52, 58, 68),    // Prop: graphite
                c(184, 194, 206), // Gear: silver hardware
                c(40, 44, 50),    // Wheel
                c(14, 148, 214),  // Control: cobalt-blue accent
                c(204, 172, 112), // Rib
                c(112, 128, 148), // Spar
                c(182, 146, 94),  // Former
            ],
            c(36, 66, 98), // Glacier blue-tinted canopy
            c(28, 96, 156),
            0.72_f32,
        ),
        Livery::Tactical => (
            [
                c(75, 86, 65),    // Wing: matte olive-drab (#4B5641)
                c(46, 53, 56),    // Tail: dark slate (#2E3538)
                c(75, 86, 65),    // Body: matte olive-drab (#4B5641)
                c(46, 53, 56),    // Boom/Arm: dark slate (#2E3538)
                c(148, 126, 78),  // Motor: matte bronze
                c(36, 40, 44),    // Prop: matte black-slate
                c(64, 70, 74),    // Gear: dark slate
                c(34, 36, 38),    // Wheel
                c(58, 66, 70),    // Control: dark slate accent
                c(184, 158, 104), // Rib
                c(104, 112, 118), // Spar
                c(162, 136, 88),  // Former
            ],
            c(26, 34, 38), // Dark tactical canopy
            c(54, 68, 56), // Olive-slate battery
            0.80_f32,
        ),
    };
    let nav_red = c(236, 56, 52);
    let nav_green = c(44, 214, 112);
    let see_through = style != DisplayStyle::Solid;
    let skin_a = if see_through { 0.30 } else { 1.0 };
    let canopy_a = if see_through { 0.28 } else { canopy_solid_a };
    let mut v = vec![
        (PartKind::Wing, gl::rgba(pal[0], skin_a)),
        (PartKind::Tail, gl::rgba(pal[1], skin_a)),
        (PartKind::Body, gl::rgba(pal[2], skin_a)),
        (PartKind::Control, gl::rgba(pal[8], skin_a)),
        (PartKind::Canopy, gl::rgba(canopy, canopy_a)),
        (PartKind::Boom, gl::rgba(pal[3], 1.0)),
        (PartKind::Arm, gl::rgba(pal[3], 1.0)),
        (PartKind::Motor, gl::rgba(pal[4], 1.0)),
        (PartKind::Prop, gl::rgba(pal[5], 1.0)),
        (PartKind::Gear, gl::rgba(pal[6], 1.0)),
        (PartKind::Wheel, gl::rgba(pal[7], 1.0)),
        (PartKind::Rotor, gl::rgba(tk.accent, 0.22)),
        (PartKind::Battery, gl::rgba(battery, 1.0)),
        (PartKind::NavRed, gl::rgba(nav_red, 1.0)),
        (PartKind::NavGreen, gl::rgba(nav_green, 1.0)),
    ];
    if see_through {
        v.extend([
            (PartKind::Rib, gl::rgba(pal[9], 1.0)),
            (PartKind::Spar, gl::rgba(pal[10], 1.0)),
            (PartKind::Former, gl::rgba(pal[11], 1.0)),
            (PartKind::Bay, gl::rgba(tk.accent, 0.85)),
        ]);
    }
    v
}

/// Parça türü renkleri (tema bazlı, klasik kaplama).
pub fn part_colors(tk: &Tokens, style: DisplayStyle) -> Vec<(PartKind, [f32; 4])> {
    part_colors_with_livery(tk, style, Livery::Classic)
}

/// Parça başına malzeme: `[pürüzlülük, metaliklik, malzeme_kimliği, detay_ölçeği]`.
/// `Livery::Stealth` seçiliyse dış yüzey ve karbon bileşenler mat/düşük-parıltılı ayarlanır.
pub fn part_materials_for_livery(is_multirotor: bool, livery: Livery) -> Vec<(PartKind, [f32; 4])> {
    let (wing_mat, body_mat, carbon_mat) = match livery {
        Livery::Stealth => (
            [0.66, 0.08, 1.0, 1.3],
            [0.64, 0.08, 1.0, 1.3],
            [0.52, 0.10, 1.0, 1.5],
        ),
        Livery::Tactical => (
            [0.58, 0.03, 0.0, 1.0],
            if is_multirotor {
                [0.48, 0.08, 1.0, 1.4]
            } else {
                [0.60, 0.03, 0.0, 1.0]
            },
            [0.42, 0.10, 1.0, 1.5],
        ),
        _ => (
            [0.38, 0.05, 0.0, 1.0],
            if is_multirotor {
                [0.28, 0.12, 1.0, 1.4]
            } else {
                [0.40, 0.05, 0.0, 1.0]
            },
            [0.26, 0.12, 1.0, 1.5],
        ),
    };
    vec![
        (PartKind::Wing, wing_mat),
        (PartKind::Tail, wing_mat),
        (PartKind::Control, wing_mat),
        (PartKind::Body, body_mat),
        (PartKind::Arm, carbon_mat),
        (PartKind::Boom, carbon_mat),
        (PartKind::Spar, carbon_mat),
        (PartKind::Canopy, [0.08, 0.05, 2.0, 1.0]),
        (PartKind::Motor, [0.20, 0.88, 3.0, 1.8]),
        (PartKind::Gear, [0.32, 0.65, 3.0, 1.2]),
        (PartKind::Prop, [0.34, 0.08, 1.0, 2.0]),
        (PartKind::Wheel, [0.88, 0.0, 4.0, 1.0]),
        (PartKind::Rib, [0.78, 0.0, 4.0, 1.0]),
        (PartKind::Former, [0.78, 0.0, 4.0, 1.0]),
        (PartKind::Bay, [0.55, 0.10, 4.0, 1.0]),
        (PartKind::Rotor, [0.25, 0.0, 4.0, 1.0]),
        (PartKind::Battery, [0.42, 0.05, 4.0, 1.0]),
        (PartKind::NavRed, [0.14, 0.0, 4.0, 1.0]),
        (PartKind::NavGreen, [0.14, 0.0, 4.0, 1.0]),
    ]
}

/// Parça başına malzeme (klasik kaplama).
pub fn part_materials_for(is_multirotor: bool) -> Vec<(PartKind, [f32; 4])> {
    part_materials_for_livery(is_multirotor, Livery::Classic)
}

/// Varsayılan (sabit kanat / VTOL) malzeme tablosu.
pub fn part_materials() -> Vec<(PartKind, [f32; 4])> {
    part_materials_for(false)
}

/// Patlatılmış görünüm: parça türünün kayması (sahne yarıçapının oranı). Dış yüzey yukarı,
/// kontrol yüzeyi yukarı-arkaya, iniş takımı aşağı; iç yapı yerinde kalır.
pub fn explode_offsets(scene_radius: f32) -> Vec<(PartKind, [f32; 3])> {
    let r = scene_radius;
    let up = |z: f32| [0.0, 0.0, z * r];
    vec![
        (PartKind::Wing, up(0.30)),
        (PartKind::Tail, up(0.30)),
        (PartKind::Body, up(0.30)),
        (PartKind::Canopy, up(0.42)),
        (PartKind::Battery, up(0.46)),
        (PartKind::NavRed, [0.0, 0.14 * r, 0.30 * r]),
        (PartKind::NavGreen, [0.0, -0.14 * r, 0.30 * r]),
        (PartKind::Control, [-0.12 * r, 0.0, 0.30 * r]),
        (PartKind::Gear, up(-0.22)),
        (PartKind::Wheel, up(-0.22)),
        (PartKind::Prop, up(0.18)),
        (PartKind::Rotor, up(0.18)),
        (PartKind::Motor, up(0.10)),
    ]
}

/// Builds live pre-flight control surface deflections and spinning propeller transforms for
/// the 3D viewport `Animate` preview mode.
pub fn build_preview_animation(
    scene: &Scene,
    t_sec: f32,
    offsets: &[(PartKind, [f32; 3])],
) -> gl::DynamicParts {
    let off_vec = |k: PartKind| {
        offsets
            .iter()
            .find(|(pk, _)| *pk == k)
            .map(|(_, o)| Vec3::new(o[0], o[1], o[2]))
            .unwrap_or(Vec3::ZERO)
    };
    let ctl_off = off_vec(PartKind::Control);
    let prop_off = off_vec(PartKind::Prop);

    let control_models = scene
        .controls
        .iter()
        .map(|c| {
            let deg = match c.role {
                ControlRole::Aileron => {
                    let sign = if c.is_right { 1.0_f32 } else { -1.0 };
                    sign * (t_sec * 2.2).sin() * 18.0
                }
                ControlRole::Flap => -0.5 * (1.0 - (t_sec * 1.1).cos()) * 22.0,
                ControlRole::Elevator => (t_sec * 1.7 + 0.8).sin() * 16.0,
                ControlRole::Rudder => (t_sec * 1.5 + 1.6).sin() * 18.0,
                ControlRole::Elevon => {
                    let roll = if c.is_right { 1.0_f32 } else { -1.0 } * (t_sec * 2.4).sin() * 0.5;
                    let pitch = (t_sec * 1.7).sin() * 0.6;
                    (pitch + roll).clamp(-1.0, 1.0) * 18.0
                }
                ControlRole::Ruddervator => {
                    let yaw = if c.is_right { -1.0_f32 } else { 1.0 } * (t_sec * 1.5).sin() * 0.5;
                    let pitch = (t_sec * 1.7).sin() * 0.6;
                    (pitch + yaw).clamp(-1.0, 1.0) * 18.0
                }
            };
            let rot = Mat4::rotation_around(c.hinge_pivot, c.hinge_axis, deg.to_radians());
            (Mat4::translation(ctl_off) * rot).to_cols_array()
        })
        .collect();

    let mut prop_models = Vec::with_capacity(scene.rotors.len());
    let mut disc_alphas = Vec::with_capacity(scene.rotors.len());
    for (idx, rp) in scene.rotors.iter().enumerate() {
        let dir = if idx.is_multiple_of(2) { 1.0_f32 } else { -1.0 };
        let ang = (t_sec * 22.0 * dir).rem_euclid(std::f32::consts::TAU);
        let rot = Mat4::rotation_around(rp.center, rp.axis, ang);
        prop_models.push((Mat4::translation(prop_off) * rot).to_cols_array());
        disc_alphas.push(0.85);
    }

    gl::DynamicParts {
        control_models,
        prop_models,
        disc_alphas,
    }
}

/// Köşe özeti: yalnız geometri boyutu (MTOW, askı gazı ve statik marj özet şeridindedir).
pub fn summary_text(p: &Project, m: &Model, scene: &Scene) -> String {
    if p.drone_type == DroneType::Multirotor {
        let size = fmt_length_m(p.mr_frame_size);
        format!(
            "{} {} · {}× {}",
            size,
            t("ui.view.frame"),
            p.mr_arm_count,
            p.mr_layout.label()
        )
    } else {
        let span = if p.b.is_finite() && p.b > 0.0 {
            p.b
        } else {
            (scene.bounds_max.y - scene.bounds_min.y) as f64
        };
        let ar = if m.wing.ar.is_finite() && m.wing.ar > 0.0 {
            format!("{:.1}", m.wing.ar)
        } else {
            "—".into()
        };
        format!(
            "{} {} · {}",
            fmt_length_m(span),
            t("ui.view.span"),
            tf("ui.view.ar_fmt", &[ar])
        )
    }
}

/// Kamera tabanlı ışık yönü (sol-üst-önden, sahneyle dönmez: her açıda okunur).
fn light_dir(cam: &OrbitCamera) -> Vec3 {
    let (right, up) = cam.basis();
    (cam.back_dir() * 0.75 + up * 0.55 - right * 0.35).normalized()
}

/// Görünümü çizer (araç çubuğu + tuval). `chart`: adımın grafiği (varsa seçicide üçüncü seçenek).
pub fn show(
    ui: &mut Ui,
    st: &mut ViewportState,
    p: &Project,
    m: &Model,
    chart: Option<ChartSpec>,
    formulas: Option<&mut dyn FnMut(&mut Ui)>,
    toolbar_extra: impl FnOnce(&mut Ui),
) {
    let tk = theme::tokens(ui);
    st.update_scene(p, m);
    let failed = st.gl_failed();
    // Kullanıcı "Grafik"i seçtiyse ama bu adımın grafiği yoksa 3D gösterilir (seçim korunur;
    // grafiği olan adıma dönünce grafik yeniden görünür).
    let shown = match (st.mode, chart.is_some(), formulas.is_some()) {
        (ViewMode::Chart, false, _) | (ViewMode::Formulas, _, false) => ViewMode::Model3d,
        (mode, _, _) => mode,
    };
    let shown = if failed && shown == ViewMode::Model3d {
        ViewMode::Schematic2d
    } else {
        shown
    };

    // --- Araç çubuğu ---
    let mut preset_req: Option<Preset> = None;
    let mut fit_req = false;
    let avail_w = ui.available_width();
    let aspect_guess = (avail_w / ui.available_height().max(1.0)).max(0.2);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = space::S - 2.0;
        let mut mode = shown;
        let mut opts = vec![
            (
                ViewMode::Model3d,
                t("ui.view.mode_3d"),
                t("ui.view.mode_3d_tip"),
            ),
            (
                ViewMode::Schematic2d,
                t("ui.view.mode_2d"),
                t("ui.view.mode_2d_tip"),
            ),
        ];
        if let Some(c) = chart.as_ref() {
            opts.push((ViewMode::Chart, t("ui.view.mode_chart"), c.label));
        }
        if formulas.is_some() {
            opts.push((
                ViewMode::Formulas,
                t("ui.view.mode_formulas"),
                t("ui.view.mode_formulas_tip"),
            ));
        }
        if segmented(ui, &mut mode, &opts) && !(failed && mode == ViewMode::Model3d) {
            st.mode = mode;
        }
        if let (ViewMode::Chart, Some(c)) = (shown, chart.as_ref()) {
            ui.separator();
            ui.label(
                RichText::new(c.label)
                    .size(font::CAPTION)
                    .strong()
                    .color(tk.text),
            );
        }
        if shown == ViewMode::Model3d {
            ui.separator();
            // Tek satır: sık kullanılan "Sığdır" görünür; kamera, katmanlar ve görünüş tek
            // "Görünüm" menüsünde, canlandırma ve diğerleri "⋯" menüsünde (iki satır düğme yerine).
            if tool_button(ui, t("ui.view.fit"), t("ui.view.fit_tip")).clicked() {
                fit_req = true;
            }
            // Açılır kutu görünümü (ok işaretini egui çizer; fontta ok glifi yok).
            egui::ComboBox::from_id_salt("viewport_view_menu")
                // Birden çok ayar art arda değiştirilebilsin: yalnız dışarı tıklayınca kapanır.
                .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside)
                .height(620.0)
                .selected_text(t("ui.view.menu"))
                .width(96.0)
                .show_ui(ui, |ui| {
                    ui.set_min_width(190.0);
                    ui.label(
                        RichText::new(t("ui.view.sec_camera"))
                            .size(font::CAPTION)
                            .strong(),
                    );
                    let cur = st.current_preset();
                    ui.horizontal(|ui| {
                        for (pr, label) in [
                            (Preset::Iso, t("ui.view.iso")),
                            (Preset::Top, t("ui.view.top")),
                            (Preset::Front, t("ui.view.front")),
                            (Preset::Side, t("ui.view.side")),
                        ] {
                            if ui.selectable_label(cur == Some(pr), label).clicked() {
                                preset_req = Some(pr);
                            }
                        }
                    });
                    let mut ortho = st.cam.projection == Projection::Orthographic;
                    if ui
                        .checkbox(&mut ortho, t("ui.view.ortho"))
                        .on_hover_text(t("ui.view.ortho_tip"))
                        .changed()
                    {
                        let pr = if ortho {
                            Projection::Orthographic
                        } else {
                            Projection::Perspective
                        };
                        st.cam.projection = pr;
                        if let Some(g) = st.goal.as_mut() {
                            g.projection = pr;
                        }
                    }
                    ui.separator();
                    ui.label(
                        RichText::new(t("ui.view.sec_layers"))
                            .size(font::CAPTION)
                            .strong(),
                    );
                    ui.checkbox(&mut st.show_cg, t("ui.view.cg"))
                        .on_hover_text(t("ui.view.cg_tip"));
                    ui.checkbox(&mut st.show_props, t("ui.view.props"))
                        .on_hover_text(t("ui.view.props_tip"));
                    ui.checkbox(&mut st.show_grid, t("ui.view.grid"));
                    ui.checkbox(&mut st.show_diagnostics, t("view3d.diag_toggle"));
                    ui.checkbox(&mut st.show_flow, t("ui.view.flow"))
                        .on_hover_text(t("ui.view.flow_tip"));
                    ui.separator();
                    ui.label(
                        RichText::new(t("ui.view.sec_style"))
                            .size(font::CAPTION)
                            .strong(),
                    );
                    for (v, label, tip) in [
                        (
                            DisplayStyle::Solid,
                            t("ui.view.style_solid"),
                            t("ui.view.style_solid_tip"),
                        ),
                        (
                            DisplayStyle::Structure,
                            t("ui.view.style_structure"),
                            t("ui.view.style_structure_tip"),
                        ),
                        (
                            DisplayStyle::Exploded,
                            t("ui.view.style_exploded"),
                            t("ui.view.style_exploded_tip"),
                        ),
                    ] {
                        ui.radio_value(&mut st.style, v, label).on_hover_text(tip);
                    }
                    ui.separator();
                    ui.label(
                        RichText::new(t("ui.view.sec_light"))
                            .size(font::CAPTION)
                            .strong(),
                    );
                    for (v, label, tip) in [
                        (
                            gl::LightingPreset::Studio,
                            t("ui.view.light_studio"),
                            t("ui.view.light_studio_tip"),
                        ),
                        (
                            gl::LightingPreset::Outdoor,
                            t("ui.view.light_outdoor"),
                            t("ui.view.light_outdoor_tip"),
                        ),
                        (
                            gl::LightingPreset::Blueprint,
                            t("ui.view.light_blueprint"),
                            t("ui.view.light_blueprint_tip"),
                        ),
                    ] {
                        ui.radio_value(&mut st.lighting, v, label)
                            .on_hover_text(tip);
                    }
                    ui.separator();
                    ui.label(
                        RichText::new(t("ui.view.sec_livery"))
                            .size(font::CAPTION)
                            .strong(),
                    )
                    .on_hover_text(t("ui.view.livery_tip"));
                    for liv in Livery::ALL {
                        ui.horizontal(|ui| {
                            let (sw_rect, _) =
                                ui.allocate_exact_size(vec2(10.0, 10.0), Sense::hover());
                            ui.painter()
                                .circle_filled(sw_rect.center(), 4.5, liv.swatch());
                            ui.radio_value(&mut st.livery, liv, liv.label());
                        });
                    }
                });
        }
        ui.menu_button("…", |ui| {
            ui.set_min_width(170.0);
            if shown == ViewMode::Model3d {
                ui.checkbox(&mut st.animate, t("ui.view.animate"))
                    .on_hover_text(t("ui.view.animate_tip"));
                ui.checkbox(&mut st.turntable, t("ui.view.orbit"))
                    .on_hover_text(t("ui.view.orbit_tip"));
                ui.separator();
            }
            toolbar_extra(ui);
        })
        .response
        .on_hover_text(t("ui.view.more_tip"));
    });
    ui.add_space(space::XS);

    let (rect, resp) = ui.allocate_exact_size(
        vec2(ui.available_width(), ui.available_height().max(120.0)),
        Sense::click_and_drag(),
    );
    let aspect = if rect.height() > 1.0 {
        rect.width() / rect.height()
    } else {
        aspect_guess
    };

    if shown == ViewMode::Formulas {
        if let Some(f) = formulas {
            let mut child = ui.new_child(egui::UiBuilder::new().max_rect(rect));
            child.set_clip_rect(rect.intersect(ui.clip_rect()));
            egui::ScrollArea::vertical()
                .id_salt("view_formulas")
                .auto_shrink([false, false])
                .show(&mut child, |ui| f(ui));
        }
        return;
    }
    if shown == ViewMode::Chart {
        if let Some(c) = chart {
            let mut child = ui.new_child(egui::UiBuilder::new().max_rect(rect));
            child.set_clip_rect(rect.intersect(ui.clip_rect()));
            (c.draw)(&mut child, rect.height());
        }
        return;
    }
    if shown == ViewMode::Schematic2d {
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(rect));
        crate::ui::schematic::show(&mut child, p, m, (rect.height() - 40.0).max(80.0));
        if failed {
            child.label(
                RichText::new(t("ui.view.gl_fallback"))
                    .size(font::CAPTION)
                    .color(tk.text_weak),
            );
        }
        return;
    }

    if st.needs_fit {
        st.cam = st.fitted(st.cam.with_preset(Preset::Iso), aspect);
        st.goal = None;
        st.needs_fit = false;
    }
    if let Some(pr) = preset_req {
        st.go_preset(pr, aspect);
    }
    if fit_req || resp.double_clicked() {
        st.fit(aspect);
    }

    // --- Girdi: sürükle / tekerlek / kıstırma ---
    let (primary, middle, secondary, shift) = ui.input(|i| {
        (
            i.pointer.button_down(egui::PointerButton::Primary),
            i.pointer.button_down(egui::PointerButton::Middle),
            i.pointer.button_down(egui::PointerButton::Secondary),
            i.modifiers.shift,
        )
    });
    if resp.dragged() {
        let d = resp.drag_delta();
        if d != egui::Vec2::ZERO {
            st.goal = None;
            match camera::drag_mode(primary, middle, secondary, shift) {
                Some(camera::DragMode::Orbit) => st.cam.orbit(d.x, d.y),
                Some(camera::DragMode::Pan) => st.cam.pan(d.x, d.y, rect.height()),
                None => {}
            }
        }
    }
    if resp.hovered() {
        let (scroll, zoom, hover) = ui.input(|i| {
            (
                i.smooth_scroll_delta.y,
                i.zoom_delta(),
                i.pointer.hover_pos(),
            )
        });
        let mut factor = 1.0_f32;
        if scroll.abs() > 0.0 {
            factor *= (-scroll * 0.0018).exp();
        }
        if (zoom - 1.0).abs() > 1e-4 && zoom > 0.0 {
            factor /= zoom;
        }
        if (factor - 1.0).abs() > 1e-5 {
            st.goal = None;
            let ndc = hover
                .map(|h| {
                    (
                        (h.x - rect.left()) / rect.width() * 2.0 - 1.0,
                        1.0 - (h.y - rect.top()) / rect.height() * 2.0,
                    )
                })
                .unwrap_or((0.0, 0.0));
            st.cam.zoom_at(factor, ndc, aspect);
        }
    }
    let frame_dt = ui.input(|i| i.stable_dt).clamp(0.0, 0.1);
    if let Some(goal) = st.goal {
        if camera::approach(&mut st.cam, &goal, frame_dt) {
            st.goal = None;
        } else {
            ui.ctx().request_repaint();
        }
    } else if st.turntable && !resp.dragged() {
        st.cam.yaw = camera::wrap_angle(st.cam.yaw + frame_dt * 0.35);
        ui.ctx().request_repaint();
    }
    if st.animate {
        st.anim_time = (st.anim_time + frame_dt).rem_euclid(std::f32::consts::TAU * 60.0);
        ui.ctx().request_repaint();
    }
    if st.show_flow {
        st.flow_phase = (st.flow_phase + frame_dt * 1.6).rem_euclid(1000.0);
        ui.ctx().request_repaint();
    }
    if resp.dragged() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    }

    // --- GL çizimi ---
    if st.show_grid {
        st.ensure_grid();
    }
    let mut colors = part_colors_with_livery(tk, st.style, st.livery);
    if !st.show_props {
        colors.retain(|(k, _)| !matches!(*k, PartKind::Rotor | PartKind::Prop));
    }
    let offsets = if st.style == DisplayStyle::Exploded {
        explode_offsets(st.scene.radius())
    } else {
        Vec::new()
    };
    let (sky, ground, clear_bg, grid_minor_c, grid_major_c, shadow_alpha) = match st.lighting {
        gl::LightingPreset::Studio => {
            let (s, g) = if tk.dark {
                ([0.55, 0.62, 0.74], [0.20, 0.21, 0.25])
            } else {
                ([0.80, 0.85, 0.94], [0.46, 0.44, 0.42])
            };
            (
                s,
                g,
                tk.viewport_bg,
                tk.viewport_grid,
                tk.viewport_grid_major,
                if tk.dark { 0.45 } else { 0.28 },
            )
        }
        gl::LightingPreset::Outdoor => (
            [0.68, 0.84, 1.0],
            [0.38, 0.34, 0.28],
            if tk.dark {
                Color32::from_rgb(24, 34, 48)
            } else {
                Color32::from_rgb(218, 232, 246)
            },
            tk.viewport_grid,
            tk.viewport_grid_major,
            if tk.dark { 0.48 } else { 0.32 },
        ),
        gl::LightingPreset::Blueprint => (
            [0.24, 0.56, 0.86],
            [0.06, 0.16, 0.34],
            Color32::from_rgb(12, 28, 56),
            Color32::from_rgba_unmultiplied(52, 152, 212, 58),
            Color32::from_rgba_unmultiplied(88, 204, 248, 115),
            0.22,
        ),
    };
    let (bmin, bmax) = (st.scene.bounds_min, st.scene.bounds_max);
    let sc_c_raw = st.scene.center();
    let sc_c = if sc_c_raw.is_finite() {
        sc_c_raw
    } else {
        Vec3::ZERO
    };
    let sc_r = st.scene.radius();
    let (right, up) = st.cam.basis();
    let fill = (st.cam.back_dir() * 0.40 + right * 0.75 - up * 0.20).normalized();
    let vp = st.cam.view_proj(aspect);
    let eye = st.cam.eye();
    let ld = if st.lighting == gl::LightingPreset::Outdoor {
        (st.cam.back_dir() * 0.55 + up * 0.65 - right * 0.52).normalized()
    } else {
        light_dir(&st.cam)
    };
    let dynamic = st
        .animate
        .then(|| build_preview_animation(&st.scene, st.anim_time, &offsets));
    let frame = gl::FrameData {
        view_proj: vp.to_cols_array(),
        eye: [eye.x, eye.y, eye.z],
        light_dir: [ld.x, ld.y, ld.z],
        fill_dir: [fill.x, fill.y, fill.z],
        sky,
        ground,
        materials: part_materials_for_livery(p.drone_type == DroneType::Multirotor, st.livery),
        scene_bounds: [sc_c.x, sc_c.y, sc_c.z, sc_r],
        offsets,
        shadow: [
            0.5 * (bmin.x + bmax.x),
            0.5 * (bmin.y + bmax.y),
            0.55 * (bmax.x - bmin.x) * 1.1,
            0.55 * (bmax.y - bmin.y) * 1.1,
        ],
        ground_z: bmin.z - sc_r * 0.04,
        shadow_alpha,
        clear: gl::rgba(clear_bg, 1.0),
        grid_minor: gl::rgba(grid_minor_c, grid_minor_c.a() as f32 / 255.0),
        grid_major: gl::rgba(grid_major_c, grid_major_c.a() as f32 / 255.0),
        colors,
        scene: st.scene.clone(),
        scene_version: st.scene_version,
        dynamic,
        grid: if st.show_grid {
            st.grid.clone()
        } else {
            Arc::new(gl::GridData {
                version: u64::MAX - 1,
                ..Default::default()
            })
        },
        world: None,
        world_kind: -1.0,
        world_vp: [0.0; 16],
        world_inv_vp: [0.0; 16],
        world_eye: [0.0; 3],
        world_light: [0.0; 3],
        world_fill: [0.0; 3],
        sky_zenith: [0.0; 3],
        sky_mid: [0.0; 3],
        fog_color: [0.0; 3],
        fog_range: [0.0; 2],
        lighting_preset: st.lighting,
    };
    let renderer = st.renderer.clone();
    let failed_flag = st.gl_failed.clone();
    let ok_flag = st.gl_ok.clone();
    let ctx = ui.ctx().clone();
    let cb = eframe::egui_glow::CallbackFn::new(move |info, painter| {
        if failed_flag.load(Ordering::Relaxed) {
            return;
        }
        let gl = painter.gl();
        let Ok(mut guard) = renderer.lock() else {
            failed_flag.store(true, Ordering::Relaxed);
            return;
        };
        if guard.is_none() {
            match gl::Renderer::new(gl) {
                Ok(r) => *guard = Some(r),
                Err(e) => {
                    crate::support::log_error(&format!("3D görünüm başlatılamadı: {e}"));
                    failed_flag.store(true, Ordering::Relaxed);
                    ctx.request_repaint();
                    return;
                }
            }
        }
        if let Some(r) = guard.as_mut() {
            match r.paint(gl, &info, painter.intermediate_fbo(), &frame) {
                Ok(()) => ok_flag.store(true, Ordering::Relaxed),
                Err(e) => {
                    // Önce MSAA'sız yeniden dene; o da olmazsa 2D şemaya düş.
                    gl_bind_out(gl, painter.intermediate_fbo());
                    if !r.disable_msaa(gl) {
                        crate::support::log_error(&format!("3D görünüm çizim hatası: {e}"));
                        failed_flag.store(true, Ordering::Relaxed);
                    }
                    ctx.request_repaint();
                }
            }
        }
    });
    let painter = ui.painter_at(rect);
    // GL yokken (ör. başsız test) zemin yine de dolu görünsün.
    painter.rect_filled(rect, theme::corner(radius::M), clear_bg);
    painter.add(egui::PaintCallback {
        rect,
        callback: Arc::new(cb),
    });

    // --- Üst katman: hava akışı, teşhis, AG/NP işaretleri, eksen göstergesi, özet, ipucu ---
    let to_screen = |w: Vec3| -> Option<Pos2> { project_to_screen(&st.cam, rect, aspect, w, 20.0) };
    let to_screen_wide = |w: Vec3| -> Option<Pos2> {
        project_to_screen(&st.cam, rect, aspect, w, rect.width().max(rect.height()))
    };
    if st.show_flow {
        draw_airflow_3d(&painter, rect, &st.cam, p, m, &st.scene, st.flow_phase, tk);
    }
    let has_lift_ribbon =
        st.show_diagnostics && m.envelope.valid && !m.envelope.span_stations.is_empty();
    if st.show_diagnostics {
        draw_diagnostics_3d(
            &painter,
            rect,
            &st.diagnostics,
            tk,
            &to_screen,
            &to_screen_wide,
        );
        if let Some(wing) = has_lift_ribbon
            .then_some(st.last_spec.as_ref())
            .flatten()
            .and_then(|sp| {
                sp.surfaces
                    .iter()
                    .find(|(k, _)| *k == PartKind::Wing)
                    .map(|(_, s)| s)
            })
        {
            draw_spanwise_lift_ribbon(&painter, wing, &m.envelope.span_stations, &to_screen_wide);
        }
    }
    if st.show_cg {
        if let Some(cg) = st.scene.cg.and_then(to_screen) {
            draw_cg(&painter, cg, tk);
            painter.text(
                cg + vec2(10.0, -10.0),
                egui::Align2::LEFT_BOTTOM,
                t("ui.view.cg_short"),
                egui::FontId::proportional(font::CAPTION),
                tk.text,
            );
        }
        if let Some(np) = st.scene.np.and_then(to_screen) {
            draw_np(&painter, np, tk);
            painter.text(
                np + vec2(10.0, 10.0),
                egui::Align2::LEFT_TOP,
                t("ui.view.np_short"),
                egui::FontId::proportional(font::CAPTION),
                tk.text_weak,
            );
        }
    }
    draw_axes(&painter, rect, &st.cam, tk);
    if st.show_diagnostics {
        draw_diagnostics_legend(
            &painter,
            rect,
            tk,
            diag_palette(tk),
            st.diagnostics.cg_np_band.map(|b| b.status),
            has_lift_ribbon,
        );
    }
    let summary = summary_text(p, m, &st.scene);
    let galley = painter.layout_no_wrap(summary, egui::FontId::proportional(font::BODY), tk.text);
    let chip = Rect::from_min_size(
        rect.left_top() + vec2(space::S, space::S),
        galley.size() + vec2(space::M * 2.0 - 4.0, 8.0),
    );
    painter.rect_filled(chip, theme::corner(radius::L), tk.surface);
    painter.rect_stroke(
        chip,
        theme::corner(radius::L),
        Stroke::new(1.0, tk.border),
        egui::StrokeKind::Inside,
    );
    painter.galley(chip.min + vec2(space::M - 2.0, 4.0), galley, tk.text);
    if rect.width() > 520.0 {
        painter.text(
            rect.right_bottom() - vec2(space::S, space::S),
            egui::Align2::RIGHT_BOTTOM,
            t("ui.view.hint"),
            egui::FontId::proportional(font::CAPTION),
            tk.text_weak,
        );
    }
    if st.scene.is_empty() {
        painter.text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            t("ui.view.empty"),
            egui::FontId::proportional(font::BODY),
            tk.text_weak,
        );
    }
}

fn project_to_screen(
    cam: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    w: Vec3,
    margin: f32,
) -> Option<Pos2> {
    if !w.is_finite() {
        return None;
    }
    let (x, y) = cam.project(w, aspect)?;
    let p = Pos2::new(
        rect.left() + x * rect.width(),
        rect.top() + y * rect.height(),
    );
    (p.x.is_finite() && p.y.is_finite() && rect.expand(margin).contains(p)).then_some(p)
}

#[derive(Clone, Copy)]
struct DiagPalette {
    thrust: Color32,
    clearance: Color32,
    canopy: Color32,
}

fn diag_palette(tk: &Tokens) -> DiagPalette {
    DiagPalette {
        thrust: if tk.dark {
            Color32::from_rgb(56, 214, 172)
        } else {
            Color32::from_rgb(12, 148, 118)
        },
        clearance: if tk.dark {
            Color32::from_rgb(72, 200, 224)
        } else {
            Color32::from_rgb(14, 132, 156)
        },
        canopy: if tk.dark {
            Color32::from_rgb(44, 62, 86)
        } else {
            Color32::from_rgb(38, 56, 82)
        },
    }
}

fn margin_status_color(status: geom3d::StaticMarginStatus, tk: &Tokens) -> Color32 {
    match status {
        geom3d::StaticMarginStatus::Stable => tk.success,
        geom3d::StaticMarginStatus::Marginal => tk.warning,
        geom3d::StaticMarginStatus::Unstable => tk.danger,
    }
}

fn draw_diagnostics_3d(
    p: &egui::Painter,
    rect: Rect,
    diag: &geom3d::Diagnostics3d,
    tk: &Tokens,
    to_screen: &dyn Fn(Vec3) -> Option<Pos2>,
    to_screen_wide: &dyn Fn(Vec3) -> Option<Pos2>,
) {
    let pal = diag_palette(tk);
    draw_cg_np_band(p, diag.cg_np_band.as_ref(), tk, to_screen_wide);
    draw_clearance_rings(
        p,
        rect,
        &diag.clearance_rings,
        tk,
        pal,
        to_screen,
        to_screen_wide,
    );
    draw_thrust_arrows(p, &diag.thrust_arrows, pal.thrust, to_screen_wide);
}

fn draw_thrust_arrows(
    p: &egui::Painter,
    arrows: &[geom3d::ThrustArrow3d],
    col: Color32,
    project: &dyn Fn(Vec3) -> Option<Pos2>,
) {
    for arr in arrows {
        if !(arr.origin.is_finite()
            && arr.direction.is_finite()
            && arr.length.is_finite()
            && arr.length > 0.0)
        {
            continue;
        }
        let dir = arr.direction.normalized();
        if dir == Vec3::ZERO {
            continue;
        }
        let tip = arr.origin + dir * arr.length;
        let (Some(p0), Some(p1)) = (project(arr.origin), project(tip)) else {
            continue;
        };
        p.line_segment([p0, p1], Stroke::new(2.6, col));
        p.circle_filled(p0, 2.5, col);
        let d2 = p1 - p0;
        let len2 = d2.length();
        if len2.is_finite() && len2 > 6.0 {
            let u = d2 / len2;
            let perp = vec2(-u.y, u.x);
            let head_len = (len2 * 0.28).clamp(7.0, 13.0);
            let head_w = head_len * 0.48;
            let base = p1 - u * head_len;
            p.add(egui::Shape::convex_polygon(
                vec![p1, base + perp * head_w, base - perp * head_w],
                col,
                Stroke::NONE,
            ));
        } else {
            p.circle_filled(p1, 3.5, col);
        }
    }
}

fn draw_clearance_rings(
    p: &egui::Painter,
    rect: Rect,
    rings: &[geom3d::ClearanceRing3d],
    tk: &Tokens,
    pal: DiagPalette,
    to_screen: &dyn Fn(Vec3) -> Option<Pos2>,
    project: &dyn Fn(Vec3) -> Option<Pos2>,
) {
    const SEGS: usize = 48;
    let mut placed_badges: Vec<Rect> = Vec::new();
    for ring in rings {
        if !(ring.center.is_finite()
            && ring.normal.is_finite()
            && ring.radius.is_finite()
            && ring.radius > 0.0)
        {
            continue;
        }
        let n = ring.normal.normalized();
        if n == Vec3::ZERO {
            continue;
        }
        let ref_axis = if n.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
        let u = n.cross(ref_axis).normalized();
        let v = n.cross(u).normalized();
        let (col, width) = if ring.warning {
            let c = if ring.clearance_mm.is_some_and(|d| d <= 0.0) {
                tk.danger
            } else {
                tk.warning
            };
            (c, 2.2)
        } else {
            (pal.clearance.gamma_multiply(0.85), 1.6)
        };
        let mut pts: [Option<Pos2>; SEGS] = [None; SEGS];
        for (i, slot) in pts.iter_mut().enumerate() {
            let theta = std::f32::consts::TAU * (i as f32) / (SEGS as f32);
            let w = ring.center + (u * theta.cos() + v * theta.sin()) * ring.radius;
            *slot = project(w);
        }
        for i in 0..SEGS {
            if let (Some(a), Some(b)) = (pts[i], pts[(i + 1) % SEGS]) {
                p.line_segment([a, b], Stroke::new(width, col));
            }
        }
        if ring.warning {
            if let Some(d) = ring.clearance_mm.filter(|v| v.is_finite()) {
                let anchor = to_screen(ring.center)
                    .or_else(|| pts.iter().flatten().copied().find(|q| rect.contains(*q)));
                if let Some(a) = anchor {
                    draw_clearance_warning_badge(p, rect, a, d, tk, col, &mut placed_badges);
                }
            }
        }
    }
}

fn draw_clearance_warning_badge(
    p: &egui::Painter,
    rect: Rect,
    anchor: Pos2,
    clearance_mm: f32,
    tk: &Tokens,
    col: Color32,
    placed_badges: &mut Vec<Rect>,
) {
    let disp_mm = if clearance_mm.abs() < 0.5 {
        0.0
    } else {
        clearance_mm
    };
    let text = tf("view3d.diag_clearance_warn", &[format!("{disp_mm:.0}")]);
    let galley = p.layout_no_wrap(text, egui::FontId::proportional(font::CAPTION), col);
    let pad = vec2(6.0, 3.0);
    let size = galley.size() + pad * 2.0;
    let bounds = rect.shrink(space::XS);
    if bounds.width() < size.x || bounds.height() < size.y {
        return;
    }
    let min_x = (anchor.x - size.x * 0.5).clamp(bounds.left(), bounds.right() - size.x);
    let mut min_y = (anchor.y - size.y - 10.0).clamp(bounds.top(), bounds.bottom() - size.y);
    let mut badge_rect = Rect::from_min_size(Pos2::new(min_x, min_y), size);
    for prev in placed_badges.iter() {
        if badge_rect.intersects(*prev) {
            min_y = (prev.bottom() + 3.0).clamp(bounds.top(), bounds.bottom() - size.y);
            badge_rect = Rect::from_min_size(Pos2::new(min_x, min_y), size);
        }
    }
    let fill = if col == tk.danger {
        tk.danger_soft
    } else {
        tk.warning_soft
    };
    p.rect_filled(badge_rect, theme::corner(radius::S), fill);
    p.rect_stroke(
        badge_rect,
        theme::corner(radius::S),
        Stroke::new(1.0, col),
        egui::StrokeKind::Inside,
    );
    p.galley(badge_rect.min + pad, galley, col);
    placed_badges.push(badge_rect);
}

fn draw_cg_np_band(
    p: &egui::Painter,
    band: Option<&geom3d::CgNpBand3d>,
    tk: &Tokens,
    project: &dyn Fn(Vec3) -> Option<Pos2>,
) {
    let Some(band) = band else {
        return;
    };
    if !(band.cg.is_finite()
        && band.np.is_finite()
        && band.target_aft.is_finite()
        && band.target_fwd.is_finite()
        && band.static_margin_pct.is_finite())
    {
        return;
    }
    if let (Some(a), Some(f)) = (project(band.target_aft), project(band.target_fwd)) {
        p.line_segment([a, f], Stroke::new(6.0, tk.success.gamma_multiply(0.35)));
        p.line_segment([a, f], Stroke::new(2.0, tk.success));
        let d = f - a;
        let dl = d.length();
        if dl.is_finite() && dl > 1.0 {
            let perp = vec2(-d.y, d.x) / dl * 5.0;
            p.line_segment([a - perp, a + perp], Stroke::new(1.8, tk.success));
            p.line_segment([f - perp, f + perp], Stroke::new(1.8, tk.success));
        }
    }
    if let (Some(cg), Some(np)) = (project(band.cg), project(band.np)) {
        let status_col = margin_status_color(band.status, tk);
        p.line_segment([cg, np], Stroke::new(3.2, status_col));
        p.circle_filled(cg, 3.5, status_col);
        p.circle_filled(np, 3.5, status_col);
    }
}

fn stress_ribbon_color(stress_ratio: f32) -> Color32 {
    let sr = if stress_ratio.is_finite() {
        stress_ratio.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let lerp_u8 = |a: u8, b: u8, t: f32| -> u8 {
        (a as f32 + (b as f32 - a as f32) * t)
            .round()
            .clamp(0.0, 255.0) as u8
    };
    if sr <= 0.5 {
        let t = sr * 2.0;
        Color32::from_rgb(
            lerp_u8(46, 245, t),
            lerp_u8(204, 176, t),
            lerp_u8(113, 42, t),
        )
    } else {
        let t = (sr - 0.5) * 2.0;
        Color32::from_rgb(
            lerp_u8(245, 235, t),
            lerp_u8(176, 64, t),
            lerp_u8(42, 58, t),
        )
    }
}

fn draw_spanwise_lift_ribbon(
    p: &egui::Painter,
    wing: &geom3d::aircraft::SurfaceSpec,
    stations: &[crate::calc::flight_envelope::SpanStation],
    project: &dyn Fn(Vec3) -> Option<Pos2>,
) {
    if stations.len() < 2 || !(wing.semi_span.is_finite() && wing.semi_span > 0.0) {
        return;
    }
    let max_lift = stations
        .iter()
        .filter(|s| s.lift_per_m.is_finite())
        .map(|s| s.lift_per_m.abs())
        .fold(0.0_f64, f64::max);
    if max_lift <= 1e-9 {
        return;
    }
    let c_tip = if wing.c_tip.is_finite() && wing.c_tip > 0.0 {
        wing.c_tip
    } else {
        wing.c_root
    };
    let sweep_tan = if wing.sweep_le_deg.is_finite() {
        wing.sweep_le_deg.clamp(-60.0, 60.0).to_radians().tan()
    } else {
        0.0
    };
    let gamma = if wing.dihedral_deg.is_finite() {
        wing.dihedral_deg.clamp(-90.0, 90.0).to_radians()
    } else {
        0.0
    };
    let max_h = (wing.semi_span * 0.32).clamp(0.06, 0.45);
    let sides: &[f32] = if wing.mirrored { &[1.0, -1.0] } else { &[1.0] };

    for &side in sides {
        let mut pts: Vec<(Option<Pos2>, Option<Pos2>, Color32)> =
            Vec::with_capacity(stations.len());
        for st in stations {
            let f = if st.y_frac.is_finite() {
                (st.y_frac as f32).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let span = wing.semi_span * f;
            let chord = wing.c_root + (c_tip - wing.c_root) * f;
            let x = wing.root_le.x - span * sweep_tan - 0.25 * chord;
            let y = side * (wing.root_le.y + span * gamma.cos());
            let z_base = wing.root_le.z + span * gamma.sin() + 0.06 * chord;
            let lift_frac = if st.lift_per_m.is_finite() {
                (st.lift_per_m.max(0.0) / max_lift) as f32
            } else {
                0.0
            };
            let z_top = z_base + lift_frac.clamp(0.0, 1.2) * max_h;
            let col = stress_ribbon_color(st.stress_ratio as f32);
            pts.push((
                project(Vec3::new(x, y, z_base)),
                project(Vec3::new(x, y, z_top)),
                col,
            ));
        }
        for i in 0..pts.len() - 1 {
            let (b0, t0, c0) = pts[i];
            let (b1, t1, _c1) = pts[i + 1];
            if let (Some(p_b0), Some(p_b1), Some(p_t1), Some(p_t0)) = (b0, b1, t1, t0) {
                p.add(egui::Shape::convex_polygon(
                    vec![p_b0, p_b1, p_t1, p_t0],
                    c0.gamma_multiply(0.26),
                    Stroke::NONE,
                ));
                if i.is_multiple_of(3) {
                    p.line_segment([p_b0, p_t0], Stroke::new(1.0, c0.gamma_multiply(0.55)));
                }
                p.line_segment([p_t0, p_t1], Stroke::new(2.2, c0));
            }
        }
    }
}

fn draw_diagnostics_legend(
    p: &egui::Painter,
    rect: Rect,
    tk: &Tokens,
    pal: DiagPalette,
    band_status: Option<geom3d::StaticMarginStatus>,
    has_lift_ribbon: bool,
) {
    let cg_np_col = band_status.map_or(tk.success, |s| margin_status_color(s, tk));
    let mut items: Vec<(&str, Color32, bool)> = vec![
        (t("view3d.diag_thrust"), pal.thrust, false),
        (t("view3d.diag_clearance"), pal.clearance, false),
        (t("view3d.diag_cg_np"), cg_np_col, false),
        (t("view3d.mat_canopy"), pal.canopy, true),
    ];
    if has_lift_ribbon {
        items.push((t("view3d.diag_lift_load"), stress_ribbon_color(0.35), false));
    }
    let font_id = egui::FontId::proportional(font::CAPTION);
    let mut galleys = Vec::with_capacity(items.len());
    let mut max_w = 0.0_f32;
    let mut row_h = 0.0_f32;
    for (label, col, is_box) in items {
        let g = p.layout_no_wrap(label.to_owned(), font_id.clone(), tk.text);
        max_w = max_w.max(g.size().x);
        row_h = row_h.max(g.size().y);
        galleys.push((g, col, is_box));
    }
    let swatch_w = 14.0;
    let gap = 7.0;
    let pad_x = space::S + 2.0;
    let pad_y = 6.0;
    let row_gap = 3.0;
    let box_w = pad_x * 2.0 + swatch_w + gap + max_w;
    let box_h = pad_y * 2.0 + galleys.len() as f32 * row_h + (galleys.len() - 1) as f32 * row_gap;
    if rect.width() < box_w + space::S * 2.0 || rect.height() < box_h + space::S * 2.0 {
        return;
    }
    let box_rect = Rect::from_min_size(
        Pos2::new(rect.right() - space::S - box_w, rect.top() + space::S),
        vec2(box_w, box_h),
    );
    p.rect_filled(
        box_rect,
        theme::corner(radius::M),
        tk.surface.gamma_multiply(0.92),
    );
    p.rect_stroke(
        box_rect,
        theme::corner(radius::M),
        Stroke::new(1.0, tk.border),
        egui::StrokeKind::Inside,
    );
    for (i, (g, col, is_box)) in galleys.into_iter().enumerate() {
        let y = box_rect.top() + pad_y + i as f32 * (row_h + row_gap);
        let cy = y + row_h * 0.5;
        let sx = box_rect.left() + pad_x;
        if is_box {
            let sw = Rect::from_min_size(Pos2::new(sx + 2.0, cy - 4.5), vec2(10.0, 9.0));
            p.rect_filled(sw, 2.0, col);
            p.rect_stroke(
                sw,
                2.0,
                Stroke::new(1.0, tk.border_strong),
                egui::StrokeKind::Inside,
            );
        } else {
            p.line_segment(
                [Pos2::new(sx, cy), Pos2::new(sx + swatch_w, cy)],
                Stroke::new(2.5, col),
            );
        }
        p.galley(Pos2::new(sx + swatch_w + gap, y), g, tk.text);
    }
}

/// Çerçeve tamponunu egui'nin çizdiği hedefe geri bağlar.
fn gl_bind_out(gl: &eframe::glow::Context, fbo: Option<eframe::glow::Framebuffer>) {
    use eframe::glow::HasContext;
    unsafe { gl.bind_framebuffer(eframe::glow::FRAMEBUFFER, fbo) };
}

/// Ağırlık merkezi simgesi: dörde bölünmüş daire (iki çeyrek dolu).
fn draw_cg(p: &egui::Painter, c: Pos2, tk: &Tokens) {
    let r = 7.0;
    let dark = if tk.dark {
        Color32::from_rgb(20, 22, 26)
    } else {
        Color32::from_rgb(30, 34, 42)
    };
    p.circle_filled(c, r + 1.5, Color32::WHITE);
    p.circle_filled(c, r, Color32::WHITE);
    for q in [0, 2] {
        let a0 = std::f32::consts::FRAC_PI_2 * q as f32;
        let mut pts = vec![c];
        for i in 0..=8 {
            let a = a0 + std::f32::consts::FRAC_PI_2 * i as f32 / 8.0;
            pts.push(c + vec2(a.cos() * r, -a.sin() * r));
        }
        p.add(egui::Shape::convex_polygon(pts, dark, Stroke::NONE));
    }
    p.circle_stroke(c, r, Stroke::new(1.2, dark));
}

/// Nötr nokta simgesi: içi boş daire + artı.
fn draw_np(p: &egui::Painter, c: Pos2, tk: &Tokens) {
    let col = tk.accent;
    p.circle_stroke(c, 6.0, Stroke::new(1.8, col));
    p.line_segment(
        [c - vec2(9.0, 0.0), c + vec2(9.0, 0.0)],
        Stroke::new(1.2, col),
    );
    p.line_segment(
        [c - vec2(0.0, 9.0), c + vec2(0.0, 9.0)],
        Stroke::new(1.2, col),
    );
}

/// Köşedeki X/Y/Z eksen göstergesi (kamera yönelimini gösterir).
fn draw_axes(p: &egui::Painter, rect: Rect, cam: &OrbitCamera, tk: &Tokens) {
    let origin = rect.left_bottom() + vec2(38.0, -38.0);
    let (right, up) = cam.basis();
    let fwd = -cam.back_dir();
    let len = 24.0;
    let mut axes = [
        (Vec3::X, "X", Color32::from_rgb(222, 76, 70)),
        (Vec3::Y, "Y", Color32::from_rgb(70, 170, 90)),
        (Vec3::Z, "Z", Color32::from_rgb(70, 120, 230)),
    ];
    // Arkadaki eksen önce çizilsin.
    axes.sort_by(|a, b| b.0.dot(fwd).total_cmp(&a.0.dot(fwd)));
    p.circle_filled(origin, 30.0, tk.surface.gamma_multiply(0.85));
    for (axis, label, col) in axes {
        let d = vec2(axis.dot(right), -axis.dot(up)) * len;
        let end = origin + d;
        p.line_segment([origin, end], Stroke::new(2.0, col));
        p.circle_filled(end, 7.0, col);
        p.text(
            end,
            egui::Align2::CENTER_CENTER,
            label,
            egui::FontId::proportional(9.5),
            Color32::WHITE,
        );
    }
}

fn lerp_flow_color(a: [u8; 3], b: [u8; 3], t: f32, alpha: f32) -> Color32 {
    let t = t.clamp(0.0, 1.0);
    let r = (a[0] as f32 + (b[0] as f32 - a[0] as f32) * t)
        .round()
        .clamp(0.0, 255.0) as u8;
    let g = (a[1] as f32 + (b[1] as f32 - a[1] as f32) * t)
        .round()
        .clamp(0.0, 255.0) as u8;
    let bl = (a[2] as f32 + (b[2] as f32 - a[2] as f32) * t)
        .round()
        .clamp(0.0, 255.0) as u8;
    let al = (alpha.clamp(0.0, 1.0) * 255.0).round().clamp(0.0, 255.0) as u8;
    Color32::from_rgba_unmultiplied(r, g, bl, al)
}

fn rotor_radius_from_part(rotor: &geom3d::RotorPart) -> f32 {
    let axis = rotor.axis.normalized();
    let positions = if !rotor.disc.positions.is_empty() {
        &rotor.disc.positions
    } else {
        &rotor.prop.positions
    };
    let mut max_r2 = 0.0_f32;
    for &[px, py, pz] in positions {
        let d = Vec3::new(px, py, pz) - rotor.center;
        if !d.is_finite() {
            continue;
        }
        let radial = d - axis * d.dot(axis);
        let r2 = radial.dot(radial);
        if r2.is_finite() && r2 > max_r2 {
            max_r2 = r2;
        }
    }
    if max_r2 > 1e-6 {
        max_r2.sqrt().clamp(0.03, 2.0)
    } else {
        0.12
    }
}

/// Canlı 3B hava akışı görselleştirmesi:
/// - Kanatlı araçlarda açıklık boyunca 9 akım çizgisi (parlayan akış darbeleriyle) ve ters
///   yönlü sarmal kanat ucu girdapları.
/// - Çok rotorlu ve VTOL kaldırma rotorlarında (`axis.z > 0.5`) momentum teorisi daralmalı
///   (`0.85 * R`) 3 sarmallı dönen aşağı akım sütunları.
#[allow(clippy::too_many_arguments)]
fn draw_airflow_3d(
    painter: &egui::Painter,
    rect: Rect,
    cam: &OrbitCamera,
    p: &Project,
    m: &Model,
    scene: &Scene,
    flow_phase: f32,
    tk: &Tokens,
) {
    if !(rect.width() > 1.0 && rect.height() > 1.0) {
        return;
    }
    let aspect = rect.width() / rect.height();
    let margin = rect.width().max(rect.height());
    let project = |w: Vec3| -> Option<Pos2> { project_to_screen(cam, rect, aspect, w, margin) };
    let phase = if flow_phase.is_finite() {
        flow_phase
    } else {
        0.0
    };

    let (base_rgb, pulse_rgb, vortex_rgb, downwash_rgb) = if tk.dark {
        (
            [48_u8, 206, 248],
            [224_u8, 250, 255],
            [84_u8, 186, 255],
            [56_u8, 212, 248],
        )
    } else {
        (
            [12_u8, 138, 198],
            [2_u8, 186, 236],
            [24_u8, 118, 210],
            [14_u8, 146, 206],
        )
    };

    if p.drone_type.has_wing() {
        let b = if p.b.is_finite() && p.b > 0.2 {
            p.b as f32
        } else {
            1.6
        };
        let half_b = b * 0.5;
        let c_r = if m.wing.c_r.is_finite() && m.wing.c_r > 0.05 {
            m.wing.c_r as f32
        } else {
            0.25
        };
        let c_t = if m.wing.c_t.is_finite() && m.wing.c_t > 0.02 {
            m.wing.c_t as f32
        } else {
            c_r * 0.6
        };
        let sweep_tan = if p.sweep_le_deg.is_finite() {
            (p.sweep_le_deg as f32)
                .clamp(-60.0, 60.0)
                .to_radians()
                .tan()
        } else {
            0.0
        };
        let dihedral_rad = {
            let d = p.effective_dihedral_deg();
            if d.is_finite() {
                (d as f32).clamp(-15.0, 20.0).to_radians()
            } else {
                0.0
            }
        };
        let tc = if p.tc_w.is_finite() && p.tc_w > 0.02 {
            (p.tc_w as f32).clamp(0.04, 0.24)
        } else {
            0.12
        };

        // --- 9 kanat üstü akım çizgisi ---
        const STREAMLINES: usize = 9;
        const STEPS: usize = 32;
        let mut pts = [None; STEPS + 1];
        for i in 0..STREAMLINES {
            let frac = -0.85 + 1.70 * (i as f32) / ((STREAMLINES - 1) as f32);
            let abs_f = frac.abs();
            let span = abs_f * half_b;
            let x_le = -span * sweep_tan;
            let chord = (c_r + (c_t - c_r) * abs_f).max(0.03);
            let y = frac * half_b * dihedral_rad.cos();
            let z_wing = span * dihedral_rad.sin();

            let x_start = x_le + 0.8 * c_r;
            let x_end = x_le - chord - 2.0 * c_r;
            let h0 = 0.03 * chord;

            for (k, slot) in pts.iter_mut().enumerate() {
                let u = (k as f32) / (STEPS as f32);
                let x = x_start + (x_end - x_start) * u;
                let s = (x_le - x) / chord;
                let dz = if s < 0.0 {
                    h0 * (s * 2.5).exp()
                } else if s <= 1.0 {
                    let arch =
                        (0.55 * tc + 0.045) * chord * (std::f32::consts::PI * s).sin().powf(0.85);
                    h0 * (1.0 - s) + arch + 0.012 * chord * s
                } else {
                    let w = s - 1.0;
                    let downwash =
                        0.16 * chord * (1.0 - (-0.75 * w).exp()) * (1.0 - 0.35 * frac * frac);
                    0.012 * chord * (-2.0 * w).exp() - downwash
                };
                *slot = project(Vec3::new(x, y, z_wing + dz));
            }

            let pulse_a = (phase * 0.55 + (i as f32) * 0.13).rem_euclid(1.0);
            let pulse_b = (pulse_a + 0.5).rem_euclid(1.0);
            for k in 0..STEPS {
                let (Some(a), Some(b_pt)) = (pts[k], pts[k + 1]) else {
                    continue;
                };
                let u_mid = (k as f32 + 0.5) / (STEPS as f32);
                let edge_fade = (u_mid / 0.12).min(1.0) * ((1.0 - u_mid) / 0.22).min(1.0);
                let d_pulse = (u_mid - pulse_a).abs().min((u_mid - pulse_b).abs());
                let glow = if d_pulse < 0.11 {
                    (1.0 - d_pulse / 0.11).powi(2)
                } else {
                    0.0
                };
                let alpha = (0.28 + 0.62 * glow) * edge_fade;
                let width = 1.25 + 1.55 * glow;
                let col = lerp_flow_color(base_rgb, pulse_rgb, glow, alpha);
                painter.line_segment([a, b_pt], Stroke::new(width, col));
            }

            // Parlayan akış darbesi başı
            for pulse_u in [pulse_a, pulse_b] {
                let idx = ((pulse_u * STEPS as f32).round() as usize).min(STEPS);
                if let Some(pt) = pts[idx] {
                    let edge_fade = (pulse_u / 0.10).min(1.0) * ((1.0 - pulse_u) / 0.18).min(1.0);
                    let dot_col = lerp_flow_color(base_rgb, pulse_rgb, 0.95, 0.85 * edge_fade);
                    painter.circle_filled(pt, 2.3, dot_col);
                }
            }
        }

        // --- Ters yönlü sarmal kanat ucu girdapları ---
        const VORTEX_STEPS: usize = 44;
        let x_tip_te = -half_b * sweep_tan - c_t;
        let z_tip = half_b * dihedral_rad.sin();
        let v_len = 2.4 * c_r;
        let mut v_pts = [None; VORTEX_STEPS + 1];
        for side in [-1.0_f32, 1.0_f32] {
            let y_tip = side * half_b * dihedral_rad.cos();
            for strand in 0..2 {
                let strand_phase = strand as f32 * std::f32::consts::PI;
                for (k, slot) in v_pts.iter_mut().enumerate() {
                    let t_v = (k as f32) / (VORTEX_STEPS as f32);
                    let x = x_tip_te - t_v * v_len;
                    let r_v = c_t * (0.08 + 0.34 * t_v.powf(0.75));
                    let theta =
                        side * (t_v * 4.5 * std::f32::consts::TAU - phase * 3.8) + strand_phase;
                    let y = y_tip + r_v * theta.cos();
                    let z = z_tip - 0.10 * c_r * t_v + r_v * theta.sin();
                    *slot = project(Vec3::new(x, y, z));
                }
                for k in 0..VORTEX_STEPS {
                    let (Some(a), Some(b_pt)) = (v_pts[k], v_pts[k + 1]) else {
                        continue;
                    };
                    let t_mid = (k as f32 + 0.5) / (VORTEX_STEPS as f32);
                    let fade = (t_mid / 0.08).min(1.0) * (1.0 - t_mid).powf(1.25);
                    let alpha = 0.62 * fade;
                    let width = 1.85 * (1.0 - 0.45 * t_mid);
                    let col = lerp_flow_color(vortex_rgb, pulse_rgb, 0.30 * (1.0 - t_mid), alpha);
                    painter.line_segment([a, b_pt], Stroke::new(width, col));
                }
            }
        }
    }

    // --- Çok rotorlu ve VTOL kaldırma rotorları: 3 sarmallı dönen aşağı akım sütunları ---
    const HELIX_STEPS: usize = 28;
    let mut h_pts = [None; HELIX_STEPS + 1];
    for (idx, rotor) in scene.rotors.iter().enumerate() {
        if !(rotor.center.is_finite() && rotor.axis.is_finite()) {
            continue;
        }
        let axis = rotor.axis.normalized();
        if axis.z <= 0.5 {
            continue;
        }
        let radius = rotor_radius_from_part(rotor);
        let dir = if idx.is_multiple_of(2) { 1.0_f32 } else { -1.0 };
        let col_height = 2.2 * radius;
        for strand in 0..3 {
            let strand_phase = strand as f32 * (std::f32::consts::TAU / 3.0);
            let pulse_t =
                (phase * 0.72 + (strand as f32) * 0.33 + (idx as f32) * 0.17).rem_euclid(1.0);
            for (k, slot) in h_pts.iter_mut().enumerate() {
                let t_h = (k as f32) / (HELIX_STEPS as f32);
                let z = rotor.center.z - t_h * col_height;
                // Momentum teorisi slipstream daralması: diskte 1.0*R -> aşağıda 0.85*R
                let r_slip = radius * (1.0 - 0.15 * (1.0 - (-3.0 * t_h).exp()));
                let theta = dir * (t_h * 2.4 * std::f32::consts::TAU - phase * 3.4) + strand_phase;
                let x = rotor.center.x + r_slip * theta.cos();
                let y = rotor.center.y + r_slip * theta.sin();
                *slot = project(Vec3::new(x, y, z));
            }
            for k in 0..HELIX_STEPS {
                let (Some(a), Some(b_pt)) = (h_pts[k], h_pts[k + 1]) else {
                    continue;
                };
                let t_mid = (k as f32 + 0.5) / (HELIX_STEPS as f32);
                let fade = (t_mid / 0.08).min(1.0) * (1.0 - t_mid).powf(1.35);
                let d_pulse = (t_mid - pulse_t).abs();
                let glow = if d_pulse < 0.14 {
                    (1.0 - d_pulse / 0.14).powi(2)
                } else {
                    0.0
                };
                let alpha = (0.34 + 0.54 * glow) * fade;
                let width = (1.2 + 1.2 * glow) * (1.0 - 0.35 * t_mid);
                let col = lerp_flow_color(downwash_rgb, pulse_rgb, glow, alpha);
                painter.line_segment([a, b_pt], Stroke::new(width, col));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval(dt: DroneType) -> (Project, Model) {
        let mut p = Project::default();
        p.set_drone_type(dt);
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        (p, m)
    }

    #[test]
    fn scene_rebuilds_only_on_change() {
        let (mut p, m) = eval(DroneType::FixedWingConventional);
        let mut st = ViewportState::default();
        st.update_scene(&p, &m);
        let v = st.scene_version;
        st.update_scene(&p, &m);
        assert_eq!(st.scene_version, v);
        p.b = 2.0;
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        st.update_scene(&p, &m);
        assert_ne!(st.scene_version, v);
        assert!(!st.scene().is_empty());
    }

    #[test]
    fn presets_animate_and_are_detected() {
        let (p, m) = eval(DroneType::Multirotor);
        let mut st = ViewportState::default();
        st.update_scene(&p, &m);
        st.go_preset(Preset::Top, 1.6);
        let goal = st.goal.unwrap();
        for _ in 0..600 {
            if camera::approach(&mut st.cam, &goal, 0.016) {
                break;
            }
        }
        st.goal = None;
        assert_eq!(st.current_preset(), Some(Preset::Top));
    }

    #[test]
    fn summary_mentions_geometry_without_duplicate_kpis() {
        let (p, m) = eval(DroneType::FixedWingConventional);
        let s = summary_text(&p, &m, &Scene::default());
        assert!(s.contains(&fmt_length_m(p.b)));
        assert!(!s.contains(&fmt_mass_kg(m.weight.m_mtow)));
        assert!(!s.contains("SM "));
        let (p, m) = eval(DroneType::Multirotor);
        let s = summary_text(&p, &m, &Scene::default());
        assert!(s.contains(&fmt_length_m(p.mr_frame_size)));
        assert!(!s.contains(&fmt_mass_kg(m.mr.m_mtow)));
    }

    #[test]
    fn grid_is_built_and_cached() {
        let (p, m) = eval(DroneType::FixedWingConventional);
        let mut st = ViewportState::default();
        st.update_scene(&p, &m);
        st.ensure_grid();
        let v = st.grid.version;
        assert!(!st.grid.minor.is_empty() || !st.grid.major.is_empty());
        st.ensure_grid();
        assert_eq!(st.grid.version, v);
    }

    /// Her tür ve görünüm modu için başsız kare: panik yok (GL geri çağrısı burada çalışmaz).
    #[test]
    fn viewport_renders_headless_for_all_types() {
        for dt in DroneType::ALL {
            let (p, m) = eval(dt);
            let mut st = ViewportState::default();
            let ctx = egui::Context::default();
            for mode in [
                ViewMode::Model3d,
                ViewMode::Schematic2d,
                ViewMode::Chart,
                ViewMode::Formulas,
            ] {
                st.mode = mode;
                for with_chart in [false, true] {
                    let mut input = egui::RawInput::default();
                    input.screen_rect = Some(Rect::from_min_size(Pos2::ZERO, vec2(900.0, 500.0)));
                    let mut drawn = false;
                    let mut out = ctx.run_ui(input, |ui| {
                        egui::CentralPanel::default().show(ui, |ui| {
                            let mut draw = |ui: &mut Ui, _h: f32| {
                                drawn = true;
                                ui.label("chart");
                            };
                            let chart = with_chart.then_some(ChartSpec {
                                label: "Grafik",
                                draw: &mut draw,
                            });
                            show(ui, &mut st, &p, &m, chart, None, |_| {})
                        });
                    });
                    out.textures_delta.clear();
                    // Grafik yalnız seçiliyse ve adım sağlıyorsa çizilir.
                    assert_eq!(
                        drawn,
                        with_chart && mode == ViewMode::Chart,
                        "{dt:?} {mode:?}"
                    );
                    // Grafiği olmayan adımda seçim korunur.
                    assert_eq!(st.mode, mode);
                }
            }
            // GL hatası simülasyonu: 2D'ye düşer, panik yok.
            st.gl_failed.store(true, Ordering::Relaxed);
            st.mode = ViewMode::Model3d;
            let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
                egui::CentralPanel::default()
                    .show(ui, |ui| show(ui, &mut st, &p, &m, None, None, |_| {}));
            });
            out.textures_delta.clear();
        }
    }

    #[test]
    fn display_styles_select_visible_parts() {
        for tk in [&theme::DARK, &theme::LIGHT] {
            let solid = part_colors(tk, DisplayStyle::Solid);
            assert!(solid.iter().all(|(k, _)| !matches!(
                k,
                PartKind::Rib | PartKind::Spar | PartKind::Former | PartKind::Bay
            )));
            assert!(solid.iter().all(|(k, c)| k.translucent() || c[3] == 1.0));
            for style in [DisplayStyle::Structure, DisplayStyle::Exploded] {
                let v = part_colors(tk, style);
                for k in [
                    PartKind::Rib,
                    PartKind::Spar,
                    PartKind::Former,
                    PartKind::Bay,
                ] {
                    assert!(v.iter().any(|(q, _)| *q == k));
                }
                let wing = v.iter().find(|(k, _)| *k == PartKind::Wing).unwrap();
                assert!(wing.1[3] < 1.0, "dış yüzey saydam olmalı");
            }
            // Her çizilen türün bir malzemesi var.
            let mats = part_materials();
            assert!(mats.iter().any(|(k, _)| *k == PartKind::Canopy));
            for k in PartKind::ALL {
                assert!(mats.iter().any(|(q, _)| *q == k), "malzeme eksik: {k:?}");
            }
            for (k, _) in part_colors(tk, DisplayStyle::Structure) {
                assert!(
                    k == PartKind::Rotor || mats.iter().any(|(q, _)| *q == k),
                    "{k:?}"
                );
            }
        }
        assert_eq!(DisplayStyle::default(), DisplayStyle::Solid);
        let off = explode_offsets(1.0);
        assert!(off.iter().any(|(k, o)| *k == PartKind::Wing && o[2] > 0.0));
        assert!(
            off.iter()
                .any(|(k, o)| *k == PartKind::Canopy && o[2] > 0.0)
        );
        assert!(!off.iter().any(|(k, _)| *k == PartKind::Rib));
    }

    #[test]
    fn every_style_renders_headless() {
        let (p, m) = eval(DroneType::VtolQuadplane);
        let mut st = ViewportState::default();
        let ctx = egui::Context::default();
        for style in [
            DisplayStyle::Solid,
            DisplayStyle::Structure,
            DisplayStyle::Exploded,
        ] {
            st.style = style;
            let mut input = egui::RawInput::default();
            input.screen_rect = Some(Rect::from_min_size(Pos2::ZERO, vec2(900.0, 500.0)));
            let mut out = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default()
                    .show(ui, |ui| show(ui, &mut st, &p, &m, None, None, |_| {}));
            });
            out.textures_delta.clear();
        }
    }

    #[test]
    fn diagnostics_toggle_renders_headless_for_all_types() {
        for dt in DroneType::ALL {
            let (p, m) = eval(dt);
            let mut st = ViewportState::default();
            assert!(!st.show_diagnostics);
            st.show_diagnostics = true;
            let ctx = egui::Context::default();
            let mut input = egui::RawInput::default();
            input.screen_rect = Some(Rect::from_min_size(Pos2::ZERO, vec2(900.0, 500.0)));
            let mut out = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default()
                    .show(ui, |ui| show(ui, &mut st, &p, &m, None, None, |_| {}));
            });
            out.textures_delta.clear();
            assert!(!st.diagnostics.thrust_arrows.is_empty(), "{dt:?}");
            assert!(!st.diagnostics.clearance_rings.is_empty(), "{dt:?}");
            if dt == DroneType::Multirotor {
                assert!(st.diagnostics.cg_np_band.is_none());
            } else {
                assert!(st.diagnostics.cg_np_band.is_some(), "{dt:?}");
            }
        }
    }

    #[test]
    fn preview_animation_deflects_controls_and_spins_props() {
        let (p, m) = eval(DroneType::FixedWingConventional);
        let mut st = ViewportState::default();
        st.update_scene(&p, &m);
        let dynp = build_preview_animation(&st.scene, 0.75, &[]);
        assert_eq!(dynp.control_models.len(), st.scene.controls.len());
        assert_eq!(dynp.prop_models.len(), st.scene.rotors.len());
        assert_eq!(dynp.disc_alphas.len(), st.scene.rotors.len());
        assert!(dynp.disc_alphas.iter().all(|&a| a > 0.5));
        let ident = Mat4::IDENTITY.to_cols_array();
        assert!(dynp.control_models.iter().any(|m| *m != ident));
        assert!(dynp.prop_models.iter().any(|m| *m != ident));
    }

    #[test]
    fn lighting_presets_and_animation_render_headless() {
        let (p, m) = eval(DroneType::FixedWingConventional);
        let ctx = egui::Context::default();
        for lighting in [
            gl::LightingPreset::Studio,
            gl::LightingPreset::Outdoor,
            gl::LightingPreset::Blueprint,
        ] {
            let mut st = ViewportState::default();
            st.lighting = lighting;
            st.animate = true;
            st.turntable = true;
            st.show_diagnostics = true;
            let mut input = egui::RawInput::default();
            input.screen_rect = Some(Rect::from_min_size(Pos2::ZERO, vec2(960.0, 540.0)));
            let mut out = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default()
                    .show(ui, |ui| show(ui, &mut st, &p, &m, None, None, |_| {}));
            });
            out.textures_delta.clear();
        }
    }

    #[test]
    fn livery_palettes_cover_all_part_kinds_and_stealth_materials() {
        assert_eq!(Livery::default(), Livery::Classic);
        for tk in [&theme::DARK, &theme::LIGHT] {
            assert_eq!(
                part_colors_with_livery(tk, DisplayStyle::Solid, Livery::Classic),
                part_colors(tk, DisplayStyle::Solid)
            );
            assert_eq!(
                part_colors_with_livery(tk, DisplayStyle::Structure, Livery::Classic),
                part_colors(tk, DisplayStyle::Structure)
            );
            for livery in Livery::ALL {
                let structure = part_colors_with_livery(tk, DisplayStyle::Structure, livery);
                for k in PartKind::ALL {
                    assert!(
                        structure.iter().any(|(q, _)| *q == k),
                        "livery {livery:?} missing color for {k:?}"
                    );
                }
                let solid = part_colors_with_livery(tk, DisplayStyle::Solid, livery);
                assert!(
                    solid
                        .iter()
                        .all(|(k, c)| k.translucent() || (c[3] - 1.0).abs() < 1e-6),
                    "livery {livery:?} solid alpha mismatch"
                );
                let mats = part_materials_for_livery(false, livery);
                for k in PartKind::ALL {
                    assert!(
                        mats.iter().any(|(q, _)| *q == k),
                        "livery {livery:?} missing material for {k:?}"
                    );
                }
            }
        }
        let classic_mats = part_materials_for_livery(false, Livery::Classic);
        let stealth_mats = part_materials_for_livery(false, Livery::Stealth);
        let wing_rough = |mats: &[(PartKind, [f32; 4])]| {
            mats.iter()
                .find(|(k, _)| *k == PartKind::Wing)
                .map(|(_, m)| m[0])
                .unwrap()
        };
        assert!(
            wing_rough(&stealth_mats) > wing_rough(&classic_mats),
            "Stealth livery should have higher matte roughness than Classic"
        );
    }

    #[test]
    fn airflow_and_liveries_render_headless_for_fixed_wing_vtol_and_multirotor() {
        for dt in [
            DroneType::FixedWingConventional,
            DroneType::VtolQuadplane,
            DroneType::Multirotor,
        ] {
            let (p, m) = eval(dt);
            let ctx = egui::Context::default();
            let mut st = ViewportState::default();
            assert!(!st.show_flow);
            st.show_flow = true;
            for (idx, &livery) in Livery::ALL.iter().enumerate() {
                st.livery = livery;
                st.cam.projection = if idx.is_multiple_of(2) {
                    Projection::Perspective
                } else {
                    Projection::Orthographic
                };
                st.flow_phase = idx as f32 * 0.45;
                let mut input = egui::RawInput::default();
                input.screen_rect = Some(Rect::from_min_size(Pos2::ZERO, vec2(960.0, 540.0)));
                let mut out = ctx.run_ui(input, |ui| {
                    egui::CentralPanel::default()
                        .show(ui, |ui| show(ui, &mut st, &p, &m, None, None, |_| {}));
                });
                out.textures_delta.clear();
                assert!(st.flow_phase.is_finite());
            }
        }
    }
}
