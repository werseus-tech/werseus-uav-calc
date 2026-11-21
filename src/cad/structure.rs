// SPDX-License-Identifier: AGPL-3.0-or-later
//! Parçaların iç yapısı (FreeCAD'siz, saf Rust): taşıyıcı yüzeylerde kabuk, kök kaburgası,
//! ara kaburgalar ve kiriş kanalı; gövdede kabuk ve halka postalar (former).
//!
//! Bu modül yapı ölçülerinin tek kaynağıdır: FreeCAD betikleri (`cad::freecad`) Spreadsheet
//! değerlerini buradan alır; uygulama içi 3B görünüm de aynı değerleri buradan okuyabilir:
//! `Layout::new(p, m).wing.structure()`, `.tail_h.structure()`, `.fuselage.structure()`.
//! Tüm uzunluklar mm; konumlar ilgili parçanın yerel çerçevesindedir.

use super::geom::{FuseProfile, SparAxis, SurfaceGeom, add, scale, sub, unit};

/// Profil kesiti başına (üst ve alt yüzey ayrı ayrı) örnek nokta aralığı sayısı. Kesit, bu
/// noktalardan geçen tek bir B-spline'dır; az nokta, FreeCAD çizim çözücüsünün tam
/// kısıtlı kutup (pole) kısıtlarını hızlı ve kararlı çözmesini sağlar.
pub const SECTION_SEGMENTS_PER_SIDE: usize = 16;
/// İç boşluk (kabuk içi) kesitinde yüzey başına nokta aralığı sayısı.
pub const INNER_SEGMENTS_PER_SIDE: usize = 12;
/// Kanatta hedef kaburga aralığı [mm].
pub const WING_RIB_PITCH_MM: f64 = 120.0;
/// Kuyruk yüzeyleri ve winglet'te hedef kaburga aralığı [mm].
pub const TAIL_RIB_PITCH_MM: f64 = 100.0;
/// Gövdede hedef posta (former) aralığı [mm].
pub const FORMER_PITCH_MM: f64 = 150.0;
/// En çok kaburga bölmesi (bay) sayısı.
pub const MAX_RIB_BAYS: u32 = 24;
/// En çok posta sayısı.
pub const MAX_FORMERS: u32 = 10;

/// Kaburga/posta kalınlığı: et kalınlığının 3 katı, en az 2 mm.
pub fn web_thickness_mm(wall_mm: f64) -> f64 {
    (3.0 * wall_mm).max(2.0)
}

/// Standart mikro servo yuvası ölçüleri (23.0 × 12.0 mm, SG90/MG90S sınıfı).
pub const MICRO_SERVO_LEN_X_MM: f64 = 23.0;
pub const MICRO_SERVO_WIDTH_Z_MM: f64 = 12.0;
/// Kanat içi kablo kanalı anma çapı [mm].
pub const SERVO_CABLE_CHANNEL_DIA_MM: f64 = 6.0;

/// Taşıyıcı yüzey firar kenarındaki kontrol yüzeyi boşluğu (mm / kord oranı).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct ControlCutoutSpec {
    pub z_a: f64,
    pub z_b: f64,
    pub x_h: f64,
}

/// Mikro servo yuvası (23.0 × 12.0 mm) yerleşimi: kesit yerel çerçevesinde (mm).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct ServoPocketSpec {
    pub x_center: f64,
    pub z_center: f64,
    pub len_x: f64,
    pub width_z: f64,
    pub depth_y: f64,
    pub y_bottom: f64,
    pub yaw_rad: f64,
    pub bx: f64,
    pub by: f64,
}

/// Açıklık boyunca kök kaburgasından servo yuvasına uzanan kablo kanalı (mm).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct CableChannelSpec {
    pub start: [f64; 3],
    pub dir: [f64; 3],
    pub length: f64,
    pub dia_mm: f64,
}

/// Taşıyıcı yüzeyin (bir yarısının) iç yapısı. Açıklık yerel Z ekseni boyuncadır: kök z = 0,
/// uç z = `span`. Kabuk (`wall_mm` > 0) kök kaburgası [0, root_rib], uç kapağı
/// [span - wall, span] ve aradaki `rib_bays` bölme arasında `rib_bays - 1` ara kaburgadan oluşur.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceStructure {
    pub span_mm: f64,
    /// Kabuk et kalınlığı; 0 ise dolu katı (kaburga yok).
    pub wall_mm: f64,
    /// Kök kaburgası kalınlığı (kiriş deliği buradan geçer).
    pub root_rib_mm: f64,
    /// Ara kaburga kalınlığı.
    pub rib_t_mm: f64,
    /// Kaburgalar arası bölme sayısı (1 ise ara kaburga yok). Sıfır: içi boş değil.
    pub rib_bays: u32,
    /// Kiriş kanalı (kök kaburgasından ve tüm ara kaburgalardan geçer).
    pub spar: Option<SparAxis>,
    /// İç kabuk boşluğunun en büyük kord oranı (arka yalancı kiriş koruması).
    pub max_inner_x_frac: Option<f64>,
}

impl SurfaceStructure {
    /// `wall_mm`, kök kaburgası ve hedef kaburga aralığından yapı. Kabuğa yer yoksa dolu.
    pub fn new(span_mm: f64, wall_mm: f64, spar: Option<SparAxis>, pitch_target_mm: f64) -> Self {
        let root_rib_mm = spar.map(|a| a.root_rib).unwrap_or(wall_mm);
        let rib_t_mm = web_thickness_mm(wall_mm);
        let free = span_mm - wall_mm - root_rib_mm;
        let rib_bays = if wall_mm > 0.0 && free.is_finite() && free > 1.0 {
            let n = (free / pitch_target_mm.max(1.0)).ceil().max(1.0) as u32;
            // Her bölme en az iki kaburga kalınlığı + 5 mm uzunlukta kalmalı.
            let n_fit = ((free + rib_t_mm) / (3.0 * rib_t_mm + 5.0))
                .floor()
                .max(1.0) as u32;
            n.min(n_fit).clamp(1, MAX_RIB_BAYS)
        } else {
            0
        };
        Self {
            span_mm,
            wall_mm,
            root_rib_mm,
            rib_t_mm,
            rib_bays,
            spar,
            max_inner_x_frac: None,
        }
    }

    pub fn with_max_inner_x_frac(mut self, max_x: Option<f64>) -> Self {
        self.max_inner_x_frac = max_x.filter(|x| x.is_finite());
        self
    }

    pub fn is_hollow(&self) -> bool {
        self.rib_bays > 0
    }

    /// Kaburga merkezleri arası uzaklık.
    pub fn rib_pitch_mm(&self) -> f64 {
        if self.rib_bays == 0 {
            return 0.0;
        }
        (self.span_mm - self.wall_mm - self.root_rib_mm) / self.rib_bays as f64
    }

    /// Ara kaburga merkezlerinin açıklık konumları.
    pub fn rib_stations_mm(&self) -> Vec<f64> {
        let p = self.rib_pitch_mm();
        (1..self.rib_bays)
            .map(|k| self.root_rib_mm + k as f64 * p)
            .collect()
    }

    /// İçi boş bölmelerin [z_a, z_b] açıklık aralıkları (kökten uca).
    pub fn bays_mm(&self) -> Vec<(f64, f64)> {
        let n = self.rib_bays;
        let p = self.rib_pitch_mm();
        let h = self.rib_t_mm / 2.0;
        (0..n)
            .map(|k| {
                let za = self.root_rib_mm + k as f64 * p + if k > 0 { h } else { 0.0 };
                let zb = self.root_rib_mm + (k + 1) as f64 * p - if k + 1 < n { h } else { 0.0 };
                (za, zb)
            })
            .collect()
    }
}

/// Gövde iç yapısı: kabuk ve halka postalar. Gövde X ekseni boyunca (burun x = 0).
#[derive(Clone, Debug, PartialEq)]
pub struct FuselageStructure {
    pub length_mm: f64,
    /// Kabuk et kalınlığı; 0 ise dolu katı (posta yok).
    pub wall_mm: f64,
    pub former_t_mm: f64,
    /// Postanın kabuktan içeri doğru halka genişliği (kalan orta açıklık geçiş içindir).
    pub former_depth_mm: f64,
    /// Posta merkezleri, gövde boyuna oranla (0..1).
    pub former_fracs: Vec<f64>,
}

impl FuselageStructure {
    pub fn new(prof: &FuseProfile, r_max_mm: f64, wall_mm: f64) -> Self {
        let length_mm = prof.length();
        let former_t_mm = web_thickness_mm(wall_mm);
        let former_depth_mm = (0.12 * r_max_mm).max(3.0);
        let mut former_fracs = Vec::new();
        if wall_mm > 0.0 && length_mm > 0.0 {
            let n = ((length_mm / FORMER_PITCH_MM).round() as i64 - 1).clamp(1, MAX_FORMERS as i64);
            for k in 1..=n {
                let f = k as f64 / (n + 1) as f64;
                // Posta, iç yarıçapın yarısından fazlasını kapatmamalı (geçiş açıklığı kalsın).
                let r_in = prof.r_at(f * length_mm) - wall_mm;
                if r_in - former_depth_mm >= 0.4 * r_in && r_in > 4.0 {
                    former_fracs.push(f);
                }
            }
        }
        Self {
            length_mm,
            wall_mm,
            former_t_mm,
            former_depth_mm,
            former_fracs,
        }
    }

    /// Posta merkezlerinin x konumları [mm].
    pub fn former_stations_mm(&self) -> Vec<f64> {
        self.former_fracs
            .iter()
            .map(|f| f * self.length_mm)
            .collect()
    }
}

/// Kontrol yüzeyi açıklığının ortasında (`z_servo`) 23×12 mm mikro servo yuvası hesaplar.
/// Kord >= 90 mm, yerel kalınlık >= 8 mm, bölme boyu >= 40 mm, ana kirişe >= 4 mm açıklık
/// ve üst deride >= `max(1.5, wall)` kalınlık koşullarını sağlamazsa `None` döner.
pub fn compute_servo_pocket(
    g: &SurfaceGeom,
    wall_mm: f64,
    spar_x_frac: f64,
    spar_od_mm: f64,
    dihedral_deg: f64,
    twist_deg: f64,
    cutout: ControlCutoutSpec,
) -> Option<ServoPocketSpec> {
    if ![
        wall_mm,
        spar_x_frac,
        spar_od_mm,
        dihedral_deg,
        twist_deg,
        g.sweep_le_deg,
        cutout.z_a,
        cutout.z_b,
        cutout.x_h,
    ]
    .iter()
    .all(|v| v.is_finite())
        || wall_mm < 0.0
    {
        return None;
    }
    if cutout.z_b - cutout.z_a < 40.0 {
        return None;
    }
    let z_center = 0.5 * (cutout.z_a + cutout.z_b);
    let sec = g.section_at(z_center, dihedral_deg, twist_deg);
    let c = sec.chord;
    if !(c.is_finite() && c >= 90.0) {
        return None;
    }
    let len_x = MICRO_SERVO_LEN_X_MM;
    let width_z = MICRO_SERVO_WIDTH_Z_MM;
    let web = web_thickness_mm(wall_mm);
    // Across ±0.5 * width_z (±6 mm) in span, wing sweep shifts the hinge line and spar in X.
    let sweep_shear = 0.5 * width_z * g.sweep_le_deg.to_radians().tan().abs();
    let x_rear_max = cutout.x_h * c - web - 1.5 - sweep_shear;
    let spar_rear = if spar_od_mm > 0.0 {
        spar_x_frac * c + 0.5 * spar_od_mm
    } else {
        0.15 * c
    };
    let x_front_min = spar_rear + 4.0 + sweep_shear;
    if x_rear_max - x_front_min < len_x {
        return None;
    }
    let x_center = x_rear_max - 0.5 * len_x;
    let xf_mid = (x_center / c).clamp(0.05, 0.95);
    if g.profile.thickness(xf_mid) * c < 8.0 {
        return None;
    }
    let xf0 = ((x_center - 0.5 * len_x) / c).clamp(0.02, 0.98);
    let xf1 = ((x_center + 0.5 * len_x) / c).clamp(0.02, 0.98);
    let mut yu_min = f64::INFINITY;
    let mut yl_min = f64::INFINITY;
    let mut yl_max = f64::NEG_INFINITY;
    for i in 0..=4 {
        let xf = xf0 + (xf1 - xf0) * (i as f64) / 4.0;
        yu_min = yu_min.min(g.profile.yu(xf) * c);
        let yl = g.profile.yl(xf) * c;
        yl_min = yl_min.min(yl);
        yl_max = yl_max.max(yl);
    }
    let top_skin = wall_mm.max(1.5);
    let y_top = yu_min - top_skin;
    if y_top - yl_max < 5.0 {
        return None;
    }
    let y_bottom = yl_min - 1.0;
    let depth_y = y_top - y_bottom;
    if !(depth_y.is_finite() && depth_y > 5.0) {
        return None;
    }
    Some(ServoPocketSpec {
        x_center,
        z_center,
        len_x,
        width_z,
        depth_y,
        y_bottom,
        yaw_rad: sec.yaw_rad,
        bx: sec.base_x,
        by: sec.base_y,
    })
}

/// Kök kaburgasından (`z = -1.0`) en dış servo yuvasına (`z_servo`) uzanan açıklık içi
/// kablo kanalı (`x_cable_frac = 0.5 * (spar_x_frac + x_h)`). Çap en çok `6.0 mm` ve
/// `0.55 * (th - 2*wall)` ile sınırlanır; `< 3.0 mm` kalırsa `None`.
pub fn compute_cable_channel(
    g: &SurfaceGeom,
    wall_mm: f64,
    spar_x_frac: f64,
    dihedral_deg: f64,
    twist_deg: f64,
    z_servo: f64,
    x_h: f64,
) -> Option<CableChannelSpec> {
    if ![wall_mm, spar_x_frac, dihedral_deg, twist_deg, z_servo, x_h]
        .iter()
        .all(|v| v.is_finite())
        || wall_mm < 0.0
        || z_servo <= 5.0
    {
        return None;
    }
    let x_cable_frac = (0.5 * (spar_x_frac + x_h)).clamp(0.10, 0.90);
    let c_min = g.chord_at(z_servo).min(g.c_root);
    let th = g.profile.thickness(x_cable_frac) * c_min;
    let dia_mm = SERVO_CABLE_CHANNEL_DIA_MM.min(0.55 * (th - 2.0 * wall_mm));
    if !dia_mm.is_finite() || dia_mm < 3.0 {
        return None;
    }
    let y_mid = 0.5 * (g.profile.yu(x_cable_frac) + g.profile.yl(x_cable_frac));
    let p0 = g.point_with_attitude(0.0, x_cable_frac, y_mid, dihedral_deg, twist_deg);
    let p1 = g.point_with_attitude(z_servo, x_cable_frac, y_mid, dihedral_deg, twist_deg);
    let dir = unit(sub(p1, p0));
    if dir[2] <= 1e-6 {
        return None;
    }
    let s0 = -1.0 / dir[2];
    let s1 = z_servo / dir[2];
    let start = add(p0, scale(dir, s0));
    let length = s1 - s0;
    if !(length.is_finite() && length > 5.0) {
        return None;
    }
    Some(CableChannelSpec {
        start,
        dir,
        length,
        dia_mm,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::geom::Profile;

    #[test]
    fn bays_cover_span_between_root_rib_and_tip_cap() {
        let s = SurfaceStructure::new(800.0, 0.8, None, WING_RIB_PITCH_MM);
        assert!(s.is_hollow());
        assert_eq!(s.rib_bays, 7);
        let bays = s.bays_mm();
        assert_eq!(bays.len(), 7);
        assert!((bays[0].0 - s.root_rib_mm).abs() < 1e-9);
        assert!((bays[6].1 - (800.0 - 0.8)).abs() < 1e-9);
        // Komşu bölmeler arasında tam bir kaburga kalınlığı kalır.
        for w in bays.windows(2) {
            assert!((w[1].0 - w[0].1 - s.rib_t_mm).abs() < 1e-9);
        }
        assert_eq!(s.rib_stations_mm().len(), 6);
    }

    #[test]
    fn solid_surface_has_no_ribs() {
        let s = SurfaceStructure::new(300.0, 0.0, None, TAIL_RIB_PITCH_MM);
        assert!(!s.is_hollow());
        assert!(s.bays_mm().is_empty() && s.rib_stations_mm().is_empty());
        // Çok kısa yüzey: tek bölme.
        let s = SurfaceStructure::new(20.0, 0.5, None, TAIL_RIB_PITCH_MM);
        assert_eq!(s.rib_bays, 1);
    }

    #[test]
    fn formers_leave_a_passage() {
        let prof = FuseProfile::new(900.0, 55.0, 25.0, 16.0, 0.25, 0.35);
        let f = FuselageStructure::new(&prof, 55.0, 0.8);
        assert!(!f.former_fracs.is_empty());
        for x in f.former_stations_mm() {
            assert!(x > 0.0 && x < 900.0);
            let r_in = prof.r_at(x) - 0.8;
            assert!(r_in - f.former_depth_mm > 0.0);
        }
        assert!(
            FuselageStructure::new(&prof, 55.0, 0.0)
                .former_fracs
                .is_empty()
        );
    }

    #[test]
    fn servo_pocket_and_cable_channel_respect_clearances_and_thresholds() {
        let pts = crate::cad::airfoil::generate_naca4_points("2412", 80, true).unwrap();
        let g = SurfaceGeom {
            profile: Profile::new(&pts).unwrap(),
            c_root: 250.0,
            c_tip: 150.0,
            span: 800.0,
            sweep_le_deg: 5.0,
        };
        let cutout = ControlCutoutSpec {
            z_a: 400.0,
            z_b: 720.0,
            x_h: 0.75,
        };
        let pocket = compute_servo_pocket(&g, 0.5, 0.25, 10.0, 3.0, -2.0, cutout).unwrap();
        assert_eq!(pocket.len_x, 23.0);
        assert_eq!(pocket.width_z, 12.0);
        assert!((pocket.z_center - 560.0).abs() < 1e-9);
        let c_servo = g.section_at(pocket.z_center, 3.0, -2.0).chord;
        assert!(pocket.x_center - 0.5 * pocket.len_x >= 0.25 * c_servo + 5.0 + 4.0 - 1e-9);
        assert!(pocket.x_center + 0.5 * pocket.len_x < 0.75 * c_servo);

        let chan = compute_cable_channel(&g, 0.5, 0.25, 3.0, -2.0, pocket.z_center, 0.75).unwrap();
        assert!((chan.start[2] - (-1.0)).abs() < 1e-9);
        assert!((chan.dia_mm - 6.0).abs() < 1e-9);
        let end = add(chan.start, scale(chan.dir, chan.length));
        assert!((end[2] - pocket.z_center).abs() < 1e-6);

        // Bay length < 40 mm -> no servo pocket
        let short_bay = ControlCutoutSpec {
            z_a: 400.0,
            z_b: 439.0,
            x_h: 0.75,
        };
        assert!(compute_servo_pocket(&g, 0.5, 0.25, 10.0, 3.0, -2.0, short_bay).is_none());

        // Chord < 90 mm -> no servo pocket
        let tiny = SurfaceGeom {
            c_root: 85.0,
            c_tip: 60.0,
            ..g
        };
        assert!(compute_servo_pocket(&tiny, 0.5, 0.25, 0.0, 0.0, 0.0, cutout).is_none());
        // Thin airfoil -> cable channel omitted if dia < 3.0 mm
        let thin_pts = crate::cad::airfoil::generate_naca4_points("0005", 80, true).unwrap();
        let thin = SurfaceGeom {
            profile: Profile::new(&thin_pts).unwrap(),
            c_root: 80.0,
            c_tip: 60.0,
            span: 300.0,
            sweep_le_deg: 0.0,
        };
        assert!(compute_cable_channel(&thin, 1.0, 0.25, 0.0, 0.0, 150.0, 0.65).is_none());
    }

    #[test]
    fn servo_pocket_accounts_for_high_sweep_shear() {
        let pts = crate::cad::airfoil::generate_naca4_points("2412", 80, true).unwrap();
        let g = SurfaceGeom {
            profile: Profile::new(&pts).unwrap(),
            c_root: 240.0,
            c_tip: 160.0,
            span: 600.0,
            sweep_le_deg: 45.0,
        };
        let cutout = ControlCutoutSpec {
            z_a: 250.0,
            z_b: 500.0,
            x_h: 0.75,
        };
        let wall = 0.5;
        let web = web_thickness_mm(wall);
        let pocket = compute_servo_pocket(&g, wall, 0.25, 10.0, 2.0, -3.0, cutout).unwrap();
        let sec = g.section_at(pocket.z_center, 2.0, -3.0);
        let shear = 6.0 * 45.0_f64.to_radians().tan();
        assert!((shear - 6.0).abs() < 1e-9);

        // Pocket rear stays ahead of hinge line by web + 1.5 + sweep_shear at center,
        // so its inboard corner (z_center - 6 mm) never breaches the rear false spar.
        let rear_local = pocket.x_center + 0.5 * pocket.len_x;
        assert!(
            rear_local <= cutout.x_h * sec.chord - web - 1.5 - shear + 1e-9,
            "rear_local={rear_local} breaches swept false spar"
        );
        let z_in = pocket.z_center - 0.5 * pocket.width_z;
        let hinge_x_in = g.le_x_at(z_in) + cutout.x_h * g.chord_at(z_in);
        let pocket_rear_x = sec.base_x + rear_local;
        assert!(
            pocket_rear_x <= hinge_x_in - web - 1.0,
            "pocket_rear_x={pocket_rear_x} too close to inboard hinge_x_in={hinge_x_in}"
        );

        // Pocket front clears the swept spar at its outboard corner (z_center + 6 mm).
        let front_local = pocket.x_center - 0.5 * pocket.len_x;
        let spar_rear = 0.25 * sec.chord + 5.0;
        assert!(
            front_local >= spar_rear + 4.0 + shear - 1e-9,
            "front_local={front_local} violates swept spar clearance"
        );

        // Tight chord where 0 deg sweep fits but 45 deg sweep shear leaves no room -> None.
        let tight_swept = SurfaceGeom {
            c_root: 100.0,
            c_tip: 100.0,
            span: 400.0,
            sweep_le_deg: 45.0,
            profile: g.profile.clone(),
        };
        let tight_straight = SurfaceGeom {
            sweep_le_deg: 0.0,
            ..tight_swept.clone()
        };
        let tight_cut = ControlCutoutSpec {
            z_a: 150.0,
            z_b: 300.0,
            x_h: 0.70,
        };
        assert!(
            compute_servo_pocket(&tight_straight, wall, 0.25, 10.0, 0.0, 0.0, tight_cut).is_some()
        );
        assert!(
            compute_servo_pocket(&tight_swept, wall, 0.25, 10.0, 0.0, 0.0, tight_cut).is_none()
        );
    }
}
