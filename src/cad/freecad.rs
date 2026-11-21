// SPDX-License-Identifier: AGPL-3.0-or-later
//! FreeCAD 1.1 uyumlu parametrik Python betiği üreticileri.
//! Tüm fonksiyonlar saf Rust string'i üretir ve bağımsız olarak birim testlerine tabi tutulabilir.

use super::geom::{
    ArmHoleLayout, CanopyHatch, FUSELAGE_STATION_FRACS, Frame, FuseProfile, MotorMountHoleLayout,
    PlateHoleLayout, Profile, SparAxis, SurfaceGeom, compute_arm_hole_layout,
    compute_motor_mount_hole_layout, compute_plate_hole_layout, fuselage_cabin_blend,
    fuselage_contour_unit_points,
};
use super::structure::{
    CableChannelSpec, ControlCutoutSpec, FuselageStructure, INNER_SEGMENTS_PER_SIDE,
    SECTION_SEGMENTS_PER_SIDE, ServoPocketSpec, SurfaceStructure, TAIL_RIB_PITCH_MM,
    WING_RIB_PITCH_MM, web_thickness_mm,
};
use crate::calc::Model;
use crate::calc::geometry::TailKind;
use crate::calc::multirotor::MultirotorLayout;
use crate::project::{DroneType, Project};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// Dışa aktarma seçenekleri.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ExportOptions {
    pub export_fcstd: bool,
    pub export_step: bool,
    pub export_stl: bool,
    pub out_dir: PathBuf,
}

impl Default for ExportOptions {
    fn default() -> Self {
        Self {
            export_fcstd: true,
            export_step: false,
            export_stl: false,
            out_dir: PathBuf::from("cad_output"),
        }
    }
}

fn surface_structure_for(
    g: &SurfaceGeom,
    span_mm: f64,
    wall_mm: f64,
    spar: Option<SparAxis>,
    pitch_mm: f64,
    cutouts: &[ControlCutoutSpec],
) -> SurfaceStructure {
    let c_min = g.chord_at(g.span - wall_mm).min(g.c_root).max(1e-6);
    let max_inner_x_frac = cutouts
        .iter()
        .map(|c| c.x_h)
        .filter(|x| x.is_finite())
        .reduce(f64::min)
        .map(|x_h| (x_h - web_thickness_mm(wall_mm) / c_min).clamp(0.25, 0.95));
    SurfaceStructure::new(span_mm, wall_mm, spar, pitch_mm).with_max_inner_x_frac(max_inner_x_frac)
}

/// Kanat parametreleri (tüm uzunluklar mm cinsindedir). Yerel çerçeve: X kord, Y kalınlık,
/// Z açıklık (kökten uca); kök hücum kenarı orijin. Betik sol yarıyı ve parametrik ayna
/// kopyasını (sağ yarı) üretir.
#[derive(Clone, Debug)]
pub struct WingCadParams {
    pub name: String,
    pub root_chord_mm: f64,
    pub tip_chord_mm: f64,
    pub half_span_mm: f64,
    pub sweep_le_deg: f64,
    pub dihedral_deg: f64,
    pub twist_deg: f64,
    pub spar_od_mm: f64,
    pub spar_id_mm: f64,
    pub spar_x_frac: f64,
    /// Kabuk et kalınlığı; 0 ise dolu katı.
    pub wall_mm: f64,
    pub root_profile: Vec<[f64; 2]>,
    pub tip_profile: Vec<[f64; 2]>,
    pub cutouts: Vec<ControlCutoutSpec>,
    pub servo_pockets: Vec<ServoPocketSpec>,
    pub cable_channel: Option<CableChannelSpec>,
}

impl WingCadParams {
    pub fn from_project(p: &Project, m: &Model) -> Self {
        Self::from_project_chords(p, m.wing.c_r * 1000.0, m.wing.c_t * 1000.0)
    }

    pub(crate) fn from_project_chords(p: &Project, root_chord_mm: f64, tip_chord_mm: f64) -> Self {
        let half_span_mm = (p.b / 2.0) * 1000.0;
        let spar_od_mm = p.d_spar_o * 1000.0;

        let root_profile = p.airfoil.points.clone();
        let tip_profile = p.airfoil.points.clone();
        let dihedral_deg = p.effective_dihedral_deg();
        let twist_deg = p.effective_twist_deg();

        Self {
            name: format!("{}_Kanat", sanitize_ident(&p.name)),
            root_chord_mm,
            tip_chord_mm,
            half_span_mm,
            sweep_le_deg: p.sweep_le_deg,
            dihedral_deg,
            twist_deg,
            spar_od_mm: spar_od_mm.max(4.0),
            spar_id_mm: (p.d_spar_i * 1000.0).max(0.0),
            spar_x_frac: 0.25,
            wall_mm: wall_mm_from(p),
            root_profile,
            tip_profile,
            cutouts: Vec::new(),
            servo_pockets: Vec::new(),
            cable_channel: None,
        }
    }

    /// Geometri (profil geçersizse simetrik NACA 0009). Profil, CAD kesitleriyle aynı az
    /// noktalı örneklemedir (yuvalar ve kelepçe semeri de bu noktaları kullanır).
    pub fn geom(&self) -> SurfaceGeom {
        SurfaceGeom {
            profile: profile_or_default(&self.root_profile).resampled(SECTION_SEGMENTS_PER_SIDE),
            c_root: self.root_chord_mm,
            c_tip: self.tip_chord_mm,
            span: self.half_span_mm,
            sweep_le_deg: self.sweep_le_deg,
        }
    }

    /// Kiriş ekseni (iç boşluğa sığmıyorsa `None`).
    pub fn spar(&self) -> Option<SparAxis> {
        self.geom().spar_axis_with_attitude(
            self.spar_x_frac,
            self.spar_od_mm,
            self.spar_id_mm,
            self.wall_mm,
            self.dihedral_deg,
            self.twist_deg,
        )
    }

    /// İç yapı (kabuk, kaburgalar, kiriş kanalı) — tek kaynak: `cad::structure`.
    pub fn structure(&self) -> SurfaceStructure {
        surface_structure_for(
            &self.geom(),
            self.half_span_mm,
            self.wall_mm,
            self.spar(),
            WING_RIB_PITCH_MM,
            &self.cutouts,
        )
    }
}

/// Projedeki kabuk et kalınlığı [mm] (0.3 mm altı kabul edilmez).
pub fn wall_mm_from(p: &Project) -> f64 {
    let w = p.t_wall * 1000.0;
    if w.is_finite() && w > 0.0 {
        w.max(0.3)
    } else {
        0.0
    }
}

/// Geçerli profil ya da simetrik NACA 0009 yedeği.
pub fn profile_or_default(points: &[[f64; 2]]) -> Profile {
    Profile::new(points).unwrap_or_else(|| {
        let sym = crate::cad::airfoil::generate_naca4_points("0009", 80, true).unwrap_or_default();
        Profile::new(&sym).expect("NACA 0009 geçerli")
    })
}

/// Kuyruk parametreleri (tüm uzunluklar mm cinsindedir).
#[derive(Clone, Debug)]
pub struct TailCadParams {
    pub name: String,
    pub tail_kind: TailKind,
    pub root_chord_mm: f64,
    pub tip_chord_mm: f64,
    pub span_mm: f64,
    pub sweep_le_deg: f64,
    pub angle_deg: f64,
    pub spar_od_mm: f64,
    pub spar_x_frac: f64,
    /// Kabuk et kalınlığı; 0 ise dolu katı.
    pub wall_mm: f64,
    /// Sol/sağ çift mi (sağ yarı parametrik ayna kopyası olarak üretilir)?
    pub mirrored_pair: bool,
    pub profile: Vec<[f64; 2]>,
    pub cutouts: Vec<ControlCutoutSpec>,
    pub servo_pockets: Vec<ServoPocketSpec>,
    pub cable_channel: Option<CableChannelSpec>,
}

impl TailCadParams {
    pub fn from_project(p: &Project, _m: &Model, kind: TailKind) -> Self {
        Self::from_project_only(p, kind)
    }

    pub(crate) fn from_project_only(p: &Project, kind: TailKind) -> Self {
        // NACA 0009 simetrik varsayılan
        let sym_pts =
            crate::cad::airfoil::generate_naca4_points("0009", 80, true).unwrap_or_default();
        let wall = wall_mm_from(p);

        match kind {
            TailKind::Conventional => {
                // Yatay kuyruk için
                let root_chord_mm = p.c_tail * 1000.0;
                let span_mm = if p.s_h > 0.0 && p.c_tail > 0.0 {
                    (p.s_h / p.c_tail) * 1000.0
                } else {
                    400.0
                };
                let profile = if !p.tail_airfoil_h.points.is_empty() {
                    p.tail_airfoil_h.points.clone()
                } else {
                    sym_pts
                };
                Self {
                    name: format!("{}_Yatay_Kuyruk", sanitize_ident(&p.name)),
                    tail_kind: kind,
                    root_chord_mm,
                    tip_chord_mm: root_chord_mm * 0.7,
                    span_mm: span_mm / 2.0, // Yarı açıklık
                    sweep_le_deg: 5.0,
                    angle_deg: 0.0,
                    spar_od_mm: 0.0,
                    spar_x_frac: 0.30,
                    wall_mm: wall,
                    mirrored_pair: true,
                    profile,
                    cutouts: Vec::new(),
                    servo_pockets: Vec::new(),
                    cable_channel: None,
                }
            }
            TailKind::VTail => {
                let root_chord_mm = p.c_tail * 1000.0;
                let span_mm = if p.s_vtail > 0.0 && p.c_tail > 0.0 {
                    (p.s_vtail / p.c_tail) * 500.0
                } else {
                    300.0
                };
                let profile = if !p.tail_airfoil_v.points.is_empty() {
                    p.tail_airfoil_v.points.clone()
                } else if !p.tail_airfoil_h.points.is_empty() {
                    p.tail_airfoil_h.points.clone()
                } else {
                    sym_pts
                };
                Self {
                    name: format!("{}_V_Kuyruk", sanitize_ident(&p.name)),
                    tail_kind: kind,
                    root_chord_mm,
                    tip_chord_mm: root_chord_mm * 0.7,
                    span_mm,
                    sweep_le_deg: 10.0,
                    angle_deg: p.gamma_v_deg,
                    spar_od_mm: 0.0,
                    spar_x_frac: 0.30,
                    wall_mm: wall,
                    mirrored_pair: true,
                    profile,
                    cutouts: Vec::new(),
                    servo_pockets: Vec::new(),
                    cable_channel: None,
                }
            }
            TailKind::FlyingWing => {
                // Dikey kanatçık (winglet): kökü kanat ucu kesitine oturur, kök kordu kanat uç
                // kordu kadardır. Profil: `tail_airfoil_v`, boşsa ana kanat profili, o da
                // yoksa simetrik NACA 0009.
                let w_in = crate::calc::geometry::WingIn {
                    b: p.b,
                    s: p.s,
                    taper: p.taper,
                    sweep_le_deg: p.sweep_le_deg,
                };
                let w_out = crate::calc::geometry::wing(&w_in);
                let wing =
                    WingCadParams::from_project_chords(p, w_out.c_r * 1000.0, w_out.c_t * 1000.0);
                let root_chord_mm = wing.tip_chord_mm.max(40.0);
                let profile = if !p.tail_airfoil_v.points.is_empty() {
                    p.tail_airfoil_v.points.clone()
                } else if !p.airfoil.points.is_empty() {
                    p.airfoil.points.clone()
                } else {
                    sym_pts
                };
                Self {
                    name: format!("{}_Winglet", sanitize_ident(&p.name)),
                    tail_kind: kind,
                    root_chord_mm,
                    tip_chord_mm: root_chord_mm * 0.6,
                    span_mm: (p.b * 1000.0 * 0.12).clamp(60.0, 300.0),
                    sweep_le_deg: 25.0,
                    angle_deg: 90.0,
                    spar_od_mm: 0.0,
                    spar_x_frac: 0.30,
                    wall_mm: wall,
                    mirrored_pair: true,
                    profile,
                    cutouts: Vec::new(),
                    servo_pockets: Vec::new(),
                    cable_channel: None,
                }
            }
        }
    }

    /// Konvansiyonel dikey kuyruk parametrelerini projeden üretir.
    /// Dikey kuyruk profili olarak `p.tail_airfoil_v` kullanılır (tanımsızsa simetrik NACA 0009).
    pub fn from_project_vertical(p: &Project, _m: &Model) -> Self {
        Self::from_project_vertical_only(p)
    }

    pub(crate) fn from_project_vertical_only(p: &Project) -> Self {
        let sym_pts =
            crate::cad::airfoil::generate_naca4_points("0009", 80, true).unwrap_or_default();
        let root_chord_mm = p.c_tail * 1000.0;
        let span_mm = if p.s_v > 0.0 && p.c_tail > 0.0 {
            (p.s_v / p.c_tail) * 1000.0
        } else {
            250.0
        };
        let profile = if !p.tail_airfoil_v.points.is_empty() {
            p.tail_airfoil_v.points.clone()
        } else {
            sym_pts
        };
        Self {
            name: format!("{}_Dikey_Kuyruk", sanitize_ident(&p.name)),
            tail_kind: TailKind::Conventional,
            root_chord_mm,
            tip_chord_mm: root_chord_mm * 0.7,
            span_mm,
            // Tek dikey yüzey: yükseklik = S_v / veter. Dikey kuyruklarda tipik ön kenar oku 15-30°;
            // orta değer 20° alındı (yatay kuyruk 5°, V-kuyruk 10°).
            sweep_le_deg: 20.0,
            angle_deg: 90.0,
            spar_od_mm: 0.0,
            spar_x_frac: 0.30,
            wall_mm: wall_mm_from(p),
            mirrored_pair: false,
            profile,
            cutouts: Vec::new(),
            servo_pockets: Vec::new(),
            cable_channel: None,
        }
    }

    pub fn geom(&self) -> SurfaceGeom {
        SurfaceGeom {
            profile: profile_or_default(&self.profile).resampled(SECTION_SEGMENTS_PER_SIDE),
            c_root: self.root_chord_mm,
            c_tip: self.tip_chord_mm,
            span: self.span_mm,
            sweep_le_deg: self.sweep_le_deg,
        }
    }

    /// İç yapı (kabuk ve kaburgalar; kuyrukta kiriş yok) — tek kaynak: `cad::structure`.
    pub fn structure(&self) -> SurfaceStructure {
        surface_structure_for(
            &self.geom(),
            self.span_mm,
            self.wall_mm,
            None,
            TAIL_RIB_PITCH_MM,
            &self.cutouts,
        )
    }
}

/// Ayrı kontrol yüzeyi (kanatçık, irtifa/istikamet dümeni, elevon, ruddervator, flap)
/// parametreleri (mm). Ebeveyn yüzeyin yerel çerçevesinde `[z_a + gap_z .. z_b - gap_z]`
/// aralığında, `x >= x_h` menteşe pahıyla üretilir.
#[derive(Clone, Debug)]
pub struct ControlSurfaceCadParams {
    pub name: String,
    pub surface_geom: SurfaceGeom,
    pub parent_span_mm: f64,
    pub z_a_mm: f64,
    pub z_b_mm: f64,
    pub gap_z_mm: f64,
    pub chord_frac: f64,
    pub hinge_bevel_deg: f64,
    pub sweep_le_deg: f64,
    pub dihedral_deg: f64,
    pub twist_deg: f64,
    pub mirrored_pair: bool,
    pub parent_profile: Vec<[f64; 2]>,
}

/// Bir taşıyıcı yüzeyin başka bir parçayı kesen "yuva tıkacı": yüzeyin [z0, z1] açıklık
/// aralığındaki birebir parçası (aynı kesit formülü), `m` ile ev sahibi parçanın yerel
/// koordinatlarına taşınır. z0, z1 negatifse ayna (sağ) tarafın parçasıdır.
#[derive(Clone, Debug, Serialize)]
pub struct PlugSpec {
    pub pts: Vec<[f64; 2]>,
    pub c_r: f64,
    pub c_t: f64,
    pub span: f64,
    pub sweep: f64,
    pub dihedral: f64,
    pub twist: f64,
    pub z0: f64,
    pub z1: f64,
    pub m: [f64; 16],
}

impl PlugSpec {
    pub fn new(g: &SurfaceGeom, z0: f64, z1: f64, host_from_surface: &Frame) -> Self {
        Self {
            pts: g.profile.pts.clone(),
            c_r: g.c_root,
            c_t: g.c_tip,
            span: g.span,
            sweep: g.sweep_le_deg,
            dihedral: 0.0,
            twist: 0.0,
            z0,
            z1,
            m: host_from_surface.matrix16(),
        }
    }

    pub fn with_attitude(mut self, dihedral: f64, twist: f64) -> Self {
        self.dihedral = dihedral;
        self.twist = twist;
        self
    }

    pub fn is_finite(&self) -> bool {
        self.pts.iter().flatten().all(|v| v.is_finite())
            && [
                self.c_r,
                self.c_t,
                self.span,
                self.sweep,
                self.dihedral,
                self.twist,
                self.z0,
                self.z1,
            ]
            .iter()
            .all(|v| v.is_finite())
            && self.m.iter().all(|v| v.is_finite())
    }
}

/// İniş takımı oturma yüzeyi: gövde altında düz bölge (x0..x1 arası, z = `z` düzlemi).
#[derive(Clone, Copy, Debug, Serialize)]
pub struct GearPad {
    pub x0: f64,
    pub x1: f64,
    pub z: f64,
}

/// Gövde parametreleri (tüm uzunluklar mm cinsindedir). Yerel çerçeve montaj çerçevesiyle
/// aynıdır: X kuyruğa doğru, Y sağa, Z yukarı; burun yüzü (firewall) x=0'da.
#[derive(Clone, Debug)]
pub struct FuselageCadParams {
    pub name: String,
    pub length_mm: f64,
    pub max_diameter_mm: f64,
    pub nose_r_mm: f64,
    pub tail_r_mm: f64,
    pub nose_ratio: f64,
    pub tail_ratio: f64,
    /// Kabuk et kalınlığı; 0 ise dolu katı.
    pub wall_mm: f64,
    /// Kanat/kuyruk yuvaları (gövdeden çıkarılan yüzey parçaları).
    pub plugs: Vec<PlugSpec>,
    pub pad: Option<GearPad>,
    pub canopy_hatch: Option<CanopyHatch>,
}

impl FuselageCadParams {
    /// Projenin tam montaj yerleşimine göre (yuvalar, iniş takımı yüzeyi) gövde.
    pub fn from_project(p: &Project, m: &Model) -> Self {
        crate::cad::layout::Layout::new(p, m).fuselage
    }

    pub fn profile(&self) -> FuseProfile {
        FuseProfile::new(
            self.length_mm,
            self.max_diameter_mm / 2.0,
            self.nose_r_mm,
            self.tail_r_mm,
            self.nose_ratio,
            self.tail_ratio,
        )
    }

    /// İç yapı (kabuk ve halka postalar) — tek kaynak: `cad::structure`.
    pub fn structure(&self) -> FuselageStructure {
        FuselageStructure::new(&self.profile(), self.max_diameter_mm / 2.0, self.wall_mm)
    }
}

/// Multirotor kol parametreleri (tüm uzunluklar mm cinsindedir). Yerel çerçeve: kol kökü
/// orijinde, X kol boyunca, kalınlık +Z; motor tablası merkezi x = arm_length - width/2.
#[derive(Clone, Debug)]
pub struct MultirotorArmCadParams {
    pub name: String,
    pub arm_length_mm: f64,
    pub width_mm: f64,
    pub thickness_mm: f64,
    pub motor_mount_pattern_mm: f64, // 16, 19 veya 25 mm
    pub motor_bolt_dia_mm: f64,      // 3.0 (M3) veya 2.0 (M2)
    pub motor_shaft_dia_mm: f64,     // 6.0 mm
    pub chassis_bolt_dia_mm: f64,    // 3.0 mm
    /// İlk şasi deliğinin kol kökünden uzaklığı.
    pub chassis_hole_x0_mm: f64,
    pub chassis_bolt_spacing_mm: f64,
    pub cable_channel_w_mm: f64,
}

impl MultirotorArmCadParams {
    pub fn from_project(p: &Project, m: &Model) -> Self {
        crate::cad::layout::Layout::new(p, m).mr_arm
    }

    pub fn hole_layout(&self) -> ArmHoleLayout {
        compute_arm_hole_layout(
            self.arm_length_mm,
            self.width_mm,
            self.motor_mount_pattern_mm,
            self.motor_bolt_dia_mm,
            self.chassis_hole_x0_mm,
            self.chassis_bolt_spacing_mm,
            self.chassis_bolt_dia_mm,
        )
    }
}

/// Multirotor merkez plaka parametreleri (tüm uzunluklar mm cinsindedir).
#[derive(Clone, Debug)]
pub struct MultirotorPlateCadParams {
    pub name: String,
    pub layout: MultirotorLayout,
    pub arm_count: u32,
    pub plate_radius_mm: f64,
    pub thickness_mm: f64,
    pub arm_width_mm: f64,
    pub chassis_bolt_dia_mm: f64,
    pub fc_mount_pattern_mm: f64, // 30.5 mm (M3)
    pub fc_20_pattern_mm: f64,    // 20.0 mm (M2)
    pub center_hole_dia_mm: f64,
    /// Kol bağlantı deliklerinin yarıçapları (kolun şasi delikleriyle aynı).
    pub arm_hole_r_mm: [f64; 2],
    pub standoff_r_mm: f64,
    pub standoff_angles_deg: Vec<f64>,
    pub is_top_plate: bool,
}

impl MultirotorPlateCadParams {
    pub fn from_project(p: &Project, m: &Model) -> Self {
        crate::cad::layout::Layout::new(p, m).mr_plate
    }

    pub fn hole_layout(&self) -> PlateHoleLayout {
        let angles = mr_arm_angles(self.layout, self.arm_count);
        compute_plate_hole_layout(
            self.fc_mount_pattern_mm,
            self.fc_20_pattern_mm,
            &angles,
            self.arm_hole_r_mm,
            self.standoff_r_mm,
            &self.standoff_angles_deg,
            self.is_top_plate,
        )
    }
}

/// Multirotor kol açıları [derece] (X, +, H; plaka delikleri ve montaj aynı listeyi kullanır).
pub fn mr_arm_angles(layout: MultirotorLayout, n: u32) -> Vec<f64> {
    let n = n.max(1);
    let even = |offset: f64| -> Vec<f64> {
        (0..n)
            .map(|i| offset + (i as f64) * 360.0 / (n as f64))
            .collect()
    };
    match (layout, n) {
        (MultirotorLayout::Plus, _) => even(0.0),
        (MultirotorLayout::H, 4) => vec![35.0, 145.0, 215.0, 325.0],
        (MultirotorLayout::H, _) | (MultirotorLayout::X, _) => even(180.0 / (n as f64)),
    }
}

/// Sabit kanat motor yuvası parametreleri (tüm uzunluklar mm cinsindedir). Yerel çerçeve:
/// plaka merkezi orijinde, arka yüz z=0, kalınlık +Z.
#[derive(Clone, Debug)]
pub struct MotorMountCadParams {
    pub name: String,
    pub mount_type: String, // "tractor" veya "pusher"
    pub plate_size_mm: f64,
    pub thickness_mm: f64,
    pub motor_bolt_pattern_mm: f64, // 16x19 veya 19x25 vb.
    pub motor_bolt_dia_mm: f64,
    pub shaft_hole_dia_mm: f64,
    pub firewall_bolt_spacing_mm: f64,
    pub firewall_bolt_dia_mm: f64,
    /// Motor cıvata dairesi faz açısı [derece] (sabit kanat: 0.0, multirotor kolu: 45.0).
    pub bolt_phase_deg: f64,
}

impl MotorMountCadParams {
    pub fn from_project(p: &Project, _m: &Model) -> Self {
        Self::from_project_only(p)
    }

    pub(crate) fn from_project_only(p: &Project) -> Self {
        let mount_type = if matches!(
            p.drone_type,
            DroneType::FlyingWing | DroneType::VtolQuadplane
        ) {
            "pusher".into()
        } else {
            "tractor".into()
        };
        Self {
            name: format!("{}_Motor_Yuvasi", sanitize_ident(&p.name)),
            mount_type,
            plate_size_mm: 50.0,
            thickness_mm: 4.0,
            motor_bolt_pattern_mm: 19.0,
            motor_bolt_dia_mm: 3.0,
            shaft_hole_dia_mm: 8.0,
            firewall_bolt_spacing_mm: 40.0,
            firewall_bolt_dia_mm: 3.5,
            bolt_phase_deg: 0.0,
        }
    }

    /// Firewall yüzünün cıvatalarını taşıması için gereken en küçük yarıçap.
    pub fn firewall_radius_mm(&self) -> f64 {
        // Delikler köşelerde (±s/2, ±s/2): merkezden uzaklık s/√2, artı delik yarıçapı ve kenar payı.
        self.firewall_bolt_spacing_mm * std::f64::consts::FRAC_1_SQRT_2
            + self.firewall_bolt_dia_mm / 2.0
            + 2.0
    }

    pub fn hole_layout(&self) -> MotorMountHoleLayout {
        compute_motor_mount_hole_layout(
            self.motor_bolt_pattern_mm,
            self.firewall_bolt_spacing_mm,
            self.bolt_phase_deg,
        )
    }
}

pub fn sanitize_filename(name: &str) -> String {
    let mut s = String::with_capacity(name.len());
    for c in name.chars() {
        match c {
            'ı' => s.push('i'),
            'İ' => s.push('I'),
            'ş' => s.push('s'),
            'Ş' => s.push('S'),
            'ğ' => s.push('g'),
            'Ğ' => s.push('G'),
            'ü' => s.push('u'),
            'Ü' => s.push('U'),
            'ö' => s.push('o'),
            'Ö' => s.push('O'),
            'ç' => s.push('c'),
            'Ç' => s.push('C'),
            c if c.is_ascii_alphanumeric() || c == '_' || c == '-' => s.push(c),
            _ => s.push('_'),
        }
    }
    if s.is_empty() {
        s.push_str("unnamed");
    }
    s
}

pub fn sanitize_ident(name: &str) -> String {
    if name.trim().is_empty() {
        return "part".to_string();
    }
    let transliterated = sanitize_filename(name);
    let mut s: String = transliterated
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if s.is_empty() {
        s.push_str("part");
    } else if s
        .chars()
        .next()
        .map(|c| c.is_ascii_digit())
        .unwrap_or(false)
    {
        s.insert(0, '_');
    }
    s
}

pub fn py_str_literal(s: &str) -> String {
    serde_json::to_string(s).unwrap_or_else(|_| "\"\"".to_string())
}

/// Üçgenleştirmeden hacim, alan ve ağırlık merkezi. OCC'nin `Shape.Volume` integrali çok
/// düğümlü B-spline loft yüzeylerinde belirgin hata verebildiği (kanat loftunda ~%20) için
/// kütle ve hacim kontrolleri bu fonksiyonla yapılır.
pub(crate) const PY_MESH_PROPS: &str = r#"
def mesh_props(shape, defl=0.05):
    """(hacim mm3, alan mm2, [cx, cy, cz]) - ucgenlestirilmis kopyadan."""
    import Mesh
    me = Mesh.Mesh(shape.tessellate(defl))
    c = me.CenterOfGravity
    return abs(float(me.Volume)), float(me.Area), [float(c.x), float(c.y), float(c.z)]
"#;

pub(crate) fn common_python_footer(
    part_name: &str,
    out_dir: &Path,
    export_options: &ExportOptions,
    test_param: &str,
    test_val_str: &str,
    segment_obj_names: &[String],
    main_obj_name: &str,
) -> String {
    let clean_part_name = sanitize_ident(part_name);
    let out_dir_py = py_str_literal(&out_dir.to_string_lossy().replace('\\', "/"));
    let fcstd_name_py = py_str_literal(&format!("{clean_part_name}.FCStd"));
    let step_name_py = py_str_literal(&format!("{clean_part_name}.step"));
    let stl_name_py = py_str_literal(&format!("{clean_part_name}.stl"));
    let part_name_py = py_str_literal(&clean_part_name);
    let test_param_py = py_str_literal(test_param);
    let test_val_py = py_str_literal(test_val_str);
    let main_obj_clean = sanitize_ident(main_obj_name);

    let export_step_bool = if export_options.export_step {
        "True"
    } else {
        "False"
    };
    let export_stl_bool = if export_options.export_stl {
        "True"
    } else {
        "False"
    };
    let export_fcstd_bool = if export_options.export_fcstd {
        "True"
    } else {
        "False"
    };

    let seg_names_py = serde_json::to_string(
        &segment_obj_names
            .iter()
            .map(|s| sanitize_ident(s))
            .collect::<Vec<_>>(),
    )
    .unwrap_or_else(|_| "[]".into());

    format!(
        r#"
# ==========================================
# DOGRULAMA, PARAMETRIK GUNCELLEME VE DISA AKTARIM
# ==========================================
import json, os, sys, traceback
{mesh_props}
try:
    out_dir = {out_dir_py}
    os.makedirs(out_dir, exist_ok=True)

    def _broken():
        # Yeniden hesaplamada hata veren ozellikler (bozuk agac): sessizce eski sekli tutarlar.
        return [o.Name for o in doc.Objects if ("Invalid" in o.State or "Error" in o.State)]
    bad = _broken()
    if bad:
        raise RuntimeError("Hatali ozellik: " + ", ".join(bad))

    main_obj = doc.getObject("{main_obj_clean}")
    is_valid = main_obj.Shape.isValid() if main_obj else False
    vol_mm3 = mesh_props(main_obj.Shape)[0] if main_obj and is_valid else 0.0

    # Parametrik guncelleme testi: bir parametreyi degistir, recompute et, hacim degisimini kontrol et
    param_update_ok = False
    orig_val = None
    test_param = {test_param_py}
    try:
        test_val = {test_val_py}
        orig_val = sheet.getContents(test_param)
        sheet.set(test_param, test_val)
        doc.recompute()
        updated_obj = doc.getObject("{main_obj_clean}")
        updated_vol = mesh_props(updated_obj.Shape)[0] if updated_obj else 0.0
        if abs(updated_vol - vol_mm3) > 0.01 and not _broken() and updated_obj.Shape.isValid():
            param_update_ok = True
    except Exception as e:
        print(f"Parametric update test warning: {{e}}")
    # Ozgun degere geri don: dosyaya ve STEP'e test degeri degil ozgun geometri yazilmali.
    if orig_val is not None:
        sheet.set(test_param, orig_val)
        doc.recompute()
        restored = doc.getObject("{main_obj_clean}")
        restored_vol = mesh_props(restored.Shape)[0] if restored else 0.0
        if abs(restored_vol - vol_mm3) > 1e-3 * max(1.0, abs(vol_mm3)) or _broken():
            raise RuntimeError("Parametre ozgun degerine geri yuklenemedi")

    # Cikti nesneleri listesi
    seg_names = {seg_names_py}
    seg_objs = [doc.getObject(name) for name in seg_names if doc.getObject(name)]
    if not seg_objs and main_obj:
        seg_objs = [main_obj]

    # Surumlu parametre semasi (Spreadsheet): sonraki surumlerde okunabilirlik icin
    try:
        sheet.set("A30", "param_schema_version"); sheet.set("B30", "1"); sheet.setAlias("B30", "param_schema_version")
        sheet.set("A31", "generator"); sheet.set("B31", "WerSeuS UAV Calc"); sheet.setAlias("B31", "generator")
        doc.recompute()
    except Exception as e:
        print(f"Schema row warning: {{e}}")

    fcstd_path = os.path.join(out_dir, {fcstd_name_py})
    if {export_fcstd_bool}:
        doc.saveAs(fcstd_path)

    step_files = []
    if {export_step_bool}:
        import Part
        for i, obj in enumerate(seg_objs):
            step_p = os.path.join(out_dir, {step_name_py} if len(seg_objs) == 1 else f"{{obj.Name}}.step")
            Part.export([obj], step_p)
            step_files.append(step_p)

    stl_files = []
    if {export_stl_bool}:
        import MeshPart, Mesh
        for i, obj in enumerate(seg_objs):
            stl_p = os.path.join(out_dir, {stl_name_py} if len(seg_objs) == 1 else f"{{obj.Name}}.stl")
            mesh = MeshPart.meshFromShape(Shape=obj.Shape, MaxLength=5.0)
            mesh.write(stl_p)
            stl_files.append(stl_p)

    result = {{
        "ok": bool(is_valid and vol_mm3 > 0.0),
        "status": "ok" if is_valid and vol_mm3 > 0.0 else "error",
        "part": {part_name_py},
        "valid": bool(is_valid),
        "volume_mm3": vol_mm3,
        "param_update_ok": bool(param_update_ok),
        "num_segments": len(seg_objs),
        "fcstd_path": fcstd_path,
        "step_files": step_files,
        "stl_files": stl_files,
        "error": None if (is_valid and vol_mm3 > 0.0) else "Geometrik katı geçersiz (invalid shape) veya hacim sıfır",
        "traceback": None,
    }}
    print("__WERSEUS_CAD_JSON_START__" + json.dumps(result) + "__WERSEUS_CAD_JSON_END__")
except Exception as e:
    tb = traceback.format_exc()
    err_res = {{
        "ok": False,
        "status": "error",
        "part": {part_name_py},
        "valid": False,
        "volume_mm3": 0.0,
        "param_update_ok": False,
        "num_segments": 0,
        "fcstd_path": "",
        "step_files": [],
        "stl_files": [],
        "error": str(e),
        "traceback": tb,
    }}
    print("__WERSEUS_CAD_JSON_START__" + json.dumps(err_res) + "__WERSEUS_CAD_JSON_END__")
"#,
        mesh_props = PY_MESH_PROPS,
    )
}
/// Yüzey parçası betiklerinde ortak Python yardımcıları: taşıyıcı yüzeyin [z0, z1]
/// aralığındaki birebir parçasını ("yuva tıkacı") ev sahibi parçanın koordinatlarında üretir.
/// Kesit, kanat/kuyruk çizimleriyle aynıdır: profil noktalarından geçen tek B-spline (açık
/// firarda ayrıca firar çizgisi); doğrusal kord ve hücum kenarı, düz (ruled) loft.
pub(crate) const PY_SURF_HELPERS: &str = r#"
def _surf_section(sp, z):
    s = abs(z)
    span = max(float(sp["span"]), 1e-9)
    sf = s / span
    a = (1.0 - sf) * sp["c_r"]
    b = sf * sp["c_t"]
    th = math.radians(sp.get("twist", 0.0))
    ct, st = math.cos(th), math.sin(th)
    c = math.sqrt(max(0.0, a * a + b * b + 2.0 * a * b * ct))
    bx = s * math.tan(math.radians(sp["sweep"])) + sf * 0.25 * sp["c_t"] * (1.0 - ct)
    by = s * math.tan(math.radians(sp.get("dihedral", 0.0))) + sf * 0.25 * sp["c_t"] * st
    yaw = -math.atan2(b * st, a + b * ct)
    cy, sy = math.cos(yaw), math.sin(yaw)
    mtx = FreeCAD.Matrix(*sp["m"])
    vs = [mtx.multVec(FreeCAD.Vector(bx + q[0] * c * cy - q[1] * c * sy, by + q[0] * c * sy + q[1] * c * cy, z)) for q in sp["pts"]]
    bs = Part.BSplineCurve()
    bs.interpolate(vs)
    edges = [bs.toShape()]
    if (vs[0] - vs[-1]).Length > 1e-9:
        edges.append(Part.LineSegment(vs[-1], vs[0]).toShape())
    return Part.Wire(edges)

def surf_plug(sp):
    zs = [sp["z0"], 0.0, sp["z1"]] if sp["z0"] < 0.0 < sp["z1"] else [sp["z0"], sp["z1"]]
    return Part.makeLoft([_surf_section(sp, z) for z in zs], True, True)
"#;

/// PartDesign yardımcıları (FreeCAD Python): tam kısıtlı çizimler. Her köşe/kutup (pole)
/// konumu `DistanceX`/`DistanceY` kısıtıyla verilir ve kısıt değeri Spreadsheet ifadesine
/// bağlanır; böylece GUI'de bir hücre değiştirilip yeniden hesaplandığında çizim, loft ve
/// boşaltmalar birlikte güncellenir. İfadeler yalnızca hücre takma adları ve sayılardan oluşur.
pub(crate) const PY_PD_HELPERS: &str = r#"
from Sketcher import Constraint as _C
_V = FreeCAD.Vector

def _origin(body, role):
    for o in body.Origin.OriginFeatures:
        if o.Role == role:
            return o
    raise RuntimeError("Govde orijin duzlemi yok: " + role)

def _attach(sk, body, plane, place):
    sk.AttachmentSupport = [(_origin(body, plane), "")]
    sk.MapMode = "FlatFace"
    for prop, e in place:
        sk.setExpression(".AttachmentOffset." + prop, e)

def _bind(sk, exprs):
    for i, e in exprs:
        sk.setExpression("Constraints[%d]" % i, e)

def pole_sketch(body, name, poles, knots, mults, te_line, place, plane="XY_Plane"):
    """Tek B-spline kesit; kutuplar [x0, y0, ifade_x, ifade_y]. Kutup daireleri yardimci
    geometri (agirlik 1), firar acik ise kapatan cizgi."""
    sk = body.newObject("Sketcher::SketchObject", name)
    _attach(sk, body, plane, place)
    bs = Part.BSplineCurve()
    bs.buildFromPolesMultsKnots([_V(p[0], p[1], 0) for p in poles], mults, knots, False, 3)
    sk.addGeometry([bs], False)
    sk.addGeometry([Part.Circle(_V(p[0], p[1], 0), _V(0, 0, 1), 1.0) for p in poles], True)
    cons = []
    ex = []
    for j, p in enumerate(poles):
        g = 1 + j
        cons.append(_C("InternalAlignment:Sketcher::BSplineControlPoint", g, 3, 0, j))
        cons.append(_C("Weight", g, 1.0))
        cons.append(_C("DistanceX", g, 3, p[0]))
        ex.append((len(cons) - 1, p[2]))
        cons.append(_C("DistanceY", g, 3, p[1]))
        ex.append((len(cons) - 1, p[3]))
    if te_line:
        n = len(poles)
        sk.addGeometry([Part.LineSegment(_V(poles[-1][0], poles[-1][1], 0), _V(poles[0][0], poles[0][1], 0))], False)
        cons.append(_C("Coincident", 0, 2, n + 1, 1))
        cons.append(_C("Coincident", n + 1, 2, 0, 1))
    sk.addConstraint(cons)
    _bind(sk, ex)
    return sk

def contour_sketch(body, name, unit_pts, r0, r_e, place, plane="YZ_Plane"):
    """Kapali konturlu B-spline kesit: birim kontur noktalarindan gecen B-spline kutuplari
    yaricap ifadesi `r_e` ile olceklenir."""
    b = Part.BSplineCurve()
    b.interpolate([_V(q[0], q[1], 0) for q in unit_pts])
    poles = [[p.x * r0, p.y * r0, "%.12f * (%s)" % (p.x, r_e), "%.12f * (%s)" % (p.y, r_e)] for p in b.getPoles()]
    return pole_sketch(body, name, poles, b.getKnots(), b.getMultiplicities(), False, place, plane)

def former_sketch(body, name, unit_pts, r0, r_e, big0, big_e, place):
    """Iki halkali posta kesiti (YZ_Plane): dis buyuk kare eksi ic konturlu B-spline."""
    sk = body.newObject("Sketcher::SketchObject", name)
    _attach(sk, body, "YZ_Plane", place)
    outer = [[-big0, -big0, "-(" + big_e + ")", "-(" + big_e + ")"],
             [ big0, -big0,  "(" + big_e + ")", "-(" + big_e + ")"],
             [ big0,  big0,  "(" + big_e + ")",  "(" + big_e + ")"],
             [-big0,  big0, "-(" + big_e + ")",  "(" + big_e + ")"]]
    geo = []
    cons = []
    ex = []
    for i in range(4):
        a = outer[i]
        c = outer[(i + 1) % 4]
        geo.append(Part.LineSegment(_V(a[0], a[1], 0), _V(c[0], c[1], 0)))
        cons.append(_C("Coincident", i, 2, (i + 1) % 4, 1))
        cons.append(_C("DistanceX", i, 1, a[0]))
        ex.append((len(cons) - 1, a[2]))
        cons.append(_C("DistanceY", i, 1, a[1]))
        ex.append((len(cons) - 1, a[3]))
    b = Part.BSplineCurve()
    b.interpolate([_V(q[0], q[1], 0) for q in unit_pts])
    unit_poles = b.getPoles()
    poles = [p * r0 for p in unit_poles]
    bs = Part.BSplineCurve()
    bs.buildFromPolesMultsKnots(poles, b.getMultiplicities(), b.getKnots(), False, 3)
    bi = len(geo)
    geo.append(bs)
    sk.addGeometry(geo, False)
    c_base = bi + 1
    sk.addGeometry([Part.Circle(p, _V(0, 0, 1), 1.0) for p in poles], True)
    for j, p in enumerate(unit_poles):
        g = c_base + j
        cons.append(_C("InternalAlignment:Sketcher::BSplineControlPoint", g, 3, bi, j))
        cons.append(_C("Weight", g, 1.0))
        cons.append(_C("DistanceX", g, 3, p.x * r0))
        ex.append((len(cons) - 1, "%.12f * (%s)" % (p.x, r_e)))
        cons.append(_C("DistanceY", g, 3, p.y * r0))
        ex.append((len(cons) - 1, "%.12f * (%s)" % (p.y, r_e)))
    sk.addConstraint(cons)
    _bind(sk, ex)
    return sk

def airfoil_sketch(body, name, pts, chord0, chord_e, place):
    """Profil kesiti: normalize noktalardan gecen B-spline. Interpolasyon olcekten bagimsiz
    oldugu icin kutuplar kord ifadesiyle carpilarak tam olarak olceklenir."""
    te_open = (pts[0][0] - pts[-1][0]) ** 2 + (pts[0][1] - pts[-1][1]) ** 2 > 1e-18
    b = Part.BSplineCurve()
    b.interpolate([_V(q[0], q[1], 0) for q in pts])
    poles = [[p.x * chord0, p.y * chord0, "%s * %.12f" % (chord_e, p.x), "%s * %.12f" % (chord_e, p.y)] for p in b.getPoles()]
    return pole_sketch(body, name, poles, b.getKnots(), b.getMultiplicities(), te_open, place)

def poly_sketch(body, name, plane, loops, place=None):
    """Kapali cokgenler; her kose [x0, y0, ifade_x, ifade_y]."""
    sk = body.newObject("Sketcher::SketchObject", name)
    _attach(sk, body, plane, place or [])
    cons = []
    ex = []
    geo = []
    for loop in loops:
        g0 = len(geo)
        n = len(loop)
        for i in range(n):
            a = loop[i]
            b = loop[(i + 1) % n]
            geo.append(Part.LineSegment(_V(a[0], a[1], 0), _V(b[0], b[1], 0)))
            cons.append(_C("Coincident", g0 + i, 2, g0 + (i + 1) % n, 1))
            cons.append(_C("DistanceX", g0 + i, 1, a[0]))
            ex.append((len(cons) - 1, a[2]))
            cons.append(_C("DistanceY", g0 + i, 1, a[1]))
            ex.append((len(cons) - 1, a[3]))
    sk.addGeometry(geo, False)
    sk.addConstraint(cons)
    _bind(sk, ex)
    return sk

def check_sketches(doc):
    """Tum cizimler tam kisitli ve cozulmus olmali."""
    bad = []
    for o in doc.Objects:
        if o.TypeId == "Sketcher::SketchObject":
            if o.solve() != 0 or not o.FullyConstrained:
                bad.append(o.Name)
    if bad:
        raise RuntimeError("Tam kisitli olmayan cizim: " + ", ".join(bad))
"#;

/// Spreadsheet hücre içeriği (birimli). Negatif değerler formül olarak yazılır (`=-3 deg`):
/// FreeCAD, başında eksi olan birimli düz metni sayı yerine metin olarak saklıyor.
pub(crate) fn qty(v: f64, unit: &str) -> String {
    if v < 0.0 {
        format!("={v:.4} {unit}")
    } else {
        format!("{v:.2} {unit}")
    }
}

/// Spreadsheet satırları: A sütunu ad, B sütunu değer (takma adlı), C sütunu not.
fn sheet_lines(rows: &[(String, String, &str)]) -> String {
    rows.iter()
        .enumerate()
        .map(|(i, (alias, val, note))| {
            let a = sanitize_ident(alias);
            let mut l = format!(
                "sheet.set(\"A{r}\", \"{a}\"); sheet.set(\"B{r}\", {v}); sheet.setAlias(\"B{r}\", \"{a}\")\n",
                r = i + 1,
                v = py_str_literal(val),
            );
            if !note.is_empty() {
                l.push_str(&format!(
                    "sheet.set(\"C{r}\", {n})\n",
                    r = i + 1,
                    n = py_str_literal(note)
                ));
            }
            l
        })
        .collect()
}

/// `+ 3.2 mm` / `- 3.2 mm` biçiminde ifade eki.
fn mm_offset(v: f64) -> String {
    if v < 0.0 {
        format!(" - {:.6} mm", -v)
    } else {
        format!(" + {:.6} mm", v)
    }
}

/// Taşıyıcı yüzey betiği (kanat, kuyruk, winglet) için ortak tanım.
struct SurfaceScript<'a> {
    title: &'a str,
    part_name: String,
    main: &'a str,
    prefix: &'a str,
    geom: SurfaceGeom,
    structure: SurfaceStructure,
    mirror: bool,
    span_alias: &'a str,
    sweep_alias: &'a str,
    /// Kanatta dihedral ve burulma (uç kesit yerleşimi) Spreadsheet'ten sürülür.
    attitude: bool,
    extra_sheet: Vec<(&'a str, String)>,
    cutouts: &'a [ControlCutoutSpec],
    servo_pockets: &'a [ServoPocketSpec],
    cable_channel: Option<CableChannelSpec>,
    test_val: String,
}

fn surface_chord_expr(z: &str, span_alias: &str, attitude: bool) -> String {
    if attitude {
        let a = format!("(1 - ({z}) / Params.{span_alias}) * Params.root_chord");
        let b = format!("({z}) / Params.{span_alias} * Params.tip_chord");
        format!("sqrt(({a}) ^ 2 + ({b}) ^ 2 + 2 * ({a}) * ({b}) * cos(Params.twist_deg))")
    } else {
        format!(
            "(Params.root_chord + (Params.tip_chord - Params.root_chord) * ({z}) / Params.{span_alias})"
        )
    }
}

fn surface_place_expr(
    z: &str,
    span_alias: &str,
    sweep_alias: &str,
    attitude: bool,
) -> Vec<[String; 2]> {
    if !attitude {
        return vec![
            ["Base.z".to_string(), z.to_string()],
            [
                "Base.x".to_string(),
                format!("({z}) * tan(Params.{sweep_alias})"),
            ],
        ];
    }
    let sf = format!("({z}) / Params.{span_alias}");
    let a = format!("(1 - {sf}) * Params.root_chord");
    let b = format!("{sf} * Params.tip_chord");
    vec![
        ["Base.z".to_string(), z.to_string()],
        [
            "Base.x".to_string(),
            format!(
                "({z}) * tan(Params.{sweep_alias}) + {sf} * 0.25 * Params.tip_chord * (1 - cos(Params.twist_deg))"
            ),
        ],
        [
            "Base.y".to_string(),
            format!(
                "({z}) * tan(Params.dihedral_deg) + {sf} * 0.25 * Params.tip_chord * sin(Params.twist_deg)"
            ),
        ],
        [
            "Rotation.Yaw".to_string(),
            format!("-atan2(({b}) * sin(Params.twist_deg); ({a}) + ({b}) * cos(Params.twist_deg))"),
        ],
    ]
}

pub(crate) fn cutout_y_bounds(profile: &Profile, x_h: f64) -> (f64, f64) {
    let mut min_yl = f64::INFINITY;
    let mut max_yu = f64::NEG_INFINITY;
    for i in 0..=32 {
        let x = x_h + (1.0 - x_h) * (i as f64) / 32.0;
        min_yl = min_yl.min(profile.yl(x));
        max_yu = max_yu.max(profile.yu(x));
    }
    for &[x, y] in &profile.pts {
        if x >= x_h - 1e-6 {
            min_yl = min_yl.min(y);
            max_yu = max_yu.max(y);
        }
    }
    (min_yl - 0.15, max_yu + 0.15)
}

fn surface_script(s: SurfaceScript, options: &ExportOptions) -> String {
    let g = &s.geom;
    let st = &s.structure;
    let span = s.span_alias;
    let sweep = s.sweep_alias;
    let footer = common_python_footer(
        &s.part_name,
        &options.out_dir,
        options,
        span,
        &s.test_val,
        &[],
        s.main,
    );

    // Uç kesiti kanatta dihedral ile kalınlık yönünde yükselir ve dörtte bir kord noktası
    // (kiriş hattı) etrafında burulur (pozitif burulma = hücum kenarı yukarı). Dış yüzey kök
    // ile uç arasında düz (ruled) loft olduğundan ara istasyondaki kesit, kök ve uç kesitinin
    // doğrusal karışımıdır: ölçekli dönme a + b·e^(-i·burulma), a = (1-s)·c_kök, b = s·c_uç.
    // İç boşluk kesitleri tam bu kord (|a + b·e^(-iθ)|) ve açıyla yerleşir; böylece burulma ve
    // daralma birlikteyken de kabuk kalınlığı korunur.
    let chord_e = |z: &str| surface_chord_expr(z, span, s.attitude);
    let place = |z: &str| surface_place_expr(z, span, sweep, s.attitude);

    let mut rows: Vec<(String, String, &str)> = vec![
        ("root_chord".into(), qty(g.c_root, "mm"), ""),
        ("tip_chord".into(), qty(g.c_tip, "mm"), ""),
        (span.into(), qty(g.span, "mm"), ""),
        (sweep.into(), qty(g.sweep_le_deg, "deg"), ""),
        ("wall".into(), qty(st.wall_mm, "mm"), ""),
        ("root_rib".into(), qty(st.root_rib_mm, "mm"), ""),
    ];
    // İç boşluk kesitleri: kord ve et kalınlığına doğrusal (bkz. `geom::InnerTerm`); kord
    // konumları en küçük kordla (uç) seçilir, böylece tüm bölmelerde aynı kutup sayısı olur.
    let c_min = g.chord_at(g.span - st.wall_mm).min(g.c_root).max(1e-6);
    let terms = if st.is_hollow() {
        g.profile.inner_terms_up_to(
            st.wall_mm / c_min,
            INNER_SEGMENTS_PER_SIDE,
            st.max_inner_x_frac,
        )
    } else {
        None
    };
    let mut bays_json = Vec::new();
    if let Some(terms) = &terms {
        let n = st.rib_bays;
        rows.push(("rib_t".into(), qty(st.rib_t_mm, "mm"), ""));
        rows.push((
            "rib_pitch".into(),
            format!("=({span} - wall - root_rib) / {n}"),
            "",
        ));
        rows.push((
            "rib_count".into(),
            format!("{}", n.saturating_sub(1)),
            "fixed: change in WerSeuS and regenerate / sabit: uygulamada degistirip yeniden uretin",
        ));
        let section = |z_e: &str, z: f64| -> serde_json::Value {
            let c_e = chord_e(z_e);
            let c = g.chord_at(z);
            let mut poles: Vec<serde_json::Value> = terms
                .iter()
                .map(|t| {
                    let p = t.eval(c, st.wall_mm);
                    let (lim_sign, f) = if t.upper { ("+", "max") } else { ("-", "min") };
                    serde_json::json!([
                        p[0],
                        p[1],
                        format!("{c_e} * {:.10}", t.x),
                        format!(
                            "{f}({c_e} * {:.10} + Params.wall * {:.10}; {c_e} * {:.10} {lim_sign} Params.wall * 0.25)",
                            t.y, t.w, t.mid
                        ),
                    ])
                })
                .collect();
            poles.push(poles[0].clone());
            serde_json::json!({"poles": poles, "place": place(z_e)})
        };
        for (k, (za, zb)) in st.bays_mm().into_iter().enumerate() {
            let k = k as u32;
            let za_e = if k == 0 {
                "Params.root_rib".to_string()
            } else {
                format!("Params.root_rib + {k} * Params.rib_pitch + Params.rib_t / 2")
            };
            let zb_e = if k + 1 == n {
                format!("Params.{span} - Params.wall")
            } else {
                format!(
                    "Params.root_rib + {} * Params.rib_pitch - Params.rib_t / 2",
                    k + 1
                )
            };
            bays_json.push(serde_json::json!({"a": section(&za_e, za), "b": section(&zb_e, zb)}));
        }
    }
    for (a, v) in &s.extra_sheet {
        rows.push(((*a).into(), v.clone(), ""));
    }

    let mut cutouts_json = Vec::new();
    for (k, c) in s.cutouts.iter().enumerate() {
        if !(c.z_a.is_finite() && c.z_b.is_finite() && c.x_h.is_finite() && c.z_b > c.z_a + 1.0) {
            continue;
        }
        let x_h = c.x_h.clamp(0.30, 0.95);
        let (y_lo, y_hi) = cutout_y_bounds(&g.profile, x_h);
        let x_te = 1.08_f64;
        let span_den = g.span.max(1e-9);
        rows.push((
            format!("cutout{k}_za"),
            format!("={span} * {:.10}", (c.z_a / span_den).clamp(0.0, 1.0)),
            "",
        ));
        rows.push((
            format!("cutout{k}_zb"),
            format!("={span} * {:.10}", (c.z_b / span_den).clamp(0.0, 1.0)),
            "",
        ));
        rows.push((format!("cutout{k}_xh"), format!("{x_h:.6}"), ""));
        let sec = |z: f64, z_e: &str| -> serde_json::Value {
            let chord = g.chord_at(z);
            let c_e = chord_e(z_e);
            let xh_e = format!("Params.cutout{k}_xh");
            let pts = serde_json::json!([
                [
                    chord * x_h,
                    chord * y_lo,
                    format!("{c_e} * {xh_e}"),
                    format!("{c_e} * {y_lo:.10}")
                ],
                [
                    chord * x_te,
                    chord * y_lo,
                    format!("{c_e} * {x_te:.6}"),
                    format!("{c_e} * {y_lo:.10}")
                ],
                [
                    chord * x_te,
                    chord * y_hi,
                    format!("{c_e} * {x_te:.6}"),
                    format!("{c_e} * {y_hi:.10}")
                ],
                [
                    chord * x_h,
                    chord * y_hi,
                    format!("{c_e} * {xh_e}"),
                    format!("{c_e} * {y_hi:.10}")
                ],
            ]);
            serde_json::json!({"pts": pts, "place": place(z_e)})
        };
        cutouts_json.push(serde_json::json!({
            "a": sec(c.z_a, &format!("Params.cutout{k}_za")),
            "b": sec(c.z_b, &format!("Params.cutout{k}_zb")),
        }));
    }

    let servo_pockets_json: Vec<serde_json::Value> = s
        .servo_pockets
        .iter()
        .filter(|sp| {
            [
                sp.x_center,
                sp.z_center,
                sp.len_x,
                sp.width_z,
                sp.depth_y,
                sp.y_bottom,
                sp.yaw_rad,
                sp.bx,
                sp.by,
            ]
            .iter()
            .all(|v| v.is_finite())
                && sp.len_x > 0.0
                && sp.width_z > 0.0
                && sp.depth_y > 0.0
        })
        .map(|sp| {
            let (sy, cy) = sp.yaw_rad.sin_cos();
            let x0_l = sp.x_center - 0.5 * sp.len_x;
            let y0_l = sp.y_bottom;
            let ox = sp.bx + x0_l * cy - y0_l * sy;
            let oy = sp.by + x0_l * sy + y0_l * cy;
            let oz = sp.z_center - 0.5 * sp.width_z;
            serde_json::json!({
                "len_x": sp.len_x,
                "depth_y": sp.depth_y,
                "width_z": sp.width_z,
                "ox": ox,
                "oy": oy,
                "oz": oz,
                "yaw_deg": sp.yaw_rad.to_degrees(),
            })
        })
        .collect();

    let cable_json = s
        .cable_channel
        .filter(|ch| {
            ch.start.iter().all(|v| v.is_finite())
                && ch.dir.iter().all(|v| v.is_finite())
                && ch.length.is_finite()
                && ch.dia_mm.is_finite()
                && ch.length > 0.0
                && ch.dia_mm > 0.0
        })
        .map(|ch| {
            rows.push(("cable_dia".into(), qty(ch.dia_mm, "mm"), ""));
            serde_json::json!({
                "start": ch.start,
                "dir": ch.dir,
                "len": ch.length,
                "r": ch.dia_mm / 2.0,
            })
        });

    let n_in = terms.as_ref().map(|t| t.len() + 1).unwrap_or(4);
    let in_knots: Vec<f64> = (0..n_in.saturating_sub(2)).map(|i| i as f64).collect();
    let mut in_mults = vec![1u32; in_knots.len()];
    if let Some(f) = in_mults.first_mut() {
        *f = 4;
    }
    if let Some(l) = in_mults.last_mut() {
        *l = 4;
    }

    let spar = s.spar_json(g);
    let spec = serde_json::json!({
        "pts": g.profile.pts,
        "c_root": g.c_root,
        "c_tip": g.c_tip,
        "tip_place": place(&format!("Params.{span}")),
        "bays": bays_json,
        "in_knots": in_knots,
        "in_mults": in_mults,
        "spar": spar,
        "cutouts": cutouts_json,
        "servo_pockets": servo_pockets_json,
        "cable_channel": cable_json,
    });
    let spec_py = py_str_literal(&spec.to_string());

    let mirror = if s.mirror {
        format!(
            r#"
# Sag yari: sol yarinin kok duzlemine (yerel Z=0) gore parametrik ayna kopyasi.
# Montajda iki yari da App::Link ile ayni kok baglanti cercevesine yerlestirilir.
mir = doc.addObject("Part::Mirroring", "{main}_Mirror")
mir.Source = body
mir.Normal = FreeCAD.Vector(0, 0, 1)
mir.Base = FreeCAD.Vector(0, 0, 0)
doc.recompute()
"#,
            main = s.main
        )
    } else {
        String::new()
    };

    format!(
        r#"# -*- coding: utf-8 -*-
# FreeCAD 1.1 Parametrik {title} - WerSeuS UAV Calc
# Yerel cerceve: X kord (hucum kenarindan firara), Y kalinlik, Z aciklik (kokten uca); kok hucum kenari orijin.
# Agac: PartDesign Body -> kok/uc profil cizimleri (tam kisitli B-spline, kutuplar Params'a bagli)
# -> AdditiveLoft -> kabuk bolmeleri (SubtractiveLoft; aralarda kaburgalar kalir) -> kiris kanali
# -> kontrol yuzeyi firar kesimleri -> mikro servo yuvasi -> kablo kanali.
# Params hucresini degistirip yeniden hesaplayin (Ctrl+R): parca yeniden uretilir.
import FreeCAD, Part, Sketcher, math, json

doc = FreeCAD.newDocument("{part_name}")
doc.UseHasher = False

sheet = doc.addObject("Spreadsheet::Sheet", "Params")
{sheet}doc.recompute()
{helpers}
spec = json.loads({spec_py})
body = doc.addObject("PartDesign::Body", "{main}")

sk_root = airfoil_sketch(body, "SkRoot", spec["pts"], spec["c_root"], "Params.root_chord", [])
sk_tip = airfoil_sketch(body, "SkTip", spec["pts"], spec["c_tip"], "Params.tip_chord", spec["tip_place"])
loft = body.newObject("PartDesign::AdditiveLoft", "{prefix}Loft")
loft.Profile = sk_root
loft.Sections = [sk_tip]
loft.Ruled = True

# Kabuk: her bolme ayri bosaltma; bolmeler arasinda Params.rib_t kalinliginda kaburgalar kalir.
for k, bay in enumerate(spec["bays"]):
    sa = pole_sketch(body, "{prefix}Bay%dRootSk" % k, bay["a"]["poles"], spec["in_knots"], spec["in_mults"], False, bay["a"]["place"])
    sb = pole_sketch(body, "{prefix}Bay%dTipSk" % k, bay["b"]["poles"], spec["in_knots"], spec["in_mults"], False, bay["b"]["place"])
    cut = body.newObject("PartDesign::SubtractiveLoft", "{prefix}Bay%d" % k)
    cut.Profile = sa
    cut.Sections = [sb]
    cut.Ruled = True

# Kiris kanali: kok kaburgasindan ve tum kaburgalardan gecer (cap Params.spar_od).
sp = spec["spar"]
if sp:
    hole = body.newObject("PartDesign::SubtractiveCylinder", "SparHole")
    hole.Height = sp["len"]
    hole.Radius = sp["r"]
    hole.Placement = FreeCAD.Placement(FreeCAD.Vector(*sp["start"]), FreeCAD.Rotation(FreeCAD.Vector(0, 0, 1), FreeCAD.Vector(*sp["dir"])))
    hole.setExpression("Radius", "Params.spar_od / 2")
    hole.setExpression(".Placement.Base.x", sp["ex"])
    hole.setExpression(".Placement.Base.y", sp["ey"])

# Firar kenari kontrol yuzeyi bosluklari: her biri iki tam kisitli dikdortgen cizimden SubtractiveLoft.
for k, co in enumerate(spec["cutouts"]):
    sa = poly_sketch(body, "{prefix}Cutout%dASk" % k, "XY_Plane", [co["a"]["pts"]], co["a"]["place"])
    sb = poly_sketch(body, "{prefix}Cutout%dBSk" % k, "XY_Plane", [co["b"]["pts"]], co["b"]["place"])
    cut = body.newObject("PartDesign::SubtractiveLoft", "{prefix}Cutout%d" % k)
    cut.Profile = sa
    cut.Sections = [sb]
    cut.Ruled = True

# Alt yuzey 23x12 mm mikro servo yuvalari
for k, sv in enumerate(spec["servo_pockets"]):
    pkt = body.newObject("PartDesign::SubtractiveBox", "{prefix}ServoPocket%d" % k)
    pkt.Length = sv["len_x"]
    pkt.Width = sv["depth_y"]
    pkt.Height = sv["width_z"]
    pkt.Placement = FreeCAD.Placement(FreeCAD.Vector(sv["ox"], sv["oy"], sv["oz"]), FreeCAD.Rotation(FreeCAD.Vector(0, 0, 1), sv["yaw_deg"]))

# Aciklik ici kablo gecis kanali (cap Params.cable_dia)
cc = spec["cable_channel"]
if cc:
    ch = body.newObject("PartDesign::SubtractiveCylinder", "CableChannel")
    ch.Height = cc["len"]
    ch.Radius = cc["r"]
    ch.Placement = FreeCAD.Placement(FreeCAD.Vector(*cc["start"]), FreeCAD.Rotation(FreeCAD.Vector(0, 0, 1), FreeCAD.Vector(*cc["dir"])))
    ch.setExpression("Radius", "Params.cable_dia / 2")

doc.recompute()
check_sketches(doc)
{mirror}
{footer}
"#,
        title = s.title,
        part_name = s.part_name,
        sheet = sheet_lines(&rows),
        helpers = PY_PD_HELPERS,
        spec_py = spec_py,
        main = s.main,
        prefix = s.prefix,
        mirror = mirror,
        footer = footer,
    )
}

impl SurfaceScript<'_> {
    /// Kiriş kanalı: kök kaburgasındaki delikten kirişin ucunu 1.5 mm geçecek kadar; başlangıç
    /// noktası kord ve `spar_x_frac` hücreleriyle sürülür (eksen yönü sabit).
    fn spar_json(&self, g: &SurfaceGeom) -> serde_json::Value {
        let Some(a) = self.structure.spar else {
            return serde_json::Value::Null;
        };
        let frac = self
            .extra_sheet
            .iter()
            .find(|(k, _)| *k == "spar_x_frac")
            .and_then(|(_, v)| v.trim().parse::<f64>().ok())
            .unwrap_or(0.25);
        let mid = 0.5 * (g.profile.yu(frac) + g.profile.yl(frac));
        let s0 = super::geom::dot(super::geom::sub(a.start, a.hole_start), a.dir);
        let len = s0 + a.length + 1.5;
        let kx = a.hole_start[0] - frac * g.c_root;
        let ky = a.hole_start[1] - mid * g.c_root;
        serde_json::json!({
            "start": a.hole_start,
            "dir": a.dir,
            "len": len,
            "r": a.od / 2.0,
            "ex": format!("Params.spar_x_frac * Params.root_chord{}", mm_offset(kx)),
            "ey": format!("{mid:.10} * Params.root_chord{}", mm_offset(ky)),
        })
    }
}

/// Kanat için FreeCAD Python betiği üretir: PartDesign gövdesi, kabuk (et kalınlığı `wall_mm`),
/// kök kaburgası, ara kaburgalar, kaburgalardan geçen kiriş kanalı ve parametrik ayna (sağ yarı).
pub fn generate_wing_script(params: &WingCadParams, options: &ExportOptions) -> String {
    surface_script(
        SurfaceScript {
            title: "Kanat Uretici",
            part_name: sanitize_ident(&params.name),
            main: "WingSolid",
            prefix: "Wing",
            geom: params.geom(),
            structure: params.structure(),
            mirror: true,
            span_alias: "half_span",
            sweep_alias: "sweep_le_deg",
            attitude: true,
            extra_sheet: vec![
                ("dihedral_deg", qty(params.dihedral_deg, "deg")),
                ("twist_deg", qty(params.twist_deg, "deg")),
                ("spar_od", qty(params.spar_od_mm, "mm")),
                ("spar_x_frac", format!("{:.4}", params.spar_x_frac)),
            ],
            cutouts: &params.cutouts,
            servo_pockets: &params.servo_pockets,
            cable_channel: params.cable_channel,
            test_val: format!("{:.1} mm", params.half_span_mm + 50.0),
        },
        options,
    )
}

/// Kuyruk (Yatay / Dikey / V-kuyruk / winglet) için FreeCAD Python betiği üretir (kabuk + kaburga).
pub fn generate_tail_script(params: &TailCadParams, options: &ExportOptions) -> String {
    surface_script(
        SurfaceScript {
            title: "Kuyruk Uretici",
            part_name: sanitize_ident(&params.name),
            main: "TailSolid",
            prefix: "Tail",
            geom: params.geom(),
            structure: params.structure(),
            mirror: params.mirrored_pair,
            span_alias: "span",
            sweep_alias: "sweep_deg",
            attitude: false,
            extra_sheet: vec![("angle_deg", qty(params.angle_deg, "deg"))],
            cutouts: &params.cutouts,
            servo_pockets: &params.servo_pockets,
            cable_channel: params.cable_channel,
            test_val: format!("{:.1} mm", params.span_mm + 40.0),
        },
        options,
    )
}

fn control_surface_parametric_pts(
    profile: &Profile,
    chord_frac: f64,
    hinge_bevel_deg: f64,
    samples: usize,
) -> Vec<([f64; 2], [String; 2])> {
    let x_h0 = (1.0 - chord_frac).clamp(0.40, 0.90);
    let bevel0 = if hinge_bevel_deg.is_finite() {
        hinge_bevel_deg.clamp(20.0, 60.0)
    } else {
        45.0
    };
    let th0 = profile.thickness(x_h0).max(0.0);
    let dx_bev0 = 0.5 * th0 * bevel0.to_radians().tan();
    let x_bev0 = (x_h0 + dx_bev0).clamp(x_h0 + 0.01, 0.94);

    let x_lo = (x_h0 - 0.01).max(0.30);
    let x_hi = (x_h0 + 0.01).min(0.98);
    let dx_h = (x_hi - x_lo).max(1e-6);
    let ym = |x: f64| 0.5 * (profile.yu(x) + profile.yl(x));
    let y_m0 = ym(x_h0);
    let d_ym = (ym(x_hi) - ym(x_lo)) / dx_h;
    let d_th = (profile.thickness(x_hi).max(0.0) - profile.thickness(x_lo).max(0.0)) / dx_h;

    let x_h_e = "max(0.40; min(0.90; 1 - Params.chord_frac))";
    let bevel_e = "max(20 deg; min(60 deg; Params.hinge_bevel_deg))";
    let th_e = format!("max(0.001; {th0:.10} + {d_th:.10} * ({x_h_e} - {x_h0:.10}))");
    let x_bev_e =
        format!("min(0.94; max({x_h_e} + 0.01; {x_h_e} + 0.5 * ({th_e}) * tan({bevel_e})))");

    let slope = |f: &dyn Fn(f64) -> f64, x: f64| -> f64 {
        let a = (x - 0.005).max(0.30);
        let b = (x + 0.005).min(1.0);
        (f(b) - f(a)) / (b - a).max(1e-6)
    };

    let n = samples.max(4);
    let mut out = Vec::with_capacity(2 * n + 3);
    out.push((
        [x_h0, y_m0],
        [
            x_h_e.to_string(),
            format!("({y_m0:.10} + {d_ym:.10} * ({x_h_e} - {x_h0:.10}))"),
        ],
    ));
    for i in 0..=n {
        let u = i as f64 / n as f64;
        let x0 = x_bev0 + (1.0 - x_bev0) * u;
        let y0 = profile.yu(x0);
        if i == n {
            out.push(([1.0, y0], ["1.0".to_string(), format!("{y0:.10}")]));
        } else {
            let x_e = format!("({x_bev_e} + (1 - {x_bev_e}) * {u:.10})");
            let dy = slope(&|x| profile.yu(x), x0);
            let y_e = format!("({y0:.10} + {dy:.10} * ({x_e} - {x0:.10}))");
            out.push(([x0, y0], [x_e, y_e]));
        }
    }
    let te_open = (profile.yu(1.0) - profile.yl(1.0)).abs() > 1e-7;
    let start_j = if te_open { 0 } else { 1 };
    for j in start_j..=n {
        let u = 1.0 - j as f64 / n as f64;
        let x0 = x_bev0 + (1.0 - x_bev0) * u;
        let y0 = profile.yl(x0);
        if j == 0 {
            out.push(([1.0, y0], ["1.0".to_string(), format!("{y0:.10}")]));
        } else {
            let x_e = format!("({x_bev_e} + (1 - {x_bev_e}) * {u:.10})");
            let dy = slope(&|x| profile.yl(x), x0);
            let y_e = format!("({y0:.10} + {dy:.10} * ({x_e} - {x0:.10}))");
            out.push(([x0, y0], [x_e, y_e]));
        }
    }
    out
}

/// Ayrik kontrol yuzeyi (kanatcik, irtifa/istikamet dumeni, elevon, ruddervator, flap)
/// icin 45 deg mentese pahli parametrik FreeCAD Python betigi uretir.
pub fn generate_control_surface_script(
    params: &ControlSurfaceCadParams,
    options: &ExportOptions,
) -> String {
    let clean_name = sanitize_ident(&params.name);
    let g = &params.surface_geom;
    let span_alias = "parent_span";
    let sweep_alias = "sweep_le_deg";
    let z0 = (params.z_a_mm + params.gap_z_mm).min(params.z_b_mm - 1.0);
    let z1 = (params.z_b_mm - params.gap_z_mm).max(z0 + 1.0);
    let cs_span = (params.z_b_mm - params.z_a_mm).max(1.0);
    let test_span = cs_span + 12.0;
    let footer = common_python_footer(
        &clean_name,
        &options.out_dir,
        options,
        "span",
        &format!("{test_span:.1} mm"),
        &[],
        "ControlSurfaceSolid",
    );

    let profile = Profile::new(&params.parent_profile).unwrap_or_else(|| g.profile.clone());
    let cs_pts =
        control_surface_parametric_pts(&profile, params.chord_frac, params.hinge_bevel_deg, 16);

    let z_a_e = "Params.z_a + Params.gap_z";
    let z_b_e = "Params.z_b - Params.gap_z";
    let sec_json = |z: f64, z_e: &str| -> serde_json::Value {
        let sec = g.section_at(z, params.dihedral_deg, params.twist_deg);
        let c_e = surface_chord_expr(z_e, span_alias, true);
        let pts: Vec<serde_json::Value> = cs_pts
            .iter()
            .map(|([px, py], [ex, ey])| {
                serde_json::json!([
                    sec.chord * px,
                    sec.chord * py,
                    format!("{c_e} * ({ex})"),
                    format!("{c_e} * ({ey})"),
                ])
            })
            .collect();
        serde_json::json!({
            "pts": pts,
            "place": surface_place_expr(z_e, span_alias, sweep_alias, true),
        })
    };

    let spec = serde_json::json!({
        "a": sec_json(z0, z_a_e),
        "b": sec_json(z1, z_b_e),
    });
    let spec_py = py_str_literal(&spec.to_string());

    let rows: Vec<(String, String, &str)> = vec![
        ("root_chord".into(), qty(g.c_root, "mm"), ""),
        ("tip_chord".into(), qty(g.c_tip, "mm"), ""),
        (
            span_alias.into(),
            qty(params.parent_span_mm.max(g.span), "mm"),
            "",
        ),
        ("z_a".into(), qty(params.z_a_mm, "mm"), ""),
        ("span".into(), qty(cs_span, "mm"), ""),
        ("z_b".into(), "=z_a + span".into(), ""),
        ("gap_z".into(), qty(params.gap_z_mm, "mm"), ""),
        (sweep_alias.into(), qty(params.sweep_le_deg, "deg"), ""),
        ("dihedral_deg".into(), qty(params.dihedral_deg, "deg"), ""),
        ("twist_deg".into(), qty(params.twist_deg, "deg"), ""),
        ("chord_frac".into(), format!("{:.4}", params.chord_frac), ""),
        (
            "hinge_bevel_deg".into(),
            qty(params.hinge_bevel_deg, "deg"),
            "",
        ),
    ];

    let mirror = if params.mirrored_pair {
        r#"
mir = doc.addObject("Part::Mirroring", "ControlSurfaceSolid_Mirror")
mir.Source = body
mir.Normal = FreeCAD.Vector(0, 0, 1)
mir.Base = FreeCAD.Vector(0, 0, 0)
doc.recompute()
"#
    } else {
        ""
    };

    format!(
        r#"# -*- coding: utf-8 -*-
# FreeCAD 1.1 Parametrik Kontrol Yuzeyi - WerSeuS UAV Calc
import FreeCAD, Part, Sketcher, math, json

doc = FreeCAD.newDocument("{part_name}")
doc.UseHasher = False

sheet = doc.addObject("Spreadsheet::Sheet", "Params")
{sheet}doc.recompute()
{helpers}
spec = json.loads({spec_py})
body = doc.addObject("PartDesign::Body", "ControlSurfaceSolid")

sk_a = poly_sketch(body, "SkA", "XY_Plane", [spec["a"]["pts"]], spec["a"]["place"])
sk_b = poly_sketch(body, "SkB", "XY_Plane", [spec["b"]["pts"]], spec["b"]["place"])
loft = body.newObject("PartDesign::AdditiveLoft", "ControlSurfaceLoft")
loft.Profile = sk_a
loft.Sections = [sk_b]
loft.Ruled = True

doc.recompute()
check_sketches(doc)
{mirror}
{footer}
"#,
        part_name = clean_name,
        sheet = sheet_lines(&rows),
        helpers = PY_PD_HELPERS,
        spec_py = spec_py,
        mirror = mirror,
        footer = footer,
    )
}

fn fuse_r_expr(frac: f64, nose_ratio: f64, tail_ratio: f64) -> String {
    let w = FuseProfile::r_weights_at_frac(frac, nose_ratio, tail_ratio);
    if (w[1] - 1.0).abs() < 1e-12 && w[0].abs() < 1e-12 && w[2].abs() < 1e-12 {
        "Params.diameter / 2".to_string()
    } else if (w[0] - 1.0).abs() < 1e-12 && w[1].abs() < 1e-12 && w[2].abs() < 1e-12 {
        "Params.nose_r".to_string()
    } else if (w[2] - 1.0).abs() < 1e-12 && w[0].abs() < 1e-12 && w[1].abs() < 1e-12 {
        "Params.tail_r".to_string()
    } else {
        format!(
            "{:.10} * Params.nose_r + {:.10} * Params.diameter / 2 + {:.10} * Params.tail_r",
            w[0], w[1], w[2]
        )
    }
}

/// Gövde betiği: 8 istasyonlu (YZ_Plane) çoklu konturlu loft (`PartDesign::AdditiveLoft`),
/// iç kabuk boşluğu (`FuselageVoid` + konturlu halka postalar + iniş takımı tabanı),
/// üst güverte kanopi erişim kapağı (`CanopyHatch`) ve kanat/kuyruk yuvaları (`surf_plug`).
pub fn generate_fuselage_script(params: &FuselageCadParams, options: &ExportOptions) -> String {
    let clean_name = sanitize_ident(&params.name);
    let footer = common_python_footer(
        &clean_name,
        &options.out_dir,
        options,
        "length",
        &format!("{:.1} mm", params.length_mm + 50.0),
        &[],
        "FuselageSolid",
    );
    let prof = params.profile();
    let st = params.structure();
    let r_max = params.max_diameter_mm / 2.0;
    let l = params.length_mm;

    let outer_stations: Vec<serde_json::Value> = FUSELAGE_STATION_FRACS
        .iter()
        .enumerate()
        .map(|(i, &frac)| {
            let blend = fuselage_cabin_blend(frac, params.nose_ratio, params.tail_ratio);
            let unit_pts = fuselage_contour_unit_points(blend, SECTION_SEGMENTS_PER_SIDE);
            let r0 = prof.r_at(frac * l);
            let r_e = fuse_r_expr(frac, params.nose_ratio, params.tail_ratio);
            let x_e = format!("Params.length * {frac:.10}");
            serde_json::json!({
                "name": format!("SkOut_{i}"),
                "unit": unit_pts,
                "r0": r0,
                "r_e": r_e,
                "place": [["Base.z", x_e]],
            })
        })
        .collect();

    let inner_stations: Vec<serde_json::Value> = if st.wall_mm > 0.0 {
        FUSELAGE_STATION_FRACS
            .iter()
            .enumerate()
            .map(|(i, &frac)| {
                let blend = fuselage_cabin_blend(frac, params.nose_ratio, params.tail_ratio);
                let unit_pts = fuselage_contour_unit_points(blend, SECTION_SEGMENTS_PER_SIDE);
                let r_out = prof.r_at(frac * l);
                let r_e = fuse_r_expr(frac, params.nose_ratio, params.tail_ratio);
                let min_in = if r_out - st.wall_mm >= 2.5 { 2.5 } else { 0.5 };
                let r0 = (r_out - st.wall_mm).max(min_in);
                let r_in_e = format!("max({r_e} - Params.wall; {min_in:.4} mm)");
                let x_e = if i == 0 {
                    "Params.wall".to_string()
                } else if i + 1 == FUSELAGE_STATION_FRACS.len() {
                    "Params.length - Params.wall".to_string()
                } else {
                    let rem = FUSELAGE_STATION_FRACS.len() - 1 - i;
                    format!(
                        "min(max(Params.length * {frac:.10}; Params.wall + {i} * 0.5 mm); Params.length - Params.wall - {rem} * 0.5 mm)"
                    )
                };
                serde_json::json!({
                    "name": format!("SkIn_{i}"),
                    "unit": unit_pts,
                    "r0": r0,
                    "r_e": r_in_e,
                    "place": [["Base.z", x_e]],
                })
            })
            .collect()
    } else {
        Vec::new()
    };

    let big_former0 = 2.0 * params.max_diameter_mm;
    let formers: Vec<serde_json::Value> = st
        .former_fracs
        .iter()
        .enumerate()
        .map(|(fi, &f)| {
            let x = f * l;
            let r_out = prof.r_at(x);
            let r_e = fuse_r_expr(f, params.nose_ratio, params.tail_ratio);
            let min_hole = if r_out - st.wall_mm - st.former_depth_mm >= 1.5 {
                1.5
            } else {
                0.25
            };
            let r_hole = (r_out - st.wall_mm - st.former_depth_mm).max(min_hole);
            let rh_e = format!("max({r_e} - Params.wall - Params.former_depth; {min_hole:.4} mm)");
            let blend = fuselage_cabin_blend(f, params.nose_ratio, params.tail_ratio);
            let unit_pts = fuselage_contour_unit_points(blend, SECTION_SEGMENTS_PER_SIDE);
            let x0_e = format!("Params.length * {f:.10} - Params.former_t / 2");
            serde_json::json!({
                "name": format!("SkFormer_{fi}"),
                "slot": format!("FormerSlot_{fi}"),
                "unit": unit_pts,
                "r0": r_hole,
                "r_e": rh_e,
                "big0": big_former0,
                "big_e": "Params.diameter * 2",
                "t0": st.former_t_mm,
                "place": [["Base.z", x0_e]],
            })
        })
        .collect();

    let mut rows: Vec<(String, String, &str)> = vec![
        ("length".into(), qty(l, "mm"), ""),
        ("diameter".into(), qty(params.max_diameter_mm, "mm"), ""),
        ("wall".into(), qty(st.wall_mm, "mm"), ""),
        ("nose_r".into(), qty(params.nose_r_mm, "mm"), ""),
        ("tail_r".into(), qty(params.tail_r_mm, "mm"), ""),
        ("nose_ratio".into(), format!("{:.4}", params.nose_ratio), ""),
        ("tail_ratio".into(), format!("{:.4}", params.tail_ratio), ""),
        ("former_t".into(), qty(st.former_t_mm, "mm"), ""),
        ("former_depth".into(), qty(st.former_depth_mm, "mm"), ""),
        (
            "former_count".into(),
            format!("{}", st.former_fracs.len()),
            "fixed: change in WerSeuS and regenerate / sabit: uygulamada degistirip yeniden uretin",
        ),
    ];

    let hatch_json = params
        .canopy_hatch
        .filter(|h| h.is_finite())
        .map(|h| {
            let x0 = h.x0;
            let x1 = h.x1;
            let hw = h.half_width;
            let z_floor = h.z_floor;
            let z_top = params.max_diameter_mm;
            let cr = h.corner_r.min(0.45 * hw).min(0.45 * (x1 - x0));
            rows.push((
                "hatch_x0".into(),
                format!("=length * {:.10}", (x0 / l.max(1e-9)).clamp(0.0, 1.0)),
                "",
            ));
            rows.push((
                "hatch_x1".into(),
                format!("=length * {:.10}", (x1 / l.max(1e-9)).clamp(0.0, 1.0)),
                "",
            ));
            rows.push((
                "hatch_hw".into(),
                format!(
                    "=diameter * {:.10}",
                    (hw / params.max_diameter_mm.max(1e-9)).clamp(0.0, 0.5)
                ),
                "",
            ));
            rows.push((
                "hatch_z_floor".into(),
                format!(
                    "=(diameter / 2) * {:.10}",
                    (z_floor / r_max.max(1e-9)).clamp(0.05, 0.99)
                ),
                "",
            ));
            rows.push((
                "hatch_cr".into(),
                format!("=hatch_hw * {:.10}", (cr / hw.max(1e-9)).clamp(0.0, 0.45)),
                "",
            ));
            rows.push(("hatch_z_top".into(), "=diameter".into(), ""));

            let loop_pts = if cr >= 0.2 {
                let cr_e = "min(Params.hatch_cr; min(0.45 * Params.hatch_hw; 0.45 * (Params.hatch_x1 - Params.hatch_x0)))";
                serde_json::json!([
                    [x0 + cr, -hw, format!("Params.hatch_x0 + {cr_e}"), "-Params.hatch_hw"],
                    [x1 - cr, -hw, format!("Params.hatch_x1 - {cr_e}"), "-Params.hatch_hw"],
                    [x1, -hw + cr, "Params.hatch_x1", format!("-Params.hatch_hw + {cr_e}")],
                    [x1,  hw - cr, "Params.hatch_x1", format!("Params.hatch_hw - {cr_e}")],
                    [x1 - cr,  hw, format!("Params.hatch_x1 - {cr_e}"), "Params.hatch_hw"],
                    [x0 + cr,  hw, format!("Params.hatch_x0 + {cr_e}"), "Params.hatch_hw"],
                    [x0,  hw - cr, "Params.hatch_x0", format!("Params.hatch_hw - {cr_e}")],
                    [x0, -hw + cr, "Params.hatch_x0", format!("-Params.hatch_hw + {cr_e}")],
                ])
            } else {
                serde_json::json!([
                    [x0, -hw, "Params.hatch_x0", "-Params.hatch_hw"],
                    [x1, -hw, "Params.hatch_x1", "-Params.hatch_hw"],
                    [x1,  hw, "Params.hatch_x1", "Params.hatch_hw"],
                    [x0,  hw, "Params.hatch_x0", "Params.hatch_hw"],
                ])
            };
            serde_json::json!({
                "loop": loop_pts,
                "depth0": (z_top - z_floor).max(1.0),
            })
        });

    let plugs: Vec<&PlugSpec> = params.plugs.iter().filter(|p| p.is_finite()).collect();
    let spec = serde_json::json!({
        "outer_stations": outer_stations,
        "inner_stations": inner_stations,
        "wall": st.wall_mm,
        "length": l,
        "r_max": r_max,
        "pad": params.pad,
        "formers": formers,
        "canopy_hatch": hatch_json,
        "plugs": plugs,
    });
    let spec_py = py_str_literal(&spec.to_string());

    format!(
        r#"# -*- coding: utf-8 -*-
# FreeCAD 1.1 Govde Uretici - WerSeuS UAV Calc
# Yerel cerceve = montaj cercevesi: X kuyruga dogru, Y saga, Z yukari; burun yuzu (firewall) x = 0.
# Agac: FuselageSolid (PartDesign Body): 8 istasyonlu konturlu AdditiveLoft (YZ_Plane)
# -> inis takimi tabani (SubtractiveBox) -> ic bosluk (FuselageVoid govdesi, Boolean Cut)
# -> kanopi bakim kapagi (Pocket) -> kanat/kuyruk yuvalari (surf_plug).
# FuselageVoid: 8 istasyonlu ice kaydirilmis konturlu AdditiveLoft -> halka posta yuvalari
# (iki halkali YZ_Plane Pocket) -> taban kalinligi (SubtractiveBox).
import FreeCAD, Part, Sketcher, math, json

doc = FreeCAD.newDocument("{part_name}")
doc.UseHasher = False

sheet = doc.addObject("Spreadsheet::Sheet", "Params")
{sheet}doc.recompute()

spec = json.loads({spec_py})
{helpers}
{pd_helpers}
def sub_box(body, name, x0, y0, z0, lx, ly, lz):
    b = body.newObject("PartDesign::SubtractiveBox", name)
    b.Length = lx
    b.Width = ly
    b.Height = lz
    b.Placement = FreeCAD.Placement(FreeCAD.Vector(x0, y0, z0), FreeCAD.Rotation())
    return b

body = doc.addObject("PartDesign::Body", "FuselageSolid")
sk_outs = [contour_sketch(body, s["name"], s["unit"], s["r0"], s["r_e"], s["place"], "YZ_Plane") for s in spec["outer_stations"]]
loft_out = body.newObject("PartDesign::AdditiveLoft", "FuseLoft")
loft_out.Profile = sk_outs[0]
loft_out.Sections = sk_outs[1:]
loft_out.Ruled = True

pad = spec["pad"]
big = 4.0 * spec["r_max"]
if pad:
    sub_box(body, "GearPadFlat", pad["x0"], -big, -big, pad["x1"] - pad["x0"], 2 * big, big + pad["z"])

if spec["inner_stations"]:
    vb = doc.addObject("PartDesign::Body", "FuselageVoid")
    sk_ins = [contour_sketch(vb, s["name"], s["unit"], s["r0"], s["r_e"], s["place"], "YZ_Plane") for s in spec["inner_stations"]]
    loft_in = vb.newObject("PartDesign::AdditiveLoft", "VoidLoft")
    loft_in.Profile = sk_ins[0]
    loft_in.Sections = sk_ins[1:]
    loft_in.Ruled = True
    for fm in spec["formers"]:
        sk_f = former_sketch(vb, fm["name"], fm["unit"], fm["r0"], fm["r_e"], fm["big0"], fm["big_e"], fm["place"])
        pkt = vb.newObject("PartDesign::Pocket", fm["slot"])
        pkt.Profile = sk_f
        pkt.Type = "Length"
        pkt.Length = fm["t0"]
        pkt.Reversed = True
        pkt.setExpression("Length", "Params.former_t")
    if pad:
        w = spec["wall"]
        gf = sub_box(vb, "GearPadFloor", pad["x0"] - w, -big, -big, pad["x1"] - pad["x0"] + 2 * w, 2 * big, big + pad["z"] + w)
        gf.setExpression("Length", "%.6f mm + 2 * Params.wall" % (pad["x1"] - pad["x0"]))
        gf.setExpression("Height", "%.6f mm + Params.wall" % (big + pad["z"]))
        gf.setExpression(".Placement.Base.x", "%.6f mm - Params.wall" % pad["x0"])
    cv = body.newObject("PartDesign::Boolean", "CutVoid")
    cv.Type = "Cut"
    cv.addObjects([vb])
    vb.Visibility = False

hatch = spec["canopy_hatch"]
if hatch:
    sk_h = poly_sketch(body, "SkHatch", "XY_Plane", [hatch["loop"]], [["Base.z", "Params.hatch_z_top"]])
    hpkt = body.newObject("PartDesign::Pocket", "CanopyHatchPocket")
    hpkt.Profile = sk_h
    hpkt.Type = "Length"
    hpkt.Length = hatch["depth0"]
    hpkt.Reversed = False
    hpkt.setExpression("Length", "Params.hatch_z_top - Params.hatch_z_floor")

if spec["plugs"]:
    slots = []
    for i, sp in enumerate(spec["plugs"]):
        f = doc.addObject("Part::Feature", "Slot%d" % i)
        f.Shape = surf_plug(sp)
        f.Visibility = False
        slots.append(f)
    cs = body.newObject("PartDesign::Boolean", "CutSlots")
    cs.Type = "Cut"
    cs.addObjects(slots)

doc.recompute()
check_sketches(doc)

{footer}
"#,
        part_name = clean_name,
        sheet = sheet_lines(&rows),
        spec_py = spec_py,
        helpers = PY_SURF_HELPERS,
        pd_helpers = PY_PD_HELPERS,
        footer = footer,
    )
}

fn scaled_param_expr(offset: f64, param_val: f64, param_name: &str) -> String {
    let u = if param_val.abs() > 1e-9 {
        offset / param_val
    } else {
        0.0
    };
    if u.abs() < 1e-12 {
        "0 mm".to_string()
    } else if (u - 0.5).abs() < 1e-12 {
        format!("Params.{param_name} / 2")
    } else if (u + 0.5).abs() < 1e-12 {
        format!("-Params.{param_name} / 2")
    } else {
        format!("({u:.12}) * Params.{param_name}")
    }
}

/// Multirotor kolu için FreeCAD Python betiği üretir.
pub fn generate_multirotor_arm_script(
    params: &MultirotorArmCadParams,
    options: &ExportOptions,
) -> String {
    let clean_name = sanitize_ident(&params.name);
    let footer = common_python_footer(
        &clean_name,
        &options.out_dir,
        options,
        "arm_length",
        &format!("{:.1} mm", params.arm_length_mm + 30.0),
        std::slice::from_ref(&clean_name),
        &clean_name,
    );
    let hole_layout = params.hole_layout();
    let motor_bolt_exprs: Vec<[String; 2]> = hole_layout
        .motor_bolts
        .iter()
        .map(|&[x, y]| {
            let dx_e = scaled_param_expr(
                x - hole_layout.motor_center_x,
                params.motor_mount_pattern_mm,
                "motor_pattern",
            );
            let dy_e = scaled_param_expr(y, params.motor_mount_pattern_mm, "motor_pattern");
            [
                format!("Params.arm_length - Params.arm_width / 2 + ({dx_e})"),
                dy_e,
            ]
        })
        .collect();
    let chassis_bolt_exprs: Vec<[String; 2]> = hole_layout
        .chassis_bolts
        .iter()
        .enumerate()
        .map(|(i, _)| {
            [
                format!("Params.chassis_x0 + {i} * Params.chassis_bolt_spacing"),
                "0 mm".to_string(),
            ]
        })
        .collect();
    let spec = serde_json::json!({
        "motor_center_x": hole_layout.motor_center_x,
        "motor_bolts": hole_layout.motor_bolts,
        "motor_bolt_exprs": motor_bolt_exprs,
        "chassis_bolts": hole_layout.chassis_bolts,
        "chassis_bolt_exprs": chassis_bolt_exprs,
        "lightening_slot": hole_layout.lightening_slot,
    });
    let spec_py = py_str_literal(&spec.to_string());
    let slot_sheet = match hole_layout.lightening_slot {
        Some(slot) => format!(
            "sheet.set(\"A10\", \"slot_x0\"); sheet.set(\"B10\", \"{:.4} mm\"); sheet.setAlias(\"B10\", \"slot_x0\")\n\
             sheet.set(\"A11\", \"slot_len\"); sheet.set(\"B11\", \"{:.4} mm\"); sheet.setAlias(\"B11\", \"slot_len\")\n\
             sheet.set(\"A12\", \"slot_w\"); sheet.set(\"B12\", \"{:.4} mm\"); sheet.setAlias(\"B12\", \"slot_w\")\n",
            slot.x0, slot.length, slot.width
        ),
        None => String::new(),
    };

    format!(
        r#"# -*- coding: utf-8 -*-
# FreeCAD 1.1 Parametrik Multirotor Kolu - WerSeuS UAV Calc
import FreeCAD, Part, json

doc = FreeCAD.newDocument("{part_name}")
doc.UseHasher = False

sheet = doc.addObject("Spreadsheet::Sheet", "Params")
sheet.set("A1", "arm_length"); sheet.set("B1", "{arm_len:.2} mm"); sheet.setAlias("B1", "arm_length")
sheet.set("A2", "arm_width"); sheet.set("B2", "{arm_w:.2} mm"); sheet.setAlias("B2", "arm_width")
sheet.set("A3", "arm_thickness"); sheet.set("B3", "{arm_t:.2} mm"); sheet.setAlias("B3", "arm_thickness")
sheet.set("A4", "motor_pattern"); sheet.set("B4", "{pattern:.2} mm"); sheet.setAlias("B4", "motor_pattern")
sheet.set("A5", "motor_bolt_dia"); sheet.set("B5", "{m_bolt:.2} mm"); sheet.setAlias("B5", "motor_bolt_dia")
sheet.set("A6", "shaft_hole_dia"); sheet.set("B6", "{shaft:.2} mm"); sheet.setAlias("B6", "shaft_hole_dia")
sheet.set("A7", "chassis_bolt_dia"); sheet.set("B7", "{ch_bolt:.2} mm"); sheet.setAlias("B7", "chassis_bolt_dia")
sheet.set("A8", "chassis_bolt_spacing"); sheet.set("B8", "{ch_spacing:.2} mm"); sheet.setAlias("B8", "chassis_bolt_spacing")
sheet.set("A9", "chassis_x0"); sheet.set("B9", "{ch_x0:.2} mm"); sheet.setAlias("B9", "chassis_x0")
{slot_sheet}
spec = json.loads({spec_py})

# Ana kol govdesi
box = doc.addObject("Part::Box", "ArmBody")
box.setExpression("Length", "Params.arm_length - Params.arm_width / 2")
box.setExpression("Width", "Params.arm_width")
box.setExpression("Height", "Params.arm_thickness")
box.setExpression("Placement.Base.y", "-Params.arm_width / 2")

# Motor ucu dairesel tabla
pad = doc.addObject("Part::Cylinder", "MotorPad")
pad.setExpression("Radius", "Params.arm_width / 2")
pad.setExpression("Height", "Params.arm_thickness")
pad.setExpression("Placement.Base.x", "Params.arm_length - Params.arm_width / 2")

arm_solid = doc.addObject("Part::Fuse", "ArmSolid")
arm_solid.Base = box; arm_solid.Tool = pad

# Motor mil deligi
shaft = doc.addObject("Part::Cylinder", "ShaftHole")
shaft.setExpression("Radius", "Params.shaft_hole_dia / 2")
shaft.setExpression("Height", "Params.arm_thickness + 2 mm")
shaft.Placement.Base.x = spec["motor_center_x"]
shaft.setExpression("Placement.Base.x", "Params.arm_length - Params.arm_width / 2")
shaft.Placement.Base.z = -1.0

cut1 = doc.addObject("Part::Cut", "CutShaft")
cut1.Base = arm_solid; cut1.Tool = shaft

# Motor montaj delikleri (tek kaynak hole_layout)
holes = []
for i, ((hx, hy), (ex, ey)) in enumerate(zip(spec["motor_bolts"], spec["motor_bolt_exprs"])):
    h = doc.addObject("Part::Cylinder", f"MotorBolt_{{i}}")
    h.setExpression("Radius", "Params.motor_bolt_dia / 2")
    h.setExpression("Height", "Params.arm_thickness + 2 mm")
    h.Placement.Base.x = hx
    h.Placement.Base.y = hy
    h.Placement.Base.z = -1.0
    h.setExpression("Placement.Base.x", ex)
    h.setExpression("Placement.Base.y", ey)
    holes.append(h)

prev = cut1
for i, h in enumerate(holes):
    c = doc.addObject("Part::Cut", f"CutMotorHole_{{i}}")
    c.Base = prev; c.Tool = h
    prev = c

# Sasi baglanti delikleri (tek kaynak hole_layout)
ch_holes = []
for i, ((hx, hy), (ex, _ey)) in enumerate(zip(spec["chassis_bolts"], spec["chassis_bolt_exprs"])):
    ch = doc.addObject("Part::Cylinder", f"ChassisBolt_{{i}}")
    ch.setExpression("Radius", "Params.chassis_bolt_dia / 2")
    ch.setExpression("Height", "Params.arm_thickness + 2 mm")
    ch.Placement.Base.x = hx
    ch.Placement.Base.y = hy
    ch.Placement.Base.z = -1.0
    ch.setExpression("Placement.Base.x", ex)
    ch_holes.append(ch)

for i, ch in enumerate(ch_holes):
    c = doc.addObject("Part::Cut", f"CutChassisHole_{{i}}")
    c.Base = prev; c.Tool = ch
    prev = c

sl = spec["lightening_slot"]
if sl:
    slot = doc.addObject("Part::Box", "CableSlot")
    slot.Length = sl["length"]
    slot.Width = sl["width"]
    slot.Placement.Base.x = sl["x0"]
    slot.Placement.Base.y = sl["y0"]
    slot.Placement.Base.z = -1.0
    slot.setExpression("Length", "Params.slot_len")
    slot.setExpression("Width", "Params.slot_w")
    slot.setExpression("Height", "Params.arm_thickness + 2 mm")
    slot.setExpression("Placement.Base.x", "Params.slot_x0")
    slot.setExpression("Placement.Base.y", "-Params.slot_w / 2")
    main_part = doc.addObject("Part::Cut", "{part_name}")
    main_part.Base = prev; main_part.Tool = slot
else:
    main_part = doc.addObject("Part::Refine", "{part_name}")
    main_part.Source = prev

doc.recompute()

{footer}
"#,
        part_name = clean_name,
        arm_len = params.arm_length_mm,
        arm_w = params.width_mm,
        arm_t = params.thickness_mm,
        pattern = params.motor_mount_pattern_mm,
        m_bolt = params.motor_bolt_dia_mm,
        shaft = params.motor_shaft_dia_mm,
        ch_bolt = params.chassis_bolt_dia_mm,
        ch_spacing = params.chassis_bolt_spacing_mm,
        ch_x0 = params.chassis_hole_x0_mm,
        slot_sheet = slot_sheet,
        spec_py = spec_py,
        footer = footer,
    )
}

/// Multirotor merkez plakası için FreeCAD Python betiği üretir.
pub fn generate_multirotor_plate_script(
    params: &MultirotorPlateCadParams,
    options: &ExportOptions,
) -> String {
    let clean_name = sanitize_ident(&params.name);
    let footer = common_python_footer(
        &clean_name,
        &options.out_dir,
        options,
        "plate_radius",
        &format!("{:.1} mm", params.plate_radius_mm + 15.0),
        std::slice::from_ref(&clean_name),
        &clean_name,
    );

    let hole_layout = params.hole_layout();
    let fc_bolt_exprs: Vec<[String; 2]> = hole_layout
        .fc_bolts
        .iter()
        .map(|&[x, y]| {
            [
                scaled_param_expr(x, params.fc_mount_pattern_mm, "fc_pattern"),
                scaled_param_expr(y, params.fc_mount_pattern_mm, "fc_pattern"),
            ]
        })
        .collect();
    let fc_20_bolt_exprs: Vec<[String; 2]> = hole_layout
        .fc_20_bolts
        .iter()
        .map(|&[x, y]| {
            [
                scaled_param_expr(x, params.fc_20_pattern_mm, "fc_20_pattern"),
                scaled_param_expr(y, params.fc_20_pattern_mm, "fc_20_pattern"),
            ]
        })
        .collect();
    let standoff_bolt_exprs: Vec<[String; 2]> = hole_layout
        .standoff_bolts
        .iter()
        .map(|&[x, y]| {
            [
                scaled_param_expr(x, params.standoff_r_mm, "standoff_r"),
                scaled_param_expr(y, params.standoff_r_mm, "standoff_r"),
            ]
        })
        .collect();
    let spec = serde_json::json!({
        "is_top_plate": params.is_top_plate,
        "center_hole_dia": params.center_hole_dia_mm,
        "fc_bolts": hole_layout.fc_bolts,
        "fc_bolt_exprs": fc_bolt_exprs,
        "fc_20_bolts": hole_layout.fc_20_bolts,
        "fc_20_bolt_exprs": fc_20_bolt_exprs,
        "arm_bolts": hole_layout.arm_bolts,
        "standoff_bolts": hole_layout.standoff_bolts,
        "standoff_bolt_exprs": standoff_bolt_exprs,
    });
    let spec_py = py_str_literal(&spec.to_string());

    format!(
        r#"# -*- coding: utf-8 -*-
# FreeCAD 1.1 Parametrik Merkez Plaka - WerSeuS UAV Calc
import FreeCAD, Part, json

doc = FreeCAD.newDocument("{part_name}")
doc.UseHasher = False

sheet = doc.addObject("Spreadsheet::Sheet", "Params")
sheet.set("A1", "plate_radius"); sheet.set("B1", "{radius:.2} mm"); sheet.setAlias("B1", "plate_radius")
sheet.set("A2", "thickness"); sheet.set("B2", "{thickness:.2} mm"); sheet.setAlias("B2", "thickness")
sheet.set("A3", "chassis_bolt_dia"); sheet.set("B3", "{ch_bolt:.2} mm"); sheet.setAlias("B3", "chassis_bolt_dia")
sheet.set("A4", "fc_pattern"); sheet.set("B4", "{fc_pattern:.2} mm"); sheet.setAlias("B4", "fc_pattern")
sheet.set("A5", "center_hole_dia"); sheet.set("B5", "{center_hole:.2} mm"); sheet.setAlias("B5", "center_hole_dia")
sheet.set("A6", "fc_20_pattern"); sheet.set("B6", "{fc_20_pattern:.2} mm"); sheet.setAlias("B6", "fc_20_pattern")
sheet.set("A7", "standoff_r"); sheet.set("B7", "{standoff_r:.2} mm"); sheet.setAlias("B7", "standoff_r")

spec = json.loads({spec_py})

# Ana dairesel plaka
base_plate = doc.addObject("Part::Cylinder", "BasePlate")
base_plate.setExpression("Radius", "Params.plate_radius")
base_plate.setExpression("Height", "Params.thickness")

# Merkez kablo gecis deligi
all_holes = []
if spec["center_hole_dia"] > 0.0:
    center_hole = doc.addObject("Part::Cylinder", "CenterHole")
    center_hole.setExpression("Radius", "Params.center_hole_dia / 2")
    center_hole.setExpression("Height", "Params.thickness + 4.0 mm")
    center_hole.Placement.Base.z = -2.0
    all_holes.append(center_hole)

# FC montaj delikleri (30.5x30.5 mm M3 ve 20x20 mm M2)
for i, ((hx, hy), (ex, ey)) in enumerate(zip(spec["fc_bolts"], spec["fc_bolt_exprs"])):
    h = doc.addObject("Part::Cylinder", f"FcHole_{{i}}")
    h.Radius = 1.6 # M3 delik
    h.setExpression("Height", "Params.thickness + 4.0 mm")
    h.Placement.Base.x = hx
    h.Placement.Base.y = hy
    h.Placement.Base.z = -2.0
    h.setExpression("Placement.Base.x", ex)
    h.setExpression("Placement.Base.y", ey)
    all_holes.append(h)

for i, ((hx, hy), (ex, ey)) in enumerate(zip(spec["fc_20_bolts"], spec["fc_20_bolt_exprs"])):
    h = doc.addObject("Part::Cylinder", f"Fc20Hole_{{i}}")
    h.Radius = 1.1 # M2 delik
    h.setExpression("Height", "Params.thickness + 4.0 mm")
    h.Placement.Base.x = hx
    h.Placement.Base.y = hy
    h.Placement.Base.z = -2.0
    h.setExpression("Placement.Base.x", ex)
    h.setExpression("Placement.Base.y", ey)
    all_holes.append(h)

# Kol montaj delikleri (tek kaynak hole_layout)
for i, (hx, hy) in enumerate(spec["arm_bolts"]):
    h = doc.addObject("Part::Cylinder", f"ArmHole_{{i}}")
    h.setExpression("Radius", "Params.chassis_bolt_dia / 2")
    h.setExpression("Height", "Params.thickness + 4.0 mm")
    h.Placement.Base.x = hx
    h.Placement.Base.y = hy
    h.Placement.Base.z = -2.0
    all_holes.append(h)

# Standoff M3 gecis delikleri (tek kaynak hole_layout)
for s_idx, ((hx, hy), (ex, ey)) in enumerate(zip(spec["standoff_bolts"], spec["standoff_bolt_exprs"])):
    h = doc.addObject("Part::Cylinder", f"StandoffHole_{{s_idx}}")
    h.Radius = 1.6 # M3 delik
    h.setExpression("Height", "Params.thickness + 4.0 mm")
    h.Placement.Base.x = hx
    h.Placement.Base.y = hy
    h.Placement.Base.z = -2.0
    if ex != "0 mm":
        h.setExpression("Placement.Base.x", ex)
    if ey != "0 mm":
        h.setExpression("Placement.Base.y", ey)
    all_holes.append(h)

if all_holes:
    # Tum delikleri Compound altinda toplayip tek seferde kes (BRep NULL shape hatasini cozer)
    hole_comp = doc.addObject("Part::Compound", "HolesCompound")
    hole_comp.Links = all_holes
    main_part = doc.addObject("Part::Cut", "{part_name}")
    main_part.Base = base_plate
    main_part.Tool = hole_comp
else:
    main_part = doc.addObject("Part::Refine", "{part_name}")
    main_part.Source = base_plate

doc.recompute()

{footer}
"#,
        part_name = clean_name,
        radius = params.plate_radius_mm,
        thickness = params.thickness_mm,
        ch_bolt = params.chassis_bolt_dia_mm,
        fc_pattern = params.fc_mount_pattern_mm,
        center_hole = params.center_hole_dia_mm,
        fc_20_pattern = params.fc_20_pattern_mm,
        standoff_r = params.standoff_r_mm,
        spec_py = spec_py,
        footer = footer,
    )
}

/// Sabit kanat motor yuvası için FreeCAD Python betiği üretir.
pub fn generate_motor_mount_script(
    params: &MotorMountCadParams,
    options: &ExportOptions,
) -> String {
    let clean_name = sanitize_ident(&params.name);
    let hole_layout = params.hole_layout();
    debug_assert_eq!(hole_layout.motor_bolts.len(), 4);
    debug_assert_eq!(hole_layout.firewall_bolts.len(), 4);
    let footer = common_python_footer(
        &clean_name,
        &options.out_dir,
        options,
        "plate_size",
        &format!("{:.1} mm", params.plate_size_mm + 10.0),
        std::slice::from_ref(&clean_name),
        &clean_name,
    );

    let motor_bolt_exprs: Vec<[String; 2]> = hole_layout
        .motor_bolts
        .iter()
        .map(|&[x, y]| {
            [
                scaled_param_expr(x, params.motor_bolt_pattern_mm, "motor_pattern"),
                scaled_param_expr(y, params.motor_bolt_pattern_mm, "motor_pattern"),
            ]
        })
        .collect();
    let firewall_bolt_exprs: Vec<[String; 2]> = hole_layout
        .firewall_bolts
        .iter()
        .map(|&[x, y]| {
            [
                scaled_param_expr(x, params.firewall_bolt_spacing_mm, "firewall_spacing"),
                scaled_param_expr(y, params.firewall_bolt_spacing_mm, "firewall_spacing"),
            ]
        })
        .collect();
    let spec = serde_json::json!({
        "motor_bolts": hole_layout.motor_bolts,
        "motor_bolt_exprs": motor_bolt_exprs,
        "firewall_bolts": hole_layout.firewall_bolts,
        "firewall_bolt_exprs": firewall_bolt_exprs,
    });
    let spec_py = py_str_literal(&spec.to_string());

    format!(
        r#"# -*- coding: utf-8 -*-
# FreeCAD 1.1 Parametrik Motor Yuvasi - WerSeuS UAV Calc
import FreeCAD, Part, json

doc = FreeCAD.newDocument("{part_name}")
doc.UseHasher = False

sheet = doc.addObject("Spreadsheet::Sheet", "Params")
sheet.set("A1", "plate_size"); sheet.set("B1", "{plate_size:.2} mm"); sheet.setAlias("B1", "plate_size")
sheet.set("A2", "thickness"); sheet.set("B2", "{thickness:.2} mm"); sheet.setAlias("B2", "thickness")
sheet.set("A3", "motor_pattern"); sheet.set("B3", "{pattern:.2} mm"); sheet.setAlias("B3", "motor_pattern")
sheet.set("A4", "motor_bolt_dia"); sheet.set("B4", "{m_bolt:.2} mm"); sheet.setAlias("B4", "motor_bolt_dia")
sheet.set("A5", "shaft_hole_dia"); sheet.set("B5", "{shaft:.2} mm"); sheet.setAlias("B5", "shaft_hole_dia")
sheet.set("A6", "firewall_spacing"); sheet.set("B6", "{fw_spacing:.2} mm"); sheet.setAlias("B6", "firewall_spacing")
sheet.set("A7", "firewall_bolt_dia"); sheet.set("B7", "{fw_bolt:.2} mm"); sheet.setAlias("B7", "firewall_bolt_dia")

spec = json.loads({spec_py})

# Ana montaj plakasi
plate = doc.addObject("Part::Box", "BasePlate")
plate.setExpression("Length", "Params.plate_size")
plate.setExpression("Width", "Params.plate_size")
plate.setExpression("Height", "Params.thickness")
plate.setExpression("Placement.Base.x", "-Params.plate_size / 2")
plate.setExpression("Placement.Base.y", "-Params.plate_size / 2")

# Motor saft deligi
shaft = doc.addObject("Part::Cylinder", "ShaftHole")
shaft.setExpression("Radius", "Params.shaft_hole_dia / 2")
shaft.setExpression("Height", "Params.thickness + 2 mm")
shaft.Placement.Base.z = -1.0

# Motor montaj delikleri (tek kaynak hole_layout)
m_holes = []
for i, ((hx, hy), (ex, ey)) in enumerate(zip(spec["motor_bolts"], spec["motor_bolt_exprs"])):
    h = doc.addObject("Part::Cylinder", f"MotorBolt_{{i}}")
    h.setExpression("Radius", "Params.motor_bolt_dia / 2")
    h.setExpression("Height", "Params.thickness + 4.0 mm")
    h.Placement.Base.x = hx
    h.Placement.Base.y = hy
    h.Placement.Base.z = -2.0
    if ex != "0 mm":
        h.setExpression("Placement.Base.x", ex)
    if ey != "0 mm":
        h.setExpression("Placement.Base.y", ey)
    m_holes.append(h)

# Govde / Firewall montaj delikleri (tek kaynak hole_layout)
fw_holes = []
for i, ((hx, hy), (ex, ey)) in enumerate(zip(spec["firewall_bolts"], spec["firewall_bolt_exprs"])):
    h = doc.addObject("Part::Cylinder", f"FwBolt_{{i}}")
    h.setExpression("Radius", "Params.firewall_bolt_dia / 2")
    h.setExpression("Height", "Params.thickness + 4.0 mm")
    h.Placement.Base.x = hx
    h.Placement.Base.y = hy
    h.Placement.Base.z = -2.0
    h.setExpression("Placement.Base.x", ex)
    h.setExpression("Placement.Base.y", ey)
    fw_holes.append(h)

# Tum delikleri Compound altinda toplayip tek seferde kes (BRep NULL shape hatasini cozer)
all_holes = [shaft] + m_holes + fw_holes
hole_comp = doc.addObject("Part::Compound", "MountHolesCompound")
hole_comp.Links = all_holes

main_part = doc.addObject("Part::Cut", "{part_name}")
main_part.Base = plate
main_part.Tool = hole_comp

doc.recompute()

{footer}
"#,
        part_name = clean_name,
        plate_size = params.plate_size_mm,
        thickness = params.thickness_mm,
        pattern = params.motor_bolt_pattern_mm,
        m_bolt = params.motor_bolt_dia_mm,
        shaft = params.shaft_hole_dia_mm,
        fw_spacing = params.firewall_bolt_spacing_mm,
        fw_bolt = params.firewall_bolt_dia_mm,
        spec_py = spec_py,
        footer = footer,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn embedded_spec_json(script: &str) -> serde_json::Value {
        let line = script
            .lines()
            .find(|l| l.starts_with("spec = json.loads("))
            .expect("spec line");
        let lit = line
            .strip_prefix("spec = json.loads(")
            .and_then(|s| s.strip_suffix(')'))
            .expect("json literal");
        let raw: String = serde_json::from_str(lit).expect("string literal");
        serde_json::from_str(&raw).expect("spec json")
    }

    fn assert_pts_near(actual: &serde_json::Value, expected: &[[f64; 2]]) {
        let arr = actual.as_array().expect("points array");
        assert_eq!(arr.len(), expected.len());
        for (a, e) in arr.iter().zip(expected) {
            let x = a[0].as_f64().expect("x");
            let y = a[1].as_f64().expect("y");
            assert!((x - e[0]).abs() < 1e-9, "x: {x} vs {}", e[0]);
            assert!((y - e[1]).abs() < 1e-9, "y: {y} vs {}", e[1]);
        }
    }

    #[test]
    fn test_wing_script_syntax_and_params() {
        let sym = crate::cad::airfoil::generate_naca4_points("2412", 40, true).unwrap();
        let params = WingCadParams {
            name: "Test_Wing".into(),
            root_chord_mm: 200.0,
            tip_chord_mm: 120.0,
            half_span_mm: 800.0,
            sweep_le_deg: 5.0,
            dihedral_deg: 2.0,
            twist_deg: -1.0,
            spar_od_mm: 10.0,
            spar_id_mm: 8.0,
            spar_x_frac: 0.25,
            wall_mm: 0.5,
            root_profile: sym.clone(),
            tip_profile: sym,
            cutouts: vec![ControlCutoutSpec {
                z_a: 400.0,
                z_b: 720.0,
                x_h: 0.75,
            }],
            servo_pockets: vec![ServoPocketSpec {
                x_center: 100.0,
                z_center: 560.0,
                len_x: 23.0,
                width_z: 12.0,
                depth_y: 10.0,
                y_bottom: -4.0,
                yaw_rad: 0.02,
                bx: 50.0,
                by: 28.0,
            }],
            cable_channel: Some(CableChannelSpec {
                start: [80.0, 2.0, -1.0],
                dir: [0.05, 0.03, 0.998],
                length: 561.0,
                dia_mm: 6.0,
            }),
        };
        let opts = ExportOptions::default();
        let script = generate_wing_script(&params, &opts);

        assert!(script.contains("import FreeCAD"));
        assert!(script.contains("Params.half_span"));
        assert!(script.contains("WingBay%d") && script.contains("SparHole"));
        assert!(script.contains("PartDesign::AdditiveLoft") && script.contains("rib_pitch"));
        assert!(script.contains("WingCutout%d") && script.contains("WingServoPocket%d"));
        assert!(script.contains("CableChannel") && script.contains("Params.cable_dia / 2"));
        let spec = embedded_spec_json(&script);
        assert!(!spec["bays"].as_array().unwrap().is_empty());
        assert!(spec["spar"].is_object());
        assert_eq!(spec["cutouts"].as_array().unwrap().len(), 1);
        assert_eq!(spec["servo_pockets"].as_array().unwrap().len(), 1);
        assert!(spec["cable_channel"].is_object());
        // Her şey Spreadsheet takma adlarına bağlı: kutup ifadeleri hücre adlarını kullanır.
        assert!(script.contains("Params.root_chord") && script.contains("Params.rib_t / 2"));
        assert!(script.contains("200.00 mm"));
        assert!(script.contains("120.00 mm"));
        assert!(script.contains("800.00 mm"));
        // Parça bütün verilir: bölme yok.
        assert!(!script.contains("Segment_") && !script.contains("\"Segment"));
        assert!(script.contains("__WERSEUS_CAD_JSON_START__"));
    }

    #[test]
    fn test_tail_script_params() {
        let sym = crate::cad::airfoil::generate_naca4_points("0009", 40, true).unwrap();
        let params = TailCadParams {
            name: "Test_Tail".into(),
            tail_kind: TailKind::Conventional,
            root_chord_mm: 120.0,
            tip_chord_mm: 80.0,
            span_mm: 250.0,
            sweep_le_deg: 8.0,
            angle_deg: 0.0,
            spar_od_mm: 0.0,
            spar_x_frac: 0.30,
            wall_mm: 0.5,
            mirrored_pair: true,
            profile: sym,
            cutouts: Vec::new(),
            servo_pockets: Vec::new(),
            cable_channel: None,
        };
        let opts = ExportOptions::default();
        let script = generate_tail_script(&params, &opts);

        assert!(script.contains("root_chord"));
        assert!(script.contains("120.00 mm"));
        assert!(script.contains("span"));
        assert!(script.contains("TailSolid"));
    }

    #[test]
    fn test_tail_cad_params_profile_selection() {
        let mut p = crate::project::Project::default();
        let lib = crate::calc::Library::embedded();
        let m = crate::calc::evaluate(&p, &lib);

        let naca12 = crate::cad::airfoil::generate_naca4_points("0012", 40, true).unwrap();
        let naca08 = crate::cad::airfoil::generate_naca4_points("0008", 40, true).unwrap();
        let naca10 = crate::cad::airfoil::generate_naca4_points("0010", 40, true).unwrap();

        p.tail_airfoil_h.is_naca = true;
        p.tail_airfoil_h.naca_code = "0012".into();
        p.tail_airfoil_h.name = "NACA 0012".into();
        p.tail_airfoil_h.points = naca12.clone();

        p.tail_airfoil_v.is_naca = true;
        p.tail_airfoil_v.naca_code = "0008".into();
        p.tail_airfoil_v.name = "NACA 0008".into();
        p.tail_airfoil_v.points = naca08.clone();

        // 1. Yatay kuyruk (Conventional) tail_airfoil_h (0012) okumalı
        let params_h = TailCadParams::from_project(&p, &m, TailKind::Conventional);
        assert_eq!(params_h.profile, naca12);
        assert!(params_h.name.contains("Yatay_Kuyruk"));
        assert_eq!(params_h.angle_deg, 0.0);

        // 2. Dikey kuyruk (from_project_vertical) tail_airfoil_v (0008) okumalı
        let params_v = TailCadParams::from_project_vertical(&p, &m);
        assert_eq!(params_v.profile, naca08);
        assert!(params_v.name.contains("Dikey_Kuyruk"));
        assert_eq!(params_v.angle_deg, 90.0);

        // 3. V-Kuyruk tail_airfoil_v (0010) okumalı
        p.tail_kind = TailKind::VTail;
        p.tail_airfoil_v.points = naca10.clone();
        p.tail_airfoil_v.name = "NACA 0010".into();
        let params_vtail = TailCadParams::from_project(&p, &m, TailKind::VTail);
        assert_eq!(params_vtail.profile, naca10);
        assert!(params_vtail.name.contains("V_Kuyruk"));

        // 4. Uçan kanat winglet tail_airfoil_v (0010) okumalı
        p.tail_kind = TailKind::FlyingWing;
        let params_winglet = TailCadParams::from_project(&p, &m, TailKind::FlyingWing);
        assert_eq!(params_winglet.profile, naca10);
        assert!(params_winglet.name.contains("Winglet"));
    }

    #[test]
    fn test_tail_cad_params_fallback_to_symmetric() {
        let mut p = crate::project::Project::default();
        p.tail_airfoil_h.points.clear();
        p.tail_airfoil_v.points.clear();
        let lib = crate::calc::Library::embedded();
        let m = crate::calc::evaluate(&p, &lib);

        let params_h = TailCadParams::from_project(&p, &m, TailKind::Conventional);
        assert!(
            !params_h.profile.is_empty(),
            "Boş profil simetrik 0009'a düşmeli"
        );

        let params_v = TailCadParams::from_project_vertical(&p, &m);
        assert!(!params_v.profile.is_empty());

        let params_vtail = TailCadParams::from_project(&p, &m, TailKind::VTail);
        assert!(!params_vtail.profile.is_empty());

        // Uçan kanat: tail_airfoil_v boşken kanat profili tanımlıysa kanat profilini alır
        let wing_pts = crate::cad::airfoil::generate_naca4_points("2412", 40, true).unwrap();
        p.airfoil.points = wing_pts.clone();
        let params_winglet = TailCadParams::from_project(&p, &m, TailKind::FlyingWing);
        assert_eq!(params_winglet.profile, wing_pts);
    }

    #[test]
    fn test_fuselage_script_params() {
        let params = FuselageCadParams {
            name: "Test_Fuse".into(),
            length_mm: 900.0,
            max_diameter_mm: 110.0,
            nose_r_mm: 30.0,
            tail_r_mm: 16.0,
            nose_ratio: 0.25,
            tail_ratio: 0.35,
            wall_mm: 0.5,
            plugs: Vec::new(),
            pad: Some(GearPad {
                x0: 180.0,
                x1: 220.0,
                z: -50.0,
            }),
            canopy_hatch: Some(CanopyHatch {
                x0: 126.0,
                x1: 192.0,
                half_width: 24.75,
                z_floor: 30.25,
                corner_r: 6.0,
            }),
        };
        let opts = ExportOptions::default();
        let script = generate_fuselage_script(&params, &opts);

        assert!(script.contains("FuselageSolid"));
        assert!(script.contains("PartDesign::AdditiveLoft"));
        assert!(script.contains("YZ_Plane"));
        assert!(script.contains("former_sketch"));
        assert!(script.contains("CanopyHatchPocket"));
        assert!(script.contains("Params.hatch_z_top"));
        assert!(!script.contains("Segment_") && !script.contains("\"Segment"));
        let spec = embedded_spec_json(&script);
        assert_eq!(spec["outer_stations"].as_array().unwrap().len(), 8);
        assert_eq!(spec["inner_stations"].as_array().unwrap().len(), 8);
        assert!(!spec["formers"].as_array().unwrap().is_empty());
        assert!(spec["canopy_hatch"].is_object());
    }

    #[test]
    fn test_multirotor_arm_and_plate_scripts() {
        let arm_params = MultirotorArmCadParams {
            name: "Test_Arm".into(),
            arm_length_mm: 140.0,
            width_mm: 24.0,
            thickness_mm: 4.0,
            motor_mount_pattern_mm: 16.0,
            motor_bolt_dia_mm: 3.0,
            motor_shaft_dia_mm: 6.0,
            chassis_bolt_dia_mm: 3.0,
            chassis_hole_x0_mm: 7.5,
            chassis_bolt_spacing_mm: 15.0,
            cable_channel_w_mm: 8.0,
        };
        let opts = ExportOptions::default();
        let arm_script = generate_multirotor_arm_script(&arm_params, &opts);
        assert!(arm_script.contains("ArmBody"));
        assert!(arm_script.contains("MotorPad"));
        assert!(arm_script.contains("16.00 mm"));
        assert!(arm_script.contains("0.353553390593"));
        assert!(!arm_script.contains("Params.motor_pattern / 2"));
        let arm_spec = embedded_spec_json(&arm_script);
        assert_eq!(arm_spec["chassis_bolts"].as_array().unwrap().len(), 2);
        assert!(
            arm_script.contains("slot_x0")
                && arm_script.contains("slot_len")
                && arm_script.contains("slot_w")
        );
        assert!(arm_script.contains("CableSlot") && arm_script.contains("Params.slot_x0"));

        let short_arm = MultirotorArmCadParams {
            arm_length_mm: 38.0,
            chassis_bolt_spacing_mm: 0.0,
            ..arm_params.clone()
        };
        assert!(short_arm.hole_layout().lightening_slot.is_none());
        let short_script = generate_multirotor_arm_script(&short_arm, &opts);
        let short_spec = embedded_spec_json(&short_script);
        assert_eq!(short_spec["chassis_bolts"].as_array().unwrap().len(), 1);
        assert!(short_spec["lightening_slot"].is_null());
        assert!(
            short_script.contains("Part::Refine")
                && short_script.contains("main_part.Source = prev")
        );

        let plate_params = MultirotorPlateCadParams {
            name: "Test_Plate".into(),
            layout: MultirotorLayout::X,
            arm_count: 4,
            plate_radius_mm: 35.0,
            thickness_mm: 2.5,
            arm_width_mm: 24.0,
            chassis_bolt_dia_mm: 3.0,
            fc_mount_pattern_mm: 30.5,
            fc_20_pattern_mm: 20.0,
            center_hole_dia_mm: 16.0,
            arm_hole_r_mm: [21.0, 30.0],
            standoff_r_mm: 31.0,
            standoff_angles_deg: vec![0.0, 90.0, 180.0, 270.0],
            is_top_plate: false,
        };
        let plate_script = generate_multirotor_plate_script(&plate_params, &opts);
        assert!(plate_script.contains("BasePlate"));
        assert!(plate_script.contains("CenterHole"));
        assert!(plate_script.contains("30.50 mm"));
        assert!(plate_script.contains("20.00 mm"));
        assert!(plate_script.contains("Fc20Hole_"));
        assert!(plate_script.contains("StandoffHole_"));
        assert_eq!(plate_params.hole_layout().arm_bolts.len(), 8);
        assert_eq!(plate_params.hole_layout().standoff_bolts.len(), 4);

        let top_plate = MultirotorPlateCadParams {
            name: "Test_Top_Plate".into(),
            thickness_mm: 2.0,
            is_top_plate: true,
            ..plate_params.clone()
        };
        let top_script = generate_multirotor_plate_script(&top_plate, &opts);
        let top_spec = embedded_spec_json(&top_script);
        assert_eq!(top_spec["is_top_plate"], serde_json::json!(true));
        assert!(top_spec["fc_bolts"].as_array().unwrap().is_empty());
        assert!(top_spec["arm_bolts"].as_array().unwrap().is_empty());
        assert!(top_script.contains("StandoffHole_"));
        assert!(top_plate.hole_layout().fc_bolts.is_empty());
        assert_eq!(top_plate.hole_layout().standoff_bolts.len(), 4);

        let single_r_plate = MultirotorPlateCadParams {
            arm_hole_r_mm: [21.0, 21.0],
            ..plate_params
        };
        assert_eq!(single_r_plate.hole_layout().arm_bolts.len(), 4);
        let single_r_script = generate_multirotor_plate_script(&single_r_plate, &opts);
        let single_r_spec = embedded_spec_json(&single_r_script);
        assert_eq!(single_r_spec["arm_bolts"].as_array().unwrap().len(), 4);
    }

    #[test]
    fn test_motor_mount_script() {
        let mount_params = MotorMountCadParams {
            name: "Test_Mount".into(),
            mount_type: "tractor".into(),
            plate_size_mm: 50.0,
            thickness_mm: 4.0,
            motor_bolt_pattern_mm: 19.0,
            motor_bolt_dia_mm: 3.0,
            shaft_hole_dia_mm: 8.0,
            firewall_bolt_spacing_mm: 40.0,
            firewall_bolt_dia_mm: 3.5,
            bolt_phase_deg: 0.0,
        };
        let opts = ExportOptions::default();
        let script = generate_motor_mount_script(&mount_params, &opts);
        assert!(script.contains("BasePlate"));
        assert!(script.contains("ShaftHole"));
        assert!(script.contains("19.00 mm"));
        assert!(script.contains("Params.motor_pattern / 2"));
        assert!(script.contains("Params.firewall_spacing / 2"));
        let hl = mount_params.hole_layout();
        assert_eq!(hl.motor_bolts.len(), 4);
        assert_eq!(hl.firewall_bolts.len(), 4);
    }

    #[test]
    fn freecad_multirotor_and_mount_specs_match_hole_layout_within_1e_9() {
        let opts = ExportOptions::default();
        let lib = crate::calc::Library::embedded();
        for file in ["quad_250_x.json", "hexa_550_x.json", "vtol_quadplane.json"] {
            let proj = crate::project::load_example(file).unwrap();
            let model = crate::calc::evaluate(&proj, &lib);
            let lay = crate::cad::layout::Layout::new(&proj, &model);

            for plate in [&lay.mr_plate, &lay.mr_plate_top] {
                let hl = plate.hole_layout();
                let script = generate_multirotor_plate_script(plate, &opts);
                let spec = embedded_spec_json(&script);
                assert_eq!(spec["is_top_plate"], serde_json::json!(plate.is_top_plate));
                assert_pts_near(&spec["fc_bolts"], &hl.fc_bolts);
                assert_pts_near(&spec["fc_20_bolts"], &hl.fc_20_bolts);
                assert_pts_near(&spec["arm_bolts"], &hl.arm_bolts);
                assert_pts_near(&spec["standoff_bolts"], &hl.standoff_bolts);
            }

            let arm_hl = lay.mr_arm.hole_layout();
            let arm_script = generate_multirotor_arm_script(&lay.mr_arm, &opts);
            let arm_spec = embedded_spec_json(&arm_script);
            assert!(
                (arm_spec["motor_center_x"].as_f64().unwrap() - arm_hl.motor_center_x).abs() < 1e-9
            );
            assert_pts_near(&arm_spec["motor_bolts"], &arm_hl.motor_bolts);
            assert_pts_near(&arm_spec["chassis_bolts"], &arm_hl.chassis_bolts);
            match (
                arm_spec["lightening_slot"].as_object(),
                arm_hl.lightening_slot,
            ) {
                (Some(s), Some(exp)) => {
                    assert!((s["x0"].as_f64().unwrap() - exp.x0).abs() < 1e-9);
                    assert!((s["y0"].as_f64().unwrap() - exp.y0).abs() < 1e-9);
                    assert!((s["length"].as_f64().unwrap() - exp.length).abs() < 1e-9);
                    assert!((s["width"].as_f64().unwrap() - exp.width).abs() < 1e-9);
                }
                (None, None) => {}
                (a, b) => panic!("{file}: slot mismatch {a:?} vs {b:?}"),
            }

            for mm in [&lay.motor_mount, &lay.lift_mount, &lay.mr_mount] {
                let mm_hl = mm.hole_layout();
                let mm_script = generate_motor_mount_script(mm, &opts);
                let mm_spec = embedded_spec_json(&mm_script);
                assert_pts_near(&mm_spec["motor_bolts"], &mm_hl.motor_bolts);
                assert_pts_near(&mm_spec["firewall_bolts"], &mm_hl.firewall_bolts);
            }
        }
    }

    #[test]
    fn test_surf_helpers_support_attitude_and_mid_section() {
        assert!(PY_SURF_HELPERS.contains("dihedral"));
        assert!(PY_SURF_HELPERS.contains("twist"));
        assert!(
            PY_SURF_HELPERS
                .contains("[sp[\"z0\"], 0.0, sp[\"z1\"]] if sp[\"z0\"] < 0.0 < sp[\"z1\"]")
        );
    }

    #[test]
    fn test_sanitize_filename() {
        assert_eq!(sanitize_filename("WerSeuS_Tasarım_1"), "WerSeuS_Tasarim_1");
        assert_eq!(
            sanitize_filename("Test_Tasarım_Çğışöü_İĞŞÖÜ"),
            "Test_Tasarim_Cgisou_IGSOU"
        );
        assert_eq!(sanitize_filename("Dosya Adı (Özel)"), "Dosya_Adi__Ozel_");
        assert_eq!(sanitize_filename(""), "unnamed");
    }

    #[test]
    fn test_sanitize_ident() {
        assert_eq!(sanitize_ident("Normal_Name_123"), "Normal_Name_123");
        assert_eq!(
            sanitize_ident("123_starts_with_digit"),
            "_123_starts_with_digit"
        );
        assert_eq!(sanitize_ident(""), "part");
        assert_eq!(
            sanitize_ident("x\"); import os; os.system(\"calc\"); #"),
            "x____import_os__os_system__calc_____"
        );
    }

    #[test]
    fn test_malicious_script_injection_prevented() {
        let sym = crate::cad::airfoil::generate_naca4_points("2412", 20, true).unwrap();
        let malicious_name = "test\"); import os; os.system(\"echo PWNED\"); #";
        let params = WingCadParams {
            name: malicious_name.into(),
            root_chord_mm: 200.0,
            tip_chord_mm: 120.0,
            half_span_mm: 800.0,
            sweep_le_deg: 5.0,
            dihedral_deg: 0.0,
            twist_deg: 0.0,
            spar_od_mm: 8.0,
            spar_id_mm: 6.0,
            spar_x_frac: 0.25,
            wall_mm: 0.5,
            root_profile: sym.clone(),
            tip_profile: sym,
            cutouts: Vec::new(),
            servo_pockets: Vec::new(),
            cable_channel: None,
        };
        let opts = ExportOptions {
            export_fcstd: true,
            export_step: false,
            export_stl: false,
            out_dir: PathBuf::from("malicious\\path\\with\"quote; import sys;"),
        };
        let script = generate_wing_script(&params, &opts);

        // Doküman adı temizlenmiş olmalı, enjeksiyon içermemeli
        assert!(!script.contains("newDocument(\"test\"); import os;"));
        let clean_id = sanitize_ident(malicious_name);
        assert!(script.contains(&format!("newDocument(\"{}\")", clean_id)));

        // out_dir ve metinler JSON/Python literal olarak güvenli geçmeli
        assert!(!script.contains("out_dir = r\"malicious\\path\\with\"quote"));
        let norm_path = opts.out_dir.to_string_lossy().replace('\\', "/");
        assert!(script.contains(&py_str_literal(&norm_path)));
    }

    #[test]
    fn test_control_surface_script_params() {
        let sym = crate::cad::airfoil::generate_naca4_points("2412", 40, true).unwrap();
        let params = ControlSurfaceCadParams {
            name: "Aileron".into(),
            surface_geom: SurfaceGeom {
                profile: Profile::new(&sym).expect("valid airfoil profile"),
                c_root: 200.0,
                c_tip: 120.0,
                span: 600.0,
                sweep_le_deg: 4.0,
            },
            parent_span_mm: 600.0,
            z_a_mm: 300.0,
            z_b_mm: 540.0,
            gap_z_mm: 0.5,
            chord_frac: 0.25,
            hinge_bevel_deg: 45.0,
            sweep_le_deg: 4.0,
            dihedral_deg: 3.0,
            twist_deg: -2.0,
            mirrored_pair: true,
            parent_profile: sym,
        };
        let script = generate_control_surface_script(&params, &ExportOptions::default());
        assert!(script.contains("ControlSurfaceSolid"));
        assert!(script.contains("ControlSurfaceSolid_Mirror"));
        assert!(script.contains("poly_sketch"));
        assert!(script.contains("Params.z_b - Params.gap_z"));
        assert!(script.contains("Params.chord_frac"));
        assert!(script.contains("Params.hinge_bevel_deg"));
        assert!(script.contains("Params.root_chord"));
        assert!(script.contains("Params.tip_chord"));
        assert!(script.contains("\"span\"") && script.contains("=z_a + span"));
        assert!(script.contains("__WERSEUS_CAD_JSON_START__"));
    }
}
