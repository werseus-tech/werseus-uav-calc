// SPDX-License-Identifier: AGPL-3.0-or-later
//! Montaj yerleşimi: parçaların parametreleri ve bağlantı noktaları (anchor) aynı yerden
//! türetilir; her kopyanın yerleşimi bir ebeveyn bağlantısına "mate" edilerek hesaplanır.
//!
//! Bağlantılar (çocuk → ebeveyn):
//! - kanat kökü → gövdedeki kanat yuvası (yuva, kanadın birebir parçası çıkarılarak açılır)
//! - kiriş borusu → kanat kök kaburgasındaki delik
//! - yatay/dikey/V kuyruk kökü → gövde kuyruk ucundaki yuvalar
//! - winglet kökü → kanat ucu kesiti
//! - motor yuvası arka yüzü → gövde burun (ya da kuyruk) yüzü = firewall
//! - iniş takımı tablası → gövde altındaki düz oturma yüzeyi / merkez plaka alt yüzü
//! - VTOL bomu → bom-kanat kelepçesinin deliği; kelepçe semeri → kanat alt yüzeyi
//! - kaldırma motoru yuvası → bom üst yüzeyi (bom uçlarında)
//! - multirotor kolu → merkez plaka üst yüzü; motor yuvası → kolun motor tablası
//!
//! Sağ taraf kopyaları `geom::mirrored_placement` ile sol kopyadan türetilir ve App::Link ile
//! ya parçanın kendisine (simetrikse) ya da parça dosyasındaki parametrik ayna nesnesine bağlanır.

use std::collections::BTreeMap;

use super::freecad::{
    ControlSurfaceCadParams, FuselageCadParams, GearPad, MotorMountCadParams,
    MultirotorArmCadParams, MultirotorPlateCadParams, PlugSpec, TailCadParams, WingCadParams,
    mr_arm_angles, profile_or_default, sanitize_ident, wall_mm_from,
};
use super::geom::{
    CanopyHatch, Frame, FuseProfile, SurfaceGeom, fuselage_cabin_blend, fuselage_hull_z_at, mate,
    mirrored_placement,
};
use super::outputs::{ClampCadParams, LandingLegCadParams, PartId, TubeCadParams, available_parts};
use super::structure::{
    CableChannelSpec, ControlCutoutSpec, ServoPocketSpec, compute_cable_channel,
    compute_servo_pocket,
};
use crate::calc::Model;
use crate::calc::geometry::{TailKind, WingIn};
use crate::control_surface::{ControlSurfaceKind, ControlSurfaceSide, ControlSurfaceSpec};
use crate::project::{DroneType, Project};

/// Montajdaki bir kopya.
#[derive(Clone, Debug)]
pub struct Instance {
    pub label: String,
    pub id: PartId,
    /// Parça dosyasındaki ayna nesnesine mi bağlanır?
    pub mirror: bool,
    /// Parça yerel çerçevesinden montaj (gövde) çerçevesine.
    pub frame: Frame,
    /// Bağlandığı (mate) ebeveyn kopya; kök parçada `None`.
    pub parent: Option<String>,
}

/// Montajdaki itici pervane diski (mm, gövde çerçevesinde; normal +X).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PusherPropSpec {
    pub center_mm: [f64; 3],
    pub radius_mm: f64,
    pub min_clearance_mm: f64,
}

/// İtici pervane diskinin kuyruk, bom ve gövdeye olan en küçük 3B mesafeleri [mm].
#[derive(Clone, Debug, PartialEq)]
pub struct PusherClearance {
    pub min_clearance_mm: f64,
    pub tail_clearance_mm: Option<f64>,
    pub boom_clearance_mm: Option<f64>,
    pub fuselage_clearance_mm: Option<f64>,
    pub wing_tail_overlap: bool,
}

impl PusherClearance {
    pub fn tail_ok(&self) -> bool {
        !self.wing_tail_overlap
            && self
                .tail_clearance_mm
                .is_none_or(|d| d >= self.min_clearance_mm - 1e-6)
    }

    pub fn boom_ok(&self) -> bool {
        self.boom_clearance_mm
            .is_none_or(|d| d >= self.min_clearance_mm - 1e-6)
    }

    pub fn fuselage_ok(&self) -> bool {
        self.fuselage_clearance_mm
            .is_none_or(|d| d >= self.min_clearance_mm - 1e-6)
    }

    pub fn is_ok(&self) -> bool {
        self.tail_ok() && self.boom_ok() && self.fuselage_ok()
    }
}

/// Bir projenin tüm parça parametreleri ve montaj kopyaları.
#[derive(Clone, Debug)]
pub struct Layout {
    pub wing: WingCadParams,
    pub tail_h: TailCadParams,
    pub tail_v: TailCadParams,
    pub vtail: TailCadParams,
    pub winglet: TailCadParams,
    pub fuselage: FuselageCadParams,
    pub motor_mount: MotorMountCadParams,
    pub lift_mount: MotorMountCadParams,
    pub mr_mount: MotorMountCadParams,
    pub spar: Option<TubeCadParams>,
    pub boom: TubeCadParams,
    pub clamp: ClampCadParams,
    pub leg: LandingLegCadParams,
    pub mr_arm: MultirotorArmCadParams,
    pub mr_plate: MultirotorPlateCadParams,
    pub mr_plate_top: MultirotorPlateCadParams,
    pub mr_standoff: TubeCadParams,
    pub control_surfaces: BTreeMap<PartId, ControlSurfaceCadParams>,
    pub pusher_prop: Option<PusherPropSpec>,
    pub instances: Vec<Instance>,
}

impl Layout {
    pub fn control_surface(&self, id: PartId) -> Option<&ControlSurfaceCadParams> {
        self.control_surfaces.get(&id)
    }
}

fn surface_frame(dihedral_deg: f64, origin: [f64; 3]) -> Frame {
    // Sol yarı: yerel X → +X, yerel Z (açıklık) → (0, -cosγ, sinγ), yerel Y (kalınlık) → X × Z'nin tersi.
    let (s, c) = dihedral_deg.to_radians().sin_cos();
    Frame::from_axes([1.0, 0.0, 0.0], [0.0, s, c], [0.0, -c, s], origin)
}

/// Taşıyıcı yüzeyin [z0, z1] açıklık aralığındaki en küçük/en büyük alt ve üst yüzey değerleri
/// (yerel Y), kord konumu `x_local` ± `half_w` aralığında, dihedral ve burulma dahil örneklenir.
fn surface_bounds(
    g: &SurfaceGeom,
    x_local: f64,
    half_w: f64,
    z0: f64,
    z1: f64,
    dihedral_deg: f64,
    twist_deg: f64,
) -> [f64; 3] {
    let (mut min_lo, mut max_lo, mut min_up) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY);
    for i in 0..=12 {
        let x = x_local - half_w + 2.0 * half_w * i as f64 / 12.0;
        for j in 0..=6 {
            let z = z0 + (z1 - z0) * j as f64 / 6.0;
            let sec = g.section_at(z, dihedral_deg, twist_deg);
            let denom = (sec.chord * sec.yaw_rad.cos()).max(0.5);
            let f = ((x - sec.base_x) / denom).clamp(0.0, 1.0);
            let lo = g.point_with_attitude(z, f, g.profile.yl(f), dihedral_deg, twist_deg)[1];
            let up = g.point_with_attitude(z, f, g.profile.yu(f), dihedral_deg, twist_deg)[1];
            min_lo = min_lo.min(lo);
            max_lo = max_lo.max(lo);
            min_up = min_up.min(up);
        }
    }
    [min_lo, max_lo, min_up]
}

/// Kopya etiketinden tasarım bağlantısının ebeveyni (çocuk → ebeveyn).
fn mate_parent(label: &str, multirotor: bool) -> Option<String> {
    let side = |l: &str| -> &str { if l.contains("_R") { "R" } else { "L" } };
    let p = if label.starts_with("WingSpar_")
        || label.starts_with("Winglet_")
        || label.starts_with("BoomClamp_")
        || label.starts_with("Aileron_")
        || label.starts_with("Elevon_")
        || label.starts_with("Flap_")
    {
        format!("Wing_{}", side(label))
    } else if label.starts_with("Elevator_") {
        format!("TailH_{}", side(label))
    } else if label == "Rudder" {
        "TailV".into()
    } else if label.starts_with("Ruddervator_") {
        format!("VTail_{}", side(label))
    } else if label.starts_with("Boom_") {
        format!("BoomClamp_{}", side(label))
    } else if label.starts_with("LiftMount_") {
        format!("Boom_{}", side(label))
    } else if let Some(k) = label.strip_prefix("MrMotorMount_") {
        format!("MrArm_{k}")
    } else if label.starts_with("MrArm_") || label.starts_with("MrStandoff_") {
        "MrPlate".into()
    } else if label == "MrPlateTop" {
        "MrStandoff_0".into()
    } else if label.starts_with("LandingGear_") {
        if multirotor { "MrPlate" } else { "Fuselage" }.into()
    } else if label == "Fuselage" || label == "MrPlate" {
        return None;
    } else {
        "Fuselage".into()
    };
    Some(p)
}

#[derive(Clone, Debug)]
pub(crate) struct PlannedControl {
    pub part_id: PartId,
    pub label_prefix: &'static str,
    pub cad: ControlSurfaceCadParams,
    pub has_left: bool,
    pub has_right: bool,
    pub is_center: bool,
    pub frame_left: Frame,
    pub frame_right: Frame,
}

impl PlannedControl {
    pub fn qty(&self) -> u32 {
        if self.is_center {
            1
        } else {
            u32::from(self.has_left) + u32::from(self.has_right)
        }
    }
}

struct SurfaceAssemblyContext {
    wing: WingCadParams,
    tail_h: TailCadParams,
    tail_v: TailCadParams,
    vtail: TailCadParams,
    winglet: TailCadParams,
    motor_mount: MotorMountCadParams,
    length: f64,
    radius: f64,
    nose_r: f64,
    tail_r: f64,
    nose_ratio: f64,
    tail_ratio: f64,
    fprof: FuseProfile,
    x_wle: f64,
    wing_l: Frame,
    wing_r: Frame,
    pusher_prop: Option<PusherPropSpec>,
    has_tail: bool,
    conventional_tail: bool,
    h_l: Frame,
    h_r: Frame,
    v_f: Frame,
    v_l: Frame,
    v_r: Frame,
    plugs: Vec<PlugSpec>,
    planned: Vec<PlannedControl>,
}

impl SurfaceAssemblyContext {
    fn from_project(p: &Project, root_chord_w_mm: f64, tip_chord_w_mm: f64) -> Self {
        let pname = sanitize_ident(&p.name);
        let wall = wall_mm_from(p);
        let multirotor = p.drone_type == DroneType::Multirotor;

        let mut wing = WingCadParams::from_project_chords(p, root_chord_w_mm, tip_chord_w_mm);
        let wg = wing.geom();
        let mut tail_h = TailCadParams::from_project_only(p, TailKind::Conventional);
        let mut tail_v = TailCadParams::from_project_vertical_only(p);
        let mut vtail = TailCadParams::from_project_only(p, TailKind::VTail);
        let winglet = TailCadParams::from_project_only(p, TailKind::FlyingWing);
        let motor_mount = MotorMountCadParams::from_project_only(p);

        let length = (p.l_fuse * 1000.0).max(100.0);
        let radius = (p.d_fuse * 500.0).max(15.0);
        let pusher = motor_mount.mount_type == "pusher";
        let fw_r = motor_mount.firewall_radius_mm().min(0.85 * radius);
        let (nose_r, tail_r) = if pusher {
            ((0.3 * radius).max(6.0), fw_r)
        } else {
            (fw_r, (0.3 * radius).max(8.0))
        };
        let (nose_ratio, tail_ratio) = (0.25, 0.35);
        let fprof = FuseProfile::new(length, radius, nose_r, tail_r, nose_ratio, tail_ratio);
        let mut plugs: Vec<PlugSpec> = Vec::new();

        let x_wle = if p.x_root_le.is_finite() {
            p.x_root_le * 1000.0
        } else {
            200.0
        };
        let wing_l = surface_frame(0.0, [x_wle, 0.0, 0.0]);
        let wing_r = mirrored_placement(&wing_l, 2);
        let z_plug_w = (fprof.r_max(x_wle, x_wle + wg.c_root * 1.2) + 5.0).min(wg.span);
        if !multirotor {
            plugs.push(
                PlugSpec::new(&wg, 0.0, z_plug_w, &wing_l)
                    .with_attitude(wing.dihedral_deg, wing.twist_deg),
            );
            plugs.push(
                PlugSpec::new(&wg, -z_plug_w, 0.0, &wing_r)
                    .with_attitude(wing.dihedral_deg, wing.twist_deg),
            );
        }

        let pusher_prop = if !multirotor && pusher {
            let r_prop_mm = if p.d_prop.is_finite() && p.d_prop > 0.02 {
                p.d_prop * 500.0
            } else {
                125.0
            };
            let min_clearance_mm = 0.10 * r_prop_mm;
            let nominal_standoff_mm = motor_mount.thickness_mm + 25.0;
            let standoff_mm = nominal_standoff_mm.max(min_clearance_mm + 5.0);
            Some(PusherPropSpec {
                center_mm: [length + standoff_mm, 0.0, 0.0],
                radius_mm: r_prop_mm,
                min_clearance_mm,
            })
        } else {
            None
        };

        let has_tail = !multirotor
            && p.drone_type != DroneType::FlyingWing
            && p.tail_kind != TailKind::FlyingWing;
        let conventional_tail = has_tail && p.tail_kind == TailKind::Conventional;
        let x_wing_te = x_wle + wg.c_root;

        let mut h_l = Frame::IDENTITY;
        let mut h_r = Frame::IDENTITY;
        let mut v_f = Frame::IDENTITY;
        let mut v_l = Frame::IDENTITY;
        let mut v_r = Frame::IDENTITY;
        let mut z_plug_h = 0.0;
        let mut z_plug_v = 0.0;
        let mut z_plug_vt = 0.0;

        if conventional_tail {
            let hg = tail_h.geom();
            let vg = tail_v.geom();
            let (x_h, x_v) = if let Some(pp) = pusher_prop {
                let dx_h = hg
                    .c_root
                    .max(hg.span * hg.sweep_le_deg.to_radians().tan() + hg.c_tip);
                let dx_v = vg
                    .c_root
                    .max(vg.span * vg.sweep_le_deg.to_radians().tan() + vg.c_tip);
                let dx_tail = dx_h.max(dx_v);
                let x_aft_limit = (pp.center_mm[0] - (pp.min_clearance_mm + 5.0)).min(length);
                let x_le = (x_aft_limit - dx_tail).max(x_wing_te + 10.0);
                (x_le, x_le)
            } else {
                (length - hg.c_root, length - vg.c_root)
            };
            h_l = surface_frame(0.0, [x_h, 0.0, 0.0]);
            h_r = mirrored_placement(&h_l, 2);
            z_plug_h = (fprof.r_max(x_h.clamp(0.0, length), (x_h + hg.c_root).clamp(0.0, length))
                + 5.0)
                .min(hg.span);
            plugs.push(PlugSpec::new(&hg, 0.0, z_plug_h, &h_l));
            plugs.push(PlugSpec::new(&hg, -z_plug_h, 0.0, &h_r));
            v_f = Frame::from_axes(
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [x_v, 0.0, hg.root_top()],
            );
            let r_fuse_v =
                fprof.r_max(x_v.clamp(0.0, length), (x_v + vg.c_root).clamp(0.0, length));
            let z_plug_v_cut = (r_fuse_v + 5.0).min(vg.span);
            z_plug_v = (r_fuse_v - hg.root_top()).max(0.0);
            plugs.push(PlugSpec::new(&vg, 0.0, z_plug_v_cut, &v_f));
        } else if has_tail {
            let vg = vtail.geom();
            let x_v = if let Some(pp) = pusher_prop {
                let dx_vt = vg
                    .c_root
                    .max(vg.span * vg.sweep_le_deg.to_radians().tan() + vg.c_tip);
                let x_aft_limit = (pp.center_mm[0] - (pp.min_clearance_mm + 5.0)).min(length);
                (x_aft_limit - dx_vt).max(x_wing_te + 10.0)
            } else {
                length - vg.c_root
            };
            let gam = p.gamma_v_deg.clamp(5.0, 85.0);
            let d = vg.root_half_thickness() * gam.to_radians().tan() + 0.05;
            let (s, c) = gam.to_radians().sin_cos();
            v_l = surface_frame(gam, [x_v, -d * c, d * s]);
            v_r = mirrored_placement(&v_l, 2);
            z_plug_vt = (fprof.r_max(x_v.clamp(0.0, length), (x_v + vg.c_root).clamp(0.0, length))
                + 5.0
                + d)
                .min(vg.span);
            plugs.push(PlugSpec::new(&vg, 0.0, z_plug_vt, &v_l));
            plugs.push(PlugSpec::new(&vg, -z_plug_vt, 0.0, &v_r));
        }

        let mut planned = Vec::new();
        if !multirotor {
            let eff_tail = if p.drone_type == DroneType::FlyingWing {
                TailKind::FlyingWing
            } else {
                p.tail_kind
            };
            let specs: Vec<ControlSurfaceSpec> = p
                .effective_control_surfaces()
                .into_iter()
                .filter(|s| s.validate().is_ok())
                .collect();
            let tip_margin = wall.max(2.0) + 3.0;

            let wing_st = wing.structure();
            let wing_min_z = (z_plug_w + 8.0).max(wing_st.root_rib_mm + 2.0);
            let wing_max_z = wg.span - tip_margin;

            let hg = tail_h.geom();
            let th_st = tail_h.structure();
            let th_min_z = (z_plug_h + 8.0).max(th_st.root_rib_mm + 2.0);
            let th_max_z = hg.span - tip_margin;

            let tv_g = tail_v.geom();
            let tv_st = tail_v.structure();
            let tv_min_z = (z_plug_v + 6.0).max(6.0).max(tv_st.root_rib_mm + 2.0);
            let tv_max_z = tv_g.span - tip_margin;

            let vt_g = vtail.geom();
            let vt_st = vtail.structure();
            let vt_min_z = (z_plug_vt + 8.0).max(vt_st.root_rib_mm + 2.0);
            let vt_max_z = vt_g.span - tip_margin;

            let mapping = [
                (
                    ControlSurfaceKind::Aileron,
                    PartId::Aileron,
                    "Aileron",
                    "Kanatcik",
                    true,
                ),
                (ControlSurfaceKind::Flap, PartId::Flap, "Flap", "Flap", true),
                (
                    ControlSurfaceKind::Elevon,
                    PartId::Elevon,
                    "Elevon",
                    "Elevon",
                    true,
                ),
                (
                    ControlSurfaceKind::Elevator,
                    PartId::Elevator,
                    "Elevator",
                    "Irtifa_Dumeni",
                    true,
                ),
                (
                    ControlSurfaceKind::Rudder,
                    PartId::Rudder,
                    "Rudder",
                    "Istikamet_Dumeni",
                    false,
                ),
                (
                    ControlSurfaceKind::Ruddervator,
                    PartId::Ruddervator,
                    "Ruddervator",
                    "Ruddervator",
                    true,
                ),
            ];

            for (kind, part_id, label_prefix, suffix, mirrored) in mapping {
                let active_for_cfg = match kind {
                    ControlSurfaceKind::Aileron | ControlSurfaceKind::Flap => true,
                    ControlSurfaceKind::Elevon => eff_tail == TailKind::FlyingWing,
                    ControlSurfaceKind::Elevator | ControlSurfaceKind::Rudder => {
                        eff_tail == TailKind::Conventional
                    }
                    ControlSurfaceKind::Ruddervator => eff_tail == TailKind::VTail,
                };
                if !active_for_cfg {
                    continue;
                }
                let matching: Vec<&ControlSurfaceSpec> =
                    specs.iter().filter(|s| s.kind == kind).collect();
                if matching.is_empty() {
                    continue;
                }

                let (pg, parent_profile, spar_x, spar_od, dih, tw, z_min_c, z_max_c, f_l, f_r) =
                    match kind {
                        ControlSurfaceKind::Aileron
                        | ControlSurfaceKind::Flap
                        | ControlSurfaceKind::Elevon => (
                            &wg,
                            profile_or_default(&wing.root_profile).pts,
                            wing.spar_x_frac,
                            wing.spar_od_mm,
                            wing.dihedral_deg,
                            wing.twist_deg,
                            wing_min_z,
                            wing_max_z,
                            wing_l,
                            wing_r,
                        ),
                        ControlSurfaceKind::Elevator => (
                            &hg,
                            profile_or_default(&tail_h.profile).pts,
                            tail_h.spar_x_frac,
                            tail_h.spar_od_mm,
                            0.0,
                            0.0,
                            th_min_z,
                            th_max_z,
                            h_l,
                            h_r,
                        ),
                        ControlSurfaceKind::Rudder => (
                            &tv_g,
                            profile_or_default(&tail_v.profile).pts,
                            tail_v.spar_x_frac,
                            tail_v.spar_od_mm,
                            0.0,
                            0.0,
                            tv_min_z,
                            tv_max_z,
                            v_f,
                            v_f,
                        ),
                        ControlSurfaceKind::Ruddervator => (
                            &vt_g,
                            profile_or_default(&vtail.profile).pts,
                            vtail.spar_x_frac,
                            vtail.spar_od_mm,
                            0.0,
                            0.0,
                            vt_min_z,
                            vt_max_z,
                            v_l,
                            v_r,
                        ),
                    };

                let (has_left, has_right, is_center) = if !mirrored {
                    (false, false, true)
                } else {
                    let hl = matching.iter().any(|s| {
                        matches!(
                            s.side,
                            ControlSurfaceSide::Left | ControlSurfaceSide::Center
                        )
                    });
                    let hr = matching.iter().any(|s| {
                        matches!(
                            s.side,
                            ControlSurfaceSide::Right | ControlSurfaceSide::Center
                        )
                    });
                    if !hl && !hr {
                        continue;
                    }
                    (hl, hr, false)
                };

                let span_start = matching
                    .iter()
                    .map(|s| s.span_start)
                    .fold(f64::INFINITY, f64::min)
                    .clamp(0.0, 1.0);
                let span_end = matching
                    .iter()
                    .map(|s| s.span_end)
                    .fold(f64::NEG_INFINITY, f64::max)
                    .clamp(0.0, 1.0);
                let chord_frac = matching[0].chord_frac.clamp(0.05, 0.55);
                let hinge_bevel_deg = if matching[0].hinge_bevel_deg.is_finite() {
                    matching[0].hinge_bevel_deg.clamp(20.0, 60.0)
                } else {
                    45.0
                };
                let z_a = (span_start * pg.span).max(z_min_c);
                let z_b = (span_end * pg.span).min(z_max_c);
                if !(z_a.is_finite() && z_b.is_finite() && z_b - z_a >= 25.0) {
                    continue;
                }

                let x_h = (1.0 - chord_frac).clamp(0.40, 0.90);
                let cutout = ControlCutoutSpec { z_a, z_b, x_h };
                let servo_pocket = compute_servo_pocket(pg, wall, spar_x, spar_od, dih, tw, cutout);
                let cad = ControlSurfaceCadParams {
                    name: format!("{pname}_{suffix}"),
                    surface_geom: pg.clone(),
                    parent_span_mm: pg.span,
                    z_a_mm: z_a,
                    z_b_mm: z_b,
                    gap_z_mm: 0.5,
                    chord_frac,
                    hinge_bevel_deg,
                    sweep_le_deg: pg.sweep_le_deg,
                    dihedral_deg: dih,
                    twist_deg: tw,
                    mirrored_pair: mirrored && has_right,
                    parent_profile,
                };
                match kind {
                    ControlSurfaceKind::Aileron
                    | ControlSurfaceKind::Flap
                    | ControlSurfaceKind::Elevon => {
                        wing.cutouts.push(cutout);
                        if let Some(sp) = servo_pocket {
                            wing.servo_pockets.push(sp);
                        }
                    }
                    ControlSurfaceKind::Elevator => {
                        tail_h.cutouts.push(cutout);
                        if let Some(sp) = servo_pocket {
                            tail_h.servo_pockets.push(sp);
                        }
                    }
                    ControlSurfaceKind::Rudder => {
                        tail_v.cutouts.push(cutout);
                        if let Some(sp) = servo_pocket {
                            tail_v.servo_pockets.push(sp);
                        }
                    }
                    ControlSurfaceKind::Ruddervator => {
                        vtail.cutouts.push(cutout);
                        if let Some(sp) = servo_pocket {
                            vtail.servo_pockets.push(sp);
                        }
                    }
                }
                planned.push(PlannedControl {
                    part_id,
                    label_prefix,
                    cad,
                    has_left,
                    has_right,
                    is_center,
                    frame_left: f_l,
                    frame_right: f_r,
                });
            }

            let finalize_channel = |g: &SurfaceGeom,
                                    spar_x: f64,
                                    dih: f64,
                                    tw: f64,
                                    cutouts: &[ControlCutoutSpec],
                                    pockets: &[ServoPocketSpec]|
             -> Option<CableChannelSpec> {
                let sp = pockets
                    .iter()
                    .max_by(|a, b| a.z_center.total_cmp(&b.z_center))?;
                let x_h = cutouts
                    .iter()
                    .find(|c| sp.z_center >= c.z_a - 1e-3 && sp.z_center <= c.z_b + 1e-3)
                    .map(|c| c.x_h)
                    .unwrap_or(0.75);
                compute_cable_channel(g, wall, spar_x, dih, tw, sp.z_center, x_h)
            };

            wing.cable_channel = finalize_channel(
                &wg,
                wing.spar_x_frac,
                wing.dihedral_deg,
                wing.twist_deg,
                &wing.cutouts,
                &wing.servo_pockets,
            );
            tail_h.cable_channel = finalize_channel(
                &hg,
                tail_h.spar_x_frac,
                0.0,
                0.0,
                &tail_h.cutouts,
                &tail_h.servo_pockets,
            );
            tail_v.cable_channel = finalize_channel(
                &tv_g,
                tail_v.spar_x_frac,
                0.0,
                0.0,
                &tail_v.cutouts,
                &tail_v.servo_pockets,
            );
            vtail.cable_channel = finalize_channel(
                &vt_g,
                vtail.spar_x_frac,
                0.0,
                0.0,
                &vtail.cutouts,
                &vtail.servo_pockets,
            );
        }

        Self {
            wing,
            tail_h,
            tail_v,
            vtail,
            winglet,
            motor_mount,
            length,
            radius,
            nose_r,
            tail_r,
            nose_ratio,
            tail_ratio,
            fprof,
            x_wle,
            wing_l,
            wing_r,
            pusher_prop,
            has_tail,
            conventional_tail,
            h_l,
            h_r,
            v_f,
            v_l,
            v_r,
            plugs,
            planned,
        }
    }
}

pub(crate) fn active_control_surfaces_for_project(p: &Project) -> Vec<PlannedControl> {
    if p.drone_type == DroneType::Multirotor {
        return Vec::new();
    }
    let w_out = crate::calc::geometry::wing(&WingIn {
        b: p.b,
        s: p.s,
        taper: p.taper,
        sweep_le_deg: p.sweep_le_deg,
    });
    let c_r = if w_out.c_r.is_finite() && w_out.c_r > 0.0 {
        w_out.c_r * 1000.0
    } else {
        200.0
    };
    let c_t = if w_out.c_t.is_finite() && w_out.c_t > 0.0 {
        w_out.c_t * 1000.0
    } else {
        120.0
    };
    SurfaceAssemblyContext::from_project(p, c_r, c_t).planned
}

impl Layout {
    pub fn new(p: &Project, m: &Model) -> Self {
        let pname = sanitize_ident(&p.name);
        let wall = wall_mm_from(p);
        let parts = available_parts(p);
        let has = |id: PartId| parts.contains(&id);
        let multirotor = p.drone_type == DroneType::Multirotor;
        let mut inst: Vec<Instance> = Vec::new();
        let push = |inst: &mut Vec<Instance>, label: &str, id: PartId, mirror: bool, f: Frame| {
            inst.push(Instance {
                label: label.to_string(),
                id,
                mirror,
                frame: f,
                parent: mate_parent(label, multirotor),
            });
        };

        let ctx = SurfaceAssemblyContext::from_project(p, m.wing.c_r * 1000.0, m.wing.c_t * 1000.0);
        let wing = ctx.wing;
        let wg = wing.geom();
        let spar_axis = wing.spar();
        let tail_h = ctx.tail_h;
        let tail_v = ctx.tail_v;
        let vtail = ctx.vtail;
        let winglet = ctx.winglet;
        let motor_mount = ctx.motor_mount;
        let mut lift_mount = motor_mount.clone();
        lift_mount.name = format!("{pname}_Kaldirma_Motor_Yuvasi");
        lift_mount.mount_type = "tractor".into();

        let length = ctx.length;
        let radius = ctx.radius;
        let nose_r = ctx.nose_r;
        let tail_r = ctx.tail_r;
        let nose_ratio = ctx.nose_ratio;
        let tail_ratio = ctx.tail_ratio;
        let fprof = ctx.fprof;
        let plugs = ctx.plugs;
        let fuse_frame = Frame::IDENTITY;

        let x_wle = ctx.x_wle;
        let wing_l = ctx.wing_l;
        let wing_r = ctx.wing_r;
        if !multirotor && has(PartId::Wing) {
            push(&mut inst, "Wing_L", PartId::Wing, false, wing_l);
            push(&mut inst, "Wing_R", PartId::Wing, true, wing_r);
        }

        // --- Kiriş borusu (her yarıda kök kaburgasından geçer)
        let spar = spar_axis.map(|a| TubeCadParams {
            name: format!("{pname}_Kanat_Kirisi"),
            od_mm: a.od,
            id_mm: a.id,
            length_mm: a.length,
        });
        if let (Some(a), true) = (spar_axis, has(PartId::WingSpar)) {
            let sl = wing_l.mul(&a.frame());
            push(&mut inst, "WingSpar_L", PartId::WingSpar, false, sl);
            push(
                &mut inst,
                "WingSpar_R",
                PartId::WingSpar,
                false,
                mirrored_placement(&sl, 1),
            );
        }

        let pusher = motor_mount.mount_type == "pusher";
        let pusher_prop = ctx.pusher_prop;

        if ctx.conventional_tail {
            if has(PartId::TailHorizontal) {
                push(&mut inst, "TailH_L", PartId::TailHorizontal, false, ctx.h_l);
                push(&mut inst, "TailH_R", PartId::TailHorizontal, true, ctx.h_r);
            }
            if has(PartId::TailVertical) {
                push(&mut inst, "TailV", PartId::TailVertical, false, ctx.v_f);
            }
        } else if ctx.has_tail && has(PartId::TailVTail) {
            push(&mut inst, "VTail_L", PartId::TailVTail, false, ctx.v_l);
            push(&mut inst, "VTail_R", PartId::TailVTail, true, ctx.v_r);
        }

        // --- Ayrık kontrol yüzeyleri (parent yüzeyin yerel çerçevesinde, gap_z = 0.5 mm)
        let mut control_surfaces = BTreeMap::new();
        for c in &ctx.planned {
            control_surfaces.insert(c.part_id, c.cad.clone());
            if !has(c.part_id) {
                continue;
            }
            if c.is_center {
                push(&mut inst, c.label_prefix, c.part_id, false, c.frame_left);
            } else {
                if c.has_left {
                    push(
                        &mut inst,
                        &format!("{}_L", c.label_prefix),
                        c.part_id,
                        false,
                        c.frame_left,
                    );
                }
                if c.has_right {
                    push(
                        &mut inst,
                        &format!("{}_R", c.label_prefix),
                        c.part_id,
                        true,
                        c.frame_right,
                    );
                }
            }
        }

        // --- Winglet: kanat ucu kesitine, dihedral + burulma açısına hizalı, yukarı doğru.
        if has(PartId::Winglet) {
            let wl = winglet.geom();
            let t_half = wl.root_half_thickness();
            let ts = wg.section_at(wg.span, wing.dihedral_deg, wing.twist_deg);
            let (sy, cy) = ts.yaw_rad.sin_cos();
            let tip = Frame::from_axes(
                [cy, sy, 0.0],
                [0.0, 0.0, -1.0],
                [-sy, cy, 0.0],
                [ts.base_x, ts.base_y, wg.span + t_half],
            );
            let wl_l = wing_l.mul(&tip);
            push(&mut inst, "Winglet_L", PartId::Winglet, false, wl_l);
            push(
                &mut inst,
                "Winglet_R",
                PartId::Winglet,
                true,
                mirrored_placement(&wl_l, 2),
            );
        }

        // --- Motor yuvası: arka yüzü firewall'a (burun yüzü; itici ise kuyruk yüzü).
        if has(PartId::MotorMount) {
            let fw = if pusher {
                Frame::from_axes(
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    [length, 0.0, 0.0],
                )
            } else {
                Frame::from_axes(
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, -1.0],
                    [-1.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0],
                )
            };
            push(
                &mut inst,
                "MotorMount",
                PartId::MotorMount,
                false,
                mate(&fuse_frame, &fw, &Frame::IDENTITY),
            );
        }

        // --- İniş takımı bacağı
        let leg = LandingLegCadParams::from_project(p);
        let tab_y = leg.tab_w_mm / 2.0 + 0.5;
        let mut pad = None;
        if has(PartId::LandingGear) {
            if multirotor {
                // Merkez plakanın alt yüzüne (z = 0)
                let a = Frame::rot_z(180.0, [0.0, -tab_y, 0.0]);
                push(&mut inst, "LandingGear_L", PartId::LandingGear, false, a);
                push(
                    &mut inst,
                    "LandingGear_R",
                    PartId::LandingGear,
                    false,
                    mirrored_placement(&a, 0),
                );
            } else {
                // Gövde altında, kanat hücum kenarı istasyonunda çoklu istasyonlu karın konturu düzleşmesi.
                let x_g = x_wle;
                let x0 = (x_g - leg.tab_l_mm / 2.0 - 3.0).clamp(0.0, length);
                let x1 = (x_g + leg.tab_l_mm / 2.0 + 3.0).clamp(0.0, length);
                let w_need = leg.tab_w_mm + 0.5 + 1.5;
                let r_min = fprof.r_min(x0, x1);
                let mut z_bot_max = f64::NEG_INFINITY;
                let mut z_hull_min_at_pad = f64::INFINITY;
                let mut all_hull_hits = x1 > x0;
                for k in 0..=8 {
                    let x = x0 + (x1 - x0) * (k as f64) / 8.0;
                    let frac = (x / length).clamp(0.0, 1.0);
                    let blend = fuselage_cabin_blend(frac, nose_ratio, tail_ratio);
                    let r_at = fprof.r_at(x);
                    if let Some(zb0) = fuselage_hull_z_at(r_at, blend, 0.0) {
                        z_hull_min_at_pad = z_hull_min_at_pad.min(zb0);
                    }
                    if let Some(zb) = fuselage_hull_z_at(r_at, blend, w_need) {
                        z_bot_max = z_bot_max.max(zb);
                    } else {
                        all_hull_hits = false;
                    }
                }
                if all_hull_hits && z_bot_max.is_finite() && r_min > w_need + wall + 2.0 {
                    let z_pad = z_bot_max + 1.5;
                    if z_pad < -(wall + 2.0) && z_pad > z_hull_min_at_pad {
                        pad = Some(GearPad { x0, x1, z: z_pad });
                        let a = Frame::rot_z(180.0, [x_g, -tab_y, z_pad]);
                        push(&mut inst, "LandingGear_L", PartId::LandingGear, false, a);
                        push(
                            &mut inst,
                            "LandingGear_R",
                            PartId::LandingGear,
                            false,
                            mirrored_placement(&a, 0),
                        );
                    }
                }
            }
        }

        // --- VTOL: bom-kanat kelepçesi, bom ve kaldırma motoru yuvaları
        let boom_od = {
            let d = p.mr_arm_d_o * 1000.0;
            if d.is_finite() && d >= 6.0 { d } else { 16.0 }
        };
        let boom_id = {
            let d = p.mr_arm_d_i * 1000.0;
            if d.is_finite() && d > 0.0 && d < boom_od {
                d
            } else {
                0.8 * boom_od
            }
        };
        let mut clamp = ClampCadParams {
            name: format!("{pname}_Bom_Kanat_Kelepce"),
            bore_mm: boom_od,
            wall_mm: 3.0,
            width_mm: 24.0,
            pillar_top_mm: boom_od,
            slit_mm: 1.0,
            saddle: None,
        };
        let mut boom = TubeCadParams {
            name: format!("{pname}_VTOL_Bomu"),
            od_mm: boom_od,
            id_mm: boom_id,
            length_mm: 500.0,
        };
        if p.drone_type == DroneType::VtolQuadplane {
            let ro = clamp.bore_mm / 2.0 + clamp.wall_mm;
            let d_prop = (p.mr_d_prop * 1000.0).max(50.0);
            let y_b = (radius + d_prop / 2.0 + 15.0).min(0.6 * wg.span);
            let c_b = wg.chord_at(y_b);
            let x_s_local =
                wg.point_with_attitude(y_b, 0.25, 0.0, wing.dihedral_deg, wing.twist_deg)[0];
            let x_s = x_wle + x_s_local;
            let [min_lo, max_lo, min_up] = surface_bounds(
                &wg,
                x_s_local,
                clamp.width_mm / 2.0,
                y_b - ro - 1.0,
                y_b + ro + 1.0,
                wing.dihedral_deg,
                wing.twist_deg,
            );
            let z_b = min_lo - 2.0 - ro;
            clamp.pillar_top_mm = 0.5 * (max_lo + min_up) - z_b;
            let c_frame = Frame::translation([x_s, -y_b, z_b]);
            clamp.saddle = Some(
                PlugSpec::new(
                    &wg,
                    y_b - ro - 1.0,
                    y_b + ro + 1.0,
                    &c_frame.inverse().mul(&wing_l),
                )
                .with_attitude(wing.dihedral_deg, wing.twist_deg),
            );
            // Motorlar: köşegen = çerçeve boyu; ön/arka motor yuvaları kanadın önünde/arkasında.
            let plate = lift_mount.plate_size_mm;
            let diag = p.mr_frame_size * 1000.0;
            let l_diag = if diag > 2.1 * y_b {
                (diag * diag - 4.0 * y_b * y_b).sqrt()
            } else {
                0.0
            };
            let l_m = l_diag.max(d_prop + 30.0).max(1.5 * c_b + plate + 20.0);
            boom.length_mm = l_m + plate;
            if has(PartId::BoomWingClamp) {
                push(
                    &mut inst,
                    "BoomClamp_L",
                    PartId::BoomWingClamp,
                    false,
                    c_frame,
                );
                push(
                    &mut inst,
                    "BoomClamp_R",
                    PartId::BoomWingClamp,
                    true,
                    mirrored_placement(&c_frame, 1),
                );
            }
            let bore = Frame::from_axes(
                [0.0, 0.0, 1.0],
                [0.0, -1.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
            );
            let station = Frame::translation([0.0, 0.0, l_m / 2.0 + plate / 2.0]);
            let boom_l = mate(&c_frame, &bore, &station);
            if has(PartId::VtolBoom) {
                push(&mut inst, "Boom_L", PartId::VtolBoom, false, boom_l);
                push(
                    &mut inst,
                    "Boom_R",
                    PartId::VtolBoom,
                    false,
                    mirrored_placement(&boom_l, 1),
                );
            }
            if has(PartId::LiftMotorMount) {
                for (k, s) in [plate / 2.0, boom.length_mm - plate / 2.0]
                    .into_iter()
                    .enumerate()
                {
                    let top = Frame::from_axes(
                        [0.0, 0.0, 1.0],
                        [0.0, -1.0, 0.0],
                        [1.0, 0.0, 0.0],
                        [boom.od_mm / 2.0, 0.0, s],
                    );
                    let ml = mate(&boom_l, &top, &Frame::IDENTITY);
                    let tag = if k == 0 { "F" } else { "A" };
                    push(
                        &mut inst,
                        &format!("LiftMount_L{tag}"),
                        PartId::LiftMotorMount,
                        false,
                        ml,
                    );
                    push(
                        &mut inst,
                        &format!("LiftMount_R{tag}"),
                        PartId::LiftMotorMount,
                        false,
                        mirrored_placement(&ml, 1),
                    );
                }
            }
        }

        // --- Multirotor: çift plaka + açıortay dikmeleri + motor desenine ölçekli kol ve yuva
        let n = p.mr_arm_count.max(1);
        let angles = mr_arm_angles(p.mr_layout, n);
        let pattern = if p.mr_d_prop <= 0.15 {
            16.0
        } else if p.mr_d_prop <= 0.25 {
            19.0
        } else {
            25.0
        };
        let arm_w = match pattern as i32 {
            16 => 24.0,
            19 => 28.0,
            _ => 34.0,
        };
        let mut mr_mount = motor_mount.clone();
        mr_mount.name = format!("{pname}_MR_Motor_Yuvasi");
        mr_mount.mount_type = "tractor".into();
        mr_mount.motor_bolt_pattern_mm = pattern;
        mr_mount.plate_size_mm = arm_w;
        mr_mount.firewall_bolt_spacing_mm = (arm_w - 8.0).clamp(14.0, 26.0);
        mr_mount.shaft_hole_dia_mm = if pattern >= 25.0 { 8.0 } else { 6.0 };
        mr_mount.bolt_phase_deg = 45.0;

        let min_gap = if angles.len() > 1 {
            let mut a = angles.clone();
            a.sort_by(f64::total_cmp);
            let mut g = 360.0 - (a[a.len() - 1] - a[0]);
            for w in a.windows(2) {
                g = g.min(w[1] - w[0]);
            }
            g
        } else {
            360.0
        };
        let half_gap = (min_gap / 2.0).clamp(5.0, 90.0);
        let r_root = if half_gap >= 89.9 {
            2.0
        } else {
            (arm_w / 2.0) / half_gap.to_radians().tan() + 2.0
        };
        let plate_t = 2.5;
        let top_plate_t = 2.0;
        let plate_r = (p.mr_r_plate * 1000.0)
            .clamp(25.0, 150.0)
            .max(r_root + 16.0)
            .max(36.0);
        let arm_len = (p.mr_frame_size * 500.0 - r_root + arm_w / 2.0).max(60.0);
        let arm_t = 4.0;
        let ch_bolt = 3.0;
        let ch_x0 = if plate_r - 2.5 - ch_bolt / 2.0 >= 26.5 {
            (26.5 - r_root).max(7.5)
        } else {
            7.5
        };
        let mut ch_s = (plate_r - 2.5 - ch_bolt / 2.0 - r_root - ch_x0).min(16.0);
        if ch_s < 4.0 {
            ch_s = 0.0;
        }

        let standoff_angles: Vec<f64> = {
            let mut sorted = mr_arm_angles(p.mr_layout, p.mr_arm_count.max(3));
            sorted.sort_by(f64::total_cmp);
            let m_st = sorted.len();
            (0..m_st)
                .map(|k| {
                    let a0 = sorted[k];
                    let a1 = if k + 1 < m_st {
                        sorted[k + 1]
                    } else {
                        sorted[0] + 360.0
                    };
                    let mid = 0.5 * (a0 + a1);
                    if mid >= 360.0 { mid - 360.0 } else { mid }
                })
                .collect()
        };
        let standoff_r = (plate_r - 5.5).max(26.5).min(plate_r - 3.5);
        let standoff_len = 26.0;

        let mr_arm = MultirotorArmCadParams {
            name: format!("{pname}_Kol"),
            arm_length_mm: arm_len,
            width_mm: arm_w,
            thickness_mm: arm_t,
            motor_mount_pattern_mm: pattern,
            motor_bolt_dia_mm: 3.0,
            motor_shaft_dia_mm: 6.0,
            chassis_bolt_dia_mm: ch_bolt,
            chassis_hole_x0_mm: ch_x0,
            chassis_bolt_spacing_mm: ch_s,
            cable_channel_w_mm: 8.0,
        };
        let mr_plate = MultirotorPlateCadParams {
            name: format!("{pname}_Merkez_Plaka"),
            layout: p.mr_layout,
            arm_count: n,
            plate_radius_mm: plate_r,
            thickness_mm: plate_t,
            arm_width_mm: arm_w,
            chassis_bolt_dia_mm: ch_bolt,
            fc_mount_pattern_mm: 30.5,
            fc_20_pattern_mm: 20.0,
            center_hole_dia_mm: 16.0,
            arm_hole_r_mm: [r_root + ch_x0, r_root + ch_x0 + ch_s],
            standoff_r_mm: standoff_r,
            standoff_angles_deg: standoff_angles.clone(),
            is_top_plate: false,
        };
        let mr_plate_top = MultirotorPlateCadParams {
            name: format!("{pname}_Ust_Plaka"),
            thickness_mm: top_plate_t,
            is_top_plate: true,
            ..mr_plate.clone()
        };
        let mr_standoff = TubeCadParams {
            name: format!("{pname}_Dikme"),
            od_mm: 6.0,
            id_mm: 3.2,
            length_mm: standoff_len,
        };
        if multirotor {
            if has(PartId::MrPlate) {
                push(
                    &mut inst,
                    "MrPlate",
                    PartId::MrPlate,
                    false,
                    Frame::IDENTITY,
                );
            }
            for (k, ang) in angles.iter().enumerate() {
                let rad = ang.to_radians();
                let a = Frame::rot_z(*ang, [r_root * rad.cos(), r_root * rad.sin(), plate_t]);
                let arm = mate(&Frame::IDENTITY, &a, &Frame::IDENTITY);
                if has(PartId::MrArm) {
                    push(&mut inst, &format!("MrArm_{k}"), PartId::MrArm, false, arm);
                }
                if has(PartId::MrMotorMount) {
                    let pad = Frame::translation([arm_len - arm_w / 2.0, 0.0, arm_t]);
                    push(
                        &mut inst,
                        &format!("MrMotorMount_{k}"),
                        PartId::MrMotorMount,
                        false,
                        mate(&arm, &pad, &Frame::IDENTITY),
                    );
                }
            }
            if has(PartId::MrStandoff) {
                for (k, ang) in standoff_angles.iter().enumerate() {
                    let rad = ang.to_radians();
                    let sf = Frame::translation([
                        standoff_r * rad.cos(),
                        standoff_r * rad.sin(),
                        plate_t,
                    ]);
                    push(
                        &mut inst,
                        &format!("MrStandoff_{k}"),
                        PartId::MrStandoff,
                        false,
                        sf,
                    );
                }
            }
            if has(PartId::MrPlateTop) {
                push(
                    &mut inst,
                    "MrPlateTop",
                    PartId::MrPlateTop,
                    false,
                    Frame::translation([0.0, 0.0, plate_t + standoff_len]),
                );
            }
        }

        // --- Ön-orta üst güverte kanopi bakım kapağı (arka kabin Zmax == radius korunur)
        let canopy_hatch = if !multirotor {
            let hx0 = (0.14 * length).max(wall + 8.0);
            let hx1 = (x_wle - 8.0).min(0.48 * length);
            if hx1 - hx0 >= 30.0 {
                let r_min_hatch = fprof.r_min(hx0, hx1);
                let hw_cap = 0.50 * radius;
                let half_width = if hw_cap >= 8.0 {
                    (0.45 * r_min_hatch).clamp(8.0, hw_cap)
                } else {
                    (0.45 * r_min_hatch).min(hw_cap)
                };
                let z_floor = (0.55 * radius).min(0.75 * r_min_hatch);
                let corner_r = (0.25 * half_width).min(6.0);
                let mut wing_top_in_hatch = f64::NEG_INFINITY;
                let z_chk_max = half_width.min(wg.span);
                for j in 0..=8 {
                    let z = z_chk_max * (j as f64) / 8.0;
                    for i in 0..=10 {
                        let f = (i as f64) / 10.0;
                        let pt = wg.point_with_attitude(
                            z,
                            f,
                            wg.profile.yu(f),
                            wing.dihedral_deg,
                            wing.twist_deg,
                        );
                        let pw = wing_l.apply(pt);
                        if pw[0] >= hx0 - 2.0
                            && pw[0] <= hx1 + 2.0
                            && pw[1].abs() <= half_width + 2.0
                        {
                            wing_top_in_hatch = wing_top_in_hatch.max(pw[2]);
                        }
                    }
                }
                if half_width >= 8.0
                    && r_min_hatch > half_width + wall + 2.0
                    && z_floor > wing_top_in_hatch + wall + 2.0
                {
                    Some(CanopyHatch {
                        x0: hx0,
                        x1: hx1,
                        half_width,
                        z_floor,
                        corner_r,
                    })
                } else {
                    None
                }
            } else {
                None
            }
        } else {
            None
        };

        let fuselage = FuselageCadParams {
            name: format!("{pname}_Govde"),
            length_mm: length,
            max_diameter_mm: 2.0 * radius,
            nose_r_mm: nose_r,
            tail_r_mm: tail_r,
            nose_ratio,
            tail_ratio,
            wall_mm: wall,
            plugs,
            pad,
            canopy_hatch,
        };
        if has(PartId::Fuselage) {
            inst.insert(
                0,
                Instance {
                    label: "Fuselage".into(),
                    id: PartId::Fuselage,
                    mirror: false,
                    frame: fuse_frame,
                    parent: None,
                },
            );
        }

        Layout {
            wing,
            tail_h,
            tail_v,
            vtail,
            winglet,
            fuselage,
            motor_mount,
            lift_mount,
            mr_mount,
            spar,
            boom,
            clamp,
            leg,
            mr_arm,
            mr_plate,
            mr_plate_top,
            mr_standoff,
            control_surfaces,
            pusher_prop,
            instances: inst,
        }
    }

    /// İtici pervane diskinin kuyruk, bom ve gövdeye olan en küçük 3B mesafelerini hesaplar.
    pub fn check_pusher_clearance(&self, p: &Project) -> Option<PusherClearance> {
        let pp = self.pusher_prop?;
        let c = pp.center_mm;
        let r = pp.radius_mm;

        let mut min_tail: Option<f64> = None;
        let mut wing_tail_overlap = false;
        let wing_te_x = self
            .instances
            .iter()
            .find(|i| i.id == PartId::Wing && !i.mirror)
            .map(|w| w.frame.t[0] + self.wing.root_chord_mm);

        for inst in &self.instances {
            let params = match inst.id {
                PartId::TailHorizontal if !inst.mirror => Some(&self.tail_h),
                PartId::TailVertical => Some(&self.tail_v),
                PartId::TailVTail if !inst.mirror => Some(&self.vtail),
                PartId::Winglet if !inst.mirror => Some(&self.winglet),
                _ => None,
            };
            if let Some(tp) = params {
                let g = tp.geom();
                let mut d = surface_disc_clearance(&g, &inst.frame, c, r);
                if inst.id != PartId::Winglet {
                    let dx_max = g
                        .c_root
                        .max(g.span * g.sweep_le_deg.to_radians().tan() + g.c_tip);
                    let tail_aft_x = inst.frame.t[0] + dx_max;
                    if tail_aft_x > c[0] - pp.min_clearance_mm + 1e-6 {
                        d = d.min((c[0] - tail_aft_x).max(0.0));
                    }
                    if let Some(w_te) = wing_te_x {
                        if inst.frame.t[0] < w_te - 1e-6 {
                            wing_tail_overlap = true;
                        }
                    }
                }
                min_tail = Some(min_tail.map_or(d, |m| m.min(d)));
            }
        }

        let mut min_boom: Option<f64> = None;
        let boom_r = self.boom.od_mm * 0.5;
        for inst in self.instances.iter().filter(|i| i.id == PartId::VtolBoom) {
            for j in 0..=24 {
                let s = self.boom.length_mm * (j as f64) / 24.0;
                let pt = inst.frame.apply([0.0, 0.0, s]);
                let d = (dist_point_to_x_disc(pt, c, r) - boom_r).max(0.0);
                min_boom = Some(min_boom.map_or(d, |m| m.min(d)));
            }
        }
        let r_lift = if p.mr_d_prop.is_finite() && p.mr_d_prop > 0.02 {
            p.mr_d_prop * 500.0
        } else {
            125.0
        };
        for inst in self
            .instances
            .iter()
            .filter(|i| i.id == PartId::LiftMotorMount)
        {
            let z_lift = inst.frame.t[2] + 30.0;
            for ir in 1..=6 {
                let rr = r_lift * (ir as f64) / 6.0;
                for ia in 0..24 {
                    let ang = std::f64::consts::TAU * (ia as f64) / 24.0;
                    let pt = [
                        inst.frame.t[0] + rr * ang.cos(),
                        inst.frame.t[1] + rr * ang.sin(),
                        z_lift,
                    ];
                    let d = dist_point_to_x_disc(pt, c, r);
                    min_boom = Some(min_boom.map_or(d, |m| m.min(d)));
                }
            }
        }

        let fuselage_clearance_mm = if self.fuselage.length_mm > 0.0 {
            let gap = if c[0] >= self.fuselage.length_mm {
                c[0] - self.fuselage.length_mm
            } else if c[0] <= 0.0 {
                -c[0]
            } else {
                0.0
            };
            Some(gap)
        } else {
            None
        };

        Some(PusherClearance {
            min_clearance_mm: pp.min_clearance_mm,
            tail_clearance_mm: min_tail,
            boom_clearance_mm: min_boom,
            fuselage_clearance_mm,
            wing_tail_overlap,
        })
    }
}

/// 3B noktanın X-normal pervane diskine en küçük Öklid uzaklığı [mm].
pub(crate) fn dist_point_to_x_disc(pt: [f64; 3], center: [f64; 3], radius: f64) -> f64 {
    let dx = (pt[0] - center[0]).abs();
    let rho = (pt[1] - center[1]).hypot(pt[2] - center[2]);
    let dr = (rho - radius).max(0.0);
    dx.hypot(dr)
}

fn surface_disc_clearance(g: &SurfaceGeom, frame: &Frame, center: [f64; 3], radius: f64) -> f64 {
    let mut best = f64::INFINITY;
    let ns = 16;
    let nc = 20;
    for j in 0..=ns {
        let z = g.span * (j as f64) / (ns as f64);
        let c = g.chord_at(z);
        let le_x = g.le_x_at(z);
        let mut prev_u: Option<([f64; 3], [f64; 3])> = None;
        for i in 0..=nc {
            let f = (i as f64) / (nc as f64);
            let x_loc = le_x + f * c;
            let pt_u = frame.apply([x_loc, g.profile.yu(f) * c, z]);
            let pt_l = frame.apply([x_loc, g.profile.yl(f) * c, z]);
            best = best
                .min(dist_point_to_x_disc(pt_u, center, radius))
                .min(dist_point_to_x_disc(pt_l, center, radius));
            if let Some((pu, pl)) = prev_u {
                for (a, b) in [(pu, pt_u), (pl, pt_l)] {
                    let dx = b[0] - a[0];
                    if (a[0] - center[0]) * (b[0] - center[0]) <= 0.0 && dx.abs() > 1e-12 {
                        let t = ((center[0] - a[0]) / dx).clamp(0.0, 1.0);
                        let p_cross = [
                            center[0],
                            a[1] + t * (b[1] - a[1]),
                            a[2] + t * (b[2] - a[2]),
                        ];
                        best = best.min(dist_point_to_x_disc(p_cross, center, radius));
                    }
                }
            }
            prev_u = Some((pt_u, pt_l));
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};

    fn lay(file: &str) -> (Project, Layout) {
        let p = crate::project::load_example(file).unwrap();
        let m = evaluate(&p, &Library::embedded());
        let l = Layout::new(&p, &m);
        (p, l)
    }

    #[test]
    fn every_available_part_has_instances_with_proper_frames() {
        for f in [
            "fixed_wing_2kg_1600mm.json",
            "flying_wing_1200mm.json",
            "hexa_550_x.json",
            "quad_250_x.json",
            "quad_275_x.json",
            "vtol_quadplane.json",
        ] {
            let (p, l) = lay(f);
            for id in available_parts(&p) {
                let n = l.instances.iter().filter(|i| i.id == id).count();
                assert_eq!(
                    n as u32,
                    crate::cad::outputs::part_quantity(id, &p),
                    "{f}: {id:?}"
                );
            }
            for i in &l.instances {
                assert!(i.frame.is_finite(), "{f}: {}", i.label);
                assert!((i.frame.det() - 1.0).abs() < 1e-9, "{f}: {}", i.label);
            }
            // Her kopyanın ebeveyni (kök hariç) montajda var.
            for i in &l.instances {
                if let Some(par) = &i.parent {
                    assert!(
                        l.instances.iter().any(|j| &j.label == par),
                        "{f}: {} -> {par}",
                        i.label
                    );
                }
            }
            let mut labels: Vec<_> = l.instances.iter().map(|i| i.label.clone()).collect();
            labels.sort();
            labels.dedup();
            assert_eq!(labels.len(), l.instances.len(), "{f}: etiketler benzersiz");
        }
    }

    #[test]
    fn wing_root_sits_in_fuselage_slot_and_follows_parameters() {
        let (mut p, l) = lay("fixed_wing_2kg_1600mm.json");
        let w = l.instances.iter().find(|i| i.label == "Wing_L").unwrap();
        // Kök hücum kenarı x_root_le'de, gövde ekseninde.
        assert!((w.frame.t[0] - p.x_root_le * 1000.0).abs() < 1e-9);
        assert!(w.frame.t[1].abs() < 1e-9 && w.frame.t[2].abs() < 1e-9);
        // Gövdede bu kanadın yuvası var (aynı çerçeve).
        assert!(
            l.fuselage
                .plugs
                .iter()
                .any(|pl| pl.m == w.frame.matrix16() && pl.z0 == 0.0)
        );
        // Parametre değişince yerleşim de değişir.
        p.x_root_le += 0.05;
        p.l_fuse += 0.1;
        let m = evaluate(&p, &Library::embedded());
        let l2 = Layout::new(&p, &m);
        let w2 = l2.instances.iter().find(|i| i.label == "Wing_L").unwrap();
        assert!((w2.frame.t[0] - p.x_root_le * 1000.0).abs() < 1e-9);
        let th = l2.instances.iter().find(|i| i.label == "TailH_L").unwrap();
        assert!((th.frame.t[0] + l2.tail_h.root_chord_mm - p.l_fuse * 1000.0).abs() < 1e-9);
    }

    #[test]
    fn right_copies_mirror_left() {
        let (_, l) = lay("vtol_quadplane.json");
        let get = |s: &str| l.instances.iter().find(|i| i.label == s).unwrap().frame;
        for (a, b) in [
            ("Boom_L", "Boom_R"),
            ("BoomClamp_L", "BoomClamp_R"),
            ("LiftMount_LF", "LiftMount_RF"),
        ] {
            let (fa, fb) = (get(a), get(b));
            assert!((fa.t[0] - fb.t[0]).abs() < 1e-9);
            assert!((fa.t[1] + fb.t[1]).abs() < 1e-9);
            assert!((fa.t[2] - fb.t[2]).abs() < 1e-9);
        }
        // Kaldırma motoru yuvası bomun üstünde (teğet).
        let boom = get("Boom_L");
        let lm = get("LiftMount_LF");
        assert!((lm.t[2] - (boom.t[2] + l.boom.od_mm / 2.0)).abs() < 1e-9);
    }

    #[test]
    fn mr_plate_holes_match_arm_holes() {
        let (_, l) = lay("hexa_550_x.json");
        let a = &l.mr_arm;
        let first = l.instances.iter().find(|i| i.label == "MrArm_0").unwrap();
        let r_root = (first.frame.t[0].powi(2) + first.frame.t[1].powi(2)).sqrt();
        assert!((l.mr_plate.arm_hole_r_mm[0] - (r_root + a.chassis_hole_x0_mm)).abs() < 1e-9);
        assert!(l.mr_plate.arm_hole_r_mm[1] < l.mr_plate.plate_radius_mm);
        // Motor tablası çerçeve yarıçapında.
        let mm = l
            .instances
            .iter()
            .find(|i| i.label == "MrMotorMount_0")
            .unwrap();
        let r = (mm.frame.t[0].powi(2) + mm.frame.t[1].powi(2)).sqrt();
        assert!((r - 275.0).abs() < 1e-6, "{r}");
    }

    #[test]
    fn mr_arm_and_plate_hole_coordinates_match_in_assembly() {
        for file in ["quad_250_x.json", "hexa_550_x.json"] {
            let (_, l) = lay(file);
            let plate_inst = l
                .instances
                .iter()
                .find(|i| i.id == PartId::MrPlate)
                .unwrap();
            let plate_holes = l.mr_plate.hole_layout();
            let plate_global: Vec<[f64; 2]> = plate_holes
                .arm_bolts
                .iter()
                .map(|&[x, y]| {
                    let g = plate_inst.frame.apply([x, y, 0.0]);
                    [g[0], g[1]]
                })
                .collect();
            let arm_holes = l.mr_arm.hole_layout();
            let arm_insts: Vec<_> = l
                .instances
                .iter()
                .filter(|i| i.id == PartId::MrArm)
                .collect();
            assert_eq!(
                arm_insts.len() * arm_holes.chassis_bolts.len(),
                plate_global.len(),
                "{file}"
            );
            for arm_inst in arm_insts {
                for &[lx, ly] in &arm_holes.chassis_bolts {
                    let g = arm_inst.frame.apply([lx, ly, 0.0]);
                    let min_d = plate_global
                        .iter()
                        .map(|&[px, py]| (g[0] - px).hypot(g[1] - py))
                        .fold(f64::INFINITY, f64::min);
                    assert!(min_d < 1e-9, "{file} {}: dist={min_d}", arm_inst.label);
                }
            }
            // Motor mount bolts align coaxially (45 deg phase) with arm motor bolts in assembly.
            assert!((l.mr_mount.bolt_phase_deg - 45.0).abs() < 1e-9, "{file}");
            assert!((l.motor_mount.bolt_phase_deg - 0.0).abs() < 1e-9, "{file}");
            let mount_holes = l.mr_mount.hole_layout();
            assert_eq!(arm_holes.motor_bolts.len(), 4);
            assert_eq!(mount_holes.motor_bolts.len(), 4);
            for (k, arm_inst) in l
                .instances
                .iter()
                .filter(|i| i.id == PartId::MrArm)
                .enumerate()
            {
                let mount_inst = l
                    .instances
                    .iter()
                    .find(|i| i.label == format!("MrMotorMount_{k}"))
                    .unwrap();
                for (&[ax, ay], &[mx, my]) in
                    arm_holes.motor_bolts.iter().zip(&mount_holes.motor_bolts)
                {
                    let ag = arm_inst.frame.apply([ax, ay, 0.0]);
                    let mg = mount_inst.frame.apply([mx, my, 0.0]);
                    let d = (ag[0] - mg[0]).hypot(ag[1] - mg[1]);
                    assert!(
                        d < 1e-9,
                        "{file} arm {k}: arm={ag:?} vs mount={mg:?} (dist={d})"
                    );
                }
            }
        }
    }

    #[test]
    fn vtol_pusher_prop_clears_tail_booms_and_fuselage_for_all_tail_kinds() {
        let mut p = crate::project::load_example("vtol_quadplane.json").unwrap();
        for kind in TailKind::ALL {
            p.tail_kind = kind;
            let m = evaluate(&p, &Library::embedded());
            let l = Layout::new(&p, &m);
            assert_eq!(l.motor_mount.mount_type, "pusher", "{kind:?}");
            let clr = l.check_pusher_clearance(&p).expect("pusher prop");
            assert!(clr.is_ok(), "{kind:?}: {clr:?}");
            assert!(
                clr.tail_clearance_mm.unwrap() >= clr.min_clearance_mm,
                "{kind:?}: {clr:?}"
            );
            assert!(
                clr.boom_clearance_mm.unwrap() >= clr.min_clearance_mm,
                "{kind:?}: {clr:?}"
            );
            assert!(
                clr.fuselage_clearance_mm.unwrap() >= clr.min_clearance_mm,
                "{kind:?}: {clr:?}"
            );
        }

        // Large pusher propeller still clears tail & fuselage when fuselage has room.
        p.tail_kind = TailKind::Conventional;
        p.d_prop = 0.70;
        let m = evaluate(&p, &Library::embedded());
        let l = Layout::new(&p, &m);
        let clr = l.check_pusher_clearance(&p).unwrap();
        assert!(clr.tail_ok() && clr.fuselage_ok(), "{clr:?}");

        // Impossible fuselage length triggers collision detection.
        p.l_fuse = 0.40;
        p.d_prop = 0.254;
        let m = evaluate(&p, &Library::embedded());
        let l = Layout::new(&p, &m);
        let clr = l.check_pusher_clearance(&p).unwrap();
        assert!(!clr.tail_ok(), "{clr:?}");
    }

    #[test]
    fn control_surfaces_cutouts_false_spar_servo_and_cable_are_consistent() {
        let (_p, l) = lay("fixed_wing_2kg_1600mm.json");
        assert!((l.wing.dihedral_deg - 3.0).abs() < 1e-9);
        assert!((l.wing.twist_deg - (-2.0)).abs() < 1e-9);
        assert!(l.control_surface(PartId::Aileron).is_some());
        assert!(l.control_surface(PartId::Elevator).is_some());
        assert!(l.control_surface(PartId::Rudder).is_some());
        assert!(!l.wing.cutouts.is_empty());
        let wst = l.wing.structure();
        assert!(wst.max_inner_x_frac.is_some());
        let min_xh = l
            .wing
            .cutouts
            .iter()
            .map(|c| c.x_h)
            .fold(f64::INFINITY, f64::min);
        assert!(wst.max_inner_x_frac.unwrap() < min_xh);
        assert!(!l.wing.servo_pockets.is_empty());
        let sp = &l.wing.servo_pockets[0];
        assert!((sp.len_x - 23.0).abs() < 1e-6);
        assert!((sp.width_z - 12.0).abs() < 1e-6);
        assert!(l.wing.cable_channel.is_some());

        let (mut p_fw, l_fw) = lay("flying_wing_1200mm.json");
        assert!((l_fw.wing.dihedral_deg - 2.0).abs() < 1e-9);
        assert!((l_fw.wing.twist_deg - (-3.0)).abs() < 1e-9);
        assert!(l_fw.control_surface(PartId::Elevon).is_some());
        // Short pod with wing covering forward deck omits canopy hatch
        p_fw.l_fuse = 0.45;
        p_fw.x_root_le = 0.08;
        let m_short = evaluate(&p_fw, &Library::embedded());
        let l_short = Layout::new(&p_fw, &m_short);
        assert!(l_short.fuselage.canopy_hatch.is_none());
    }

    #[test]
    fn canopy_hatch_vtol_clamp_and_multirotor_dual_stack_invariants() {
        let (_, l_fw) = lay("fixed_wing_2kg_1600mm.json");
        let hatch = l_fw.fuselage.canopy_hatch.expect("fixed wing canopy hatch");
        assert!(hatch.x1 - hatch.x0 >= 30.0);
        assert!(hatch.half_width >= 8.0);
        assert!(hatch.z_floor > 0.0);

        let (_, l_vtol) = lay("vtol_quadplane.json");
        let clamp = l_vtol
            .instances
            .iter()
            .find(|i| i.label == "BoomClamp_L")
            .unwrap();
        let wing = l_vtol
            .instances
            .iter()
            .find(|i| i.label == "Wing_L")
            .unwrap();
        let y_b = clamp.frame.t[1].abs();
        let wg = l_vtol.wing.geom();
        let q_lo = wing.frame.apply(wg.point_with_attitude(
            y_b,
            0.25,
            wg.profile.yl(0.25),
            l_vtol.wing.dihedral_deg,
            l_vtol.wing.twist_deg,
        ));
        let clamp_top = clamp.frame.t[2] + l_vtol.clamp.pillar_top_mm;
        assert!(clamp_top > q_lo[2]);

        for file in ["quad_250_x.json", "hexa_550_x.json"] {
            let (p, l) = lay(file);
            assert!((l.mr_plate.thickness_mm - 2.5).abs() < 1e-9);
            assert!((l.mr_plate_top.thickness_mm - 2.0).abs() < 1e-9);
            assert!(l.mr_plate_top.is_top_plate);
            assert!((l.mr_plate.center_hole_dia_mm - 16.0).abs() < 1e-9);
            assert!((l.mr_plate.fc_20_pattern_mm - 20.0).abs() < 1e-9);
            assert!(l.mr_plate.arm_hole_r_mm[0] >= 26.5);
            assert!((l.mr_mount.plate_size_mm - l.mr_arm.width_mm).abs() < 1e-9);
            assert_eq!(
                l.mr_plate.standoff_angles_deg.len() as u32,
                p.mr_arm_count.max(3)
            );
            let s0 = l
                .instances
                .iter()
                .find(|i| i.label == "MrStandoff_0")
                .unwrap();
            let pt = l
                .instances
                .iter()
                .find(|i| i.label == "MrPlateTop")
                .unwrap();
            assert!((pt.frame.t[2] - (s0.frame.t[2] + l.mr_standoff.length_mm)).abs() < 1e-9);
        }
    }
}
