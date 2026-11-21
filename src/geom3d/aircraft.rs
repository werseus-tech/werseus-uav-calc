// SPDX-License-Identifier: AGPL-3.0-or-later
//! Uçak parametrelerinden saf 3D sahne üretimi.
//!
//! Koordinatlar (metre): X ileri (burun), Y sol, Z yukarı (sağ el kuralı). Orijin kanat kökü
//! hücum kenarı; bu, 2D şemayla (`ui::schematic`) aynı başvuru noktasıdır, böylece iki görünüm
//! aynı ölçüleri gösterir. Bu dosya `Project`/`Model` okumaz: girdi [`AircraftSpec`]'tir,
//! dönüşüm `spec.rs` içindedir. Böylece mesh üretimi bağımsız test edilir.
use super::math::Vec3;
use super::mesh::{
    Mesh, push_beveled_box, push_box, push_cylinder, push_disc, push_flat_cap, push_grid,
    push_tri_oriented,
};
use super::parts::{
    push_aero_strut, push_boom_tube, push_fuselage, push_fuselage_canopy, push_gimbal_turret,
    push_motor, push_multirotor_arm, push_multirotor_battery, push_multirotor_canopy,
    push_multirotor_chassis, push_nav_light_pod, push_pitot_tube, push_propeller,
    push_skid_crossbar, push_skid_rod, push_tail_fairing, push_wheel, push_wing_fillet,
    push_winglet_blend,
};
use super::structure::{
    ControlRole, FuselageStructure, SurfaceStructure, fuselage_radius_at, fuselage_shell, mid_at,
    surface_parts_with_hinges,
};

/// Taşıyıcı yüzey (kanat, yatay/V kuyruk, dikey kuyruk, winglet) — tek yarı tanımlanır.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceSpec {
    /// Kök hücum kenarı konumu.
    pub root_le: Vec3,
    /// Yarı açıklık (yüzey boyunca, kökten uca).
    pub semi_span: f32,
    pub c_root: f32,
    pub c_tip: f32,
    /// Hücum kenarı ok açısı [derece].
    pub sweep_le_deg: f32,
    /// Dihedral [derece]; 90 = dikey yüzey (yukarı).
    pub dihedral_deg: f32,
    /// Uçtaki burulma [derece] (kökte 0, açıklık boyunca doğrusal; + = hücum kenarı yukarı).
    pub twist_tip_deg: f32,
    /// İç yapı (deri kalınlığı, kaburga, kiriş, kontrol yüzeyi); `None` = yalnız dış yüzey.
    pub structure: Option<SurfaceStructure>,
    /// Normalize profil noktaları (x 0..1 kord, y kalınlık/kord), firar üst → hücum → firar alt.
    pub profile: Vec<[f32; 2]>,
    /// Y = 0 düzlemine göre aynası da üretilsin mi (sol + sağ yarı)?
    pub mirrored: bool,
}

/// Dönel gövde.
#[derive(Clone, Debug, PartialEq)]
pub struct FuselageSpec {
    pub x_nose: f32,
    pub length: f32,
    pub diameter: f32,
    /// Gövde ekseninin yüksekliği (kanat düzlemine göre).
    pub z_axis: f32,
    /// Kabuk et kalınlığı ve çerçeveler; `None` = dolu dış yüzey.
    pub structure: Option<FuselageStructure>,
}

/// Pervane diski (ve isteğe bağlı motor gövdesi).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotorSpec {
    pub center: Vec3,
    /// Disk normali (kaldırma pervanesi: +Z, itici/çekici: ±X).
    pub axis: Vec3,
    pub radius: f32,
    /// Motor çanı (silindir) yarıçapı; 0 ise motor çizilmez.
    pub motor_radius: f32,
    pub motor_height: f32,
    /// Pervane kanat sayısı (2..=6 aralığına sıkıştırılır).
    pub blades: u32,
}

/// Tekerlek: Y ekseni etrafında dönen lastik.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelSpec {
    pub center: Vec3,
    pub radius: f32,
    pub width: f32,
}

/// Kol, bom gibi silindirik çubuk.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RodSpec {
    pub a: Vec3,
    pub b: Vec3,
    pub radius: f32,
}

/// Sahnenin tamamı için girdiler.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct AircraftSpec {
    pub surfaces: Vec<(PartKind, SurfaceSpec)>,
    pub fuselage: Option<FuselageSpec>,
    pub rods: Vec<(PartKind, RodSpec)>,
    pub rotors: Vec<RotorSpec>,
    pub wheels: Vec<WheelSpec>,
    /// Multirotor merkez plakası: merkez, yarıçap, kalınlık.
    pub plate: Option<(Vec3, f32, f32)>,
    /// Kutular (batarya/elektronik yığını): merkez, boyut.
    pub boxes: Vec<(Vec3, Vec3)>,
    /// Yük/batarya/aviyonik bölmeleri: merkez, boyut.
    pub bays: Vec<(Vec3, Vec3)>,
    pub cg: Option<Vec3>,
    pub np: Option<Vec3>,
    /// Burun altı kamera gimbali çizilsin mi (Aerodinamik adımındaki "Kamera gimbali").
    pub gimbal: bool,
}

/// Parça türü: renk/malzeme ve görünürlük düğmeleri buna göre seçilir.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub enum PartKind {
    #[default]
    Wing,
    Tail,
    Body,
    Boom,
    Arm,
    Motor,
    /// Pervane göbeği ve kanatları.
    Prop,
    /// İniş takımı ayakları/kızakları.
    Gear,
    Wheel,
    /// Kaburga, kiriş, kontrol yüzeyi, gövde çerçevesi ve bölmeler (üretim yapısı).
    Rib,
    Spar,
    Control,
    Former,
    Bay,
    /// Yarı saydam pervane diskleri.
    Rotor,
    /// Kanopi ve FPV kamera kaportası.
    Canopy,
    /// Harici kayışlı LiPo batarya paketi ve konnektör.
    Battery,
    /// İskele (+Y) kırmızı seyir LED lambası.
    NavRed,
    /// Sancak (-Y) yeşil seyir LED lambası.
    NavGreen,
}

impl PartKind {
    pub const ALL: [PartKind; 19] = [
        PartKind::Wing,
        PartKind::Tail,
        PartKind::Body,
        PartKind::Boom,
        PartKind::Arm,
        PartKind::Motor,
        PartKind::Prop,
        PartKind::Gear,
        PartKind::Wheel,
        PartKind::Rib,
        PartKind::Spar,
        PartKind::Control,
        PartKind::Former,
        PartKind::Bay,
        PartKind::Rotor,
        PartKind::Canopy,
        PartKind::Battery,
        PartKind::NavRed,
        PartKind::NavGreen,
    ];

    pub fn translucent(self) -> bool {
        matches!(self, PartKind::Rotor | PartKind::Canopy)
    }
}

#[derive(Clone, Debug, Default)]
pub struct Part {
    pub kind: PartKind,
    pub mesh: Mesh,
}

/// Individual hinged control surface mesh + its 3D hinge line (for flight simulator animation).
#[derive(Clone, Debug)]
pub struct ControlPart {
    pub role: ControlRole,
    /// False for left (+Y) or centreline (rudder); true for mirrored right (-Y) panel.
    pub is_right: bool,
    pub hinge_pivot: Vec3,
    pub hinge_axis: Vec3,
    pub mesh: Mesh,
}

/// Individual propeller / rotor assembly (blade mesh + translucent spin disc) with hub & spin axis.
#[derive(Clone, Debug)]
pub struct RotorPart {
    pub center: Vec3,
    pub axis: Vec3,
    pub prop: Mesh,
    pub disc: Mesh,
}

/// Üretilen sahne: türe göre birleştirilmiş mesh'ler + işaret noktaları + sınır kutusu.
#[derive(Clone, Debug, Default)]
pub struct Scene {
    pub parts: Vec<Part>,
    pub controls: Vec<ControlPart>,
    pub rotors: Vec<RotorPart>,
    pub cg: Option<Vec3>,
    pub np: Option<Vec3>,
    pub bounds_min: Vec3,
    pub bounds_max: Vec3,
}

impl Scene {
    pub fn is_empty(&self) -> bool {
        self.parts.iter().all(|p| p.mesh.is_empty())
    }

    pub fn center(&self) -> Vec3 {
        (self.bounds_min + self.bounds_max) * 0.5
    }

    /// Sınır kutusunu çevreleyen kürenin yarıçapı (en az 0.05 m).
    pub fn radius(&self) -> f32 {
        let r = (self.bounds_max - self.bounds_min).length() * 0.5;
        if r.is_finite() { r.max(0.05) } else { 0.5 }
    }

    pub fn part(&self, kind: PartKind) -> Option<&Part> {
        self.parts.iter().find(|p| p.kind == kind)
    }

    pub fn triangle_count(&self) -> usize {
        self.parts.iter().map(|p| p.mesh.triangle_count()).sum()
    }
}

fn finite_pos(x: f32) -> bool {
    x.is_finite() && x > 0.0
}

/// Profili yaklaşık `n` noktaya seyreltir; uçlar (firar kenarı) ve hücum kenarı korunur.
pub fn resample_profile(pts: &[[f32; 2]], n: usize) -> Vec<[f32; 2]> {
    let clean: Vec<[f32; 2]> = pts
        .iter()
        .copied()
        .filter(|p| p[0].is_finite() && p[1].is_finite())
        .collect();
    if clean.len() < 3 {
        return fallback_profile();
    }
    let n = n.max(8);
    if clean.len() <= n {
        return clean;
    }
    let le = clean
        .iter()
        .enumerate()
        .min_by(|a, b| a.1[0].total_cmp(&b.1[0]))
        .map(|(i, _)| i)
        .unwrap_or(0);
    let mut out = Vec::with_capacity(n + 2);
    let half = n / 2;
    // üst yüzey: 0..=le, alt yüzey: le..end
    for k in 0..=half {
        let i = (k * le) / half.max(1);
        out.push(clean[i]);
    }
    let last = clean.len() - 1;
    for k in 1..=half {
        let i = le + (k * (last - le)) / half.max(1);
        out.push(clean[i]);
    }
    out.dedup();
    out
}

/// NACA 4 haneli profil (firar üst → hücum → firar alt); kod geçersizse `None`.
pub fn naca4_profile(code: &str) -> Option<Vec<[f32; 2]>> {
    let pts = crate::cad::airfoil::generate_naca4_points(code, 80, true).ok()?;
    let v: Vec<[f32; 2]> = pts.iter().map(|q| [q[0] as f32, q[1] as f32]).collect();
    (v.len() >= 3 && v.iter().all(|q| q[0].is_finite() && q[1].is_finite())).then_some(v)
}

/// Profil verisi kullanılamazsa simetrik %12 kalınlıkta yedek profil (NACA 0012).
pub fn fallback_profile() -> Vec<[f32; 2]> {
    if let Some(v) = naca4_profile("0012") {
        return v;
    }
    let n = 16;
    let yt = |x: f32| {
        0.6 * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x * x + 0.2843 * x * x * x
            - 0.1036 * x * x * x * x)
    };
    let mut v = Vec::new();
    for i in 0..=n {
        let b = std::f32::consts::PI * i as f32 / n as f32;
        let x = 0.5 * (1.0 + b.cos()); // 1 → 0
        v.push([x, yt(x)]);
    }
    for i in 1..=n {
        let b = std::f32::consts::PI * i as f32 / n as f32;
        let x = 0.5 * (1.0 - b.cos()); // 0 → 1
        v.push([x, -yt(x)]);
    }
    v
}

/// Tek yarı yüzey mesh'i (aynalama çağıran tarafta). Profil, açıklık boyunca birkaç istasyonda
/// kök → uç doğrusal daralma/ok/dihedral/burulma ile loft edilir; normaller yumuşaktır, firar
/// kenarı (profilin iki ucu) ayrı köşeler olduğu için sert kenar kalır.
pub fn surface_half(s: &SurfaceSpec) -> Mesh {
    let mut mesh = Mesh::new();
    if !(finite_pos(s.semi_span) && finite_pos(s.c_root) && s.root_le.is_finite()) {
        return mesh;
    }
    let c_tip = if finite_pos(s.c_tip) {
        s.c_tip
    } else {
        s.c_root
    };
    let sweep = if s.sweep_le_deg.is_finite() {
        s.sweep_le_deg.clamp(-60.0, 60.0).to_radians()
    } else {
        0.0
    };
    let gamma = if s.dihedral_deg.is_finite() {
        s.dihedral_deg.clamp(-90.0, 90.0).to_radians()
    } else {
        0.0
    };
    let twist = if s.twist_tip_deg.is_finite() {
        s.twist_tip_deg.clamp(-20.0, 20.0).to_radians()
    } else {
        0.0
    };
    let prof = resample_profile(&s.profile, 48);
    let chord_dir = Vec3::new(-1.0, 0.0, 0.0);
    let span_dir = Vec3::new(0.0, gamma.cos(), gamma.sin());
    let up_dir = Vec3::new(0.0, -gamma.sin(), gamma.cos());

    let n = prof.len();
    // 2B normaller (profil teğetine dik, dışa doğru): n = (dy, -dx)
    let normals2: Vec<[f32; 2]> = (0..n)
        .map(|i| {
            let a = prof[if i == 0 { 0 } else { i - 1 }];
            let b = prof[if i + 1 >= n { n - 1 } else { i + 1 }];
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let l = (dx * dx + dy * dy).sqrt();
            if l > 1e-9 {
                [dy / l, -dx / l]
            } else {
                [0.0, 0.0]
            }
        })
        .collect();

    const STATIONS: usize = 10;
    const F_BASE: f32 = 0.975;
    let mut rows: Vec<Vec<Vec3>> = Vec::with_capacity(STATIONS + 1);
    let mut refs: Vec<Vec<Vec3>> = Vec::with_capacity(STATIONS + 1);
    let pt_at = |f: f32, p: [f32; 2]| -> Vec3 {
        let span = s.semi_span * f;
        let chord = s.c_root + (c_tip - s.c_root) * f;
        let le = s.root_le + span_dir * span + chord_dir * (span * sweep.tan());
        let (st, ct) = (twist * f).sin_cos();
        let a = (p[0] - 0.25) * chord;
        let h = p[1] * chord;
        let (a2, h2) = (a * ct + h * st, h * ct - a * st);
        le + chord_dir * (0.25 * chord + a2) + up_dir * h2
    };
    let nrm_at = |f: f32, nn: [f32; 2]| -> Vec3 {
        let (st, ct) = (twist * f).sin_cos();
        chord_dir * (nn[0] * ct + nn[1] * st) + up_dir * (nn[1] * ct - nn[0] * st)
    };
    for k in 0..=STATIONS {
        let f = F_BASE * (k as f32 / STATIONS as f32);
        let mut ring = Vec::with_capacity(n);
        let mut rf = Vec::with_capacity(n);
        for (i, p) in prof.iter().enumerate() {
            ring.push(pt_at(f, *p));
            rf.push(nrm_at(f, normals2[i]));
        }
        rows.push(ring);
        refs.push(rf);
    }
    push_grid(&mut mesh, &rows, &refs, false);
    // Açık firar kenarı (kalın profil): düz bir şerit ile kapat.
    let (first, last) = (0, n - 1);
    let gap = rows[0][first] - rows[0][last];
    if gap.length() > 1e-5 * s.c_root {
        let strip: Vec<Vec<Vec3>> = rows.iter().map(|r| vec![r[first], r[last]]).collect();
        let sref: Vec<Vec<Vec3>> = rows.iter().map(|_| vec![chord_dir; 2]).collect();
        push_grid(&mut mesh, &strip, &sref, false);
    }
    if !s.mirrored {
        let mut center = Vec3::ZERO;
        for p in &rows[0] {
            center += *p;
        }
        center = center * (1.0 / n as f32);
        push_flat_cap(&mut mesh, center, &rows[0], span_dir * -1.0);
    }
    push_surface_tip_dome(
        &mut mesh, &prof, &normals2, F_BASE, &pt_at, &nrm_at, span_dir,
    );
    mesh
}

/// Semi-elliptical wingtip dome closing `prof` from `f_base` to `f = 1.0` strictly within
/// the surface's `semi_span` and chord.
pub(crate) fn push_surface_tip_dome(
    mesh: &mut Mesh,
    prof: &[[f32; 2]],
    nrm: &[[f32; 2]],
    f_base: f32,
    pt_at: &dyn Fn(f32, [f32; 2]) -> Vec3,
    nrm_at: &dyn Fn(f32, [f32; 2]) -> Vec3,
    span_dir: Vec3,
) {
    let n = prof.len();
    if n < 3 || nrm.len() != n || !(0.5..1.0).contains(&f_base) {
        return;
    }
    let le = prof
        .iter()
        .enumerate()
        .min_by(|a, b| a.1[0].total_cmp(&b.1[0]))
        .map(|(i, _)| i)
        .unwrap_or(0);
    let te_mid = 0.5 * (prof[0][1] + prof[n - 1][1]);
    let mids: Vec<f32> = (0..n)
        .map(|i| {
            if i == 0 || i == n - 1 {
                te_mid
            } else if i == le {
                prof[le][1]
            } else {
                mid_at(prof, prof[i][0])
            }
        })
        .collect();
    let tip_dir = span_dir.normalized();
    if tip_dir == Vec3::ZERO {
        return;
    }
    const STEPS: usize = 4;
    let mut ring_pts: Vec<Vec<Vec3>> = Vec::with_capacity(STEPS + 1);
    let mut ring_nrm: Vec<Vec<Vec3>> = Vec::with_capacity(STEPS + 1);
    let mut ring_idx: Vec<Vec<u32>> = Vec::with_capacity(STEPS + 1);
    for s in 0..=STEPS {
        let alpha = std::f32::consts::FRAC_PI_2 * (s as f32 / STEPS as f32);
        let (sa, ca) = alpha.sin_cos();
        let f = f_base + (1.0 - f_base) * sa;
        let t_scale = if s == STEPS { 0.0 } else { ca };
        let mut pts = Vec::with_capacity(n);
        let mut nrms = Vec::with_capacity(n);
        let mut idxs = Vec::with_capacity(n);
        for (i, p) in prof.iter().enumerate() {
            let py = mids[i] + (p[1] - mids[i]) * t_scale;
            let pos = pt_at(f, [p[0], py]);
            let nn = if s == STEPS {
                tip_dir
            } else {
                let ns = nrm_at(f, nrm[i]).normalized();
                let mix = (ns * ca + tip_dir * sa).normalized();
                if mix == Vec3::ZERO { tip_dir } else { mix }
            };
            let idx = mesh.push_vertex(pos, nn);
            pts.push(pos);
            nrms.push(nn);
            idxs.push(idx);
        }
        ring_pts.push(pts);
        ring_nrm.push(nrms);
        ring_idx.push(idxs);
    }
    let tri = |mesh: &mut Mesh,
               a_s: usize,
               a_j: usize,
               b_s: usize,
               b_j: usize,
               c_s: usize,
               c_j: usize| {
        let (pa, pb, pc) = (ring_pts[a_s][a_j], ring_pts[b_s][b_j], ring_pts[c_s][c_j]);
        if (pb - pa).cross(pc - pa).length() < 1e-12 {
            return;
        }
        let out = ring_nrm[a_s][a_j] + ring_nrm[b_s][b_j] + ring_nrm[c_s][c_j];
        push_tri_oriented(
            mesh,
            ring_idx[a_s][a_j],
            ring_idx[b_s][b_j],
            ring_idx[c_s][c_j],
            out,
        );
    };
    for s in 0..STEPS {
        for j in 0..n - 1 {
            tri(mesh, s, j, s, j + 1, s + 1, j + 1);
            tri(mesh, s, j, s + 1, j + 1, s + 1, j);
        }
        if (prof[0][1] - prof[n - 1][1]).abs() > 1e-4 {
            tri(mesh, s, n - 1, s, 0, s + 1, 0);
            tri(mesh, s, n - 1, s + 1, 0, s + 1, n - 1);
        }
    }
}

/// Contoured fuselage cross-section offset `(y, z - z_axis)` at angle `t` and local radius `r`:
/// arched upper turtledeck (`s >= 0`) and flatter cabin floor with rounded chine (`s < 0`).
pub(crate) fn fuselage_ring_offset(t: f32, r: f32) -> (f32, f32) {
    let (c, s) = (t.cos(), t.sin());
    let pow_signed = |v: f32, exp: f32| v.signum() * v.abs().powf(exp);
    let (ey, ez) = if s >= 0.0 { (0.90, 0.94) } else { (0.84, 0.74) };
    (r * pow_signed(c, ey), r * 0.92 * pow_signed(s, ez))
}

/// Upper fuselage turtledeck Z coordinate at lateral offset `y` for local radius `r`.
pub(crate) fn fuselage_deck_z(f: &FuselageSpec, r: f32, y: f32) -> f32 {
    let zc = if f.z_axis.is_finite() { f.z_axis } else { 0.0 };
    if r <= 1e-6 {
        return zc;
    }
    let u = (y.abs() / r).clamp(0.0, 1.0);
    let c = u.powf(1.0 / 0.90);
    let s = (1.0 - c * c).max(0.0).sqrt();
    zc + r * 0.92 * s.powf(0.94)
}

/// Y = 0 düzlemine göre ayna kopyası (sarım ters çevrilir).
pub fn mirror_y(m: &Mesh) -> Mesh {
    let mut out = m.clone();
    for p in &mut out.positions {
        p[1] = -p[1];
    }
    for n in &mut out.normals {
        n[1] = -n[1];
    }
    for t in out.indices.as_chunks_mut::<3>().0 {
        t.swap(1, 2);
    }
    out
}

pub fn translate(m: &mut Mesh, d: Vec3) {
    for p in &mut m.positions {
        p[0] += d.x;
        p[1] += d.y;
        p[2] += d.z;
    }
}

/// Gövde yarıçap profili (x, r): burun → kuyruk, 2D şemadaki biçime benzer yumuşak ogive.
pub fn fuselage_profile(f: &FuselageSpec, n: usize) -> Vec<(f32, f32)> {
    let l = f.length;
    let r = f.diameter * 0.5;
    let n = n.max(6);
    // t: 0 = kuyruk, 1 = burun
    let shape = |t: f32| -> f32 {
        let from_nose = 1.0 - t;
        if from_nose < 0.23 {
            let u = from_nose / 0.23;
            (1.0 - (1.0 - u) * (1.0 - u)).max(0.0).powf(0.58)
        } else if from_nose <= 0.54 {
            1.0
        } else {
            // kuyruğa doğru incelme (r → 0.14 r), sonra düz kapak
            let u = (from_nose - 0.54) / 0.46;
            1.0 - 0.86 * u * u * (3.0 - 2.0 * u)
        }
    };
    (0..=n)
        .map(|i| {
            let t = i as f32 / n as f32;
            let x = f.x_nose - l + t * l;
            let rr = if i == n { 0.0 } else { r * shape(t) };
            (x, rr)
        })
        .collect()
}

/// Sahneyi üretir. Geçersiz/NaN girdiler sessizce atlanır; çıktı her zaman geçerli mesh'tir.
pub fn build(spec: &AircraftSpec) -> Scene {
    let mut by_kind: Vec<(PartKind, Mesh)> =
        PartKind::ALL.iter().map(|k| (*k, Mesh::new())).collect();
    let mut controls: Vec<ControlPart> = Vec::new();
    let mut rotors: Vec<RotorPart> = Vec::new();
    let mut add = |kind: PartKind, m: &Mesh| {
        if let Some(slot) = by_kind.iter_mut().find(|(k, _)| *k == kind) {
            slot.1.append(m);
        }
    };

    for (kind, s) in &spec.surfaces {
        let (subparts, ctl_hinges) = surface_parts_with_hinges(s, *kind);
        for (k, half) in subparts {
            add(k, &half);
            if s.mirrored {
                add(k, &mirror_y(&half));
            }
        }
        for (mut left_mesh, h) in ctl_hinges {
            left_mesh.drop_non_finite_triangles();
            if !left_mesh.is_empty() {
                if s.mirrored {
                    let mut right_mesh = mirror_y(&left_mesh);
                    right_mesh.drop_non_finite_triangles();
                    if !right_mesh.is_empty() {
                        // Mirroring across Y=0 flips orientation, so reverse the right hinge axis
                        // to (-hx, hy, -hz): positive angle still deflects trailing edge upward.
                        controls.push(ControlPart {
                            role: h.role,
                            is_right: true,
                            hinge_pivot: Vec3::new(h.pivot.x, -h.pivot.y, h.pivot.z),
                            hinge_axis: Vec3::new(-h.axis.x, h.axis.y, -h.axis.z).normalized(),
                            mesh: right_mesh,
                        });
                    }
                }
                controls.push(ControlPart {
                    role: h.role,
                    is_right: false,
                    hinge_pivot: h.pivot,
                    hinge_axis: h.axis,
                    mesh: left_mesh,
                });
            }
        }
        if *kind == PartKind::Wing && s.mirrored && finite_pos(s.semi_span) && finite_pos(s.c_root)
        {
            let mut m_pitot = Mesh::new();
            push_pitot_tube(&mut m_pitot, s);
            add(PartKind::Motor, &m_pitot);

            let c_tip = if finite_pos(s.c_tip) {
                s.c_tip
            } else {
                s.c_root
            };
            let sweep = if s.sweep_le_deg.is_finite() {
                s.sweep_le_deg.clamp(-60.0, 60.0).to_radians()
            } else {
                0.0
            };
            let gamma = if s.dihedral_deg.is_finite() {
                s.dihedral_deg.clamp(-90.0, 90.0).to_radians()
            } else {
                0.0
            };
            let span_tip = s.semi_span * 0.985;
            let tip_pos = s.root_le
                + Vec3::new(
                    -span_tip * sweep.tan() - 0.14 * c_tip,
                    span_tip * gamma.cos(),
                    span_tip * gamma.sin(),
                );
            let pod_scale = (c_tip * 0.065).clamp(0.004, 0.012);
            let mut m_red = Mesh::new();
            push_nav_light_pod(&mut m_red, tip_pos, pod_scale);
            add(PartKind::NavRed, &m_red);
            let mut m_green = Mesh::new();
            push_nav_light_pod(
                &mut m_green,
                Vec3::new(tip_pos.x, -tip_pos.y, tip_pos.z),
                pod_scale,
            );
            add(PartKind::NavGreen, &m_green);
        }
        if *kind == PartKind::Tail && s.mirrored && s.dihedral_deg >= 85.0 && s.root_le.y > 0.05 {
            let mut blend = Mesh::new();
            push_winglet_blend(&mut blend, s);
            if !blend.is_empty() {
                add(PartKind::Tail, &blend);
                add(PartKind::Tail, &mirror_y(&blend));
            }
        }
    }

    let valid_fuse = spec
        .fuselage
        .as_ref()
        .filter(|f| finite_pos(f.length) && finite_pos(f.diameter) && f.x_nose.is_finite());
    if let Some(f) = valid_fuse {
        let mut m = Mesh::new();
        push_fuselage(&mut m, f);
        if let Some(st) = &f.structure {
            let (inner, formers) = fuselage_shell(f, st);
            m.append(&inner);
            add(PartKind::Former, &formers);
        }
        for (kind, s) in &spec.surfaces {
            if *kind == PartKind::Wing && s.root_le.y.abs() < f.diameter * 0.45 {
                let mut fillet = Mesh::new();
                push_wing_fillet(&mut fillet, f, s);
                if !fillet.is_empty() {
                    m.append(&fillet);
                    if s.mirrored {
                        m.append(&mirror_y(&fillet));
                    }
                }
            } else if *kind == PartKind::Tail && s.root_le.y.abs() < 1e-3 {
                push_tail_fairing(&mut m, f, s);
            }
        }
        add(PartKind::Body, &m);

        let mut canopy = Mesh::new();
        push_fuselage_canopy(&mut canopy, f);

        // Under-nose EO/IR gimbal turret, only when the project carries one (keeping ground clearance above wheels/skids).
        let zc = if f.z_axis.is_finite() { f.z_axis } else { 0.0 };
        let r_f = fuselage_radius_at(f, f.x_nose - 0.24 * f.length);
        let z_belly = zc - 0.92 * r_f;
        let max_drop = if let Some(min_w_z) = spec
            .wheels
            .iter()
            .filter(|w| w.center.is_finite() && finite_pos(w.radius))
            .map(|w| w.center.z - w.radius)
            .reduce(f32::min)
        {
            (z_belly - min_w_z - 0.015).max(0.0)
        } else {
            (f.diameter * 0.65).clamp(0.03, 0.12)
        };
        if spec.gimbal && max_drop > 0.018 {
            let mut m_gimbal = Mesh::new();
            push_gimbal_turret(&mut m_gimbal, &mut canopy, f, max_drop);
            add(PartKind::Body, &m_gimbal);
        }
        add(PartKind::Canopy, &canopy);
    }

    let is_multirotor_deck = valid_fuse.is_none()
        && spec
            .plate
            .is_some_and(|(c, r, t)| c.is_finite() && finite_pos(r) && finite_pos(t));

    if is_multirotor_deck {
        if let Some((c, r, t)) = spec.plate {
            let mut m_body = Mesh::new();
            let mut m_bay = Mesh::new();
            push_multirotor_chassis(&mut m_body, &mut m_bay, c, r, t);
            add(PartKind::Body, &m_body);
            add(PartKind::Bay, &m_bay);

            let mut m_bat = Mesh::new();
            push_multirotor_battery(&mut m_bat, c, r, t);
            add(PartKind::Battery, &m_bat);

            let mut m_canopy = Mesh::new();
            push_multirotor_canopy(&mut m_canopy, c, r, t);
            add(PartKind::Canopy, &m_canopy);

            let mut m_red = Mesh::new();
            let mut m_green = Mesh::new();
            for rt in &spec.rotors {
                if rt.center.is_finite() && rt.axis.z > 0.5 && rt.center.y.abs() > 0.01 {
                    let r_xy = rt.center.x.hypot(rt.center.y).max(1e-4);
                    let out_xy = Vec3::new(rt.center.x / r_xy, rt.center.y / r_xy, 0.0);
                    let pod_pos = rt.center + out_xy * (rt.motor_radius * 0.95)
                        - Vec3::Z * (rt.motor_height + 0.004);
                    let pod_scale = (rt.motor_radius * 0.42).clamp(0.0035, 0.008);
                    if rt.center.y > 0.0 {
                        push_nav_light_pod(&mut m_red, pod_pos, pod_scale);
                    } else {
                        push_nav_light_pod(&mut m_green, pod_pos, pod_scale);
                    }
                }
            }
            add(PartKind::NavRed, &m_red);
            add(PartKind::NavGreen, &m_green);
        }
    } else {
        if let Some((c, r, t)) = spec.plate {
            let mut m = Mesh::new();
            push_cylinder(
                &mut m,
                c - Vec3::Z * (t * 0.5),
                c + Vec3::Z * (t * 0.5),
                r,
                32,
                true,
            );
            add(PartKind::Body, &m);
        }
        for (c, size) in &spec.boxes {
            if c.is_finite() && size.is_finite() && size.x > 0.0 && size.y > 0.0 && size.z > 0.0 {
                let mut m = Mesh::new();
                push_box(&mut m, *c, *size);
                add(PartKind::Body, &m);
            }
        }
    }

    for (c, size) in &spec.bays {
        if c.is_finite() && size.is_finite() && size.x > 0.0 && size.y > 0.0 && size.z > 0.0 {
            let mut m = Mesh::new();
            let bevel = 0.08 * size.x.min(size.y).min(size.z);
            push_beveled_box(&mut m, *c, *size, bevel);
            add(PartKind::Bay, &m);
        }
    }

    let motor_at = |pt: Vec3| -> Option<f32> {
        spec.rotors
            .iter()
            .filter(|rt| {
                rt.center.is_finite() && (rt.center.x - pt.x).hypot(rt.center.y - pt.y) < 0.015
            })
            .map(|rt| rt.motor_radius)
            .fold(None, |acc: Option<f32>, mr| {
                Some(acc.map_or(mr, |prev| prev.max(mr)))
            })
    };

    for (kind, r) in &spec.rods {
        let mut m = Mesh::new();
        match kind {
            PartKind::Arm => {
                let ma = motor_at(r.a);
                let mb = motor_at(r.b);
                let mr = ma.or(mb).unwrap_or(r.radius * 1.5);
                push_multirotor_arm(&mut m, r.a, r.b, r.radius, ma.is_some(), mb.is_some(), mr);
            }
            PartKind::Boom => {
                push_boom_tube(&mut m, r.a, r.b, r.radius);
            }
            PartKind::Gear => {
                if !spec.wheels.is_empty() {
                    push_aero_strut(&mut m, r.a, r.b, r.radius);
                } else {
                    push_skid_rod(&mut m, r.a, r.b, r.radius);
                }
            }
            _ => {
                push_cylinder(&mut m, r.a, r.b, r.radius, 20, true);
            }
        }
        add(*kind, &m);
    }

    if is_multirotor_deck && spec.wheels.is_empty() {
        let mut m_cross = Mesh::new();
        for (kind, r) in &spec.rods {
            if *kind == PartKind::Gear && (r.a.z - r.b.z).abs() > 1e-4 && r.a.y > 1e-4 {
                let opp = Vec3::new(r.a.x, -r.a.y, r.a.z);
                push_skid_crossbar(&mut m_cross, opp, r.a, r.radius * 0.85);
            }
        }
        add(PartKind::Gear, &m_cross);
    }

    for r in &spec.rotors {
        let axis = r.axis.normalized();
        if axis == Vec3::ZERO || !r.center.is_finite() {
            continue;
        }
        if finite_pos(r.motor_radius) && finite_pos(r.motor_height) {
            let mut m = Mesh::new();
            push_motor(&mut m, r.center, axis, r.motor_radius, r.motor_height);
            add(PartKind::Motor, &m);
        }
        if finite_pos(r.radius) {
            let mut m_prop = Mesh::new();
            push_propeller(&mut m_prop, r.center, axis, r.radius, r.blades, 0.0);
            add(PartKind::Prop, &m_prop);
            let mut m_disc = Mesh::new();
            push_disc(&mut m_disc, r.center + axis * 0.004, axis, r.radius, 40);
            add(PartKind::Rotor, &m_disc);
            m_prop.drop_non_finite_triangles();
            m_disc.drop_non_finite_triangles();
            if !m_prop.is_empty() || !m_disc.is_empty() {
                rotors.push(RotorPart {
                    center: r.center,
                    axis,
                    prop: m_prop,
                    disc: m_disc,
                });
            }
        }
    }
    for w in &spec.wheels {
        let mut m_wheel = Mesh::new();
        push_wheel(&mut m_wheel, w.center, w.radius, w.width);
        // Tekerlek kaportası (pant) çizilmez: önizlemede tekerlekten kopuk, iri bir kabuk gibi
        // görünüyordu; bacak + tekerlek daha okunaklı.
        add(PartKind::Wheel, &m_wheel);
    }

    let mut parts: Vec<Part> = by_kind
        .into_iter()
        .filter_map(|(kind, mut mesh)| {
            mesh.drop_non_finite_triangles();
            if mesh.is_empty() {
                None
            } else {
                Some(Part { kind, mesh })
            }
        })
        .collect();
    parts.sort_by_key(|p| p.kind);

    let mut bmin = Vec3::new(f32::INFINITY, f32::INFINITY, f32::INFINITY);
    let mut bmax = Vec3::new(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY);
    for p in &parts {
        if let Some((a, b)) = p.mesh.bounds() {
            if a.is_finite() && b.is_finite() {
                bmin = bmin.min(a);
                bmax = bmax.max(b);
            }
        }
    }
    if !(bmin.is_finite() && bmax.is_finite()) {
        bmin = Vec3::new(-0.5, -0.5, -0.1);
        bmax = Vec3::new(0.5, 0.5, 0.1);
    }
    Scene {
        parts,
        controls,
        rotors,
        cg: spec.cg.filter(|v| v.is_finite()),
        np: spec.np.filter(|v| v.is_finite()),
        bounds_min: bmin,
        bounds_max: bmax,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wing(semi: f32, c_r: f32, c_t: f32, sweep: f32, dihedral: f32) -> SurfaceSpec {
        SurfaceSpec {
            root_le: Vec3::ZERO,
            semi_span: semi,
            c_root: c_r,
            c_tip: c_t,
            sweep_le_deg: sweep,
            dihedral_deg: dihedral,
            twist_tip_deg: 0.0,
            structure: None,
            profile: fallback_profile(),
            mirrored: true,
        }
    }

    fn approx(a: f32, b: f32, tol: f32) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn wing_span_and_chord_match_inputs() {
        let spec = AircraftSpec {
            surfaces: vec![(PartKind::Wing, wing(0.8, 0.25, 0.15, 0.0, 0.0))],
            ..Default::default()
        };
        let sc = build(&spec);
        let (a, b) = sc.part(PartKind::Wing).unwrap().mesh.bounds().unwrap();
        assert!(approx(b.y - a.y, 1.6, 1e-4), "açıklık {}", b.y - a.y);
        // Ok açısı 0: kök veteri x boyunca 0..-0.25
        assert!(approx(b.x, 0.0, 1e-4) && approx(a.x, -0.25, 1e-4));
        // Kalınlık ~ %12 kök veter
        assert!(approx(b.z - a.z, 0.12 * 0.25, 0.006));
        assert!(sc.part(PartKind::Wing).unwrap().mesh.is_valid());
    }

    #[test]
    fn sweep_moves_tip_aft_and_dihedral_raises_tip() {
        let s = wing(1.0, 0.3, 0.2, 30.0, 0.0);
        let m = surface_half(&s);
        let (a, _) = m.bounds().unwrap();
        // Uç hücum kenarı: -tan(30°) ≈ -0.577; uç firar: -0.777
        assert!(approx(a.x, -(30f32.to_radians().tan()) - 0.2, 1e-3));
        let s = wing(1.0, 0.3, 0.3, 0.0, 10.0);
        let m = surface_half(&s);
        let (_, b) = m.bounds().unwrap();
        assert!(b.z > 10f32.to_radians().sin() * 1.0 - 1e-3);
        assert!(approx(b.y, 10f32.to_radians().cos() + 0.3 * 0.06, 0.02));
    }

    #[test]
    fn vertical_fin_points_up() {
        let mut s = wing(0.2, 0.12, 0.08, 20.0, 90.0);
        s.mirrored = false;
        let m = surface_half(&s);
        let (a, b) = m.bounds().unwrap();
        assert!(approx(b.z, 0.2, 1e-3) && a.z > -0.02);
        assert!(b.y - a.y < 0.03);
    }

    #[test]
    fn mirrored_surface_is_symmetric_and_outward() {
        let half = surface_half(&wing(0.5, 0.2, 0.1, 5.0, 3.0));
        let other = mirror_y(&half);
        let (a1, b1) = half.bounds().unwrap();
        let (a2, b2) = other.bounds().unwrap();
        assert!(approx(a1.y, -b2.y, 1e-6) && approx(b1.y, -a2.y, 1e-6));
        // Her üçgenin yüz normali, köşe normallerinin ortalamasıyla aynı yönde (dışa bakar).
        for m in [&half, &other] {
            let mut bad = 0;
            for t in m.indices.as_chunks::<3>().0 {
                let v = |i: u32| {
                    let p = m.positions[i as usize];
                    Vec3::new(p[0], p[1], p[2])
                };
                let n = |i: u32| {
                    let p = m.normals[i as usize];
                    Vec3::new(p[0], p[1], p[2])
                };
                let f = (v(t[1]) - v(t[0])).cross(v(t[2]) - v(t[0]));
                if f.length() < 1e-12 {
                    continue;
                }
                if f.dot(n(t[0]) + n(t[1]) + n(t[2])) < 0.0 {
                    bad += 1;
                }
            }
            assert_eq!(bad, 0);
        }
    }

    #[test]
    fn nan_inputs_are_dropped_not_propagated() {
        let mut w = wing(f32::NAN, 0.2, 0.1, 0.0, 0.0);
        let spec = AircraftSpec {
            surfaces: vec![(PartKind::Wing, w.clone())],
            fuselage: Some(FuselageSpec {
                x_nose: f32::NAN,
                length: 1.0,
                diameter: 0.1,
                z_axis: 0.0,
                structure: None,
            }),
            rods: vec![(
                PartKind::Arm,
                RodSpec {
                    a: Vec3::ZERO,
                    b: Vec3::new(f32::NAN, 0.0, 0.0),
                    radius: 0.01,
                },
            )],
            rotors: vec![RotorSpec {
                center: Vec3::ZERO,
                axis: Vec3::new(f32::NAN, 0.0, 0.0),
                radius: 0.1,
                motor_radius: 0.01,
                motor_height: 0.01,
                blades: 2,
            }],
            cg: Some(Vec3::new(f32::NAN, 0.0, 0.0)),
            ..Default::default()
        };
        let sc = build(&spec);
        assert!(sc.is_empty());
        assert!(sc.cg.is_none());
        assert!(sc.bounds_min.is_finite() && sc.bounds_max.is_finite());
        assert!(sc.radius().is_finite());
        // Bozuk profil (NaN noktalar) yedek profile düşer.
        w.semi_span = 0.5;
        w.profile = vec![[f32::NAN, 0.0], [0.5, f32::NAN]];
        let m = surface_half(&w);
        assert!(!m.is_empty() && m.is_valid());
    }

    #[test]
    fn rotors_produce_discs_and_motors() {
        let spec = AircraftSpec {
            rotors: (0..4)
                .map(|i| {
                    let a = (45.0 + 90.0 * i as f32).to_radians();
                    RotorSpec {
                        center: Vec3::new(a.cos() * 0.125, a.sin() * 0.125, 0.03),
                        axis: Vec3::Z,
                        radius: 0.0635,
                        motor_radius: 0.012,
                        motor_height: 0.015,
                        blades: 2,
                    }
                })
                .collect(),
            ..Default::default()
        };
        let sc = build(&spec);
        assert!(sc.part(PartKind::Rotor).is_some());
        assert!(sc.part(PartKind::Motor).is_some());
        // 4 disk × 2 yüz × 40 dilim
        assert_eq!(sc.part(PartKind::Rotor).unwrap().mesh.triangle_count(), 320);
        let span = sc.bounds_max.x - sc.bounds_min.x;
        assert!(approx(
            span,
            2.0 * (0.125 * 45f32.to_radians().cos() + 0.0635),
            2e-3
        ));
    }

    #[test]
    fn fuselage_profile_is_closed_and_monotonic_in_x() {
        let f = FuselageSpec {
            x_nose: 0.2,
            length: 0.9,
            diameter: 0.11,
            z_axis: 0.0,
            structure: None,
        };
        let pr = fuselage_profile(&f, 20);
        assert!(pr.windows(2).all(|w| w[1].0 > w[0].0));
        assert!(approx(pr.last().unwrap().0, 0.2, 1e-5));
        assert_eq!(pr.last().unwrap().1, 0.0);
        let rmax = pr.iter().map(|p| p.1).fold(0.0, f32::max);
        assert!(approx(rmax, 0.055, 1e-4));
    }

    #[test]
    fn resample_keeps_leading_edge_and_ends() {
        let p: Vec<[f32; 2]> = fallback_profile();
        let r = resample_profile(&p, 10);
        assert!(r.len() <= 12);
        assert!(r.iter().any(|q| q[0] < 1e-6));
        assert_eq!(r[0], p[0]);
        assert_eq!(*r.last().unwrap(), *p.last().unwrap());
    }

    #[test]
    fn twist_raises_leading_edge_toward_tip() {
        let mut w = wing(1.0, 0.3, 0.3, 0.0, 0.0);
        let flat = surface_half(&w);
        w.twist_tip_deg = 6.0;
        let tw = surface_half(&w);
        assert!(tw.is_valid());
        // Hücum kenarı (en öndeki köşe, +X) yukarı kalkar.
        let le_z = |m: &Mesh| {
            m.positions
                .iter()
                .filter(|p| p[1] > 0.99)
                .max_by(|a, b| a[0].total_cmp(&b[0]))
                .map(|p| p[2])
                .unwrap()
        };
        assert!(
            le_z(&tw) > le_z(&flat) + 0.005,
            "{} {}",
            le_z(&tw),
            le_z(&flat)
        );
        // Kök kesit etkilenmez.
        let root_z = |m: &Mesh| {
            m.positions
                .iter()
                .filter(|p| p[1].abs() < 1e-6)
                .map(|p| p[2])
                .fold(f32::MIN, f32::max)
        };
        assert!(approx(root_z(&flat), root_z(&tw), 1e-5));
    }

    #[test]
    fn trailing_edge_is_a_hard_edge_and_open_te_is_closed() {
        let half = surface_half(&wing(0.5, 0.2, 0.2, 0.0, 0.0));
        // Firar kenarında üst/alt köşeler aynı yerde ama normalleri belirgin farklı.
        let mut found = false;
        for (i, p) in half.positions.iter().enumerate() {
            for (j, q) in half.positions.iter().enumerate().skip(i + 1) {
                let d = (p[0] - q[0]).abs() + (p[1] - q[1]).abs() + (p[2] - q[2]).abs();
                if d < 1e-6 && p[0] < -0.19 && p[1] > 0.2 && p[1] < 0.3 {
                    let n = (half.normals[i], half.normals[j]);
                    let dot = n.0[0] * n.1[0] + n.0[1] * n.1[1] + n.0[2] * n.1[2];
                    if dot < 0.95 {
                        found = true;
                    }
                }
            }
        }
        assert!(found, "firar kenarında sert kenar yok");
        // Açık firar kenarlı (kalın) profil: şerit eklenir, mesh geçerli kalır.
        let mut thick = wing(0.5, 0.2, 0.2, 0.0, 0.0);
        for p in &mut thick.profile {
            p[1] += if p[1] >= 0.0 { 0.01 } else { -0.01 };
        }
        let closed = surface_half(&wing(0.5, 0.2, 0.2, 0.0, 0.0));
        let m = surface_half(&thick);
        assert!(m.is_valid() && m.triangle_count() > closed.triangle_count());
    }

    #[test]
    fn naca4_profile_is_used_and_validated() {
        let p = naca4_profile("2412").unwrap();
        assert!(p.len() > 40);
        assert!(naca4_profile("zz").is_none());
        let t = fallback_profile();
        let ymax = t.iter().map(|q| q[1]).fold(f32::MIN, f32::max);
        let ymin = t.iter().map(|q| q[1]).fold(f32::MAX, f32::min);
        assert!(approx(ymax - ymin, 0.12, 0.005));
    }
}
