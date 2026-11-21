// SPDX-License-Identifier: AGPL-3.0-or-later
//! CAD geometri yardımcıları (FreeCAD'siz, saf Rust): rijit dönüşüm çerçeveleri, profil
//! (airfoil) üst/alt yüzey ara değerleme, içi boş kabuk için iç profil, taşıyıcı yüzey
//! kesitleri, kiriş ekseni ve gövde dönel profili.
//!
//! Montaj yerleşimi bu modüldeki çerçevelerle hesaplanır: her parçanın yerel çerçevesinde
//! adlandırılmış bağlantı noktaları (anchor) vardır; montaj, çocuk parçanın bağlantı
//! çerçevesini ebeveynin bağlantı çerçevesine çakıştırır.

/// Rijit (ya da yansımalı) dönüşüm: `p_global = r · p_local + t`. `r` sütunları yerel
/// eksenlerin global karşılıklarıdır.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub r: [[f64; 3]; 3],
    pub t: [f64; 3],
}

pub type V3 = [f64; 3];

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
pub fn unit(a: V3) -> V3 {
    let n = norm(a);
    if n > 1e-12 { scale(a, 1.0 / n) } else { a }
}

impl Frame {
    pub const IDENTITY: Frame = Frame {
        r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: [0.0, 0.0, 0.0],
    };

    pub fn translation(t: V3) -> Self {
        Frame {
            t,
            ..Frame::IDENTITY
        }
    }

    /// Yerel X, Y, Z eksenlerinin global yönleri ve orijin.
    pub fn from_axes(x: V3, y: V3, z: V3, origin: V3) -> Self {
        Frame {
            r: [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]],
            t: origin,
        }
    }

    /// Z ekseni `z` yönünde olan, X ekseni olabildiğince `x_hint`'e yakın çerçeve.
    pub fn from_z_axis(z: V3, x_hint: V3, origin: V3) -> Self {
        let z = unit(z);
        let mut x = sub(x_hint, scale(z, dot(x_hint, z)));
        if norm(x) < 1e-9 {
            x = sub([0.0, 1.0, 0.0], scale(z, z[1]));
        }
        let x = unit(x);
        let y = cross(z, x);
        Frame::from_axes(x, y, z, origin)
    }

    pub fn rot_z(deg: f64, origin: V3) -> Self {
        let (s, c) = deg.to_radians().sin_cos();
        Frame::from_axes([c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0], origin)
    }

    /// `axis` (0=X, 1=Y, 2=Z) eksenine dik ve orijinden geçen düzleme göre yansıma.
    pub fn reflect(axis: usize) -> Self {
        let mut f = Frame::IDENTITY;
        f.r[axis][axis] = -1.0;
        f
    }

    /// `self ∘ o` (önce `o`, sonra `self`).
    pub fn mul(&self, o: &Frame) -> Frame {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (0..3).map(|k| self.r[i][k] * o.r[k][j]).sum();
            }
        }
        Frame {
            r,
            t: self.apply(o.t),
        }
    }

    pub fn apply_dir(&self, v: V3) -> V3 {
        [
            self.r[0][0] * v[0] + self.r[0][1] * v[1] + self.r[0][2] * v[2],
            self.r[1][0] * v[0] + self.r[1][1] * v[1] + self.r[1][2] * v[2],
            self.r[2][0] * v[0] + self.r[2][1] * v[1] + self.r[2][2] * v[2],
        ]
    }

    pub fn apply(&self, p: V3) -> V3 {
        add(self.apply_dir(p), self.t)
    }

    /// Ortogonal `r` için ters dönüşüm (yansımalı çerçevelerde de geçerli).
    pub fn inverse(&self) -> Frame {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = self.r[j][i];
            }
        }
        let t = Frame { r, t: [0.0; 3] }.apply_dir(self.t);
        Frame {
            r,
            t: scale(t, -1.0),
        }
    }

    pub fn det(&self) -> f64 {
        let r = &self.r;
        r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
            - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
            + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0])
    }

    /// 4x4 satır öncelikli matris (FreeCAD.Matrix 16 değer).
    pub fn matrix16(&self) -> [f64; 16] {
        let r = &self.r;
        let t = &self.t;
        [
            r[0][0], r[0][1], r[0][2], t[0], r[1][0], r[1][1], r[1][2], t[1], r[2][0], r[2][1],
            r[2][2], t[2], 0.0, 0.0, 0.0, 1.0,
        ]
    }

    pub fn is_finite(&self) -> bool {
        self.r.iter().flatten().all(|v| v.is_finite()) && self.t.iter().all(|v| v.is_finite())
    }
}

/// Bağlantı (mate): çocuğun `child_anchor` çerçevesi ebeveynin `parent_anchor` çerçevesine
/// çakışacak şekilde çocuğun global çerçevesi.
pub fn mate(parent_global: &Frame, parent_anchor: &Frame, child_anchor: &Frame) -> Frame {
    parent_global
        .mul(parent_anchor)
        .mul(&child_anchor.inverse())
}

/// Sağ taraf kopyası: global XZ düzlemine göre aynalanmış yerleşim. Parça dosyasında yerel
/// `mirror_axis` düzlemine göre aynalanmış nesne (ya da o düzleme göre simetrik parçanın
/// kendisi) bu çerçeveyle yerleştirildiğinde sol kopyanın tam ayna görüntüsü oluşur.
/// Sonuç her zaman uygun (yansımasız) dönüşümdür, yani App::Link yerleşimi olarak verilebilir.
pub fn mirrored_placement(left: &Frame, mirror_axis: usize) -> Frame {
    Frame::reflect(1)
        .mul(left)
        .mul(&Frame::reflect(mirror_axis))
}

/// Normalize profil (kord 0..1) ve üst/alt yüzeyleri.
#[derive(Clone, Debug)]
pub struct Profile {
    /// FreeCAD'e giden nokta listesi: kapalı (ilk = son), ardışık çift nokta yok.
    pub pts: Vec<[f64; 2]>,
    upper: Vec<[f64; 2]>,
    lower: Vec<[f64; 2]>,
}

fn interp(curve: &[[f64; 2]], x: f64) -> f64 {
    if curve.is_empty() {
        return 0.0;
    }
    if x <= curve[0][0] {
        return curve[0][1];
    }
    for w in curve.windows(2) {
        if x <= w[1][0] {
            let dx = w[1][0] - w[0][0];
            return if dx.abs() < 1e-12 {
                w[1][1]
            } else {
                w[0][1] + (w[1][1] - w[0][1]) * (x - w[0][0]) / dx
            };
        }
    }
    curve[curve.len() - 1][1]
}

impl Profile {
    /// Geçersiz (sonlu olmayan, çok az noktalı) profilde `None`.
    pub fn new(points: &[[f64; 2]]) -> Option<Profile> {
        if points.len() < 5
            || points
                .iter()
                .any(|p| !p[0].is_finite() || !p[1].is_finite())
        {
            return None;
        }
        let mut pts: Vec<[f64; 2]> = Vec::with_capacity(points.len() + 1);
        for p in points {
            if pts
                .last()
                .map(|q: &[f64; 2]| (q[0] - p[0]).abs() + (q[1] - p[1]).abs() > 1e-9)
                .unwrap_or(true)
            {
                pts.push(*p);
            }
        }
        let first = pts[0];
        let last = pts[pts.len() - 1];
        if (first[0] - last[0]).abs() + (first[1] - last[1]).abs() > 1e-9 {
            pts.push(first);
        } else {
            let n = pts.len();
            pts[n - 1] = first;
        }
        if pts.len() < 5 {
            return None;
        }
        let le = pts
            .iter()
            .enumerate()
            .min_by(|a, b| a.1[0].total_cmp(&b.1[0]))
            .map(|(i, _)| i)?;
        let mut a: Vec<[f64; 2]> = pts[..=le].to_vec();
        let mut b: Vec<[f64; 2]> = pts[le..].to_vec();
        if a.len() < 2 || b.len() < 2 {
            return None;
        }
        let mean = |v: &[[f64; 2]]| v.iter().map(|p| p[1]).sum::<f64>() / v.len() as f64;
        if mean(&a) < mean(&b) {
            std::mem::swap(&mut a, &mut b);
        }
        a.sort_by(|p, q| p[0].total_cmp(&q[0]));
        b.sort_by(|p, q| p[0].total_cmp(&q[0]));
        Some(Profile {
            pts,
            upper: a,
            lower: b,
        })
    }

    pub fn yu(&self, x: f64) -> f64 {
        interp(&self.upper, x)
    }
    pub fn yl(&self, x: f64) -> f64 {
        interp(&self.lower, x)
    }
    pub fn thickness(&self, x: f64) -> f64 {
        self.yu(x) - self.yl(x)
    }
    pub fn y_max(&self) -> f64 {
        self.pts
            .iter()
            .map(|p| p[1])
            .fold(f64::NEG_INFINITY, f64::max)
    }
    pub fn y_min(&self) -> f64 {
        self.pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min)
    }

    /// Firar kenarı kapalı mı (üst ve alt yüzey firarda aynı noktada)?
    pub fn te_closed(&self) -> bool {
        let n = self.pts.len();
        n > 1
            && (self.pts[0][0] - self.pts[n - 1][0]).abs()
                + (self.pts[0][1] - self.pts[n - 1][1]).abs()
                < 1e-9
    }

    /// Kosinüs aralıklı az noktalı kopya: üst yüzey firardan hücum kenarına, alt yüzey hücum
    /// kenarından firara, yüzey başına `per_side` aralık. Kapalı firarda son nokta = ilk nokta;
    /// açık firarda liste açık kalır (firar çizgisi ayrıca kapatılır).
    pub fn resampled(&self, per_side: usize) -> Profile {
        let n = per_side.max(4);
        let x_lo = self.upper[0][0].min(self.lower[0][0]);
        let x_hi = self.upper[self.upper.len() - 1][0].max(self.lower[self.lower.len() - 1][0]);
        let xs: Vec<f64> = (0..=n)
            .map(|k| {
                let s = 0.5 * (1.0 - (std::f64::consts::PI * k as f64 / n as f64).cos());
                x_lo + (x_hi - x_lo) * s
            })
            .collect();
        let up: Vec<[f64; 2]> = xs.iter().map(|&x| [x, self.yu(x)]).collect();
        let lo: Vec<[f64; 2]> = xs.iter().map(|&x| [x, self.yl(x)]).collect();
        let mut pts: Vec<[f64; 2]> = up.iter().rev().copied().collect();
        let le_gap = (up[0][1] - lo[0][1]).abs() > 1e-9;
        pts.extend(lo.iter().skip(if le_gap { 0 } else { 1 }).copied());
        if (up[n][1] - lo[n][1]).abs() < 1e-7 {
            let last = pts.len() - 1;
            pts[last] = pts[0];
        }
        Profile {
            pts,
            upper: up,
            lower: lo,
        }
    }

    /// İçi boş kabuk için iç profil (mm, hücum kenarı x=0). Yüzeye dik et kalınlığı `wall`
    /// (eğim düzeltmeli düşey kaydırma); kalınlığın 3·wall altına düştüğü burun ve firar
    /// bölgeleri dolu kalır. Profil çok inceyse `None`. Noktalar `inner_terms` ile aynıdır.
    pub fn inner_polygon(&self, chord: f64, wall: f64, n: usize) -> Option<Vec<[f64; 2]>> {
        if !(chord > 0.0 && wall > 0.0) {
            return None;
        }
        Some(
            self.inner_terms(wall / chord, n)?
                .iter()
                .map(|t| t.eval(chord, wall))
                .collect(),
        )
    }

    /// İç profil noktalarının kord ve et kalınlığına doğrusal bağımlılığı (bkz. `InnerTerm`).
    /// Kord konumları ve dolu kalan burun/firar bölgeleri `tau` = wall / chord ile seçilir.
    pub fn inner_terms(&self, tau: f64, n: usize) -> Option<Vec<InnerTerm>> {
        self.inner_terms_up_to(tau, n, None)
    }

    /// `inner_terms` ile aynı; `max_x_frac` verildiğinde iç boşluk `xb`'yi bu kord oranıyla
    /// sınırlar, böylece kontrol yüzeyi yuvasının önünde dolu bir arka yalancı kiriş (false spar)
    /// kalır.
    pub fn inner_terms_up_to(
        &self,
        tau: f64,
        n: usize,
        max_x_frac: Option<f64>,
    ) -> Option<Vec<InnerTerm>> {
        if !(tau > 0.0 && tau.is_finite()) {
            return None;
        }
        let x_cap = match max_x_frac {
            Some(m) if m.is_finite() => m.clamp(0.0, 1.0),
            Some(_) => return None,
            None => 1.0,
        };
        let need = 3.0 * tau;
        let samples = 600;
        let xs: Vec<f64> = (1..samples).map(|i| i as f64 / samples as f64).collect();
        let xa = xs
            .iter()
            .copied()
            .find(|&x| x >= 1.5 * tau && x <= x_cap && self.thickness(x) >= need)?;
        let xb = if max_x_frac.is_some() && self.thickness(x_cap) >= need {
            x_cap
        } else {
            xs.iter()
                .rev()
                .copied()
                .find(|&x| x <= x_cap && self.thickness(x) >= need)?
        };
        if xb - xa < 4.0 * tau {
            return None;
        }
        let d = |f: &dyn Fn(f64) -> f64, x: f64| {
            let h = 1e-3;
            let (x0, x1) = ((x - h).max(0.0), (x + h).min(1.0));
            (f(x1) - f(x0)) / (x1 - x0)
        };
        let n = n.max(8);
        let st: Vec<f64> = (0..=n)
            .map(|i| {
                let s = 0.5 * (1.0 - (std::f64::consts::PI * i as f64 / n as f64).cos());
                xa + (xb - xa) * s
            })
            .collect();
        let mut up = Vec::with_capacity(st.len());
        let mut lo = Vec::with_capacity(st.len());
        for &x in &st {
            let su = d(&|x| self.yu(x), x);
            let sl = d(&|x| self.yl(x), x);
            let mid = 0.5 * (self.yu(x) + self.yl(x));
            up.push(InnerTerm {
                x,
                y: self.yu(x),
                w: -(1.0 + su * su).sqrt(),
                mid,
                upper: true,
            });
            lo.push(InnerTerm {
                x,
                y: self.yl(x),
                w: (1.0 + sl * sl).sqrt(),
                mid,
                upper: false,
            });
        }
        let mut poly: Vec<InnerTerm> = up.into_iter().rev().collect();
        poly.extend(lo);
        Some(poly)
    }
}

/// Normalize kontrol yüzeyi profili (tüm noktalar `x >= x_h`; ebeveyn yalancı kirişine girmez).
/// Menteşe ucu `(x_h, y_m)`'den `bevel_deg` (20..60°) açılı pah ile üst/alt yüzeye bağlanır.
pub fn control_surface_profile(
    profile: &Profile,
    x_h: f64,
    bevel_deg: f64,
    samples: usize,
) -> Vec<[f64; 2]> {
    let x_h = if x_h.is_finite() {
        x_h.clamp(0.30, 0.92)
    } else {
        0.75
    };
    let bevel = if bevel_deg.is_finite() {
        bevel_deg.clamp(20.0, 60.0)
    } else {
        45.0
    };
    let y_m = 0.5 * (profile.yu(x_h) + profile.yl(x_h));
    let dx_bev = 0.5 * profile.thickness(x_h).max(0.0) * bevel.to_radians().tan();
    let x_bev_u = (x_h + dx_bev).clamp(x_h + 0.01, 0.94);
    let x_bev_l = (x_h + dx_bev).clamp(x_h + 0.01, 0.94);
    let n = samples.max(4);
    let mut pts = Vec::with_capacity(2 * n + 4);
    pts.push([x_h, y_m]);
    for i in 0..=n {
        let x = x_bev_u + (1.0 - x_bev_u) * (i as f64) / (n as f64);
        pts.push([x, profile.yu(x)]);
    }
    let te_open = (profile.yu(1.0) - profile.yl(1.0)).abs() > 1e-7;
    let start_j = if te_open { 0 } else { 1 };
    for j in start_j..=n {
        let x = 1.0 - (1.0 - x_bev_l) * (j as f64) / (n as f64);
        pts.push([x, profile.yl(x)]);
    }
    pts.push([x_h, y_m]);
    pts
}

/// İç profil noktası: kord `c` ve et kalınlığı `w` için x = c·x, y = c·y + w·w_coef; üst
/// yüzeyde y en az c·mid + w/4, alt yüzeyde en çok c·mid − w/4 (ince bölgede iç profil
/// kendini kesmez). FreeCAD çizim ifadeleri aynı formülü kullanır.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InnerTerm {
    pub x: f64,
    pub y: f64,
    pub w: f64,
    pub mid: f64,
    pub upper: bool,
}

impl InnerTerm {
    pub fn eval(&self, chord: f64, wall: f64) -> [f64; 2] {
        let y = chord * self.y + wall * self.w;
        let lim = chord * self.mid + if self.upper { 0.25 } else { -0.25 } * wall;
        let y = if self.upper { y.max(lim) } else { y.min(lim) };
        [chord * self.x, y]
    }
}

/// Taşıyıcı yüzeyin bir yarısı. Yerel çerçeve: X kord (firara doğru), Y kalınlık, Z açıklık
/// (kökten uca); kök hücum kenarı orijin. Kesitler doğrusal (iki kesitli loft).
#[derive(Clone, Debug)]
pub struct SurfaceGeom {
    pub profile: Profile,
    pub c_root: f64,
    pub c_tip: f64,
    pub span: f64,
    pub sweep_le_deg: f64,
}

/// Taşıyıcı yüzeyin belirli bir açıklık istasyonundaki kesit yerleşimi.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionPlacement {
    pub chord: f64,
    pub base_x: f64,
    pub base_y: f64,
    pub yaw_rad: f64,
}

/// Kiriş (boru) ekseni: yüzey yerel çerçevesinde başlangıç, yön ve boy (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SparAxis {
    pub start: V3,
    pub dir: V3,
    pub length: f64,
    pub od: f64,
    pub id: f64,
    /// Kök kaburgası (kök kapağı) kalınlığı: kiriş deliği buradan geçer.
    pub root_rib: f64,
    /// Kök kaburgasındaki delik silindiri: başlangıç ve boy (aynı eksen).
    pub hole_start: V3,
    pub hole_len: f64,
}

impl SparAxis {
    /// Kirişin yüzey yerel çerçevesindeki çerçevesi (boru yerel Z ekseni boyunca).
    pub fn frame(&self) -> Frame {
        Frame::from_z_axis(self.dir, [1.0, 0.0, 0.0], self.start)
    }
}

impl SurfaceGeom {
    pub fn chord_at(&self, z: f64) -> f64 {
        let s = (z.abs() / self.span.max(1e-9)).clamp(0.0, 1.0);
        self.c_root + (self.c_tip - self.c_root) * s
    }
    pub fn le_x_at(&self, z: f64) -> f64 {
        z.abs() * self.sweep_le_deg.to_radians().tan()
    }
    /// Kesitteki normalize (x, y) noktasının yerel koordinatı.
    pub fn point(&self, z: f64, x: f64, y: f64) -> V3 {
        let c = self.chord_at(z);
        [self.le_x_at(z) + x * c, y * c, z]
    }
    /// Kesitteki normalize (x, y) noktasının dihedral ve burulma altındaki yerel koordinatı.
    pub fn point_with_attitude(
        &self,
        z: f64,
        x: f64,
        y: f64,
        dihedral_deg: f64,
        twist_deg: f64,
    ) -> V3 {
        let sec = self.section_at(z, dihedral_deg, twist_deg);
        let (sy, cy) = sec.yaw_rad.sin_cos();
        let px = x * sec.chord;
        let py = y * sec.chord;
        [
            sec.base_x + px * cy - py * sy,
            sec.base_y + px * sy + py * cy,
            z,
        ]
    }
    /// Kökteki en büyük üst yüzey yüksekliği [mm].
    pub fn root_top(&self) -> f64 {
        self.profile.y_max() * self.c_root
    }
    pub fn root_half_thickness(&self) -> f64 {
        self.profile.y_max().max(-self.profile.y_min()) * self.c_root
    }

    /// Kiriş ekseni (dihedral ve burulma sıfırken): `spar_axis_with_attitude`'a delege eder.
    pub fn spar_axis(&self, frac: f64, od: f64, id: f64, wall: f64) -> Option<SparAxis> {
        self.spar_axis_with_attitude(frac, od, id, wall, 0.0, 0.0)
    }

    /// Kiriş ekseni: `frac` kord konumunda kalınlık ortası boyunca kök ve uçtaki
    /// `point_with_attitude` noktalarını birleştirir; iki kesitli düz loftta tamamen yüzeyin
    /// içinde kalır. İç boşluğa sığdığı açıklığa kadar uzanır; hiç sığmıyorsa `None`.
    pub fn spar_axis_with_attitude(
        &self,
        frac: f64,
        od: f64,
        id: f64,
        wall: f64,
        dihedral_deg: f64,
        twist_deg: f64,
    ) -> Option<SparAxis> {
        if !(od > 0.0 && od.is_finite() && dihedral_deg.is_finite() && twist_deg.is_finite()) {
            return None;
        }
        let th = self.profile.thickness(frac);
        let mid = 0.5 * (self.profile.yu(frac) + self.profile.yl(frac));
        let c_need = (od + 1.0 + 2.0 * wall) / th.max(1e-6);
        if self.c_root < c_need {
            return None;
        }
        let tip_stop = self.span - wall - 2.0;
        let z_fit = if self.c_tip >= c_need {
            tip_stop
        } else {
            self.span * (self.c_root - c_need) / (self.c_root - self.c_tip)
        };
        let root = self.point_with_attitude(0.0, frac, mid, dihedral_deg, twist_deg);
        let tip = self.point_with_attitude(self.span, frac, mid, dihedral_deg, twist_deg);
        let dir = unit(sub(tip, root));
        if dir[2] <= 1e-6 {
            return None;
        }
        let r = od / 2.0;
        let sin_a = (dir[0] * dir[0] + dir[1] * dir[1]).sqrt();
        let z0 = r * sin_a + 0.2;
        let root_rib = (3.0 * wall).max(2.0 * r * sin_a + 2.0).max(2.0);
        let z1 = z_fit.min(tip_stop) - r * sin_a;
        if z1 <= root_rib + 5.0 {
            return None;
        }
        let s0 = z0 / dir[2];
        let s1 = z1 / dir[2];
        // Delik silindirinin eğik uç yüzleri de kaburganın tamamen dışında kalmalı.
        let hs0 = (-1.0 - r * sin_a) / dir[2];
        let hs1 = (root_rib + 1.0 + r * sin_a) / dir[2];
        Some(SparAxis {
            start: add(root, scale(dir, s0)),
            dir,
            length: s1 - s0,
            od,
            id: if id > 0.0 && id < od { id } else { 0.0 },
            root_rib,
            hole_start: add(root, scale(dir, hs0)),
            hole_len: hs1 - hs0,
        })
    }

    /// `z` açıklık istasyonunda dihedral ve dörtte bir kord etrafındaki burulma ile kesit
    /// yerleşimi. Ara kesitler kök ve uç kesitlerinin doğrusal karışımıdır.
    pub fn section_at(&self, z: f64, dihedral_deg: f64, twist_deg: f64) -> SectionPlacement {
        let s = z.abs();
        let sf = s / self.span.max(1e-9);
        let a = (1.0 - sf) * self.c_root;
        let b = sf * self.c_tip;
        let th = twist_deg.to_radians();
        let (st, ct) = th.sin_cos();
        let chord = (a * a + b * b + 2.0 * a * b * ct).max(0.0).sqrt();
        let base_x = s * self.sweep_le_deg.to_radians().tan() + sf * 0.25 * self.c_tip * (1.0 - ct);
        let base_y = s * dihedral_deg.to_radians().tan() + sf * 0.25 * self.c_tip * st;
        let yaw_rad = -(b * st).atan2(a + b * ct);
        SectionPlacement {
            chord,
            base_x,
            base_y,
            yaw_rad,
        }
    }

    /// Kalınlık ortası çizgisinin `frac` kord konumunda, `z` açıklığındaki üst/alt yüzeyi
    /// (yerel Y) [mm].
    pub fn yu_at(&self, z: f64, frac: f64) -> f64 {
        self.profile.yu(frac) * self.chord_at(z)
    }
    pub fn yl_at(&self, z: f64, frac: f64) -> f64 {
        self.profile.yl(frac) * self.chord_at(z)
    }
}

/// Dairesel cıvata düzeni: `diameter_mm` çapında daire üzerinde `start_angle_deg` açısından
/// başlayarak eşit aralıklı `count` adet `[x, y]` konumu.
pub fn bolt_circle_offsets(diameter_mm: f64, count: usize, start_angle_deg: f64) -> Vec<[f64; 2]> {
    if count == 0 {
        return Vec::new();
    }
    let r = diameter_mm * 0.5;
    (0..count)
        .map(|i| {
            let ang = (start_angle_deg + (i as f64) * 360.0 / (count as f64)).to_radians();
            let (s, c) = ang.sin_cos();
            [r * c, r * s]
        })
        .collect()
}

/// Kare cıvata düzeni: kenar aralığı `spacing_mm` olan 4 köşe `[[-h,-h],[-h,h],[h,-h],[h,h]]`.
pub fn square_pattern_offsets(spacing_mm: f64) -> [[f64; 2]; 4] {
    let h = spacing_mm * 0.5;
    [[-h, -h], [-h, h], [h, -h], [h, h]]
}

/// Dikdörtgen hafifletme / kablo yuvası (2B, alt-sol köşe `(x0, y0)` ve boyutlar).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct RectSlot2d {
    pub x0: f64,
    pub y0: f64,
    pub length: f64,
    pub width: f64,
}

/// Multirotor kolundaki delik ve yuva düzeni (kol yerel X-Y düzleminde).
#[derive(Clone, Debug, PartialEq)]
pub struct ArmHoleLayout {
    pub motor_center_x: f64,
    pub motor_bolts: Vec<[f64; 2]>,
    pub chassis_bolts: Vec<[f64; 2]>,
    pub lightening_slot: Option<RectSlot2d>,
}

/// Multirotor merkez plakasındaki delik düzeni (plaka yerel X-Y düzleminde).
#[derive(Clone, Debug, PartialEq)]
pub struct PlateHoleLayout {
    pub fc_bolts: Vec<[f64; 2]>,
    pub fc_20_bolts: Vec<[f64; 2]>,
    pub arm_bolts: Vec<[f64; 2]>,
    pub standoff_bolts: Vec<[f64; 2]>,
}

/// Motor yuvası plakasındaki delik düzeni (plaka yerel X-Y düzleminde).
#[derive(Clone, Debug, PartialEq)]
pub struct MotorMountHoleLayout {
    pub motor_bolts: Vec<[f64; 2]>,
    pub firewall_bolts: Vec<[f64; 2]>,
}

/// Multirotor kolundaki motor cıvataları, şasi bağlantı delikleri ve hafifletme yuvasını hesaplar.
pub fn compute_arm_hole_layout(
    arm_length_mm: f64,
    width_mm: f64,
    motor_mount_pattern_mm: f64,
    motor_bolt_dia_mm: f64,
    chassis_hole_x0_mm: f64,
    chassis_bolt_spacing_mm: f64,
    chassis_bolt_dia_mm: f64,
) -> ArmHoleLayout {
    let motor_center_x = arm_length_mm - width_mm / 2.0;
    let motor_bolts = bolt_circle_offsets(motor_mount_pattern_mm, 4, 45.0)
        .into_iter()
        .map(|[dx, dy]| [motor_center_x + dx, dy])
        .collect();
    let mut chassis_bolts = vec![[chassis_hole_x0_mm, 0.0]];
    if chassis_bolt_spacing_mm > 1e-6 {
        chassis_bolts.push([chassis_hole_x0_mm + chassis_bolt_spacing_mm, 0.0]);
    }
    let x_ch = chassis_hole_x0_mm + chassis_bolt_spacing_mm;
    let span = (motor_center_x - motor_mount_pattern_mm / 2.0) - x_ch;
    let min_span = 12.0_f64
        .max(4.0 * chassis_bolt_dia_mm)
        .max(4.0 * motor_bolt_dia_mm);
    let lightening_slot = (span > min_span).then(|| RectSlot2d {
        x0: x_ch + 0.2 * span,
        y0: -0.2 * width_mm,
        length: 0.65 * span,
        width: 0.4 * width_mm,
    });
    ArmHoleLayout {
        motor_center_x,
        motor_bolts,
        chassis_bolts,
        lightening_slot,
    }
}

/// Merkez plakadaki uçuş kontrolcü (30.5x30.5 ve 20x20 mm), kol ve aralayıcı dikme
/// deliklerinin konumlarını hesaplar.
pub fn compute_plate_hole_layout(
    fc_mount_pattern_mm: f64,
    fc_20_pattern_mm: f64,
    angles_deg: &[f64],
    arm_hole_r_mm: [f64; 2],
    standoff_r_mm: f64,
    standoff_angles_deg: &[f64],
    is_top_plate: bool,
) -> PlateHoleLayout {
    let fc_bolts = if !is_top_plate && fc_mount_pattern_mm.is_finite() && fc_mount_pattern_mm > 0.0
    {
        square_pattern_offsets(fc_mount_pattern_mm).to_vec()
    } else {
        Vec::new()
    };
    let fc_20_bolts = if !is_top_plate && fc_20_pattern_mm.is_finite() && fc_20_pattern_mm > 0.0 {
        square_pattern_offsets(fc_20_pattern_mm).to_vec()
    } else {
        Vec::new()
    };
    let mut arm_bolts = Vec::new();
    if !is_top_plate {
        let has_second = (arm_hole_r_mm[1] - arm_hole_r_mm[0]).abs() > 1e-6;
        arm_bolts.reserve(angles_deg.len() * if has_second { 2 } else { 1 });
        for &ang_deg in angles_deg {
            let (sin_a, cos_a) = ang_deg.to_radians().sin_cos();
            arm_bolts.push([arm_hole_r_mm[0] * cos_a, arm_hole_r_mm[0] * sin_a]);
            if has_second {
                arm_bolts.push([arm_hole_r_mm[1] * cos_a, arm_hole_r_mm[1] * sin_a]);
            }
        }
    }
    let standoff_bolts = if standoff_r_mm.is_finite() && standoff_r_mm > 0.0 {
        standoff_angles_deg
            .iter()
            .filter(|a| a.is_finite())
            .map(|&ang_deg| {
                let (sin_a, cos_a) = ang_deg.to_radians().sin_cos();
                [standoff_r_mm * cos_a, standoff_r_mm * sin_a]
            })
            .collect()
    } else {
        Vec::new()
    };
    PlateHoleLayout {
        fc_bolts,
        fc_20_bolts,
        arm_bolts,
        standoff_bolts,
    }
}

/// Motor yuvasındaki motor ve firewall cıvata konumlarını hesaplar.
/// `bolt_phase_deg`: motor cıvata dairesi başlangıç açısı (sabit kanat firewall: `0.0`,
/// multirotor kolu motor tablasıyla eş eksenli: `45.0`).
pub fn compute_motor_mount_hole_layout(
    motor_bolt_pattern_mm: f64,
    firewall_bolt_spacing_mm: f64,
    bolt_phase_deg: f64,
) -> MotorMountHoleLayout {
    let phase = if bolt_phase_deg.is_finite() {
        bolt_phase_deg
    } else {
        0.0
    };
    MotorMountHoleLayout {
        motor_bolts: bolt_circle_offsets(motor_bolt_pattern_mm, 4, phase),
        firewall_bolts: square_pattern_offsets(firewall_bolt_spacing_mm).to_vec(),
    }
}

/// Gövde dönel profili: (x, r) kırık çizgisi, x artan; burun yüzü x=0'da düz (firewall),
/// kuyruk yüzü x=L'de düz. Doğrusal parçalar sayesinde her x'teki yarıçap kesin bilinir.
#[derive(Clone, Debug)]
pub struct FuseProfile {
    pub pts: Vec<[f64; 2]>,
}

impl FuseProfile {
    /// `nose_r`: burun yüzü yarıçapı, `r`: en büyük yarıçap, `tail_r`: kuyruk yüzü yarıçapı.
    pub fn new(
        length: f64,
        r: f64,
        nose_r: f64,
        tail_r: f64,
        nose_ratio: f64,
        tail_ratio: f64,
    ) -> Self {
        let ln = length * nose_ratio;
        let x_tail = length * (1.0 - tail_ratio);
        let mut pts = Vec::new();
        let k = 5;
        for i in 0..=k {
            let s = i as f64 / k as f64;
            // Elips çeyreğine yakın burun
            let x = ln * s;
            let rr = nose_r + (r - nose_r) * (1.0 - (1.0 - s) * (1.0 - s)).sqrt();
            pts.push([x, rr]);
        }
        pts.push([x_tail, r]);
        pts.push([length, tail_r]);
        Self { pts }
    }

    pub fn length(&self) -> f64 {
        self.pts.last().map(|p| p[0]).unwrap_or(0.0)
    }

    pub fn r_at(&self, x: f64) -> f64 {
        interp(&self.pts, x)
    }

    /// Affine combination `[w_nose, w_max, w_tail]` (summing to 1.0) matching `r_at(frac * length)`
    /// for parametric CAD expressions (`nose_r`, `diameter / 2`, `tail_r`).
    pub fn r_weights_at_frac(frac: f64, nose_ratio: f64, tail_ratio: f64) -> [f64; 3] {
        let nr = if nose_ratio.is_finite() {
            nose_ratio.clamp(0.0, 1.0)
        } else {
            0.25
        };
        let tr = if tail_ratio.is_finite() {
            tail_ratio.clamp(0.0, 1.0)
        } else {
            0.35
        };
        let f = if frac.is_finite() {
            frac.clamp(0.0, 1.0)
        } else {
            0.0
        };
        const K: usize = 5;
        let mut knots: Vec<(f64, [f64; 3])> = Vec::with_capacity(K + 3);
        for i in 0..=K {
            let s = i as f64 / K as f64;
            let q = (1.0 - (1.0 - s) * (1.0 - s)).sqrt();
            knots.push((nr * s, [1.0 - q, q, 0.0]));
        }
        knots.push((1.0 - tr, [0.0, 1.0, 0.0]));
        knots.push((1.0, [0.0, 0.0, 1.0]));
        if f <= knots[0].0 {
            return knots[0].1;
        }
        for w in knots.windows(2) {
            if f <= w[1].0 {
                let dx = w[1].0 - w[0].0;
                let t = if dx.abs() < 1e-12 {
                    1.0
                } else {
                    (f - w[0].0) / dx
                };
                return [
                    w[0].1[0] + (w[1].1[0] - w[0].1[0]) * t,
                    w[0].1[1] + (w[1].1[1] - w[0].1[1]) * t,
                    w[0].1[2] + (w[1].1[2] - w[0].1[2]) * t,
                ];
            }
        }
        knots[knots.len() - 1].1
    }

    /// [x0, x1] aralığındaki en küçük yarıçap.
    pub fn r_min(&self, x0: f64, x1: f64) -> f64 {
        let mut m = self.r_at(x0).min(self.r_at(x1));
        for p in &self.pts {
            if p[0] > x0 && p[0] < x1 {
                m = m.min(p[1]);
            }
        }
        m
    }
    pub fn r_max(&self, x0: f64, x1: f64) -> f64 {
        let mut m = self.r_at(x0).max(self.r_at(x1));
        for p in &self.pts {
            if p[0] > x0 && p[0] < x1 {
                m = m.max(p[1]);
            }
        }
        m
    }

    /// İç (boşluk) profili: her doğru parça `wall` kadar içe kaydırılır, uç kapaklar `wall`.
    pub fn inner(&self, wall: f64) -> Vec<[f64; 2]> {
        let n = self.pts.len();
        let l = self.length();
        let lines: Vec<([f64; 2], [f64; 2])> = (0..n - 1)
            .map(|i| {
                let a = self.pts[i];
                let b = self.pts[i + 1];
                let d = [b[0] - a[0], b[1] - a[1]];
                let len = (d[0] * d[0] + d[1] * d[1]).sqrt().max(1e-12);
                let d = [d[0] / len, d[1] / len];
                let nrm = [d[1], -d[0]];
                ([a[0] + wall * nrm[0], a[1] + wall * nrm[1]], d)
            })
            .collect();
        let at_x = |line: &([f64; 2], [f64; 2]), x: f64| -> [f64; 2] {
            let (p, d) = line;
            if d[0].abs() < 1e-12 {
                [x, p[1]]
            } else {
                [x, p[1] + d[1] * (x - p[0]) / d[0]]
            }
        };
        let mut out = vec![at_x(&lines[0], wall)];
        for w in lines.windows(2) {
            let (p1, d1) = w[0];
            let (p2, d2) = w[1];
            let cr = d1[0] * d2[1] - d1[1] * d2[0];
            if cr.abs() < 1e-9 {
                out.push(p2);
            } else {
                let t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / cr;
                out.push([p1[0] + t * d1[0], p1[1] + t * d1[1]]);
            }
        }
        out.push(at_x(&lines[n - 2], l - wall));
        for p in &mut out {
            p[1] = p[1].max(0.5);
        }
        out
    }
}

/// Çok istasyonlu gövde loftu için gövde boyu oranları (burundan kuyruğa).
pub const FUSELAGE_STATION_FRACS: [f64; 8] = [0.0, 0.05, 0.12, 0.25, 0.45, 0.65, 0.82, 1.0];

/// Gövde üst güvertesindeki kanopi / aviyonik kapağı kesimi parametreleri (mm).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct CanopyHatch {
    pub x0: f64,
    pub x1: f64,
    pub half_width: f64,
    pub z_floor: f64,
    pub corner_r: f64,
}

impl CanopyHatch {
    pub fn is_finite(&self) -> bool {
        [
            self.x0,
            self.x1,
            self.half_width,
            self.z_floor,
            self.corner_r,
        ]
        .iter()
        .all(|v| v.is_finite())
            && self.x1 > self.x0
            && self.half_width > 0.0
            && self.corner_r >= 0.0
    }
}

/// Gövde kesiti birim konturu `[u, v]` (y/r, z/r): alt merkezde (`t = -PI/2`) kapalı simetrik
/// halka; üst taç noktası `v = +1.0` (`t = +PI/2`) değerinde korunur.
pub fn fuselage_contour_unit_points(cabin_blend: f64, n: usize) -> Vec<[f64; 2]> {
    let n = n.max(4);
    let blend = if cabin_blend.is_finite() {
        cabin_blend.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut pts = Vec::with_capacity(n + 1);
    for j in 0..n {
        let t = -std::f64::consts::FRAC_PI_2 + std::f64::consts::TAU * (j as f64) / (n as f64);
        let (s, c) = t.sin_cos();
        let belly = 0.5 * (1.0 - s);
        let u = c * (1.0 - 0.04 * blend + 0.08 * blend * s * s * belly);
        let v = s + 0.14 * blend * belly * belly;
        pts.push([u, v]);
    }
    pts.push(pts[0]);
    pts
}

/// Gövde boyu oranı `frac` için kabin düztaban karışım katsayısı (0..1): burun/kuyrukta
/// `0.0` (dairesel), kabinde `1.0`, geçişlerde `sin^2` / `cos^2` eğrileriyle yumuşak geçiş.
pub fn fuselage_cabin_blend(frac: f64, nose_ratio: f64, tail_ratio: f64) -> f64 {
    if !frac.is_finite() || frac <= 0.0 || frac >= 1.0 {
        return 0.0;
    }
    let nr = if nose_ratio.is_finite() {
        nose_ratio.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let tr = if tail_ratio.is_finite() {
        tail_ratio.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let tail_start = (1.0 - tr).max(nr);
    if nr > 1e-9 && frac < nr {
        let s = (std::f64::consts::FRAC_PI_2 * (frac / nr)).sin();
        s * s
    } else if tr > 1e-9 && frac > tail_start {
        let denom = (1.0 - tail_start).max(1e-9);
        let u = ((frac - tail_start) / denom).clamp(0.0, 1.0);
        let c = (std::f64::consts::FRAC_PI_2 * u).cos();
        c * c
    } else {
        1.0
    }
}

/// Alt gövde kabuğu (`t in [-PI/2 .. 0]`) boyunca yatay uzaklık `|y| = y_abs` konumundaki
/// alt yüzey `z` koordinatını [mm] doğrusal ara değerlemeyle döndürür.
pub fn fuselage_hull_z_at(r: f64, cabin_blend: f64, y_abs: f64) -> Option<f64> {
    if !(r.is_finite() && r > 0.0 && y_abs.is_finite() && y_abs >= 0.0) {
        return None;
    }
    let blend = if cabin_blend.is_finite() {
        cabin_blend.clamp(0.0, 1.0)
    } else {
        0.0
    };
    const STEPS: usize = 128;
    let mut samples = Vec::with_capacity(STEPS + 1);
    for i in 0..=STEPS {
        if i == 0 {
            samples.push([0.0, r * (-1.0 + 0.14 * blend)]);
            continue;
        }
        let t = -std::f64::consts::FRAC_PI_2
            + std::f64::consts::FRAC_PI_2 * (i as f64) / (STEPS as f64);
        let (s, c) = t.sin_cos();
        let belly = 0.5 * (1.0 - s);
        let u = c * (1.0 - 0.04 * blend + 0.08 * blend * s * s * belly);
        let v = s + 0.14 * blend * belly * belly;
        samples.push([r * u, r * v]);
    }
    let y_max = samples.last()?.first().copied()?;
    if y_abs > y_max {
        return None;
    }
    if y_abs <= samples[0][0] {
        return Some(samples[0][1]);
    }
    for w in samples.windows(2) {
        if y_abs <= w[1][0] {
            let dy = w[1][0] - w[0][0];
            return Some(if dy.abs() < 1e-12 {
                w[1][1]
            } else {
                w[0][1] + (w[1][1] - w[0][1]) * (y_abs - w[0][0]) / dy
            });
        }
    }
    Some(samples.last()?[1])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-9, "{a} vs {b}");
    }

    #[test]
    fn frame_inverse_and_mate() {
        let f = Frame::from_axes(
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, -1.0, 0.0],
            [10.0, 2.0, 3.0],
        );
        assert!((f.det() - 1.0).abs() < 1e-12);
        let p = [1.0, 2.0, 3.0];
        let q = f.inverse().apply(f.apply(p));
        for i in 0..3 {
            near(p[i], q[i]);
        }
        // Mate: çocuk bağlantısı ebeveyn bağlantısına çakışır.
        let pa = Frame::translation([5.0, 0.0, 0.0]);
        let ca = Frame::rot_z(90.0, [1.0, 1.0, 0.0]);
        let child = mate(&f, &pa, &ca);
        let a = child.mul(&ca);
        let b = f.mul(&pa);
        for i in 0..3 {
            near(a.t[i], b.t[i]);
            for j in 0..3 {
                near(a.r[i][j], b.r[i][j]);
            }
        }
    }

    #[test]
    fn mirrored_placement_is_proper_and_reflects() {
        let left = Frame::from_axes(
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, -1.0, 0.0],
            [200.0, 0.0, 0.0],
        );
        let right = mirrored_placement(&left, 2);
        assert!((right.det() - 1.0).abs() < 1e-12);
        // Ayna nesnesindeki nokta (x, y, -z) sağda (x, +z, y) konumuna gelmeli.
        let p_left = left.apply([10.0, 2.0, 300.0]);
        let p_right = right.apply([10.0, 2.0, -300.0]);
        near(p_left[0], p_right[0]);
        near(p_left[1], -p_right[1]);
        near(p_left[2], p_right[2]);
    }

    #[test]
    fn profile_split_and_inner() {
        let pts = crate::cad::airfoil::generate_naca4_points("2412", 100, true).unwrap();
        let pr = Profile::new(&pts).unwrap();
        assert!((pr.thickness(0.3) - 0.12).abs() < 0.01);
        assert!(pr.yu(0.3) > pr.yl(0.3));
        let inner = pr.inner_polygon(240.0, 0.5, 40).unwrap();
        // İç profil dış profilin içinde ve et kalınlığı kadar uzakta.
        for q in &inner {
            let x = q[0] / 240.0;
            assert!(q[1] <= pr.yu(x) * 240.0 - 0.3, "{q:?}");
            assert!(q[1] >= pr.yl(x) * 240.0 + 0.3, "{q:?}");
        }
        // Çok ince profil/kalın duvar: kabuk yok.
        assert!(pr.inner_polygon(10.0, 2.0, 40).is_none());
        assert!(Profile::new(&[[0.0, f64::NAN]; 8]).is_none());
    }

    #[test]
    fn resampled_profile_keeps_shape_and_te() {
        let pts = crate::cad::airfoil::generate_naca4_points("2412", 100, true).unwrap();
        let pr = Profile::new(&pts).unwrap();
        let rs = pr.resampled(16);
        assert_eq!(rs.pts.len(), 33);
        assert!(rs.te_closed());
        for i in 1..20 {
            let x = i as f64 / 20.0;
            assert!((rs.thickness(x) - pr.thickness(x)).abs() < 2e-3, "x={x}");
        }
        // Açık firar: liste açık kalır.
        let mut open = pts.clone();
        open[0][1] += 0.002;
        let n = open.len();
        open[n - 1][1] -= 0.002;
        let ro = Profile::new(&open).unwrap().resampled(16);
        assert!(!ro.te_closed());
        // İç profil terimleri doğrusal: aynı terimlerden iki kord için iki profil.
        let t = rs.inner_terms(0.5 / 150.0, 12).unwrap();
        let a = t[5].eval(150.0, 0.5);
        let b = t[5].eval(300.0, 0.5);
        assert!((b[0] - 2.0 * a[0]).abs() < 1e-9);
        // Üst kord sınırı (kontrol yüzeyi kesiti önünde arka yalancı kiriş)
        let capped = rs.inner_terms_up_to(0.5 / 150.0, 12, Some(0.70)).unwrap();
        assert!(capped.iter().all(|term| term.x <= 0.70 + 1e-9));
        near(capped.last().unwrap().x, 0.70);
    }

    #[test]
    fn spar_axis_stays_inside_and_starts_past_root() {
        let pts = crate::cad::airfoil::generate_naca4_points("2412", 100, true).unwrap();
        let s = SurfaceGeom {
            profile: Profile::new(&pts).unwrap(),
            c_root: 240.0,
            c_tip: 160.0,
            span: 800.0,
            sweep_le_deg: 20.0,
        };
        let a = s.spar_axis(0.25, 10.0, 8.0, 0.5).unwrap();
        assert!(a.start[2] > 0.0 && a.root_rib > a.start[2]);
        // Delik kaburgayı eğik uçlarıyla birlikte tamamen geçer.
        let sin_a = (a.dir[0].powi(2) + a.dir[1].powi(2)).sqrt();
        let hole_end = add(a.hole_start, scale(a.dir, a.hole_len));
        assert!(a.hole_start[2] + 5.0 * sin_a < 0.0);
        assert!(hole_end[2] - 5.0 * sin_a > a.root_rib);
        let end = add(a.start, scale(a.dir, a.length));
        assert!(end[2] < s.span);
        // Kiriş ucu dörtte bir kord çizgisi üzerinde.
        let x_qc = s.le_x_at(end[2]) + 0.25 * s.chord_at(end[2]);
        assert!((end[0] - x_qc).abs() < 1.0);
    }

    #[test]
    fn spar_axis_with_attitude_tracks_dihedral_and_twist() {
        let pts = crate::cad::airfoil::generate_naca4_points("2412", 60, true).unwrap();
        let s = SurfaceGeom {
            profile: Profile::new(&pts).unwrap(),
            c_root: 250.0,
            c_tip: 150.0,
            span: 800.0,
            sweep_le_deg: 5.0,
        };
        let flat = s.spar_axis(0.25, 10.0, 8.0, 0.5).unwrap();
        let flat_zero = s
            .spar_axis_with_attitude(0.25, 10.0, 8.0, 0.5, 0.0, 0.0)
            .unwrap();
        assert_eq!(flat, flat_zero);

        let (dh, tw) = (3.0, -2.0);
        let att = s
            .spar_axis_with_attitude(0.25, 10.0, 8.0, 0.5, dh, tw)
            .unwrap();
        let mid = 0.5 * (s.profile.yu(0.25) + s.profile.yl(0.25));
        let end = add(att.start, scale(att.dir, att.length));
        let expected_y = s.point_with_attitude(end[2], 0.25, mid, dh, tw)[1];
        assert!(
            (end[1] - expected_y).abs() < 1e-6,
            "{} vs {expected_y}",
            end[1]
        );
        assert!(end[1] > flat.start[1] + 20.0);
        assert!(
            s.spar_axis_with_attitude(0.25, 10.0, 8.0, 0.5, f64::NAN, tw)
                .is_none()
        );
    }

    #[test]
    fn fuse_profile_inner_offset() {
        let f = FuseProfile::new(900.0, 55.0, 25.0, 16.0, 0.25, 0.35);
        near(f.r_at(400.0), 55.0);
        assert!(f.r_at(0.0) == 25.0 && f.r_at(900.0) == 16.0);
        let inner = f.inner(0.5);
        assert_eq!(inner.len(), f.pts.len());
        near(inner[0][0], 0.5);
        near(inner[inner.len() - 1][0], 899.5);
        // Silindirik bölümde iç yarıçap tam wall kadar küçük.
        near(interp(&inner, 400.0), 54.5);
        for &frac in &FUSELAGE_STATION_FRACS {
            let w = FuseProfile::r_weights_at_frac(frac, 0.25, 0.35);
            near(w[0] + w[1] + w[2], 1.0);
            near(
                w[0] * 25.0 + w[1] * 55.0 + w[2] * 16.0,
                f.r_at(frac * 900.0),
            );
        }
    }

    #[test]
    fn fuselage_contour_preserves_crown_symmetry_and_belly_lookup() {
        assert_eq!(FUSELAGE_STATION_FRACS[0], 0.0);
        assert_eq!(FUSELAGE_STATION_FRACS[7], 1.0);
        for blend in [0.0, 0.5, 1.0] {
            let pts = fuselage_contour_unit_points(blend, 16);
            assert_eq!(pts.len(), 17);
            near(pts[0][0], pts[16][0]);
            near(pts[0][1], pts[16][1]);
            // Top crown at j = 8 (t = +PI/2) preserves exact v = +1.0
            near(pts[8][0], 0.0);
            near(pts[8][1], 1.0);
            // Symmetric left/right
            for j in 1..8 {
                near(pts[j][0], -pts[16 - j][0]);
                near(pts[j][1], pts[16 - j][1]);
            }
            // Flattened belly rises with cabin blend
            let expected_bot = -1.0 + 0.14 * blend;
            near(pts[0][1], expected_bot);
        }
        // Cabin blend ramps smoothly from 0 at nose/tail to 1 in mid cabin
        near(fuselage_cabin_blend(0.0, 0.25, 0.35), 0.0);
        near(fuselage_cabin_blend(1.0, 0.25, 0.35), 0.0);
        near(fuselage_cabin_blend(0.125, 0.25, 0.35), 0.5);
        near(fuselage_cabin_blend(0.25, 0.25, 0.35), 1.0);
        near(fuselage_cabin_blend(0.50, 0.25, 0.35), 1.0);
        near(fuselage_cabin_blend(0.65, 0.25, 0.35), 1.0);
        near(fuselage_cabin_blend(0.825, 0.25, 0.35), 0.5);

        // Hull z lookup matches circle at blend = 0 and flattened belly at blend = 1
        let z0 = fuselage_hull_z_at(50.0, 0.0, 30.0).unwrap();
        assert!((z0 + 40.0).abs() < 1e-2, "z0={z0}");
        let z_bot_1 = fuselage_hull_z_at(50.0, 1.0, 0.0).unwrap();
        near(z_bot_1, -50.0 * 0.86);
        assert!(fuselage_hull_z_at(50.0, 1.0, 49.0).is_none());
        assert!(fuselage_hull_z_at(50.0, 1.0, -1.0).is_none());
        assert!(fuselage_hull_z_at(0.0, 1.0, 0.0).is_none());
    }

    #[test]
    fn control_surface_profile_stays_aft_of_hinge_with_bevel() {
        let pts = crate::cad::airfoil::generate_naca4_points("2412", 80, true).unwrap();
        let pr = Profile::new(&pts).unwrap();
        for bevel in [20.0, 45.0, 60.0] {
            let cs = control_surface_profile(&pr, 0.75, bevel, 8);
            assert!(cs.len() >= 10);
            near(cs[0][0], cs.last().unwrap()[0]);
            near(cs[0][1], cs.last().unwrap()[1]);
            near(cs[0][0], 0.75);
            for &[x, _y] in &cs {
                assert!(x >= 0.75 - 1e-12, "intrudes ahead of hinge at x={x}");
            }
            assert!(cs.iter().any(|&[x, _]| (x - 1.0).abs() < 1e-9));
        }
        // Open trailing edge keeps vertical trailing edge segment
        let mut open = pts;
        open[0][1] += 0.002;
        let last = open.len() - 1;
        open[last][1] -= 0.002;
        let pr_open = Profile::new(&open).unwrap();
        let cs_open = control_surface_profile(&pr_open, 0.75, 45.0, 8);
        assert_eq!(cs_open.len(), 20);
    }

    #[test]
    fn surface_section_at_flat_dihedral_and_twist() {
        let pts = crate::cad::airfoil::generate_naca4_points("2412", 40, true).unwrap();
        let s = SurfaceGeom {
            profile: Profile::new(&pts).unwrap(),
            c_root: 240.0,
            c_tip: 160.0,
            span: 800.0,
            sweep_le_deg: 15.0,
        };
        // Düz yüzey (dihedral = 0, burulma = 0)
        for z in [0.0, 240.0, 800.0, -240.0] {
            let p = s.section_at(z, 0.0, 0.0);
            near(p.chord, s.chord_at(z));
            near(p.base_x, s.le_x_at(z));
            near(p.base_y, 0.0);
            near(p.yaw_rad, 0.0);
        }
        // Yalnızca dihedral: base_y = |z| * tan(dihedral)
        for z in [0.0, 400.0, 800.0] {
            let p = s.section_at(z, 5.0, 0.0);
            near(p.chord, s.chord_at(z));
            near(p.base_x, s.le_x_at(z));
            near(p.base_y, z.abs() * 5.0_f64.to_radians().tan());
            near(p.yaw_rad, 0.0);
        }
        // Dörtte bir kord etrafında burulma + dihedral: ara istasyonda çeyrek kord doğrusu korunur
        let (dh, tw) = (3.5, -4.0);
        let tip = s.section_at(s.span, dh, tw);
        near(tip.chord, s.c_tip);
        near(tip.yaw_rad, -tw.to_radians());
        for z in [0.0, 200.0, 400.0, 800.0] {
            let sf = z / s.span;
            let sec = s.section_at(z, dh, tw);
            let qx = sec.base_x + 0.25 * sec.chord * sec.yaw_rad.cos();
            let qy = sec.base_y + 0.25 * sec.chord * sec.yaw_rad.sin();
            let qx_line = (1.0 - sf) * 0.25 * s.c_root + sf * (s.le_x_at(s.span) + 0.25 * s.c_tip);
            let qy_line = z * dh.to_radians().tan();
            near(qx, qx_line);
            near(qy, qy_line);
        }
    }

    #[test]
    fn arm_hole_layout_patterns_clearances_and_short_arm() {
        for (pattern, width) in [(16.0, 24.0), (19.0, 28.0), (25.0, 34.0)] {
            let l = compute_arm_hole_layout(160.0, width, pattern, 3.0, 7.5, 15.0, 3.0);
            near(l.motor_center_x, 160.0 - width / 2.0);
            assert_eq!(l.motor_bolts.len(), 4);
            for &[x, y] in &l.motor_bolts {
                let r = (x - l.motor_center_x).hypot(y);
                near(r, pattern / 2.0);
                assert!(
                    r + 1.5 < width / 2.0,
                    "pattern={pattern}: bolt radius {r} exceeds pad radius {}",
                    width / 2.0
                );
            }
            assert_eq!(l.chassis_bolts, vec![[7.5, 0.0], [22.5, 0.0]]);
            let slot = l.lightening_slot.expect("normal arm has slot");
            let max_ch_edge = l
                .chassis_bolts
                .iter()
                .map(|p| p[0] + 1.5)
                .fold(f64::NEG_INFINITY, f64::max);
            let min_motor_edge = l
                .motor_bolts
                .iter()
                .map(|p| p[0] - 1.5)
                .fold(f64::INFINITY, f64::min);
            assert!(slot.x0 > max_ch_edge, "slot overlaps chassis bolts");
            assert!(
                slot.x0 + slot.length < min_motor_edge,
                "slot overlaps motor bolts"
            );
            assert!(slot.y0 > -width / 2.0 && slot.y0 + slot.width < width / 2.0);
        }

        // Exact min_span threshold boundary tests (strictly > min_span)
        // With w=24, pattern=16, ch_x0=7.5, ch_s=15.0: x_ch=22.5, motor_front = arm_len - 20.0
        // => span = arm_len - 42.5; min_span = max(12.0, 4*3.0, 4*3.0) = 12.0 => arm_len = 54.5
        let at_exact = compute_arm_hole_layout(54.5, 24.0, 16.0, 3.0, 7.5, 15.0, 3.0);
        assert!(at_exact.lightening_slot.is_none());
        let just_above = compute_arm_hole_layout(54.51, 24.0, 16.0, 3.0, 7.5, 15.0, 3.0);
        assert!(just_above.lightening_slot.is_some());

        // Bolt-governed min_span: 4 * 4.0 = 16.0 => exact threshold at arm_len = 42.5 + 16.0 = 58.5
        let at_bolt_min = compute_arm_hole_layout(58.5, 24.0, 16.0, 4.0, 7.5, 15.0, 3.0);
        assert!(at_bolt_min.lightening_slot.is_none());
        let above_bolt_min = compute_arm_hole_layout(58.51, 24.0, 16.0, 4.0, 7.5, 15.0, 3.0);
        assert!(above_bolt_min.lightening_slot.is_some());

        // Sıfır aralık: tek şasi deliği
        let one_bolt = compute_arm_hole_layout(120.0, 24.0, 16.0, 3.0, 7.5, 0.0, 3.0);
        assert_eq!(one_bolt.chassis_bolts, vec![[7.5, 0.0]]);
    }

    #[test]
    fn plate_and_motor_mount_hole_layouts() {
        let angles = [45.0, 135.0, 225.0, 315.0];
        let mid_angles = [90.0, 180.0, 270.0, 360.0];
        let p2 =
            compute_plate_hole_layout(30.5, 20.0, &angles, [26.5, 33.0], 31.5, &mid_angles, false);
        assert_eq!(p2.fc_bolts.len(), 4);
        assert_eq!(p2.fc_20_bolts.len(), 4);
        assert_eq!(p2.arm_bolts.len(), 8);
        assert_eq!(p2.standoff_bolts.len(), 4);
        assert_eq!(
            p2.fc_bolts,
            vec![
                [-15.25, -15.25],
                [-15.25, 15.25],
                [15.25, -15.25],
                [15.25, 15.25],
            ]
        );
        assert_eq!(
            p2.fc_20_bolts,
            vec![[-10.0, -10.0], [-10.0, 10.0], [10.0, -10.0], [10.0, 10.0],]
        );
        let top =
            compute_plate_hole_layout(30.5, 20.0, &angles, [26.5, 33.0], 31.5, &mid_angles, true);
        assert!(top.fc_bolts.is_empty());
        assert!(top.fc_20_bolts.is_empty());
        assert!(top.arm_bolts.is_empty());
        assert_eq!(top.standoff_bolts.len(), 4);

        let p1 = compute_plate_hole_layout(20.0, 0.0, &angles, [21.5, 21.5], 0.0, &[], false);
        assert_eq!(p1.arm_bolts.len(), 4);
        assert!(p1.fc_20_bolts.is_empty());
        assert!(p1.standoff_bolts.is_empty());

        let mm = compute_motor_mount_hole_layout(19.0, 40.0, 0.0);
        assert_eq!(mm.motor_bolts.len(), 4);
        for &[x, y] in &mm.motor_bolts {
            near(x.hypot(y), 9.5);
        }
        assert_eq!(
            mm.firewall_bolts,
            vec![[-20.0, -20.0], [-20.0, 20.0], [20.0, -20.0], [20.0, 20.0]]
        );
    }

    #[test]
    fn mr_arm_and_motor_mount_bolts_align_coaxially() {
        for (arm_len, width, pattern) in [
            (125.0, 24.0, 16.0),
            (160.0, 28.0, 19.0),
            (220.0, 34.0, 25.0),
        ] {
            let arm = compute_arm_hole_layout(arm_len, width, pattern, 3.0, 7.5, 15.0, 3.0);
            let mount = compute_motor_mount_hole_layout(pattern, width - 8.0, 45.0);
            assert_eq!(arm.motor_bolts.len(), 4);
            assert_eq!(mount.motor_bolts.len(), 4);

            // Place arm at an arbitrary assembly angle and mate motor mount on its pad.
            let arm_frame = Frame::rot_z(45.0, [20.0, 20.0, 2.5]);
            let pad = Frame::translation([arm.motor_center_x, 0.0, 4.0]);
            let mount_frame = mate(&arm_frame, &pad, &Frame::IDENTITY);

            let arm_global: Vec<[f64; 2]> = arm
                .motor_bolts
                .iter()
                .map(|&[x, y]| {
                    let g = arm_frame.apply([x, y, 0.0]);
                    [g[0], g[1]]
                })
                .collect();
            let mount_global: Vec<[f64; 2]> = mount
                .motor_bolts
                .iter()
                .map(|&[x, y]| {
                    let g = mount_frame.apply([x, y, 0.0]);
                    [g[0], g[1]]
                })
                .collect();

            for (a, m) in arm_global.iter().zip(&mount_global) {
                near(a[0], m[0]);
                near(a[1], m[1]);
            }
        }
    }

    #[test]
    fn plate_standoff_fc_and_arm_clearances_across_4_6_8_arms() {
        let mut arm_configs: Vec<(Vec<f64>, f64)> = Vec::new();
        for n in [4usize, 6, 8] {
            let step = 360.0 / n as f64;
            arm_configs.push(((0..n).map(|i| step * (0.5 + i as f64)).collect(), 28.0));
            arm_configs.push(((0..n).map(|i| step * i as f64).collect(), 24.0));
        }
        arm_configs.push((vec![35.0, 145.0, 215.0, 325.0], 24.0)); // H-frame 4 arms

        for (angles, arm_w) in arm_configs {
            let mut sorted = angles.clone();
            sorted.sort_by(f64::total_cmp);
            let mut min_gap = 360.0 - (sorted[sorted.len() - 1] - sorted[0]);
            for w in sorted.windows(2) {
                min_gap = min_gap.min(w[1] - w[0]);
            }
            let half_gap = (min_gap / 2.0).clamp(5.0, 90.0);
            let r_root = (arm_w / 2.0) / half_gap.to_radians().tan() + 2.0;
            let plate_r =
                ((arm_w / 2.0 + 5.5) / half_gap.to_radians().sin()).max(r_root + 14.0) + 9.0;
            let standoff_r = plate_r - 5.5;
            let mid_angles: Vec<f64> = (0..sorted.len())
                .map(|k| {
                    let a0 = sorted[k];
                    let a1 = if k + 1 < sorted.len() {
                        sorted[k + 1]
                    } else {
                        sorted[0] + 360.0
                    };
                    0.5 * (a0 + a1)
                })
                .collect();
            let ch_x0 = (26.5 - r_root).max(7.5);
            let r_arm_0 = r_root + ch_x0;
            let layout = compute_plate_hole_layout(
                30.5,
                20.0,
                &angles,
                [r_arm_0, r_arm_0 + 6.0],
                standoff_r,
                &mid_angles,
                false,
            );
            // Standoffs clear arms radially by >= 2.5 mm (standoff OD/2 = 3.0 mm)
            for &s_pt in &layout.standoff_bolts {
                for &ang in &angles {
                    let rad = ang.to_radians();
                    let ax = [rad.cos(), rad.sin()];
                    let proj = s_pt[0] * ax[0] + s_pt[1] * ax[1];
                    if proj > r_root {
                        let perp = (s_pt[0] * ax[1] - s_pt[1] * ax[0]).abs();
                        let clear = perp - (arm_w / 2.0 + 3.0);
                        assert!(clear >= 2.5 - 1e-9, "clear={clear} on angles={angles:?}");
                    }
                }
            }
            // 20x20 M2 holes clear 16 mm center hole (r = 8.0) and 30.5x30.5 M3 holes
            for &p20 in &layout.fc_20_bolts {
                let r = p20[0].hypot(p20[1]);
                assert!(
                    r - 1.1 > 8.0 + 2.0,
                    "20x20 hole too close to center hole: {r}"
                );
                for &p30 in &layout.fc_bolts {
                    let d = (p20[0] - p30[0]).hypot(p20[1] - p30[1]);
                    assert!(d > 1.1 + 1.6 + 2.0, "20x20 overlaps 30.5x30.5: d={d}");
                }
            }
            // Arm root bolts clear 30.5x30.5 FC holes
            for &ab in &layout.arm_bolts {
                for &p30 in &layout.fc_bolts {
                    let d = (ab[0] - p30[0]).hypot(ab[1] - p30[1]);
                    assert!(d > 1.5 + 1.6 + 1.0, "arm bolt overlaps FC hole: d={d}");
                }
            }
        }
    }
}
