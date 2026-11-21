// SPDX-License-Identifier: AGPL-3.0-or-later
//! Gövde, pervane ve tekerlek gibi dönel/loft parçaların mesh üreticileri. Saf geometri;
//! `aircraft::build` bunları parça türüne göre birleştirir.
use super::aircraft::{
    FuselageSpec, SurfaceSpec, fuselage_deck_z, fuselage_profile, fuselage_ring_offset, mirror_y,
    resample_profile,
};
use super::math::Vec3;
use super::mesh::{
    Mesh, basis_around, push_beveled_box, push_beveled_plate, push_cylinder, push_flat_cap,
    push_grid, push_lathe_axis,
};
use super::structure::{fuselage_radius_at, mid_at, thickness_at};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

fn finite_pos(x: f32) -> bool {
    x.is_finite() && x > 0.0
}

/// Shared closed streamlined dome fairing lofted monotonically from `x_back` to `x_front`
/// with arched upper skin and flat closed underside rim.
fn push_dome_fairing(
    mesh: &mut Mesh,
    x_back: f32,
    x_front: f32,
    nx: usize,
    ny: usize,
    shape_at: &dyn Fn(f32) -> (f32, f32),
    z_base_at: &dyn Fn(f32, f32) -> f32,
) {
    if !x_back.is_finite() || !x_front.is_finite() || x_front <= x_back + 1e-5 || nx < 2 || ny < 2 {
        return;
    }
    let mut rows: Vec<Vec<Vec3>> = Vec::with_capacity(nx + 1);
    let mut refs: Vec<Vec<Vec3>> = Vec::with_capacity(nx + 1);
    let mut floor_rows: Vec<Vec<Vec3>> = Vec::with_capacity(nx + 1);
    let mut floor_refs: Vec<Vec<Vec3>> = Vec::with_capacity(nx + 1);

    for i in 0..=nx {
        let s = i as f32 / nx as f32;
        let x = x_back + (x_front - x_back) * s;
        let (half_w, arch_h) = shape_at(s);
        let hw = half_w.max(1e-4);
        let ah = arch_h.max(1e-4);
        let mut ring = Vec::with_capacity(ny + 1);
        let mut rf = Vec::with_capacity(ny + 1);
        for j in 0..=ny {
            let theta = PI * j as f32 / ny as f32;
            let (ct, st) = (theta.cos(), theta.sin());
            let y = hw * ct;
            let zb = z_base_at(x, y);
            let z = zb + ah * st.max(0.0).powf(0.85);
            ring.push(Vec3::new(x, y, z));
            let n = Vec3::new((s - 0.42) * 0.75, ct, st.max(0.20)).normalized();
            rf.push(if n == Vec3::ZERO { Vec3::Z } else { n });
        }
        let z_rim_l = z_base_at(x, -hw);
        let z_rim_r = z_base_at(x, hw);
        floor_rows.push(vec![Vec3::new(x, -hw, z_rim_l), Vec3::new(x, hw, z_rim_r)]);
        floor_refs.push(vec![-Vec3::Z, -Vec3::Z]);
        rows.push(ring);
        refs.push(rf);
    }
    push_grid(mesh, &rows, &refs, false);
    push_grid(mesh, &floor_rows, &floor_refs, false);

    for (cap_row, normal) in [(rows.first(), -Vec3::X), (rows.last(), Vec3::X)] {
        if let Some(ring) = cap_row {
            let mut c = Vec3::ZERO;
            for p in ring {
                c += *p;
            }
            c = c * (1.0 / ring.len().max(1) as f32);
            push_flat_cap(mesh, c, ring, normal);
        }
    }
}

/// Shared beveled axial collar around a circular rod/boom/strut.
fn push_collar(mesh: &mut Mesh, origin: Vec3, axis: Vec3, inner_r: f32, outer_r: f32, len: f32) {
    let d = axis.normalized();
    if d == Vec3::ZERO
        || !origin.is_finite()
        || !finite_pos(outer_r)
        || !finite_pos(len)
        || len <= 1e-5
    {
        return;
    }
    let r_in = if finite_pos(inner_r) {
        inner_r.min(outer_r * 0.98)
    } else {
        outer_r * 0.75
    };
    push_lathe_axis(
        mesh,
        origin,
        d,
        &[
            (0.0, 0.0),
            (0.05 * len, r_in),
            (0.18 * len, outer_r),
            (0.82 * len, outer_r),
            (0.95 * len, r_in),
            (len, 0.0),
        ],
        16,
    );
}

/// Shared closed loft along X stations with 2D-perimeter outward reference normals and flat end caps.
fn push_closed_x_loft(mesh: &mut Mesh, stations: &[Vec<Vec3>]) {
    if stations.len() < 2 || stations[0].len() < 3 {
        return;
    }
    let m = stations[0].len();
    let mut refs: Vec<Vec<Vec3>> = Vec::with_capacity(stations.len());
    for ring in stations {
        let mut area2 = 0.0_f32;
        for j in 0..m {
            let a = ring[j];
            let b = ring[(j + 1) % m];
            area2 += a.y * b.z - b.y * a.z;
        }
        let sign = if area2 >= 0.0 { 1.0 } else { -1.0 };
        let rf = (0..m)
            .map(|j| {
                let prev = ring[(j + m - 1) % m];
                let next = ring[(j + 1) % m];
                let t = next - prev;
                let n = Vec3::new(0.0, sign * t.z, -sign * t.y).normalized();
                if n == Vec3::ZERO { Vec3::Z } else { n }
            })
            .collect();
        refs.push(rf);
    }
    push_grid(mesh, stations, &refs, true);

    for (ring, dir) in [(stations.first(), -Vec3::X), (stations.last(), Vec3::X)] {
        if let Some(r) = ring {
            let mut c = Vec3::ZERO;
            for p in r {
                c += *p;
            }
            c = c * (1.0 / r.len() as f32);
            push_flat_cap(mesh, c, r, dir);
        }
    }
}

/// Contoured fuselage cross-section (arched upper turtledeck, flatter cabin floor with rounded
/// chine); nose closes softly, tail closes with a flat cap.
pub fn push_fuselage(mesh: &mut Mesh, f: &FuselageSpec) {
    if !(finite_pos(f.length) && finite_pos(f.diameter) && f.x_nose.is_finite()) {
        return;
    }
    const SEG: usize = 32;
    let zc = if f.z_axis.is_finite() { f.z_axis } else { 0.0 };
    let pr = fuselage_profile(f, 36);
    let mut rows = Vec::with_capacity(pr.len());
    let mut refs = Vec::with_capacity(pr.len());
    for (i, &(x, r)) in pr.iter().enumerate() {
        let (xa, ra) = pr[i.saturating_sub(1)];
        let (xb, rb) = pr[(i + 1).min(pr.len() - 1)];
        let slope = if xb > xa { (rb - ra) / (xb - xa) } else { 0.0 };
        let r_eff = r.max(1e-4);
        let (mut ring, mut rf) = (Vec::with_capacity(SEG), Vec::with_capacity(SEG));
        for j in 0..SEG {
            let t = TAU * j as f32 / SEG as f32;
            let (dy, dz) = fuselage_ring_offset(t, r_eff);
            ring.push(Vec3::new(x, dy, zc + dz));
            let n = Vec3::new(-slope, dy / r_eff, dz / r_eff).normalized();
            rf.push(if n == Vec3::ZERO { Vec3::X } else { n });
        }
        rows.push(ring);
        refs.push(rf);
    }
    push_grid(mesh, &rows, &refs, true);
    if let Some(tail) = rows.first() {
        push_flat_cap(mesh, Vec3::new(tail[0].x, 0.0, zc), tail, -Vec3::X);
    }
}

/// Contoured streamlined tinted canopy dome seated on the forward-mid fuselage upper deck.
pub fn push_fuselage_canopy(mesh: &mut Mesh, f: &FuselageSpec) {
    if !(finite_pos(f.length) && finite_pos(f.diameter) && f.x_nose.is_finite()) {
        return;
    }
    let x_front = f.x_nose - 0.16 * f.length;
    let x_back = f.x_nose - 0.46 * f.length;
    push_dome_fairing(
        mesh,
        x_back,
        x_front,
        14,
        12,
        &|s| {
            let x = x_back + (x_front - x_back) * s;
            let r = fuselage_radius_at(f, x).max(f.diameter * 0.15);
            // Smooth teardrop canopy: fuller toward forward windshield (s ~ 0.65), tapering aft.
            let env = (s.powf(0.65) * (1.0 - s).powf(0.45) * 2.45).clamp(0.05, 1.0);
            let h_env = (s.powf(0.75) * (1.0 - s).powf(0.55) * 2.60).clamp(0.05, 1.0);
            (0.62 * r * env, 0.48 * r * h_env)
        },
        &|x, y| {
            let r = fuselage_radius_at(f, x).max(f.diameter * 0.15);
            fuselage_deck_z(f, r, y) - 0.02 * r
        },
    );
}

/// Karman wing-root aerodynamic fairing blending a single wing side into the fuselage side.
pub fn push_wing_fillet(mesh: &mut Mesh, f: &FuselageSpec, s: &SurfaceSpec) {
    if !(finite_pos(f.length)
        && finite_pos(f.diameter)
        && f.x_nose.is_finite()
        && finite_pos(s.c_root)
        && finite_pos(s.semi_span)
        && s.root_le.is_finite())
    {
        return;
    }
    let x_fuse_end = f.x_nose - f.length;
    let x_front = (s.root_le.x + 0.12 * s.c_root).min(f.x_nose - 0.02 * f.length);
    let x_back = (s.root_le.x - 1.15 * s.c_root).max(x_fuse_end + 0.02 * f.length);
    if x_front <= x_back + 0.01 {
        return;
    }
    let prof = resample_profile(&s.profile, 32);
    const NX: usize = 10;
    let mut stations: Vec<Vec<Vec3>> = Vec::with_capacity(NX + 1);
    for i in 0..=NX {
        let u = i as f32 / NX as f32;
        let x = x_back + (x_front - x_back) * u;
        let r_fuse = fuselage_radius_at(f, x);
        if r_fuse < 1e-4 {
            return;
        }
        let xc = ((s.root_le.x - x) / s.c_root).clamp(0.0, 1.0);
        let z_mid = s.root_le.z + mid_at(&prof, xc) * s.c_root;
        let half_th = (0.5 * thickness_at(&prof, xc) * s.c_root).max(0.002 * s.c_root);
        let z_axis = if f.z_axis.is_finite() { f.z_axis } else { 0.0 };
        let dz_rel = ((z_mid - z_axis) / (0.92 * r_fuse)).clamp(-0.92, 0.92);
        let y_wall = r_fuse * (1.0 - dz_rel * dz_rel).sqrt().powf(0.90);
        // Wider Karman flare toward the trailing edge (u ~ 0.35), tapering smoothly at both ends.
        let env = (u.powf(0.45) * (1.0 - u).powf(0.75) * 2.35).clamp(0.06, 1.0);
        let flare_y = (0.34 * r_fuse + 0.07 * s.c_root) * env;
        let flare_z = (0.18 * r_fuse + 0.04 * s.c_root) * env;
        let y_in = (y_wall * 0.72).max(0.002).max(s.root_le.y * 0.8);
        let y_out = (y_wall + flare_y).max(y_in + 0.003);
        let y_mid_f = y_in + (y_out - y_in) * 0.42;
        stations.push(vec![
            Vec3::new(x, y_out, z_mid),
            Vec3::new(x, y_out, z_mid + half_th * 0.92),
            Vec3::new(x, y_mid_f, z_mid + half_th + flare_z * 0.42),
            Vec3::new(x, y_in, z_mid + half_th + flare_z),
            Vec3::new(x, y_in * 0.82, z_mid),
            Vec3::new(x, y_in, z_mid - half_th - flare_z),
            Vec3::new(x, y_mid_f, z_mid - half_th - flare_z * 0.42),
            Vec3::new(x, y_out, z_mid - half_th * 0.92),
        ]);
    }
    push_closed_x_loft(mesh, &stations);
}

/// Dorsal or tail-root aerodynamic fairing blending centerline tail surfaces into the aft cone.
pub fn push_tail_fairing(mesh: &mut Mesh, f: &FuselageSpec, s: &SurfaceSpec) {
    if !(finite_pos(f.length)
        && finite_pos(f.diameter)
        && f.x_nose.is_finite()
        && finite_pos(s.c_root)
        && finite_pos(s.semi_span)
        && s.root_le.is_finite())
    {
        return;
    }
    let x_fuse_end = f.x_nose - f.length;
    if !s.mirrored && s.dihedral_deg >= 80.0 {
        let x_front = (s.root_le.x + 0.65 * s.c_root).min(f.x_nose - 0.12 * f.length);
        let x_back = (s.root_le.x - 0.95 * s.c_root).max(x_fuse_end + 0.004 * f.length);
        if x_front <= x_back + 0.01 {
            return;
        }
        const NX: usize = 10;
        let mut arch_rows: Vec<Vec<Vec3>> = Vec::with_capacity(NX + 1);
        let mut arch_refs: Vec<Vec<Vec3>> = Vec::with_capacity(NX + 1);
        let mut floor_rows: Vec<Vec<Vec3>> = Vec::with_capacity(NX + 1);
        let mut floor_refs: Vec<Vec<Vec3>> = Vec::with_capacity(NX + 1);
        for i in 0..=NX {
            let u = i as f32 / NX as f32;
            let x = x_back + (x_front - x_back) * u;
            let r_fuse = fuselage_radius_at(f, x).max(f.diameter * 0.06);
            let z_deck = fuselage_deck_z(f, r_fuse, 0.0);
            let ramp = if x > s.root_le.x {
                let p = ((x_front - x) / (x_front - s.root_le.x).max(1e-4)).clamp(0.0, 1.0);
                (p * p * (3.0 - 2.0 * p)).max(0.08)
            } else {
                let t_fin = ((s.root_le.x - x) / s.c_root).clamp(0.0, 1.0);
                (1.0 - 0.55 * t_fin).max(0.18)
            };
            let w_base = (r_fuse * 0.40).max(0.003);
            let w_top = (0.04 * s.c_root * ramp + 0.0015).min(w_base * 0.45);
            let base_z = z_deck - 0.16 * r_fuse;
            let peak_z = s.root_le.z.max(z_deck) + (0.48 * r_fuse + 0.04 * s.c_root) * ramp;
            let mid_z = base_z + (peak_z - base_z) * 0.48;
            let n_r = Vec3::new(0.0, 0.92, 0.39).normalized();
            let n_l = Vec3::new(0.0, -0.92, 0.39).normalized();
            let n_rt = Vec3::new(0.0, 0.45, 0.89).normalized();
            let n_lt = Vec3::new(0.0, -0.45, 0.89).normalized();
            arch_rows.push(vec![
                Vec3::new(x, w_base, base_z),
                Vec3::new(x, w_base * 0.58, mid_z),
                Vec3::new(x, w_top, peak_z),
                Vec3::new(x, -w_top, peak_z),
                Vec3::new(x, -w_base * 0.58, mid_z),
                Vec3::new(x, -w_base, base_z),
            ]);
            arch_refs.push(vec![n_r, n_r, n_rt, n_lt, n_l, n_l]);
            floor_rows.push(vec![
                Vec3::new(x, -w_base, base_z),
                Vec3::new(x, w_base, base_z),
            ]);
            floor_refs.push(vec![-Vec3::Z, -Vec3::Z]);
        }
        push_grid(mesh, &arch_rows, &arch_refs, false);
        push_grid(mesh, &floor_rows, &floor_refs, false);
        for (ring_opt, dir) in [(arch_rows.first(), -Vec3::X), (arch_rows.last(), Vec3::X)] {
            if let Some(ring) = ring_opt {
                let mut c = Vec3::ZERO;
                for p in ring {
                    c += *p;
                }
                push_flat_cap(mesh, c * (1.0 / ring.len() as f32), ring, dir);
            }
        }
        return;
    }

    if s.mirrored && s.dihedral_deg.abs() < 80.0 {
        let x_front = (s.root_le.x + 0.14 * s.c_root).min(f.x_nose - 0.05 * f.length);
        let x_back = (s.root_le.x - 0.95 * s.c_root).max(x_fuse_end + 0.004 * f.length);
        if x_front <= x_back + 0.01 {
            return;
        }
        let gamma = s.dihedral_deg.clamp(-75.0, 75.0).to_radians();
        let span_dir = Vec3::new(0.0, gamma.cos(), gamma.sin());
        let up_dir = Vec3::new(0.0, -gamma.sin(), gamma.cos());
        let mut side = Mesh::new();
        const NX: usize = 8;
        let mut stations: Vec<Vec<Vec3>> = Vec::with_capacity(NX + 1);
        for i in 0..=NX {
            let u = i as f32 / NX as f32;
            let x = x_back + (x_front - x_back) * u;
            let r_fuse = fuselage_radius_at(f, x).max(f.diameter * 0.06);
            let env = (u.powf(0.45) * (1.0 - u).powf(0.70) * 2.3).clamp(0.08, 1.0);
            let y_span = r_fuse * 0.82 + 0.07 * s.c_root * env;
            let h_up = (0.07 * s.c_root + 0.28 * r_fuse) * env;
            let y_in = (r_fuse * 0.35).max(0.0015);
            let c = Vec3::new(x, 0.0, s.root_le.z);
            let mut ring = vec![
                c + span_dir * y_span,
                c + span_dir * y_span + up_dir * (h_up * 0.25),
                c + span_dir * (0.5 * (y_in + y_span)) + up_dir * (h_up * 0.62),
                c + span_dir * y_in + up_dir * h_up,
                c + span_dir * (y_in * 0.5),
                c + span_dir * y_in - up_dir * h_up,
                c + span_dir * (0.5 * (y_in + y_span)) - up_dir * (h_up * 0.62),
                c + span_dir * y_span - up_dir * (h_up * 0.25),
            ];
            for p in &mut ring {
                if p.y < 0.0005 {
                    p.y = 0.0005;
                }
            }
            stations.push(ring);
        }
        push_closed_x_loft(&mut side, &stations);
        mesh.append(&side);
        mesh.append(&mirror_y(&side));
    }
}

/// Smooth curved transition cuff at wingtip-to-winglet root (single side; caller mirrors).
pub fn push_winglet_blend(mesh: &mut Mesh, s: &SurfaceSpec) {
    if !(finite_pos(s.semi_span) && finite_pos(s.c_root) && s.root_le.is_finite()) {
        return;
    }
    let prof = resample_profile(&s.profile, 24);
    let n = prof.len();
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

    let c_tip = if finite_pos(s.c_tip) {
        s.c_tip
    } else {
        s.c_root
    };
    let sweep = if s.sweep_le_deg.is_finite() {
        s.sweep_le_deg.clamp(-60.0, 60.0).to_radians().tan()
    } else {
        0.0
    };
    let r_bend = (0.14 * s.semi_span)
        .clamp(0.008, 0.04)
        .min(s.semi_span * 0.45);
    let center = s.root_le + Vec3::new(0.0, -r_bend, r_bend);
    let chord_dir = Vec3::new(-1.0, 0.0, 0.0);

    const STEPS: usize = 6;
    let mut rows: Vec<Vec<Vec3>> = Vec::with_capacity(STEPS + 1);
    let mut refs: Vec<Vec<Vec3>> = Vec::with_capacity(STEPS + 1);
    for k in 0..=STEPS {
        let u = k as f32 / STEPS as f32;
        let alpha = FRAC_PI_2 * u;
        let (sa, ca) = alpha.sin_cos();
        let f_winglet = (r_bend * (1.0 - ca)) / s.semi_span;
        let chord = s.c_root + (c_tip - s.c_root) * f_winglet * u;
        let le_x = center.x - (r_bend * (1.0 - ca)) * sweep * u;
        let arc_pt = Vec3::new(le_x, center.y + r_bend * sa, center.z - r_bend * ca);
        let up_dir = Vec3::new(0.0, -sa, ca);
        let mut ring = Vec::with_capacity(n);
        let mut rf = Vec::with_capacity(n);
        for (i, p) in prof.iter().enumerate() {
            ring.push(arc_pt + chord_dir * (p[0] * chord) + up_dir * (p[1] * chord));
            rf.push(chord_dir * normals2[i][0] + up_dir * normals2[i][1]);
        }
        rows.push(ring);
        refs.push(rf);
    }
    push_grid(mesh, &rows, &refs, false);
    if (rows[0][0] - rows[0][n - 1]).length() > 1e-5 * s.c_root {
        let strip: Vec<Vec<Vec3>> = rows.iter().map(|r| vec![r[0], r[n - 1]]).collect();
        let sref: Vec<Vec<Vec3>> = rows.iter().map(|_| vec![chord_dir; 2]).collect();
        push_grid(mesh, &strip, &sref, false);
    }
    for (ring_opt, dir) in [(rows.first(), -Vec3::Y), (rows.last(), Vec3::Z)] {
        if let Some(ring) = ring_opt {
            let mut c = Vec3::ZERO;
            for p in ring {
                c += *p;
            }
            c = c * (1.0 / n as f32);
            push_flat_cap(mesh, c, ring, dir);
        }
    }
}

/// Dual carbon-plate multirotor chassis with standoffs (`m_body`) + FC stack & LiPo pack (`m_bay`).
pub fn push_multirotor_chassis(m_body: &mut Mesh, m_bay: &mut Mesh, c: Vec3, r: f32, t: f32) {
    if !c.is_finite() || !finite_pos(r) || !finite_pos(t) {
        return;
    }
    let standoff_h = (r * 0.55).clamp(0.018, 0.036);
    let rx = r * 1.18;
    let ry = r * 0.92;
    let octagon = |cx: f32, cy: f32, hx: f32, hy: f32| -> [[f32; 2]; 8] {
        let (fx, fy) = (hx * 0.60, hy * 0.60);
        [
            [cx + hx, cy - fy],
            [cx + hx, cy + fy],
            [cx + fx, cy + hy],
            [cx - fx, cy + hy],
            [cx - hx, cy + fy],
            [cx - hx, cy - fy],
            [cx - fx, cy - hy],
            [cx + fx, cy - hy],
        ]
    };

    let bot_z0 = c.z - t * 0.5;
    let bot_z1 = c.z + t * 0.5;
    push_beveled_plate(m_body, bot_z0, bot_z1, &octagon(c.x, c.y, rx, ry), t * 0.25);

    let top_t = t * 0.85;
    let top_z0 = bot_z1 + standoff_h;
    let top_z1 = top_z0 + top_t;
    push_beveled_plate(
        m_body,
        top_z0,
        top_z1,
        &octagon(c.x, c.y, rx * 0.92, ry * 0.78),
        top_t * 0.25,
    );

    let r_stand = (r * 0.065).clamp(0.002, 0.0045);
    let stand_pts = [
        (rx * 0.72, ry * 0.62),
        (rx * 0.72, -ry * 0.62),
        (0.0, ry * 0.68),
        (0.0, -ry * 0.68),
        (-rx * 0.72, ry * 0.62),
        (-rx * 0.72, -ry * 0.62),
    ];
    for (sx, sy) in stand_pts {
        let a = Vec3::new(c.x + sx, c.y + sy, bot_z1 - t * 0.05);
        let b = Vec3::new(c.x + sx, c.y + sy, top_z0 + top_t * 0.05);
        push_cylinder(m_body, a, b, r_stand, 10, true);
    }

    // Internal ESC + FC stack neatly between bottom and top plates.
    let esc_h = (standoff_h * 0.24).max(0.0025);
    let fc_h = (standoff_h * 0.20).max(0.0022);
    let stack_w = (r * 0.84).min(ry * 1.15);
    push_beveled_box(
        m_bay,
        Vec3::new(c.x, c.y, bot_z1 + esc_h * 0.5 + standoff_h * 0.08),
        Vec3::new(stack_w, stack_w, esc_h),
        esc_h * 0.22,
    );
    push_beveled_box(
        m_bay,
        Vec3::new(c.x, c.y, bot_z1 + standoff_h * 0.56),
        Vec3::new(stack_w * 0.92, stack_w * 0.92, fc_h),
        fc_h * 0.22,
    );

    // Folding GPS mast + circular GPS puck on the rear centerline of the top plate.
    let mast_x = c.x - rx * 0.72;
    let mast_r = (r * 0.055).clamp(0.0018, 0.004);
    let mast_h = (r * 0.82).clamp(0.024, 0.068);
    let puck_r = (r * 0.28).clamp(0.009, 0.024);
    let puck_h = (puck_r * 0.42).clamp(0.004, 0.010);
    let mast_base = Vec3::new(mast_x, c.y, top_z1 - top_t * 0.15);
    let mast_top = Vec3::new(mast_x, c.y, top_z1 + mast_h);
    push_collar(
        m_body,
        mast_base,
        Vec3::Z,
        mast_r,
        mast_r * 1.85,
        mast_r * 3.0,
    );
    push_cylinder(m_body, mast_base, mast_top, mast_r, 12, true);
    push_lathe_axis(
        m_body,
        mast_top - Vec3::Z * (puck_h * 0.15),
        Vec3::Z,
        &[
            (0.0, 0.0),
            (0.12 * puck_h, puck_r * 0.88),
            (0.32 * puck_h, puck_r),
            (0.68 * puck_h, puck_r),
            (0.88 * puck_h, puck_r * 0.82),
            (puck_h, 0.0),
        ],
        20,
    );
}

/// External top-plate LiPo battery pack with dual retention straps and XT60 plug housing.
pub fn push_multirotor_battery(m_bat: &mut Mesh, c: Vec3, r: f32, t: f32) {
    if !c.is_finite() || !finite_pos(r) || !finite_pos(t) {
        return;
    }
    let standoff_h = (r * 0.55).clamp(0.018, 0.036);
    let top_z1 = c.z + t * 0.5 + standoff_h + t * 0.85;
    let bat_h = (r * 0.48).clamp(0.014, 0.042);
    let bat_l = r * 1.10;
    let bat_w = r * 0.78;
    let bat_cx = c.x - r * 0.12;
    let bat_cz = top_z1 + bat_h * 0.5;

    // Main LiPo pack.
    push_beveled_box(
        m_bat,
        Vec3::new(bat_cx, c.y, bat_cz),
        Vec3::new(bat_l, bat_w, bat_h),
        bat_h * 0.16,
    );

    // Dual velcro retention straps wrapping snugly around the pack.
    let strap_w = (bat_l * 0.13).clamp(0.005, 0.018);
    let strap_pad = (bat_h * 0.10).clamp(0.0014, 0.0032);
    for sx in [-0.26_f32, 0.26] {
        push_beveled_box(
            m_bat,
            Vec3::new(bat_cx + sx * bat_l, c.y, bat_cz),
            Vec3::new(strap_w, bat_w + strap_pad * 2.0, bat_h + strap_pad * 1.6),
            strap_pad * 0.45,
        );
    }

    // XT60 power connector block at the aft edge of the pack (centered in Y for symmetry).
    let plug_l = (r * 0.22).clamp(0.008, 0.018);
    let plug_w = (r * 0.24).clamp(0.009, 0.020);
    let plug_h = (bat_h * 0.36).clamp(0.005, 0.012);
    push_beveled_box(
        m_bat,
        Vec3::new(
            bat_cx - bat_l * 0.5 - plug_l * 0.35,
            c.y,
            top_z1 + plug_h * 0.65,
        ),
        Vec3::new(plug_l, plug_w, plug_h),
        plug_h * 0.18,
    );
}

/// Under-nose EO/IR gimbal turret: matte yoke housing (`m_housing`) + dark tinted optical sphere
/// (`m_lens`). Respects `max_drop` below the fuselage belly so ground clearance is preserved.
pub fn push_gimbal_turret(
    m_housing: &mut Mesh,
    m_lens: &mut Mesh,
    f: &FuselageSpec,
    max_drop: f32,
) {
    if !(finite_pos(f.length)
        && finite_pos(f.diameter)
        && f.x_nose.is_finite()
        && finite_pos(max_drop))
    {
        return;
    }
    let zc = if f.z_axis.is_finite() { f.z_axis } else { 0.0 };
    let x_gimbal = f.x_nose - 0.24 * f.length;
    let r_fuse = fuselage_radius_at(f, x_gimbal);
    if !finite_pos(r_fuse) {
        return;
    }
    let z_belly = zc - 0.92 * r_fuse;
    let r_turret = (0.34 * r_fuse).clamp(0.008, 0.036).min(max_drop * 0.42);
    if r_turret < 0.007 {
        return;
    }

    // Mounting neck collar from fuselage belly down to turret housing.
    let neck_h = r_turret * 0.55;
    let neck_top = Vec3::new(x_gimbal, 0.0, z_belly + r_turret * 0.12);
    push_lathe_axis(
        m_housing,
        neck_top,
        -Vec3::Z,
        &[
            (0.0, 0.0),
            (0.12 * neck_h, r_turret * 0.68),
            (0.55 * neck_h, r_turret * 0.74),
            (neck_h, r_turret * 0.92),
            (neck_h + r_turret * 0.18, 0.0),
        ],
        18,
    );

    // Outer gimbal housing dome / shroud (aft-top cradle around the optical ball).
    let ball_c = Vec3::new(x_gimbal, 0.0, z_belly - neck_h - r_turret * 0.45);
    let shroud_r = r_turret * 1.02;
    let shroud_axis = Vec3::new(-0.96, 0.0, 0.28).normalized();
    push_lathe_axis(
        m_housing,
        ball_c - shroud_axis * (shroud_r * 0.15),
        shroud_axis,
        &[
            (0.0, 0.0),
            (0.06 * shroud_r, shroud_r * 0.65),
            (0.20 * shroud_r, shroud_r * 0.96),
            (0.48 * shroud_r, shroud_r),
            (0.82 * shroud_r, shroud_r * 0.84),
            (1.05 * shroud_r, shroud_r * 0.48),
            (1.18 * shroud_r, 0.0),
        ],
        20,
    );

    // Forward-downward dark tinted EO/IR optical ball (`PartKind::Canopy`).
    let look_axis = Vec3::new(0.96, 0.0, -0.28).normalized();
    let mut sphere_prof = Vec::with_capacity(13);
    const STEPS: usize = 12;
    for k in 0..=STEPS {
        let theta = PI * k as f32 / STEPS as f32;
        let x = r_turret * (1.0 - theta.cos());
        let r = if k == 0 || k == STEPS {
            0.0
        } else {
            r_turret * 0.92 * theta.sin()
        };
        sphere_prof.push((x, r));
    }
    push_lathe_axis(
        m_lens,
        ball_c - look_axis * r_turret,
        look_axis,
        &sphere_prof,
        20,
    );
}

/// Anodized aluminum pitot tube mounted on the left (+Y) wing leading edge at ~35% semi-span.
pub fn push_pitot_tube(mesh: &mut Mesh, s: &SurfaceSpec) {
    if !(finite_pos(s.semi_span) && finite_pos(s.c_root) && s.root_le.is_finite()) {
        return;
    }
    let f = 0.35_f32;
    let c_tip = if finite_pos(s.c_tip) {
        s.c_tip
    } else {
        s.c_root
    };
    let c_local = s.c_root + (c_tip - s.c_root) * f;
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
    let span = s.semi_span * f;
    let le = s.root_le + Vec3::new(-span * sweep.tan(), span * gamma.cos(), span * gamma.sin());
    let len = (0.26 * c_local).clamp(0.030, 0.085);
    let r = (0.0022 * (s.semi_span / 0.8).clamp(0.7, 1.5)).clamp(0.0015, 0.0035);
    let origin = le - Vec3::X * (0.04 * c_local);
    push_lathe_axis(
        mesh,
        origin,
        Vec3::X,
        &[
            (0.0, 0.0),
            (0.06 * len, r * 2.1),
            (0.16 * len, r * 2.1),
            (0.22 * len, r * 1.15),
            (0.78 * len, r),
            (0.84 * len, r * 0.72),
            (0.96 * len, r * 0.72),
            (len, 0.0),
        ],
        14,
    );
}

/// Streamlined aviation navigation LED pod (capsule/teardrop oriented along +X).
pub fn push_nav_light_pod(mesh: &mut Mesh, center: Vec3, scale: f32) {
    if !center.is_finite() || !finite_pos(scale) {
        return;
    }
    let len = (scale * 2.8).clamp(0.010, 0.042);
    let r = (scale * 0.65).clamp(0.0028, 0.010);
    let origin = center - Vec3::X * (len * 0.5);
    push_lathe_axis(
        mesh,
        origin,
        Vec3::X,
        &[
            (0.0, 0.0),
            (0.14 * len, r * 0.55),
            (0.36 * len, r * 0.92),
            (0.62 * len, r),
            (0.84 * len, r * 0.88),
            (0.95 * len, r * 0.48),
            (len, 0.0),
        ],
        16,
    );
}

/// Front FPV camera shroud/lens + low-profile top canopy fairing, symmetric in Y.
pub fn push_multirotor_canopy(m_canopy: &mut Mesh, c: Vec3, r: f32, t: f32) {
    if !c.is_finite() || !finite_pos(r) || !finite_pos(t) {
        return;
    }
    let standoff_h = (r * 0.55).clamp(0.018, 0.036);
    let z_bot_top = c.z + t * 0.5;
    let z_top_plate = z_bot_top + standoff_h + t * 0.85;
    let z_cam = z_bot_top + standoff_h * 0.55;

    // Front FPV camera shroud between plates.
    let cam_w = r * 0.50;
    let cam_h = standoff_h * 0.72;
    let cam_l = r * 0.40;
    push_beveled_box(
        m_canopy,
        Vec3::new(c.x + r * 0.80, c.y, z_cam),
        Vec3::new(cam_l, cam_w, cam_h),
        cam_h * 0.18,
    );

    // Tilted FPV lens barrel protruding forward.
    let lens_axis = Vec3::new(0.966, 0.0, 0.259).normalized();
    let lens_origin = Vec3::new(c.x + r * 0.94, c.y, z_cam);
    let lens_r = (standoff_h * 0.30).min(r * 0.20).max(0.003);
    let lens_l = lens_r * 1.35;
    push_lathe_axis(
        m_canopy,
        lens_origin,
        lens_axis,
        &[
            (0.0, 0.0),
            (0.06 * lens_l, lens_r),
            (0.55 * lens_l, lens_r),
            (0.88 * lens_l, lens_r * 1.12),
            (1.04 * lens_l, lens_r * 1.12),
            (1.12 * lens_l, lens_r * 0.86),
            (1.18 * lens_l, 0.0),
        ],
        16,
    );

    // Low-profile top canopy fairing over the front half of the upper plate.
    let x_back = c.x + r * 0.12;
    let x_front = c.x + r * 1.05;
    let arch_h = (r * 0.28).clamp(0.008, 0.022);
    let half_w = r * 0.58;
    let z_base = z_top_plate - t * 0.18;
    push_dome_fairing(
        m_canopy,
        x_back,
        x_front,
        10,
        10,
        &|s| {
            let env = (s.powf(0.55) * (1.0 - s).powf(0.65) * 2.4).clamp(0.06, 1.0);
            (half_w * env, arch_h * env)
        },
        &|_, _| z_base,
    );
}

/// Chamfered flat carbon-plate multirotor arm beam with circular motor mounting pad(s).
pub fn push_multirotor_arm(
    m: &mut Mesh,
    a: Vec3,
    b: Vec3,
    radius: f32,
    has_motor_a: bool,
    has_motor_b: bool,
    motor_r: f32,
) {
    let dir = b - a;
    if !a.is_finite() || !dir.is_finite() || !finite_pos(radius) || dir.length() <= 1e-6 {
        return;
    }
    let d = dir.normalized();
    let mut side = Vec3::Z.cross(d).normalized();
    if side == Vec3::ZERO {
        side = Vec3::Y;
    }
    let up = d.cross(side).normalized();

    let half_w = radius * 1.15;
    let half_h = (radius * 0.48).max(0.0018);
    let cw = half_w * 0.24;
    let ch = half_h * 0.28;
    let sec = [
        (half_w, half_h - ch),
        (half_w - cw, half_h),
        (-(half_w - cw), half_h),
        (-half_w, half_h - ch),
        (-half_w, -(half_h - ch)),
        (-(half_w - cw), -half_h),
        (half_w - cw, -half_h),
        (half_w, -(half_h - ch)),
    ];
    let mut rows = Vec::with_capacity(2);
    let mut refs = Vec::with_capacity(2);
    for end in [a, b] {
        let mut ring = Vec::with_capacity(sec.len());
        let mut rf = Vec::with_capacity(sec.len());
        for &(sy, sz) in &sec {
            ring.push(end + side * sy + up * sz);
            let n = (side * sy + up * sz).normalized();
            rf.push(if n == Vec3::ZERO { up } else { n });
        }
        rows.push(ring);
        refs.push(rf);
    }
    push_grid(m, &rows, &refs, true);
    push_flat_cap(m, a, &rows[0], -d);
    push_flat_cap(m, b, &rows[1], d);

    let pad_r = if finite_pos(motor_r) {
        motor_r.max(half_w * 1.05) * 1.16
    } else {
        half_w * 1.35
    };
    let pad_h = (half_h * 2.2).max(0.003);
    for (has_m, pt) in [(has_motor_a, a), (has_motor_b, b)] {
        if has_m {
            push_collar(
                m,
                pt - Vec3::Z * (pad_h * 0.5),
                Vec3::Z,
                pad_r * 0.85,
                pad_r,
                pad_h,
            );
        }
    }
}

/// Carbon boom tube with chamfered motor/clamp end collars.
pub fn push_boom_tube(m: &mut Mesh, a: Vec3, b: Vec3, radius: f32) {
    let dir = b - a;
    if !a.is_finite() || !dir.is_finite() || !finite_pos(radius) || dir.length() <= 1e-6 {
        return;
    }
    push_cylinder(m, a, b, radius, 20, true);
    let len = dir.length();
    if len > 2.5 * radius {
        let d = dir.normalized();
        let collar_l = (radius * 1.6).min(len * 0.14);
        let collar_r = radius * 1.24;
        push_collar(m, a, d, radius, collar_r, collar_l);
        push_collar(m, b, -d, radius, collar_r, collar_l);
    }
}

/// Detailed brushless outrunner motor bell via `push_lathe_axis`, strictly within `motor_r`.
pub fn push_motor(m: &mut Mesh, center: Vec3, axis: Vec3, motor_r: f32, motor_h: f32) {
    let d = axis.normalized();
    if d == Vec3::ZERO || !center.is_finite() || !finite_pos(motor_r) || !finite_pos(motor_h) {
        return;
    }
    let r = motor_r;
    let h = motor_h;
    let base = center - d * h;
    push_lathe_axis(
        m,
        base,
        d,
        &[
            (0.0, 0.0),
            (0.03 * h, 0.78 * r),
            (0.07 * h, 0.84 * r),
            (0.14 * h, 0.84 * r),
            (0.17 * h, 0.56 * r),
            (0.29 * h, 0.56 * r),
            (0.32 * h, 0.96 * r),
            (0.36 * h, r),
            (0.84 * h, r),
            (0.92 * h, 0.90 * r),
            (0.99 * h, 0.62 * r),
            (1.01 * h, 0.30 * r),
            (1.05 * h, 0.30 * r),
            (1.07 * h, 0.22 * r),
            (1.12 * h, 0.18 * r),
            (1.15 * h, 0.0),
        ],
        24,
    );
}

/// Propeller with smooth ogive spinner cone hub + cambered airfoil twisted blades inside `radius`.
pub fn push_propeller(
    mesh: &mut Mesh,
    center: Vec3,
    axis: Vec3,
    radius: f32,
    blades: u32,
    phase: f32,
) {
    let d = axis.normalized();
    if d == Vec3::ZERO || !center.is_finite() || !finite_pos(radius) || !phase.is_finite() {
        return;
    }
    let n = blades.clamp(2, 6);
    let hub_r = (0.07 * radius).clamp(0.004, 0.024).min(radius * 0.28);
    let hub_l = hub_r * 2.4;

    let mut spinner = vec![
        (0.0, 0.0),
        (0.04 * hub_l, hub_r * 0.96),
        (0.14 * hub_l, hub_r),
    ];
    for k in 1..=6 {
        let u = k as f32 / 6.0;
        let x = hub_l * (0.14 + 0.86 * u);
        let r = if k == 6 {
            0.0
        } else {
            hub_r * (1.0 - u).powf(0.74)
        };
        spinner.push((x, r));
    }
    push_lathe_axis(mesh, center, d, &spinner, 20);

    let (u0, v0) = basis_around(d);
    const STATIONS: usize = 9;
    const COLS: usize = 12;
    let r0 = hub_r * 0.65;
    let r_tip = radius * 0.994;
    if r_tip <= r0 + 1e-5 {
        return;
    }

    // Cosine-spaced cambered NACA-like propeller section (x in 0..1, thickness tc scaled later).
    let sec_base: Vec<(f32, f32, f32)> = (0..COLS)
        .map(|j| {
            let t = TAU * j as f32 / COLS as f32;
            let (ct, st) = (t.cos(), t.sin());
            let x = 0.5 * (1.0 - ct);
            let yt = 5.0
                * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x * x + 0.2843 * x * x * x
                    - 0.1036 * x * x * x * x)
                    .max(0.002);
            let yc = 0.12 * x * (1.0 - x);
            (x, yc, if st >= 0.0 { yt } else { -yt })
        })
        .collect();

    for b in 0..n {
        let phi = phase + TAU * b as f32 / n as f32;
        let u = u0 * phi.cos() + v0 * phi.sin();
        let w = d.cross(u);
        let mut rows = Vec::with_capacity(STATIONS + 1);
        let mut refs = Vec::with_capacity(STATIONS + 1);
        for k in 0..=STATIONS {
            let s = k as f32 / STATIONS as f32;
            let rr = r0 + (r_tip - r0) * s;
            let frac = rr / radius;
            let plan = (1.0 - ((frac - 0.42) / 0.60).powi(2)).max(0.10);
            let tip_taper = if k == STATIONS { 0.35 } else { 1.0 };
            let mut chord = radius * 0.16 * plan * tip_taper;
            // Keep swept corner strictly inside `radius` radially in the (u, w) disc plane.
            let max_w = ((radius * 0.998).powi(2) - rr * rr).max(0.0).sqrt();
            chord = chord.min(max_w * 1.45);
            let tc = 0.16 - 0.08 * s;
            let beta = (0.38 * radius / rr).atan().clamp(0.14, 0.78);
            let (sb, cb) = beta.sin_cos();
            let cd = -w * cb - d * sb;
            let td = d * cb - w * sb;

            let pts2: Vec<[f32; 2]> = sec_base
                .iter()
                .map(|&(xc, yc, y_th)| [(xc - 0.35) * chord, (yc + y_th * tc) * chord])
                .collect();
            let mut ring = Vec::with_capacity(COLS);
            let mut rf = Vec::with_capacity(COLS);
            for j in 0..COLS {
                let prev = pts2[(j + COLS - 1) % COLS];
                let next = pts2[(j + 1) % COLS];
                let (dx, dy) = (next[0] - prev[0], next[1] - prev[1]);
                let p = pts2[j];
                ring.push(center + d * (hub_l * 0.22) + u * rr + cd * p[0] + td * p[1]);
                let n2 = (cd * (-dy) + td * dx).normalized();
                rf.push(if n2 == Vec3::ZERO { td } else { n2 });
            }
            rows.push(ring);
            refs.push(rf);
        }
        push_grid(mesh, &rows, &refs, true);
        if let Some(root) = rows.first() {
            let mut c = Vec3::ZERO;
            for p in root {
                c += *p;
            }
            push_flat_cap(mesh, c * (1.0 / COLS as f32), root, -u);
        }
        if let Some(tip) = rows.last() {
            let mut c = Vec3::ZERO;
            for p in tip {
                c += *p;
            }
            push_flat_cap(mesh, c * (1.0 / COLS as f32), tip, u);
        }
    }
}

/// Streamlined elliptical/teardrop cross-section landing gear strut with top boss & axle collar.
pub fn push_aero_strut(m: &mut Mesh, a: Vec3, b: Vec3, radius: f32) {
    let dir = b - a;
    if !a.is_finite() || !dir.is_finite() || !finite_pos(radius) || dir.length() <= 1e-6 {
        return;
    }
    let len = dir.length();
    let d = dir.normalized();
    let mut chord_dir = Vec3::X - d * Vec3::X.dot(d);
    if chord_dir.length() < 1e-4 {
        chord_dir = basis_around(d).0;
    } else {
        chord_dir = chord_dir.normalized();
    }
    let side_dir = d.cross(chord_dir).normalized();

    const SEG: usize = 16;
    let a_len = radius * 1.85;
    let b_len = radius * 0.65;
    let mut rows = Vec::with_capacity(2);
    let mut refs = Vec::with_capacity(2);
    for end in [a, b] {
        let mut ring = Vec::with_capacity(SEG);
        let mut rf = Vec::with_capacity(SEG);
        for j in 0..SEG {
            let t = TAU * j as f32 / SEG as f32;
            let (c, s) = (t.cos(), t.sin());
            let taper = 0.65 + 0.35 * c;
            let pt = chord_dir * (a_len * c) + side_dir * (b_len * s * taper);
            ring.push(end + pt);
            let n = (chord_dir * (c / a_len) + side_dir * (s / (b_len * taper))).normalized();
            rf.push(if n == Vec3::ZERO { chord_dir } else { n });
        }
        rows.push(ring);
        refs.push(rf);
    }
    push_grid(m, &rows, &refs, true);
    push_flat_cap(m, a, &rows[0], -d);
    push_flat_cap(m, b, &rows[1], d);

    let boss_l = (radius * 1.8).min(len * 0.25);
    if boss_l > 1e-4 {
        push_collar(m, a, d, radius * 0.9, radius * 1.45, boss_l);
    }
    let axle_l = radius * 2.6;
    push_collar(
        m,
        b - Vec3::Y * (axle_l * 0.5),
        Vec3::Y,
        radius * 0.8,
        radius * 1.25,
        axle_l,
    );
}

/// Wheel: torus-like inflated tire profile around the Y axis.
pub fn push_wheel(mesh: &mut Mesh, center: Vec3, radius: f32, width: f32) {
    if !center.is_finite() || !finite_pos(radius) || !finite_pos(width) {
        return;
    }
    let (r, w) = (radius, width);
    push_lathe_axis(
        mesh,
        center - Vec3::Y * (w * 0.5),
        Vec3::Y,
        &[
            (0.0, 0.0),
            (w * 0.03, r * 0.6),
            (w * 0.12, r * 0.92),
            (w * 0.35, r),
            (w * 0.65, r),
            (w * 0.88, r * 0.92),
            (w * 0.97, r * 0.6),
            (w, 0.0),
        ],
        24,
    );
}

/// Streamlined aerodynamic wheel fairing covering upper ~60% of the wheel, leaving bottom exposed.
pub fn push_wheel_pant(m: &mut Mesh, center: Vec3, radius: f32, width: f32) {
    if !center.is_finite() || !finite_pos(radius) || !finite_pos(width) {
        return;
    }
    let x_aft = center.x - 1.95 * radius;
    let x_fwd = center.x + 1.45 * radius;
    push_dome_fairing(
        m,
        x_aft,
        x_fwd,
        14,
        10,
        &|s| {
            let env = (s.powf(0.85) * (1.0 - s).powf(0.55) * 2.56).clamp(0.04, 1.0);
            (0.68 * width * env, 1.38 * radius * env)
        },
        &|x, _| {
            let s = ((x - x_aft) / (x_fwd - x_aft)).clamp(0.0, 1.0);
            let env = (s.powf(0.85) * (1.0 - s).powf(0.55) * 2.56).clamp(0.04, 1.0);
            // Skirt edge at center.z - 0.22 * radius keeps lower ~39% of tire clearly exposed.
            center.z - 0.22 * radius * env + 0.08 * radius * (1.0 - env)
        },
    );
}

/// Landing skid rod: horizontal runners get upturned sled tips + rubber end caps; vertical/angled
/// legs get clean mounting collars.
pub fn push_skid_rod(m: &mut Mesh, a: Vec3, b: Vec3, radius: f32) {
    let dir = b - a;
    if !a.is_finite() || !dir.is_finite() || !finite_pos(radius) || dir.length() <= 1e-6 {
        return;
    }
    let len = dir.length();
    let is_runner = (a.z - b.z).abs() < 1e-4 && dir.x.hypot(dir.y) > 4.0 * radius;
    if !is_runner {
        push_cylinder(m, a, b, radius, 14, true);
        if len > 2.5 * radius {
            let d = dir.normalized();
            let cl = (radius * 1.8).min(len * 0.22);
            push_collar(m, a, d, radius, radius * 1.32, cl);
            push_collar(m, b, -d, radius, radius * 1.32, cl);
        }
        return;
    }

    let d_xy = Vec3::new(dir.x, dir.y, 0.0).normalized();
    let side = Vec3::Z.cross(d_xy).normalized();
    let tip_lift = (radius * 4.5).min(len * 0.12);

    const PATH_N: usize = 20;
    const RING_N: usize = 12;
    let path_pt = |u: f32| -> Vec3 {
        let base = a.lerp(b, u);
        let lift = if u < 0.14 {
            let t = (0.14 - u) / 0.14;
            tip_lift * t * t
        } else if u > 0.86 {
            let t = (u - 0.86) / 0.14;
            tip_lift * t * t
        } else {
            0.0
        };
        Vec3::new(base.x, base.y, base.z + lift)
    };

    let pts: Vec<Vec3> = (0..=PATH_N)
        .map(|i| path_pt(i as f32 / PATH_N as f32))
        .collect();
    let mut rows: Vec<Vec<Vec3>> = Vec::with_capacity(PATH_N + 1);
    let mut refs: Vec<Vec<Vec3>> = Vec::with_capacity(PATH_N + 1);
    for i in 0..=PATH_N {
        let tan = (pts[(i + 1).min(PATH_N)] - pts[i.saturating_sub(1)]).normalized();
        let norm_up = tan.cross(side).normalized();
        let mut ring = Vec::with_capacity(RING_N);
        let mut rf = Vec::with_capacity(RING_N);
        for j in 0..RING_N {
            let t = TAU * j as f32 / RING_N as f32;
            let rad = side * t.cos() + norm_up * t.sin();
            ring.push(pts[i] + rad * radius);
            rf.push(rad);
        }
        rows.push(ring);
        refs.push(rf);
    }
    push_grid(m, &rows, &refs, true);

    let tan_start = (pts[1] - pts[0]).normalized();
    let tan_end = (pts[PATH_N] - pts[PATH_N - 1]).normalized();
    push_flat_cap(m, pts[0], &rows[0], -tan_start);
    push_flat_cap(m, pts[PATH_N], &rows[PATH_N], tan_end);

    let cap_l = radius * 1.9;
    let cap_r = radius * 1.26;
    for (end_pt, out_dir) in [(pts[0], -tan_start), (pts[PATH_N], tan_end)] {
        push_lathe_axis(
            m,
            end_pt - out_dir * (cap_l * 0.25),
            out_dir,
            &[
                (0.0, 0.0),
                (0.10 * cap_l, cap_r),
                (0.65 * cap_l, cap_r),
                (0.88 * cap_l, cap_r * 0.72),
                (cap_l, 0.0),
            ],
            14,
        );
    }
}

/// Skid crossbar tube with mounting clamp collars at both ends.
pub fn push_skid_crossbar(m: &mut Mesh, a: Vec3, b: Vec3, radius: f32) {
    let dir = b - a;
    if !a.is_finite() || !dir.is_finite() || !finite_pos(radius) || dir.length() <= 1e-6 {
        return;
    }
    push_cylinder(m, a, b, radius, 14, true);
    let len = dir.length();
    if len > 2.5 * radius {
        let d = dir.normalized();
        let cl = (radius * 2.0).min(len * 0.16);
        push_collar(m, a, d, radius, radius * 1.35, cl);
        push_collar(m, b, -d, radius, radius * 1.35, cl);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom3d::aircraft::fallback_profile;

    fn approx(a: f32, b: f32, tol: f32) -> bool {
        (a - b).abs() <= tol
    }

    fn winding_matches_normals(m: &Mesh) -> bool {
        m.indices.as_chunks::<3>().0.iter().all(|t| {
            let p = |i: u32| {
                let v = m.positions[i as usize];
                Vec3::new(v[0], v[1], v[2])
            };
            let n = |i: u32| {
                let v = m.normals[i as usize];
                Vec3::new(v[0], v[1], v[2])
            };
            let f = (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0]));
            f.length() < 1e-12 || f.dot(n(t[0]) + n(t[1]) + n(t[2])) > 0.0
        })
    }

    fn check_clean_mesh(m: &Mesh, label: &str) {
        assert!(!m.is_empty(), "{label} is empty");
        assert!(m.is_valid(), "{label} is invalid");
        assert!(winding_matches_normals(m), "{label} has inward winding");
        for n in &m.normals {
            let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            assert!((l - 1.0).abs() < 1e-3, "{label} non-unit normal {l}");
        }
    }

    #[test]
    fn fuselage_is_closed_rounded_and_sized() {
        let f = FuselageSpec {
            x_nose: 0.2,
            length: 0.9,
            diameter: 0.11,
            z_axis: -0.02,
            structure: None,
        };
        let mut m = Mesh::new();
        push_fuselage(&mut m, &f);
        assert!(m.is_valid() && !m.is_empty());
        let (a, b) = m.bounds().unwrap();
        assert!(approx(b.x, 0.2, 1e-4) && approx(a.x, -0.7, 1e-4));
        assert!(approx(b.y - a.y, 0.11, 2e-3), "genişlik {}", b.y - a.y);
        // Yükseklik genişlikten küçük, eksen z_axis civarında ortalı.
        assert!(approx(b.z - a.z, 0.11 * 0.92, 2e-3));
        assert!(approx((a.z + b.z) * 0.5, -0.02, 1e-3));
        // Kutu değil: kesit köşesi (|y|,|z| = tam yarıçap) dışarıda kalmaz.
        let corner = m
            .positions
            .iter()
            .filter(|p| p[0] > -0.3 && p[0] < 0.0)
            .map(|p| (p[1] * p[1] + (p[2] + 0.02).powi(2)).sqrt())
            .fold(0.0, f32::max);
        assert!(corner < 0.055 * 1.05, "{corner}");
    }

    #[test]
    fn propeller_has_blades_within_radius() {
        let mut m2 = Mesh::new();
        push_propeller(&mut m2, Vec3::new(1.0, 0.0, 0.0), Vec3::X, 0.1, 2, 0.0);
        let mut m3 = Mesh::new();
        push_propeller(&mut m3, Vec3::new(1.0, 0.0, 0.0), Vec3::X, 0.1, 3, 0.0);
        assert!(m2.is_valid() && m3.is_valid());
        assert!(winding_matches_normals(&m2) && winding_matches_normals(&m3));
        assert!(m3.triangle_count() > m2.triangle_count());
        let (a, b) = m2.bounds().unwrap();
        // İki kanat Y/Z düzleminde yaklaşık yarıçap kadar uzanır, eksen boyunca ince kalır.
        let reach = (b.y - a.y).max(b.z - a.z);
        assert!(reach > 0.18 && reach < 0.2001, "{reach}");
        assert!(b.x - a.x < 0.05);
        for p in &m2.positions {
            let r_plane = p[1].hypot(p[2]);
            assert!(
                r_plane <= 0.1 + 1e-5,
                "prop vertex exceeded radius: {r_plane}"
            );
        }
        // Kanat sayısı sınırlanır.
        let mut m9 = Mesh::new();
        push_propeller(&mut m9, Vec3::ZERO, Vec3::Z, 0.1, 9, 0.0);
        let mut m6 = Mesh::new();
        push_propeller(&mut m6, Vec3::ZERO, Vec3::Z, 0.1, 6, 0.0);
        assert_eq!(m9.triangle_count(), m6.triangle_count());
    }

    #[test]
    fn bad_inputs_add_nothing() {
        let mut m = Mesh::new();
        push_propeller(&mut m, Vec3::ZERO, Vec3::ZERO, 0.1, 2, 0.0);
        push_propeller(&mut m, Vec3::ZERO, Vec3::Z, f32::NAN, 2, 0.0);
        push_wheel(&mut m, Vec3::ZERO, -1.0, 0.1);
        push_wheel(&mut m, Vec3::new(f32::NAN, 0.0, 0.0), 0.1, 0.1);
        let bad_fuse = FuselageSpec {
            x_nose: f32::NAN,
            length: 0.9,
            diameter: 0.1,
            z_axis: 0.0,
            structure: None,
        };
        let neg_fuse = FuselageSpec {
            x_nose: 0.2,
            length: -1.0,
            diameter: 0.1,
            z_axis: 0.0,
            structure: None,
        };
        let wing = SurfaceSpec {
            root_le: Vec3::ZERO,
            semi_span: 0.8,
            c_root: 0.25,
            c_tip: 0.15,
            sweep_le_deg: 0.0,
            dihedral_deg: 0.0,
            twist_tip_deg: 0.0,
            structure: None,
            profile: fallback_profile(),
            mirrored: true,
        };
        push_fuselage_canopy(&mut m, &bad_fuse);
        push_fuselage_canopy(&mut m, &neg_fuse);
        push_wing_fillet(&mut m, &bad_fuse, &wing);
        push_tail_fairing(&mut m, &neg_fuse, &wing);
        let mut bad_wing = wing.clone();
        bad_wing.semi_span = f32::INFINITY;
        push_winglet_blend(&mut m, &bad_wing);
        let mut m2 = Mesh::new();
        push_multirotor_chassis(&mut m, &mut m2, Vec3::ZERO, f32::NAN, 0.003);
        push_multirotor_chassis(&mut m, &mut m2, Vec3::ZERO, 0.04, -0.003);
        push_multirotor_canopy(&mut m, Vec3::new(f32::INFINITY, 0.0, 0.0), 0.04, 0.003);
        push_multirotor_arm(&mut m, Vec3::ZERO, Vec3::ZERO, 0.006, true, true, 0.01);
        push_boom_tube(&mut m, Vec3::ZERO, Vec3::X, -0.01);
        push_motor(&mut m, Vec3::ZERO, Vec3::ZERO, 0.01, 0.02);
        push_motor(&mut m, Vec3::ZERO, Vec3::Z, 0.0, 0.02);
        push_aero_strut(&mut m, Vec3::ZERO, Vec3::X, f32::NAN);
        push_wheel_pant(&mut m, Vec3::ZERO, 0.04, -0.01);
        push_skid_rod(&mut m, Vec3::ZERO, Vec3::X, 0.0);
        push_skid_crossbar(&mut m, Vec3::ZERO, Vec3::new(f32::NAN, 0.0, 0.0), 0.004);
        assert!(m.is_empty() && m2.is_empty());
    }

    #[test]
    fn wheel_is_a_disc_around_y() {
        let mut m = Mesh::new();
        push_wheel(&mut m, Vec3::new(0.0, 0.3, 0.1), 0.04, 0.02);
        assert!(m.is_valid());
        let (a, b) = m.bounds().unwrap();
        assert!(approx(b.y - a.y, 0.02, 1e-4) && approx((a.y + b.y) * 0.5, 0.3, 1e-4));
        assert!(approx(b.x - a.x, 0.08, 1e-3) && approx(b.z - a.z, 0.08, 1e-3));
    }

    #[test]
    fn detailed_aerostructure_and_airframe_builders_are_valid_outward_and_bounded() {
        let f = FuselageSpec {
            x_nose: 0.25,
            length: 0.95,
            diameter: 0.12,
            z_axis: -0.025,
            structure: None,
        };
        let wing = SurfaceSpec {
            root_le: Vec3::ZERO,
            semi_span: 0.8,
            c_root: 0.24,
            c_tip: 0.14,
            sweep_le_deg: 5.0,
            dihedral_deg: 0.0,
            twist_tip_deg: 0.0,
            structure: None,
            profile: fallback_profile(),
            mirrored: true,
        };
        let h_tail = SurfaceSpec {
            root_le: Vec3::new(-0.62, 0.0, 0.0),
            semi_span: 0.22,
            c_root: 0.12,
            c_tip: 0.09,
            sweep_le_deg: 8.0,
            dihedral_deg: 0.0,
            twist_tip_deg: 0.0,
            structure: None,
            profile: fallback_profile(),
            mirrored: true,
        };
        let v_tail = SurfaceSpec {
            root_le: Vec3::new(-0.62, 0.0, 0.0),
            semi_span: 0.18,
            c_root: 0.14,
            c_tip: 0.09,
            sweep_le_deg: 30.0,
            dihedral_deg: 90.0,
            twist_tip_deg: 0.0,
            structure: None,
            profile: fallback_profile(),
            mirrored: false,
        };
        let winglet = SurfaceSpec {
            root_le: Vec3::new(-0.1, 0.6, 0.0),
            semi_span: 0.14,
            c_root: 0.14,
            c_tip: 0.08,
            sweep_le_deg: 35.0,
            dihedral_deg: 90.0,
            twist_tip_deg: 0.0,
            structure: None,
            profile: fallback_profile(),
            mirrored: true,
        };

        let mut canopy = Mesh::new();
        push_fuselage_canopy(&mut canopy, &f);
        check_clean_mesh(&canopy, "fuselage_canopy");
        let (ca, cb) = canopy.bounds().unwrap();
        assert!(approx(ca.y + cb.y, 0.0, 1e-4));

        let mut fillet = Mesh::new();
        push_wing_fillet(&mut fillet, &f, &wing);
        check_clean_mesh(&fillet, "wing_fillet");
        assert!(fillet.bounds().unwrap().0.y >= 0.0);

        let mut f_nan_z = f.clone();
        f_nan_z.z_axis = f32::NAN;
        let mut fillet_nan = Mesh::new();
        push_wing_fillet(&mut fillet_nan, &f_nan_z, &wing);
        check_clean_mesh(&fillet_nan, "wing_fillet_nan_z");

        let mut h_fair = Mesh::new();
        push_tail_fairing(&mut h_fair, &f, &h_tail);
        check_clean_mesh(&h_fair, "tail_fairing_h");
        let (ha, hb) = h_fair.bounds().unwrap();
        assert!(approx(ha.y + hb.y, 0.0, 1e-4));

        let mut v_fair = Mesh::new();
        push_tail_fairing(&mut v_fair, &f, &v_tail);
        check_clean_mesh(&v_fair, "tail_fairing_v");
        let (va, vb) = v_fair.bounds().unwrap();
        assert!(approx(va.y + vb.y, 0.0, 1e-4));

        let mut wl = Mesh::new();
        push_winglet_blend(&mut wl, &winglet);
        check_clean_mesh(&wl, "winglet_blend");

        let mut strut = Mesh::new();
        push_aero_strut(
            &mut strut,
            Vec3::new(-0.1, 0.04, -0.05),
            Vec3::new(-0.1, 0.14, -0.18),
            0.005,
        );
        check_clean_mesh(&strut, "aero_strut");

        let mut pant = Mesh::new();
        let wc = Vec3::new(-0.1, 0.14, -0.18);
        let wr = 0.04;
        push_wheel_pant(&mut pant, wc, wr, 0.022);
        check_clean_mesh(&pant, "wheel_pant");
        let (pa, pb) = pant.bounds().unwrap();
        assert!(
            pa.z > wc.z - wr * 0.4,
            "pant must expose lower tire: {} vs {}",
            pa.z,
            wc.z - wr
        );
        assert!(pb.z > wc.z + wr * 0.8);
    }

    #[test]
    fn multirotor_hardware_builders_are_valid_outward_and_symmetric() {
        let mut m_body = Mesh::new();
        let mut m_bay = Mesh::new();
        push_multirotor_chassis(&mut m_body, &mut m_bay, Vec3::ZERO, 0.045, 0.003);
        check_clean_mesh(&m_body, "mr_body");
        check_clean_mesh(&m_bay, "mr_bay");
        let (ba, bb) = m_body.bounds().unwrap();
        assert!(approx(ba.y + bb.y, 0.0, 1e-5));
        let (ya, yb) = m_bay.bounds().unwrap();
        assert!(approx(ya.y + yb.y, 0.0, 1e-5));

        let mut m_canopy = Mesh::new();
        push_multirotor_canopy(&mut m_canopy, Vec3::ZERO, 0.045, 0.003);
        check_clean_mesh(&m_canopy, "mr_canopy");
        let (ca, cb) = m_canopy.bounds().unwrap();
        assert!(approx(ca.y + cb.y, 0.0, 1e-5));

        let mut m_arm = Mesh::new();
        push_multirotor_arm(
            &mut m_arm,
            Vec3::ZERO,
            Vec3::new(0.12, 0.12, 0.0),
            0.007,
            false,
            true,
            0.014,
        );
        check_clean_mesh(&m_arm, "mr_arm");

        let mut m_boom = Mesh::new();
        push_boom_tube(
            &mut m_boom,
            Vec3::new(-0.3, 0.2, 0.0),
            Vec3::new(0.3, 0.2, 0.0),
            0.01,
        );
        check_clean_mesh(&m_boom, "boom_tube");

        let mut m_motor = Mesh::new();
        let mr = 0.014;
        push_motor(&mut m_motor, Vec3::new(0.0, 0.0, 0.03), Vec3::Z, mr, 0.018);
        check_clean_mesh(&m_motor, "motor");
        let (ma, mb) = m_motor.bounds().unwrap();
        assert!(mb.x <= mr + 1e-5 && ma.x >= -mr - 1e-5);
        assert!(mb.y <= mr + 1e-5 && ma.y >= -mr - 1e-5);

        let mut m_skid = Mesh::new();
        push_skid_rod(
            &mut m_skid,
            Vec3::new(-0.06, 0.03, -0.05),
            Vec3::new(0.06, 0.03, -0.05),
            0.003,
        );
        push_skid_rod(
            &mut m_skid,
            Vec3::new(0.02, 0.03, 0.0),
            Vec3::new(0.02, 0.03, -0.05),
            0.003,
        );
        check_clean_mesh(&m_skid, "skid_rod");

        let mut m_cross = Mesh::new();
        push_skid_crossbar(
            &mut m_cross,
            Vec3::new(0.02, -0.03, 0.0),
            Vec3::new(0.02, 0.03, 0.0),
            0.0025,
        );
        check_clean_mesh(&m_cross, "skid_crossbar");
        let (xa, xb) = m_cross.bounds().unwrap();
        assert!(approx(xa.y + xb.y, 0.0, 1e-5));

        let mut m_bat = Mesh::new();
        push_multirotor_battery(&mut m_bat, Vec3::ZERO, 0.045, 0.003);
        check_clean_mesh(&m_bat, "mr_battery");
        let (bta, btb) = m_bat.bounds().unwrap();
        assert!(approx(bta.y + btb.y, 0.0, 1e-5));

        let mut m_pod = Mesh::new();
        push_nav_light_pod(&mut m_pod, Vec3::new(0.0, 0.1, 0.0), 0.008);
        check_clean_mesh(&m_pod, "nav_light_pod");
    }

    #[test]
    fn gimbal_turret_and_pitot_tube_are_valid_and_bounded() {
        let f = FuselageSpec {
            x_nose: 0.25,
            length: 0.95,
            diameter: 0.12,
            z_axis: -0.025,
            structure: None,
        };
        let mut housing = Mesh::new();
        let mut lens = Mesh::new();
        push_gimbal_turret(&mut housing, &mut lens, &f, 0.12);
        check_clean_mesh(&housing, "gimbal_housing");
        check_clean_mesh(&lens, "gimbal_lens");
        let (ha, hb) = housing.bounds().unwrap();
        assert!(approx(ha.y + hb.y, 0.0, 1e-4));
        let (la, lb) = lens.bounds().unwrap();
        assert!(approx(la.y + lb.y, 0.0, 1e-4));
        assert!(la.z > f.z_axis - 0.92 * 0.06 - 0.12);

        let wing = SurfaceSpec {
            root_le: Vec3::ZERO,
            semi_span: 0.8,
            c_root: 0.24,
            c_tip: 0.14,
            sweep_le_deg: 5.0,
            dihedral_deg: 3.0,
            twist_tip_deg: 0.0,
            structure: None,
            profile: fallback_profile(),
            mirrored: true,
        };
        let mut pitot = Mesh::new();
        push_pitot_tube(&mut pitot, &wing);
        check_clean_mesh(&pitot, "pitot_tube");
        let (pa, pb) = pitot.bounds().unwrap();
        assert!(pb.x > 0.01, "pitot should extend forward of wing LE");
        assert!(
            pa.y > 0.2 && pb.y < 0.4,
            "pitot should sit at ~35% semi-span"
        );
    }
}
