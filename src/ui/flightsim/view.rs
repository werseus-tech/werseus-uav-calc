// SPDX-License-Identifier: AGPL-3.0-or-later
//! 3D chase view of the simulated aircraft, drawn with the shared viewport renderer.
//!
//! The renderer draws its scene in the scene frame with one view-projection matrix, so the
//! aircraft's motion is folded into that matrix (model transform) and the ground grid is
//! transformed into the aircraft frame on the CPU each frame (a few hundred vertices).
use crate::geom3d::{ControlPart, ControlRole, Mat4, Scene, Vec3};
use crate::sim::aero::Surfaces;
use crate::sim::math::V3;
use crate::sim::vehicle::Mixing;
use crate::sim::{EnvironmentKind, Sim, WorldMesh};
use crate::ui::theme::Tokens;
use crate::ui::viewport3d::{self, DisplayStyle, gl};
use egui::{Rect, Ui};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

/// Visual maximum propeller angular velocity [rad/s] at `motor_n = 1.0`, kept well below the
/// 60 Hz Nyquist aliasing frequency so rotation speed differences remain clearly visible.
const MAX_PROP_OMEGA_RAD_S: f32 = 34.0;

/// Sentinel scene version used when hiding the airframe mesh in nose-gimbal FPV mode.
const EMPTY_SCENE_VERSION: u64 = u64::MAX;

/// Camera viewpoint for the flight simulator 3D view.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum CameraMode {
    #[default]
    Chase,
    NoseGimbal,
}

pub struct ChaseView {
    pub scene: Arc<Scene>,
    pub scene_version: u64,
    empty_scene: Arc<Scene>,
    renderer: Arc<Mutex<Option<gl::Renderer>>>,
    gl_failed: Arc<AtomicBool>,
    grid_version: u64,
    world: Arc<WorldMesh>,
    world_env: EnvironmentKind,
    world_center: (i32, i32),
    world_dark: bool,
    world_version: u64,
    rotor_angles: Vec<f32>,
    last_sim_t: f64,
    /// Active camera mode (chase vs. nose EO/IR gimbal FPV).
    pub cam_mode: CameraMode,
    /// Camera heading (smoothed) [rad], orbit offsets and zoom set by the mouse.
    cam_heading: f64,
    pub yaw_offset: f32,
    pub pitch: f32,
    pub zoom: f32,
    /// Wind streak particles (render world, metres) and their random generator state.
    streaks: Vec<Vec3>,
    streak_rng: u64,
    /// Logged flight path during a replay: (playback time [s], render-world point), built
    /// once when the replay starts; `replay_now` splits it into flown and still to come.
    replay_path: Option<Arc<Vec<(f64, Vec3)>>>,
    pub replay_now: f64,
}

impl Default for ChaseView {
    fn default() -> Self {
        Self {
            scene: Arc::new(Scene::default()),
            scene_version: 0,
            empty_scene: Arc::new(Scene::default()),
            renderer: Arc::new(Mutex::new(None)),
            gl_failed: Arc::new(AtomicBool::new(false)),
            grid_version: 0,
            world: Arc::new(WorldMesh::default()),
            world_env: EnvironmentKind::default(),
            world_center: (i32::MAX, i32::MAX),
            world_dark: true,
            world_version: 0,
            rotor_angles: Vec::new(),
            last_sim_t: 0.0,
            cam_mode: CameraMode::default(),
            cam_heading: 0.0,
            yaw_offset: 0.0,
            pitch: 0.28,
            zoom: 1.0,
            streaks: Vec::new(),
            streak_rng: 0x9E37_79B9_7F4A_7C15,
            replay_path: None,
            replay_now: 0.0,
        }
    }
}

/// Number of wind streak particles around the aircraft.
const STREAK_COUNT: usize = 70;
/// Seconds of air travel one streak shows (its length is wind speed times this).
const STREAK_SECONDS: f32 = 0.35;
/// Wind sock position (NED x, y) next to the spawn point [m] and pole height [m].
const SOCK_NED: (f64, f64) = (-12.0, 14.0);
const SOCK_POLE: f32 = 4.0;
/// Wind speed at which the sock flies horizontally (15 kt, the usual full-scale sock).
const SOCK_FULL_SPEED: f64 = 7.7;

/// Camera eye kept clear of the terrain: above the ground around the eye (the rendered
/// mountain mesh interpolates between vertices 10-20 m apart, so a neighbourhood is
/// sampled, not one point) and with a clear line of sight to the target.
pub fn clear_terrain(env: EnvironmentKind, eye: Vec3, target: Vec3) -> Vec3 {
    let ground = |x: f32, y: f32| env.ground_height(x as f64, -y as f64) as f32;
    let (margin, radius) = if env == EnvironmentKind::Mountains {
        (2.5, 12.0)
    } else {
        (0.35, 0.0)
    };
    let mut eye = eye;
    let mut h = ground(eye.x, eye.y);
    if radius > 0.0 {
        for (dx, dy) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
            h = h.max(ground(eye.x + dx * radius, eye.y + dy * radius));
        }
    }
    eye.z = eye.z.max(h + margin);
    if env == EnvironmentKind::Mountains {
        // Raise the eye until the sight line to the target clears the ridges in between
        // (points close to the target are skipped: a crashed aircraft sits in the slope).
        for i in 2..10 {
            let f = i as f32 / 10.0;
            let pt = target + (eye - target) * f;
            let g = ground(pt.x, pt.y) + margin;
            if pt.z < g {
                eye.z += (g - pt.z) / f;
            }
        }
    }
    eye
}

/// True when the terrain blocks the line of sight from the camera `eye` to the point `p`
/// (render world). Used for the wind cues, which are painted over the 3D image without a
/// depth test.
pub fn terrain_hides(env: EnvironmentKind, eye: Vec3, p: Vec3) -> bool {
    const SAMPLES: usize = 16;
    (1..SAMPLES).any(|i| {
        let pt = eye + (p - eye) * (i as f32 / SAMPLES as f32);
        (pt.z as f64) < env.ground_height(pt.x as f64, -pt.y as f64)
    })
}

/// Clip-space projection to screen; `None` behind (or too close to) the camera.
fn project(vp: &Mat4, p: Vec3, rect: Rect) -> Option<egui::Pos2> {
    let c = &vp.cols;
    let x = c[0][0] * p.x + c[1][0] * p.y + c[2][0] * p.z + c[3][0];
    let y = c[0][1] * p.x + c[1][1] * p.y + c[2][1] * p.z + c[3][1];
    let w = c[0][3] * p.x + c[1][3] * p.y + c[2][3] * p.z + c[3][3];
    if w < 0.1 {
        return None;
    }
    let (nx, ny) = (x / w, y / w);
    if nx.abs() > 1.5 || ny.abs() > 1.5 {
        return None;
    }
    Some(egui::pos2(
        rect.left() + (nx * 0.5 + 0.5) * rect.width(),
        rect.top() + (0.5 - ny * 0.5) * rect.height(),
    ))
}

/// Uniform random number in [0, 1) from a xorshift state.
fn next_unit(state: &mut u64) -> f32 {
    *state ^= *state << 13;
    *state ^= *state >> 7;
    *state ^= *state << 17;
    ((*state >> 40) as f32) / ((1u64 << 24) as f32)
}

/// Deflection angle [rad] for a control surface part after the mixer.
/// Positive angle rotates the trailing edge toward the surface's `+up` normal
/// (elevator/aileron/elevon up, rudder right).
pub fn control_deflection_rad(
    role: ControlRole,
    is_right: bool,
    surfaces: Surfaces,
    mixing: Mixing,
) -> f32 {
    let m = surfaces.mixed(mixing);
    let frac = match (mixing, role) {
        (Mixing::Elevon, ControlRole::Elevon | ControlRole::Aileron) => {
            if is_right {
                (m.elevator + m.aileron).clamp(-1.0, 1.0)
            } else {
                (m.elevator - m.aileron).clamp(-1.0, 1.0)
            }
        }
        (Mixing::VTail, ControlRole::Ruddervator) => {
            if is_right {
                (m.elevator - m.rudder).clamp(-1.0, 1.0)
            } else {
                (m.elevator + m.rudder).clamp(-1.0, 1.0)
            }
        }
        (_, ControlRole::Aileron) => {
            if is_right {
                m.aileron
            } else {
                -m.aileron
            }
        }
        (_, ControlRole::Elevator) => m.elevator,
        (_, ControlRole::Rudder) => m.rudder,
        (_, ControlRole::Ruddervator) => {
            if is_right {
                (m.elevator - m.rudder).clamp(-1.0, 1.0)
            } else {
                (m.elevator + m.rudder).clamp(-1.0, 1.0)
            }
        }
        (_, ControlRole::Elevon) => {
            if is_right {
                (m.elevator + m.aileron).clamp(-1.0, 1.0)
            } else {
                (m.elevator - m.aileron).clamp(-1.0, 1.0)
            }
        }
        (_, ControlRole::Flap) => 0.0,
    };
    (frac * crate::sim::vehicle::DELTA_MAX) as f32
}

/// Model matrix in aircraft-scene coordinates rotating a control surface about its hinge line.
pub fn control_model_matrix(part: &ControlPart, angle_rad: f32) -> Mat4 {
    Mat4::rotation_around(part.hinge_pivot, part.hinge_axis, angle_rad)
}

/// Matches each drawn [`crate::geom3d::RotorPart`] to its index in `sim.params.rotors` / `sim.motor_n`.
pub fn match_rotor_indices(scene: &Scene, sim: &Sim) -> Vec<Option<usize>> {
    let cg = sim.params.scene_cg;
    scene
        .rotors
        .iter()
        .map(|rp| {
            let is_lift = rp.axis.z.abs() > 0.5;
            let mut best: Option<(usize, f32)> = None;
            for (k, sr) in sim.params.rotors.iter().enumerate() {
                if sr.lift != is_lift {
                    continue;
                }
                let s_pos = Vec3::new(
                    cg[0] + sr.pos.x as f32,
                    cg[1] - sr.pos.y as f32,
                    cg[2] - sr.pos.z as f32,
                );
                let d = if is_lift {
                    (s_pos - rp.center).length()
                } else {
                    (s_pos.x - rp.center.x).hypot(s_pos.y - rp.center.y)
                };
                if best.is_none_or(|(_, bd)| d < bd) {
                    best = Some((k, d));
                }
            }
            best.map(|(k, _)| k)
        })
        .collect()
}

/// Advances a propeller's visual phase angle [rad] proportionally to `motor_n`.
/// Stopped (`motor_n <= 1e-4`) or paused (`dt <= 0`) motors keep their exact angle.
pub fn advance_rotor_angle(angle: f32, motor_n: f64, spin: f64, dt: f32) -> f32 {
    let a = if angle.is_finite() { angle } else { 0.0 };
    if !(motor_n.is_finite() && dt.is_finite()) || motor_n <= 1e-4 || dt <= 0.0 {
        return a;
    }
    let dir = if spin.is_finite() && spin < 0.0 {
        -1.0_f32
    } else {
        1.0_f32
    };
    let n = (motor_n as f32).clamp(0.0, 1.5);
    (a + dir * n * MAX_PROP_OMEGA_RAD_S * dt).rem_euclid(std::f32::consts::TAU)
}

/// Translucent blur-disc opacity multiplier in `[0, 1]` from normalised rotor speed `motor_n`.
pub fn rotor_disc_alpha(motor_n: f64) -> f32 {
    if !motor_n.is_finite() || motor_n <= 0.15 {
        return 0.0;
    }
    (((motor_n as f32) - 0.15) / 0.65).clamp(0.0, 1.0)
}

/// NED -> render world (x north, y west, z up).
fn ned_to_render(v: V3) -> Vec3 {
    Vec3::new(v.x as f32, -v.y as f32, -v.z as f32)
}

/// Rotation (columns) of the scene frame into the render world for the sim attitude.
fn rotation(sim: &Sim) -> [Vec3; 3] {
    // R = C * Rq * C with C = diag(1, -1, -1) (scene frame <-> FRD and NED <-> render).
    let c = |v: V3| Vec3::new(v.x as f32, -v.y as f32, -v.z as f32);
    let q = sim.state.q;
    [
        c(q.rotate(V3::new(1.0, 0.0, 0.0))),
        c(q.rotate(V3::new(0.0, -1.0, 0.0))),
        c(q.rotate(V3::new(0.0, 0.0, -1.0))),
    ]
}

fn mat_from(r: &[Vec3; 3], t: Vec3) -> Mat4 {
    Mat4 {
        cols: [
            [r[0].x, r[0].y, r[0].z, 0.0],
            [r[1].x, r[1].y, r[1].z, 0.0],
            [r[2].x, r[2].y, r[2].z, 0.0],
            [t.x, t.y, t.z, 1.0],
        ],
    }
}

/// R^T * v
fn inv_rot(r: &[Vec3; 3], v: Vec3) -> Vec3 {
    Vec3::new(r[0].dot(v), r[1].dot(v), r[2].dot(v))
}

/// Computes `(eye, target, up)` in render-world coordinates for the nose EO/IR gimbal camera.
///
/// The eye sits slightly ahead of the nose tip and slightly below the centerline so it stays
/// clear of the airframe; `yaw_offset` and `pitch` act as smooth gimbal pan and tilt.
pub fn nose_gimbal_camera(
    sim: &Sim,
    scene: &Scene,
    yaw_offset: f32,
    pitch: f32,
) -> (Vec3, Vec3, Vec3) {
    let cg = sim.params.scene_cg;
    let cg = Vec3::new(cg[0], cg[1], cg[2]);
    let r = rotation(sim);
    let pos = ned_to_render(sim.state.pos);
    let nose_dx = if !scene.is_empty() && scene.bounds_max.x.is_finite() {
        (scene.bounds_max.x - cg.x).max(0.15) + 0.20
    } else {
        0.45
    };
    let nose_dz = -0.08_f32;
    let mut eye = pos + r[0] * nose_dx + r[2] * nose_dz;
    let ground_z = sim.env.ground_height(eye.x as f64, -eye.y as f64) as f32 + 0.15;
    eye.z = eye.z.max(ground_z);

    let pan = if yaw_offset.is_finite() {
        yaw_offset.clamp(-1.4, 1.4)
    } else {
        0.0
    };
    let tilt = if pitch.is_finite() {
        (-(pitch - 0.28) - 0.06).clamp(-1.2, 0.5)
    } else {
        -0.06
    };
    // Body-frame look direction (scene axes: +X forward, +Y left, +Z up).
    let dir_body = Vec3::new(tilt.cos() * pan.cos(), -tilt.cos() * pan.sin(), tilt.sin());
    let look_dir = (r[0] * dir_body.x + r[1] * dir_body.y + r[2] * dir_body.z).normalized();
    let up = if look_dir.dot(Vec3::Z).abs() > 0.96 {
        r[2]
    } else {
        Vec3::Z
    };
    let target = eye + look_dir * 50.0;
    (eye, target, up)
}

impl ChaseView {
    pub fn gl_failed(&self) -> bool {
        self.gl_failed.load(Ordering::Relaxed)
    }

    #[cfg(test)]
    pub fn force_gl_failure(&self) {
        self.gl_failed.store(true, Ordering::Relaxed);
    }

    /// Sets (or clears) the logged path drawn during a replay; points are simulator NED.
    pub fn set_replay_path(&mut self, path: Option<&[(f64, V3)]>) {
        self.replay_path =
            path.map(|p| Arc::new(p.iter().map(|&(t, v)| (t, ned_to_render(v))).collect()));
        self.replay_now = 0.0;
    }

    pub fn has_replay_path(&self) -> bool {
        self.replay_path.is_some()
    }

    pub fn set_scene(&mut self, scene: Scene) {
        self.rotor_angles.resize(scene.rotors.len(), 0.0);
        self.scene = Arc::new(scene);
        self.scene_version = self.scene_version.wrapping_add(1);
    }

    fn dynamic_parts(&mut self, sim: &Sim) -> gl::DynamicParts {
        let mixing = sim
            .params
            .wing
            .as_ref()
            .map_or(Mixing::Conventional, |w| w.mixing);
        let control_models = self
            .scene
            .controls
            .iter()
            .map(|c| {
                let ang = control_deflection_rad(c.role, c.is_right, sim.surfaces, mixing);
                control_model_matrix(c, ang).to_cols_array()
            })
            .collect();

        let sim_dt = if sim.t.is_finite() && sim.t > self.last_sim_t {
            ((sim.t - self.last_sim_t) as f32).clamp(0.0, 0.1)
        } else {
            0.0
        };
        self.last_sim_t = if sim.t.is_finite() { sim.t } else { 0.0 };

        if self.rotor_angles.len() != self.scene.rotors.len() {
            self.rotor_angles.resize(self.scene.rotors.len(), 0.0);
        }
        let matched = match_rotor_indices(&self.scene, sim);
        let mut prop_models = Vec::with_capacity(self.scene.rotors.len());
        let mut disc_alphas = Vec::with_capacity(self.scene.rotors.len());
        for (i, rp) in self.scene.rotors.iter().enumerate() {
            let (n, spin) = matched[i]
                .map(|k| {
                    let n = sim.motor_n.get(k).copied().unwrap_or(0.0);
                    let spin = sim.params.rotors.get(k).map_or(1.0, |r| r.spin);
                    (n, spin)
                })
                .unwrap_or((0.0, 1.0));
            let ang = advance_rotor_angle(self.rotor_angles[i], n, spin, sim_dt);
            self.rotor_angles[i] = ang;
            prop_models.push(Mat4::rotation_around(rp.center, rp.axis, ang).to_cols_array());
            disc_alphas.push(rotor_disc_alpha(n));
        }

        gl::DynamicParts {
            control_models,
            prop_models,
            disc_alphas,
        }
    }

    /// Paints the 3D view into `rect`.
    pub fn paint(&mut self, ui: &mut Ui, rect: Rect, sim: &Sim, tk: &Tokens, dt: f32) {
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, tk.viewport_bg);
        let aspect = (rect.width() / rect.height().max(1.0)).max(0.1);

        // --- Model transform: scene -> render world.
        let cg = sim.params.scene_cg;
        let cg = Vec3::new(cg[0], cg[1], cg[2]);
        let r = rotation(sim);
        let pos = ned_to_render(sim.state.pos);
        let model = mat_from(&r, pos) * Mat4::translation(-cg);

        // --- Camera: chase orbit or nose EO/IR gimbal FPV.
        let radius = self.scene.radius().max(0.3);
        let (eye, target, up, fov_rad) = match self.cam_mode {
            CameraMode::Chase => {
                let (_, _, psi) = sim.state.q.to_euler();
                let k = 1.0 - (-(dt as f64) * 2.0).exp();
                let d = crate::sim::math::wrap_pi(psi - self.cam_heading);
                self.cam_heading = crate::sim::math::wrap_pi(self.cam_heading + d * k);
                let dist = (radius * 3.2).max(1.6) * self.zoom.clamp(0.3, 6.0);
                let hd = self.cam_heading as f32 + self.yaw_offset;
                let fwd = Vec3::new(hd.cos(), -hd.sin(), 0.0);
                let pitch = self.pitch.clamp(-0.2, 1.4);
                let eye = pos - fwd * (dist * pitch.cos()) + Vec3::Z * (dist * pitch.sin());
                let target = pos + Vec3::Z * (radius * 0.15);
                let eye = clear_terrain(sim.env, eye, target);
                (eye, target, Vec3::Z, 50f32.to_radians())
            }
            CameraMode::NoseGimbal => {
                let (eye, target, up) =
                    nose_gimbal_camera(sim, &self.scene, self.yaw_offset, self.pitch);
                let fov = (52.0 / self.zoom.clamp(0.5, 4.0))
                    .clamp(12.0, 75.0)
                    .to_radians();
                (eye, target, up, fov)
            }
        };
        let view = Mat4::look_at(eye, target, up);
        // Yakın düzlem 0,25 m: 24 bit derinlikte pist katmanları (asfalt / orta şerit / boya,
        // santimetre arayla) birkaç yüz metreye kadar ayrışır; 0,08 m'de uzaktaki çizgiler
        // asfaltla titreşip kayıyordu.
        let proj = Mat4::perspective(fov_rad, aspect, 0.25, 3000.0);
        let world_vp_mat = proj * view;
        let vp = world_vp_mat * model;

        // --- Procedural environment mesh (rebuilt only when env/theme/tile changes).
        let qx = (sim.state.pos.x / 100.0).round() as i32;
        let qy = (sim.state.pos.y / 100.0).round() as i32;
        if self.world_version == 0
            || self.world_env != sim.env
            || self.world_center != (qx, qy)
            || self.world_dark != tk.dark
        {
            self.world_version = self.world_version.wrapping_add(1).max(1);
            self.world_env = sim.env;
            self.world_center = (qx, qy);
            self.world_dark = tk.dark;
            self.world = Arc::new(WorldMesh::build(
                sim.env,
                qx as f64 * 100.0,
                qy as f64 * 100.0,
                tk.dark,
                self.world_version,
            ));
        }

        // --- Ground grid around the aircraft (subtle reference lines on OpenField only).
        let to_model = |w: Vec3| inv_rot(&r, w - pos) + cg;
        let to_arr = |w: Vec3| {
            let v = to_model(w);
            [v.x, v.y, v.z]
        };
        let mut grid = gl::GridData {
            version: {
                self.grid_version = self.grid_version.wrapping_add(1);
                self.grid_version
            },
            ..Default::default()
        };
        if sim.env == EnvironmentKind::OpenField {
            let step = 20.0_f32;
            let half = 14;
            let (cx, cy) = (
                (pos.x / (step * 5.0)).round() * step * 5.0,
                (pos.y / (step * 5.0)).round() * step * 5.0,
            );
            for i in -half..=half {
                let o = i as f32 * step;
                let major = ((cx + o) / step).round() as i64 % 5 == 0;
                let e = half as f32 * step;
                for (a, b) in [
                    (
                        Vec3::new(cx + o, cy - e, 0.02),
                        Vec3::new(cx + o, cy + e, 0.02),
                    ),
                    (
                        Vec3::new(cx - e, cy + o, 0.02),
                        Vec3::new(cx + e, cy + o, 0.02),
                    ),
                ] {
                    let dst = if major {
                        &mut grid.major
                    } else {
                        &mut grid.minor
                    };
                    dst.push(to_arr(a));
                    dst.push(to_arr(b));
                }
            }
        }

        let world_light = (Vec3::new(-0.48, 0.36, 0.78)).normalized();
        let world_fill = (Vec3::new(0.60, -0.50, 0.32)).normalized();
        let eye_m = to_model(eye);
        let ld = inv_rot(&r, world_light);
        let fd = inv_rot(&r, world_fill);
        let (sky, ground) = if tk.dark {
            ([0.55, 0.62, 0.74], [0.20, 0.21, 0.25])
        } else {
            ([0.80, 0.85, 0.94], [0.46, 0.44, 0.42])
        };
        let (sky_zenith, sky_mid, fog_color) = if tk.dark {
            ([0.07, 0.11, 0.20], [0.14, 0.20, 0.32], [0.24, 0.29, 0.38])
        } else {
            ([0.22, 0.46, 0.78], [0.48, 0.68, 0.90], [0.75, 0.83, 0.92])
        };
        let world_kind = match sim.env {
            EnvironmentKind::OpenField => 0.0,
            EnvironmentKind::Runway => 1.0,
            EnvironmentKind::City => 2.0,
            EnvironmentKind::Mountains => 3.0,
        };
        let fog_range = match sim.env {
            EnvironmentKind::Mountains => [320.0_f32, 1140.0_f32],
            _ => [220.0_f32, 600.0_f32],
        };
        let world_inv_vp = world_vp_mat
            .inverse()
            .unwrap_or(Mat4::IDENTITY)
            .to_cols_array();
        let sc_c_raw = self.scene.center();
        let sc_c = if sc_c_raw.is_finite() {
            sc_c_raw
        } else {
            Vec3::ZERO
        };
        let is_mr = sim.params.wing.is_none();
        let (render_scene, render_scene_version, dynamic) = match self.cam_mode {
            CameraMode::Chase => (
                self.scene.clone(),
                self.scene_version,
                Some(self.dynamic_parts(sim)),
            ),
            CameraMode::NoseGimbal => (self.empty_scene.clone(), EMPTY_SCENE_VERSION, None),
        };
        let frame = gl::FrameData {
            view_proj: vp.to_cols_array(),
            eye: [eye_m.x, eye_m.y, eye_m.z],
            light_dir: [ld.x, ld.y, ld.z],
            fill_dir: [fd.x, fd.y, fd.z],
            sky,
            ground,
            materials: viewport3d::part_materials_for(is_mr),
            scene_bounds: [sc_c.x, sc_c.y, sc_c.z, radius],
            offsets: Vec::new(),
            shadow: [0.0; 4],
            ground_z: 0.0,
            shadow_alpha: 0.0,
            clear: gl::rgba(tk.viewport_bg, 1.0),
            grid_minor: gl::rgba(tk.viewport_grid, 1.0),
            grid_major: gl::rgba(tk.viewport_grid_major, 1.0),
            colors: viewport3d::part_colors(tk, DisplayStyle::Solid),
            scene: render_scene,
            scene_version: render_scene_version,
            dynamic,
            grid: Arc::new(grid),
            world: Some(self.world.clone()),
            world_kind,
            world_vp: world_vp_mat.to_cols_array(),
            world_inv_vp,
            world_eye: [eye.x, eye.y, eye.z],
            world_light: [world_light.x, world_light.y, world_light.z],
            world_fill: [world_fill.x, world_fill.y, world_fill.z],
            sky_zenith,
            sky_mid,
            fog_color,
            fog_range,
            lighting_preset: gl::LightingPreset::Studio,
        };
        let renderer = self.renderer.clone();
        let failed_flag = self.gl_failed.clone();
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
                        crate::support::log_error(&format!("flight sim 3D view: {e}"));
                        failed_flag.store(true, Ordering::Relaxed);
                        ctx.request_repaint();
                        return;
                    }
                }
            }
            if let Some(r) = guard.as_mut() {
                if let Err(e) = r.paint(gl, &info, painter.intermediate_fbo(), &frame) {
                    use eframe::glow::HasContext;
                    unsafe {
                        gl.bind_framebuffer(eframe::glow::FRAMEBUFFER, painter.intermediate_fbo())
                    };
                    if !r.disable_msaa(gl) {
                        crate::support::log_error(&format!("flight sim 3D view: {e}"));
                        failed_flag.store(true, Ordering::Relaxed);
                    }
                    ctx.request_repaint();
                }
            }
        });
        painter.add(egui::PaintCallback {
            rect,
            callback: Arc::new(cb),
        });
        // Wind cues drawn over the 3D view: streaks moving with the air and a wind sock.
        self.paint_wind(&painter, rect, &world_vp_mat, sim, eye, pos, radius, dt, tk);
        self.paint_replay_path(&painter, rect, &world_vp_mat, sim.env, eye, tk);
    }

    /// Logged path of a replay as a line over the 3D view: the flown part bright, the rest
    /// faint. Like the wind cues it has no depth test, so segments behind a ridge are skipped.
    /// No allocation per frame: points are projected and joined as they come.
    fn paint_replay_path(
        &self,
        painter: &egui::Painter,
        rect: Rect,
        vp: &Mat4,
        env: EnvironmentKind,
        eye: Vec3,
        tk: &Tokens,
    ) {
        let Some(path) = self.replay_path.as_ref() else {
            return;
        };
        let occlusion = env == EnvironmentKind::Mountains;
        let flown = egui::Stroke::new(2.0, tk.accent);
        let ahead = egui::Stroke::new(1.5, tk.accent.gamma_multiply(0.45));
        let mut prev: Option<egui::Pos2> = None;
        for &(tp, w) in path.iter() {
            let cur = project(vp, w, rect).filter(|_| !(occlusion && terrain_hides(env, eye, w)));
            if let (Some(a), Some(b)) = (prev, cur) {
                let stroke = if tp <= self.replay_now { flown } else { ahead };
                painter.line_segment([a, b], stroke);
            }
            prev = cur;
        }
    }

    /// Wind streaks around the aircraft (they drift with the local air velocity, including
    /// turbulence and gusts) and a wind sock at the field that flies with the mean wind.
    #[allow(clippy::too_many_arguments)]
    fn paint_wind(
        &mut self,
        painter: &egui::Painter,
        rect: Rect,
        vp: &Mat4,
        sim: &Sim,
        eye: Vec3,
        pos: Vec3,
        radius: f32,
        dt: f32,
        tk: &Tokens,
    ) {
        let half = (radius * 14.0).clamp(18.0, 60.0);
        let agl_air = sim.telemetry.agl.max(0.5);
        let w = ned_to_render(sim.wind.velocity(agl_air));
        let speed = w.length();
        let rng = &mut self.streak_rng;
        if self.streaks.len() != STREAK_COUNT {
            self.streaks = (0..STREAK_COUNT)
                .map(|_| {
                    pos + Vec3::new(
                        (next_unit(rng) * 2.0 - 1.0) * half,
                        (next_unit(rng) * 2.0 - 1.0) * half,
                        (next_unit(rng) * 2.0 - 1.0) * half * 0.5,
                    )
                })
                .collect();
        }
        let step = w * dt.clamp(0.0, 0.1);
        let env = sim.env;
        let col = if sim.wind.gust_active() {
            tk.warning
        } else if tk.dark {
            egui::Color32::from_rgb(220, 232, 245)
        } else {
            egui::Color32::from_rgb(40, 60, 90)
        };
        for sp in self.streaks.iter_mut() {
            // Drift with the air; keep the cloud centred on the aircraft (re-seed a particle
            // that leaves the box on the opposite side) and above the ground.
            let mut q = *sp + step;
            let rel = q - pos;
            let mut wrapped = false;
            if rel.x.abs() > half {
                q.x = pos.x - rel.x.signum() * half * (0.6 + 0.4 * next_unit(rng));
                q.y = pos.y + (next_unit(rng) * 2.0 - 1.0) * half;
                wrapped = true;
            }
            if rel.y.abs() > half {
                q.y = pos.y - rel.y.signum() * half * (0.6 + 0.4 * next_unit(rng));
                q.x = pos.x + (next_unit(rng) * 2.0 - 1.0) * half;
                wrapped = true;
            }
            if rel.z.abs() > 0.5 * half {
                q.z = pos.z + (next_unit(rng) * 2.0 - 1.0) * 0.5 * half;
                wrapped = true;
            }
            let g = env.ground_height(q.x as f64, -q.y as f64) as f32 + 0.5;
            if q.z < g {
                q.z = g + next_unit(rng) * 3.0;
                wrapped = true;
            }
            *sp = q;
            if wrapped || speed < 0.3 {
                continue;
            }
            // The cues are painted over the 3D image, so a streak behind a ridge is skipped.
            if terrain_hides(env, eye, q) {
                continue;
            }
            let tail = q - w * STREAK_SECONDS;
            if let (Some(a), Some(b)) = (project(vp, tail, rect), project(vp, q, rect)) {
                let d = (q - pos).length() / half;
                let alpha = (1.0 - d).clamp(0.15, 0.85);
                painter.line_segment([a, b], egui::Stroke::new(1.3, col.gamma_multiply(alpha)));
            }
        }

        // Wind sock: pole at the field, cone pointing downwind, drooping in light wind.
        let g = env.ground_height(SOCK_NED.0, SOCK_NED.1);
        let base = ned_to_render(V3::new(SOCK_NED.0, SOCK_NED.1, -g));
        let top = base + Vec3::Z * SOCK_POLE;
        let mean = ned_to_render(sim.wind.velocity(SOCK_POLE as f64));
        let horiz = Vec3::new(mean.x, mean.y, 0.0);
        let hs = horiz.length();
        let fly = (hs as f64 / SOCK_FULL_SPEED).clamp(0.0, 1.0) as f32;
        let dir_h = if hs > 1e-3 {
            horiz * (1.0 / hs)
        } else {
            Vec3::new(1.0, 0.0, 0.0)
        };
        let droop = (1.0 - fly) * 1.3;
        let axis = (dir_h * fly.max(0.15) - Vec3::Z * droop).normalized() * 1.6;
        let tip = top + axis;
        if terrain_hides(env, eye, top) {
            return;
        }
        if let (Some(pb), Some(pt), Some(ptip)) = (
            project(vp, base, rect),
            project(vp, top, rect),
            project(vp, tip, rect),
        ) {
            painter.line_segment([pb, pt], egui::Stroke::new(1.5, tk.text_weak));
            let orange = egui::Color32::from_rgb(240, 120, 30);
            let d = ptip - pt;
            let len = d.length().max(1.0);
            let n = egui::vec2(-d.y, d.x) / len;
            let open = (len * 0.25).clamp(2.0, 9.0);
            painter.add(egui::Shape::convex_polygon(
                vec![
                    pt + n * open,
                    ptip + n * open * 0.35,
                    ptip - n * open * 0.35,
                    pt - n * open,
                ],
                orange,
                egui::Stroke::new(1.0, egui::Color32::WHITE),
            ));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn model_rotation_is_orthonormal_and_level_is_identity() {
        let p = crate::project::Project::default();
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        let mut sim = crate::sim::sim_for_project(&p, &m, crate::sim::StartPosition::Air);
        sim.state.q = crate::sim::math::Quat::IDENTITY;
        let r = rotation(&sim);
        assert!((r[0] - Vec3::X).length() < 1e-6);
        assert!((r[1] - Vec3::Y).length() < 1e-6);
        assert!((r[2] - Vec3::Z).length() < 1e-6);
        // Banked right: the right wing (scene -Y) goes down in the render world.
        sim.state.q = crate::sim::math::Quat::from_euler(0.5, 0.0, 0.0);
        let r = rotation(&sim);
        let right_wing = r[1] * -1.0;
        assert!(right_wing.z < 0.0);
        for axis in r {
            assert!((axis.length() - 1.0).abs() < 1e-5);
        }
    }

    fn build_scene(dt: crate::project::DroneType) -> (crate::project::Project, Scene) {
        let mut p = crate::project::Project::default();
        p.set_drone_type(dt);
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        let spec = crate::geom3d::from_project(&p, &m, &crate::geom3d::ViewOptions::default());
        (p, crate::geom3d::build(&spec))
    }

    fn trailing_edge_point(part: &ControlPart) -> Vec3 {
        let p = part
            .mesh
            .positions
            .iter()
            .min_by(|a, b| a[0].total_cmp(&b[0]))
            .expect("non-empty control mesh");
        Vec3::new(p[0], p[1], p[2])
    }

    fn check_hinge_fixed_and_angle(part: &ControlPart, angle: f32) {
        let mat = control_model_matrix(part, angle);
        for s in [-0.15_f32, 0.0, 0.25] {
            let pt = part.hinge_pivot + part.hinge_axis * s;
            let moved = mat.transform_point(pt);
            assert!(
                (moved - pt).length() < 1e-5,
                "hinge point moved: {pt:?} -> {moved:?}"
            );
        }
        let te = trailing_edge_point(part);
        let te_moved = mat.transform_point(te);
        // Component perpendicular to hinge axis rotates by |angle|.
        let v0 = te - part.hinge_pivot;
        let p0 = v0 - part.hinge_axis * v0.dot(part.hinge_axis);
        let v1 = te_moved - part.hinge_pivot;
        let p1 = v1 - part.hinge_axis * v1.dot(part.hinge_axis);
        let cos_a = (p0.dot(p1) / (p0.length() * p1.length())).clamp(-1.0, 1.0);
        assert!(
            (cos_a.acos() - angle.abs()).abs() < 1e-4,
            "angle mismatch: got {} expected {}",
            cos_a.acos(),
            angle.abs()
        );
    }

    #[test]
    fn surface_hinge_transform_for_conventional_vtail_and_flying_wing() {
        use crate::project::DroneType;

        // 1) Conventional: ailerons, elevator, rudder
        let (_, conv) = build_scene(DroneType::FixedWingConventional);
        assert_eq!(conv.controls.len(), 5); // 2 ailerons + 2 elevator halves + 1 rudder
        let s_elev_up = Surfaces {
            elevator: 1.0,
            ..Default::default()
        };
        let s_roll_right = Surfaces {
            aileron: 1.0,
            ..Default::default()
        };
        let s_rud_right = Surfaces {
            rudder: 1.0,
            ..Default::default()
        };
        for c in &conv.controls {
            match c.role {
                ControlRole::Elevator => {
                    let a =
                        control_deflection_rad(c.role, c.is_right, s_elev_up, Mixing::Conventional);
                    assert!((a - crate::sim::vehicle::DELTA_MAX as f32).abs() < 1e-5);
                    check_hinge_fixed_and_angle(c, a);
                    let te = trailing_edge_point(c);
                    let dz = control_model_matrix(c, a).transform_point(te).z - te.z;
                    assert!(dz > 0.008, "elevator up should move TE +Z: {dz}");
                }
                ControlRole::Aileron => {
                    let a = control_deflection_rad(
                        c.role,
                        c.is_right,
                        s_roll_right,
                        Mixing::Conventional,
                    );
                    check_hinge_fixed_and_angle(c, a);
                    let te = trailing_edge_point(c);
                    let dz = control_model_matrix(c, a).transform_point(te).z - te.z;
                    if c.is_right {
                        assert!(dz > 0.005, "right aileron should move UP (+Z): {dz}");
                    } else {
                        assert!(dz < -0.005, "left aileron should move DOWN (-Z): {dz}");
                    }
                }
                ControlRole::Rudder => {
                    let a = control_deflection_rad(
                        c.role,
                        c.is_right,
                        s_rud_right,
                        Mixing::Conventional,
                    );
                    check_hinge_fixed_and_angle(c, a);
                    let te = trailing_edge_point(c);
                    let dy = control_model_matrix(c, a).transform_point(te).y - te.y;
                    assert!(
                        dy < -0.005,
                        "rudder right should move TE to right (-Y): {dy}"
                    );
                }
                _ => panic!("unexpected role {:?}", c.role),
            }
        }

        // 2) V-tail: ailerons + two ruddervators
        let (_, vtail) = build_scene(DroneType::FixedWingVTail);
        let rvs: Vec<_> = vtail
            .controls
            .iter()
            .filter(|c| c.role == ControlRole::Ruddervator)
            .collect();
        assert_eq!(rvs.len(), 2);
        for c in &rvs {
            let ae = control_deflection_rad(c.role, c.is_right, s_elev_up, Mixing::VTail);
            check_hinge_fixed_and_angle(c, ae);
            let te = trailing_edge_point(c);
            let dz = control_model_matrix(c, ae).transform_point(te).z - te.z;
            assert!(dz > 0.005, "v-tail pitch up should raise TE: {dz}");

            let ar = control_deflection_rad(c.role, c.is_right, s_rud_right, Mixing::VTail);
            let dy = control_model_matrix(c, ar).transform_point(te).y - te.y;
            assert!(
                dy < -0.004,
                "v-tail yaw right should shift TE right (-Y): {dy}"
            );
        }
        let s_both_v = Surfaces {
            elevator: 1.0,
            rudder: 1.0,
            ..Default::default()
        };
        let a_l = control_deflection_rad(ControlRole::Ruddervator, false, s_both_v, Mixing::VTail);
        let a_r = control_deflection_rad(ControlRole::Ruddervator, true, s_both_v, Mixing::VTail);
        assert!((a_l - crate::sim::vehicle::DELTA_MAX as f32).abs() < 1e-5);
        assert!(a_r.abs() < 1e-5);

        // 3) Flying wing: two elevons
        let (_, fw) = build_scene(DroneType::FlyingWing);
        assert_eq!(fw.controls.len(), 2);
        for c in &fw.controls {
            assert_eq!(c.role, ControlRole::Elevon);
            let ae = control_deflection_rad(c.role, c.is_right, s_elev_up, Mixing::Elevon);
            check_hinge_fixed_and_angle(c, ae);
            let te = trailing_edge_point(c);
            let dz = control_model_matrix(c, ae).transform_point(te).z - te.z;
            assert!(dz > 0.01, "elevon pitch up should raise TE: {dz}");

            let aa = control_deflection_rad(c.role, c.is_right, s_roll_right, Mixing::Elevon);
            let dz_roll = control_model_matrix(c, aa).transform_point(te).z - te.z;
            if c.is_right {
                assert!(dz_roll > 0.005, "right elevon should go up on roll right");
            } else {
                assert!(dz_roll < -0.005, "left elevon should go down on roll right");
            }
        }
    }

    #[test]
    fn prop_rotation_advances_with_motor_n_and_is_zero_when_stopped() {
        let a0 = 1.23_f32;
        assert_eq!(advance_rotor_angle(a0, 0.0, 1.0, 0.016), a0);
        assert_eq!(rotor_disc_alpha(0.0), 0.0);

        let dt = 0.02_f32;
        let a_half = advance_rotor_angle(0.0, 0.5, 1.0, dt);
        let a_full = advance_rotor_angle(0.0, 1.0, 1.0, dt);
        assert!(a_half > 0.0 && (a_full - 2.0 * a_half).abs() < 1e-5);
        assert!(rotor_disc_alpha(1.0) > rotor_disc_alpha(0.4));

        // Multirotor rotor matching maps every rendered rotor to a distinct sim motor.
        let (p, sc) = build_scene(crate::project::DroneType::Multirotor);
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        let sim = crate::sim::sim_for_project(&p, &m, crate::sim::StartPosition::Air);
        let matched = match_rotor_indices(&sc, &sim);
        assert_eq!(matched.len(), sim.params.rotors.len());
        let mut idxs: Vec<usize> = matched.into_iter().flatten().collect();
        idxs.sort_unstable();
        idxs.dedup();
        assert_eq!(idxs.len(), sim.params.rotors.len());
    }

    #[test]
    fn camera_eye_stays_above_mountains_with_a_clear_sight_line() {
        let env = EnvironmentKind::Mountains;
        let ground = |v: Vec3| env.ground_height(v.x as f64, -v.y as f64) as f32;
        let mut checked = 0;
        for ix in 0..40 {
            for iy in -20..20 {
                let (x, y) = (ix as f32 * 25.0, iy as f32 * 25.0);
                let h = env.ground_height(x as f64, -y as f64) as f32;
                if h < 30.0 {
                    continue;
                }
                // Aircraft just above a slope, camera behind and below the hill surface.
                let target = Vec3::new(x, y, h + 0.5);
                let eye = Vec3::new(x - 20.0, y + 5.0, h - 15.0);
                let e = clear_terrain(env, eye, target);
                assert!(e.z >= ground(e) + 2.0, "eye below ground at ({x}, {y})");
                for i in 2..10 {
                    let f = i as f32 / 10.0;
                    let pt = target + (e - target) * f;
                    assert!(
                        pt.z >= ground(pt),
                        "sight line blocked at ({x}, {y}), f={f}"
                    );
                }
                checked += 1;
            }
        }
        assert!(checked > 10, "only {checked} slope points");
        // Flat environments keep the old small clearance.
        let e = clear_terrain(
            EnvironmentKind::OpenField,
            Vec3::new(0.0, 0.0, -1.0),
            Vec3::new(5.0, 0.0, 1.0),
        );
        assert!((e.z - 0.35).abs() < 1e-6);
    }

    #[test]
    fn wind_cues_behind_a_ridge_are_hidden() {
        let env = EnvironmentKind::Mountains;
        let ground = |x: f32, y: f32| env.ground_height(x as f64, -y as f64) as f32;
        // Find a high point: a point low on the far side is hidden from a low eye on this side.
        let (mut best, mut hx, mut hy) = (f32::MIN, 0.0, 0.0);
        for ix in 0..60 {
            for iy in -30..30 {
                let (x, y) = (ix as f32 * 20.0, iy as f32 * 20.0);
                let h = ground(x, y);
                if h > best {
                    (best, hx, hy) = (h, x, y);
                }
            }
        }
        assert!(best > 50.0, "no ridge found ({best} m)");
        let eye = Vec3::new(hx - 300.0, hy, ground(hx - 300.0, hy) + 2.0);
        let behind = Vec3::new(hx + 300.0, hy, ground(hx + 300.0, hy) + 2.0);
        assert!(
            eye.z < best - 10.0 && behind.z < best - 10.0,
            "{eye:?} {behind:?} {best}"
        );
        assert!(terrain_hides(env, eye, behind));
        // Clear air above everything is never hidden; flat ground hides nothing above it.
        let sky = Vec3::new(hx, hy, best + 500.0);
        assert!(!terrain_hides(
            env,
            Vec3::new(hx - 10.0, hy, best + 400.0),
            sky
        ));
        assert!(!terrain_hides(
            EnvironmentKind::OpenField,
            Vec3::new(0.0, 0.0, 2.0),
            Vec3::new(50.0, 10.0, 3.0)
        ));
    }

    #[test]
    fn nose_gimbal_camera_places_eye_ahead_of_nose_and_responds_to_pan_tilt() {
        let (p, sc) = build_scene(crate::project::DroneType::FixedWingConventional);
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        let mut sim = crate::sim::sim_for_project(&p, &m, crate::sim::StartPosition::Air);
        sim.state.q = crate::sim::math::Quat::IDENTITY;
        let pos = ned_to_render(sim.state.pos);

        let (eye, target, up) = nose_gimbal_camera(&sim, &sc, 0.0, 0.28);
        assert!(eye.is_finite() && target.is_finite() && up.is_finite());
        // Eye is strictly ahead of the aircraft CG along +X (nose) and slightly below centerline.
        assert!(eye.x > pos.x + 0.15, "eye {eye:?} not ahead of {pos:?}");
        assert!(
            eye.z < pos.z,
            "eye {eye:?} should be slightly below CG {pos:?}"
        );
        // Target is straight ahead along +X.
        assert!(
            target.x > eye.x + 40.0,
            "target {target:?} not ahead of eye {eye:?}"
        );

        // Panning right (positive yaw_offset) moves target toward -Y (right in render world).
        let (_, target_right, _) = nose_gimbal_camera(&sim, &sc, 0.5, 0.28);
        assert!(target_right.y < target.y - 10.0);

        // Increasing pitch tilts gimbal downward (-Z).
        let (_, target_down, _) = nose_gimbal_camera(&sim, &sc, 0.0, 0.8);
        assert!(target_down.z < target.z - 10.0);
    }
}
