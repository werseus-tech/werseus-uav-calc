// SPDX-License-Identifier: AGPL-3.0-or-later
//! Flight simulator screen: fly the designed aircraft (approximate model, for learning).
//!
//! The simulation runs on the UI thread with a fixed 400 Hz step and a per-frame step
//! budget, so a slow frame turns into slow motion instead of a frozen window. The physics
//! lives in `crate::sim`; this module only handles input, controls, camera and the HUD.
pub mod hud;
pub mod replay;
pub mod view;

use crate::calc::Model;
use crate::i18n::{t, tf};
use crate::project::{DroneType, Project};
use crate::sim::reference::{CalcReference, calc_reference};
use crate::sim::{self, ControlMode, EnvironmentKind, Sim, StartPosition, TakeoffMode, WindConfig};
use crate::ui::components::{segmented, toggle_chip, tool_button};
use crate::ui::theme::{self, font, space};
use egui::{Key, RichText, Sense, Ui, vec2};
use std::sync::mpsc;

/// Result slot of a flight log being read on a background thread.
/// Result channel of a background log load. Dropping the receiver (Reset, design change,
/// leaving the replay) discards a load that is still running.
type ReplayPending = mpsc::Receiver<Result<replay::Replay, String>>;

/// Most physics steps per frame (0.1 s of simulated time).
const MAX_STEPS_PER_FRAME: usize = 40;

#[derive(Default)]
struct Sticks {
    pitch: f64,
    roll: f64,
    yaw: f64,
}

pub struct FlightSimState {
    sim: Option<Sim>,
    project_key: u64,
    running: bool,
    start: StartPosition,
    env: EnvironmentKind,
    takeoff: Option<TakeoffMode>,
    brakes_toggle: bool,
    wind: WindConfig,
    accumulator: f64,
    sticks: Sticks,
    fail_index: usize,
    view: view::ChaseView,
    /// Autonomous loiter / patrol autopilot enabled.
    pub autopilot: bool,
    /// Wall time spent in physics during the last frame [ms].
    pub last_cost_ms: f64,
    /// Field elevation chosen in the simulator [m] (`None`: the project's value) and the ISA
    /// temperature offset [K].
    field_elev: Option<f64>,
    isa_dt: f64,
    /// Calculation reference for the comparison table, keyed by project and air density.
    calc_ref: Option<(u64, f64, CalcReference)>,
    /// Flight-log replay: while set, the aircraft follows the log and the physics is paused.
    replay: Option<replay::Replay>,
    replay_pending: Option<ReplayPending>,
    replay_error: Option<String>,
}

impl Default for FlightSimState {
    fn default() -> Self {
        Self {
            sim: None,
            project_key: 0,
            running: true,
            start: StartPosition::Ground,
            env: EnvironmentKind::default(),
            takeoff: None,
            brakes_toggle: false,
            wind: WindConfig::default(),
            accumulator: 0.0,
            sticks: Sticks::default(),
            fail_index: 0,
            view: view::ChaseView::default(),
            autopilot: false,
            last_cost_ms: 0.0,
            field_elev: None,
            isa_dt: 0.0,
            calc_ref: None,
            replay: None,
            replay_pending: None,
            replay_error: None,
        }
    }
}

fn project_key(p: &Project) -> u64 {
    p.fingerprint()
}

fn approach(cur: f64, target: f64, rate: f64, dt: f64) -> f64 {
    let step = (rate * dt).abs();
    cur + (target - cur).clamp(-step, step)
}

/// Returns whether autonomous loiter/patrol autopilot can actively fly this simulator state.
fn autopilot_ready(sim: &Sim) -> bool {
    if sim.is_crashed() {
        return false;
    }
    let has_wing = sim.params.wing.is_some();
    let vtol_hover = has_wing
        && sim.params.lift_rotor_count() > 0
        && matches!(
            sim.phase,
            sim::VtolPhase::Hover | sim::VtolPhase::BackTransition
        );
    sim.status == sim::FlightStatus::Airborne || !has_wing || vtol_hover
}

/// Computes gentle autonomous loiter/patrol pilot commands `(roll, pitch, yaw, throttle)`.
pub fn compute_autopilot_input(sim: &Sim) -> (f64, f64, f64, f64) {
    let fin = |v: f64, lo: f64, hi: f64| if v.is_finite() { v.clamp(lo, hi) } else { 0.0 };
    let has_wing = sim.params.wing.is_some();
    let vtol_hover = has_wing
        && sim.params.lift_rotor_count() > 0
        && matches!(
            sim.phase,
            sim::VtolPhase::Hover | sim::VtolPhase::BackTransition
        );
    if has_wing && !vtol_hover {
        // Fixed-wing / VTOL cruise: hold ~45 m AGL, cruise airspeed, gentle figure-8 loiter.
        let target_alt = 45.0;
        let alt_err = target_alt - sim.telemetry.agl;
        let vz_cmd = (alt_err * 0.12).clamp(-2.5, 2.5);
        let mut pitch =
            ((vz_cmd - sim.telemetry.vz_up) * 0.14 + alt_err * 0.012).clamp(-0.35, 0.45);
        if sim.telemetry.airspeed < sim.params.v_stall * 1.25 {
            pitch = pitch.min(0.05);
        }
        let roll = ((sim.t * 0.14).sin() * 0.35).clamp(-0.45, 0.45);
        let v_tgt = sim.params.v_cruise.max(sim.params.v_stall * 1.35).max(8.0);
        let v_err = v_tgt - sim.telemetry.airspeed;
        let throttle =
            (0.55 + v_err * 0.08 + (alt_err * 0.008).clamp(-0.12, 0.20)).clamp(0.25, 0.95);
        (
            fin(roll, -1.0, 1.0),
            fin(pitch, -1.0, 1.0),
            0.0,
            fin(throttle, 0.0, 1.0),
        )
    } else {
        // Multirotor / VTOL hover: climb smoothly to ~22 m AGL and fly a gentle circular patrol.
        let target_alt = 22.0;
        let alt_err = target_alt - sim.telemetry.agl;
        let vz_des = (alt_err * 0.25).clamp(-2.0, 2.5);
        let throttle = (0.5 + (vz_des - sim.telemetry.vz_up * 0.25) / 6.0).clamp(0.32, 0.85);
        let (roll, pitch, yaw) = if sim.telemetry.agl > 5.0 {
            let phase = sim.t * 0.25;
            (
                (phase.sin() * 0.22).clamp(-0.3, 0.3),
                (-phase.cos() * 0.22).clamp(-0.3, 0.3),
                0.12,
            )
        } else {
            (0.0, 0.0, 0.0)
        };
        (
            fin(roll, -1.0, 1.0),
            fin(pitch, -1.0, 1.0),
            fin(yaw, -1.0, 1.0),
            fin(throttle, 0.0, 1.0),
        )
    }
}

impl FlightSimState {
    pub fn sim(&self) -> Option<&Sim> {
        self.sim.as_ref()
    }

    pub fn replay(&self) -> Option<&replay::Replay> {
        self.replay.as_ref()
    }

    /// Starts replaying a loaded log: the simulator restarts on the ground and the log start
    /// is placed at that point.
    pub fn enter_replay(&mut self, mut r: replay::Replay) {
        if let Some(s) = self.sim.as_mut() {
            s.reset(StartPosition::Ground);
            r.set_origin(s.state.pos);
        }
        let path = r.path();
        self.view.set_replay_path(Some(&path));
        self.replay = Some(r);
        self.replay_error = None;
        self.sticks = Sticks::default();
        self.accumulator = 0.0;
        self.apply_replay();
    }

    /// Ends the replay and returns to the normal simulator from a clean state.
    pub fn leave_replay(&mut self) {
        self.replay_pending = None;
        if self.replay.take().is_none() {
            return;
        }
        self.view.set_replay_path(None);
        self.reset();
    }

    /// Writes the replay pose at the current playback time into the simulator.
    fn apply_replay(&mut self) {
        let (Some(r), Some(s)) = (self.replay.as_ref(), self.sim.as_mut()) else {
            return;
        };
        r.apply_to(s);
        self.view.replay_now = r.time();
    }

    fn advance_replay(&mut self, dt: f64) {
        let t0 = std::time::Instant::now();
        if let Some(r) = self.replay.as_mut() {
            r.advance(dt);
        }
        self.apply_replay();
        self.accumulator = 0.0;
        self.last_cost_ms = t0.elapsed().as_secs_f64() * 1000.0;
    }

    /// Replay keys: Space = play / pause, R = restart.
    fn replay_keyboard(&mut self, ui: &Ui) {
        if ui.ctx().egui_wants_keyboard_input() {
            return;
        }
        let (space_k, r_k) = ui.input(|i| (i.key_pressed(Key::Space), i.key_pressed(Key::R)));
        if let Some(r) = self.replay.as_mut() {
            if space_k {
                r.toggle_play();
            }
            if r_k {
                r.restart();
            }
        }
    }

    /// Picks a CSV file and reads it on a background thread with the Flight log tab's reader.
    fn open_replay_dialog(&mut self, ctx: &egui::Context) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("CSV", &["csv", "txt", "tsv"])
            .pick_file()
        else {
            return;
        };
        let (tx, rx) = mpsc::channel();
        self.replay_pending = Some(rx);
        self.replay_error = None;
        let ctx = ctx.clone();
        let spawned = std::thread::Builder::new()
            .name("flightsim_replay".into())
            .spawn(move || {
                let name = path
                    .file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_default();
                let res = crate::ui::flightlog::read_log_file(&path).and_then(|log| {
                    replay::Replay::from_log(&log, name).map_err(|e| e.message().to_string())
                });
                // The receiver is gone when the load was discarded meanwhile.
                let _ = tx.send(res);
                ctx.request_repaint();
            });
        if spawned.is_err() {
            self.replay_pending = None;
            self.replay_error = Some(t("flightlog.err_thread").to_string());
        }
    }

    /// Picks up a finished background load.
    fn poll_replay(&mut self) {
        let Some(rx) = self.replay_pending.as_ref() else {
            return;
        };
        match rx.try_recv() {
            Ok(Ok(r)) => {
                self.replay_pending = None;
                self.enter_replay(r);
            }
            Ok(Err(e)) => {
                self.replay_pending = None;
                self.replay_error = Some(e);
            }
            Err(mpsc::TryRecvError::Empty) => {}
            // The loader thread ended without a result (it panicked).
            Err(mpsc::TryRecvError::Disconnected) => {
                self.replay_pending = None;
                self.replay_error = Some(t("flightlog.err_thread").to_string());
            }
        }
    }

    pub fn set_environment(&mut self, env: EnvironmentKind) {
        self.env = env;
        if let Some(s) = self.sim.as_mut() {
            s.set_environment(env);
        }
    }

    fn rebuild(&mut self, p: &Project, m: &Model, takeoff: TakeoffMode) {
        let mode = self.sim.as_ref().map(|s| s.mode).unwrap_or_default();
        let mut s = sim::sim_for_project_with(p, m, self.start, takeoff, self.env);
        s.mode = mode;
        s.set_wind(self.wind);
        if self.field_elev.is_some() || self.isa_dt != 0.0 {
            // Restarts with the chosen air (and the wind, for the air-start trim).
            let fe = self.field_elev.unwrap_or(s.params.field_elevation);
            s.set_atmosphere(fe, self.isa_dt);
        } else if self.wind != WindConfig::default() {
            // Re-trim the air start with the wind (the trim flies at airspeed, not groundspeed).
            s.reset(self.start);
        }
        self.sim = Some(s);
        let opts = crate::geom3d::ViewOptions {
            wheels_override: Some(p.drone_type.has_wing() && takeoff == TakeoffMode::Runway),
            ..Default::default()
        };
        let spec = crate::geom3d::from_project(p, m, &opts);
        self.view.set_scene(crate::geom3d::build(&spec));
        self.fail_index = 0;
        self.sticks = Sticks::default();
        self.accumulator = 0.0;
        self.brakes_toggle = false;
    }

    /// Rebuilds the simulator when the design changed.
    fn sync(&mut self, p: &Project, m: &Model) {
        let key = project_key(p);
        if self.sim.is_some() && key == self.project_key {
            return;
        }
        self.project_key = key;
        let takeoff = sim::default_takeoff_for(p);
        self.takeoff = Some(takeoff);
        self.rebuild(p, m, takeoff);
        // A log still loading belongs to the old design: discard it.
        self.replay_pending = None;
        // The replay HUD "Model" column must show the new aircraft (the controls panel that
        // normally refreshes it is hidden during a replay).
        self.calc_ref = self.sim.as_ref().map(|s| {
            let fe = self.field_elev.unwrap_or(s.params.field_elevation);
            let rho = crate::physics::isa_dt(fe, self.isa_dt).rho;
            (key, rho, calc_reference(p, m, rho))
        });
        // A design change during a replay keeps replaying on the new aircraft.
        if let Some(r) = self.replay.take() {
            self.enter_replay(r);
        }
    }

    fn reset(&mut self) {
        // Reset discards a log that is still loading.
        self.replay_pending = None;
        if let Some(s) = self.sim.as_mut() {
            s.reset(self.start);
            s.set_wind(self.wind);
        }
        self.sticks = Sticks::default();
        self.accumulator = 0.0;
        self.brakes_toggle = false;
    }

    /// Keyboard: arrows = pitch / roll, A/D = yaw, W/S = throttle, Space = pause,
    /// R = reset, M = mode, T = VTOL transition, G = gust.
    fn keyboard(&mut self, ui: &Ui, dt: f64) {
        // A focused widget (text field, Tab navigation) owns the keys; the sticks spring
        // back to centre meanwhile instead of freezing where they were (unless autopilot is active).
        let focused = ui.ctx().egui_wants_keyboard_input();
        if focused {
            if self.autopilot && self.replay.is_none() {
                self.apply_autopilot(dt);
                return;
            }
            self.sticks.pitch = approach(self.sticks.pitch, 0.0, 5.0, dt);
            self.sticks.roll = approach(self.sticks.roll, 0.0, 5.0, dt);
            self.sticks.yaw = approach(self.sticks.yaw, 0.0, 5.0, dt);
            if let Some(sim) = self.sim.as_mut() {
                sim.input.pitch = self.sticks.pitch;
                sim.input.roll = self.sticks.roll;
                sim.input.yaw = self.sticks.yaw;
            }
            return;
        }
        let (up, down, left, right, a, d, w, s, x) = ui.input(|i| {
            (
                i.key_down(Key::ArrowUp),
                i.key_down(Key::ArrowDown),
                i.key_down(Key::ArrowLeft),
                i.key_down(Key::ArrowRight),
                i.key_down(Key::A),
                i.key_down(Key::D),
                i.key_down(Key::W),
                i.key_down(Key::S),
                i.key_pressed(Key::X),
            )
        });
        let (space_k, r_k, m_k, t_k, g_k, b_k) = ui.input(|i| {
            (
                i.key_pressed(Key::Space),
                i.key_pressed(Key::R),
                i.key_pressed(Key::M),
                i.key_pressed(Key::T),
                i.key_pressed(Key::G),
                i.key_down(Key::B),
            )
        });
        let manual_flight = up || down || left || right || a || d || w || s || x;
        if manual_flight && self.autopilot {
            self.autopilot = false;
        }
        if space_k {
            self.running = !self.running;
        }
        if r_k {
            self.reset();
        }
        if self.autopilot && self.replay.is_none() && self.apply_autopilot(dt) {
            if let Some(sim) = self.sim.as_mut() {
                if t_k {
                    sim.toggle_transition();
                }
                if g_k {
                    sim.trigger_gust();
                }
                sim.brakes = if b_k || self.brakes_toggle { 1.0 } else { 0.0 };
            }
            return;
        }
        let axis = |neg: bool, pos: bool| match (neg, pos) {
            (true, false) => -1.0,
            (false, true) => 1.0,
            _ => 0.0,
        };
        // Stick back (Down arrow) pulls the nose up, as in most flight simulators.
        let targets = (axis(up, down), axis(left, right), axis(a, d));
        let shape = |cur: f64, tgt: f64| {
            let rate = if tgt == 0.0 { 5.0 } else { 3.0 };
            approach(cur, tgt, rate, dt)
        };
        self.sticks.pitch = shape(self.sticks.pitch, targets.0);
        self.sticks.roll = shape(self.sticks.roll, targets.1);
        self.sticks.yaw = shape(self.sticks.yaw, targets.2);
        if let Some(sim) = self.sim.as_mut() {
            let thr = sim.input.throttle + axis(s, w) * 0.5 * dt;
            sim.input.throttle = if x { 0.0 } else { thr.clamp(0.0, 1.0) };
            sim.input.pitch = self.sticks.pitch;
            sim.input.roll = self.sticks.roll;
            sim.input.yaw = self.sticks.yaw;
            if m_k {
                sim.mode = match sim.mode {
                    ControlMode::Stabilized => ControlMode::Manual,
                    ControlMode::Manual => ControlMode::Stabilized,
                };
            }
            if t_k {
                sim.toggle_transition();
            }
            if g_k {
                sim.trigger_gust();
            }
            sim.brakes = if b_k || self.brakes_toggle { 1.0 } else { 0.0 };
        }
    }

    /// Drives the simulator sticks and throttle from the autonomous loiter autopilot.
    /// Returns `true` if autopilot actively controlled the aircraft on this step.
    fn apply_autopilot(&mut self, dt: f64) -> bool {
        let Some(sim) = self.sim.as_mut() else {
            return false;
        };
        if !autopilot_ready(sim) {
            return false;
        }
        sim.mode = ControlMode::Stabilized;
        let (roll, pitch, yaw, throttle) = compute_autopilot_input(sim);
        self.sticks.roll = approach(self.sticks.roll, roll, 3.0, dt);
        self.sticks.pitch = approach(self.sticks.pitch, pitch, 3.0, dt);
        self.sticks.yaw = approach(self.sticks.yaw, yaw, 3.0, dt);
        sim.input.roll = self.sticks.roll;
        sim.input.pitch = self.sticks.pitch;
        sim.input.yaw = self.sticks.yaw;
        sim.input.throttle = approach(sim.input.throttle, throttle, 2.0, dt).clamp(0.0, 1.0);
        true
    }

    /// Advances the simulation by the frame time (fixed steps, bounded per frame).
    fn advance(&mut self, dt: f64) {
        let Some(sim) = self.sim.as_mut() else {
            return;
        };
        if !self.running || sim.is_crashed() {
            self.accumulator = 0.0;
            self.last_cost_ms = 0.0;
            return;
        }
        let t0 = std::time::Instant::now();
        self.accumulator += dt.clamp(0.0, 0.1);
        let mut steps = 0;
        while self.accumulator >= sim::DT && steps < MAX_STEPS_PER_FRAME {
            sim.step();
            self.accumulator -= sim::DT;
            steps += 1;
        }
        if steps == MAX_STEPS_PER_FRAME {
            self.accumulator = 0.0;
        }
        self.last_cost_ms = t0.elapsed().as_secs_f64() * 1000.0;
    }
}

/// Draws the whole screen (controls on the left, flight view on the right).
pub fn show(ui: &mut Ui, p: &Project, m: &Model, st: &mut FlightSimState) {
    let tk = *theme::tokens(ui);
    st.sync(p, m);
    st.poll_replay();
    let dt = (ui.input(|i| i.unstable_dt) as f64).clamp(0.0, 0.1);
    let dt = if dt.is_finite() { dt } else { 0.0 };
    if st.replay.is_some() {
        st.replay_keyboard(ui);
        st.advance_replay(dt);
    } else {
        st.keyboard(ui, dt);
        st.advance(dt);
    }

    let ctl_w = 250.0_f32.min(ui.available_width() * 0.4);
    ui.horizontal_top(|ui| {
        let size = vec2(ctl_w, ui.available_height());
        ui.allocate_ui_with_layout(size, egui::Layout::top_down(egui::Align::Min), |ui| {
            ui.set_width(ctl_w);
            egui::ScrollArea::vertical()
                .id_salt("flightsim_controls")
                .auto_shrink([false, false])
                .show(ui, |ui| controls(ui, p, m, st, &tk));
        });
        let avail = ui.available_size();
        let (rect, resp) = ui.allocate_exact_size(
            vec2(avail.x.max(100.0), avail.y.max(160.0)),
            Sense::click_and_drag(),
        );
        if resp.dragged() {
            let d = resp.drag_delta();
            st.view.yaw_offset += d.x * 0.008;
            st.view.pitch = (st.view.pitch + d.y * 0.006).clamp(-0.2, 1.4);
        }
        if resp.double_clicked() {
            st.view.yaw_offset = 0.0;
            st.view.pitch = 0.28;
            st.view.zoom = 1.0;
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.0 {
                st.view.zoom = (st.view.zoom * (-scroll * 0.002).exp()).clamp(0.3, 6.0);
            }
        }
        let Some(sim) = st.sim.as_ref() else {
            return;
        };
        if st.view.gl_failed() {
            // 2D fallback: the HUD alone (attitude indicator, tapes) still flies the aircraft.
            ui.painter_at(rect)
                .rect_filled(rect, theme::corner(theme::radius::M), tk.viewport_bg);
            ui.painter_at(rect).text(
                rect.center_top() + vec2(0.0, 40.0),
                egui::Align2::CENTER_TOP,
                t("flightsim.gl_fallback"),
                egui::FontId::proportional(font::CAPTION),
                tk.text_weak,
            );
        } else {
            let sim_ref: &Sim = sim;
            st.view.paint(ui, rect, sim_ref, &tk, dt as f32);
        }
        if let Some(sim) = st.sim.as_ref() {
            if st.view.cam_mode == view::CameraMode::NoseGimbal {
                paint_gimbal_reticle(&ui.painter_at(rect), rect);
            }
            let paused = st.replay.as_ref().map_or(!st.running, |r| !r.is_playing());
            hud::paint(&ui.painter_at(rect), rect, sim, &tk, paused);
            if let Some(r) = st.replay.as_ref() {
                let cref = st.calc_ref.as_ref().map(|c| &c.2);
                let rows = replay_rows(r, sim, cref);
                hud::paint_replay(&ui.painter_at(rect), rect, &rows, &tk);
            }
        }
    });
    let replay_active = st.replay.as_ref().map(|r| r.is_playing());
    if replay_active.unwrap_or(st.running) || st.replay_pending.is_some() {
        ui.ctx().request_repaint();
    }
}

/// Paints a crisp cyan EO/IR gimbal targeting reticle and badge over the nose-gimbal FPV view.
fn paint_gimbal_reticle(painter: &egui::Painter, rect: egui::Rect) {
    let cyan = egui::Color32::from_rgba_unmultiplied(56, 226, 245, 220);
    let shadow = egui::Color32::from_rgba_unmultiplied(11, 15, 23, 150);
    let badge_bg = egui::Color32::from_rgba_unmultiplied(11, 15, 23, 200);
    let c = rect.center();

    // Center crosshair with inner gap and fine ticks.
    let gap = 9.0_f32;
    let arm = 28.0_f32;
    let segs = [
        [egui::pos2(c.x - arm, c.y), egui::pos2(c.x - gap, c.y)],
        [egui::pos2(c.x + gap, c.y), egui::pos2(c.x + arm, c.y)],
        [egui::pos2(c.x, c.y - arm), egui::pos2(c.x, c.y - gap)],
        [egui::pos2(c.x, c.y + gap), egui::pos2(c.x, c.y + arm)],
    ];
    for seg in segs {
        painter.line_segment(seg, egui::Stroke::new(2.6, shadow));
        painter.line_segment(seg, egui::Stroke::new(1.3, cyan));
    }
    painter.circle_filled(c, 2.0, cyan);

    // Outer corner brackets framing the EO/IR sensor field.
    let hw = (rect.width() * 0.22).clamp(56.0, 170.0);
    let hh = (rect.height() * 0.22).clamp(42.0, 120.0);
    let leg = 18.0_f32;
    let corners = [
        (egui::pos2(c.x - hw, c.y - hh), 1.0_f32, 1.0_f32),
        (egui::pos2(c.x + hw, c.y - hh), -1.0_f32, 1.0_f32),
        (egui::pos2(c.x - hw, c.y + hh), 1.0_f32, -1.0_f32),
        (egui::pos2(c.x + hw, c.y + hh), -1.0_f32, -1.0_f32),
    ];
    for (p, sx, sy) in corners {
        let h_seg = [p, egui::pos2(p.x + sx * leg, p.y)];
        let v_seg = [p, egui::pos2(p.x, p.y + sy * leg)];
        for seg in [h_seg, v_seg] {
            painter.line_segment(seg, egui::Stroke::new(2.8, shadow));
            painter.line_segment(seg, egui::Stroke::new(1.5, cyan));
        }
    }

    // "EO/IR GIMBAL" badge positioned cleanly above the reticle frame.
    let badge_center = egui::pos2(c.x, (c.y - hh - 16.0).max(rect.top() + 56.0));
    let badge_rect = egui::Rect::from_center_size(badge_center, vec2(106.0, 20.0));
    painter.rect_filled(badge_rect, 4.0, badge_bg);
    painter.rect_stroke(
        badge_rect,
        4.0,
        egui::Stroke::new(1.0, cyan.gamma_multiply(0.7)),
        egui::StrokeKind::Inside,
    );
    painter.text(
        badge_center,
        egui::Align2::CENTER_CENTER,
        "EO/IR GIMBAL",
        egui::FontId::monospace(10.5),
        cyan,
    );
}

/// Replay HUD rows (label, logged, model). The model column holds the simulator's steady
/// values at this air density (cruise for winged aircraft in flight, hover otherwise).
fn replay_rows(
    r: &replay::Replay,
    sim: &Sim,
    c: Option<&CalcReference>,
) -> Vec<(&'static str, String, String)> {
    let f = |v: Option<f64>, unit: &str, dec: usize| match v {
        Some(x) if x.is_finite() => format!("{x:.dec$} {unit}"),
        _ => "—".to_string(),
    };
    let Some(pose) = r.pose_at(r.time()) else {
        return Vec::new();
    };
    let winged = sim.params.wing.is_some();
    let cruising = winged && sim.status == sim::FlightStatus::Airborne;
    let model_power = c.and_then(|c| {
        if cruising || c.hover_power_w.is_none() {
            c.cruise_power_w
        } else {
            c.hover_power_w
        }
    });
    let model_speed = (winged || sim.params.v_cruise > 0.0).then_some(sim.params.v_cruise);
    let mut rows = vec![
        (
            t("flightsim.replay.hud_alt"),
            f(Some(sim.telemetry.agl), "m", 1),
            "—".to_string(),
        ),
        (
            t("flightsim.replay.hud_speed"),
            f(Some(pose.speed), "m/s", 1),
            f(model_speed, "m/s", 1),
        ),
        (
            t("flightsim.replay.hud_power"),
            f(pose.power, "W", 0),
            f(model_power, "W", 0),
        ),
    ];
    if pose.throttle.is_some() {
        let model_thr = c.and_then(|c| c.hover_throttle).filter(|_| !cruising);
        rows.push((
            t("flightsim.replay.hud_throttle"),
            f(pose.throttle.map(|x| x * 100.0), "%", 0),
            f(model_thr.map(|x| x * 100.0), "%", 0),
        ));
    }
    rows
}

/// Replay section of the controls: playback buttons, speed, time slider and notes.
fn replay_controls(ui: &mut Ui, st: &mut FlightSimState, tk: &theme::Tokens) {
    let Some(r) = st.replay.as_mut() else {
        return;
    };
    ui.label(
        RichText::new(t("flightsim.replay.section"))
            .strong()
            .color(tk.text),
    );
    ui.label(
        RichText::new(tf(
            "flightsim.replay.file_fmt",
            std::slice::from_ref(&r.name),
        ))
        .size(font::CAPTION)
        .color(tk.text_weak),
    );
    ui.label(
        RichText::new(t("flightsim.replay.explain"))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
    for note in r.notes() {
        ui.label(RichText::new(note).size(font::CAPTION).color(tk.warning));
    }
    ui.add_space(space::XS);
    let mut leave = false;
    ui.horizontal_wrapped(|ui| {
        let label = if r.is_playing() {
            t("flightsim.replay.btn_pause")
        } else {
            t("flightsim.replay.btn_play")
        };
        if tool_button(ui, label, t("flightsim.replay.btn_play_tip")).clicked() {
            r.toggle_play();
        }
        if tool_button(
            ui,
            t("flightsim.replay.btn_restart"),
            t("flightsim.replay.btn_restart_tip"),
        )
        .clicked()
        {
            r.restart();
        }
        if tool_button(
            ui,
            t("flightsim.replay.btn_leave"),
            t("flightsim.replay.btn_leave_tip"),
        )
        .clicked()
        {
            leave = true;
        }
    });
    ui.add_space(space::XS);
    ui.label(
        RichText::new(t("flightsim.replay.speed"))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
    let mut idx = r.speed_index();
    if segmented(
        ui,
        &mut idx,
        &[(0, "0.5×", ""), (1, "1×", ""), (2, "2×", ""), (3, "4×", "")],
    ) {
        r.set_speed_index(idx);
    }
    ui.add_space(space::XS);
    ui.label(
        RichText::new(t("flightsim.replay.time"))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
    let mut time = r.time();
    let dur = r.duration().max(1e-3);
    if ui
        .add(egui::Slider::new(&mut time, 0.0..=dur).show_value(false))
        .on_hover_text(t("flightsim.replay.scrub_tip"))
        .changed()
    {
        r.scrub(time);
    }
    ui.label(
        RichText::new(tf(
            "flightsim.replay.time_fmt",
            &[replay::fmt_time(r.time()), replay::fmt_time(r.duration())],
        ))
        .size(font::CAPTION)
        .color(tk.text),
    );
    if leave {
        st.leave_replay();
    } else {
        st.apply_replay();
    }
}

fn env_label(e: EnvironmentKind) -> &'static str {
    match e {
        EnvironmentKind::OpenField => t("flightsim.env.open_field"),
        EnvironmentKind::Runway => t("flightsim.env.runway"),
        EnvironmentKind::City => t("flightsim.env.city"),
        EnvironmentKind::Mountains => t("flightsim.env.mountains"),
    }
}

fn controls(ui: &mut Ui, p: &Project, m: &Model, st: &mut FlightSimState, tk: &theme::Tokens) {
    ui.label(
        RichText::new(t("flightsim.title"))
            .size(font::HEADING)
            .strong()
            .color(tk.text),
    );
    ui.label(
        RichText::new(t("flightsim.disclaimer"))
            .size(font::CAPTION)
            .color(tk.warning),
    );
    ui.add_space(space::S);

    if st.replay.is_some() {
        replay_controls(ui, st, tk);
        ui.add_space(space::S);
        ui.label(
            RichText::new(t("flightsim.replay.model_note"))
                .size(font::CAPTION)
                .color(tk.text_weak),
        );
        return;
    }

    ui.horizontal_wrapped(|ui| {
        let label = if st.running {
            t("flightsim.btn.pause")
        } else {
            t("flightsim.btn.run")
        };
        if tool_button(ui, label, t("flightsim.btn.pause_tip")).clicked() {
            st.running = !st.running;
        }
        if tool_button(ui, t("flightsim.btn.reset"), t("flightsim.btn.reset_tip")).clicked() {
            st.reset();
        }
    });
    ui.horizontal_wrapped(|ui| {
        let loading = st.replay_pending.is_some();
        let b = ui.add_enabled(!loading, egui::Button::new(t("flightsim.replay.btn_load")));
        if b.on_hover_text(t("flightsim.replay.btn_load_tip"))
            .clicked()
        {
            let ctx = ui.ctx().clone();
            st.open_replay_dialog(&ctx);
        }
        if loading {
            ui.spinner();
        }
    });
    if st.replay_pending.is_some() {
        ui.label(
            RichText::new(t("flightsim.replay.loading"))
                .size(font::CAPTION)
                .color(tk.text_weak),
        );
    }
    if let Some(e) = &st.replay_error {
        ui.label(RichText::new(e).size(font::CAPTION).color(tk.danger));
    }
    ui.add_space(space::XS);
    ui.label(
        RichText::new(t("flightsim.start"))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
    let mut start = st.start;
    if segmented(
        ui,
        &mut start,
        &[
            (StartPosition::Ground, t("flightsim.start.ground"), ""),
            (StartPosition::Air, t("flightsim.start.air"), ""),
        ],
    ) {
        st.start = start;
        st.reset();
    }

    ui.add_space(space::XS);
    ui.label(
        RichText::new(t("flightsim.env"))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
    let mut env = st.env;
    egui::ComboBox::from_id_salt("flightsim_env")
        .selected_text(env_label(env))
        .show_ui(ui, |ui| {
            for e in EnvironmentKind::ALL {
                ui.selectable_value(&mut env, e, env_label(e));
            }
        });
    if env != st.env {
        st.set_environment(env);
    }

    if p.drone_type.has_wing() {
        ui.add_space(space::XS);
        ui.label(
            RichText::new(t("flightsim.takeoff"))
                .size(font::CAPTION)
                .color(tk.text_weak),
        );
        let cur = st.takeoff.unwrap_or_else(|| sim::default_takeoff_for(p));
        let mut next = cur;
        if p.drone_type == DroneType::VtolQuadplane {
            segmented(
                ui,
                &mut next,
                &[
                    (TakeoffMode::Vertical, t("flightsim.takeoff.vertical"), ""),
                    (TakeoffMode::Runway, t("flightsim.takeoff.vtol_runway"), ""),
                ],
            );
        } else {
            segmented(
                ui,
                &mut next,
                &[
                    (TakeoffMode::Runway, t("flightsim.takeoff.runway"), ""),
                    (TakeoffMode::HandLaunch, t("flightsim.takeoff.hand"), ""),
                ],
            );
        }
        if next != cur {
            st.takeoff = Some(next);
            st.rebuild(p, m, next);
        }
    }

    let mut brakes_toggle = st.brakes_toggle;
    let mut brakes_changed = false;
    {
        let Some(sim) = st.sim.as_mut() else {
            return;
        };
        if sim.status == sim::FlightStatus::OnGround {
            if sim.params.takeoff == TakeoffMode::HandLaunch && sim.params.wing.is_some() {
                ui.add_space(space::XS);
                if tool_button(ui, t("flightsim.btn.launch"), t("flightsim.btn.launch_tip"))
                    .clicked()
                {
                    sim.hand_launch();
                }
            } else if sim.params.has_wheels {
                ui.add_space(space::XS);
                if toggle_chip(
                    ui,
                    &mut brakes_toggle,
                    t("flightsim.btn.brakes"),
                    t("flightsim.btn.brakes_tip"),
                )
                .changed()
                {
                    brakes_changed = true;
                }
            }
        }
    }
    if brakes_changed {
        st.brakes_toggle = brakes_toggle;
    }
    let Some(sim) = st.sim.as_mut() else {
        return;
    };
    ui.add_space(space::XS);
    ui.label(
        RichText::new(t("flightsim.mode"))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
    let rotor_only = sim.params.wing.is_none();
    let (stab, man) = if rotor_only {
        (t("flightsim.mode.angle"), t("flightsim.mode.acro"))
    } else {
        (t("flightsim.mode.stabilized"), t("flightsim.mode.manual"))
    };
    segmented(
        ui,
        &mut sim.mode,
        &[
            (
                ControlMode::Stabilized,
                stab,
                t("flightsim.mode.stabilized_tip"),
            ),
            (ControlMode::Manual, man, t("flightsim.mode.manual_tip")),
        ],
    );
    ui.add_space(space::XS);
    ui.label(
        RichText::new(t("flightsim.camera"))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
    segmented(
        ui,
        &mut st.view.cam_mode,
        &[
            (
                view::CameraMode::Chase,
                t("flightsim.camera.chase"),
                t("flightsim.camera.chase_tip"),
            ),
            (
                view::CameraMode::NoseGimbal,
                t("flightsim.camera.gimbal"),
                t("flightsim.camera.gimbal_tip"),
            ),
        ],
    );
    ui.add_space(space::XS);
    toggle_chip(
        ui,
        &mut st.autopilot,
        t("flightsim.autopilot"),
        t("flightsim.autopilot_tip"),
    );
    if sim.params.wing.is_some() && sim.params.lift_rotor_count() > 0 {
        ui.add_space(space::XS);
        ui.horizontal_wrapped(|ui| {
            if tool_button(
                ui,
                t("flightsim.btn.transition"),
                t("flightsim.btn.transition_tip"),
            )
            .clicked()
            {
                sim.toggle_transition();
            }
            ui.label(RichText::new(hud::phase_label(sim.phase)).color(tk.accent));
        });
        if sim.transition_aborted {
            ui.label(
                RichText::new(t("flightsim.transition_aborted"))
                    .size(font::CAPTION)
                    .color(tk.warning),
            );
        }
    }

    // --- Scenarios
    ui.add_space(space::S);
    ui.separator();
    ui.label(
        RichText::new(t("flightsim.scenarios"))
            .strong()
            .color(tk.text),
    );
    let mut wind = st.wind;
    let mut changed = false;
    ui.horizontal_wrapped(|ui| {
        for p in &WIND_PRESETS {
            if tool_button(ui, t(p.label), t("flightsim.preset.tip")).clicked() {
                wind = p.apply(wind);
                changed = true;
            }
        }
    });
    changed |= ui
        .add(egui::Slider::new(&mut wind.speed, 0.0..=15.0).text(t("flightsim.wind_speed")))
        .changed();
    changed |= ui
        .add(egui::Slider::new(&mut wind.from_deg, 0.0..=359.0).text(t("flightsim.wind_from")))
        .changed();
    changed |= ui
        .add(egui::Slider::new(&mut wind.turbulence, 0.0..=1.0).text(t("flightsim.turbulence")))
        .changed();
    if changed {
        st.wind = wind;
        sim.set_wind(wind);
    }
    ui.horizontal_wrapped(|ui| {
        if tool_button(ui, t("flightsim.btn.gust"), t("flightsim.btn.gust_tip")).clicked() {
            sim.trigger_gust();
        }
        let drop = ui.add_enabled(
            !sim.payload_dropped && sim.params.payload_mass > 0.0,
            egui::Button::new(t("flightsim.btn.drop_payload")),
        );
        if drop
            .on_hover_text(t("flightsim.btn.drop_payload_tip"))
            .clicked()
        {
            sim.drop_payload();
        }
        if tool_button(
            ui,
            t("flightsim.btn.add_mass"),
            t("flightsim.btn.add_mass_tip"),
        )
        .clicked()
        {
            sim.add_mass(0.25);
        }
    });
    ui.add_space(space::XS);
    let n = sim.params.rotors.len();
    if n > 0 {
        st.fail_index = st.fail_index.min(n - 1);
        let name = |k: usize, sim: &Sim| {
            if sim.params.rotors[k].lift {
                tf("flightsim.motor_lift_fmt", &[(k + 1).to_string()])
            } else {
                tf("flightsim.motor_fwd_fmt", &[(k + 1).to_string()])
            }
        };
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("flightsim_fail_motor")
                .selected_text(name(st.fail_index, sim))
                .show_ui(ui, |ui| {
                    for k in 0..n {
                        ui.selectable_value(&mut st.fail_index, k, name(k, sim));
                    }
                });
            let enabled = !sim.motor_failed(st.fail_index);
            let b = ui.add_enabled(enabled, egui::Button::new(t("flightsim.btn.fail_motor")));
            if b.on_hover_text(t("flightsim.btn.fail_motor_tip")).clicked() {
                sim.fail_motor(st.fail_index);
            }
        });
    }

    // --- Atmosphere: field elevation and hot / cold day
    ui.add_space(space::S);
    ui.separator();
    ui.label(
        RichText::new(t("flightsim.atmosphere"))
            .strong()
            .color(tk.text),
    );
    let mut fe = st.field_elev.unwrap_or(sim.params.field_elevation);
    let mut dt_k = st.isa_dt;
    let mut atmo_changed = false;
    atmo_changed |= ui
        .add(
            egui::Slider::new(&mut fe, 0.0..=4000.0)
                .step_by(50.0)
                .text(t("flightsim.field_elevation")),
        )
        .on_hover_text(t("flightsim.field_elevation_tip"))
        .changed();
    atmo_changed |= ui
        .add(
            egui::Slider::new(
                &mut dt_k,
                sim::world::ISA_DT_RANGE.0..=sim::world::ISA_DT_RANGE.1,
            )
            .step_by(1.0)
            .text(t("flightsim.isa_dt")),
        )
        .on_hover_text(t("flightsim.isa_dt_tip"))
        .changed();
    if atmo_changed {
        st.field_elev = Some(fe);
        st.isa_dt = dt_k;
        sim.set_atmosphere(fe, dt_k);
    }
    let field = crate::physics::isa_dt(fe, dt_k);
    ui.label(
        RichText::new(tf(
            "flightsim.atmo_fmt",
            &[
                format!("{:.1}", field.t - 273.15),
                format!("{:.3}", field.rho),
                format!("{:.0}", field.rho / crate::physics::constants::RHO0 * 100.0),
            ],
        ))
        .size(font::CAPTION)
        .color(tk.text_weak),
    );

    // --- Comparison with the design calculation at this air density
    let key = st.project_key;
    let rho_field = field.rho;
    let fresh = matches!(st.calc_ref, Some((k, r, _)) if k == key && (r - rho_field).abs() < 1e-9);
    if !fresh {
        st.calc_ref = Some((key, rho_field, calc_reference(p, m, rho_field)));
    }
    if let Some((_, _, cref)) = st.calc_ref {
        ui.add_space(space::XS);
        egui::CollapsingHeader::new(RichText::new(t("flightsim.compare")).strong())
            .id_salt("flightsim_compare")
            .default_open(false)
            .show(ui, |ui| compare_table(ui, sim, &cref, tk));
    }

    // --- Model summary
    ui.add_space(space::S);
    ui.separator();
    ui.label(RichText::new(t("flightsim.model")).strong().color(tk.text));
    let i = sim.inertia;
    let mut rows = vec![
        (t("flightsim.model.mass"), format!("{:.2} kg", sim.mass)),
        (
            t("flightsim.model.inertia"),
            format!("{:.3} / {:.3} / {:.3}", i.ixx, i.iyy, i.izz),
        ),
        (
            t("flightsim.model.battery"),
            format!("{:.0} Wh", sim.params.battery.energy_wh),
        ),
    ];
    if sim.params.wing.is_some() {
        rows.push((
            t("flightsim.model.vstall"),
            format!("{:.1} m/s", sim.params.v_stall),
        ));
    }
    for (k, v) in rows {
        ui.horizontal(|ui| {
            ui.label(RichText::new(k).size(font::CAPTION).color(tk.text_weak));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(RichText::new(v).size(font::CAPTION).color(tk.text));
            });
        });
    }
    ui.label(
        RichText::new(tf(
            "flightsim.cost_fmt",
            &[format!("{:.2}", st.last_cost_ms)],
        ))
        .size(font::CAPTION)
        .color(tk.text_weak),
    );

    // --- Keys
    ui.add_space(space::S);
    egui::CollapsingHeader::new(RichText::new(t("flightsim.keys")).strong())
        .id_salt("flightsim_keys")
        .default_open(true)
        .show(ui, |ui| {
            for k in [
                "flightsim.keys.pitch",
                "flightsim.keys.roll",
                "flightsim.keys.yaw",
                "flightsim.keys.throttle",
                "flightsim.keys.other",
                "flightsim.keys.mouse",
            ] {
                ui.label(
                    RichText::new(t_key(k))
                        .size(font::CAPTION)
                        .color(tk.text_weak),
                );
            }
        });
    ui.label(
        RichText::new(t("flightsim.assumptions"))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
}

/// `t` for the key-help list (keys are literal constants above).
fn t_key(k: &'static str) -> &'static str {
    crate::i18n::t(k)
}

/// Rows of the comparison table: (label, calculation, simulator now). Values that do not
/// apply to the vehicle are left out; a dash means "not measured yet".
fn compare_rows(sim: &Sim, c: &CalcReference) -> Vec<(&'static str, String, String)> {
    let tel = &sim.telemetry;
    let dash = || "—".to_string();
    let f = |v: Option<f64>, unit: &str, dec: usize| match v {
        Some(x) if x.is_finite() => format!("{x:.dec$} {unit}"),
        _ => "—".to_string(),
    };
    let usable = sim.params.battery.energy_wh * sim.params.battery.dod;
    let t_now = (tel.power > 1.0).then(|| usable / tel.power * 60.0);
    let mut rows = Vec::new();
    if let Some(fw) = c.fw {
        rows.push((
            t("flightsim.compare.vstall"),
            f(Some(fw.v_stall), "m/s", 1),
            dash(),
        ));
        rows.push((
            t("flightsim.compare.takeoff"),
            f(fw.ground_roll_m, "m", 0),
            f(sim.takeoff_roll, "m", 0),
        ));
        rows.push((
            t("flightsim.compare.climb"),
            f(Some(fw.roc_max), "m/s", 1),
            f(Some(tel.vz_up), "m/s", 1),
        ));
        let gliding = tel.duty_avg <= 0.0 && tel.vz_up < -0.1 && tel.airspeed > 1.0;
        rows.push((
            t("flightsim.compare.glide"),
            f(Some(fw.ld_max), "", 1),
            if gliding {
                f(Some(tel.airspeed / -tel.vz_up), "", 1)
            } else {
                dash()
            },
        ));
        rows.push((
            t("flightsim.compare.cruise_power"),
            f(c.cruise_power_w, "W", 0),
            f(Some(tel.power), "W", 0),
        ));
        rows.push((
            t("flightsim.compare.endurance"),
            f(c.cruise_time_min, "min", 1),
            f(t_now, "min", 1),
        ));
    }
    if c.hover_power_w.is_some() {
        rows.push((
            t("flightsim.compare.hover_throttle"),
            f(c.hover_throttle.map(|d| d * 100.0), "%", 0),
            f(Some(tel.duty_avg * 100.0), "%", 0),
        ));
        rows.push((
            t("flightsim.compare.hover_power"),
            f(c.hover_power_w, "W", 0),
            f(Some(tel.power), "W", 0),
        ));
        if c.fw.is_none() {
            rows.push((
                t("flightsim.compare.endurance"),
                f(c.hover_time_min, "min", 1),
                f(t_now, "min", 1),
            ));
        }
    }
    rows.push((
        t("flightsim.compare.thrust"),
        f(c.static_thrust_n, "N", 1),
        f(Some(tel.thrust), "N", 1),
    ));
    rows
}

fn compare_table(ui: &mut Ui, sim: &Sim, c: &CalcReference, tk: &theme::Tokens) {
    egui::Grid::new("flightsim_compare_grid")
        .num_columns(3)
        .spacing(vec2(8.0, 2.0))
        .show(ui, |ui| {
            let head = |s: &str| RichText::new(s).size(font::CAPTION).color(tk.text_weak);
            ui.label(head(""));
            ui.label(head(t("flightsim.compare.calc")));
            ui.label(head(t("flightsim.compare.sim")));
            ui.end_row();
            for (k, calc, now) in compare_rows(sim, c) {
                ui.label(RichText::new(k).size(font::CAPTION).color(tk.text_weak));
                ui.label(RichText::new(calc).size(font::CAPTION).color(tk.text));
                ui.label(RichText::new(now).size(font::CAPTION).color(tk.accent));
                ui.end_row();
            }
        });
    ui.label(
        RichText::new(t("flightsim.compare.note"))
            .size(font::CAPTION)
            .color(tk.text_weak),
    );
}

/// Illustrative teaching presets for the Scenarios panel. They only fill the
/// wind speed and turbulence sliders; the direction stays as set.
struct WindPreset {
    label: &'static str,
    speed: f64,
    turbulence: f64,
}

impl WindPreset {
    fn apply(&self, current: WindConfig) -> WindConfig {
        WindConfig {
            speed: self.speed,
            turbulence: self.turbulence,
            ..current
        }
    }
}

const WIND_PRESETS: [WindPreset; 3] = [
    WindPreset {
        label: "flightsim.preset.calm",
        speed: 0.0,
        turbulence: 0.0,
    },
    WindPreset {
        label: "flightsim.preset.light_breeze",
        speed: 3.0,
        turbulence: 0.1,
    },
    WindPreset {
        label: "flightsim.preset.moderate_breeze",
        speed: 6.0,
        turbulence: 0.3,
    },
];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::DroneType;

    /// Every `flightsim.*` key used in this module exists in both languages.
    #[test]
    fn all_keys_exist_in_both_languages() {
        use crate::i18n::{Lang, t_lang};
        let sources = [
            include_str!("mod.rs"),
            include_str!("hud.rs"),
            include_str!("view.rs"),
            include_str!("replay.rs"),
        ];
        let mut n = 0;
        for src in sources {
            for part in src.split('"').skip(1).step_by(2) {
                if part.starts_with("flightsim.") && !part.ends_with('.') {
                    let key: &'static str = Box::leak(part.to_string().into_boxed_str());
                    for lang in [Lang::Tr, Lang::En] {
                        assert_ne!(t_lang(key, lang), key, "missing {key} ({lang:?})");
                    }
                    n += 1;
                }
            }
        }
        assert!(n > 40, "found {n} keys");
    }

    #[test]
    fn wind_presets_fit_sliders_and_keep_direction() {
        let start = WindConfig {
            from_deg: 123.0,
            ..WindConfig::default()
        };
        let mut prev = -1.0;
        for p in &WIND_PRESETS {
            let w = p.apply(start);
            assert_eq!(w.from_deg, 123.0);
            assert!((0.0..=15.0).contains(&w.speed));
            assert!((0.0..=1.0).contains(&w.turbulence));
            assert!(w.speed > prev, "presets ordered by speed");
            prev = w.speed;
        }
        assert_eq!(WIND_PRESETS[0].apply(start).speed, 0.0);
        assert_eq!(WIND_PRESETS[0].apply(start).turbulence, 0.0);
    }

    fn replay_log() -> crate::flightlog::csv::Log {
        let mut log = crate::flightlog::csv::Log::default();
        log.t = vec![0.0, 2.0, 4.0, 6.0];
        log.lat = vec![41.0, 41.0, 41.0002, 41.0004];
        log.lon = vec![29.0, 29.0003, 29.0006, 29.0006];
        log.alt = vec![0.0, 15.0, 30.0, 30.0];
        log.gs = vec![0.0, 14.0, 15.0, 15.0];
        log.roll = vec![0.0, 0.3, -0.2, 0.0];
        log.pitch = vec![0.0, 0.1, 0.0, 0.0];
        log.yaw = vec![1.5, 1.5, 0.8, 0.0];
        log
    }

    fn sim_state() -> (Project, Model, FlightSimState) {
        let p = Project::from_json(crate::project::EX_FIXED_WING).unwrap();
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        let mut st = FlightSimState::default();
        st.sync(&p, &m);
        (p, m, st)
    }

    #[test]
    fn replay_moves_the_aircraft_to_the_logged_samples() {
        let (_, _, mut st) = sim_state();
        let log = replay_log();
        st.enter_replay(replay::Replay::from_log(&log, "f.csv").unwrap());
        let traj = crate::flightlog::replay::Trajectory::from_log(&log).unwrap();
        let origin = st.replay().unwrap().origin();
        assert!(st.view.has_replay_path());
        // 1x: 30 frames of 0.1 s = 3 s of log.
        for _ in 0..30 {
            st.advance_replay(0.1);
        }
        let r = st.replay().unwrap();
        assert!((r.time() - 3.0).abs() < 1e-9);
        let s = traj.sample(3.0).unwrap();
        let sim = st.sim().unwrap();
        let want = origin + crate::sim::math::V3::new(s.north_m, s.east_m, s.down_m);
        assert!((sim.state.pos - want).norm() < 1e-9);
        let (roll, pitch, yaw) = sim.state.q.to_euler();
        assert!((roll - s.roll_rad.unwrap()).abs() < 1e-9);
        assert!((pitch - s.pitch_rad.unwrap()).abs() < 1e-9);
        assert!((yaw - s.yaw_rad.unwrap()).abs() < 1e-9);
        assert!((sim.telemetry.groundspeed - s.speed_ms).abs() < 1e-9);
        assert_eq!(sim.status, sim::FlightStatus::Airborne);
        // No physics while replaying: the state only changes with the playback time.
        st.replay.as_mut().unwrap().toggle_play();
        let before = st.sim().unwrap().state.pos;
        st.advance_replay(0.1);
        assert_eq!(st.sim().unwrap().state.pos, before);
        // Scrub, then 2x speed.
        st.replay.as_mut().unwrap().scrub(1.0);
        st.replay.as_mut().unwrap().set_speed_index(2);
        st.replay.as_mut().unwrap().toggle_play();
        st.advance_replay(0.1);
        assert!((st.replay().unwrap().time() - 1.2).abs() < 1e-9);
        let s = traj.sample(1.2).unwrap();
        let want = origin + crate::sim::math::V3::new(s.north_m, s.east_m, s.down_m);
        assert!((st.sim().unwrap().state.pos - want).norm() < 1e-9);
        let rows = replay_rows(st.replay().unwrap(), st.sim().unwrap(), None);
        assert!(rows.len() >= 3);
    }

    #[test]
    fn leaving_replay_restores_a_clean_simulator() {
        let (p, m, mut st) = sim_state();
        let fresh_pos = st.sim().unwrap().state.pos;
        st.enter_replay(replay::Replay::from_log(&replay_log(), "f.csv").unwrap());
        for _ in 0..25 {
            st.advance_replay(0.1);
        }
        assert!((st.sim().unwrap().state.pos - fresh_pos).norm() > 10.0);
        st.leave_replay();
        assert!(st.replay().is_none());
        assert!(!st.view.has_replay_path());
        let sim = st.sim().unwrap();
        assert_eq!(sim.t, 0.0);
        assert!((sim.state.pos - fresh_pos).norm() < 1e-9);
        assert_eq!(sim.status, sim::FlightStatus::OnGround);
        assert!(sim.motor_n.iter().all(|&n| n == 0.0));
        // The physics runs again.
        let t0 = st.sim().unwrap().t;
        st.advance(0.1);
        assert!(st.sim().unwrap().t > t0);
        // Leaving twice is harmless; a design change during a replay keeps replaying.
        st.leave_replay();
        st.enter_replay(replay::Replay::from_log(&replay_log(), "f.csv").unwrap());
        let mut p2 = p.clone();
        p2.v_cr += 1.0;
        let m2 = crate::calc::evaluate(&p2, &crate::calc::Library::embedded());
        st.sync(&p2, &m2);
        assert!(st.replay().is_some() && st.view.has_replay_path());
        let _ = m;
    }

    #[test]
    fn design_change_during_replay_refreshes_the_model_column() {
        let (p, _, mut st) = sim_state();
        st.enter_replay(replay::Replay::from_log(&replay_log(), "f.csv").unwrap());
        let mut p2 = p.clone();
        p2.v_cr += 3.0;
        let m2 = crate::calc::evaluate(&p2, &crate::calc::Library::embedded());
        st.sync(&p2, &m2);
        let (key, rho, cref) = st.calc_ref.as_ref().expect("calc reference refreshed");
        assert_eq!(*key, project_key(&p2));
        let sim = st.sim().unwrap();
        let want_rho = crate::physics::isa_dt(sim.params.field_elevation, 0.0).rho;
        assert!((rho - want_rho).abs() < 1e-12);
        let want = calc_reference(&p2, &m2, want_rho);
        assert_eq!(cref.cruise_power_w, want.cruise_power_w);
        assert_eq!(cref.hover_throttle, want.hover_throttle);
    }

    #[test]
    fn a_failed_or_discarded_log_load_never_stays_pending() {
        let (p, _, mut st) = sim_state();
        // Loader thread ended without sending (e.g. it panicked): error, not a stuck spinner.
        let (tx, rx) = mpsc::channel::<Result<replay::Replay, String>>();
        st.replay_pending = Some(rx);
        drop(tx);
        st.poll_replay();
        assert!(st.replay_pending.is_none());
        assert!(st.replay_error.is_some());
        assert!(st.replay().is_none());
        // Still loading: nothing happens yet.
        let (tx, rx) = mpsc::channel();
        st.replay_pending = Some(rx);
        st.poll_replay();
        assert!(st.replay_pending.is_some());
        // Reset discards the pending load; a late result goes nowhere.
        st.reset();
        assert!(st.replay_pending.is_none());
        assert!(
            tx.send(Ok(replay::Replay::from_log(&replay_log(), "f.csv").unwrap()))
                .is_err()
        );
        st.poll_replay();
        assert!(st.replay().is_none());
        // A design change also discards it.
        let (_tx, rx) = mpsc::channel();
        st.replay_pending = Some(rx);
        let mut p2 = p.clone();
        p2.v_cr += 1.0;
        let m2 = crate::calc::evaluate(&p2, &crate::calc::Library::embedded());
        st.sync(&p2, &m2);
        assert!(st.replay_pending.is_none());
    }

    #[test]
    fn replay_screen_renders_headless() {
        let (p, m, mut st) = sim_state();
        st.enter_replay(replay::Replay::from_log(&replay_log(), "f.csv").unwrap());
        st.set_environment(EnvironmentKind::Mountains);
        let ctx = egui::Context::default();
        crate::ui::theme::install(&ctx, crate::ui::theme::ThemeChoice::Dark);
        for frame in 0..3 {
            let mut input = egui::RawInput::default();
            input.screen_rect = Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                vec2(1100.0, 700.0),
            ));
            if frame == 2 {
                st.view.force_gl_failure();
            }
            let mut out = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default().show(ui, |ui| show(ui, &p, &m, &mut st));
            });
            out.textures_delta.clear();
        }
        assert!(st.replay().is_some());
        assert!(st.sim().unwrap().state.is_finite());
    }

    #[test]
    fn focused_widget_recentres_sticks_instead_of_freezing_them() {
        let mut p = Project::default();
        p.set_drone_type(DroneType::FixedWingConventional);
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        let mut st = FlightSimState::default();
        st.sync(&p, &m);
        st.sticks.pitch = 1.0;
        st.sticks.roll = -1.0;
        st.sticks.yaw = 0.5;
        let ctx = egui::Context::default();
        ctx.memory_mut(|mem| mem.request_focus(egui::Id::unique("some_text_field")));
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            assert!(ui.ctx().egui_wants_keyboard_input());
            for _ in 0..5 {
                st.keyboard(ui, 0.1);
            }
        });
        out.textures_delta.clear();
        let input = st.sim().unwrap().input;
        assert_eq!((input.pitch, input.roll, input.yaw), (0.0, 0.0, 0.0));
    }

    #[test]
    fn screen_renders_headless_for_all_types() {
        for dt in DroneType::ALL {
            let mut p = Project::default();
            p.set_drone_type(dt);
            let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
            let mut st = FlightSimState::default();
            let ctx = egui::Context::default();
            crate::ui::theme::install(&ctx, crate::ui::theme::ThemeChoice::Light);
            for frame in 0..3 {
                let mut input = egui::RawInput::default();
                input.screen_rect = Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    vec2(1100.0, 700.0),
                ));
                if frame == 2 {
                    st.view.force_gl_failure();
                }
                let mut out = ctx.run_ui(input, |ui| {
                    egui::CentralPanel::default().show(ui, |ui| show(ui, &p, &m, &mut st));
                });
                out.textures_delta.clear();
            }
            assert!(st.sim().is_some(), "{dt:?}");
            assert!(st.sim().unwrap().state.is_finite());
        }
    }

    #[test]
    fn headless_render_of_each_environment_in_both_themes() {
        let p = Project::from_json(crate::project::EX_FIXED_WING).unwrap();
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        for choice in [
            crate::ui::theme::ThemeChoice::Dark,
            crate::ui::theme::ThemeChoice::Light,
        ] {
            for env in EnvironmentKind::ALL {
                let ctx = egui::Context::default();
                crate::ui::theme::install(&ctx, choice);
                let mut st = FlightSimState::default();
                st.set_environment(env);
                for frame in 0..2 {
                    let mut input = egui::RawInput::default();
                    input.screen_rect = Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        vec2(1100.0, 700.0),
                    ));
                    if frame == 1 {
                        st.view.force_gl_failure();
                    }
                    let mut out = ctx.run_ui(input, |ui| {
                        egui::CentralPanel::default().show(ui, |ui| show(ui, &p, &m, &mut st));
                    });
                    out.textures_delta.clear();
                }
                let sim = st.sim().expect("sim created");
                assert_eq!(sim.env, env, "{choice:?} {env:?}");
                assert!(sim.state.is_finite(), "{choice:?} {env:?}");
            }
        }
    }

    #[test]
    fn autopilot_commands_are_finite_and_bounded_for_all_types() {
        for dt in [
            DroneType::FixedWingConventional,
            DroneType::Multirotor,
            DroneType::VtolQuadplane,
        ] {
            let mut p = Project::default();
            p.set_drone_type(dt);
            let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
            for start in [StartPosition::Ground, StartPosition::Air] {
                let sim = sim::sim_for_project(&p, &m, start);
                let (roll, pitch, yaw, throttle) = compute_autopilot_input(&sim);
                assert!(
                    roll.is_finite() && (-1.0..=1.0).contains(&roll),
                    "{dt:?} {start:?} roll={roll}"
                );
                assert!(
                    pitch.is_finite() && (-1.0..=1.0).contains(&pitch),
                    "{dt:?} {start:?} pitch={pitch}"
                );
                assert!(
                    yaw.is_finite() && (-1.0..=1.0).contains(&yaw),
                    "{dt:?} {start:?} yaw={yaw}"
                );
                assert!(
                    throttle.is_finite() && (0.0..=1.0).contains(&throttle),
                    "{dt:?} {start:?} throttle={throttle}"
                );
                if dt == DroneType::Multirotor && start == StartPosition::Ground {
                    assert!(
                        throttle > 0.55,
                        "multirotor autopilot should lift off from ground (thr={throttle})"
                    );
                }
            }
        }
    }

    #[test]
    fn nose_gimbal_and_autopilot_render_headless() {
        let (p, m, mut st) = sim_state();
        st.start = StartPosition::Air;
        st.reset();
        st.view.cam_mode = view::CameraMode::NoseGimbal;
        st.autopilot = true;
        let ctx = egui::Context::default();
        crate::ui::theme::install(&ctx, crate::ui::theme::ThemeChoice::Dark);
        for frame in 0..3 {
            let mut input = egui::RawInput::default();
            input.screen_rect = Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                vec2(1100.0, 700.0),
            ));
            if frame == 2 {
                st.view.force_gl_failure();
            }
            let mut out = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default().show(ui, |ui| show(ui, &p, &m, &mut st));
            });
            out.textures_delta.clear();
        }
        assert!(st.autopilot);
        assert_eq!(st.view.cam_mode, view::CameraMode::NoseGimbal);
        assert!(st.sim().unwrap().state.is_finite());
    }
}
