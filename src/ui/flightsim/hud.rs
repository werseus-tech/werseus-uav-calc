// SPDX-License-Identifier: AGPL-3.0-or-later
//! Head-up display painted over the flight view: attitude indicator, airspeed, altitude,
//! vertical speed, throttle, battery, mode and status.
use crate::i18n::{t, tf};
use crate::sim::{ControlMode, CrashReason, FlightStatus, Sim, VtolPhase};
use crate::ui::theme::{Tokens, font};
use egui::{Align2, Color32, FontId, Painter, Pos2, Rect, Stroke, StrokeKind, pos2, vec2};

// Aerospace-glass cockpit HUD palette (high-contrast over 3D sky/terrain in both UI themes).
fn hud_bg() -> Color32 {
    Color32::from_rgba_unmultiplied(11, 15, 23, 210)
}
fn hud_border() -> Color32 {
    Color32::from_rgba_unmultiplied(56, 189, 248, 84)
}
fn hud_track() -> Color32 {
    Color32::from_rgba_unmultiplied(37, 53, 77, 210)
}
const HUD_TEXT: Color32 = Color32::from_rgb(241, 245, 249);
const HUD_MUTED: Color32 = Color32::from_rgb(148, 163, 184);
const HUD_CYAN: Color32 = Color32::from_rgb(56, 189, 248);
const HUD_EMERALD: Color32 = Color32::from_rgb(52, 211, 153);
const HUD_AMBER: Color32 = Color32::from_rgb(251, 191, 36);
const HUD_RED: Color32 = Color32::from_rgb(248, 113, 113);

fn panel(p: &Painter, r: Rect, accent: Color32) {
    p.rect_filled(r, 8.0, hud_bg());
    p.rect_stroke(r, 8.0, Stroke::new(1.0, hud_border()), StrokeKind::Inside);
    let strip = Rect::from_min_max(
        pos2(r.left() + 10.0, r.top() + 1.0),
        pos2(r.right() - 10.0, r.top() + 2.5),
    );
    p.rect_filled(strip, 1.0, accent.gamma_multiply(0.75));
}

fn text(p: &Painter, pos: Pos2, align: Align2, s: impl ToString, size: f32, c: Color32) {
    p.text(pos, align, s.to_string(), FontId::proportional(size), c);
}

fn mono(p: &Painter, pos: Pos2, align: Align2, s: impl ToString, size: f32, c: Color32) {
    p.text(pos, align, s.to_string(), FontId::monospace(size), c);
}

/// Rows for the control panel: (label, signed fraction in [-1, 1], value text).
/// Winged aircraft show the actual servo positions (after rate limit) as percent of travel
/// and degrees; multirotors have no surfaces, so the pilot stick inputs are shown instead.
pub fn control_rows(sim: &Sim) -> [(&'static str, f64, String); 3] {
    let fin = |v: f64| {
        if v.is_finite() {
            v.clamp(-1.0, 1.0)
        } else {
            0.0
        }
    };
    if sim.params.wing.is_some() {
        let s = &sim.surfaces;
        let row = |k: &'static str, v: f64| {
            let v = fin(v);
            (
                t(k),
                v,
                format!(
                    "{:+.0} % · {:+.1}°",
                    v * 100.0,
                    (v * crate::sim::vehicle::DELTA_MAX).to_degrees()
                ),
            )
        };
        [
            row("flightsim.hud.elevator", s.elevator),
            row("flightsim.hud.aileron", s.aileron),
            row("flightsim.hud.rudder", s.rudder),
        ]
    } else {
        let i = &sim.input;
        let row = |k: &'static str, v: f64| {
            let v = fin(v);
            (t(k), v, format!("{:+.0} %", v * 100.0))
        };
        [
            row("flightsim.hud.stick_pitch", i.pitch),
            row("flightsim.hud.stick_roll", i.roll),
            row("flightsim.hud.stick_yaw", i.yaw),
        ]
    }
}

pub fn mode_label(sim: &Sim) -> &'static str {
    match sim.mode {
        ControlMode::Stabilized => {
            if sim.params.wing.is_none() {
                t("flightsim.mode.angle")
            } else {
                t("flightsim.mode.stabilized")
            }
        }
        ControlMode::Manual => {
            if sim.params.wing.is_none() {
                t("flightsim.mode.acro")
            } else {
                t("flightsim.mode.manual")
            }
        }
    }
}

pub fn phase_label(phase: VtolPhase) -> &'static str {
    match phase {
        VtolPhase::Hover => t("flightsim.phase.hover"),
        VtolPhase::Transition => t("flightsim.phase.transition"),
        VtolPhase::Cruise => t("flightsim.phase.cruise"),
        VtolPhase::BackTransition => t("flightsim.phase.back_transition"),
    }
}

pub fn status_label(sim: &Sim) -> (&'static str, bool) {
    match sim.status {
        FlightStatus::OnGround => (t("flightsim.status.on_ground"), false),
        FlightStatus::Airborne => (t("flightsim.status.airborne"), false),
        FlightStatus::Crashed(r) => (
            match r {
                CrashReason::HardLanding => t("flightsim.crash.hard_landing"),
                CrashReason::Structure => t("flightsim.crash.structure"),
                CrashReason::PropStrike => t("flightsim.crash.prop_strike"),
                CrashReason::Overturned => t("flightsim.crash.overturned"),
                CrashReason::Overload => t("flightsim.crash.overload"),
                CrashReason::Terrain => t("flightsim.crash.terrain"),
                CrashReason::Building => t("flightsim.crash.building"),
                CrashReason::Numerical => t("flightsim.crash.numerical"),
            },
            true,
        ),
    }
}

/// Paints the HUD into `rect`.
pub fn paint(p: &Painter, rect: Rect, sim: &Sim, _tk: &Tokens, paused: bool) {
    let tel = sim.telemetry;
    let s = font::BODY;

    // --- Top: mode, phase, status
    let mut top = format!("{}  ·  {}", mode_label(sim), status_label(sim).0);
    if sim.params.wing.is_some() && sim.params.lift_rotor_count() > 0 {
        top = format!("{top}  ·  {}", phase_label(sim.phase));
    }
    if sim.failsafe {
        top = format!("{top}  ·  {}", t("flightsim.hud.failsafe"));
    }
    if tel.stall > 0.5 && sim.status == FlightStatus::Airborne {
        top = format!("{top}  ·  {}", t("flightsim.hud.stall"));
    }
    if sim.brakes > 0.5 && sim.status == FlightStatus::OnGround && sim.params.has_wheels {
        top = format!("{top}  ·  {}", t("flightsim.hud.brakes"));
    }
    if paused {
        top = format!("{top}  ·  {}", t("flightsim.hud.paused"));
    }
    let warn = sim.failsafe || tel.stall > 0.5 || status_label(sim).1;
    let top_col = if warn {
        HUD_RED
    } else if paused {
        HUD_AMBER
    } else {
        HUD_TEXT
    };
    let g = p.layout_no_wrap(top, FontId::monospace(s - 0.5), top_col);
    let tr = Rect::from_center_size(
        pos2(rect.center().x, rect.top() + 18.0),
        g.size() + vec2(24.0, 10.0),
    );
    panel(p, tr, if warn { HUD_RED } else { HUD_CYAN });
    p.galley(tr.min + vec2(12.0, 5.0), g, top_col);

    // --- Attitude indicator (centre bottom)
    let r_ai = (rect.height() * 0.13).clamp(36.0, 70.0);
    let c = pos2(rect.center().x, rect.bottom() - r_ai - 36.0);
    p.circle_filled(c, r_ai + 5.0, hud_bg());
    let sky = Color32::from_rgb(24, 84, 148);
    let ground = Color32::from_rgb(108, 72, 42);
    p.circle_filled(c, r_ai, sky);
    // Horizon: rolling right turns the horizon counter-clockwise on screen; pitching up
    // moves it down. Ground = circle segment on the `n` side of the horizon line.
    let roll = tel.roll as f32;
    let off = (tel.pitch as f32 / 0.7).clamp(-1.5, 1.5) * r_ai;
    let (sr, cr) = roll.sin_cos();
    let along = vec2(cr, -sr);
    let n = vec2(sr, cr);
    let hc = c + n * off;
    if off <= -r_ai {
        p.circle_filled(c, r_ai, ground);
    } else if off < r_ai {
        let half = (r_ai * r_ai - off * off).sqrt();
        let (e1, e2) = (hc - along * half, hc + along * half);
        let ang = |v: egui::Vec2| v.y.atan2(v.x);
        let (a1, a2, an) = (ang(e1 - c), ang(e2 - c), ang(n));
        let tau = std::f32::consts::TAU;
        let mut span = (a2 - a1).rem_euclid(tau);
        if (an - a1).rem_euclid(tau) > span {
            span -= tau;
        }
        let mut pts = vec![e1];
        for i in 1..32 {
            let a = a1 + span * i as f32 / 32.0;
            pts.push(c + vec2(a.cos(), a.sin()) * r_ai);
        }
        pts.push(e2);
        p.add(egui::Shape::convex_polygon(pts, ground, Stroke::NONE));
        p.line_segment([e1, e2], Stroke::new(1.5, HUD_TEXT));
    }
    // Bank ticks around bezel
    for deg in [-60.0_f32, -30.0, 0.0, 30.0, 60.0] {
        let a = deg.to_radians();
        let dir = vec2(a.sin(), -a.cos());
        let len = if deg == 0.0 { 6.0 } else { 4.0 };
        p.line_segment(
            [c + dir * (r_ai - len), c + dir * r_ai],
            Stroke::new(1.5, HUD_CYAN),
        );
    }
    // Aircraft reticle
    p.line_segment(
        [c - vec2(r_ai * 0.5, 0.0), c - vec2(r_ai * 0.16, 0.0)],
        Stroke::new(2.8, HUD_AMBER),
    );
    p.line_segment(
        [c + vec2(r_ai * 0.16, 0.0), c + vec2(r_ai * 0.5, 0.0)],
        Stroke::new(2.8, HUD_AMBER),
    );
    p.circle_filled(c, 3.0, HUD_AMBER);
    p.circle_stroke(c, r_ai, Stroke::new(1.5, hud_border()));
    p.circle_stroke(c, r_ai + 5.0, Stroke::new(1.0, hud_border()));
    let att_str = tf(
        "flightsim.hud.attitude_fmt",
        &[
            format!("{:.0}", tel.roll.to_degrees()),
            format!("{:.0}", tel.pitch.to_degrees()),
            format!("{:.0}", tel.heading.to_degrees().rem_euclid(360.0)),
        ],
    );
    let att_g = p.layout_no_wrap(att_str, FontId::monospace(font::CAPTION), HUD_CYAN);
    let att_r = Rect::from_center_size(c + vec2(0.0, r_ai + 17.0), att_g.size() + vec2(14.0, 6.0));
    p.rect_filled(att_r, 6.0, hud_bg());
    p.rect_stroke(
        att_r,
        6.0,
        Stroke::new(1.0, hud_border()),
        StrokeKind::Inside,
    );
    p.galley(att_r.min + vec2(7.0, 3.0), att_g, HUD_CYAN);

    // --- Left: airspeed block, right: altitude block
    let bw = 138.0;
    let lb = Rect::from_min_size(
        pos2(rect.left() + 10.0, rect.center().y - 56.0),
        vec2(bw, 112.0),
    );
    panel(p, lb, HUD_CYAN);
    let lines_l = [
        (
            t("flightsim.hud.airspeed"),
            format!("{:.1} m/s", tel.airspeed),
            HUD_CYAN,
        ),
        (
            t("flightsim.hud.groundspeed"),
            format!("{:.1} m/s", tel.groundspeed),
            HUD_TEXT,
        ),
        (
            t("flightsim.hud.aoa"),
            format!("{:.1}°", tel.alpha.to_degrees()),
            if tel.stall > 0.5 { HUD_RED } else { HUD_TEXT },
        ),
        (
            t("flightsim.hud.load"),
            format!("{:.2} g", tel.load_factor),
            if tel.load_factor.abs() > 3.5 {
                HUD_AMBER
            } else {
                HUD_TEXT
            },
        ),
    ];
    for (i, (k, v, col)) in lines_l.iter().enumerate() {
        let y = lb.top() + 10.0 + i as f32 * 25.0;
        text(
            p,
            pos2(lb.left() + 9.0, y),
            Align2::LEFT_TOP,
            k,
            font::CAPTION,
            HUD_MUTED,
        );
        mono(
            p,
            pos2(lb.right() - 9.0, y + 8.0),
            Align2::RIGHT_TOP,
            v,
            s - 0.5,
            *col,
        );
    }
    let rb = Rect::from_min_size(
        pos2(rect.right() - 10.0 - bw, rect.center().y - 56.0),
        vec2(bw, 112.0),
    );
    panel(p, rb, HUD_EMERALD);
    let wind = tel.wind;
    let lines_r = [
        (
            t("flightsim.hud.altitude"),
            format!("{:.1} m", tel.agl),
            HUD_EMERALD,
        ),
        (
            t("flightsim.hud.vspeed"),
            format!("{:+.1} m/s", tel.vz_up),
            if tel.vz_up < -3.0 {
                HUD_AMBER
            } else {
                HUD_TEXT
            },
        ),
        (
            t("flightsim.hud.wind"),
            format!("{:.1} m/s", (wind.x.hypot(wind.y))),
            HUD_TEXT,
        ),
        (
            t("flightsim.hud.time"),
            format!("{:.1} s", tel.t),
            HUD_MUTED,
        ),
    ];
    for (i, (k, v, col)) in lines_r.iter().enumerate() {
        let y = rb.top() + 10.0 + i as f32 * 25.0;
        text(
            p,
            pos2(rb.left() + 9.0, y),
            Align2::LEFT_TOP,
            k,
            font::CAPTION,
            HUD_MUTED,
        );
        mono(
            p,
            pos2(rb.right() - 9.0, y + 8.0),
            Align2::RIGHT_TOP,
            v,
            s - 0.5,
            *col,
        );
    }

    paint_atmosphere(p, rect, sim);
    paint_wind(p, rect, sim);

    // --- Bottom left: throttle and battery bars
    let bb = Rect::from_min_size(
        pos2(rect.left() + 10.0, rect.bottom() - 84.0),
        vec2(240.0, 74.0),
    );
    panel(p, bb, HUD_CYAN);
    let bar = |row: f32, label: &str, frac: f64, value: String, col: Color32| {
        let y = bb.top() + 10.0 + row * 30.0;
        text(
            p,
            pos2(bb.left() + 9.0, y),
            Align2::LEFT_TOP,
            label,
            font::CAPTION,
            HUD_MUTED,
        );
        mono(
            p,
            pos2(bb.right() - 9.0, y),
            Align2::RIGHT_TOP,
            value,
            font::CAPTION,
            HUD_TEXT,
        );
        let r = Rect::from_min_size(
            pos2(bb.left() + 9.0, y + 15.0),
            vec2(bb.width() - 18.0, 7.0),
        );
        p.rect_filled(r, 3.5, hud_track());
        let mut f = r;
        f.set_width(r.width() * frac.clamp(0.0, 1.0) as f32);
        p.rect_filled(f, 3.5, col);
    };
    bar(
        0.0,
        t("flightsim.hud.throttle"),
        sim.input.throttle,
        format!(
            "{:.0}% · {:.1}N · {:.0}rpm",
            sim.input.throttle * 100.0,
            tel.thrust,
            tel.rpm_avg
        ),
        HUD_CYAN,
    );
    let usable = sim.params.battery.dod;
    let soc_col = if tel.soc < 1.0 - usable {
        HUD_RED
    } else if tel.soc < 1.0 - 0.7 * usable {
        HUD_AMBER
    } else {
        HUD_EMERALD
    };
    bar(
        1.0,
        t("flightsim.hud.battery"),
        tel.soc,
        format!(
            "{:.0}% · {:.1}V · {:.0}W",
            tel.soc * 100.0,
            tel.voltage,
            tel.power
        ),
        soc_col,
    );

    // --- Bottom right: control surface deflections (winged) or stick inputs (multirotor)
    let rows = control_rows(sim);
    let cb = Rect::from_min_size(
        pos2(rect.right() - 10.0 - 216.0, rect.bottom() - 26.0 - 98.0),
        vec2(216.0, 98.0),
    );
    panel(p, cb, HUD_CYAN);
    text(
        p,
        pos2(cb.left() + 9.0, cb.top() + 8.0),
        Align2::LEFT_TOP,
        if sim.params.wing.is_some() {
            t("flightsim.hud.surfaces")
        } else {
            t("flightsim.hud.sticks")
        },
        font::CAPTION,
        HUD_MUTED,
    );
    for (i, (label, frac, value)) in rows.iter().enumerate() {
        let y = cb.top() + 27.0 + i as f32 * 23.0;
        text(
            p,
            pos2(cb.left() + 9.0, y),
            Align2::LEFT_TOP,
            label,
            font::CAPTION,
            HUD_TEXT,
        );
        mono(
            p,
            pos2(cb.right() - 9.0, y),
            Align2::RIGHT_TOP,
            value,
            font::CAPTION,
            HUD_CYAN,
        );
        let r = Rect::from_min_size(
            pos2(cb.left() + 9.0, y + 14.0),
            vec2(cb.width() - 18.0, 5.0),
        );
        p.rect_filled(r, 2.5, hud_track());
        let cx = r.center().x;
        let f = frac.clamp(-1.0, 1.0) as f32;
        let end = cx + f * r.width() * 0.5;
        let fill = Rect::from_x_y_ranges(cx.min(end)..=cx.max(end), r.y_range());
        p.rect_filled(fill, 2.5, HUD_CYAN);
        p.line_segment(
            [pos2(cx, r.top() - 2.0), pos2(cx, r.bottom() + 2.0)],
            Stroke::new(1.0, HUD_MUTED),
        );
    }

    // --- Crash banner
    if let (label, true) = status_label(sim) {
        let msg = format!("{}  —  {}", label, t("flightsim.hud.reset_hint"));
        let g = p.layout_no_wrap(msg, FontId::monospace(font::SUBHEAD), HUD_RED);
        let r =
            Rect::from_center_size(rect.center() - vec2(0.0, 40.0), g.size() + vec2(32.0, 18.0));
        p.rect_filled(r, 10.0, hud_bg());
        p.rect_stroke(r, 10.0, Stroke::new(2.0, HUD_RED), StrokeKind::Inside);
        p.galley(r.min + vec2(16.0, 9.0), g, HUD_RED);
    }

    // --- Disclaimer
    text(
        p,
        pos2(rect.right() - 8.0, rect.bottom() - 6.0),
        Align2::RIGHT_BOTTOM,
        t("flightsim.disclaimer_short"),
        font::CAPTION,
        HUD_MUTED,
    );
}

/// Replay panel under the top bar: logged values next to the model's, one row each
/// (label, log, model).
pub fn paint_replay(
    p: &Painter,
    rect: Rect,
    rows: &[(&'static str, String, String)],
    _tk: &Tokens,
) {
    let s = font::CAPTION;
    let row_h = s + 5.0;
    let w = 256.0_f32.min(rect.width() - 20.0).max(120.0);
    let h = 28.0 + row_h * (rows.len() as f32 + 1.0);
    let r = Rect::from_min_size(
        pos2(rect.center().x - w * 0.5, rect.top() + 40.0),
        vec2(w, h),
    );
    panel(p, r, HUD_CYAN);
    text(
        p,
        pos2(r.left() + 9.0, r.top() + 7.0),
        Align2::LEFT_TOP,
        t("flightsim.replay.hud_title"),
        s,
        HUD_TEXT,
    );
    let (c1, c2) = (r.left() + w * 0.62, r.right() - 9.0);
    let mut y = r.top() + 25.0;
    text(
        p,
        pos2(c1, y),
        Align2::RIGHT_TOP,
        t("flightsim.replay.hud_log"),
        s,
        HUD_MUTED,
    );
    text(
        p,
        pos2(c2, y),
        Align2::RIGHT_TOP,
        t("flightsim.replay.hud_model"),
        s,
        HUD_MUTED,
    );
    for (k, log, model) in rows {
        y += row_h;
        text(
            p,
            pos2(r.left() + 9.0, y),
            Align2::LEFT_TOP,
            k,
            s,
            HUD_MUTED,
        );
        mono(p, pos2(c1, y), Align2::RIGHT_TOP, log, s, HUD_CYAN);
        mono(p, pos2(c2, y), Align2::RIGHT_TOP, model, s, HUD_TEXT);
    }
}

/// Direction the wind blows FROM [deg, 0..360, clockwise from north] for a NED air velocity.
pub fn wind_from_deg(w: crate::sim::math::V3) -> f64 {
    (-w.y).atan2(-w.x).to_degrees().rem_euclid(360.0)
}

/// Screen angle [rad, 0 = up, clockwise] of the direction the air moves TO, relative to the
/// aircraft nose (so a headwind arrow points down, towards the pilot).
pub fn wind_arrow_angle(w: crate::sim::math::V3, heading: f64) -> f32 {
    (w.y.atan2(w.x) - heading) as f32
}

/// Top-right panel: pressure, temperature, density and density altitude at the aircraft.
fn paint_atmosphere(p: &Painter, rect: Rect, sim: &Sim) {
    let tel = &sim.telemetry;
    let w = 200.0;
    let r = Rect::from_min_size(
        pos2(rect.right() - 10.0 - w, rect.top() + 40.0),
        vec2(w, 100.0),
    );
    panel(p, r, HUD_EMERALD);
    text(
        p,
        pos2(r.left() + 9.0, r.top() + 7.0),
        Align2::LEFT_TOP,
        t("flightsim.hud.atmosphere"),
        font::CAPTION,
        HUD_MUTED,
    );
    let rows = [
        (
            t("flightsim.hud.pressure"),
            format!("{:.0} hPa", tel.pressure / 100.0),
        ),
        (
            t("flightsim.hud.temperature"),
            format!("{:.1} °C", tel.temperature - 273.15),
        ),
        (t("flightsim.hud.density"), format!("{:.3} kg/m³", tel.rho)),
        (
            t("flightsim.hud.density_alt"),
            format!("{:.0} m", tel.density_altitude),
        ),
    ];
    for (i, (k, v)) in rows.iter().enumerate() {
        let y = r.top() + 25.0 + i as f32 * 18.0;
        text(
            p,
            pos2(r.left() + 9.0, y),
            Align2::LEFT_TOP,
            k,
            font::CAPTION,
            HUD_MUTED,
        );
        mono(
            p,
            pos2(r.right() - 9.0, y),
            Align2::RIGHT_TOP,
            v,
            font::CAPTION,
            HUD_TEXT,
        );
    }
}

/// Top-left panel: wind arrow relative to the nose, direction, speed and gust flag.
fn paint_wind(p: &Painter, rect: Rect, sim: &Sim) {
    let tel = &sim.telemetry;
    let r = Rect::from_min_size(
        pos2(rect.left() + 10.0, rect.top() + 40.0),
        vec2(182.0, 76.0),
    );
    let gust = tel.gust;
    panel(p, r, if gust { HUD_AMBER } else { HUD_CYAN });
    let c = pos2(r.left() + 36.0, r.center().y + 1.0);
    let rad = 25.0;
    p.circle_stroke(c, rad, Stroke::new(1.0, hud_border()));
    // Nose marker (the aircraft flies "up" on this dial).
    p.line_segment(
        [c - vec2(0.0, rad), c - vec2(0.0, rad - 6.0)],
        Stroke::new(2.0, HUD_CYAN),
    );
    let w = tel.wind;
    let speed = w.x.hypot(w.y);
    let col = if gust { HUD_AMBER } else { HUD_CYAN };
    if speed > 0.2 {
        let a = wind_arrow_angle(w, tel.heading);
        let dir = vec2(a.sin(), -a.cos());
        let len = rad * (0.45 + 0.5 * (speed / 10.0).min(1.0) as f32);
        let tail = c - dir * len;
        let head = c + dir * len;
        p.line_segment([tail, head], Stroke::new(2.5, col));
        let side = vec2(-dir.y, dir.x);
        p.add(egui::Shape::convex_polygon(
            vec![
                head + dir * 2.0,
                head - dir * 8.0 + side * 5.0,
                head - dir * 8.0 - side * 5.0,
            ],
            col,
            Stroke::NONE,
        ));
    }
    let x = r.left() + 70.0;
    text(
        p,
        pos2(x, r.top() + 8.0),
        Align2::LEFT_TOP,
        t("flightsim.hud.wind"),
        font::CAPTION,
        HUD_MUTED,
    );
    let line = if speed > 0.2 {
        tf(
            "flightsim.hud.wind_from_fmt",
            &[format!("{:.0}", wind_from_deg(w)), format!("{speed:.1}")],
        )
    } else {
        t("flightsim.hud.calm").to_string()
    };
    mono(
        p,
        pos2(x, r.top() + 26.0),
        Align2::LEFT_TOP,
        line,
        font::CAPTION,
        HUD_TEXT,
    );
    if gust {
        text(
            p,
            pos2(x, r.top() + 46.0),
            Align2::LEFT_TOP,
            t("flightsim.hud.gust"),
            font::CAPTION,
            HUD_AMBER,
        );
    } else if w.z.abs() > 0.3 {
        mono(
            p,
            pos2(x, r.top() + 46.0),
            Align2::LEFT_TOP,
            format!("{:+.1} m/s ↕", -w.z),
            font::CAPTION,
            HUD_MUTED,
        );
    }
}

#[cfg(test)]
mod wind_tests {
    use super::*;
    use crate::sim::math::V3;

    #[test]
    fn wind_direction_and_arrow_follow_the_convention() {
        // Westerly wind (from 270 deg) blows east (+y in NED).
        let w = V3::new(0.0, 5.0, 0.0);
        assert!((wind_from_deg(w) - 270.0).abs() < 1e-9);
        // Flying north, the air moves to the right on screen (+90 deg).
        assert!((wind_arrow_angle(w, 0.0) - std::f32::consts::FRAC_PI_2).abs() < 1e-6);
        // Flying east, a westerly is a tailwind (arrow up, angle 0).
        assert!(wind_arrow_angle(w, std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        // Northerly wind (blowing south) against a north heading: arrow down (pi).
        let n = V3::new(-4.0, 0.0, 0.0);
        assert!((wind_from_deg(n) - 0.0).abs() < 1e-9 || (wind_from_deg(n) - 360.0).abs() < 1e-9);
        assert!((wind_arrow_angle(n, 0.0).abs() - std::f32::consts::PI).abs() < 1e-6);
    }
}

#[cfg(test)]
mod control_rows_tests {
    use super::control_rows;

    #[test]
    fn winged_rows_show_percent_and_degrees() {
        let p = crate::project::Project::from_json(crate::project::EX_FIXED_WING).unwrap();
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        let mut sim = crate::sim::sim_for_project(&p, &m, crate::sim::StartPosition::Air);
        sim.surfaces.elevator = 0.5;
        sim.surfaces.aileron = -1.0;
        sim.surfaces.rudder = f64::NAN;
        let r = control_rows(&sim);
        assert!((r[0].1 - 0.5).abs() < 1e-12);
        assert!(r[0].2.contains("+50 %"), "{}", r[0].2);
        assert!(r[0].2.contains("°"));
        assert!(r[1].2.contains("-100 %"), "{}", r[1].2);
        assert_eq!(r[2].1, 0.0);
    }

    #[test]
    fn multirotor_rows_show_stick_inputs() {
        let p = crate::project::Project::default();
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        let mut sim = crate::sim::sim_for_project(&p, &m, crate::sim::StartPosition::Air);
        if sim.params.wing.is_some() {
            return;
        }
        sim.input.roll = 0.25;
        let r = control_rows(&sim);
        assert!(r[1].2.contains("+25 %"), "{}", r[1].2);
    }
}
