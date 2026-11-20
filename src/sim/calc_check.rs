// SPDX-License-Identifier: AGPL-3.0-or-later
//! Simulator versus calculation tabs, on the bundled example projects.
//!
//! Each test flies the simulator (headless, fixed 400 Hz step) through a standard manoeuvre
//! and compares the measured value with the design calculation at the same air density
//! ([`super::reference::calc_reference`]). The calculated operating points (throttle, power)
//! assume the pack's nominal voltage, so the simulated pack is set to the state of charge where
//! its open-circuit voltage is nominal ([`Sim::soc_nominal_voltage`]). Flight times are
//! measured over the whole discharge instead: the simulator flies the same condition at
//! several states of charge on its OCV curve and the time is integrated from the battery
//! current it draws ([`sim_endurance_min`]).
//!
//! Measurement methods:
//! * Climb and glide use the energy method: with the altitude held (stabilised mode, pitch
//!   stick centred) the specific excess power `d/dt (h + V^2 / 2g)` equals the steady climb
//!   rate at that speed (full throttle) or minus the sink rate (power off). This is the
//!   standard flight-test reduction (level accelerations / decelerations) and avoids a speed
//!   controller in the test.
//! * Stall: power-off level deceleration in manual mode with the elevator holding the height
//!   until the wing stalls; the stall speed is the lowest airspeed reached before the sink
//!   rate builds up.
use super::reference::{CalcReference, calc_reference};
use super::*;
use crate::calc::atmosphere::G;
use crate::calc::{Library, Model};
use crate::project::Project;

fn example(name: &str) -> (Project, Model) {
    let p = crate::project::load_example(name).unwrap();
    let m = crate::calc::evaluate(&p, &Library::embedded());
    (p, m)
}

fn fixed_wing() -> (Project, Model) {
    example("fixed_wing_2kg_1600mm.json")
}

fn quad() -> (Project, Model) {
    example("quad_250_x.json")
}

fn run(sim: &mut Sim, secs: f64) {
    for _ in 0..(secs / DT).round() as usize {
        sim.step();
    }
}

fn rel(a: f64, b: f64) -> f64 {
    a / b - 1.0
}

fn check(what: &str, sim: f64, calc: f64, tol: f64) {
    eprintln!(
        "{what:<34} sim {sim:>9.3}  calc {calc:>9.3}  diff {:+6.1} %  (tol {:.0} %)",
        rel(sim, calc) * 100.0,
        tol * 100.0
    );
    assert!(
        sim.is_finite() && calc.is_finite() && rel(sim, calc).abs() <= tol,
        "{what}: sim {sim} vs calc {calc} (tolerance {:.0} %)",
        tol * 100.0
    );
}

/// Airborne fixed-wing start at `field_elevation`, re-trimmed on a nominal-voltage pack.
fn fw_air(p: &Project, m: &Model, field_elevation: f64) -> Sim {
    let mut sim = sim_for_project(p, m, StartPosition::Air);
    sim.set_atmosphere(field_elevation, 0.0);
    sim.set_soc(sim.soc_nominal_voltage());
    sim
}

/// Flight-time tolerance: the simulator integrates the discharge over its own OCV curve and
/// sag at [`SOC_SAMPLES`] states of charge, the calculation over the same battery model in
/// closed form, so they agree closely (found within 0.5 %; the old nominal-voltage
/// comparison needed 10 %).
const TIME_TOL: f64 = 0.03;

/// States of charge sampled over the discharge by [`sim_endurance_min`].
const SOC_SAMPLES: usize = 4;

/// Flight time [min] from a full pack down to the depth of discharge, measured in the
/// simulator: a fresh copy of `start` is set to `SOC_SAMPLES` states of charge (midpoints of
/// equal charge slices), `measure` flies the condition and returns the mean battery current,
/// and `t = sum(Q dSoC / I)`. The open-circuit voltage curve, the sag and the operating point
/// at each state of charge are the simulator's own.
fn sim_endurance_min(start: &Sim, measure: impl Fn(&mut Sim) -> f64) -> f64 {
    let b = &start.params.battery;
    let dq = b.pack.capacity_ah * b.dod / SOC_SAMPLES as f64;
    let mut t_h = 0.0;
    for k in 0..SOC_SAMPLES {
        let soc = 1.0 - (k as f64 + 0.5) / SOC_SAMPLES as f64 * b.dod;
        let mut sim = start.clone();
        sim.set_soc(soc);
        t_h += dq / measure(&mut sim);
    }
    t_h * 60.0
}

/// Mean battery current [A] over `secs` after `settle` seconds with the current inputs.
fn mean_current(sim: &mut Sim, settle: f64, secs: f64) -> f64 {
    run(sim, settle);
    let n = (secs / DT) as usize;
    let mut i = 0.0;
    for _ in 0..n {
        sim.step();
        i += sim.telemetry.current;
    }
    i / n as f64
}

fn reference(p: &Project, m: &Model, sim: &Sim) -> CalcReference {
    calc_reference(p, m, sim.rho())
}

/// Specific excess power [m/s] measured over `secs` with the altitude held and `throttle`.
fn energy_rate(sim: &mut Sim, throttle: f64, settle: f64, secs: f64) -> (f64, f64) {
    sim.mode = ControlMode::Stabilized;
    sim.input = PilotInput {
        throttle,
        ..Default::default()
    };
    run(sim, settle);
    let e = |s: &Sim| s.telemetry.agl + s.telemetry.airspeed.powi(2) / (2.0 * G);
    let (e0, v0) = (e(sim), sim.telemetry.airspeed);
    run(sim, secs);
    let (e1, v1) = (e(sim), sim.telemetry.airspeed);
    ((e1 - e0) / secs, 0.5 * (v0 + v1))
}

#[test]
fn fixed_wing_cruise_power_and_endurance_match_calc() {
    let (p, m) = fixed_wing();
    let mut sim = fw_air(&p, &m, p.h);
    run(&mut sim, 10.0);
    let mut e = 0.0;
    let n = (10.0 / DT) as usize;
    for _ in 0..n {
        sim.step();
        e += sim.telemetry.power;
    }
    let power = e / n as f64;
    let r = reference(&p, &m, &sim);
    assert!((sim.telemetry.airspeed / p.v_cr - 1.0).abs() < 0.03);
    check(
        "FW cruise power vs prop model [W]",
        power,
        r.cruise_power_w.unwrap(),
        0.10,
    );
    // The Endurance tab's constant-efficiency estimate uses the project's propeller
    // efficiency input instead of the propeller model; it may differ by more.
    check(
        "FW cruise power vs Endurance tab [W]",
        power,
        r.cruise_power_const_w.unwrap(),
        0.20,
    );
    let t_sim = sim_endurance_min(&fw_air(&p, &m, p.h), |s| mean_current(s, 4.0, 3.0));
    check(
        "FW cruise endurance [min]",
        t_sim,
        r.cruise_time_min.unwrap(),
        TIME_TOL,
    );
}

#[test]
fn fixed_wing_climb_and_glide_match_calc() {
    let (p, m) = fixed_wing();
    let probe = fw_air(&p, &m, p.h);
    let r = reference(&p, &m, &probe);
    let fw = r.fw.unwrap();
    let perf = crate::propcurves::flight::perf_at_density(&m, probe.rho());
    let setup =
        crate::propcurves::setup::build(&p, &m, &[Default::default(); 2]).at_density(probe.rho());
    let unit = setup.forward.unwrap();

    // Climb: full throttle from trimmed flight at the best-climb speed.
    let mut sim = fw_air(&p, &m, p.h);
    sim.trim_level(fw.v_y);
    let (ps, v) = energy_rate(&mut sim, 1.0, 0.4, 1.2);
    let rc_calc = crate::propcurves::flight::climb_rate(&perf, &unit, v);
    check("FW climb rate at V_y [m/s]", ps, rc_calc, 0.15);

    // Glide: power off from trimmed flight at the best-glide speed.
    let mut sim = fw_air(&p, &m, p.h);
    sim.trim_level(fw.v_md);
    let (ps, v) = energy_rate(&mut sim, 0.0, 0.4, 1.2);
    let sink_calc = crate::propcurves::flight::sink_rate(&perf, v);
    check("FW sink rate at V_md [m/s]", -ps, sink_calc, 0.10);
    check("FW glide ratio at V_md [-]", v / -ps, v / sink_calc, 0.10);
    check("FW best glide ratio [-]", v / -ps, fw.ld_max, 0.10);
}

#[test]
fn fixed_wing_turn_matches_level_turn_kinematics() {
    let (p, m) = fixed_wing();
    let mut sim = fw_air(&p, &m, p.h);
    sim.mode = ControlMode::Stabilized;
    // Full roll stick: 45 deg bank command (the stabilised-mode limit), altitude held.
    sim.input.roll = 1.0;
    sim.input.throttle = 1.0;
    run(&mut sim, 6.0);
    let psi0 = sim.telemetry.heading;
    let h0 = sim.telemetry.agl;
    let secs = 2.0;
    let mut bank = 0.0;
    let mut v = 0.0;
    let n = (secs / DT) as usize;
    let mut last = psi0;
    let mut turned = 0.0;
    for _ in 0..n {
        sim.step();
        bank += sim.telemetry.roll;
        v += sim.telemetry.airspeed;
        let psi = sim.telemetry.heading;
        turned += crate::sim::math::wrap_pi(psi - last);
        last = psi;
    }
    let (bank, v) = (bank / n as f64, v / n as f64);
    let rate = turned / secs;
    let (rate_calc, _) = crate::propcurves::flight::turn(v, bank);
    assert!(
        (sim.telemetry.agl - h0).abs() < 3.0,
        "height not held in the turn"
    );
    check(
        "FW turn rate at measured bank [rad/s]",
        rate,
        rate_calc,
        0.05,
    );
}

#[test]
fn fixed_wing_stall_speed_matches_calc() {
    let (p, m) = fixed_wing();
    let mut sim = fw_air(&p, &m, p.h);
    let r = reference(&p, &m, &sim);
    let vs = r.fw.unwrap().v_stall;
    sim.mode = ControlMode::Manual;
    sim.input.throttle = 0.0;
    let trim = sim.trim_elevator;
    let (mut integ, mut v_min) = (0.0, f64::MAX);
    for _ in 0..(40.0 / DT) as usize {
        let t = sim.telemetry;
        // Hold the height with the elevator (PI on the vertical speed plus pitch damping).
        integ += -t.vz_up * DT;
        sim.input.pitch =
            (0.08 * (-t.vz_up) + 0.06 * integ - 0.15 * sim.state.w.y - trim * 0.0).clamp(-1.0, 1.0);
        sim.step();
        let t = sim.telemetry;
        if t.vz_up > -1.0 {
            v_min = v_min.min(t.airspeed);
        }
        if t.vz_up < -3.0 || t.stall > 0.5 {
            break;
        }
    }
    check("FW 1 g stall speed [m/s]", v_min, vs, 0.05);
}

#[test]
fn fixed_wing_takeoff_roll_matches_calc() {
    let (p, m) = fixed_wing();
    let mut sim = sim_for_project_with(
        &p,
        &m,
        StartPosition::Ground,
        TakeoffMode::Runway,
        EnvironmentKind::Runway,
    );
    sim.set_soc(sim.soc_nominal_voltage());
    let r = reference(&p, &m, &sim);
    let fw = r.fw.unwrap();
    sim.mode = ControlMode::Stabilized;
    sim.input.throttle = 1.0;
    for _ in 0..(30.0 / DT) as usize {
        // Rotate at the stall speed (lift-off then follows near 1.1 V_stall).
        sim.input.pitch = if sim.telemetry.airspeed >= fw.v_stall {
            0.5
        } else {
            0.0
        };
        sim.step();
        if sim.takeoff_roll.is_some() {
            break;
        }
    }
    let roll = sim.takeoff_roll.expect("no lift-off");
    let v_lof = sim.telemetry.airspeed;
    eprintln!(
        "FW lift-off at {:.2} m/s = {:.2} V_stall",
        v_lof,
        v_lof / fw.v_stall
    );
    assert!(!sim.is_crashed());
    assert!(v_lof < 1.25 * fw.v_stall && v_lof > 0.95 * fw.v_stall);
    // The calculation stops at 1.1 V_stall without the rotation; the simulated pilot
    // rotates at V_stall, so the two runs end at almost the same speed.
    check(
        "FW takeoff ground roll [m]",
        roll,
        fw.ground_roll_m.unwrap(),
        0.25,
    );
}

/// Airborne multirotor start at `field_elevation` (full pack, not yet flown).
fn hover_start(p: &Project, m: &Model, field_elevation: f64) -> Sim {
    let mut sim = sim_for_project(p, m, StartPosition::Air);
    sim.set_atmosphere(field_elevation, 0.0);
    sim
}

/// Steady hover of an airborne multirotor start on a nominal-voltage pack.
fn hover(p: &Project, m: &Model, field_elevation: f64) -> (Sim, f64, f64) {
    let mut sim = hover_start(p, m, field_elevation);
    sim.set_soc(sim.soc_nominal_voltage());
    run(&mut sim, 5.0);
    let n = (5.0 / DT) as usize;
    let (mut pw, mut duty) = (0.0, 0.0);
    for _ in 0..n {
        sim.step();
        pw += sim.telemetry.power;
        duty += sim.telemetry.duty_avg;
    }
    (sim, pw / n as f64, duty / n as f64)
}

#[test]
fn multirotor_hover_throttle_power_and_endurance_match_calc() {
    let (p, m) = quad();
    let (sim, power, duty) = hover(&p, &m, p.h);
    let r = reference(&p, &m, &sim);
    check(
        "MR hover throttle vs prop model [-]",
        duty,
        r.hover_throttle.unwrap(),
        0.10,
    );
    check(
        "MR hover power vs prop model [W]",
        power,
        r.hover_power_w.unwrap(),
        0.10,
    );
    check(
        "MR hover power vs Multirotor tab [W]",
        power,
        r.hover_power_const_w.unwrap(),
        0.10,
    );
    let start = hover_start(&p, &m, p.h);
    check(
        "MR hover endurance [min]",
        sim_endurance_min(&start, |s| mean_current(s, 4.0, 3.0)),
        r.hover_time_min.unwrap(),
        TIME_TOL,
    );
}

#[test]
fn multirotor_forward_flight_power_matches_calc() {
    let (p, m) = quad();
    let mut sim = sim_for_project(&p, &m, StartPosition::Air);
    sim.set_soc(sim.soc_nominal_voltage());
    sim.mode = ControlMode::Stabilized;
    sim.input.throttle = 0.5;
    let v_target = p.mr_v_cruise;
    let mut integ = 0.0;
    let mut acc = (0.0, 0.0);
    let n_avg = (5.0 / DT) as usize;
    let total = (25.0 / DT) as usize;
    for k in 0..total {
        // Speed hold with the pitch stick (stick forward = nose down = faster).
        let err = v_target - sim.telemetry.groundspeed;
        integ = (integ + err * DT).clamp(-20.0, 20.0);
        sim.input.pitch = (-(0.12 * err + 0.03 * integ) - 0.1).clamp(-1.0, 1.0);
        sim.step();
        if k >= total - n_avg {
            acc.0 += sim.telemetry.power;
            acc.1 += sim.telemetry.groundspeed;
        }
    }
    let (power, v) = (acc.0 / n_avg as f64, acc.1 / n_avg as f64);
    assert!((v / v_target - 1.0).abs() < 0.05, "speed {v} vs {v_target}");
    // The Multirotor tab's forward-flight model: Glauert induced power over the figure of
    // merit, a profile-power share and the parasite power of the flat-plate area.
    check(
        "MR forward-flight power vs Multirotor tab [W]",
        power,
        m.mr.p_total_cruise,
        0.15,
    );
}

#[test]
fn altitude_lowers_thrust_climb_and_flight_time_like_the_calc() {
    let (p, m) = fixed_wing();
    let mut rows = Vec::new();
    for fe in [0.0, 3000.0] {
        // Static thrust: on the runway with the brakes on, full throttle.
        let mut ground = sim_for_project_with(
            &p,
            &m,
            StartPosition::Ground,
            TakeoffMode::Runway,
            EnvironmentKind::Runway,
        );
        ground.set_atmosphere(fe, 0.0);
        ground.set_soc(ground.soc_nominal_voltage());
        ground.brakes = 1.0;
        ground.input.throttle = 1.0;
        run(&mut ground, 1.5);
        let thrust = ground.telemetry.thrust;
        let r = reference(&p, &m, &ground);
        check(
            &format!("FW static thrust at {fe:.0} m [N]"),
            thrust,
            r.static_thrust_n.unwrap(),
            0.05,
        );
        // Climb rate at the calc best-climb speed of this altitude.
        let fw = r.fw.unwrap();
        let mut sim = fw_air(&p, &m, fe);
        sim.trim_level(fw.v_y);
        let (rc, v) = energy_rate(&mut sim, 1.0, 0.4, 1.2);
        let perf = crate::propcurves::flight::perf_at_density(&m, sim.rho());
        let unit = crate::propcurves::setup::build(&p, &m, &[Default::default(); 2])
            .at_density(sim.rho())
            .forward
            .unwrap();
        let rc_calc = crate::propcurves::flight::climb_rate(&perf, &unit, v);
        check(
            &format!("FW climb rate at {fe:.0} m [m/s]"),
            rc,
            rc_calc,
            0.15,
        );
        // Flight time at the cruise speed.
        let t = sim_endurance_min(&fw_air(&p, &m, fe), |s| mean_current(s, 4.0, 3.0));
        check(
            &format!("FW cruise flight time at {fe:.0} m [min]"),
            t,
            r.cruise_time_min.unwrap(),
            TIME_TOL,
        );
        rows.push((ground.rho(), thrust, rc, t));
    }
    let (r0, r3) = (rows[0], rows[1]);
    let sigma = r3.0 / r0.0;
    eprintln!("density ratio 3000 m / 0 m = {sigma:.3}");
    assert!((sigma - 0.742).abs() < 0.01, "density ratio {sigma}");
    assert!(
        r3.1 < 0.95 * r0.1 && r3.1 > sigma * r0.1,
        "static thrust {r0:?} {r3:?}"
    );
    assert!(r3.2 < r0.2, "climb rate must fall with altitude");

    // Multirotor: hover at both altitudes. Hover power rises (induced power ~ 1/sqrt(rho)),
    // so the flight time falls.
    let (pq, mq) = quad();
    let mut times = Vec::new();
    for fe in [0.0, 3000.0] {
        let start = hover_start(&pq, &mq, fe);
        let r = reference(&pq, &mq, &start);
        let t = sim_endurance_min(&start, |s| mean_current(s, 4.0, 3.0));
        check(
            &format!("MR hover time at {fe:.0} m [min]"),
            t,
            r.hover_time_min.unwrap(),
            TIME_TOL,
        );
        times.push(t);
    }
    assert!(
        times[1] < times[0],
        "hover time must fall with altitude: {times:?}"
    );
    let expected = (1.0 / sigma).sqrt();
    let ratio = times[0] / times[1];
    eprintln!(
        "MR hover time ratio 0 m / 3000 m = {ratio:.3} (induced-power scaling {expected:.3})"
    );
}

#[test]
fn hot_day_lowers_density_and_raises_hover_power() {
    let (p, m) = quad();
    let mut sim = sim_for_project(&p, &m, StartPosition::Air);
    let rho_std = sim.rho();
    let t_std = sim.telemetry.density_altitude;
    sim.set_atmosphere(p.h, 25.0);
    assert!(sim.rho() < 0.93 * rho_std);
    assert!(sim.telemetry.density_altitude > t_std + 700.0);
    let alt = sim.params.field_elevation + sim.telemetry.agl;
    let t_isa = crate::calc::atmosphere::isa(alt).t;
    assert!((sim.telemetry.temperature - (t_isa + 25.0)).abs() < 0.05);
    let p_isa = crate::calc::atmosphere::isa(alt).p;
    assert!(
        (sim.telemetry.pressure / p_isa - 1.0).abs() < 1e-9,
        "same pressure on a hot day"
    );
    // Thinner air: the same hover needs more throttle and more power.
    let (std_sim, p_std, d_std) = hover(&p, &m, p.h);
    let mut hot = sim_for_project(&p, &m, StartPosition::Air);
    hot.set_atmosphere(p.h, 25.0);
    hot.set_soc(hot.soc_nominal_voltage());
    run(&mut hot, 10.0);
    assert_eq!(hot.status, FlightStatus::Airborne);
    assert!(
        hot.telemetry.duty_avg > d_std * 1.01,
        "{} vs {d_std}",
        hot.telemetry.duty_avg
    );
    assert!(
        hot.telemetry.power > p_std * 1.01,
        "{} vs {p_std}",
        hot.telemetry.power
    );
    assert_eq!(std_sim.status, FlightStatus::Airborne);
}
