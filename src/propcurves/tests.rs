// SPDX-License-Identifier: AGPL-3.0-or-later
//! Headless tests of the propulsion curve model.

use super::*;
use crate::calc::{Library, Model, evaluate};
use crate::project::{DroneType, Project, load_example};

const EXAMPLES: [&str; 6] = [
    "fixed_wing_2kg_1600mm.json",
    "flying_wing_1200mm.json",
    "hexa_550_x.json",
    "quad_250_x.json",
    "quad_275_x.json",
    "vtol_quadplane.json",
];

/// Every example project plus the default project of every vehicle type.
fn samples() -> Vec<(String, Project, Model)> {
    let lib = Library::embedded();
    let mut v = Vec::new();
    for f in EXAMPLES {
        let p = load_example(f).unwrap_or_else(|e| panic!("{f}: {e}"));
        let m = evaluate(&p, &lib);
        v.push((f.to_string(), p, m));
    }
    for dt in DroneType::ALL {
        let mut p = Project::default();
        p.set_drone_type(dt);
        let m = evaluate(&p, &lib);
        v.push((format!("default {dt:?}"), p, m));
    }
    v
}

fn units(s: &Setup) -> Vec<(&'static str, &PropUnit)> {
    let mut v = Vec::new();
    if let Some(u) = s.lift.as_ref() {
        v.push(("lift", u));
    }
    if let Some(u) = s.forward.as_ref() {
        v.push(("forward", u));
    }
    v
}

fn airspeeds(p: &Project, g: &str) -> Vec<f64> {
    let cruise = if g == "lift" { p.mr_v_cruise } else { p.v_cr };
    vec![0.0, 0.5 * cruise, cruise]
}

fn setup_for(p: &Project, m: &Model) -> Setup {
    build(p, m, &[Overrides::default(); 2])
}

#[test]
fn every_vehicle_type_has_a_model() {
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        assert_eq!(s.lift.is_some(), p.drone_type.is_multirotor(), "{name}");
        assert_eq!(s.forward.is_some(), p.drone_type.is_fixed_wing(), "{name}");
    }
}

#[test]
fn thrust_and_current_rise_with_throttle() {
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        for (g, u) in units(&s) {
            for v in airspeeds(&p, g) {
                let c = sweep(u, v);
                assert_eq!(c.points.len(), N_STEPS);
                for w in c.points.windows(2) {
                    assert!(
                        w[1].op.thrust_n >= w[0].op.thrust_n - 1e-9,
                        "{name} {g} v={v}: thrust fell {} -> {}",
                        w[0].op.thrust_n,
                        w[1].op.thrust_n
                    );
                    assert!(
                        w[1].op.i_bat_a >= w[0].op.i_bat_a - 1e-9,
                        "{name} {g} v={v}: current fell"
                    );
                    assert!(w[1].op.rpm >= w[0].op.rpm - 1e-6, "{name} {g}: rpm fell");
                }
            }
        }
    }
}

#[test]
fn zero_throttle_gives_zero_thrust_and_current() {
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        for (g, u) in units(&s) {
            for v in airspeeds(&p, g) {
                let c = sweep(u, v);
                let z = &c.points[0];
                assert_eq!(z.op.thrust_n, 0.0, "{name} {g}");
                assert_eq!(z.op.i_bat_a, 0.0, "{name} {g}");
                assert_eq!(z.op.p_elec_w, 0.0, "{name} {g}");
                assert_eq!(z.efficiency_gf_per_w, 0.0, "{name} {g}");
            }
        }
    }
}

#[test]
fn electrical_power_is_voltage_times_current_and_balances() {
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        for (g, u) in units(&s) {
            for v in airspeeds(&p, g) {
                for pt in sweep(u, v).points {
                    let o = pt.op;
                    assert!(
                        (o.p_elec_w - o.v_bus * o.i_bat_a).abs() <= 1e-9 * (1.0 + o.p_elec_w),
                        "{name} {g}: P != V*I"
                    );
                    // Energy balance: ESC output = shaft + motor losses.
                    let p_motor_in = o.throttle * o.v_bus * o.i_motor_a;
                    let rhs = o.p_shaft_w + o.p_loss_w;
                    assert!(
                        (p_motor_in - rhs).abs() <= 1e-3 * (1.0 + p_motor_in),
                        "{name} {g} d={}: {p_motor_in} vs {rhs}",
                        o.throttle
                    );
                    // The pack sags but never exceeds its open-circuit voltage.
                    assert!(o.v_bus <= u.pack.v_oc + 1e-9 && o.v_bus > 0.0);
                }
            }
        }
    }
}

#[test]
fn static_efficiency_peaks_below_full_throttle() {
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        for (g, u) in units(&s) {
            let c = sweep(u, 0.0);
            let i = c.peak_efficiency_index();
            assert!(
                i > 0 && i < N_STEPS - 1,
                "{name} {g}: efficiency peak at index {i}"
            );
        }
    }
}

#[test]
fn derived_motor_reaches_design_thrust_at_full_throttle() {
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        if let Some(u) = s.lift.as_ref() {
            let target = if p.mr_t_max_motor > 0.0 {
                p.mr_t_max_motor
            } else {
                2.0 * m.mr.t_hover_motor
            };
            let t = u.operating_point(1.0, 0.0).thrust_n;
            assert!(
                (t / target - 1.0).abs() < 0.03,
                "{name} lift {t} vs {target}"
            );
        }
        if let Some(u) = s.forward.as_ref() {
            // The forward motor is wound for the larger of the static design thrust and the
            // cruise pitch speed (`FW_MIN_PITCH_SPEED_RATIO`), so its static thrust may exceed
            // the design value but never falls short of it.
            let t = u.operating_point(1.0, 0.0).thrust_n;
            let cruise = setup::fw_cruise_sized_static_thrust(&p, &m).unwrap_or(0.0);
            let target = m.prop.t_static.max(cruise);
            assert!(
                (t / target - 1.0).abs() < 0.03,
                "{name} forward {t} vs {}",
                target
            );
        }
    }
}

/// Documented tolerance between the curve-model hover time and the existing hover endurance:
/// the existing calculation uses constant motor and ESC efficiencies, the curve model lets the
/// motor efficiency vary with load and adds pack sag.
const HOVER_TOLERANCE: f64 = 0.25;

#[test]
fn hover_time_matches_existing_endurance() {
    let mut checked = 0;
    for (name, p, m) in samples() {
        if !p.drone_type.is_multirotor() {
            continue;
        }
        let s = setup_for(&p, &m);
        let f = flight_summary(&p, &m, &s);
        let h = &f.modes[0];
        assert_eq!(h.kind, ModeKind::Hover);
        if h.status != ModeStatus::Ok {
            // A project whose motors cannot lift it has no hover either way.
            assert!(
                m.mr.tw_ratio < 1.0,
                "{name}: hover unreachable at TW {}",
                m.mr.tw_ratio
            );
            continue;
        }
        let t = h.time_min.unwrap();
        let r = m.mr.hover_endurance_min;
        assert!(
            (t / r - 1.0).abs() < HOVER_TOLERANCE,
            "{name}: curve hover {t:.1} min vs existing {r:.1} min"
        );
        checked += 1;
    }
    assert!(checked >= 4, "only {checked} multirotor samples checked");
}

#[test]
fn temperature_rises_with_current_and_falls_with_airflow() {
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        for (g, u) in units(&s) {
            let c = sweep(u, 0.0);
            for w in c.points.windows(2) {
                assert!(
                    w[1].op.temp_c >= w[0].op.temp_c - 1e-9,
                    "{name} {g}: temperature fell with throttle"
                );
            }
            assert!(c.points[N_STEPS - 1].op.temp_c > c.points[1].op.temp_c);
            // Same motor, same throttle, more airflow: cooler winding.
            let still = u.operating_point(0.8, 0.0);
            let moving = u.operating_point(0.8, 15.0);
            assert!(
                moving.temp_c < still.temp_c,
                "{name} {g}: {} vs {}",
                moving.temp_c,
                still.temp_c
            );
        }
    }
}

#[test]
fn airflow_alone_lowers_temperature_at_equal_load() {
    // Same electrical loss, only the cooling differs: compare thermal resistance directly.
    let (_, p, m) = samples().into_iter().next().unwrap();
    let s = setup_for(&p, &m);
    let u = s.forward.as_ref().unwrap();
    let mut slow = u.clone();
    slow.motor.rth_still = 2.0 * u.motor.rth_still;
    let a = u.operating_point(0.6, 0.0);
    let b = slow.operating_point(0.6, 0.0);
    assert!(b.temp_c > a.temp_c);
}

#[test]
fn limits_are_flagged() {
    let (_, p, m) = samples().into_iter().next().unwrap();
    let mut ov = [Overrides::default(); 2];
    ov[1].motor_i_max_a = Some(5.0);
    ov[1].t_limit_c = Some(40.0);
    let s = build(&p, &m, &ov);
    let u = s.forward.as_ref().unwrap();
    let c = sweep(u, 0.0);
    let last = c.points.last().unwrap();
    assert!(last.flags.motor_current && last.flags.temperature);
    assert!(!c.points[0].flags.any());
    assert!(c.first_limit_throttle().is_some());
    // A tiny pack limit trips the battery flag.
    let mut u2 = u.clone();
    u2.pack.max_cont_a = 1.0;
    assert!(sweep(&u2, 0.0).points.last().unwrap().flags.battery);
}

#[test]
fn fixed_wing_has_no_hover_and_vtol_does() {
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        let f = flight_summary(&p, &m, &s);
        assert_eq!(f.modes.len(), 3, "{name}");
        let hover = &f.modes[0];
        match p.drone_type {
            DroneType::FixedWingConventional
            | DroneType::FixedWingVTail
            | DroneType::FlyingWing => {
                assert_eq!(hover.status, ModeStatus::NotApplicable, "{name}");
                assert!(hover.time_min.is_none(), "{name}: fake hover number");
            }
            _ => assert_ne!(hover.status, ModeStatus::NotApplicable, "{name}"),
        }
    }
}

#[test]
fn flight_modes_are_finite_and_plausible() {
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        let f = flight_summary(&p, &m, &s);
        for r in &f.modes {
            for x in [
                r.throttle,
                r.airspeed_ms,
                r.current_a,
                r.power_w,
                r.time_min,
                r.reference_time_min,
            ]
            .into_iter()
            .flatten()
            {
                assert!(x.is_finite() && x >= 0.0, "{name} {:?}: {x}", r.kind);
            }
            if r.status == ModeStatus::Ok {
                assert!(r.throttle.unwrap() <= 1.0 + 1e-9, "{name}");
            }
        }
        if let Some(v) = f.v_max_ms {
            assert!(v.is_finite() && v > 0.0, "{name}: v_max {v}");
        }
        let (h, a) = (&f.modes[0], &f.modes[1]);
        if p.drone_type == DroneType::Multirotor
            && h.status == ModeStatus::Ok
            && a.status == ModeStatus::Ok
        {
            assert!(a.power_w.unwrap() > h.power_w.unwrap(), "{name}");
        }
        // Aggressive flight burns more power than cruise or hover where both exist.
        let (a, c) = (&f.modes[1], &f.modes[2]);
        if a.status == ModeStatus::Ok && c.status == ModeStatus::Ok && p.drone_type.is_fixed_wing()
        {
            assert!(a.power_w.unwrap() > c.power_w.unwrap(), "{name}");
            assert!(
                a.airspeed_ms.unwrap() >= c.airspeed_ms.unwrap() - 1.0,
                "{name}"
            );
        }
    }
}

#[test]
fn fixed_wing_cruise_time_is_in_the_range_of_the_existing_estimate() {
    let (_, p, m) = samples().into_iter().next().unwrap();
    let s = setup_for(&p, &m);
    let c = &flight_summary(&p, &m, &s).modes[2];
    assert_eq!(c.status, ModeStatus::Ok);
    let t = c.time_min.unwrap();
    let r = c.reference_time_min.unwrap();
    // Existing estimate assumes a constant propeller efficiency; wide documented band.
    assert!(t > 0.4 * r && t < 2.5 * r, "{t} vs {r}");
}

#[test]
fn pack_resistance_shortens_hover_time() {
    let (_, p, m) = samples()
        .into_iter()
        .find(|(n, _, _)| n == "quad_275_x.json")
        .unwrap();
    let s = setup_for(&p, &m);
    let t0 = flight_summary(&p, &m, &s).modes[0].time_min.unwrap();
    let mut s2 = s.clone();
    s2.lift.as_mut().unwrap().pack.r_ohm *= 5.0;
    let t1 = flight_summary(&p, &m, &s2).modes[0].time_min.unwrap();
    assert!(
        t1 < t0,
        "more pack resistance must cost endurance: {t1} vs {t0}"
    );
}

#[test]
fn stalled_motor_loss_does_not_exceed_input_power() {
    let (_, p, m) = samples().into_iter().next().unwrap();
    let s = setup_for(&p, &m);
    let u = s.forward.as_ref().unwrap();
    let op = u.operating_point(1e-4, 0.0);
    assert!(op.rpm == 0.0, "throttle too small to spin the motor");
    assert!(
        op.p_loss_w <= op.p_elec_w + 1e-9,
        "{} vs {}",
        op.p_loss_w,
        op.p_elec_w
    );
}

#[test]
fn default_motor_is_not_flagged_at_full_throttle() {
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        for (g, u) in units(&s) {
            let last = sweep(u, 0.0).points.pop().unwrap();
            assert!(
                !last.flags.motor_current,
                "{name} {g}: motor current flagged"
            );
            assert!(!last.flags.esc_current, "{name} {g}: esc current flagged");
        }
    }
}

#[test]
fn level_speed_finds_the_high_speed_crossing_past_a_stall_side_shortfall() {
    let (_, p, m) = samples().into_iter().next().unwrap();
    let s = setup_for(&p, &m);
    let u = s.forward.as_ref().unwrap();
    // Drag too high at low speed (induced drag), small at higher speed.
    let drag = |v: f64| if v < 12.0 { 1.0e6 } else { 0.5 };
    let v = modes::level_speed(u, 1.0, &drag, 5.0).expect("reachable above the stall side");
    assert!(v > 12.0, "{v}");
    let never = |_: f64| 1.0e6;
    assert!(modes::level_speed(u, 1.0, &never, 5.0).is_none());
}

#[test]
fn multirotor_v_max_includes_rotor_inflow() {
    let (_, p, m) = samples()
        .into_iter()
        .find(|(n, _, _)| n == "quad_275_x.json")
        .unwrap();
    let s = setup_for(&p, &m);
    let lift = s.lift.as_ref().unwrap();
    let f_area = if p.mr_flat_plate_area > 0.0 {
        p.mr_flat_plate_area
    } else {
        0.01
    };
    let v = modes::multirotor_v_max(lift, m.mr.w, f_area).expect("can fly forward");
    // Static-thrust estimate (no inflow) is an upper bound.
    let t = lift.n_motors as f64 * lift.operating_point(1.0, 0.0).thrust_n;
    let d = (t * t - m.mr.w * m.mr.w).sqrt();
    let v_static = (2.0 * d / (lift.rho * f_area)).sqrt();
    assert!(v > 0.0 && v <= v_static + 1e-6, "{v} vs {v_static}");
}

#[test]
fn multirotor_that_cannot_hover_has_no_aggressive_mode() {
    let (_, p, m) = samples()
        .into_iter()
        .find(|(n, _, _)| n == "quad_275_x.json")
        .unwrap();
    let s = setup_for(&p, &m);
    let mut m2 = m.clone();
    m2.mr.t_hover_motor *= 100.0;
    let f = flight_summary(&p, &m2, &s);
    assert_eq!(f.modes[0].status, ModeStatus::Unreachable);
    assert_eq!(f.modes[1].status, ModeStatus::Unreachable);
}

#[test]
fn propeller_efficiency_peaks_below_the_ceiling_and_falls_off() {
    use super::model::{ETA_PROP_MAX, Propeller};
    let d = 0.254;
    let n = 100.0;
    for fm in [0.5, 0.65, 0.8] {
        let mut last_peak_j = 0.0;
        // Up to beyond the accepted pitch / diameter range (1.5).
        for j0 in [0.3, 0.45, 0.6, 0.8, 1.0, 1.5, 2.0] {
            let prop = Propeller::new(d, j0 * d, 2, fm);
            // Static coefficients are exactly the figure-of-merit values.
            assert!((prop.cp(0.0, n) - prop.cp0).abs() < 1e-12);
            assert!((prop.ct(0.0, n) - prop.ct0).abs() < 1e-12);
            let etas: Vec<(f64, f64)> = (0..=200)
                .map(|i| {
                    let x = i as f64 / 200.0;
                    let v = x * j0 * n * d;
                    (x, prop.efficiency(v, n))
                })
                .collect();
            let (x_pk, eta_pk) = etas
                .iter()
                .copied()
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .unwrap();
            assert!(eta_pk < ETA_PROP_MAX, "fm {fm} J0 {j0}: eta {eta_pk}");
            assert!(eta_pk > 0.3, "fm {fm} J0 {j0}: eta {eta_pk}");
            // The peak lies below the zero-thrust advance ratio and efficiency falls past it.
            assert!(
                x_pk > 0.4 && x_pk < 0.98,
                "fm {fm} J0 {j0}: peak at x {x_pk}"
            );
            assert!(etas[200].1 < 0.05, "fm {fm} J0 {j0}: no fall-off");
            // A higher pitch moves the peak to a higher advance ratio.
            assert!(x_pk * j0 > last_peak_j, "fm {fm} J0 {j0}");
            last_peak_j = x_pk * j0;
        }
    }
    // A typical 10x6 propeller with FM 0.65 peaks in the measured 0.6-0.8 band.
    let p = Propeller::new(d, 0.6 * d, 2, 0.65);
    let pk = (1..100)
        .map(|i| p.efficiency(i as f64 / 100.0 * 0.6 * n * d, n))
        .fold(0.0, f64::max);
    assert!(pk > 0.6 && pk < 0.8, "10x6 peak {pk}");
}

#[test]
fn forward_motor_spins_fast_enough_for_cruise() {
    use super::setup::FW_MIN_PITCH_SPEED_RATIO;
    for (name, p, m) in samples() {
        let s = setup_for(&p, &m);
        if let Some(u) = s.forward.as_ref() {
            let full = u.operating_point(1.0, 0.0);
            let pitch_speed = full.rpm / 60.0 * u.prop.pitch_m;
            assert!(
                pitch_speed >= 0.97 * FW_MIN_PITCH_SPEED_RATIO * p.v_cr,
                "{name}: static pitch speed {pitch_speed} vs cruise {}",
                p.v_cr
            );
        }
    }
}

#[test]
fn endurance_compare_explains_the_difference() {
    let lib = Library::embedded();
    let p = Project::default();
    let m = evaluate(&p, &lib);
    let c = endurance_compare(&p, &m).expect("fixed wing compare");
    assert_eq!(c.kind, ModeKind::Cruise);
    assert!((c.constant_eff_min - m.perf_cr.endurance_min()).abs() < 1e-9);
    let t = c.prop_model_min.expect("cruise reachable");
    let rel = (t - c.constant_eff_min) / c.constant_eff_min;
    assert!(rel.abs() < 0.25, "difference {:.1} %", rel * 100.0);
    // The constant-efficiency formula with the real propeller and motor efficiencies and the
    // pack sag reproduces the model time: those three effects are the whole difference.
    let (eta_p, eta_m, sag) = (
        c.eta_prop.unwrap(),
        c.eta_motor.unwrap(),
        c.sag_factor.unwrap(),
    );
    assert!(eta_p > 0.3 && eta_p < model::ETA_PROP_MAX);
    assert!(eta_m > 0.5 && eta_m < 1.0);
    assert!((1.0..1.1).contains(&sag));
    let p_aero = m.perf_cr.p_aero;
    let hotel = p.p_hotel.max(0.0);
    let p_const = p_aero / (p.eta_p_cr * p.eta_mot * p.eta_esc) + hotel;
    let p_real = sag * (p_aero / (eta_p * eta_m * p.eta_esc) + hotel);
    let explained = c.constant_eff_min * p_const / p_real;
    assert!(
        (explained - t).abs() / t < 0.01,
        "explained {explained:.2} min vs model {t:.2} min"
    );

    // Multirotor: hover, same propeller in both, so only motor and sag effects remain.
    let q = load_example("quad_250_x.json").unwrap();
    let mq = evaluate(&q, &lib);
    let c = endurance_compare(&q, &mq).expect("multirotor compare");
    assert_eq!(c.kind, ModeKind::Hover);
    assert!(c.eta_prop.is_none());
    let t = c.prop_model_min.expect("hover reachable");
    assert!(((t - c.constant_eff_min) / c.constant_eff_min).abs() < 0.25);
}

#[test]
fn multirotor_motor_and_esc_ratings_have_a_margin() {
    let lib = Library::embedded();
    for name in ["quad_250_x.json", "hexa_550_x.json"] {
        let p = load_example(name).unwrap();
        let m = evaluate(&p, &lib);
        let s = build(&p, &m, &[Overrides::default(); 2]);
        let u = s.lift.expect("lift unit");
        let full = u.operating_point(1.0, 0.0);
        assert!(
            u.motor.i_max_a > 1.05 * full.i_motor_a,
            "{name}: motor rating {:.2} A vs full throttle {:.2} A",
            u.motor.i_max_a,
            full.i_motor_a
        );
        assert!(u.esc.i_max_a > 1.05 * full.i_motor_a, "{name}: ESC rating");
    }
}

#[test]
fn coarse_pitch_lowers_static_efficiency() {
    let fine = model::Propeller::new(0.254, 0.6 * 0.254, 2, 0.65);
    let coarse = model::Propeller::new(0.254, 1.0 * 0.254, 2, 0.65);
    assert!((fine.cp0 - model::Propeller::new(0.254, 0.7 * 0.254, 2, 0.65).cp0).abs() < 1e-12);
    assert!(
        coarse.cp0 > 1.5 * fine.cp0,
        "{} vs {}",
        coarse.cp0,
        fine.cp0
    );
    // NaN inputs never propagate into the coefficients.
    let (ct, cp) = fine.coefficients(f64::NAN, 100.0);
    assert!(ct.is_finite() && cp.is_finite());
    let (ct, cp) = fine.coefficients(10.0, f64::NAN);
    assert!(ct.is_finite() && cp.is_finite());
    assert_eq!(fine.efficiency(f64::NAN, 100.0), 0.0);
}
