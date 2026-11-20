// SPDX-License-Identifier: AGPL-3.0-or-later
//! Fixed-wing point performance from the drag polar and the propeller model: takeoff ground
//! roll, climb rate, glide and turn. Model estimates, not flight-test data.
//!
//! Assumptions:
//!
//! * Drag: the project's parabolic polar `CD = CD0 + k CL^2` (the same `performance::at_speed`
//!   the Endurance tab uses), at the density of the evaluated model.
//! * Thrust: the motor / propeller / battery model of this module at full throttle and the
//!   pack's nominal (open-circuit) voltage.
//! * Takeoff ground roll (Raymer, *Aircraft Design*, ch. 17): from rest to the lift-off speed
//!   `1.1 V_stall` with `m dV/dt = T(V) - D - mu (W - L)`; the wing works at the ground-attitude
//!   lift coefficient (the wing incidence is set for the design cruise CL at zero body angle,
//!   so that is the ground CL). Rotation and the airborne segment are not included.
//! * Climb: steady, small climb angle, `RC = (T(V) - D(V)) V / W` at full throttle.
//! * Glide: power off, `L/D_max = 1 / (2 sqrt(CD0 k))` at `V_md`, minimum sink at
//!   `V_md / 3^(1/4)`.
//! * Turn: level coordinated turn at bank `phi`: `omega = g tan(phi) / V`, `R = V^2 / (g tan phi)`.

use super::model::PropUnit;
use crate::calc::Model;
use crate::calc::atmosphere::G;
use crate::calc::performance::{self, PerfIn};
use crate::project::Project;

/// Lift-off speed as a multiple of the 1 g stall speed (Raymer, ch. 17).
pub const V_LOF_FACTOR: f64 = 1.1;
/// Integration steps of the ground roll (in speed).
const ROLL_STEPS: usize = 120;

/// Fixed-wing point performance of one design (see the module notes).
#[derive(Clone, Copy, Debug, Default)]
pub struct FwPerf {
    /// Power-off 1 g stall speed [m/s] (the calculation's value).
    pub v_stall: f64,
    /// Lift-off speed [m/s].
    pub v_lof: f64,
    /// Ground roll to lift-off [m] and its duration [s]; `None` if thrust is too low.
    pub ground_roll_m: Option<f64>,
    pub ground_roll_s: Option<f64>,
    /// Speed for the best rate of climb [m/s] and that rate [m/s].
    pub v_y: f64,
    pub roc_max: f64,
    /// Best glide ratio, its speed [m/s] and the sink rate there [m/s].
    pub ld_max: f64,
    pub v_md: f64,
    pub sink_md: f64,
    /// Minimum sink speed [m/s] and rate [m/s].
    pub v_min_sink: f64,
    pub sink_min: f64,
}

/// Full-throttle thrust of the whole group at airspeed `v` [N].
pub fn full_thrust(unit: &PropUnit, v: f64) -> f64 {
    unit.n_motors.max(1) as f64 * unit.operating_point(1.0, v).thrust_n
}

/// Level-flight drag [N] at airspeed `v` from the project polar (`perf.rho` is the density).
pub fn drag(perf: &PerfIn, v: f64) -> f64 {
    perf.w / performance::at_speed(v, perf).ld
}

/// Steady rate of climb [m/s] at airspeed `v` with full throttle.
pub fn climb_rate(perf: &PerfIn, unit: &PropUnit, v: f64) -> f64 {
    (full_thrust(unit, v) - drag(perf, v)) * v / perf.w.max(1e-9)
}

/// Power-off sink rate [m/s] at airspeed `v` (1 g, small glide angle).
pub fn sink_rate(perf: &PerfIn, v: f64) -> f64 {
    v / performance::at_speed(v, perf).ld
}

/// The project polar and weight at another air density (field elevation, hot or cold day).
pub fn perf_at_density(m: &Model, rho: f64) -> PerfIn {
    let mut perf = m.perf_in.clone();
    if rho.is_finite() && rho > 0.05 {
        perf.rho = rho;
    }
    perf
}

/// The 1 g stall speed of the design at density `rho` (`V_s ~ 1 / sqrt(rho)`).
pub fn stall_speed_at(m: &Model, rho: f64) -> f64 {
    m.aero.v_stall * (m.perf_in.rho / rho.max(0.05)).sqrt()
}

/// Turn rate [rad/s] and radius [m] of a level coordinated turn at bank `bank` [rad].
pub fn turn(v: f64, bank: f64) -> (f64, f64) {
    let tb = bank.tan();
    (G * tb / v.max(1e-9), v * v / (G * tb).max(1e-9))
}

/// Lift coefficient at the design cruise point, which is also the ground-attitude lift
/// coefficient (see the module notes).
pub fn ground_cl(p: &Project, m: &Model) -> f64 {
    let q = 0.5 * m.atmo.rho * p.v_cr * p.v_cr;
    (m.weight.w / (q * p.s).max(1e-9)).min(0.9 * m.aero.cl_max)
}

/// Ground roll from rest to `v_lof` [m/s]: `(distance [m], time [s])`, `None` if the net
/// force is not positive on the whole run.
#[allow(clippy::too_many_arguments)]
pub fn ground_roll(
    unit: &PropUnit,
    mass: f64,
    s: f64,
    rho: f64,
    cd0: f64,
    k: f64,
    cl_ground: f64,
    mu: f64,
    v_lof: f64,
) -> Option<(f64, f64)> {
    if !(mass > 0.0 && s > 0.0 && rho > 0.0 && v_lof > 0.0) {
        return None;
    }
    let w = mass * G;
    let accel = |v: f64| {
        let q = 0.5 * rho * v * v * s;
        let lift = q * cl_ground;
        let drag = q * (cd0 + k * cl_ground * cl_ground);
        (full_thrust(unit, v) - drag - mu * (w - lift).max(0.0)) / mass
    };
    let dv = v_lof / ROLL_STEPS as f64;
    let (mut dist, mut time) = (0.0, 0.0);
    for i in 0..ROLL_STEPS {
        let v = (i as f64 + 0.5) * dv;
        let a = accel(v);
        if !(a.is_finite() && a > 1e-6) {
            return None;
        }
        dist += v * dv / a;
        time += dv / a;
    }
    Some((dist, time))
}

/// Point performance of a fixed wing on the forward propeller `unit` (see the module notes).
/// `perf` is the polar at the flight density (see [`perf_at_density`]), `v_stall` the stall
/// speed there, `mu` the rolling-resistance coefficient of the runway surface and `cl_ground`
/// the ground-attitude lift coefficient (normally [`ground_cl`] of the design model).
pub fn fixed_wing(perf: &PerfIn, v_stall: f64, unit: &PropUnit, mu: f64, cl_ground: f64) -> FwPerf {
    let rho = perf.rho;
    let (cd0, k) = (perf.cd0, perf.k);
    let ws = perf.ws;
    let mass = perf.w / G;
    let v_lof = V_LOF_FACTOR * v_stall;
    let roll = ground_roll(unit, mass, perf.w / ws, rho, cd0, k, cl_ground, mu, v_lof);

    let ld_max = 1.0 / (2.0 * (cd0 * k).sqrt());
    let v_md = (2.0 * ws / rho).sqrt() * (k / cd0).powf(0.25);
    let v_min_sink = v_md / 3.0_f64.powf(0.25);
    let ld_mp = 0.75_f64.sqrt() * ld_max;

    // Best climb: scan from 1.2 V_stall upward (0.25 m/s steps) until the climb rate is gone.
    let (mut v_y, mut roc_max) = (0.0, f64::MIN);
    let mut v = 1.2 * v_stall;
    while v < 4.0 * v_stall.max(5.0) {
        let rc = climb_rate(perf, unit, v);
        if rc > roc_max {
            roc_max = rc;
            v_y = v;
        }
        v += 0.25;
    }

    FwPerf {
        v_stall,
        v_lof,
        ground_roll_m: roll.map(|r| r.0),
        ground_roll_s: roll.map(|r| r.1),
        v_y,
        roc_max,
        ld_max,
        v_md,
        sink_md: v_md / ld_max,
        v_min_sink,
        sink_min: v_min_sink / ld_mp,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::physics::constants::ROLLING_MU_PAVED;
    use crate::project::load_example;

    #[test]
    fn fixed_wing_example_point_performance_is_plausible() {
        let p = load_example("fixed_wing_2kg_1600mm.json").unwrap();
        let m = evaluate(&p, &Library::embedded());
        let setup = super::super::setup::build(&p, &m, &[Default::default(); 2]);
        let unit = setup.forward.as_ref().unwrap();
        let perf = fixed_wing(
            &m.perf_in,
            m.aero.v_stall,
            unit,
            ROLLING_MU_PAVED,
            ground_cl(&p, &m),
        );
        let roll = perf.ground_roll_m.expect("enough thrust for takeoff");
        // A 2 kg trainer with T/W ~0.5 rolls a few tens of metres on asphalt.
        assert!((8.0..80.0).contains(&roll), "ground roll {roll} m");
        assert!(perf.roc_max > 1.0 && perf.roc_max < 15.0, "{perf:?}");
        assert!(perf.v_y > perf.v_stall);
        assert!(perf.ld_max > 6.0 && perf.ld_max < 25.0, "{perf:?}");
        assert!(perf.sink_min < perf.sink_md);
        // Glide and sink agree with the shared polar.
        assert!(
            (sink_rate(&m.perf_in, perf.v_md) - perf.sink_md).abs() < 1e-6 * perf.sink_md.max(1.0)
        );
        let (w, r) = turn(15.0, 30f64.to_radians());
        assert!((w * r - 15.0).abs() < 1e-9);
    }

    #[test]
    fn same_hardware_at_altitude_has_less_thrust_and_climb() {
        let p0 = load_example("fixed_wing_2kg_1600mm.json").unwrap();
        let lib = Library::embedded();
        let m0 = evaluate(&p0, &lib);
        let mut p3 = p0.clone();
        p3.h = 3000.0;
        let m3 = evaluate(&p3, &lib);
        let s0 = super::super::setup::build(&p0, &m0, &[Default::default(); 2]);
        let s3 = s0.at_density(m3.atmo.rho);
        let (u0, u3) = (s0.forward.unwrap(), s3.forward.unwrap());
        let t0 = full_thrust(&u0, 0.0);
        let t3 = full_thrust(&u3, 0.0);
        // Static thrust falls with density, but less than density alone because the lighter
        // load lets the motor spin faster.
        let ratio = t3 / t0;
        let sigma = m3.atmo.rho / m0.atmo.rho;
        assert!(
            ratio < 0.95 && ratio > sigma,
            "thrust ratio {ratio}, sigma {sigma}"
        );
        let cl = ground_cl(&p0, &m0);
        let f0 = fixed_wing(&m0.perf_in, m0.aero.v_stall, &u0, ROLLING_MU_PAVED, cl);
        let f3 = fixed_wing(&m3.perf_in, m3.aero.v_stall, &u3, ROLLING_MU_PAVED, cl);
        assert!(f3.roc_max < f0.roc_max, "{} vs {}", f3.roc_max, f0.roc_max);
        assert!(f3.ground_roll_m.unwrap() > 1.2 * f0.ground_roll_m.unwrap());
        assert!(f3.v_stall > 1.1 * f0.v_stall);
        // The density-scaled design model agrees with a full re-evaluation at 3000 m (up to
        // the Reynolds-number dependence of the polar, which the re-evaluation also changes).
        let rho3 = m3.atmo.rho;
        assert!((stall_speed_at(&m0, rho3) / m3.aero.v_stall - 1.0).abs() < 1e-6);
        let perf3 = perf_at_density(&m0, rho3);
        let g = fixed_wing(&perf3, stall_speed_at(&m0, rho3), &u3, ROLLING_MU_PAVED, cl);
        assert!(
            (g.roc_max / f3.roc_max - 1.0).abs() < 0.03,
            "{} vs {}",
            g.roc_max,
            f3.roc_max
        );
    }
}
