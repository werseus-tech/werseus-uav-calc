// SPDX-License-Identifier: AGPL-3.0-or-later
//! Steady-state motor / propeller / battery operating-point model.
//!
//! Everything here is a **model estimate**, not bench-test data. The assumptions are:
//!
//! * Propeller: non-dimensional coefficients from momentum theory plus blade profile drag.
//!   Static thrust coefficient `CT0` is the same value (0.10) the multirotor hover-RPM estimate
//!   already uses; the static power coefficient follows from the project's figure of merit, so
//!   that `P_shaft(T) = T^1.5 / (sqrt(2 rho A) * FM)` holds at zero airspeed exactly as in the
//!   existing hover and static-thrust calculations. With advance ratio `J = V / (n D)` and
//!   `x = J / J0` (`J0 = pitch / D`, the zero-thrust advance ratio of an ideal screw, `x`
//!   clamped to `[0, 1]`):
//!   - blade lift gives `CT_L = CT0 (1 - x^2)`;
//!   - induced power (actuator disk, non-ideal factor [`INDUCED_KAPPA`]) is
//!     `CP_i = CT_L (J + kappa J_i)` with `J_i = -J/2 + sqrt(J^2/4 + 2 CT_L / pi)`;
//!   - profile power is `CP_p = (CP_d0 + CP_dl (1 - x)^2) S`, a constant drag part plus a part
//!     that shrinks with the blade angle of attack (`~ 1 - x`), times the section dynamic
//!     pressure factor `S = (1 + (J / (0.75 pi))^2)^1.5` at 75 % radius. The two parts share
//!     the static profile power `CP0 - kappa CP_i0` ([`PROFILE_MIN_SHARE`]);
//!   - the profile drag tilts with the helix angle and costs thrust. At 75 % radius the
//!     section drag `D_b` acts along the local flow, so its axial share is `D_b sin(phi)` with
//!     `tan(phi) = J / (0.75 pi)`, which in coefficient form is
//!     `CT = CT_L - CP_p J / ((0.75 pi)^2 + J^2)`.
//!   - a coarse pitch costs static efficiency: above a pitch / diameter of
//!     [`PITCH_STALL_J0`] the inner blade sections run at a high angle of attack (partly
//!     stalled) when the propeller turns without forward speed. The figure of merit is
//!     therefore reduced to `FM / (1 + PITCH_STALL_GAIN (J0 - PITCH_STALL_J0)^2)` (at most
//!     halved, [`PITCH_STALL_FLOOR`]), which raises
//!     the static power coefficient and, through the larger profile share, the forward-flight
//!     profile power too. With the default gain a 10x10 propeller keeps about 55 % of the
//!     figure of merit of a 10x7, in line with published static test data of thin electric
//!     propellers.
//!
//!   The efficiency `CT J / CP` therefore starts at zero, peaks below the zero-thrust advance
//!   ratio and falls back to zero at `x = 1`; a higher pitch moves the peak to a higher speed
//!   and, above [`PITCH_STALL_J0`], costs static efficiency. A smooth
//!   ceiling (`cp *= (1 + (eta / ETA_PROP_MAX)^8)^(1/8)`) keeps the efficiency of even very
//!   high pitch or very high figure-of-merit inputs below [`ETA_PROP_MAX`], the best measured
//!   values for small propellers.
//! * Motor: DC motor with torque constant `Kt = 60 / (2 pi KV)`, winding resistance `R` (rising
//!   with winding temperature, copper coefficient 0.00393 / K) and a constant no-load current
//!   `I0`. Iron loss is `I0 * E` (back-EMF times no-load current).
//! * ESC: ideal buck converter with a constant efficiency, so the battery current is
//!   `throttle * I_motor / eta_esc`.
//! * Battery: operating points are solved at the nominal pack voltage (the open-circuit voltage
//!   of the cell chemistry's OCV curve at its nominal state of charge) minus the sag over a
//!   constant pack resistance. Flight times integrate the whole discharge over the OCV curve
//!   ([`crate::physics::battery`], see `modes`). No Peukert effect.
//! * Thermal: single lumped node (the winding). Steady-state temperature
//!   `T = T_amb + P_loss * R_th`, with `R_th = R_th0 / (1 + K_FLOW * v_air)`, where `v_air` is
//!   the airspeed plus the momentum-theory induced velocity of the propeller (the prop wash
//!   over the motor). `R_th0` (still air) scales with motor size, see [`rth_still_air`]. All
//!   copper and iron loss is assumed to heat the winding. The result is the temperature that
//!   a *sustained* run at that throttle would settle at, which is the conservative reading.

use crate::physics::{momentum, winding};
use std::f64::consts::PI;

/// Static thrust coefficient (thrust = CT n^2 D^4 rho). Same value as the hover RPM estimate.
pub const CT0: f64 = crate::physics::constants::CT_DEFAULT;
/// Non-ideal induced power factor (tip loss, non-uniform inflow), capped at `1 / FM`.
pub const INDUCED_KAPPA: f64 = 1.15;
/// Share of the static profile power that is angle-of-attack independent (blade `Cd0`).
pub const PROFILE_MIN_SHARE: f64 = 0.5;
/// Ceiling of the propeller efficiency; measured small propellers peak at about 0.80-0.85.
pub const ETA_PROP_MAX: f64 = 0.85;
/// Sharpness of the smooth efficiency ceiling.
const ETA_CAP_POWER: i32 = 8;
/// Representative blade station (75 % radius) expressed as `0.75 pi`, so that the section
/// helix angle is `atan(J / (0.75 pi))`.
const STATION: f64 = 0.75 * PI;
/// Pitch / diameter above which the static figure of merit falls off (see the module notes).
pub const PITCH_STALL_J0: f64 = 0.7;
/// Strength of the static figure-of-merit fall-off above [`PITCH_STALL_J0`].
pub const PITCH_STALL_GAIN: f64 = 9.0;
/// Lowest factor the pitch fall-off may apply to the figure of merit.
pub const PITCH_STALL_FLOOR: f64 = 0.5;
/// Exponent of the blade-count scaling of `CT0` relative to a two-blade propeller.
pub const BLADE_EXPONENT: f64 = 0.5;
/// Copper temperature coefficient of resistance [1/K] and cooling gain per m/s of air over
/// the motor [s/m] (shared winding model, [`crate::physics::winding`]).
pub use crate::physics::winding::{COPPER_ALPHA, K_FLOW};
/// Ambient temperature used for the winding estimate [degC].
pub const T_AMBIENT_C: f64 = 25.0;
/// Fraction of the full-throttle motor loss that is copper loss when sizing a default motor.
pub const COPPER_LOSS_SHARE: f64 = 0.7;
/// Default winding temperature limit [degC] (magnet and epoxy limits, not enamel).
pub const T_LIMIT_C: f64 = 110.0;

/// Propeller described by non-dimensional coefficients.
#[derive(Clone, Debug)]
pub struct Propeller {
    pub diameter_m: f64,
    pub pitch_m: f64,
    pub blades: u32,
    /// Static thrust coefficient.
    pub ct0: f64,
    /// Static power coefficient (from the figure of merit).
    pub cp0: f64,
    /// Non-ideal induced power factor.
    pub kappa: f64,
    /// Angle-of-attack independent profile power coefficient.
    pub cp_d0: f64,
    /// Lift-dependent profile power coefficient at zero advance.
    pub cp_dl: f64,
}

impl Propeller {
    /// `fm` is the (effective) figure of merit of a propeller with a moderate pitch; a pitch /
    /// diameter above [`PITCH_STALL_J0`] lowers it (see [`pitch_fm_factor`]).
    pub fn new(diameter_m: f64, pitch_m: f64, blades: u32, fm: f64) -> Self {
        let b = blades.max(1) as f64;
        let ct0 = CT0 * (b / 2.0).powf(BLADE_EXPONENT);
        let diameter_m = diameter_m.max(1e-3);
        let pitch_m = pitch_m.max(1e-3);
        let fm = (fm * pitch_fm_factor(pitch_m / diameter_m)).clamp(0.1, 1.0);
        let cp_i0 = ct0.powf(1.5) * (2.0 / PI).sqrt();
        let cp0 = cp_i0 / fm;
        let kappa = INDUCED_KAPPA.min(1.0 / fm);
        let profile = (cp0 - kappa * cp_i0).max(0.0);
        Self {
            diameter_m,
            pitch_m,
            blades: blades.max(1),
            ct0,
            cp0,
            kappa,
            cp_d0: PROFILE_MIN_SHARE * profile,
            cp_dl: (1.0 - PROFILE_MIN_SHARE) * profile,
        }
    }

    /// Zero-thrust advance ratio.
    pub fn j0(&self) -> f64 {
        self.pitch_m / self.diameter_m
    }

    fn x(&self, v: f64, n: f64) -> f64 {
        if !(n.is_finite() && n > 1e-9 && v.is_finite()) {
            return 1.0;
        }
        (v / (n * self.diameter_m) / self.j0()).clamp(0.0, 1.0)
    }

    /// Thrust and power coefficients `(CT, CP)` at airspeed `v` [m/s] and rotation speed `n`
    /// [rev/s] (see the module notes).
    pub fn coefficients(&self, v: f64, n: f64) -> (f64, f64) {
        self.coefficients_oblique(v, 0.0, n)
    }

    /// Thrust and power coefficients with an additional in-plane (edgewise) airspeed
    /// `v_inplane` [m/s], as on a tilted multirotor rotor in forward flight. The in-plane flow
    /// lowers the induced inflow (Glauert: `v_i sqrt(V_ip^2 + (V + v_i)^2) = v_h^2`) and raises
    /// the profile power by `1 + 4.65 mu^2` (`mu` the in-plane advance ratio `V_ip / (omega R)`,
    /// Leishman, Principles of Helicopter Aerodynamics, ch. 5); the thrust coefficient is kept.
    /// `v_inplane = 0` is exactly [`Propeller::coefficients`].
    pub fn coefficients_oblique(&self, v: f64, v_inplane: f64, n: f64) -> (f64, f64) {
        let x = self.x(v, n);
        let j = x * self.j0();
        let ct_lift = self.ct0 * (1.0 - x * x);
        // Momentum theory in advance-ratio form: the static induced advance ratio is
        // `sqrt(2 CT_L / pi)`, the axial one follows the usual actuator-disk relation.
        let j_h = (2.0 * ct_lift / PI).sqrt();
        let mu_e = if n.is_finite() && n > 1e-9 && v_inplane.is_finite() {
            v_inplane.abs() / (n * self.diameter_m)
        } else {
            0.0
        };
        let (j_i, edgewise) = if mu_e > 1e-9 {
            let mu = mu_e / PI;
            (
                momentum::induced_velocity_forward_fast(j_h, mu_e, j),
                1.0 + 4.65 * mu * mu,
            )
        } else {
            (momentum::induced_velocity_axial_from_vh(j_h, j), 1.0)
        };
        let cp_induced = ct_lift * (j + self.kappa * j_i);
        let section = (1.0 + (j / STATION).powi(2)).powf(1.5) * edgewise;
        let cp_profile = (self.cp_d0 + self.cp_dl * (1.0 - x).powi(2)) * section;
        let ct = (ct_lift - cp_profile * j / (STATION * STATION + j * j)).max(0.0);
        let cp = cp_induced + cp_profile;
        if cp <= 0.0 {
            return (ct, cp);
        }
        let eta = ct * j / cp;
        let ceiling =
            (1.0 + (eta / ETA_PROP_MAX).powi(ETA_CAP_POWER)).powf(1.0 / ETA_CAP_POWER as f64);
        (ct, cp * ceiling)
    }

    /// Thrust coefficient at airspeed `v` [m/s] and rotation speed `n` [rev/s].
    pub fn ct(&self, v: f64, n: f64) -> f64 {
        self.coefficients(v, n).0
    }

    /// Power coefficient at airspeed `v` [m/s] and rotation speed `n` [rev/s].
    pub fn cp(&self, v: f64, n: f64) -> f64 {
        self.coefficients(v, n).1
    }

    /// Propeller efficiency `CT J / CP` at airspeed `v` [m/s] and rotation speed `n` [rev/s].
    pub fn efficiency(&self, v: f64, n: f64) -> f64 {
        if !(n.is_finite() && n > 1e-9 && v.is_finite()) {
            return 0.0;
        }
        let (ct, cp) = self.coefficients(v, n);
        let j = v.max(0.0) / (n * self.diameter_m);
        if cp > 0.0 { ct * j / cp } else { 0.0 }
    }

    /// Disk area [m^2].
    pub fn disk_area(&self) -> f64 {
        momentum::disk_area(0.5 * self.diameter_m)
    }
}

/// Factor on the figure of merit for a pitch / diameter `j0`: 1 up to [`PITCH_STALL_J0`],
/// then `1 / (1 + PITCH_STALL_GAIN (j0 - PITCH_STALL_J0)^2)`, never below
/// [`PITCH_STALL_FLOOR`].
pub fn pitch_fm_factor(j0: f64) -> f64 {
    if !j0.is_finite() {
        return 1.0;
    }
    let over = (j0 - PITCH_STALL_J0).max(0.0);
    (1.0 / (1.0 + PITCH_STALL_GAIN * over * over)).max(PITCH_STALL_FLOOR)
}

/// Brushless motor.
#[derive(Clone, Debug)]
pub struct Motor {
    /// Velocity constant [rpm / V].
    pub kv: f64,
    /// Winding resistance at 20 degC [ohm].
    pub r_ohm: f64,
    /// No-load current [A].
    pub i0_a: f64,
    /// Continuous current rating [A].
    pub i_max_a: f64,
    /// Still-air thermal resistance winding to ambient [K/W].
    pub rth_still: f64,
    /// Winding temperature limit [degC].
    pub t_limit_c: f64,
}

/// Electronic speed controller.
#[derive(Clone, Debug)]
pub struct Esc {
    pub eta: f64,
    pub i_max_a: f64,
}

/// Battery pack shared by all motors.
#[derive(Clone, Debug)]
pub struct Pack {
    /// Open-circuit (nominal) voltage [V].
    pub v_oc: f64,
    /// Internal resistance of the whole pack [ohm].
    pub r_ohm: f64,
    pub capacity_ah: f64,
    /// Continuous current limit of the whole pack (cell limit x parallel count) [A].
    pub max_cont_a: f64,
}

/// A group of identical motor + propeller units on one battery.
#[derive(Clone, Debug)]
pub struct PropUnit {
    pub prop: Propeller,
    pub motor: Motor,
    pub esc: Esc,
    pub pack: Pack,
    pub n_motors: u32,
    /// Air density [kg/m^3].
    pub rho: f64,
    /// Rotation speed limit from the tip Mach limit [rpm].
    pub rpm_limit: f64,
}

/// One solved operating point of a single motor (the pack is shared by `n_motors`).
#[derive(Clone, Copy, Debug, Default)]
pub struct OperatingPoint {
    pub throttle: f64,
    pub airspeed: f64,
    pub rpm: f64,
    pub thrust_n: f64,
    pub torque_nm: f64,
    pub p_shaft_w: f64,
    /// Motor (phase-equivalent DC) current [A].
    pub i_motor_a: f64,
    /// Battery current drawn by this motor [A].
    pub i_bat_a: f64,
    /// Loaded bus voltage [V].
    pub v_bus: f64,
    /// Electrical power drawn from the battery by this motor [W]; always `v_bus * i_bat_a`.
    pub p_elec_w: f64,
    /// Copper plus iron loss in the motor [W].
    pub p_loss_w: f64,
    /// Estimated steady-state winding temperature [degC].
    pub temp_c: f64,
}

impl OperatingPoint {
    /// Thrust in gram-force.
    pub fn thrust_gf(&self) -> f64 {
        self.thrust_n / crate::physics::constants::G0 * 1000.0
    }
}

/// Still-air winding-to-ambient thermal resistance for a motor that handles `p_rated_w` of
/// electrical input: `R_th0 = 60 / sqrt(P)` K/W (about 3.5 K/W at 300 W, 1.9 K/W at 1 kW).
/// A rough size scaling, not a datasheet value.
pub fn rth_still_air(p_rated_w: f64) -> f64 {
    60.0 / p_rated_w.max(20.0).sqrt()
}

impl PropUnit {
    /// Zero-throttle state: nothing spins and nothing is drawn.
    fn idle(&self, v: f64) -> OperatingPoint {
        OperatingPoint {
            airspeed: v,
            v_bus: self.pack.v_oc,
            temp_c: T_AMBIENT_C,
            ..Default::default()
        }
    }

    /// Rotation speed [rev/s] at which the motor voltage balance closes, given motor voltage
    /// `v_m` and hot winding resistance `r`. Bisection on a monotone balance function.
    fn solve_rps(&self, v_m: f64, r: f64, v: f64) -> f64 {
        let kt = 60.0 / (2.0 * PI * self.motor.kv.max(1.0));
        let d = self.prop.diameter_m;
        let balance = |n: f64| {
            let q = self.prop.cp(v, n) * self.rho * n * n * d.powi(5) / (2.0 * PI);
            let i = self.motor.i0_a + q / kt;
            v_m - (r * i + 60.0 * n / self.motor.kv.max(1.0))
        };
        if balance(0.0) <= 0.0 {
            return 0.0;
        }
        let mut lo = 0.0;
        let mut hi = (v_m * self.motor.kv / 60.0).max(1e-6) * 1.05;
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if balance(mid) > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    /// Solve the operating point for a throttle in `[0, 1]` and airspeed `v` [m/s].
    pub fn operating_point(&self, throttle: f64, v: f64) -> OperatingPoint {
        let d = throttle.clamp(0.0, 1.0);
        let v = v.max(0.0);
        if d <= 0.0 {
            return self.idle(v);
        }
        let n_m = self.n_motors.max(1) as f64;
        let kt = 60.0 / (2.0 * PI * self.motor.kv.max(1.0));
        let dia = self.prop.diameter_m;
        let eta = self.esc.eta.clamp(0.1, 1.0);
        let mut v_bus = self.pack.v_oc;
        let mut temp = T_AMBIENT_C;
        let mut op = self.idle(v);
        // Fixed-point iteration over the coupled pack sag and winding resistance (damped).
        for _ in 0..40 {
            let r_hot = winding::hot_resistance(self.motor.r_ohm, temp);
            let n = self.solve_rps(d * v_bus, r_hot, v);
            let (ct, cp) = self.prop.coefficients(v, n);
            let q = cp * self.rho * n * n * dia.powi(5) / (2.0 * PI);
            // A stalled motor cannot draw more than the voltage over the winding allows.
            let i_m = if n <= 0.0 {
                (d * v_bus / r_hot).min(self.motor.i0_a)
            } else {
                self.motor.i0_a + q / kt
            };
            let thrust = ct * self.rho * n * n * dia.powi(4);
            let i_bat = d * i_m / eta;
            let emf = 60.0 * n / self.motor.kv.max(1.0);
            let p_loss = i_m * i_m * r_hot + self.motor.i0_a * emf;
            let v_ind = momentum::induced_velocity_hover(thrust, self.rho, self.prop.disk_area());
            let rth = winding::thermal_resistance(self.motor.rth_still, v + v_ind);
            let temp_new = winding::steady_temp(T_AMBIENT_C, p_loss, rth);
            let v_bus_new = (self.pack.v_oc - n_m * i_bat * self.pack.r_ohm).max(0.1);
            op = OperatingPoint {
                throttle: d,
                airspeed: v,
                rpm: n * 60.0,
                thrust_n: thrust,
                torque_nm: q,
                p_shaft_w: 2.0 * PI * n * q,
                i_motor_a: i_m,
                i_bat_a: i_bat,
                v_bus,
                p_elec_w: v_bus * i_bat,
                p_loss_w: p_loss,
                temp_c: temp,
            };
            let done = (v_bus_new - v_bus).abs() < 1e-9 && (temp_new - temp).abs() < 1e-9;
            v_bus = 0.5 * (v_bus + v_bus_new);
            temp = 0.5 * (temp + temp_new);
            if done {
                break;
            }
        }
        // Report the final, consistent state (bus voltage and temperature as iterated).
        op.v_bus = v_bus;
        op.p_elec_w = v_bus * op.i_bat_a;
        op.temp_c = temp;
        op
    }

    /// Smallest throttle in `[0, 1]` whose thrust at airspeed `v` reaches `target_n`.
    /// `None` if even full throttle cannot reach it.
    pub fn throttle_for_thrust(&self, target_n: f64, v: f64) -> Option<f64> {
        if target_n <= 0.0 {
            return Some(0.0);
        }
        if self.operating_point(1.0, v).thrust_n < target_n {
            return None;
        }
        let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            if self.operating_point(mid, v).thrust_n >= target_n {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        Some(hi)
    }

    /// Smallest throttle whose per-motor battery power at airspeed `v` reaches `target_w`.
    pub fn throttle_for_power(&self, target_w: f64, v: f64) -> Option<f64> {
        if target_w <= 0.0 {
            return Some(0.0);
        }
        if self.operating_point(1.0, v).p_elec_w < target_w {
            return None;
        }
        let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            if self.operating_point(mid, v).p_elec_w >= target_w {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        Some(hi)
    }
}
