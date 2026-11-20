// SPDX-License-Identifier: AGPL-3.0-or-later
//! Motor + ESC + propeller drive of one simulated rotor, built from the same motor / propeller
//! model as the propulsion curves (`propcurves`), so that thrust, rpm, torque and battery power
//! in the simulator follow the same physics as the Endurance and propulsion-curve values.
//!
//! * Propeller loads: `T = CT rho n^2 D^4`, `Q = CP rho n^2 D^5 / (2 pi)` with the propcurves
//!   coefficients at the current axial and in-plane airspeed, so thrust and torque fall with
//!   air density (altitude, hot day) and with forward speed.
//! * Motor: DC model `d V_bus = R i + n 60 / KV`, `i = I0 + Q / Kt`. The steady rotation
//!   speed for a throttle (ESC duty) `d` is solved each physics step and the rotor follows it
//!   with the spin-up lag; at lower density the propeller is lighter, so it spins faster and
//!   loses less thrust than the density ratio alone.
//! * Battery power: `(P_shaft + I0 E + i^2 R) / eta_esc` (the motor input over the ESC).
//! * Winding temperature: each drive carries its winding temperature; the resistance follows
//!   copper's temperature coefficient and the simulator advances the temperature every step
//!   towards the steady state of the current loss with a first-order lag
//!   ([`crate::physics::winding`]). A new drive starts at [`WINDING_C`].
use crate::physics::{momentum, winding};
use crate::propcurves::model::{PropUnit, Propeller};
use std::f64::consts::PI;

/// Initial winding temperature of a new drive [degC] (the propcurves design-point temperature).
pub const WINDING_C: f64 = 60.0;

#[derive(Clone, Debug)]
pub struct Drive {
    pub prop: Propeller,
    /// Velocity constant [rpm / V].
    pub kv: f64,
    /// Winding resistance at the current winding temperature [ohm].
    pub r: f64,
    /// Winding resistance at 20 degC [ohm].
    pub r20: f64,
    /// Current winding temperature [degC].
    pub temp_c: f64,
    /// Still-air winding-to-ambient thermal resistance [K/W].
    pub rth_still: f64,
    /// No-load current [A].
    pub i0: f64,
    pub eta_esc: f64,
    /// Fraction of one motor / propeller unit this rotor represents (1 normally; less when
    /// several drawn propellers share one modelled unit, more in the opposite case).
    pub share: f64,
    /// Reference rotation speed [rev/s]: full throttle, static, design density, nominal voltage.
    pub n_ref: f64,
}

/// Loads of one rotor at a rotation speed.
#[derive(Clone, Copy, Debug, Default)]
pub struct Loads {
    pub thrust: f64,
    pub torque: f64,
    pub p_shaft: f64,
    /// Electrical power drawn from the bus [W].
    pub p_bus: f64,
    /// Copper plus iron loss of one whole motor (not scaled by the share) [W].
    pub p_loss_unit: f64,
}

fn ok(x: f64) -> bool {
    x.is_finite() && x > 0.0
}

impl Drive {
    /// Drive from a propcurves unit (hardware derived from the project design point).
    pub fn from_unit(u: &PropUnit, share: f64) -> Option<Drive> {
        let mut d = Drive {
            prop: u.prop.clone(),
            kv: u.motor.kv,
            r: winding::hot_resistance(u.motor.r_ohm, WINDING_C),
            r20: u.motor.r_ohm,
            temp_c: WINDING_C,
            rth_still: u.motor.rth_still,
            i0: u.motor.i0_a.max(0.0),
            eta_esc: u.esc.eta.clamp(0.1, 1.0),
            share: if ok(share) { share } else { 1.0 },
            n_ref: 1.0,
        };
        d.n_ref = d.steady_rps(u.pack.v_oc, 0.0, 0.0, u.rho, 0.0);
        d.valid().then_some(d)
    }

    /// Simple drive when no propcurves unit is available: a motor that gives static thrust
    /// `t_max` [N] at density `rho` and voltage `v_nom`, with the given motor efficiency at
    /// that point (70 % of the loss in the copper, as in the propcurves derivation).
    #[allow(clippy::too_many_arguments)]
    pub fn synthetic(
        d: f64,
        pitch: f64,
        fm: f64,
        t_max: f64,
        rho: f64,
        v_nom: f64,
        eta_mot: f64,
        eta_esc: f64,
    ) -> Drive {
        let prop = Propeller::new(d.max(0.02), pitch.max(0.01), 2, fm.clamp(0.2, 0.95));
        let n = crate::physics::rotor::rpm_from_thrust(
            t_max.max(0.01),
            rho.max(0.05),
            prop.diameter_m,
            prop.ct0,
        )
        .unwrap_or(6000.0)
            / 60.0;
        let p_shaft = prop.cp0 * rho.max(0.05) * n.powi(3) * prop.diameter_m.powi(5);
        let p_in = p_shaft / eta_mot.clamp(0.3, 0.99);
        let loss = p_in - p_shaft;
        let v = v_nom.max(1.0);
        let i = p_in / v;
        let r = 0.7 * loss / (i * i).max(1e-9);
        let emf = (v - i * r).max(0.1);
        let i0 = 0.3 * loss / emf;
        let mut drive = Drive {
            prop,
            kv: 60.0 * n / emf,
            r,
            r20: r / winding::hot_resistance(1.0, WINDING_C),
            temp_c: WINDING_C,
            rth_still: crate::propcurves::model::rth_still_air(p_in),
            i0,
            eta_esc: eta_esc.clamp(0.1, 1.0),
            share: 1.0,
            n_ref: n,
        };
        drive.n_ref = drive.steady_rps(v, 0.0, 0.0, rho, n);
        drive
    }

    /// Sets the winding temperature [degC] and the resistance that goes with it.
    pub fn set_winding_c(&mut self, temp_c: f64) {
        if temp_c.is_finite() {
            self.temp_c = temp_c.clamp(-60.0, winding::T_GUARD_C);
            self.r = winding::hot_resistance(self.r20, self.temp_c);
        }
    }

    /// Steady-state winding temperature [degC] at rotation `n` [rev/s], axial / in-plane
    /// inflow `v_ax` / `v_ip`, density `rho`, airspeed `airspeed` and ambient `t_amb_c`: the
    /// motor loss over the thermal resistance cooled by the airspeed plus the propeller's
    /// induced velocity (the same cooling model as the propulsion curves).
    #[allow(clippy::too_many_arguments)]
    pub fn steady_winding_c(
        &self,
        v_ax: f64,
        v_ip: f64,
        n: f64,
        rho: f64,
        airspeed: f64,
        t_amb_c: f64,
    ) -> f64 {
        let l = self.loads(v_ax, v_ip, n, rho);
        let t_unit = l.thrust / self.share.max(1e-9);
        let v_ind = if t_unit > 0.0 {
            momentum::induced_velocity_hover(t_unit, rho, self.prop.disk_area())
        } else {
            0.0
        };
        let rth = winding::thermal_resistance(self.rth_still, airspeed.max(0.0) + v_ind);
        winding::steady_temp(t_amb_c, l.p_loss_unit, rth)
    }

    pub fn valid(&self) -> bool {
        ok(self.kv) && ok(self.r) && self.i0.is_finite() && ok(self.n_ref) && ok(self.share)
    }

    fn kt(&self) -> f64 {
        60.0 / (2.0 * PI * self.kv)
    }

    /// Torque of the whole (unshared) unit [N m] at rotation `n` [rev/s].
    fn unit_torque(&self, v_ax: f64, v_ip: f64, n: f64, rho: f64) -> f64 {
        let d = self.prop.diameter_m;
        self.prop.coefficients_oblique(v_ax, v_ip, n).1 * rho * n * n * d.powi(5) / (2.0 * PI)
    }

    /// Steady rotation speed [rev/s] for motor voltage `v_m` (duty times bus voltage) at
    /// axial airspeed `v_ax` and in-plane airspeed `v_ip`. Newton iteration on the voltage
    /// balance, warm-started from `n_guess` (falls back to bisection).
    pub fn steady_rps(&self, v_m: f64, v_ax: f64, v_ip: f64, rho: f64, n_guess: f64) -> f64 {
        if !ok(v_m) || !ok(rho) {
            return 0.0;
        }
        let kt = self.kt();
        let f = |n: f64| {
            v_m - self.r * (self.i0 + self.unit_torque(v_ax, v_ip, n, rho) / kt)
                - n * 60.0 / self.kv
        };
        if f(0.0) <= 0.0 {
            return 0.0;
        }
        let n_hi = v_m * self.kv / 60.0;
        let mut n = if n_guess > 0.0 && n_guess < n_hi {
            n_guess
        } else {
            0.8 * n_hi
        };
        for _ in 0..8 {
            let fn0 = f(n);
            let h = 1e-4 * n_hi;
            let df = (f(n + h) - fn0) / h;
            if !(df < 0.0 && fn0.is_finite()) {
                break;
            }
            let step = fn0 / df;
            let next = (n - step).clamp(0.0, n_hi);
            if (next - n).abs() < 1e-7 * n_hi {
                return next;
            }
            n = next;
        }
        // Bisection on the monotone balance (rarely needed).
        let (mut lo, mut hi) = (0.0, n_hi);
        for _ in 0..50 {
            let mid = 0.5 * (lo + hi);
            if f(mid) > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    /// Duty in `[0, 1]` that holds rotation `n` [rev/s] steadily on bus voltage `v_bus`.
    pub fn duty_for_rps(&self, n: f64, v_ax: f64, v_ip: f64, rho: f64, v_bus: f64) -> f64 {
        if !ok(n) {
            return 0.0;
        }
        let i = self.i0 + self.unit_torque(v_ax, v_ip, n, rho) / self.kt();
        ((self.r * i + n * 60.0 / self.kv) / v_bus.max(0.1)).clamp(0.0, 1.0)
    }

    /// Loads of this rotor (already scaled by its share) at rotation `n` [rev/s].
    pub fn loads(&self, v_ax: f64, v_ip: f64, n: f64, rho: f64) -> Loads {
        if !(n.is_finite() && n > 1e-6) || !ok(rho) {
            return Loads::default();
        }
        let d = self.prop.diameter_m;
        let (ct, cp) = self.prop.coefficients_oblique(v_ax, v_ip, n);
        let thrust = ct * rho * n * n * d.powi(4);
        let torque = cp * rho * n * n * d.powi(5) / (2.0 * PI);
        let p_shaft = 2.0 * PI * n * torque;
        let i = self.i0 + torque / self.kt();
        let emf = n * 60.0 / self.kv;
        let p_loss = self.i0 * emf + i * i * self.r;
        let p_bus = (p_shaft + p_loss) / self.eta_esc;
        Loads {
            thrust: thrust * self.share,
            torque: torque * self.share,
            p_shaft: p_shaft * self.share,
            p_bus: p_bus * self.share,
            p_loss_unit: p_loss,
        }
    }

    /// Static full-throttle thrust [N] (this rotor's share) at density `rho` and bus voltage
    /// `v_bus`, warm-started from `n_guess`; also returns the rotation speed.
    pub fn static_full_thrust(&self, rho: f64, v_bus: f64, n_guess: f64) -> (f64, f64) {
        let n = self.steady_rps(v_bus, 0.0, 0.0, rho, n_guess);
        (self.loads(0.0, 0.0, n, rho).thrust, n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::project::load_example;

    #[test]
    fn drive_reproduces_the_propcurves_operating_points() {
        for (file, lift) in [
            ("quad_250_x.json", true),
            ("fixed_wing_2kg_1600mm.json", false),
        ] {
            let p = load_example(file).unwrap();
            let m = evaluate(&p, &Library::embedded());
            let setup = crate::propcurves::setup::build(&p, &m, &[Default::default(); 2]);
            let unit = if lift { setup.lift } else { setup.forward }.unwrap();
            let mut drive = Drive::from_unit(&unit, 1.0).expect("valid drive");
            for (thr, v) in [(1.0, 0.0), (0.6, 0.0), (0.7, if lift { 0.0 } else { 18.0 })] {
                let op = unit.operating_point(thr, v);
                // Same bus voltage and winding temperature as the solved operating point:
                // rpm, thrust and power agree.
                drive.set_winding_c(op.temp_c);
                let n = drive.steady_rps(thr * op.v_bus, v, 0.0, unit.rho, 0.0);
                assert!(
                    (n * 60.0 / op.rpm - 1.0).abs() < 0.005,
                    "{file} {thr} rpm {} vs {}",
                    n * 60.0,
                    op.rpm
                );
                // At the same rpm the propeller loads are identical (same coefficients) and so
                // is the battery power at the same winding temperature. (Comparing the
                // thrust at the slightly different solved rpm would be ill-conditioned near
                // the zero-thrust advance ratio in cruise.)
                let l = drive.loads(v, 0.0, op.rpm / 60.0, unit.rho);
                assert!(
                    (l.thrust - op.thrust_n).abs() < 1e-9 * op.thrust_n.max(1.0),
                    "{file} {thr} thrust {} vs {}",
                    l.thrust,
                    op.thrust_n
                );
                let p_bus_ref = op.v_bus * op.i_bat_a;
                assert!(
                    (l.p_bus / p_bus_ref - 1.0).abs() < 0.005,
                    "{file} {thr} power {} vs {p_bus_ref}",
                    l.p_bus
                );
                let d = drive.duty_for_rps(n, v, 0.0, unit.rho, op.v_bus);
                assert!((d - thr).abs() < 1e-6, "{file} duty {d} vs {thr}");
                // The drive's steady winding temperature at this point is the propcurves one
                // (same loss and cooling model and ambient).
                let t_amb = crate::propcurves::model::T_AMBIENT_C;
                let t_ss = drive.steady_winding_c(v, 0.0, op.rpm / 60.0, unit.rho, v, t_amb);
                assert!(
                    (t_ss - op.temp_c).abs() < 0.5,
                    "{file} {thr} winding {t_ss} vs {}",
                    op.temp_c
                );
            }
            // Thinner air: less static thrust, more rpm.
            let drive = Drive::from_unit(&unit, 1.0).expect("valid drive");
            let (t0, n0) = drive.static_full_thrust(unit.rho, unit.pack.v_oc, 0.0);
            let (t1, n1) = drive.static_full_thrust(0.74 * unit.rho, unit.pack.v_oc, 0.0);
            assert!(
                t1 < t0 && t1 > 0.74 * t0 && n1 > n0,
                "{file}: {t0} {t1} {n0} {n1}"
            );
        }
    }

    #[test]
    fn synthetic_drive_hits_its_design_thrust() {
        let d = Drive::synthetic(0.25, 0.15, 0.65, 12.0, 1.2, 14.8, 0.85, 0.95);
        assert!(d.valid());
        let (t, _) = d.static_full_thrust(1.2, 14.8, 0.0);
        assert!((t / 12.0 - 1.0).abs() < 0.02, "{t}");
    }
}
