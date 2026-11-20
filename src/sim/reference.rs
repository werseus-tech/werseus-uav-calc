// SPDX-License-Identifier: AGPL-3.0-or-later
//! Calculation-tab reference values for the simulator's current air density, so the flight
//! can be compared with what the design calculations predict (and the tests can check that
//! the simulator agrees with them).
//!
//! The aircraft hardware is the project's design (motors derived at the design altitude);
//! only the operating density changes: the drag polar and stall speed are evaluated at that
//! density and the propeller model runs in that air (see `propcurves::Setup::at_density`).
use crate::calc::Model;
use crate::calc::performance;
use crate::physics::constants::ROLLING_MU_PAVED;
use crate::project::Project;
use crate::propcurves::flight::{self, FwPerf};
use crate::propcurves::{ModeStatus, lift_hover, modes, setup};

/// Calculation values at one air density (see the module notes).
#[derive(Clone, Copy, Debug, Default)]
pub struct CalcReference {
    /// Air density the values are for [kg/m^3].
    pub rho: f64,
    /// Fixed-wing point performance (stall, takeoff roll on asphalt, climb, glide).
    pub fw: Option<FwPerf>,
    /// Cruise at the project cruise speed: motor / propeller model power [W] and time [min].
    pub cruise_power_w: Option<f64>,
    pub cruise_time_min: Option<f64>,
    /// Cruise by the constant-efficiency model of the Endurance tab: power [W], time [min].
    pub cruise_power_const_w: Option<f64>,
    pub cruise_time_const_min: Option<f64>,
    /// Hover (multirotor): throttle, power [W] and time [min] from the propeller model.
    pub hover_throttle: Option<f64>,
    pub hover_power_w: Option<f64>,
    pub hover_time_min: Option<f64>,
    /// Hover by the constant-efficiency model of the Multirotor tab: power [W], time [min].
    pub hover_power_const_w: Option<f64>,
    pub hover_time_const_min: Option<f64>,
    /// Full-throttle static thrust of the lift rotors (or the propeller) [N].
    pub static_thrust_n: Option<f64>,
}

fn pos(x: f64) -> Option<f64> {
    (x.is_finite() && x > 0.0).then_some(x)
}

/// Reference values of the design `(p, m)` flown in air of density `rho`.
pub fn calc_reference(p: &Project, m: &Model, rho: f64) -> CalcReference {
    let mut out = CalcReference {
        rho,
        ..Default::default()
    };
    if !(rho.is_finite() && rho > 0.05) || !m.inputs_ok {
        return out;
    }
    let s = setup::build(p, m, &[Default::default(); 2]).at_density(rho);
    let rho_design = m.atmo.rho.max(0.05);

    if let (true, Some(fwd)) = (p.drone_type.is_fixed_wing(), s.forward.as_ref()) {
        let perf = flight::perf_at_density(m, rho);
        let vs = flight::stall_speed_at(m, rho);
        out.fw = Some(flight::fixed_wing(
            &perf,
            vs,
            fwd,
            ROLLING_MU_PAVED,
            flight::ground_cl(p, m),
        ));
        let cruise = modes::forward_cruise_with(p, m, &perf, fwd);
        if cruise.status == ModeStatus::Ok {
            out.cruise_power_w = cruise.power_w;
            out.cruise_time_min = cruise.time_min;
        }
        let c = performance::at_speed(p.v_cr, &perf);
        out.cruise_power_const_w = pos(c.p_total);
        out.cruise_time_const_min = pos(c.endurance_min());
        if p.drone_type != crate::project::DroneType::VtolQuadplane {
            out.static_thrust_n = pos(flight::full_thrust(fwd, 0.0));
        }
    }
    if let (true, Some(lift)) = (p.drone_type.is_multirotor(), s.lift.as_ref()) {
        let hover = lift_hover(p, m, lift);
        if hover.status == ModeStatus::Ok {
            out.hover_throttle = hover.throttle;
            out.hover_power_w = hover.power_w;
            out.hover_time_min = hover.time_min;
        }
        // The constant-efficiency hover power is induced power over the figure of merit,
        // which scales with 1 / sqrt(rho) at a fixed weight; the hotel load does not.
        let hotel = m.mr_in.p_avionics.max(0.0);
        let p_h = (m.mr.p_total_hover - hotel) * (rho_design / rho).sqrt() + hotel;
        out.hover_power_const_w = pos(p_h);
        out.hover_time_const_min = pos(crate::calc::multirotor::endurance_h(&m.mr_in, p_h) * 60.0);
        out.static_thrust_n = pos(lift.n_motors as f64 * lift.operating_point(1.0, 0.0).thrust_n);
    }
    out
}
