// SPDX-License-Identifier: AGPL-3.0-or-later
//! Shared physics constants and engineering formulas.
//!
//! All shared physical constants, standard atmosphere re-exports, rotor RPM/Kv relations,
//! actuator-disk momentum theory, the battery open-circuit voltage model, the motor winding temperature model, and copper AWG wire properties live in this module so every
//! analysis tab agrees on a single source of truth.

pub mod battery;
pub mod constants;
pub mod momentum;
pub mod rotor;
pub mod winding;
pub mod wire;

pub use crate::calc::atmosphere::{Atmo, density_altitude, isa, isa_dt};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::project::load_example;

    #[test]
    fn constants_match_sea_level_isa() {
        let msl = isa(0.0);
        assert!((msl.rho - constants::RHO0).abs() < 1e-6);
        assert!((msl.nu - constants::NU0).abs() < 1e-10);
        assert_eq!(constants::G0, 9.80665);
        assert_eq!(constants::CT_DEFAULT, 0.10);
    }

    #[test]
    fn shared_formulas_match_callers_on_quad_example() {
        let lib = Library::embedded();
        let p = load_example("quad_250_x.json").expect("quad example");
        let m = evaluate(&p, &lib);

        let expected_rpm = rotor::rpm_from_thrust(
            m.mr.t_hover_motor,
            m.atmo.rho,
            p.mr_d_prop,
            constants::CT_DEFAULT,
        )
        .unwrap();
        assert!((m.mr_st.f_rot_hover * 60.0 - expected_rpm).abs() < 1e-9);
        assert!((crate::acoustics::sources::hover_rpm(&p, &m) - expected_rpm).abs() < 1e-9);
        let ct_v = crate::controltuning::vehicle::vehicle_data(&p, &m, None);
        assert!((ct_v.hover_rpm - expected_rpm).abs() < 1e-6);

        let vh =
            momentum::induced_velocity_hover(m.mr.t_hover_motor, m.atmo.rho, m.mr.a_disk_single);
        assert!((m.mr.v_i - vh).abs() < 1e-9);
        assert!(
            (crate::downwash::momentum::induced_velocity_hover(
                m.mr.t_hover_motor,
                m.atmo.rho,
                m.mr.a_disk_single,
            ) - vh)
                .abs()
                < 1e-12
        );
        assert!(
            (crate::swarm::wake::hover_induced_velocity(
                m.mr.t_hover_motor,
                m.atmo.rho,
                m.mr.a_disk_single,
            ) - vh)
                .abs()
                < 1e-12
        );

        let r_cable_50 = crate::thermalpower::cable::resistance_per_m(12, 50.0);
        let r_harness = crate::wiring::harness::resistance_per_m(12);
        assert!((r_cable_50 - r_harness).abs() < 1e-12);
    }
}
