// SPDX-License-Identifier: AGPL-3.0-or-later
//! Reference validation suite for `calc::evaluate(&Project, &Library) -> Model`.
//!
//! Each test validates the full public evaluation pipeline against either standard atmospheric
//! tables (ISO 2533 / U.S. Standard Atmosphere 1976) or closed-form textbook analytic benchmarks
//! (Leishman momentum theory, Raymer/Anderson drag polar & stall, Traub/Hepperle electric range).

use std::f64::consts::PI;
use werseus_uav_calc::calc::custom_battery::{BatterySourceKind, CustomPackData};
use werseus_uav_calc::calc::multirotor::MultirotorLayout;
use werseus_uav_calc::calc::{Library, evaluate};
use werseus_uav_calc::physics::constants::{CT_DEFAULT, G0, RHO0};
use werseus_uav_calc::project::{DroneType, Project, load_example};

/// Constant-power discharge time [h] of the `R0` battery model (`V = OCV(SoC) - I R0`),
/// integrated independently of the app's implementation (fine midpoint rule, own table
/// interpolation): `t = Q * integral(dSoC / I)` with `I` the smaller root of
/// `R0 I^2 - OCV I + P = 0` (G. L. Plett, *Battery Management Systems, Vol. I*, ch. 2).
fn r0_discharge_hours(table: &[f64; 21], n_s: f64, cap_ah: f64, r: f64, p: f64, dod: f64) -> f64 {
    let n = 4000;
    let ds = dod / n as f64;
    let mut t = 0.0;
    for k in 0..n {
        let soc = 1.0 - (k as f64 + 0.5) * ds;
        let x = soc / 0.05;
        let i0 = (x.floor() as usize).min(19);
        let ocv = n_s * (table[i0] + (table[i0 + 1] - table[i0]) * (x - i0 as f64));
        let i = (ocv - (ocv * ocv - 4.0 * r * p).sqrt()) / (2.0 * r);
        t += cap_ah * ds / i;
    }
    t
}

fn assert_rel_near(actual: f64, expected: f64, rel_tol: f64, label: &str) {
    let rel = ((actual - expected) / expected).abs();
    assert!(
        rel <= rel_tol,
        "{label}: actual={actual:.6}, expected={expected:.6}, rel_err={rel:.6} > tol={rel_tol:.6}"
    );
}

/// Case 1: 450-class quadcopter hover momentum-theory analytic benchmark.
///
/// Source: J. G. Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge UP, 2006,
/// Ch. 2 (`v_i = sqrt(T / (2 * rho * A))`, `P_ideal = T^1.5 / sqrt(2 * rho * A)`), with ISO 2533
/// sea-level standard atmosphere (`rho = 1.225 kg/m³`, `g0 = 9.80665 m/s²`).
///
/// Tolerance: 0.1% relative (`1e-3`), checking exact agreement between `calc::evaluate` and the
/// textbook momentum-theory formulas.
#[test]
fn reference_450_quadcopter_hover_momentum_theory() {
    let lib = Library::embedded();
    let mut p = Project::default();
    p.set_drone_type(DroneType::Multirotor);
    p.h = 0.0;
    p.mr_frame_size = 0.450;
    p.mr_arm_count = 4;
    p.mr_layout = MultirotorLayout::X;
    p.mr_coaxial = false;
    p.mr_d_prop = 0.254; // 10-inch propeller
    p.mr_m_frame = 0.300;
    p.mr_m_motor = 0.075; // 4 * 0.075 = 0.300 kg
    p.mr_m_esc_tot = 0.080;
    p.mr_m_fc = 0.050;
    p.m_payload = 0.250;
    p.mr_m_misc = 0.070;
    p.mr_t_max_motor = 8.0;
    p.fm = 0.65;
    p.eta_mot = 0.85;
    p.eta_esc = 0.95;
    p.dod = 0.80;
    p.p_hotel = 8.0;
    p.battery_source = BatterySourceKind::CustomPack;
    p.custom_pack = CustomPackData {
        name: "4S 5000mAh Reference".into(),
        chemistry: "LiPo".into(),
        s_count: 4,
        pack_voltage: 14.8,
        capacity_mah: 5000.0,
        pack_mass_g: 450.0,
        c_rating: 20.0,
        max_cont_a: 100.0,
    };

    let m = evaluate(&p, &lib);

    // Total mass = 0.300 + 0.300 + 0.080 + 0.050 + 0.450 + 0.250 + 0.070 = 1.500 kg
    let expected_mtow = 1.500;
    let expected_w = expected_mtow * G0;
    let expected_t_motor = expected_w / 4.0;
    let expected_area = 0.25 * PI * 0.254 * 0.254;
    let expected_vi = (expected_t_motor / (2.0 * RHO0 * expected_area)).sqrt();
    let expected_p_ideal_total =
        4.0 * expected_t_motor.powf(1.5) / (2.0 * RHO0 * expected_area).sqrt();
    let expected_p_shaft_total = expected_p_ideal_total / 0.65;
    let expected_p_elec_total = expected_p_shaft_total / (0.85 * 0.95);
    let expected_p_total_hover = expected_p_elec_total + 8.0;
    // Battery: 4S LiPo on the LiPo OCV curve, R0 from a 10 % cell sag at the 100 A limit.
    let r_pack = 4.0 * 0.10 * 3.7 / 100.0;
    let expected_endurance_min = r0_discharge_hours(
        &werseus_uav_calc::physics::battery::OCV_LIPO,
        4.0,
        5.0,
        r_pack,
        expected_p_total_hover,
        0.80,
    ) * 60.0;
    // Sanity bound against the classic nominal-energy formula `E_nom DoD / P`: the rested
    // LiPo curve over the top 80 % lies above 3.7 V, the sag takes a little back.
    let classic_min = (74.0 * 0.80 / expected_p_total_hover) * 60.0;
    let ratio = expected_endurance_min / classic_min;
    assert!(
        (1.0..1.08).contains(&ratio),
        "OCV / nominal endurance {ratio}"
    );
    let expected_rpm_hover =
        (expected_t_motor / (CT_DEFAULT * RHO0 * 0.254_f64.powi(4))).sqrt() * 60.0;

    assert_rel_near(m.mr.m_mtow, expected_mtow, 1e-3, "450-quad m_mtow");
    assert_rel_near(m.mr.w, expected_w, 1e-3, "450-quad weight");
    assert_rel_near(
        m.mr.t_hover_motor,
        expected_t_motor,
        1e-3,
        "450-quad T_motor",
    );
    assert_rel_near(m.mr.v_i, expected_vi, 1e-3, "450-quad hover v_i");
    assert_rel_near(
        m.mr.p_ideal_total,
        expected_p_ideal_total,
        1e-3,
        "450-quad P_ideal_total",
    );
    assert_rel_near(
        m.mr.p_elec_hover_total,
        expected_p_elec_total,
        1e-3,
        "450-quad P_elec_hover_total",
    );
    assert_rel_near(
        m.mr.p_total_hover,
        expected_p_total_hover,
        1e-3,
        "450-quad P_total_hover",
    );
    assert_rel_near(
        m.mr.hover_endurance_min,
        expected_endurance_min,
        1e-3,
        "450-quad hover_endurance_min",
    );
    assert_rel_near(
        m.mr_st.f_rot_hover * 60.0,
        expected_rpm_hover,
        1e-3,
        "450-quad hover_rpm",
    );
}

/// Case 2: 550-class hexacopter at 500 m ISA and coaxial interference validation.
///
/// Source: ISO 2533 standard atmosphere at 500 m (`T = 284.90 K`, `rho = 1.16727 kg/m³`) and
/// the coaxial-rotor interference factor `kappa_int = 1.28` (Leishman 2006, Ch. 2; here a user-set input, so the test checks the formula, not the value).
///
/// Tolerance: 0.1% relative (`1e-3`) on atmosphere, planar hexacopter hover power, and coaxial
/// interference power ratio.
#[test]
fn reference_550_hexacopter_and_coaxial_kappa() {
    let lib = Library::embedded();
    let p_hex = load_example("hexa_550_x.json").expect("load hexa_550_x");
    let m_hex = evaluate(&p_hex, &lib);

    // ISO 2533 at h = 500 m
    assert_rel_near(m_hex.atmo.t, 284.90, 1e-3, "ISA 500m T");
    assert_rel_near(m_hex.atmo.rho, 1.16727, 1e-3, "ISA 500m rho");

    let a_disk = 0.25 * PI * p_hex.mr_d_prop.powi(2);
    let p_ideal_expected =
        6.0 * m_hex.mr.t_hover_motor.powf(1.5) / (2.0 * m_hex.atmo.rho * a_disk).sqrt();
    assert_rel_near(
        m_hex.mr.p_ideal_total,
        p_ideal_expected,
        1e-3,
        "hexa-550 P_ideal_total",
    );

    // Coaxial 4-arm (8 motors) variant at identical MTOW and disk diameter:
    // P_ideal_coax = 4 * (W/4)^1.5 / sqrt(2 * rho * A) * kappa_int
    let mut p_coax = p_hex.clone();
    p_coax.mr_arm_count = 4;
    p_coax.mr_coaxial = true;
    p_coax.mr_coax_kappa = 1.28;
    // Keep total motor mass equal (6 * m_motor vs 8 * m_motor -> adjust m_misc by -2 * m_motor)
    p_coax.mr_m_misc = (p_hex.mr_m_misc - 2.0 * p_hex.mr_m_motor).max(0.0);
    // Re-adjust frame mass if needed so MTOW matches exactly
    let delta_m =
        (8.0 * p_coax.mr_m_motor + p_coax.mr_m_misc) - (6.0 * p_hex.mr_m_motor + p_hex.mr_m_misc);
    p_coax.mr_m_frame -= delta_m;

    let m_coax = evaluate(&p_coax, &lib);
    assert_rel_near(m_coax.mr.m_mtow, m_hex.mr.m_mtow, 1e-3, "coax equal MTOW");

    let t_arm = m_coax.mr.w / 4.0;
    let p_ideal_coax_expected =
        4.0 * t_arm.powf(1.5) / (2.0 * m_coax.atmo.rho * a_disk).sqrt() * 1.28;
    assert_rel_near(
        m_coax.mr.p_ideal_total,
        p_ideal_coax_expected,
        1e-3,
        "coax-4arm P_ideal_total",
    );
}

/// Case 3: 1.6 m / 2 kg fixed-wing trainer — stall, drag polar, and electric Breguet range.
///
/// Source: J. D. Anderson, *Aircraft Performance and Design* (stall speed `V_stall = sqrt(2(W/S)/(rho CL_max))`),
/// D. P. Raymer, *Aircraft Design: A Conceptual Approach* (drag polar `CD = CD0 + k CL^2`),
/// and L. W. Traub (2011) / M. Hepperle electric range equation with constant avionics hotel load.
///
/// Tolerance: 0.1% relative (`1e-3`) against closed-form textbook identities.
#[test]
fn reference_fixed_wing_trainer_aerodynamics_and_range() {
    let lib = Library::embedded();
    let p = load_example("fixed_wing_2kg_1600mm.json").expect("load fixed_wing_2kg_1600mm");
    let m = evaluate(&p, &lib);

    let rho = m.atmo.rho;
    let cl_max = 0.9 * p.cl_max_2d;
    let expected_v_stall = (2.0 * m.ws / (rho * cl_max)).sqrt();
    assert_rel_near(m.cons.v_stall, expected_v_stall, 1e-3, "FW V_stall");

    let expected_k = 1.0 / (PI * m.aero.e * m.wing.ar);
    assert_rel_near(m.aero.k, expected_k, 1e-3, "FW induced factor k");

    let cl_cr = m.ws / (0.5 * rho * p.v_cr * p.v_cr);
    let cd_cr = m.aero.cd0 + m.aero.k * cl_cr * cl_cr;
    let ld_cr_expected = cl_cr / cd_cr;
    assert_rel_near(m.perf_cr.ld, ld_cr_expected, 1e-3, "FW cruise L/D");

    // Electric Breguet range with hotel load:
    // R = (E_usable / W) * eta_pt * (L/D) / (1 + P_hotel / P_prop_elec),
    // with E_usable the energy the battery delivers at the cruise power: Li-ion NMC OCV
    // curve over the depth of discharge minus the R0 loss (10 % cell sag at the cell limit).
    let eta_pt = p.eta_esc * p.eta_mot * p.eta_p_cr;
    let p_prop_elec = (m.weight.w * p.v_cr / ld_cr_expected) / eta_pt;
    let p_total = p_prop_elec + p.p_hotel;
    let (n_s, n_p) = (p.n_series as f64, p.n_parallel as f64);
    let r_pack = 0.10 * m.cell.nominal_v / m.cell.max_cont_a * n_s / n_p;
    let t_h = r0_discharge_hours(
        &werseus_uav_calc::physics::battery::OCV_NMC,
        n_s,
        n_p * m.cell.capacity_ah,
        r_pack,
        p_total,
        p.dod,
    );
    let e_usable_j = p_total * t_h * 3600.0;
    let classic_j = m.weight.pack_wh * p.dod * 3600.0;
    assert!(
        (1.0..1.09).contains(&(e_usable_j / classic_j)),
        "OCV / nominal energy {}",
        e_usable_j / classic_j
    );
    let range_m_expected =
        (e_usable_j / m.weight.w) * eta_pt * ld_cr_expected / (1.0 + p.p_hotel / p_prop_elec);
    assert_rel_near(
        m.perf_cr.range_km(),
        range_m_expected / 1000.0,
        1e-3,
        "FW electric range_km",
    );

    // Static propulsion actuator-disk ideal power
    let a_disk = 0.25 * PI * p.d_prop * p.d_prop;
    let p_ideal_static_expected = m.prop.t_static.powf(1.5) / (2.0 * rho * a_disk).sqrt();
    assert_rel_near(
        m.prop.p_ideal,
        p_ideal_static_expected,
        1e-3,
        "FW static prop P_ideal",
    );
}

/// Case 4: VTOL Quadplane — coupled hover momentum + forward cruise polar consistency.
///
/// Source: Coupled multirotor hover momentum theory (Leishman 2006) and steady level fixed-wing
/// cruise (`T_cr = W / (L/D)_cr`, Anderson 1999) evaluated simultaneously via `calc::evaluate`.
///
/// Tolerance: 0.1% relative (`1e-3`).
#[test]
fn reference_vtol_quadplane_dual_mode_consistency() {
    let lib = Library::embedded();
    let p = load_example("vtol_quadplane.json").expect("load vtol_quadplane");
    let m = evaluate(&p, &lib);

    // Hover mode consistency
    let t_hover_expected = m.mr.w / (m.mr.n_motors as f64);
    assert_rel_near(
        m.mr.t_hover_motor,
        t_hover_expected,
        1e-3,
        "VTOL hover thrust per motor",
    );
    let a_disk = 0.25 * PI * p.mr_d_prop * p.mr_d_prop;
    let p_ideal_hover_expected =
        (m.mr.n_motors as f64) * t_hover_expected.powf(1.5) / (2.0 * m.atmo.rho * a_disk).sqrt();
    assert_rel_near(
        m.mr.p_ideal_total,
        p_ideal_hover_expected,
        1e-3,
        "VTOL hover P_ideal_total",
    );
    let rpm_hover_expected =
        (t_hover_expected / (CT_DEFAULT * m.atmo.rho * p.mr_d_prop.powi(4))).sqrt() * 60.0;
    assert_rel_near(
        m.mr_st.f_rot_hover * 60.0,
        rpm_hover_expected,
        1e-3,
        "VTOL hover RPM",
    );

    // Forward cruise mode consistency
    let t_cr_expected = m.weight.w / m.perf_cr.ld;
    assert_rel_near(m.prop.t_cr, t_cr_expected, 1e-3, "VTOL cruise thrust");
    let p_elec_cr_expected = m.prop.p_shaft_cr / (p.eta_mot * p.eta_esc);
    assert_rel_near(
        m.prop.p_elec_cr,
        p_elec_cr_expected,
        1e-3,
        "VTOL cruise P_elec",
    );
    assert_rel_near(
        m.perf_cr.p_total,
        m.perf_cr.p_prop_elec + p.p_hotel,
        1e-3,
        "VTOL cruise total battery power",
    );
}
