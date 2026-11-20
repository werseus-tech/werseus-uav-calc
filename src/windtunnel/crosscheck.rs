// SPDX-License-Identifier: AGPL-3.0-or-later
//! Cross-check of the live 2D LBM tunnel against the panel method for one profile.
//!
//! The live tunnel is a qualitative picture: to stay real-time it runs at a lattice Reynolds
//! number of a few hundred (the real wing works at 1e5-1e6), on a coarse grid (tens of cells
//! per chord) between free-slip walls only a few chords apart. The panel method is inviscid
//! (plus a boundary-layer drag estimate) and represents the high-Reynolds-number flow.
//! Expected disagreement, which the test states as bounds rather than a match:
//! * lift grows with angle of attack in both, but the LBM lift slope is lower (thick laminar
//!   boundary layers de-camber the section; a slope of roughly 30-90 % of the panel value);
//! * the LBM drag is several times higher (laminar skin friction at Re ~ 200 is about
//!   `2 x 1.328 / sqrt(Re)` ~ 0.1-0.2, against ~0.01 at flight Reynolds numbers);
//! * wall blockage raises the LBM lift somewhat, partly offsetting the slope loss.
//!
//! The same statement is shown in the flow tunnel screen (`ft.lbm_vs_panel`).
use super::airfoil::Airfoil;
use super::lbm::{FLUID, Lattice, LbmConfig, SOLID, XBoundary, YBoundary};
use super::panel::PanelModel;

const CHORD: f64 = 40.0;
const NX: usize = 240;
const NY: usize = 120;
const U_IN: f64 = 0.06;
const TAU: f64 = 0.53;

fn inside(poly: &[[f64; 2]], x: f64, y: f64) -> bool {
    let mut c = false;
    let n = poly.len();
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (poly[i][0], poly[i][1]);
        let (xj, yj) = (poly[j][0], poly[j][1]);
        if (yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi {
            c = !c;
        }
        j = i;
    }
    c
}

/// Lift and drag coefficients from the LBM lattice for `af` at `alpha_deg` (quarter-chord
/// pivot), time-averaged over the end of the run.
fn lbm_coefficients(af: &Airfoil, alpha_deg: f64) -> (f64, f64) {
    let (sa, ca) = alpha_deg.to_radians().sin_cos();
    let (cx, cy) = (70.0 + 0.25 * CHORD, NY as f64 * 0.5);
    let mut cells = vec![FLUID; NX * NY];
    for y in 0..NY {
        for x in 0..NX {
            // Lattice -> profile coordinates (chord-normalised, nose-up rotation by alpha).
            let (wx, wy) = ((x as f64 + 0.5 - cx) / CHORD, (y as f64 + 0.5 - cy) / CHORD);
            let (bx, by) = (wx * ca - wy * sa + 0.25, wx * sa + wy * ca);
            if inside(&af.points, bx, by) {
                cells[y * NX + x] = SOLID;
            }
        }
    }
    let mut lat = Lattice::new(LbmConfig {
        nx: NX,
        ny: NY,
        tau: TAU,
        u_in: U_IN,
        smagorinsky: 0.1,
        x_bc: XBoundary::InletOutlet,
        y_bc: YBoundary::FreeSlip,
        sponge: 24,
        threads: 4,
        ..Default::default()
    });
    lat.set_cells(&cells);
    lat.reset();
    let (steps, avg_from) = (4200, 2600);
    let (mut fx, mut fy, mut n) = (0.0, 0.0, 0.0);
    for s in 0..steps {
        assert!(lat.step(), "LBM diverged at step {s}");
        if s >= avg_from && s % 4 == 0 {
            let f = lat.solid_force();
            fx += f[0];
            fy += f[1];
            n += 1.0;
        }
    }
    let q = 0.5 * U_IN * U_IN * CHORD;
    (fy / n / q, fx / n / q)
}

#[test]
fn lbm_lift_trend_agrees_with_panel_method_within_stated_bounds() {
    let af = Airfoil::naca4(0.02, 0.4, 0.12, 120).unwrap();
    let panel = PanelModel::new(&af).unwrap();
    let (a0, a1) = (0.0, 6.0);
    let p0 = panel.solve(a0).unwrap().cl;
    let p1 = panel.solve(a1).unwrap().cl;
    let (l0, d0) = lbm_coefficients(&af, a0);
    let (l1, d1) = lbm_coefficients(&af, a1);
    let re = U_IN * CHORD / ((TAU - 0.5) / 3.0);
    let slope_panel = (p1 - p0) / (a1 - a0);
    let slope_lbm = (l1 - l0) / (a1 - a0);
    eprintln!(
        "NACA 2412, LBM Re = {re:.0}: panel CL {p0:.3} / {p1:.3}, LBM CL {l0:.3} / {l1:.3}, \
         LBM CD {d0:.3} / {d1:.3}, lift-slope ratio {:.2}",
        slope_lbm / slope_panel
    );
    // Same trend: more lift at the higher angle in both methods.
    assert!(p1 > p0 && l1 > l0, "lift must grow with alpha");
    // Lower (viscous, low-Re) lift slope in the LBM, within the stated band.
    let ratio = slope_lbm / slope_panel;
    assert!((0.3..=1.1).contains(&ratio), "lift-slope ratio {ratio}");
    // Laminar low-Re drag: far above the flight-Reynolds-number value of a few hundredths.
    assert!(d0 > 0.05 && d1 > d0 * 0.8, "LBM drag {d0} {d1}");
}
