// SPDX-License-Identifier: AGPL-3.0-or-later
//! Validation of the propeller model (`propcurves::model::Propeller`) against wind-tunnel data
//! of the UIUC Propeller Data Site, Volume 1:
//!
//! J. B. Brandt, R. W. Deters, G. K. Ananda, O. D. Dantsker, M. S. Selig, *UIUC Propeller
//! Database, Vol 1-4*, University of Illinois at Urbana-Champaign, Department of Aerospace
//! Engineering, <https://m-selig.ae.illinois.edu/props/propDB.html> (data files under
//! `props/volume-1/data/`). Measurement background: J. B. Brandt, M. S. Selig, "Propeller
//! Performance Data at Low Reynolds Numbers", AIAA 2011-1255.
//!
//! Only the few data points this test needs are embedded (the data is published for research
//! use). Files used:
//!
//! | propeller            | static file                       | advance-ratio file (rpm)        |
//! |----------------------|-----------------------------------|---------------------------------|
//! | APC 10x4.7 Slow Flyer| `apcsf_10x4.7_static_kt0835.txt`  | `apcsf_10x4.7_rd0840_6020.txt`  |
//! | APC 10x7 Thin Elec.  | `apce_10x7_static_pg0811.txt`     | `apce_10x7_pg0816_6015.txt`     |
//! | APC 9x6 Thin Elec.   | `apce_9x6_static_rd0987.txt`      | `apce_9x6_rd0992_6015.txt`      |
//! | APC 11x4.7 Slow Flyer| `apcsf_11x4.7_static_pg0526.txt`  | `apcsf_11x4.7_pg0532_6006.txt`  |
//! | APC 9x4.7 Slow Flyer | `apcsf_9x4.7_static_kt1032.txt`   | `apcsf_9x4.7_kt1035_6029.txt`   |
//!
//! The model is used exactly as the app uses it: two blades, the nominal diameter and pitch,
//! and the project's default figure of merit ([`FM_DEFAULT`]); it is **not** tuned to these
//! propellers. The tolerances below describe the deviation that was found; they are reported
//! in `docs/accuracy.md` and must not be tightened by tuning the model to this data.

use werseus_uav_calc::physics::constants::INCH;
use werseus_uav_calc::propcurves::model::Propeller;

/// Default figure of merit of a new project (`Project::default().fm`).
const FM_DEFAULT: f64 = 0.65;

struct Prop {
    name: &'static str,
    d_in: f64,
    pitch_in: f64,
    /// Static (rpm, CT, CP) near 5000 rpm.
    static_pt: (f64, f64, f64),
    /// (J, CT, CP, eta) at about 6000 rpm.
    j_pts: &'static [(f64, f64, f64, f64)],
}

const PROPS: [Prop; 4] = [
    Prop {
        name: "APC 10x4.7SF",
        d_in: 10.0,
        pitch_in: 4.7,
        static_pt: (5147.0, 0.1237, 0.0500),
        j_pts: &[
            (0.408, 0.0624, 0.0397, 0.641),
            (0.458, 0.0519, 0.0366, 0.650),
            (0.507, 0.0405, 0.0331, 0.622),
            (0.551, 0.0296, 0.0297, 0.549),
            (0.601, 0.0160, 0.0254, 0.378),
            (0.652, 0.0017, 0.0207, 0.052),
        ],
    },
    Prop {
        name: "APC 10x7E",
        d_in: 10.0,
        pitch_in: 7.0,
        static_pt: (5011.0, 0.1071, 0.0529),
        j_pts: &[
            (0.408, 0.0842, 0.0531, 0.648),
            (0.504, 0.0656, 0.0476, 0.695),
            (0.576, 0.0486, 0.0397, 0.704),
            (0.647, 0.0341, 0.0318, 0.694),
            (0.717, 0.0213, 0.0243, 0.628),
            (0.795, 0.0068, 0.0152, 0.358),
        ],
    },
    Prop {
        name: "APC 9x6E",
        d_in: 9.0,
        pitch_in: 6.0,
        static_pt: (4963.0, 0.1145, 0.0514),
        j_pts: &[
            (0.451, 0.0677, 0.0472, 0.648),
            (0.503, 0.0551, 0.0416, 0.666),
            (0.560, 0.0439, 0.0360, 0.683),
            (0.612, 0.0344, 0.0310, 0.680),
            (0.670, 0.0241, 0.0255, 0.632),
            (0.745, 0.0105, 0.0173, 0.452),
        ],
    },
    Prop {
        name: "APC 11x4.7SF",
        d_in: 11.0,
        pitch_in: 4.7,
        static_pt: (4853.0, 0.1191, 0.0460),
        j_pts: &[
            (0.107, 0.1120, 0.0477, 0.250),
            (0.197, 0.0960, 0.0448, 0.422),
            (0.287, 0.0803, 0.0417, 0.553),
            (0.373, 0.0637, 0.0376, 0.632),
            (0.416, 0.0545, 0.0350, 0.647),
            (0.436, 0.0496, 0.0336, 0.644),
        ],
    },
];

fn model(p: &Prop) -> Propeller {
    Propeller::new(p.d_in * INCH, p.pitch_in * INCH, 2, FM_DEFAULT)
}

/// Model (CT, CP, eta) at advance ratio `j` (rotation 1 rev/s, so V = J D).
fn at_j(m: &Propeller, j: f64) -> (f64, f64, f64) {
    let v = j * m.diameter_m;
    let (ct, cp) = m.coefficients(v, 1.0);
    (ct, cp, m.efficiency(v, 1.0))
}

/// Figure of merit from static coefficients, `FM = CT^1.5 sqrt(2 / pi) / CP` (ideal
/// actuator-disk power `T^1.5 / sqrt(2 rho A)` over the shaft power, in coefficient form).
fn fm(ct: f64, cp: f64) -> f64 {
    ct.powf(1.5) * (2.0 / std::f64::consts::PI).sqrt() / cp
}

#[test]
fn static_coefficients_against_uiuc() {
    eprintln!("prop            CT uiuc  CT model   CP uiuc  CP model   FM uiuc  FM model");
    for p in &PROPS {
        let m = model(p);
        let (_, ct_u, cp_u) = p.static_pt;
        let (ct_m, cp_m) = m.coefficients(0.0, 1.0);
        eprintln!(
            "{:<15} {ct_u:>7.4}  {ct_m:>8.4}   {cp_u:>7.4}  {cp_m:>8.4}   {:>7.3}  {:>8.3}",
            p.name,
            fm(ct_u, cp_u),
            fm(ct_m, cp_m)
        );
        // Found: the model's static CT is the fixed 0.10 of the hover-rpm estimate, 5-19 %
        // below these APC props (0.107-0.124 at about 5000 rpm).
        assert!(
            (0.78..=0.95).contains(&(ct_m / ct_u)),
            "{} CT {ct_m} vs {ct_u}",
            p.name
        );
        // Found: static CP 16-27 % low (follows from the low CT at the default FM).
        assert!(
            (0.70..=0.90).contains(&(cp_m / cp_u)),
            "{} CP {cp_m} vs {cp_u}",
            p.name
        );
        // The default figure of merit 0.65 is within 0.13 of the measured 0.53-0.71.
        assert!(
            (fm(ct_m, cp_m) - fm(ct_u, cp_u)).abs() <= 0.13,
            "{} FM",
            p.name
        );
    }
}

#[test]
fn advance_ratio_curves_against_uiuc() {
    for p in &PROPS {
        let m = model(p);
        eprintln!("{} (J0 = {:.3})", p.name, m.j0());
        eprintln!("   J     CT uiuc CT model  CP uiuc CP model  eta uiuc eta model");
        let (mut eta_u_max, mut eta_m_max) = (0.0f64, 0.0f64);
        let mut worst_working: f64 = 0.0;
        for &(j, ct_u, cp_u, eta_u) in p.j_pts {
            let (ct_m, cp_m, eta_m) = at_j(&m, j);
            eprintln!(
                "  {j:.3}  {ct_u:>7.4} {ct_m:>8.4}  {cp_u:>7.4} {cp_m:>8.4}  {eta_u:>8.3} {eta_m:>9.3}"
            );
            eta_u_max = eta_u_max.max(eta_u);
            eta_m_max = eta_m_max.max(eta_m);
            if j <= WORKING_J_FRAC * m.j0() {
                worst_working = worst_working.max((eta_m - eta_u).abs());
            }
        }
        let j_zero_u = zero_crossing(p.j_pts);
        eprintln!(
            "  peak eta: uiuc {eta_u_max:.3} model {eta_m_max:.3}; zero-thrust J: uiuc {j_zero_u:.3}              model {:.3} (ratio {:.2}); worst |d eta| for J <= {WORKING_J_FRAC} J0: {worst_working:.3}",
            m.j0(),
            j_zero_u / m.j0()
        );
        // Peak efficiency within 0.08 (found: -0.07 ... +0.02).
        assert!(
            (eta_m_max - eta_u_max).abs() <= 0.08,
            "{}: peak eta model {eta_m_max} vs uiuc {eta_u_max}",
            p.name
        );
        // Efficiency within 0.05 below 85 % of the model's zero-thrust advance ratio (found:
        // at most 0.041; the 10x4.7SF has no measured point in that range).
        assert!(
            worst_working <= 0.05,
            "{}: eta deviation {worst_working} in the working range",
            p.name
        );
        // KNOWN GAP (documented in docs/accuracy.md): the model puts zero thrust at the
        // nominal pitch / diameter, but these APC props still give thrust up to an advance
        // ratio 1.19-1.49 times higher (effective pitch above the nominal pitch, most for the
        // slow-flyer props). Near and above `J0` the model therefore under-predicts thrust
        // and efficiency strongly. If the propeller model is improved, update this check and
        // the accuracy notes together.
        let ratio = j_zero_u / m.j0();
        assert!(
            (1.15..=1.55).contains(&ratio),
            "{}: measured / model zero-thrust J = {ratio}",
            p.name
        );
    }
}

/// Advance ratios up to this fraction of the model's zero-thrust advance ratio count as the
/// propeller's working range (where cruise operating points lie).
const WORKING_J_FRAC: f64 = 0.85;

/// Measured advance ratio where CT crosses zero (or the last point if it never does).
fn zero_crossing(pts: &[(f64, f64, f64, f64)]) -> f64 {
    for w in pts.windows(2) {
        let (j0, c0, ..) = w[0];
        let (j1, c1, ..) = w[1];
        if c0 > 0.0 && c1 <= 0.0 {
            return j0 + (j1 - j0) * c0 / (c0 - c1);
        }
    }
    let (j, ct, ..) = pts[pts.len() - 1];
    let (jp, ctp, ..) = pts[pts.len() - 2];
    // Extrapolate the last two points linearly to CT = 0.
    j + (j - jp) * ct / (ctp - ct)
}

/// APC 9x4.7 Slow Flyer, kept out of [`PROPS`] so the four-prop checks above stay as found.
/// Static point from `apcsf_9x4.7_static_kt1032.txt`, advance-ratio points from
/// `apcsf_9x4.7_kt1035_6029.txt` (about 6000 rpm).
const APCSF_9X4_7: Prop = Prop {
    name: "APC 9x4.7SF",
    d_in: 9.0,
    pitch_in: 4.7,
    static_pt: (4942.0, 0.1175, 0.0481),
    j_pts: &[
        (0.105, 0.1065, 0.0466, 0.240),
        (0.216, 0.0899, 0.0441, 0.441),
        (0.321, 0.0726, 0.0410, 0.568),
        (0.404, 0.0564, 0.0371, 0.614),
        (0.512, 0.0308, 0.0299, 0.528),
    ],
};

#[test]
fn apcsf_9x4_7_against_uiuc() {
    let p = &APCSF_9X4_7;
    let m = model(p);
    let (rpm_u, ct_u, cp_u) = p.static_pt;
    let (ct_m, cp_m) = m.coefficients(0.0, 1.0);
    eprintln!(
        "{} static ({rpm_u:.0} rpm): CT uiuc {ct_u:.4} model {ct_m:.4} ({:+.1} %), CP uiuc {cp_u:.4} model {cp_m:.4} ({:+.1} %), FM uiuc {:.3} model {:.3}",
        p.name,
        pct(ct_m, ct_u),
        pct(cp_m, cp_u),
        fm(ct_u, cp_u),
        fm(ct_m, cp_m)
    );
    // Same static thresholds as `static_coefficients_against_uiuc`.
    assert!(
        (0.78..=0.95).contains(&(ct_m / ct_u)),
        "{} CT {ct_m} vs {ct_u}",
        p.name
    );
    assert!(
        (0.70..=0.90).contains(&(cp_m / cp_u)),
        "{} CP {cp_m} vs {cp_u}",
        p.name
    );
    assert!(
        (fm(ct_m, cp_m) - fm(ct_u, cp_u)).abs() <= 0.13,
        "{} FM",
        p.name
    );

    // Forward flight: reported only, no thresholds (the model is not tuned to this prop).
    eprintln!("{} (J0 = {:.3})", p.name, m.j0());
    eprintln!(
        "   J     CT uiuc CT model    dCT %  CP uiuc CP model    dCP %  eta uiuc eta model  d eta"
    );
    for &(j, ct_u, cp_u, eta_u) in p.j_pts {
        let (ct_m, cp_m, eta_m) = at_j(&m, j);
        eprintln!(
            "  {j:.3}  {ct_u:>7.4} {ct_m:>8.4} {:>+8.1}  {cp_u:>7.4} {cp_m:>8.4} {:>+8.1}  {eta_u:>8.3} {eta_m:>9.3} {:>+6.3}",
            pct(ct_m, ct_u),
            pct(cp_m, cp_u),
            eta_m - eta_u
        );
    }
    eprintln!(
        "  zero-thrust J: uiuc {:.3} (extrapolated) model {:.3}",
        zero_crossing(p.j_pts),
        m.j0()
    );
}

/// Relative deviation of `model` from `measured` in percent.
fn pct(model: f64, measured: f64) -> f64 {
    100.0 * (model - measured) / measured
}
