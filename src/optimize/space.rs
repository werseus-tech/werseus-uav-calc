// SPDX-License-Identifier: AGPL-3.0-or-later
//! Requirements, search space and how a design vector is written into a trial project.
//!
//! # Mass scaling rules
//!
//! The project stores most masses as fixed numbers, so a sweep needs explicit rules for the
//! parts whose size follows the design vector. Everything not listed keeps the user's value
//! (avionics, fuselage and tail lump, flight controller, misc).
//!
//! * **Wing (fixed wing)**: area `S = b^2 / AR`. The shell mass follows the area through the
//!   existing shell model; the spar length follows the span with the wing planner's rule
//!   `l_spar = 0.8125 b` ([`SPAR_SPAN_RATIO`]). The spar tube size is kept, so a long, heavy wing
//!   eventually fails the existing spar stress check (that is what limits the span). The tail
//!   areas are re-sized to the tail-volume requirement, as the wing planner does; the tail mass
//!   stays inside the fuselage lump.
//! * **Battery**: library cells only. Pack mass = cells x cell mass x pack overhead (the existing
//!   battery model), i.e. linear in watt-hours for a given cell.
//! * **Motor**: rated electrical power `P` per motor = the model's peak electrical power (static
//!   thrust or design climb, whichever is larger) times the motor margin. For a fixed wing the
//!   swept T/W is the *minimum* static thrust: the motor is wound so that the full-throttle
//!   pitch speed is at least `FW_MIN_PITCH_SPEED_RATIO` times the cruise speed (see
//!   `propcurves::setup`), so a large, slowly turning propeller gets the bigger (heavier) motor
//!   it really needs and the written T/W is raised to match. The rated power is never below
//!   the full-throttle power of the matched motor (`propcurves`) times the motor margin.
//!   Mass `m = 10 g + max(P / 4.5 W/g, Q * 250 g/Nm)` ([`MOTOR_BASE_G`], [`MOTOR_W_PER_G`],
//!   [`MOTOR_G_PER_NM`]), with `Q` the full-throttle static shaft torque times the motor
//!   margin: typical hobby outrunners handle 3.5-6 W of continuous electrical power per gram
//!   (heat limit) and about 4 Nm of torque per kg (magnet and copper limit). A big, slowly
//!   turning propeller needs the same power at a higher torque, so it gets a heavier, lower-KV
//!   motor.
//! * **ESC**: current rating `I = P / V_pack`, mass `4 g + 0.6 g/A`.
//! * **Propeller**: `0.2 g per square inch` of diameter (a 10 inch prop is about 20 g).
//! * **Fixed wing propulsion lump** = motor + ESC + propeller + 25 g for mount, wiring and spinner.
//! * **Multirotor frame**: by default the user's frame is kept and the rotor diameter is
//!   limited by it (prop-to-prop clearance, checked as [`super::eval::Limit::Clearance`]; the
//!   default search range stops at the largest rotor that fits, see [`frame_max_prop_m`]).
//!   Only with [`Requirements::allow_frame_resize`] the frame diameter scales with
//!   `(D_prop + clearance)` relative to the user's frame (same geometry style, the rotors keep
//!   their spacing ratio); the frame mass
//!   scales with the square of the size ([`FRAME_SIZE_EXPONENT`]): arms get longer and need a
//!   stiffer section, the centre plate grows. The centre plate radius, a manual arm length and
//!   the positions of the component list scale with the frame too; the battery, ESC and payload
//!   rows of the component list get the new masses so the centre-of-gravity check stays valid.
//! * **Multirotor motor**: the full-throttle power per motor follows from the hover power by
//!   momentum theory, `P_max = P_hover (T_max / T_hover)^1.5`, so no new propeller formula is
//!   introduced; the full-throttle torque follows from that power and the rotation speed of the
//!   static thrust relation. Motor, ESC and prop masses then use the rules above.
//!
//! When the new masses push a fixed wing's static margin out of its band, the battery is slid
//! to the target centre of gravity with the existing balance solver (what a builder does);
//! otherwise the user's battery position is kept.
use super::prop_catalog::{self, CatalogProp, UserProp};
use crate::calc::custom_battery::BatterySourceKind;
use crate::calc::geometry::TailKind;
use crate::calc::{Library, Model, evaluate};
use crate::project::{DroneType, Project};

pub use crate::calc::presets::frame::SPAR_SPAN_RATIO;
pub use crate::physics::constants::INCH;
use crate::project::MrComponent;

/// Accepted wing span range [m] (UI bounds and evaluator validation).
pub const SPAN_BOUNDS_M: (f64, f64) = (0.2, 10.0);
/// Accepted aspect ratio range.
pub const ASPECT_BOUNDS: (f64, f64) = (2.0, 30.0);
/// Accepted fixed-wing static thrust-to-weight range.
pub const TW_BOUNDS_FW: (f64, f64) = (0.2, 3.0);
/// Accepted multirotor total thrust-to-weight range.
pub const TW_BOUNDS_MR: (f64, f64) = (1.0, 6.0);
/// Accepted propeller diameter range [inch].
pub const PROP_BOUNDS_IN: (f64, f64) = (2.0, 40.0);
/// Accepted pitch / diameter range.
pub const PITCH_RATIO_BOUNDS: (f64, f64) = (0.2, 1.5);
pub const MOTOR_BASE_G: f64 = 10.0;
pub const MOTOR_W_PER_G: f64 = 4.5;
/// Motor mass per Nm of rated shaft torque [g/Nm] (about 4 Nm per kg).
pub const MOTOR_G_PER_NM: f64 = 250.0;
pub const ESC_BASE_G: f64 = 4.0;
pub const ESC_G_PER_A: f64 = 0.6;
pub const PROP_G_PER_IN2: f64 = 0.2;
/// Fixed-wing motor mount, wiring and spinner.
pub const FW_MOUNT_G: f64 = 25.0;
/// Multirotor frame mass grows with (frame size)^this.
pub const FRAME_SIZE_EXPONENT: f64 = 2.0;
/// Upper bound of the number of grid points one sweep may evaluate.
pub const MAX_GRID: usize = 40_000;
/// Mass / motor sizing passes (the motor depends on the mass and the mass on the motor).
const MASS_PASSES: usize = 4;

/// Number of design-vector dimensions (see the `DIM_*` constants).
pub const DIMS: usize = 8;
pub const DIM_SPAN: usize = 0;
pub const DIM_ASPECT: usize = 1;
pub const DIM_CELL: usize = 2;
pub const DIM_SERIES: usize = 3;
pub const DIM_PARALLEL: usize = 4;
pub const DIM_TW: usize = 5;
pub const DIM_PROP: usize = 6;
pub const DIM_PITCH: usize = 7;

/// Grid index of a candidate, one entry per dimension.
pub type GridIdx = [u16; DIMS];

/// Which search space applies to a vehicle type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    FixedWing,
    Multirotor,
}

impl Family {
    /// `None`: the type is not supported by the optimizer yet (VTOL).
    pub fn of(dt: DroneType) -> Option<Family> {
        match dt {
            DroneType::FixedWingConventional
            | DroneType::FixedWingVTail
            | DroneType::FlyingWing => Some(Family::FixedWing),
            DroneType::Multirotor => Some(Family::Multirotor),
            DroneType::VtolQuadplane => None,
        }
    }
}

/// Mission requirements entered by the user.
#[derive(Clone, Debug, PartialEq)]
pub struct Requirements {
    /// Minimum flight time [min] (cruise for fixed wing, hover for multirotor).
    pub endurance_min: f64,
    /// Maximum take-off mass [kg].
    pub mtow_max_kg: f64,
    /// Maximum cost [USD] with the price table.
    pub cost_max_usd: f64,
    /// Payload carried by every candidate [kg].
    pub payload_kg: f64,
    /// Multirotor: let the frame grow (or shrink) with the rotor diameter. Off: the user's
    /// frame is kept and only rotors that fit it are accepted.
    pub allow_frame_resize: bool,
}

/// Evenly spaced real values from `lo` to `hi` (inclusive).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Range {
    pub lo: f64,
    pub hi: f64,
    pub steps: u32,
}

impl Range {
    pub fn new(lo: f64, hi: f64, steps: u32) -> Self {
        Range { lo, hi, steps }
    }

    /// Clamp both ends into `bounds` (non-finite ends go to the lower bound).
    pub fn clamp_to(&mut self, bounds: (f64, f64)) {
        let c = |x: f64| {
            if x.is_finite() {
                x.clamp(bounds.0, bounds.1)
            } else {
                bounds.0
            }
        };
        self.lo = c(self.lo);
        self.hi = c(self.hi);
    }

    pub fn values(&self) -> Vec<f64> {
        let (lo, hi) = if self.lo <= self.hi {
            (self.lo, self.hi)
        } else {
            (self.hi, self.lo)
        };
        let n = self.steps.max(1);
        if n == 1 || (hi - lo).abs() < 1e-12 {
            return vec![lo];
        }
        (0..n)
            .map(|i| lo + (hi - lo) * i as f64 / (n - 1) as f64)
            .collect()
    }
}

/// Inclusive integer range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IntRange {
    pub lo: u32,
    pub hi: u32,
}

impl IntRange {
    pub fn values(&self) -> Vec<u32> {
        let lo = self.lo.min(self.hi).max(1);
        let hi = self.lo.max(self.hi).max(1);
        (lo..=hi).collect()
    }
}

/// The swept ranges.
#[derive(Clone, Debug, PartialEq)]
pub struct SearchSpace {
    /// Wing span [m] (fixed wing).
    pub span_m: Range,
    /// Aspect ratio (fixed wing).
    pub aspect: Range,
    /// Library cell names.
    pub cells: Vec<String>,
    pub series: IntRange,
    pub parallel: IntRange,
    /// Fixed wing: static thrust / weight. Multirotor: total full-throttle thrust / weight.
    pub tw: Range,
    /// Propeller diameter filter [inch] applied to catalog entries.
    pub prop_d_in: Range,
    /// Pitch / diameter filter applied to fixed-wing catalog entries (ignored for multirotor).
    pub pitch_ratio: Range,
    /// User-added propeller sizes from the project (`opt_user_props`), included in the sweep.
    pub user_props: Vec<CatalogProp>,
}

/// One concrete candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct Design {
    pub span_m: f64,
    pub aspect: f64,
    pub cell: String,
    pub series: u32,
    pub parallel: u32,
    pub tw: f64,
    pub prop_d_m: f64,
    pub pitch_m: f64,
    pub prop_blades: u32,
    pub prop_label: String,
}

impl Design {
    pub fn wing_area(&self) -> f64 {
        self.span_m * self.span_m / self.aspect.max(1e-6)
    }

    /// True when every swept value of this family is finite and inside the accepted bounds;
    /// anything else (zero or negative sizes, NaN) must never be evaluated as a real design.
    pub fn in_bounds(&self, fam: Family) -> bool {
        let inside = |x: f64, b: (f64, f64)| x.is_finite() && x >= b.0 - 1e-9 && x <= b.1 + 1e-9;
        let common = inside(self.tw, tw_bounds(fam))
            && inside(self.prop_d_m / INCH, PROP_BOUNDS_IN)
            && self.series >= 1
            && self.parallel >= 1;
        match fam {
            Family::FixedWing => {
                common
                    && inside(self.span_m, SPAN_BOUNDS_M)
                    && inside(self.aspect, ASPECT_BOUNDS)
                    && inside(self.pitch_m / self.prop_d_m, PITCH_RATIO_BOUNDS)
            }
            Family::Multirotor => common,
        }
    }
}

/// Accepted thrust-to-weight range of a family.
pub fn tw_bounds(fam: Family) -> (f64, f64) {
    match fam {
        Family::FixedWing => TW_BOUNDS_FW,
        Family::Multirotor => TW_BOUNDS_MR,
    }
}

fn round_to(x: f64, step: f64) -> f64 {
    (x / step).round() * step
}

/// The user's cell first (when it is a library cell), then the cells with the highest
/// specific energy, `count` names in total.
pub fn default_cells(p: &Project, lib: &Library, count: usize) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    if p.battery_source == BatterySourceKind::Library
        && lib.cells.iter().any(|c| c.name == p.cell_name)
    {
        out.push(p.cell_name.clone());
    }
    let mut by_energy: Vec<_> = lib.cells.iter().collect();
    by_energy.sort_by(|a, b| b.wh_per_kg().total_cmp(&a.wh_per_kg()));
    for c in by_energy {
        if out.len() >= count {
            break;
        }
        if !out.contains(&c.name) {
            out.push(c.name.clone());
        }
    }
    out
}

/// Largest rotor diameter [m] that fits the user's multirotor frame with the project's
/// prop-to-prop clearance (the same rule as the main multirotor check).
pub fn frame_max_prop_m(p: &Project) -> f64 {
    use crate::calc::multirotor::{adjacent_spacing, max_prop_diameter};
    let s_adj = adjacent_spacing(
        p.mr_frame_size,
        p.mr_arm_count,
        p.mr_layout,
        p.mr_h_lx,
        p.mr_h_wy,
    );
    max_prop_diameter(s_adj, p.mr_prop_clearance.max(0.0))
}

impl SearchSpace {
    /// A modest default grid around the user's current design, with the user's multirotor
    /// frame kept (see [`Self::default_for_with`]).
    pub fn default_for(p: &Project, lib: &Library) -> Self {
        Self::default_for_with(p, lib, false)
    }

    /// A modest default grid around the user's current design. Without `allow_frame_resize`
    /// the multirotor rotor range stops at the largest whole-inch rotor that fits the frame.
    pub fn default_for_with(p: &Project, lib: &Library, allow_frame_resize: bool) -> Self {
        let fam = Family::of(p.drone_type).unwrap_or(Family::FixedWing);
        let s0 = p.n_series.max(1);
        let p0 = p.n_parallel.max(1);
        let series = IntRange {
            lo: s0.saturating_sub(1).max(2),
            hi: (s0 + 2).min(12),
        };
        let parallel = IntRange {
            lo: p0.saturating_sub(1).max(1),
            hi: (p0 + 1).min(8),
        };
        let cells = default_cells(p, lib, 2);
        let user_props: Vec<CatalogProp> = p
            .opt_user_props
            .iter()
            .filter_map(CatalogProp::from_user)
            .collect();
        match fam {
            Family::FixedWing => {
                let b0 = if p.b.is_finite() && p.b > 0.1 {
                    p.b
                } else {
                    1.6
                };
                let ar0 = if p.s.is_finite() && p.s > 1e-3 {
                    b0 * b0 / p.s
                } else {
                    8.0
                };
                let d0 = (p.d_prop / INCH).round().max(4.0);
                SearchSpace {
                    span_m: Range::new(round_to(0.8 * b0, 0.05), round_to(1.3 * b0, 0.05), 4),
                    aspect: Range::new(
                        round_to((ar0 - 2.0).max(4.0), 0.5),
                        round_to(ar0 + 3.0, 0.5),
                        3,
                    ),
                    cells,
                    series,
                    parallel,
                    // The lower end is the hand-launch minimum checked by the evaluator.
                    tw: Range::new(0.5, 0.9, 3),
                    prop_d_in: Range::new((d0 - 2.0).max(4.0), d0 + 2.0, 1),
                    pitch_ratio: Range::new(0.5, 0.8, 1),
                    user_props,
                }
            }
            Family::Multirotor => {
                let d0 = (p.mr_d_prop / INCH).round().max(3.0);
                let mut prop_d_in = Range::new((d0 - 2.0).max(3.0), d0 + 2.0, 1);
                let fit_in = ((frame_max_prop_m(p) / INCH) * 10.0 + 1e-9).floor() / 10.0;
                if !allow_frame_resize && fit_in.is_finite() && fit_in >= PROP_BOUNDS_IN.0 {
                    let hi = prop_d_in.hi.min(fit_in);
                    let lo = prop_d_in.lo.min(hi);
                    prop_d_in = Range::new(lo, hi, 1);
                }
                SearchSpace {
                    span_m: Range::new(0.0, 0.0, 1),
                    aspect: Range::new(0.0, 0.0, 1),
                    cells,
                    series,
                    parallel: IntRange {
                        lo: parallel.lo,
                        hi: (p0 + 2).min(8),
                    },
                    // Hover at no more than 70 % throttle needs a T/W of about 2.
                    tw: Range::new(2.0, 3.2, 3),
                    prop_d_in,
                    pitch_ratio: Range::new(0.0, 0.0, 1),
                    user_props,
                }
            }
        }
    }

    /// Refresh the sweep's custom propeller list from the project.
    pub fn sync_user_props(&mut self, user_props: &[UserProp]) {
        self.user_props = user_props
            .iter()
            .filter_map(CatalogProp::from_user)
            .collect();
    }

    /// Catalog and user propellers matching `fam` and the configured diameter / pitch-ratio
    /// filters, sorted by diameter then pitch.
    pub fn matching_props(&self, fam: Family) -> Vec<CatalogProp> {
        let pitch_filter = match fam {
            Family::FixedWing => Some((self.pitch_ratio.lo, self.pitch_ratio.hi)),
            Family::Multirotor => None,
        };
        prop_catalog::matching_catalog(
            fam,
            (self.prop_d_in.lo, self.prop_d_in.hi),
            pitch_filter,
            &self.user_props,
        )
    }

    fn axes(&self, fam: Family) -> [usize; DIMS] {
        let fw = fam == Family::FixedWing;
        let one = |n: usize, used: bool| if used { n.max(1) } else { 1 };
        [
            one(self.span_m.values().len(), fw),
            one(self.aspect.values().len(), fw),
            self.cells.len(),
            self.series.values().len(),
            self.parallel.values().len(),
            self.tw.values().len(),
            self.matching_props(fam).len(),
            // Pitch is fixed per catalog propeller entry on DIM_PROP.
            1,
        ]
    }

    /// Number of grid points (saturating).
    pub fn size(&self, fam: Family) -> usize {
        self.axes(fam)
            .iter()
            .fold(1usize, |a, &n| a.saturating_mul(n))
    }

    /// All grid points with their indices. Empty when any axis is empty.
    pub fn enumerate(&self, fam: Family) -> Vec<(GridIdx, Design)> {
        let fw = fam == Family::FixedWing;
        let spans = if fw { self.span_m.values() } else { vec![0.0] };
        let aspects = if fw { self.aspect.values() } else { vec![0.0] };
        let series = self.series.values();
        let parallel = self.parallel.values();
        let tws = self.tw.values();
        let props = self.matching_props(fam);
        if props.is_empty() {
            return Vec::new();
        }
        let mut out = Vec::with_capacity(self.size(fam).min(MAX_GRID));
        for (i0, &b) in spans.iter().enumerate() {
            for (i1, &ar) in aspects.iter().enumerate() {
                for (i2, cell) in self.cells.iter().enumerate() {
                    for (i3, &s) in series.iter().enumerate() {
                        for (i4, &par) in parallel.iter().enumerate() {
                            for (i5, &tw) in tws.iter().enumerate() {
                                for (i6, prop) in props.iter().enumerate() {
                                    let d = prop.diameter_in * INCH;
                                    let pitch = prop.pitch_in * INCH;
                                    let idx = [i0, i1, i2, i3, i4, i5, i6, 0]
                                        .map(|i| i.min(u16::MAX as usize) as u16);
                                    out.push((
                                        idx,
                                        Design {
                                            span_m: b,
                                            aspect: ar,
                                            cell: cell.clone(),
                                            series: s,
                                            parallel: par,
                                            tw,
                                            prop_d_m: d,
                                            pitch_m: pitch,
                                            prop_blades: prop.blades,
                                            prop_label: prop.label.clone(),
                                        },
                                    ));
                                }
                            }
                        }
                    }
                }
            }
        }
        out
    }
}

/// A trial project with its evaluated model.
#[derive(Clone)]
pub struct Trial {
    pub project: Project,
    pub model: Model,
}

/// Motor mass [kg] from its rated electrical power [W] and rated shaft torque [Nm]: the
/// larger of the heat-limited (power) and the torque-limited size.
pub fn motor_mass_kg(p_rated_w: f64, q_rated_nm: f64) -> f64 {
    let by_power = p_rated_w.max(0.0) / MOTOR_W_PER_G;
    let by_torque = if q_rated_nm.is_finite() {
        q_rated_nm.max(0.0) * MOTOR_G_PER_NM
    } else {
        0.0
    };
    (MOTOR_BASE_G + by_power.max(by_torque)) / 1000.0
}

/// ESC mass [kg] from its current rating [A].
pub fn esc_mass_kg(i_a: f64) -> f64 {
    (ESC_BASE_G + ESC_G_PER_A * i_a.max(0.0)) / 1000.0
}

/// Propeller mass [kg] from its diameter [m].
pub fn prop_mass_kg(d_m: f64) -> f64 {
    let d_in = d_m / INCH;
    PROP_G_PER_IN2 * d_in * d_in / 1000.0
}

/// Rated electrical power of one motor [W] for an evaluated project: the installed power
/// (fixed wing) or the momentum-theory full-throttle power times the motor margin
/// (multirotor). Used for cost and display, for candidates and for the user's own design alike.
pub fn rated_power_w(p: &Project, m: &Model) -> f64 {
    match Family::of(p.drone_type) {
        Some(Family::Multirotor) => mr_full_power_w(m, p.mr_t_max_motor) * p.motor_margin,
        _ => p.p_max_elec,
    }
}

/// Full-throttle electrical power per multirotor motor [W] at thrust `t_max_n`, scaled from the
/// model's hover point with momentum theory (`P ~ T^1.5` at a fixed figure of merit).
pub fn mr_full_power_w(m: &Model, t_max_n: f64) -> f64 {
    let t_h = m.mr.t_hover_motor;
    if !(t_h.is_finite() && t_h > 0.0 && t_max_n.is_finite() && t_max_n > 0.0) {
        return 0.0;
    }
    m.mr.p_elec_motor * (t_max_n / t_h).powf(1.5)
}

fn size_fixed_wing(t: &mut Project, m: &Model, tw_min: f64) {
    let ok = |x: f64| x.is_finite() && x > 0.0;
    match t.tail_kind {
        TailKind::Conventional => {
            if ok(m.tail.s_h_req) && ok(m.tail.s_v_req) {
                t.s_h = m.tail.s_h_req;
                t.s_v = m.tail.s_v_req;
            }
        }
        TailKind::VTail => {
            if ok(m.tail.s_vtail_req) {
                t.s_vtail = m.tail.s_vtail_req;
            }
        }
        TailKind::FlyingWing => {}
    }
    // The motor is wound for the cruise speed as well as for the static thrust, so the real
    // static T/W is the larger of the swept minimum and the cruise-sized one. Writing it back
    // makes the main model size the motor power (and mass) for the propeller it really drives.
    if let Some(t_cruise) = crate::propcurves::setup::fw_cruise_sized_static_thrust(t, m) {
        if ok(m.weight.w) {
            t.tw_static = tw_min.max(t_cruise / m.weight.w);
        }
    }
    // Full-throttle static point of the motor matched to this propeller: its power sets the
    // lowest rating (a coarse pitch needs more static power than the closed-form estimate)
    // and its torque the torque-limited motor size.
    let margin = t.motor_margin.max(1.0);
    let (p_full, q_full) = crate::propcurves::build(t, m, &[Default::default(); 2])
        .forward
        .map(|u| {
            let op = u.operating_point(1.0, 0.0);
            (u.n_motors as f64 * op.p_elec_w, op.torque_nm)
        })
        .unwrap_or((0.0, 0.0));
    let p_rated = m.prop.p_motor_suggest.max(p_full * margin);
    let v = m.weight.pack_voltage;
    if ok(p_rated) && ok(v) {
        t.p_max_elec = p_rated;
        t.m_propulsion = motor_mass_kg(p_rated, q_full * margin)
            + esc_mass_kg(p_rated / v)
            + prop_mass_kg(t.d_prop)
            + FW_MOUNT_G / 1000.0;
    }
}

fn fit_frame(t: &mut Project, base: &Project) {
    let old = base.mr_d_prop + base.mr_prop_clearance;
    let new = t.mr_d_prop + t.mr_prop_clearance;
    if !(old.is_finite() && old > 1e-3 && new.is_finite() && new > 1e-3) {
        return;
    }
    let ratio = new / old;
    t.mr_frame_size = base.mr_frame_size * ratio;
    if t.mr_h_lx > 0.0 && t.mr_h_wy > 0.0 {
        t.mr_h_lx = base.mr_h_lx * ratio;
        t.mr_h_wy = base.mr_h_wy * ratio;
    }
    t.mr_m_frame = base.mr_m_frame * ratio.powf(FRAME_SIZE_EXPONENT);
    t.mr_r_plate = base.mr_r_plate * ratio;
    if base.mr_arm_l_override > 0.0 {
        t.mr_arm_l_override = base.mr_arm_l_override * ratio;
    }
    for (c, b) in t.mr_components.iter_mut().zip(&base.mr_components) {
        c.x = b.x * ratio;
        c.y = b.y * ratio;
    }
}

/// True if a multirotor component row carries the default name of `key` in either language.
fn is_row(c: &MrComponent, key: &'static str) -> bool {
    use crate::i18n::{Lang, t_lang};
    let name = c.name.trim();
    [Lang::Tr, Lang::En]
        .iter()
        .any(|&l| name.eq_ignore_ascii_case(t_lang(key, l)))
}

/// Default component rows (battery, ESC group, payload) that the optimizer keeps in sync.
const SYNCED_ROWS: [&str; 3] = [
    "comp.default.battery",
    "comp.default.esc_group",
    "comp.default.camera_payload",
];

/// Default rows the optimizer cannot find in a multirotor component list (renamed by the
/// user): their masses are not updated by an applied design, so the centre-of-gravity check
/// may use stale values. Empty when the list is empty (the CG check then uses no rows).
pub fn unsynced_mr_rows(p: &Project) -> Vec<&'static str> {
    if p.mr_components.is_empty() {
        return Vec::new();
    }
    SYNCED_ROWS
        .into_iter()
        .filter(|k| !p.mr_components.iter().any(|c| is_row(c, k)))
        .collect()
}

/// Give the battery, ESC and payload rows of the multirotor component list the sized masses
/// (their positions are scaled by [`fit_frame`]), so the centre-of-gravity check is not stale.
fn sync_mr_components(t: &mut Project, m_battery: f64) {
    let (m_esc, m_payload) = (t.mr_m_esc_tot, t.m_payload);
    for c in &mut t.mr_components {
        if is_row(c, "comp.default.battery") && m_battery.is_finite() && m_battery > 0.0 {
            c.mass = m_battery;
        } else if is_row(c, "comp.default.esc_group") && m_esc.is_finite() && m_esc > 0.0 {
            c.mass = m_esc;
        } else if is_row(c, "comp.default.camera_payload") && m_payload.is_finite() {
            c.mass = m_payload.max(0.0);
        }
    }
}

fn size_multirotor(t: &mut Project, m: &Model, tw: f64) {
    let n = m.mr.n_motors.max(1) as f64;
    let t_max = tw * m.mr.w / n;
    let p_full = mr_full_power_w(m, t_max);
    let v = m.weight.pack_voltage;
    if !(t_max.is_finite() && t_max > 0.0 && p_full > 0.0 && v.is_finite() && v > 0.0) {
        return;
    }
    let margin = t.motor_margin.max(1.0);
    let p_rated = p_full * margin;
    // Full-throttle shaft torque: shaft power at the rotation speed of the static thrust.
    let ct0 = crate::propcurves::model::Propeller::new(
        t.mr_d_prop,
        t.effective_mr_pitch(),
        t.mr_prop_blades,
        t.fm,
    )
    .ct0;
    let n_full = crate::physics::rotor::rpm_from_thrust(t_max, m.atmo.rho, t.mr_d_prop, ct0)
        .unwrap_or(0.0)
        / 60.0;
    let p_shaft = p_full * t.eta_mot.clamp(0.3, 1.0) * t.eta_esc.clamp(0.3, 1.0);
    let q_full = if n_full > 0.0 {
        p_shaft / (2.0 * std::f64::consts::PI * n_full)
    } else {
        0.0
    };
    t.mr_t_max_motor = t_max;
    // Note: prop_mass_kg depends only on diameter (blade count is ignored in the mass estimate
    // to keep the existing mass scaling rule unchanged; blade count enters propcurves via `ct0`).
    t.mr_m_motor = motor_mass_kg(p_rated, q_full * margin) + prop_mass_kg(t.mr_d_prop);
    t.mr_m_esc_tot = n * esc_mass_kg(p_rated / v);
    sync_mr_components(t, m.weight.m_battery);
}

/// Write design `d` into a copy of `base` (see the module notes for the scaling rules) and
/// evaluate it. Unsupported vehicle types only get the battery and payload.
pub fn trial(base: &Project, req: &Requirements, d: &Design, lib: &Library) -> Trial {
    let mut t = base.clone();
    t.battery_source = BatterySourceKind::Library;
    t.cell_name = d.cell.clone();
    t.n_series = d.series;
    t.n_parallel = d.parallel;
    if req.payload_kg.is_finite() {
        t.m_payload = req.payload_kg.max(0.0);
    }
    match Family::of(base.drone_type) {
        Some(Family::FixedWing) => {
            t.b = d.span_m;
            t.s = d.wing_area();
            t.l_spar = SPAR_SPAN_RATIO * d.span_m;
            t.tw_static = d.tw;
            t.d_prop = d.prop_d_m;
            t.prop_pitch = d.pitch_m;
            if d.prop_blades >= 1 {
                t.prop_blades = d.prop_blades;
            }
            for _ in 0..MASS_PASSES {
                let m = evaluate(&t, lib);
                size_fixed_wing(&mut t, &m, d.tw);
            }
            // New masses move the centre of gravity. A builder re-balances by sliding the
            // battery, so do the same with the existing solver when the static margin left
            // its band (the user's placement is kept when it is still acceptable).
            let m = evaluate(&t, lib);
            if !m.stab.in_band {
                crate::calc::presets::stability::apply_battery_shift(&mut t.components, &m.stab);
            }
        }
        Some(Family::Multirotor) => {
            t.mr_d_prop = d.prop_d_m;
            if d.pitch_m.is_finite() && d.pitch_m > 0.0 {
                t.mr_prop_pitch = d.pitch_m;
            }
            if d.prop_blades >= 1 {
                t.mr_prop_blades = d.prop_blades;
            }
            if req.allow_frame_resize {
                fit_frame(&mut t, base);
            }
            for _ in 0..MASS_PASSES {
                let m = evaluate(&t, lib);
                size_multirotor(&mut t, &m, d.tw);
            }
        }
        None => {}
    }
    let model = evaluate(&t, lib);
    Trial { project: t, model }
}

/// The design vector that describes the user's current project.
pub fn design_of(p: &Project, m: &Model) -> Design {
    let mr = Family::of(p.drone_type) == Some(Family::Multirotor);
    let tw = if mr {
        let w = m.mr.w;
        if w > 0.0 {
            p.mr_t_max_motor * m.mr.n_motors as f64 / w
        } else {
            0.0
        }
    } else {
        p.tw_static
    };
    // Works for every battery source (a custom pack has no library cell count).
    let series = (m.weight.pack_voltage / m.cell.nominal_v.max(0.1))
        .round()
        .max(1.0) as u32;
    let parallel = (m.weight.n_cells / series).max(1);
    let prop_d_m = if mr { p.mr_d_prop } else { p.d_prop };
    let pitch_m = if mr {
        p.effective_mr_pitch()
    } else {
        p.prop_pitch
    };
    let prop_blades = if mr {
        p.mr_prop_blades.max(1)
    } else {
        p.effective_prop_blades()
    };
    let prop_label = prop_catalog::format_prop_label(prop_d_m / INCH, pitch_m / INCH, prop_blades);
    Design {
        span_m: if mr { 0.0 } else { p.b },
        aspect: if mr || p.s <= 0.0 {
            0.0
        } else {
            p.b * p.b / p.s
        },
        cell: m.cell.name.clone(),
        series,
        parallel,
        tw,
        prop_d_m,
        pitch_m,
        prop_blades,
        prop_label,
    }
}
