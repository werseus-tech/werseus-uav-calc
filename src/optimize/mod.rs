// SPDX-License-Identifier: AGPL-3.0-or-later
//! Design optimizer: sweeps wing, battery, motor class and propeller choices against mission
//! requirements and reports the feasible designs, their Pareto front (mass / endurance / cost)
//! and a plain-language explanation of the recommended design.
//!
//! Everything in this module is pure (no UI, no file access) so it can run on a worker thread
//! and be unit tested. The UI lives in `ui::optimizer`.
//!
//! # How a candidate is evaluated
//!
//! 1. [`space::trial`] copies the user's project and writes the candidate's design vector into
//!    it (span and aspect ratio, library cell, series / parallel count, thrust class, propeller
//!    diameter and pitch). The masses that depend on those choices are then re-sized with the
//!    explicit scaling rules documented in [`space`], iterating a few passes because the motor
//!    size depends on the take-off mass and vice versa.
//! 2. The existing closed-form model (`calc::evaluate`) supplies mass, aerodynamics, stall
//!    speed, structure margin and warnings.
//! 3. Endurance comes from the existing motor / propeller / battery model (`propcurves`): the
//!    propcurves module derives a motor matched to the propeller, pack voltage and static
//!    thrust of the candidate and solves the real part-throttle operating point at cruise
//!    (fixed wing) or hover (multirotor). That is how the motor class and the propeller choice
//!    genuinely change current, efficiency and flight time: an oversized motor cruises at low
//!    throttle where its no-load loss weighs more, a different diameter or pitch moves the
//!    propeller's advance ratio, a bigger diameter needs less static power, and so on. The main
//!    calculation tabs use constant efficiencies; the Endurance tab (Multirotor tab for hover)
//!    shows both values side by side and names the effects behind the difference.
//! 4. Cost comes from the editable rough price table in [`prices`].
//!
//! # Motor KV
//!
//! KV is not swept as a free variable. For a given propeller, pack voltage and thrust class
//! there is one matching KV; a mismatched winding only loses thrust (KV too low) or overloads
//! the motor (KV too high). The optimizer therefore sweeps the thrust (power) class and
//! reports the matching KV of each design, which is what a builder needs when shopping. For a
//! fixed wing the KV is also raised until the full-throttle pitch speed is at least
//! `propcurves::setup::FW_MIN_PITCH_SPEED_RATIO` times the cruise speed, so a large propeller
//! is not choked at cruise speed by a motor sized only for static thrust.
//!
//! # Limits
//!
//! Besides the user's requirements (flight time, mass, cost) every candidate must pass named
//! engineering limits (see [`eval::Limit`]): stall speed, spar strength, launch thrust at launch
//! speed and a hand-launch static T/W of at least [`eval::FW_MIN_STATIC_TW`], climb thrust at
//! the climb speed for the project's climb rate, multirotor hover throttle at most
//! [`eval::MAX_HOVER_THROTTLE`] with T/W at least [`eval::MR_MIN_TW`], battery and motor/ESC
//! current, sustained winding temperature, propeller tip speed, propeller size against the
//! fuselage and span, and a battery that stays inside the fuselage after re-balancing. The
//! limit that blocked or bounded a design is named in its explanation.
//!
//! # Vehicle types
//!
//! Fixed wing (conventional, V-tail) and flying wing share one search space (wing + battery +
//! motor + propeller); multirotors sweep battery, thrust class and rotor diameter (the user's
//! frame is kept and limits the rotor, unless frame resizing is allowed). VTOL quadplanes are not supported yet: their lift and cruise systems
//! would need two coupled propulsion sweeps.

pub mod apply;
pub mod eval;
pub mod explain;
pub mod pareto;
pub mod prices;
pub mod prop_catalog;
pub mod search;
pub mod space;

pub use apply::{Change, TOUCHED_FIELDS_FW, TOUCHED_FIELDS_MR, apply, preview};
pub use eval::{Check, Limit, Outcome};
pub use explain::{Line, explain};
pub use pareto::{Picks, Role};
pub use prices::{CostBreakdown, PriceTable};
pub use prop_catalog::{CatalogProp, PropCategory, UserProp, format_prop_label, standard_catalog};
pub use search::{Job, SweepError, SweepResult, run};
pub use space::{Design, Family, IntRange, Range, Requirements, SearchSpace};

#[cfg(test)]
mod tests;
