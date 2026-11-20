// SPDX-License-Identifier: AGPL-3.0-or-later
//! Writing a chosen design into the user's project.
//!
//! The design is rebuilt from the *current* project with [`super::space::trial`] (so edits made
//! after the sweep are respected) and only the fields the optimizer sizes are copied, following
//! the `apply_wing_plan` / `apply_battery` precedent. The simple-mode fields among them are
//! marked as customised so that `presets::sync` does not overwrite them on the next frame.
use super::space::{Design, Family, INCH, Requirements, trial};
use crate::calc::Library;
use crate::calc::custom_battery::BatterySourceKind;
use crate::calc::presets::Field;
use crate::project::Project;

/// Simple-mode fields an applied fixed-wing design owns.
pub const TOUCHED_FIELDS_FW: [Field; 6] = [
    Field::Payload,
    Field::Propulsion,
    Field::TwStatic,
    Field::DProp,
    Field::PropPitch,
    Field::PMaxElec,
];

/// Simple-mode fields an applied multirotor design owns.
pub const TOUCHED_FIELDS_MR: [Field; 8] = [
    Field::Payload,
    Field::MrDProp,
    Field::MrFrame,
    Field::MrRPlate,
    Field::MrMFrame,
    Field::MrMMotor,
    Field::MrMEsc,
    Field::MrTMax,
];

/// One row of the before / after table.
#[derive(Clone, Debug, PartialEq)]
pub struct Change {
    /// Row label (i18n key).
    pub key: &'static str,
    pub before: String,
    pub after: String,
}

fn num(x: f64, dec: usize) -> String {
    if x.is_finite() {
        format!("{x:.dec$}")
    } else {
        "—".into()
    }
}

fn battery_text(p: &Project) -> String {
    match p.battery_source {
        BatterySourceKind::Library => format!("{}S{}P {}", p.n_series, p.n_parallel, p.cell_name),
        BatterySourceKind::CustomPack => p.custom_pack.name.clone(),
        BatterySourceKind::CustomCell => {
            format!("{}S{}P {}", p.n_series, p.n_parallel, p.custom_cell.name)
        }
        BatterySourceKind::GenericTemplate => {
            format!("{}S{}P {}", p.n_series, p.n_parallel, p.generic_cell.name)
        }
    }
}

/// Copy the optimizer-sized fields of `after` into `p` and protect them from simple-mode sync.
pub fn apply(p: &mut Project, after: &Project) {
    p.battery_source = after.battery_source;
    p.cell_name = after.cell_name.clone();
    p.n_series = after.n_series;
    p.n_parallel = after.n_parallel;
    p.m_payload = after.m_payload;
    let fields: &[Field] = match Family::of(p.drone_type) {
        Some(Family::FixedWing) => {
            p.b = after.b;
            p.s = after.s;
            p.l_spar = after.l_spar;
            p.s_h = after.s_h;
            p.s_v = after.s_v;
            p.s_vtail = after.s_vtail;
            p.tw_static = after.tw_static;
            p.d_prop = after.d_prop;
            p.prop_pitch = after.prop_pitch;
            p.prop_blades = after.prop_blades;
            p.p_max_elec = after.p_max_elec;
            p.m_propulsion = after.m_propulsion;
            // Battery rows may have been slid to re-balance the aircraft.
            if p.components.len() == after.components.len() {
                for (c, a) in p.components.iter_mut().zip(&after.components) {
                    if c.link == crate::project::Link::Battery {
                        c.x = a.x;
                    }
                }
            }
            &TOUCHED_FIELDS_FW
        }
        Some(Family::Multirotor) => {
            p.mr_d_prop = after.mr_d_prop;
            p.mr_prop_pitch = after.mr_prop_pitch;
            p.mr_prop_blades = after.mr_prop_blades;
            p.mr_frame_size = after.mr_frame_size;
            p.mr_h_lx = after.mr_h_lx;
            p.mr_h_wy = after.mr_h_wy;
            p.mr_m_frame = after.mr_m_frame;
            p.mr_m_motor = after.mr_m_motor;
            p.mr_m_esc_tot = after.mr_m_esc_tot;
            p.mr_t_max_motor = after.mr_t_max_motor;
            p.mr_r_plate = after.mr_r_plate;
            p.mr_arm_l_override = after.mr_arm_l_override;
            // Component rows were moved with the frame and given the sized masses.
            if p.mr_components.len() == after.mr_components.len() {
                for (c, a) in p.mr_components.iter_mut().zip(&after.mr_components) {
                    c.mass = a.mass;
                    c.x = a.x;
                    c.y = a.y;
                }
            }
            &TOUCHED_FIELDS_MR
        }
        None => &[Field::Payload],
    };
    for &f in fields {
        if !p.simple.custom.contains(&f) {
            p.simple.custom.push(f);
        }
    }
}

/// Build the project that applying `d` would give, plus the before / after rows that differ.
pub fn preview(
    current: &Project,
    req: &Requirements,
    d: &Design,
    lib: &Library,
) -> (Project, Vec<Change>) {
    let t = trial(current, req, d, lib);
    let mut after = current.clone();
    apply(&mut after, &t.project);
    let a = &after;
    let c = current;
    let mut rows: Vec<Change> = Vec::new();
    let mut row = |key: &'static str, before: String, after: String| {
        if before != after {
            rows.push(Change { key, before, after });
        }
    };
    row(
        "opt.field.payload",
        num(c.m_payload, 3),
        num(a.m_payload, 3),
    );
    row("opt.field.battery", battery_text(c), battery_text(a));
    match Family::of(current.drone_type) {
        Some(Family::FixedWing) => {
            row("opt.field.span", num(c.b, 2), num(a.b, 2));
            row("opt.field.area", num(c.s, 3), num(a.s, 3));
            let ar = |p: &Project| if p.s > 0.0 { p.b * p.b / p.s } else { f64::NAN };
            row("opt.field.aspect", num(ar(c), 1), num(ar(a), 1));
            row("opt.field.spar", num(c.l_spar, 2), num(a.l_spar, 2));
            row("opt.field.s_h", num(c.s_h, 3), num(a.s_h, 3));
            row("opt.field.s_v", num(c.s_v, 3), num(a.s_v, 3));
            row("opt.field.s_vtail", num(c.s_vtail, 3), num(a.s_vtail, 3));
            row("opt.field.tw", num(c.tw_static, 2), num(a.tw_static, 2));
            row(
                "opt.field.prop_d",
                num(c.d_prop / INCH, 1),
                num(a.d_prop / INCH, 1),
            );
            row(
                "opt.field.pitch",
                num(c.prop_pitch / INCH, 1),
                num(a.prop_pitch / INCH, 1),
            );
            row(
                "opt.field.blades",
                c.effective_prop_blades().to_string(),
                a.effective_prop_blades().to_string(),
            );
            row(
                "opt.field.p_max",
                num(c.p_max_elec, 0),
                num(a.p_max_elec, 0),
            );
            row(
                "opt.field.m_prop",
                num(c.m_propulsion * 1000.0, 0),
                num(a.m_propulsion * 1000.0, 0),
            );
            let batt_x = |p: &Project| {
                p.components
                    .iter()
                    .find(|k| k.link == crate::project::Link::Battery)
                    .map_or(f64::NAN, |k| k.x * 1000.0)
            };
            row("opt.field.battery_x", num(batt_x(c), 0), num(batt_x(a), 0));
        }
        Some(Family::Multirotor) => {
            row(
                "opt.field.prop_d",
                num(c.mr_d_prop / INCH, 1),
                num(a.mr_d_prop / INCH, 1),
            );
            row(
                "opt.field.pitch",
                num(c.effective_mr_pitch() / INCH, 1),
                num(a.effective_mr_pitch() / INCH, 1),
            );
            row(
                "opt.field.blades",
                c.mr_prop_blades.max(1).to_string(),
                a.mr_prop_blades.max(1).to_string(),
            );
            row(
                "opt.field.frame",
                num(c.mr_frame_size * 1000.0, 0),
                num(a.mr_frame_size * 1000.0, 0),
            );
            row(
                "opt.field.r_plate",
                num(c.mr_r_plate * 1000.0, 0),
                num(a.mr_r_plate * 1000.0, 0),
            );
            row(
                "opt.field.arm_l",
                num(c.mr_arm_l_override * 1000.0, 0),
                num(a.mr_arm_l_override * 1000.0, 0),
            );
            row(
                "opt.field.m_frame",
                num(c.mr_m_frame * 1000.0, 0),
                num(a.mr_m_frame * 1000.0, 0),
            );
            row(
                "opt.field.m_motor",
                num(c.mr_m_motor * 1000.0, 0),
                num(a.mr_m_motor * 1000.0, 0),
            );
            row(
                "opt.field.m_esc",
                num(c.mr_m_esc_tot * 1000.0, 0),
                num(a.mr_m_esc_tot * 1000.0, 0),
            );
            row(
                "opt.field.t_max",
                num(c.mr_t_max_motor, 1),
                num(a.mr_t_max_motor, 1),
            );
        }
        None => {}
    }
    (after, rows)
}
