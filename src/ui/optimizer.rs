// SPDX-License-Identifier: AGPL-3.0-or-later
//! Design optimizer tab: mission requirements in, feasible designs, Pareto front, a
//! plain-language explanation and a confirmed one-click "apply to my design" out.
//!
//! The computation lives in `crate::optimize` and runs on a worker thread; this file only draws
//! the inputs and results and polls the worker. Simple mode (Basit) shows the requirements and
//! the top three suggestions; advanced mode (Gelişmiş) adds the search ranges, the price table,
//! the Pareto chart and the full table. The project is only changed after the confirmation
//! dialog, and the last apply can be undone from the tab.
use super::components::{self, NumberInput, Status, number_row, section_header};
use super::theme::{self, space};
use super::widgets::fmt;
use crate::calc::{Library, Model};
use crate::i18n::{t, tf};
use crate::optimize::eval::{self, Outcome};
use crate::optimize::explain::{self, Arg, Line};
use crate::optimize::pareto::{self, Role};
use crate::optimize::prop_catalog::{PropCategory, UserProp};
use crate::optimize::search::{self, Job, SweepError, SweepResult, library_snapshot};
use crate::optimize::space::{
    ASPECT_BOUNDS, Family, INCH, IntRange, MAX_GRID, PITCH_RATIO_BOUNDS, PROP_BOUNDS_IN, Range,
    Requirements, SPAN_BOUNDS_M, SearchSpace, tw_bounds,
};
use crate::optimize::{Change, PriceTable, apply, preview};
use crate::project::{DroneType, Project};
use egui::{DragValue, RichText, Ui};
use egui_plot::{Legend, MarkerShape, Plot, PlotPoint, Points};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, TryRecvError};

/// Rows shown in the Pareto table before it is cut.
const TABLE_ROWS: usize = 60;

struct Running {
    rx: Receiver<Result<SweepResult, SweepError>>,
    progress: Arc<AtomicUsize>,
    cancel: Arc<AtomicBool>,
    total: usize,
}

impl Drop for Running {
    /// A sweep whose state is thrown away (new vehicle type, new run) must not keep the worker
    /// threads busy in the background.
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

/// A design waiting for the user's confirmation.
struct Pending {
    after: Project,
    rows: Vec<Change>,
    /// Default multirotor component rows that were renamed, so their masses are not updated.
    unsynced: Vec<&'static str>,
    before: Outcome,
    predicted: Outcome,
}

#[derive(Clone, Debug)]
struct UserPropDraft {
    diameter_in: f64,
    pitch_in: f64,
    blades: u32,
    category: PropCategory,
}

impl Default for UserPropDraft {
    fn default() -> Self {
        Self {
            diameter_in: 10.0,
            pitch_in: 6.0,
            blades: 2,
            category: PropCategory::Both,
        }
    }
}

/// Tab state (not saved in the project file).
#[derive(Default)]
pub struct OptState {
    /// Vehicle type the inputs were prepared for; a different type resets the tab.
    dt: Option<DroneType>,
    req: Option<Requirements>,
    space: Option<SearchSpace>,
    prices: PriceTable,
    draft_prop: UserPropDraft,
    running: Option<Running>,
    result: Option<SweepResult>,
    error: Option<SweepError>,
    selected: Option<usize>,
    pending: Option<Pending>,
    undo: Option<Project>,
    message: Option<(Status, String)>,
    show_infeasible: bool,
}

fn n(x: f64, dec: usize) -> String {
    if x.is_finite() {
        fmt(x, dec)
    } else {
        "—".into()
    }
}

fn round_up(x: f64, step: f64) -> f64 {
    (x / step).ceil() * step
}

/// Requirements that the user's current design (just) meets, as a starting point.
/// `allow_frame_resize` is the user's choice and is carried over unchanged.
fn requirements_from(
    p: &Project,
    lib: &Library,
    prices: &PriceTable,
    allow_frame_resize: bool,
) -> Requirements {
    let probe = Requirements {
        endurance_min: 0.0,
        mtow_max_kg: f64::INFINITY,
        cost_max_usd: f64::INFINITY,
        payload_kg: p.m_payload,
        allow_frame_resize,
    };
    let b = eval::baseline(p, &probe, prices, lib);
    let end = if b.endurance_min.is_finite() && b.endurance_min > 1.0 {
        b.endurance_min.floor()
    } else {
        20.0
    };
    let mtow = if b.mtow_kg.is_finite() && b.mtow_kg > 0.0 {
        round_up(b.mtow_kg * 1.2, 0.1)
    } else {
        2.0
    };
    let cost = if b.cost.total.is_finite() {
        round_up(b.cost.total * 1.3, 10.0)
    } else {
        400.0
    };
    Requirements {
        endurance_min: end,
        mtow_max_kg: mtow,
        cost_max_usd: cost,
        payload_kg: p.m_payload.max(0.0),
        allow_frame_resize,
    }
}

fn line_text(l: &Line) -> String {
    let args: Vec<String> = l
        .args
        .iter()
        .map(|a| match a {
            Arg::Text(s) => s.clone(),
            Arg::Key(k) => t(k).to_string(),
        })
        .collect();
    tf(l.key, &args)
}

fn error_text(e: SweepError) -> String {
    match e {
        SweepError::Unsupported => t("opt.unsupported").to_string(),
        SweepError::TooLarge(k) => tf("opt.grid_too_large", &[k.to_string(), MAX_GRID.to_string()]),
        SweepError::Empty => t("opt.grid_empty").to_string(),
    }
}

/// Short description of the design vector; `frame` adds the multirotor frame size (shown when
/// the frame may be resized).
fn design_text(fam: Family, o: &Outcome, frame: bool) -> String {
    let d = &o.design;
    let batt = format!("{}S{}P", d.series, d.parallel);
    let prop = if !d.prop_label.is_empty() {
        d.prop_label.clone()
    } else {
        crate::optimize::format_prop_label(
            d.prop_d_m / INCH,
            d.pitch_m / INCH,
            d.prop_blades.max(2),
        )
    };
    match fam {
        Family::FixedWing => tf(
            "opt.design_fw",
            &[n(d.span_m, 2), n(d.aspect, 1), batt, prop, n(o.motor_kv, 0)],
        ),
        Family::Multirotor if frame => tf(
            "opt.design_mr_frame",
            &[batt, prop, n(o.motor_kv, 0), n(o.frame_size_m * 1000.0, 0)],
        ),
        Family::Multirotor => tf("opt.design_mr", &[batt, prop, n(o.motor_kv, 0)]),
    }
}

fn metrics_text(o: &Outcome) -> String {
    tf(
        "opt.metrics",
        &[n(o.endurance_min, 0), n(o.mtow_kg, 2), n(o.cost.total, 0)],
    )
}

/// Draw the tab. `p` is only changed by a confirmed apply or an undo.
pub fn show(ui: &mut Ui, p: &mut Project, _m: &Model, lib: &Library, st: &mut OptState) {
    section_header(ui, t("opt.title"));
    ui.label(t("opt.intro"));
    ui.add_space(space::S);

    let Some(fam) = Family::of(p.drone_type) else {
        components::banner(ui, Status::Info, t("opt.unsupported"));
        return;
    };
    if st.dt != Some(p.drone_type) {
        if let Some(r) = &st.running {
            r.cancel.store(true, Ordering::Relaxed);
        }
        let prices = st.prices.clone();
        let draft_prop = match fam {
            Family::FixedWing => UserPropDraft {
                diameter_in: 10.0,
                pitch_in: 6.0,
                blades: 2,
                category: PropCategory::FixedWing,
            },
            Family::Multirotor => UserPropDraft {
                diameter_in: 5.0,
                pitch_in: 4.3,
                blades: 3,
                category: PropCategory::Multirotor,
            },
        };
        *st = OptState {
            dt: Some(p.drone_type),
            prices,
            draft_prop,
            ..Default::default()
        };
    }
    if st.req.is_none() {
        st.req = Some(requirements_from(p, lib, &st.prices, false));
    }
    if st.space.is_none() {
        st.space = Some(SearchSpace::default_for(p, lib));
    }
    if let Some(sp) = st.space.as_mut() {
        sp.sync_user_props(&p.opt_user_props);
    }
    poll(ui, st);
    let full = !p.aero_simple.simple_mode;

    requirements_ui(ui, p, lib, st);
    if full {
        space_ui(ui, fam, p, lib, st);
        prices_ui(ui, st);
    } else {
        ui.label(RichText::new(t("opt.simple_note")).small().weak());
        // Simple mode has no price table, so the price note is shown here; in advanced mode
        // `prices_ui` shows it inside the price table instead.
        ui.label(RichText::new(t("opt.prices_note")).small().weak());
    }
    ui.add_space(space::S);
    run_ui(ui, fam, p, lib, st);
    message_ui(ui, p, st);
    results_ui(ui, fam, p, lib, st, full);
    confirm_ui(ui, p, st);
}

fn poll(ui: &Ui, st: &mut OptState) {
    let Some(r) = &st.running else {
        return;
    };
    match r.rx.try_recv() {
        Ok(Ok(res)) => {
            st.selected = res.picks.balanced.or(res.picks.closest);
            st.result = Some(res);
            st.error = None;
            st.running = None;
        }
        Ok(Err(e)) => {
            st.error = Some(e);
            st.running = None;
        }
        Err(TryRecvError::Empty) => {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
        }
        Err(TryRecvError::Disconnected) => {
            st.running = None;
        }
    }
}

fn requirements_ui(ui: &mut Ui, p: &Project, lib: &Library, st: &mut OptState) {
    section_header(ui, t("opt.req.title"));
    let Some(req) = st.req.as_mut() else {
        return;
    };
    if Family::of(p.drone_type) == Some(Family::Multirotor) {
        let resp = ui
            .checkbox(&mut req.allow_frame_resize, t("opt.req.allow_resize"))
            .on_hover_text(t("opt.req.allow_resize_help"));
        ui.label(
            RichText::new(tf(
                "opt.req.frame_note",
                &[
                    n(p.mr_frame_size * 1000.0, 0),
                    n(crate::optimize::space::frame_max_prop_m(p) / INCH, 1),
                ],
            ))
            .small()
            .weak(),
        );
        if resp.changed() {
            // The rotor range follows the frame rule (fits the frame, or around the current
            // rotor when the frame may grow).
            let allow = req.allow_frame_resize;
            if let Some(sp) = st.space.as_mut() {
                sp.prop_d_in = SearchSpace::default_for_with(p, lib, allow).prop_d_in;
            }
        }
    }
    let Some(req) = st.req.as_mut() else {
        return;
    };
    number_row(
        ui,
        NumberInput::new(t("opt.req.endurance"), &mut req.endurance_min)
            .unit(t("opt.unit.min"))
            .range(1.0, 600.0)
            .decimals(0)
            .help(t("opt.req.endurance_help")),
    );
    number_row(
        ui,
        NumberInput::new(t("opt.req.mtow"), &mut req.mtow_max_kg)
            .unit("kg")
            .range(0.05, 50.0)
            .decimals(2)
            .help(t("opt.req.mtow_help")),
    );
    number_row(
        ui,
        NumberInput::new(t("opt.req.cost"), &mut req.cost_max_usd)
            .unit("USD")
            .range(10.0, 100_000.0)
            .decimals(0)
            .help(t("opt.req.cost_help")),
    );
    number_row(
        ui,
        NumberInput::new(t("opt.req.payload"), &mut req.payload_kg)
            .unit("kg")
            .range(0.0, 20.0)
            .decimals(3)
            .help(t("opt.req.payload_help")),
    );
    if ui.button(t("opt.btn.from_current")).clicked() {
        let allow = req.allow_frame_resize;
        st.req = Some(requirements_from(p, lib, &st.prices, allow));
    }
    ui.add_space(space::S);
}

/// One swept real range; `bounds` (the evaluator's accepted interval) keeps both ends positive
/// and physically sensible.
fn range_row(
    ui: &mut Ui,
    label: &str,
    r: &mut Range,
    bounds: (f64, f64),
    dec: usize,
    max_steps: u32,
) {
    ui.label(label);
    r.clamp_to(bounds);
    let sp = 10f64.powi(-(dec as i32));
    for v in [&mut r.lo, &mut r.hi] {
        ui.add(
            DragValue::new(v)
                .speed(sp)
                .fixed_decimals(dec)
                .range(bounds.0..=bounds.1),
        );
    }
    ui.add(
        DragValue::new(&mut r.steps)
            .range(1..=max_steps)
            .speed(0.05),
    );
    ui.end_row();
}

fn filter_row(
    ui: &mut Ui,
    label: &str,
    r: &mut Range,
    bounds: (f64, f64),
    dec: usize,
    summary: &str,
) {
    ui.label(label);
    r.clamp_to(bounds);
    let sp = 10f64.powi(-(dec as i32));
    for v in [&mut r.lo, &mut r.hi] {
        ui.add(
            DragValue::new(v)
                .speed(sp)
                .fixed_decimals(dec)
                .range(bounds.0..=bounds.1),
        );
    }
    ui.label(summary);
    ui.end_row();
}

fn int_row(ui: &mut Ui, label: &str, r: &mut IntRange, max: u32) {
    ui.label(label);
    ui.add(DragValue::new(&mut r.lo).range(1..=max).speed(0.05));
    ui.add(DragValue::new(&mut r.hi).range(1..=max).speed(0.05));
    ui.label(r.values().len().to_string());
    ui.end_row();
}

fn space_ui(ui: &mut Ui, fam: Family, p: &mut Project, lib: &Library, st: &mut OptState) {
    let allow_resize = st.req.as_ref().is_some_and(|r| r.allow_frame_resize);
    egui::CollapsingHeader::new(t("opt.space.title"))
        .id_salt("opt_space")
        .default_open(true)
        .show(ui, |ui| {
            let Some(sp) = st.space.as_mut() else {
                return;
            };
            let matched_count = sp.matching_props(fam).len();
            egui::Grid::new("opt_space_grid")
                .num_columns(4)
                .spacing([12.0, 4.0])
                .show(ui, |ui| {
                    ui.label("");
                    ui.label(RichText::new(t("opt.space.from")).strong());
                    ui.label(RichText::new(t("opt.space.to")).strong());
                    ui.label(RichText::new(t("opt.space.steps")).strong());
                    ui.end_row();
                    if fam == Family::FixedWing {
                        range_row(
                            ui,
                            t("opt.space.span"),
                            &mut sp.span_m,
                            SPAN_BOUNDS_M,
                            2,
                            12,
                        );
                        range_row(
                            ui,
                            t("opt.space.aspect"),
                            &mut sp.aspect,
                            ASPECT_BOUNDS,
                            1,
                            12,
                        );
                    }
                    int_row(ui, t("opt.space.series"), &mut sp.series, 14);
                    int_row(ui, t("opt.space.parallel"), &mut sp.parallel, 12);
                    let tw_label = if fam == Family::FixedWing {
                        t("opt.space.tw_fw")
                    } else {
                        t("opt.space.tw_mr")
                    };
                    range_row(ui, tw_label, &mut sp.tw, tw_bounds(fam), 2, 8);
                    filter_row(
                        ui,
                        t("opt.space.prop"),
                        &mut sp.prop_d_in,
                        PROP_BOUNDS_IN,
                        1,
                        &matched_count.to_string(),
                    );
                    if fam == Family::FixedWing {
                        filter_row(
                            ui,
                            t("opt.space.pitch"),
                            &mut sp.pitch_ratio,
                            PITCH_RATIO_BOUNDS,
                            2,
                            "—",
                        );
                    }
                });
            let matched = sp.matching_props(fam);
            if matched.is_empty() {
                ui.colored_label(theme::tokens(ui).warning, t("opt.space.props_none"));
            } else {
                let labels: Vec<&str> = matched.iter().map(|m| m.label.as_str()).collect();
                ui.label(
                    RichText::new(tf(
                        "opt.space.props_matched",
                        &[matched.len().to_string(), labels.join(", ")],
                    ))
                    .small()
                    .weak(),
                );
            }
            ui.add_space(space::XS);
            ui.label(RichText::new(t("opt.user_props.title")).strong());
            ui.label(RichText::new(t("opt.user_props.hint")).small().weak());
            let mut remove_idx: Option<usize> = None;
            for (idx, up) in p.opt_user_props.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("• {} ({})", up.label(), t(up.category.key())));
                    if ui.small_button(t("opt.user_props.remove")).clicked() {
                        remove_idx = Some(idx);
                    }
                });
            }
            if let Some(idx) = remove_idx {
                p.opt_user_props.remove(idx);
                sp.sync_user_props(&p.opt_user_props);
            }
            let draft = &mut st.draft_prop;
            ui.horizontal_wrapped(|ui| {
                ui.label(t("opt.user_props.diameter"));
                ui.add(
                    DragValue::new(&mut draft.diameter_in)
                        .range(PROP_BOUNDS_IN.0..=PROP_BOUNDS_IN.1)
                        .speed(0.1)
                        .fixed_decimals(1),
                );
                ui.label(t("opt.user_props.pitch"));
                ui.add(
                    DragValue::new(&mut draft.pitch_in)
                        .range(0.5..=40.0)
                        .speed(0.1)
                        .fixed_decimals(1),
                );
                ui.label(t("opt.user_props.blades"));
                ui.add(DragValue::new(&mut draft.blades).range(1..=8).speed(0.05));
                ui.label(t("opt.user_props.category"));
                egui::ComboBox::from_id_salt("opt_user_prop_cat")
                    .selected_text(t(draft.category.key()))
                    .show_ui(ui, |ui| {
                        for cat in PropCategory::ALL {
                            ui.selectable_value(&mut draft.category, cat, t(cat.key()));
                        }
                    });
                if ui.button(t("opt.user_props.add")).clicked() {
                    let entry = UserProp {
                        diameter_in: draft.diameter_in,
                        pitch_in: draft.pitch_in,
                        blades: draft.blades.max(1),
                        category: draft.category,
                    };
                    if entry.is_valid() {
                        let lbl = entry.label();
                        if let Some(existing) =
                            p.opt_user_props.iter_mut().find(|u| u.label() == lbl)
                        {
                            existing.category = entry.category;
                        } else {
                            p.opt_user_props.push(entry);
                        }
                        sp.sync_user_props(&p.opt_user_props);
                    }
                }
            });
            ui.add_space(space::XS);
            ui.label(RichText::new(t("opt.space.cells")).strong());
            ui.horizontal_wrapped(|ui| {
                for c in &lib.cells {
                    let mut on = sp.cells.contains(&c.name);
                    let label = format!("{} ({:.0} Wh/kg)", c.name, c.wh_per_kg());
                    if ui.checkbox(&mut on, label).changed() {
                        if on {
                            sp.cells.push(c.name.clone());
                        } else {
                            sp.cells.retain(|x| x != &c.name);
                        }
                    }
                }
            });
            if ui.button(t("opt.space.reset")).clicked() {
                *sp = SearchSpace::default_for_with(p, lib, allow_resize);
            }
        });
}

fn prices_ui(ui: &mut Ui, st: &mut OptState) {
    egui::CollapsingHeader::new(t("opt.prices.title"))
        .id_salt("opt_prices")
        .default_open(false)
        .show(ui, |ui| {
            ui.label(RichText::new(t("opt.prices_note")).small());
            let pr = &mut st.prices;
            egui::Grid::new("opt_price_grid")
                .num_columns(2)
                .spacing([12.0, 4.0])
                .show(ui, |ui| {
                    let row = |ui: &mut Ui, key: &'static str, v: &mut f64, dec: usize| {
                        ui.label(t(key));
                        ui.add(
                            DragValue::new(v)
                                .range(0.0..=10_000.0)
                                .speed(0.1)
                                .fixed_decimals(dec)
                                .suffix(" USD"),
                        );
                        ui.end_row();
                    };
                    row(ui, "opt.price.cell_wh", &mut pr.cell_usd_per_wh, 2);
                    row(ui, "opt.price.pack", &mut pr.pack_assembly_usd, 1);
                    row(ui, "opt.price.motor_base", &mut pr.motor_base_usd, 1);
                    row(ui, "opt.price.motor_w", &mut pr.motor_usd_per_w, 3);
                    row(ui, "opt.price.esc_base", &mut pr.esc_base_usd, 1);
                    row(ui, "opt.price.esc_a", &mut pr.esc_usd_per_a, 2);
                    row(ui, "opt.price.prop_in", &mut pr.prop_usd_per_in, 2);
                    row(ui, "opt.price.wing_m2", &mut pr.wing_usd_per_m2, 1);
                    row(ui, "opt.price.spar_m", &mut pr.spar_usd_per_m, 1);
                    row(ui, "opt.price.frame_kg", &mut pr.frame_usd_per_kg, 1);
                    row(ui, "opt.price.electronics", &mut pr.electronics_usd, 0);
                    row(ui, "opt.price.fuselage", &mut pr.fuselage_usd, 0);
                });
            if ui.button(t("opt.prices.reset")).clicked() {
                st.prices = PriceTable::default();
            }
        });
}

fn run_ui(ui: &mut Ui, fam: Family, p: &Project, lib: &Library, st: &mut OptState) {
    let (Some(req), Some(sp)) = (st.req.clone(), st.space.clone()) else {
        return;
    };
    let size = sp.size(fam);
    if let Some(r) = &st.running {
        let done = r.progress.load(Ordering::Relaxed).min(r.total);
        ui.horizontal(|ui| {
            ui.add(
                egui::ProgressBar::new(done as f32 / r.total.max(1) as f32)
                    .desired_width(260.0)
                    .text(tf("opt.running", &[done.to_string(), r.total.to_string()])),
            );
            if ui.button(t("opt.btn.cancel")).clicked() {
                r.cancel.store(true, Ordering::Relaxed);
            }
        });
        return;
    }
    let job = Job {
        base: p.clone(),
        req,
        space: sp,
        prices: st.prices.clone(),
        lib: library_snapshot(lib),
    };
    let check = search::check(&job);
    ui.horizontal_wrapped(|ui| {
        let ok = check.is_ok();
        if components::primary_button(ui, t("opt.btn.run"), ok).clicked() && ok {
            let progress = Arc::new(AtomicUsize::new(0));
            let cancel = Arc::new(AtomicBool::new(false));
            let (tx, rx) = std::sync::mpsc::channel();
            let (pg, cc) = (progress.clone(), cancel.clone());
            std::thread::spawn(move || {
                let res = search::run(&job, &pg, &cc);
                let _ = tx.send(res);
            });
            st.running = Some(Running {
                rx,
                progress,
                cancel,
                total: size,
            });
            st.pending = None;
        }
        match check {
            Ok(k) => ui.label(tf("opt.grid_size", &[k.to_string()])),
            Err(e) => ui.colored_label(theme::tokens(ui).danger, error_text(e)),
        };
    });
    if let Some(e) = st.error {
        components::banner(ui, Status::Err, &error_text(e));
    }
}

fn message_ui(ui: &mut Ui, p: &mut Project, st: &mut OptState) {
    let Some((status, msg)) = st.message.clone() else {
        return;
    };
    ui.add_space(space::XS);
    components::banner(ui, status, &msg);
    if st.undo.is_some() && ui.button(t("opt.btn.undo")).clicked() {
        if let Some(mut prev) = st.undo.take() {
            // Keep the interface state; only the design is rolled back.
            prev.ui_level = p.ui_level;
            prev.expert_mode = p.expert_mode;
            prev.wizard_step = p.wizard_step;
            prev.step_states = p.step_states.clone();
            prev.aero_simple.simple_mode = p.aero_simple.simple_mode;
            *p = prev;
            st.message = Some((Status::Info, t("opt.undone").to_string()));
        }
    }
}

fn open_confirm(p: &Project, lib: &Library, st: &mut OptState, i: usize) {
    let Some(r) = &st.result else {
        return;
    };
    let Some(o) = r.outcomes.get(i) else {
        return;
    };
    let (after, rows) = preview(p, &r.req, &o.design, lib);
    let before = eval::baseline(p, &r.req, &st.prices, lib);
    let predicted = eval::baseline(&after, &r.req, &st.prices, lib);
    let unsynced = crate::optimize::space::unsynced_mr_rows(p);
    st.pending = Some(Pending {
        after,
        rows,
        unsynced,
        before,
        predicted,
    });
}

fn card(
    ui: &mut Ui,
    fam: Family,
    r: &SweepResult,
    role: Role,
    i: usize,
    full: bool,
) -> (bool, bool) {
    let tk = theme::tokens(ui);
    let o = &r.outcomes[i];
    let mut apply_clicked = false;
    let mut select_clicked = false;
    egui::Frame::group(ui.style())
        .fill(tk.surface)
        .inner_margin(egui::Margin::same(10))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(t(role.key())).strong().color(tk.accent));
                ui.label(RichText::new(metrics_text(o)).strong());
            });
            ui.label(RichText::new(design_text(fam, o, r.req.allow_frame_resize)).small());
            ui.add_space(space::XS);
            for l in explain::explain(r, i, role, &r.req) {
                ui.label(format!("• {}", line_text(&l)));
            }
            if let Some(w) = &o.model_issue {
                ui.label(RichText::new(format!("• {}", w.text())).color(tk.warning));
            }
            ui.horizontal(|ui| {
                let can = !o.model_error();
                if ui
                    .add_enabled(can, egui::Button::new(t("opt.btn.apply")))
                    .clicked()
                {
                    apply_clicked = true;
                }
                if full && ui.button(t("opt.btn.select")).clicked() {
                    select_clicked = true;
                }
            });
        });
    ui.add_space(space::XS);
    (apply_clicked, select_clicked)
}

fn results_ui(ui: &mut Ui, fam: Family, p: &Project, lib: &Library, st: &mut OptState, full: bool) {
    let Some(r) = st.result.as_ref() else {
        return;
    };
    ui.add_space(space::M);
    section_header(ui, t("opt.results"));
    ui.label(tf(
        "opt.summary",
        &[
            r.outcomes.len().to_string(),
            n(r.elapsed_s, 1),
            r.feasible_count().to_string(),
            r.front.len().to_string(),
        ],
    ));
    ui.label(
        RichText::new(tf(
            "opt.current_design",
            &[
                metrics_text(&r.baseline),
                design_text(fam, &r.baseline, r.req.allow_frame_resize),
            ],
        ))
        .small(),
    );
    if r.cancelled {
        components::banner(ui, Status::Warn, t("opt.cancelled_note"));
    }
    if r.front.is_empty() {
        let key = if r.picks.closest.is_some() {
            "opt.none_feasible"
        } else {
            "opt.none_valid"
        };
        components::banner(ui, Status::Warn, t(key));
    }
    ui.add_space(space::S);
    ui.label(RichText::new(t("opt.suggestions")).strong());
    let mut to_apply = None;
    let mut to_select = None;
    for (role, i) in pareto::top3(&r.picks) {
        let (a, s) = card(ui, fam, r, role, i, full);
        if a {
            to_apply = Some(i);
        }
        if s {
            to_select = Some(i);
        }
    }
    if full {
        if let Some(i) = chart_ui(ui, r, st.selected, &mut st.show_infeasible) {
            to_select = Some(i);
        }
        if let Some(i) = table_ui(ui, fam, r, st.selected) {
            to_select = Some(i);
        }
        if let Some(sel) = st.selected.filter(|&i| i < r.outcomes.len()) {
            if detail_ui(ui, fam, r, sel) {
                to_apply = Some(sel);
            }
        }
    }
    if let Some(i) = to_select {
        st.selected = Some(i);
    }
    if let Some(i) = to_apply {
        open_confirm(p, lib, st, i);
    }
}

fn chart_ui(
    ui: &mut Ui,
    r: &SweepResult,
    selected: Option<usize>,
    show_infeasible: &mut bool,
) -> Option<usize> {
    let tk = theme::tokens(ui);
    ui.add_space(space::M);
    section_header(ui, t("opt.chart.title"));
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(show_infeasible, t("opt.chart.show_infeasible"));
        ui.label(RichText::new(t("opt.chart.hint")).small().weak());
    });
    let pt = |o: &Outcome| [o.mtow_kg, o.endurance_min];
    let finite = |o: &Outcome| o.mtow_kg.is_finite() && o.endurance_min.is_finite();
    // Cost bands over the front (cheapest third, middle, most expensive third).
    let mut costs: Vec<f64> = r.front.iter().map(|&i| r.outcomes[i].cost.total).collect();
    costs.sort_by(f64::total_cmp);
    let (c1, c2) = if costs.is_empty() {
        (0.0, 0.0)
    } else {
        (costs[costs.len() / 3], costs[(2 * costs.len()) / 3])
    };
    let mut bands: [Vec<[f64; 2]>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    for &i in &r.front {
        let o = &r.outcomes[i];
        let b = if o.cost.total < c1 {
            0
        } else if o.cost.total < c2 {
            1
        } else {
            2
        };
        bands[b].push(pt(o));
    }
    let feasible: Vec<[f64; 2]> = r
        .outcomes
        .iter()
        .enumerate()
        .filter(|(i, o)| o.feasible() && finite(o) && !r.front.contains(i))
        .map(|(_, o)| pt(o))
        .collect();
    let infeasible: Vec<[f64; 2]> = if *show_infeasible {
        r.outcomes
            .iter()
            .filter(|o| !o.feasible() && finite(o))
            .map(pt)
            .collect()
    } else {
        Vec::new()
    };
    let band_names = [
        tf("opt.chart.band_low", &[n(c1, 0)]),
        tf("opt.chart.band_mid", &[n(c1, 0), n(c2, 0)]),
        tf("opt.chart.band_high", &[n(c2, 0)]),
    ];
    let band_colors = [tk.success, tk.warning, tk.danger];
    let base = pt(&r.baseline);
    let sel = selected
        .and_then(|i| r.outcomes.get(i))
        .filter(|o| finite(o))
        .map(pt);
    let resp = Plot::new("opt_pareto")
        .height(300.0)
        .x_axis_label(t("opt.chart.x"))
        .y_axis_label(t("opt.chart.y"))
        .legend(Legend::default())
        .allow_scroll(false)
        .show(ui, |pu| {
            if !infeasible.is_empty() {
                pu.points(
                    Points::new(t("opt.chart.infeasible"), infeasible)
                        .color(tk.text_weak.gamma_multiply(0.5))
                        .radius(1.5),
                );
            }
            if !feasible.is_empty() {
                pu.points(
                    Points::new(t("opt.chart.feasible"), feasible)
                        .color(tk.info)
                        .radius(2.5),
                );
            }
            for k in 0..3 {
                if !bands[k].is_empty() {
                    pu.points(
                        Points::new(band_names[k].clone(), std::mem::take(&mut bands[k]))
                            .color(band_colors[k])
                            .filled(true)
                            .radius(4.5),
                    );
                }
            }
            if base[0].is_finite() && base[1].is_finite() {
                pu.points(
                    Points::new(t("opt.chart.current"), vec![base])
                        .shape(MarkerShape::Diamond)
                        .color(tk.accent)
                        .filled(true)
                        .radius(7.0),
                );
            }
            if let Some(s) = sel {
                pu.points(
                    Points::new(t("opt.chart.selected"), vec![s])
                        .shape(MarkerShape::Circle)
                        .color(tk.text)
                        .filled(false)
                        .radius(9.0),
                );
            }
        });
    if !resp.response.clicked() {
        return None;
    }
    let pos = resp.response.interact_pointer_pos()?;
    let mut best: Option<(usize, f32)> = None;
    for (i, o) in r.outcomes.iter().enumerate() {
        if !finite(o) || (!o.feasible() && !*show_infeasible) {
            continue;
        }
        let sp = resp
            .transform
            .position_from_point(&PlotPoint::new(o.mtow_kg, o.endurance_min));
        let d = sp.distance(pos);
        if d < 12.0 && best.is_none_or(|(_, bd)| d < bd) {
            best = Some((i, d));
        }
    }
    best.map(|(i, _)| i)
}

fn table_ui(ui: &mut Ui, fam: Family, r: &SweepResult, selected: Option<usize>) -> Option<usize> {
    if r.front.is_empty() {
        return None;
    }
    ui.add_space(space::M);
    section_header(ui, t("opt.table.title"));
    let mut rows: Vec<usize> = r.front.clone();
    rows.sort_by(|&a, &b| r.outcomes[a].mtow_kg.total_cmp(&r.outcomes[b].mtow_kg));
    let mut picked = None;
    egui::Grid::new("opt_front_table")
        .striped(true)
        .num_columns(5)
        .spacing([14.0, 3.0])
        .show(ui, |ui| {
            for k in [
                "opt.col.mass",
                "opt.col.endurance",
                "opt.col.cost",
                "opt.col.design",
                "opt.col.select",
            ] {
                ui.label(RichText::new(t(k)).strong());
            }
            ui.end_row();
            for &i in rows.iter().take(TABLE_ROWS) {
                let o = &r.outcomes[i];
                ui.label(n(o.mtow_kg, 2));
                ui.label(n(o.endurance_min, 0));
                ui.label(n(o.cost.total, 0));
                ui.label(design_text(fam, o, r.req.allow_frame_resize));
                if ui
                    .selectable_label(selected == Some(i), t("opt.btn.select"))
                    .clicked()
                {
                    picked = Some(i);
                }
                ui.end_row();
            }
        });
    if rows.len() > TABLE_ROWS {
        ui.label(
            RichText::new(tf(
                "opt.table.more",
                &[(rows.len() - TABLE_ROWS).to_string()],
            ))
            .small(),
        );
    }
    picked
}

/// Details of the selected design; returns true when "apply" was clicked.
fn detail_ui(ui: &mut Ui, fam: Family, r: &SweepResult, i: usize) -> bool {
    let o = &r.outcomes[i];
    ui.add_space(space::M);
    section_header(ui, t("opt.detail.title"));
    ui.label(RichText::new(metrics_text(o)).strong());
    ui.label(design_text(fam, o, r.req.allow_frame_resize));
    let role = if o.feasible() {
        Role::Balanced
    } else {
        Role::Closest
    };
    let lines = explain::explain(r, i, role, &r.req);
    // The role sentence belongs to the suggestion cards; the selected design may have none.
    for l in lines.iter().filter(|l| l.key != role.why_key()) {
        ui.label(format!("• {}", line_text(l)));
    }
    if let Some(w) = &o.model_issue {
        ui.label(format!("• {}", w.text()));
    }
    let nbs = explain::neighbours(r, i);
    if !nbs.is_empty() {
        ui.add_space(space::XS);
        ui.label(RichText::new(t("opt.nb.title")).strong());
        egui::Grid::new("opt_nb_table")
            .striped(true)
            .num_columns(5)
            .spacing([14.0, 3.0])
            .show(ui, |ui| {
                for k in [
                    "opt.nb.col.change",
                    "opt.col.endurance",
                    "opt.nb.col.mass",
                    "opt.col.cost",
                    "opt.nb.col.status",
                ] {
                    ui.label(RichText::new(t(k)).strong());
                }
                ui.end_row();
                for nb in &nbs {
                    let Some(k) = explain::dim_key(nb.dim, nb.up) else {
                        continue;
                    };
                    ui.label(t(k));
                    ui.label(n(nb.d_endurance_min, 1));
                    ui.label(n(nb.d_mass_kg * 1000.0, 0));
                    ui.label(n(nb.d_cost, 0));
                    // A neighbour only earns "feasible" when it really is; otherwise show the
                    // limit it still breaks (possibly the same one as the chosen design).
                    let still = r.outcomes[nb.index].violations().first().map(|c| c.limit);
                    match nb.blocked_by.or(still) {
                        Some(l) => ui.label(t(l.key())),
                        None => ui.label(t("opt.nb.ok")),
                    };
                    ui.end_row();
                }
            });
    }
    ui.add_space(space::XS);
    ui.add_enabled(!o.model_error(), egui::Button::new(t("opt.btn.apply")))
        .clicked()
}

fn confirm_ui(ui: &mut Ui, p: &mut Project, st: &mut OptState) {
    let Some(pd) = &st.pending else {
        return;
    };
    let tk = theme::tokens(ui);
    let mut decision: Option<bool> = None;
    egui::Window::new(t("opt.confirm.title"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .default_width(460.0)
        .show(ui.ctx(), |ui| {
            ui.label(t("opt.confirm.intro"));
            ui.add_space(space::S);
            egui::Grid::new("opt_confirm_grid")
                .striped(true)
                .num_columns(3)
                .spacing([16.0, 3.0])
                .show(ui, |ui| {
                    ui.label(RichText::new(t("opt.confirm.col.item")).strong());
                    ui.label(RichText::new(t("opt.confirm.col.before")).strong());
                    ui.label(RichText::new(t("opt.confirm.col.after")).strong());
                    ui.end_row();
                    for c in &pd.rows {
                        ui.label(t(c.key));
                        ui.label(&c.before);
                        ui.label(RichText::new(&c.after).strong());
                        ui.end_row();
                    }
                    let metric = |ui: &mut Ui, key: &'static str, a: f64, b: f64, dec: usize| {
                        ui.label(RichText::new(t(key)).color(tk.accent));
                        ui.label(n(a, dec));
                        ui.label(RichText::new(n(b, dec)).strong());
                        ui.end_row();
                    };
                    metric(
                        ui,
                        "opt.confirm.mtow",
                        pd.before.mtow_kg,
                        pd.predicted.mtow_kg,
                        2,
                    );
                    metric(
                        ui,
                        "opt.confirm.endurance",
                        pd.before.endurance_min,
                        pd.predicted.endurance_min,
                        0,
                    );
                    metric(
                        ui,
                        "opt.confirm.cost",
                        pd.before.cost.total,
                        pd.predicted.cost.total,
                        0,
                    );
                });
            ui.add_space(space::S);
            if !pd.predicted.feasible() {
                components::banner(ui, Status::Warn, t("opt.confirm.warn_infeasible"));
            }
            if !pd.unsynced.is_empty() {
                let names: Vec<&str> = pd.unsynced.iter().map(|k| t(k)).collect();
                components::banner(
                    ui,
                    Status::Warn,
                    &tf("opt.confirm.warn_custom_rows", &[names.join(", ")]),
                );
            }
            ui.label(RichText::new(t("opt.confirm.note")).small().weak());
            ui.add_space(space::S);
            ui.horizontal(|ui| {
                if components::primary_button(ui, t("opt.btn.confirm_apply"), true).clicked() {
                    decision = Some(true);
                }
                if ui.button(t("opt.btn.cancel")).clicked() {
                    decision = Some(false);
                }
            });
        });
    match decision {
        Some(true) => {
            if let Some(pd) = st.pending.take() {
                st.undo = Some(p.clone());
                apply(p, &pd.after);
                st.message = Some((Status::Ok, tf("opt.applied", &[pd.rows.len().to_string()])));
            }
        }
        Some(false) => st.pending = None,
        None => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn requirements_from_current_design_are_met_by_it() {
        let lib = Library::embedded();
        let p = Project::default();
        let prices = PriceTable::default();
        let req = requirements_from(&p, &lib, &prices, false);
        let b = eval::baseline(&p, &req, &prices, &lib);
        assert!(b.mtow_kg <= req.mtow_max_kg);
        assert!(b.cost.total <= req.cost_max_usd);
        assert!(b.endurance_min >= req.endurance_min);
    }

    #[test]
    fn tab_draws_without_running_anything() {
        let lib = Library::embedded();
        for name in [
            "fixed_wing_2kg_1600mm.json",
            "quad_250_x.json",
            "vtol_quadplane.json",
        ] {
            let mut p = crate::project::load_example(name).unwrap();
            let m = crate::calc::evaluate(&p, &lib);
            let before = p.to_json().unwrap();
            let mut st = OptState::default();
            let ctx = egui::Context::default();
            for simple in [true, false] {
                p.aero_simple.simple_mode = simple;
                let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
                    show(ui, &mut p, &m, &lib, &mut st);
                });
                out.textures_delta.clear();
            }
            assert!(st.running.is_none());
            p.aero_simple.simple_mode = crate::project::load_example(name)
                .unwrap()
                .aero_simple
                .simple_mode;
            assert_eq!(p.to_json().unwrap(), before, "{name}");
        }
    }
}
