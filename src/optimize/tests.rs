// SPDX-License-Identifier: AGPL-3.0-or-later
use super::eval::{Limit, evaluate_design};
use super::pareto::{self, Objectives, Role, dominates, front_of};
use super::search::{self, Job, SweepError, library_snapshot};
use super::space::{self, Design, Family, INCH, IntRange, Range, Requirements, SearchSpace};
use super::*;
use crate::calc::{Library, evaluate};
use crate::project::{DroneType, Project, load_example};
use std::sync::atomic::{AtomicBool, AtomicUsize};

fn lib() -> Library {
    Library::embedded()
}

fn loose_req(p: &Project) -> Requirements {
    Requirements {
        endurance_min: 1.0,
        mtow_max_kg: 50.0,
        cost_max_usd: 1.0e6,
        payload_kg: p.m_payload,
        allow_frame_resize: false,
    }
}

fn fw_design(p: &Project) -> Design {
    Design {
        span_m: p.b,
        aspect: p.b * p.b / p.s,
        cell: p.cell_name.clone(),
        series: 4,
        parallel: 2,
        tw: 0.6,
        prop_d_m: 10.0 * INCH,
        pitch_m: 6.0 * INCH,
        prop_blades: 2,
        prop_label: "10x6".into(),
    }
}

fn small_fw_space(p: &Project) -> SearchSpace {
    SearchSpace {
        span_m: Range::new(1.4, 1.8, 2),
        aspect: Range::new(7.0, 9.0, 2),
        cells: vec![p.cell_name.clone()],
        series: IntRange { lo: 3, hi: 4 },
        parallel: IntRange { lo: 1, hi: 3 },
        tw: Range::new(0.5, 0.7, 2),
        prop_d_in: Range::new(9.0, 11.0, 1),
        // Filter standard fixed-wing catalog props in 9..11 in with moderate pitch/D.
        pitch_ratio: Range::new(0.55, 0.70, 1),
        user_props: Vec::new(),
    }
}

fn job(p: Project, req: Requirements, space: SearchSpace) -> Job {
    Job {
        base: p,
        req,
        space,
        prices: PriceTable::default(),
        lib: library_snapshot(&lib()),
    }
}

fn run_job(j: &Job) -> SweepResult {
    search::run(j, &AtomicUsize::new(0), &AtomicBool::new(false)).expect("sweep runs")
}

/// Deterministic pseudo-random numbers (no external crate).
struct Lcg(u64);
impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[test]
fn pareto_front_matches_brute_force() {
    let mut rng = Lcg(42);
    for round in 0..20 {
        let n = 10 + round * 7;
        // Coarse values so that ties and duplicates occur.
        let pts: Vec<Objectives> = (0..n)
            .map(|_| {
                [
                    (rng.next() * 8.0).round(),
                    (rng.next() * 8.0).round(),
                    (rng.next() * 8.0).round(),
                ]
            })
            .collect();
        let fast = front_of(&pts);
        // Brute force: not dominated, and the first of any group of identical points.
        let brute: Vec<usize> = (0..n)
            .filter(|&i| {
                !(0..n).any(|j| dominates(&pts[j], &pts[i]) || (j < i && pts[j] == pts[i]))
            })
            .collect();
        assert_eq!(fast, brute, "round {round}");
        for &i in &fast {
            for &j in &fast {
                assert!(!dominates(&pts[j], &pts[i]));
            }
        }
    }
}

#[test]
fn dominance_rules() {
    assert!(dominates(&[1.0, 1.0, 1.0], &[1.0, 2.0, 1.0]));
    assert!(!dominates(&[1.0, 1.0, 1.0], &[1.0, 1.0, 1.0]));
    assert!(!dominates(&[1.0, 3.0, 1.0], &[2.0, 1.0, 1.0]));
    assert_eq!(front_of(&[[f64::NAN, 0.0, 0.0], [1.0, 1.0, 1.0]]), vec![1]);
}

#[test]
fn constraint_filtering_respects_every_limit() {
    let p = Project::default();
    let req = Requirements {
        endurance_min: 20.0,
        mtow_max_kg: 2.2,
        cost_max_usd: 330.0,
        payload_kg: p.m_payload,
        allow_frame_resize: false,
    };
    let r = run_job(&job(p.clone(), req.clone(), small_fw_space(&p)));
    assert_eq!(r.outcomes.len(), small_fw_space(&p).size(Family::FixedWing));
    let mut feasible = 0;
    for o in &r.outcomes {
        let ok = o.mtow_kg <= req.mtow_max_kg
            && o.cost.total <= req.cost_max_usd
            && o.endurance_min >= req.endurance_min
            && o.checks.iter().all(|c| c.slack >= 0.0);
        assert_eq!(o.feasible(), ok, "{:?}", o.design);
        feasible += ok as usize;
    }
    assert!(feasible > 0, "some designs should meet the requirements");
    assert!(
        feasible < r.outcomes.len(),
        "the limits should cut something"
    );
    // Front members are feasible and mutually non-dominated.
    for &i in &r.front {
        assert!(r.outcomes[i].feasible());
        for &j in &r.front {
            let (a, b) = (
                pareto::objectives(&r.outcomes[j]),
                pareto::objectives(&r.outcomes[i]),
            );
            assert!(!dominates(&a, &b));
        }
    }
    // Every feasible design is dominated by (or equal to) a front member.
    for (i, o) in r.outcomes.iter().enumerate() {
        if o.feasible() && !r.front.contains(&i) {
            let b = pareto::objectives(o);
            assert!(r.front.iter().any(|&j| {
                let a = pareto::objectives(&r.outcomes[j]);
                dominates(&a, &b) || a == b
            }));
        }
    }
    let b = r.picks.balanced.expect("balanced pick");
    assert!(r.front.contains(&b));
    let top = pareto::top3(&r.picks);
    assert!(!top.is_empty() && top.len() <= 3);
    assert_eq!(top[0].0, Role::Balanced);
}

#[test]
fn bigger_battery_flies_longer_until_mass_penalty() {
    let l = lib();
    let p = Project::default();
    let req = loose_req(&p);
    let prices = PriceTable::default();
    let mut ends = Vec::new();
    let mut masses = Vec::new();
    for par in 1..=6 {
        let d = Design {
            parallel: par,
            ..fw_design(&p)
        };
        let o = evaluate_design(&p, &req, &d, [0; space::DIMS], &prices, &l);
        assert!(!o.model_error(), "P={par}");
        ends.push(o.endurance_min);
        masses.push(o.mtow_kg);
    }
    assert!(masses.windows(2).all(|w| w[1] > w[0]));
    assert!(ends[1] > ends[0] && ends[2] > ends[1], "{ends:?}");
    // Diminishing return: each extra parallel group adds less time than the previous one.
    let gains: Vec<f64> = ends.windows(2).map(|w| w[1] - w[0]).collect();
    assert!(gains.windows(2).all(|g| g[1] < g[0] + 1e-9), "{gains:?}");

    // Multirotor: the same law on hover time.
    let q = load_example("quad_250_x.json").unwrap();
    let mut e_mr = Vec::new();
    for par in 1..=4 {
        let d = Design {
            span_m: 0.0,
            aspect: 0.0,
            cell: l.cells[0].name.clone(),
            series: 4,
            parallel: par,
            tw: 2.5,
            prop_d_m: q.mr_d_prop,
            pitch_m: 0.0,
            prop_blades: 2,
            prop_label: "5x2.5".into(),
        };
        let o = evaluate_design(&q, &loose_req(&q), &d, [0; space::DIMS], &prices, &l);
        e_mr.push(o.endurance_min);
    }
    assert!(e_mr[1] > e_mr[0], "{e_mr:?}");
    let g: Vec<f64> = e_mr.windows(2).map(|w| w[1] - w[0]).collect();
    assert!(g.windows(2).all(|w| w[1] < w[0] + 1e-9), "{g:?}");
}

#[test]
fn motor_and_prop_choices_change_endurance_and_kv() {
    let l = lib();
    let p = Project::default();
    let req = loose_req(&p);
    let prices = PriceTable::default();
    let ev = |d: &Design| evaluate_design(&p, &req, d, [0; space::DIMS], &prices, &l);
    let base = ev(&fw_design(&p));
    let strong = ev(&Design {
        tw: 0.9,
        ..fw_design(&p)
    });
    let pitch = ev(&Design {
        pitch_m: 8.0 * INCH,
        prop_label: "10x8".into(),
        ..fw_design(&p)
    });
    let big = ev(&Design {
        prop_d_m: 12.0 * INCH,
        pitch_m: 7.2 * INCH,
        prop_label: "12x7.2".into(),
        ..fw_design(&p)
    });
    for o in [&base, &strong, &pitch, &big] {
        assert!(o.endurance_min.is_finite() && o.motor_kv.is_finite());
    }
    // A stronger motor is heavier and cruises at lower throttle.
    assert!(strong.mtow_kg > base.mtow_kg);
    assert!(strong.throttle < base.throttle);
    assert!((strong.endurance_min - base.endurance_min).abs() > 1e-3);
    // Pitch and diameter change the operating point, not only the mass.
    assert!((pitch.endurance_min - base.endurance_min).abs() > 1e-3);
    assert!((pitch.throttle - base.throttle).abs() > 1e-4);
    assert!((big.motor_kv - base.motor_kv).abs() > 1.0);
}

#[test]
fn baseline_reproduces_the_main_model() {
    let l = lib();
    for name in [
        "fixed_wing_2kg_1600mm.json",
        "flying_wing_1200mm.json",
        "quad_250_x.json",
    ] {
        let p = load_example(name).unwrap();
        let o = eval::baseline(&p, &loose_req(&p), &PriceTable::default(), &l);
        let m = evaluate(&p, &l);
        let mtow = if p.drone_type == DroneType::Multirotor {
            m.mr.m_mtow
        } else {
            m.weight.m_mtow
        };
        assert_eq!(o.mtow_kg, mtow, "{name}");
        assert_eq!(o.pack_wh, m.weight.pack_wh, "{name}");
        assert!(o.endurance_min.is_finite(), "{name}");
    }
}

#[test]
fn apply_round_trip_matches_prediction() {
    let l = lib();
    for name in ["fixed_wing_2kg_1600mm.json", "quad_250_x.json"] {
        let mut p = load_example(name).unwrap();
        let req = loose_req(&p);
        let space = SearchSpace::default_for(&p, &l);
        let fam = Family::of(p.drone_type).unwrap();
        let (idx, d) = space.enumerate(fam).swap_remove(1);
        let predicted = evaluate_design(&p, &req, &d, idx, &PriceTable::default(), &l);
        let (after, rows) = preview(&p, &req, &d, &l);
        assert!(!rows.is_empty(), "{name}: the preview lists changes");
        apply(&mut p, &after);
        let m = evaluate(&p, &l);
        let mtow = if fam == Family::Multirotor {
            m.mr.m_mtow
        } else {
            m.weight.m_mtow
        };
        assert!((mtow - predicted.mtow_kg).abs() < 1e-12, "{name}");
        let again = eval::baseline(&p, &req, &PriceTable::default(), &l);
        assert!((again.endurance_min - predicted.endurance_min).abs() < 1e-9);
        assert!((again.cost.total - predicted.cost.total).abs() < 1e-9);
    }
}

#[test]
fn applied_design_survives_simple_mode_sync() {
    use crate::calc::presets::{self, Ctx};
    let l = lib();
    for dt in [DroneType::FixedWingConventional, DroneType::Multirotor] {
        let mut p = if dt == DroneType::Multirotor {
            load_example("quad_250_x.json").unwrap()
        } else {
            Project::default()
        };
        presets::testutil::apply_all(&mut p, &l);
        assert!(p.aero_simple.simple_mode);
        let req = loose_req(&p);
        let fam = Family::of(p.drone_type).unwrap();
        let mut space = SearchSpace::default_for(&p, &l);
        // Move clearly away from the simple-mode values.
        let tw = if fam == Family::Multirotor { 3.2 } else { 0.9 };
        space.tw = Range::new(tw, tw, 1);
        let (_, d) = space.enumerate(fam).pop().unwrap();
        let (after, _) = preview(&p, &req, &d, &l);
        apply(&mut p, &after);
        let snapshot = p.clone();
        for _ in 0..3 {
            let m = evaluate(&p, &l);
            let ctx = Ctx::from_model(&p, &m, &l.materials);
            presets::sync(&mut p, &ctx);
        }
        let fields: &[presets::Field] = if fam == Family::Multirotor {
            &TOUCHED_FIELDS_MR
        } else {
            &TOUCHED_FIELDS_FW
        };
        for f in fields {
            assert_eq!(f.get(&p), f.get(&snapshot), "{dt:?} {f:?} overwritten");
        }
        assert_eq!(p.b, snapshot.b);
        assert_eq!(p.n_parallel, snapshot.n_parallel);
    }
}

#[test]
fn vtol_is_reported_unsupported_and_grids_are_capped() {
    let l = lib();
    let v = load_example("vtol_quadplane.json").unwrap();
    let j = job(v.clone(), loose_req(&v), SearchSpace::default_for(&v, &l));
    assert!(matches!(
        search::run(&j, &AtomicUsize::new(0), &AtomicBool::new(false)),
        Err(SweepError::Unsupported)
    ));
    let p = Project::default();
    let mut big = SearchSpace::default_for(&p, &l);
    big.span_m.steps = 50;
    big.aspect.steps = 50;
    let j = job(p.clone(), loose_req(&p), big);
    assert!(matches!(search::check(&j), Err(SweepError::TooLarge(_))));
    let mut empty = SearchSpace::default_for(&p, &l);
    empty.cells.clear();
    let j = job(p, loose_req(&Project::default()), empty);
    assert_eq!(search::check(&j), Err(SweepError::Empty));
}

#[test]
fn sweep_is_deterministic_and_cancellable() {
    let p = Project::default();
    let j = job(p.clone(), loose_req(&p), small_fw_space(&p));
    let a = run_job(&j);
    let b = run_job(&j);
    assert_eq!(a.front, b.front);
    assert_eq!(a.picks, b.picks);
    for (x, y) in a.outcomes.iter().zip(&b.outcomes) {
        assert_eq!(x.idx, y.idx);
        assert_eq!(x.endurance_min.to_bits(), y.endurance_min.to_bits());
    }
    let cancelled = search::run(&j, &AtomicUsize::new(0), &AtomicBool::new(true)).expect("runs");
    assert!(cancelled.cancelled);
    assert!(cancelled.outcomes.is_empty());
}

#[test]
fn impossible_requirements_give_the_closest_design() {
    let p = Project::default();
    let req = Requirements {
        endurance_min: 600.0,
        ..loose_req(&p)
    };
    let r = run_job(&job(p.clone(), req.clone(), small_fw_space(&p)));
    assert!(r.front.is_empty());
    let c = r.picks.closest.expect("closest miss");
    let o = &r.outcomes[c];
    assert!(!o.feasible());
    assert!(o.violations().iter().any(|v| v.limit == Limit::Endurance));
    let lines = explain(&r, c, Role::Closest, &req);
    assert!(lines[0].key.starts_with("opt.why.misses"));
}

#[test]
fn explanations_name_the_active_constraint() {
    let p = Project::default();
    let mut req = loose_req(&p);
    let r = run_job(&job(p.clone(), req.clone(), small_fw_space(&p)));
    // Set the mass limit just above the lightest feasible design: that limit becomes active.
    let light = r.picks.lightest.unwrap();
    req.mtow_max_kg = r.outcomes[light].mtow_kg * 1.01;
    let r = run_job(&job(p.clone(), req.clone(), small_fw_space(&p)));
    let i = r.picks.lightest.unwrap();
    let lines = explain(&r, i, Role::Lightest, &req);
    assert!(
        lines.iter().any(|l| l.key == Limit::Mtow.tight_key()),
        "{lines:?}"
    );
    // Neighbour sentences point at real neighbours.
    for n in explain::neighbours(&r, i) {
        let a = r.outcomes[i].idx;
        let b = r.outcomes[n.index].idx;
        let diff = (0..space::DIMS).filter(|&k| a[k] != b[k]).count();
        assert_eq!(diff, 1);
    }
}

#[test]
fn every_optimizer_key_is_translated() {
    let tr = crate::i18n::tr_table();
    let en = crate::i18n::en_table();
    let sources = [
        include_str!("mod.rs"),
        include_str!("apply.rs"),
        include_str!("eval.rs"),
        include_str!("explain.rs"),
        include_str!("pareto.rs"),
        include_str!("prices.rs"),
        include_str!("prop_catalog.rs"),
        include_str!("search.rs"),
        include_str!("space.rs"),
        include_str!("../ui/optimizer.rs"),
    ];
    let mut found = 0;
    for src in sources {
        for part in src.split('"').skip(1).step_by(2) {
            if part.starts_with("opt.")
                && part
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || c == '.' || c == '_')
            {
                found += 1;
                assert!(tr.contains_key(part), "tr.json misses {part}");
                assert!(en.contains_key(part), "en.json misses {part}");
            }
        }
    }
    assert!(found > 60, "found {found} keys");
}

#[test]
fn default_space_is_affordable() {
    let l = lib();
    for name in [
        "fixed_wing_2kg_1600mm.json",
        "flying_wing_1200mm.json",
        "quad_250_x.json",
        "hexa_550_x.json",
    ] {
        let p = load_example(name).unwrap();
        let s = SearchSpace::default_for(&p, &l);
        let n = s.size(Family::of(p.drone_type).unwrap());
        // With the standard catalog, all 12 fixed-wing sizes in 8..12 in are swept
        // (10,368 points for fixed-wing examples, vs 9 synthetic grid points before),
        // still well below MAX_GRID (40,000).
        assert!(n > 50 && n <= 12_000, "{name}: {n}");
    }
}

/// Feasible outcome with the longest flight time.
fn best_endurance(r: &SweepResult) -> &Outcome {
    r.outcomes
        .iter()
        .filter(|o| o.feasible() && o.endurance_min.is_finite())
        .max_by(|a, b| a.endurance_min.total_cmp(&b.endurance_min))
        .expect("a feasible design")
}

#[test]
fn multirotor_best_endurance_is_not_the_smallest_rotor() {
    let l = lib();
    let mut default_mr = Project::default();
    default_mr.set_drone_type(DroneType::Multirotor);
    let samples = [
        ("default", default_mr),
        ("quad_250_x", load_example("quad_250_x.json").unwrap()),
        ("hexa_550_x", load_example("hexa_550_x.json").unwrap()),
    ];
    for (name, p) in samples {
        // Both default cells: with the frame kept, the small default packs cannot deliver the
        // current of every rotor size, so the high-current cell is needed for a feasible set.
        let space = SearchSpace::default_for(&p, &l);
        let smallest = space
            .matching_props(Family::Multirotor)
            .first()
            .expect("at least one matching MR catalog prop")
            .diameter_in;
        let r = run_job(&job(p.clone(), loose_req(&p), space));
        let best = best_endurance(&r);
        let d_in = best.design.prop_d_m / INCH;
        assert!(
            d_in > smallest + 1e-6,
            "{name}: best endurance at the smallest rotor ({d_in:.1} in)"
        );
    }
}

#[test]
fn fixed_wing_best_endurance_has_a_sensible_pitch_speed() {
    let l = lib();
    for p in [
        Project::default(),
        load_example("flying_wing_1200mm.json").unwrap(),
    ] {
        let mut space = SearchSpace::default_for(&p, &l);
        space.cells.truncate(1);
        let req = loose_req(&p);
        let r = run_job(&job(p.clone(), req.clone(), space));
        let best = best_endurance(&r);
        let t = space::trial(&p, &req, &best.design, &l);
        let setup = crate::propcurves::build(&t.project, &t.model, &[Default::default(); 2]);
        let u = setup.forward.expect("forward unit");
        let op = u.operating_point(best.throttle, t.project.v_cr);
        let ratio = op.rpm / 60.0 * u.prop.pitch_m / t.project.v_cr;
        assert!(
            (1.0..=1.6).contains(&ratio),
            "{}: cruise pitch speed / cruise speed = {ratio:.2} ({:?})",
            p.name,
            best.design
        );
    }
}

#[test]
fn invalid_ranges_never_reach_results() {
    let p = Project::default();
    let mut space = small_fw_space(&p);
    // An out-of-range diameter window matches zero catalog props, so the sweep refuses to run.
    space.prop_d_in = Range::new(-2.0, 0.0, 2);
    assert_eq!(
        search::check(&job(p.clone(), loose_req(&p), space)),
        Err(SweepError::Empty)
    );
    // An invalid swept T/W with valid catalog props still produces only model errors.
    let mut bad_tw = small_fw_space(&p);
    bad_tw.tw = Range::new(0.0, 0.0, 1);
    let r = run_job(&job(p.clone(), loose_req(&p), bad_tw));
    assert!(r.front.is_empty());
    assert!(r.outcomes.iter().all(|o| o.model_error()));
    assert!(r.picks.closest.is_none());
    // Clamping a range into its bounds keeps it positive.
    let mut bad = Range::new(-1.0, f64::NAN, 3);
    bad.clamp_to(space::PROP_BOUNDS_IN);
    assert!(bad.values().iter().all(|&v| v >= space::PROP_BOUNDS_IN.0));
}

#[test]
fn closest_miss_prefers_a_design_that_flies() {
    let p = Project::default();
    let req = Requirements {
        endurance_min: 600.0,
        mtow_max_kg: 0.5,
        ..loose_req(&p)
    };
    let r = run_job(&job(p.clone(), req, small_fw_space(&p)));
    let c = r.picks.closest.expect("closest miss");
    assert!(r.outcomes[c].endurance_min.is_finite());
}

#[test]
fn stricter_thrust_limits_are_checked() {
    let l = lib();
    let p = Project::default();
    let req = loose_req(&p);
    let prices = PriceTable::default();
    let o = evaluate_design(&p, &req, &fw_design(&p), [0; space::DIMS], &prices, &l);
    for lim in [
        Limit::Launch,
        Limit::Climb,
        Limit::Motor,
        Limit::Clearance,
        Limit::BatteryFit,
    ] {
        assert!(o.slack(lim).is_some(), "{lim:?} not checked");
    }
    // Static T/W below the hand-launch floor fails the launch limit.
    let weak = evaluate_design(
        &p,
        &req,
        &Design {
            tw: 0.3,
            prop_d_m: 7.0 * INCH,
            pitch_m: 7.0 * INCH,
            ..fw_design(&p)
        },
        [0; space::DIMS],
        &prices,
        &l,
    );
    assert!(
        weak.slack(Limit::Launch).unwrap() < 0.0,
        "{:?}",
        weak.checks
    );
    // Multirotor: hover reserve uses the 70 % throttle / T/W 2 rule.
    let q = load_example("quad_250_x.json").unwrap();
    let d = Design {
        span_m: 0.0,
        aspect: 0.0,
        cell: l.cells[0].name.clone(),
        series: 4,
        parallel: 1,
        tw: 1.8,
        prop_d_m: q.mr_d_prop,
        pitch_m: 0.0,
        prop_blades: 2,
        prop_label: "5x2.5".into(),
    };
    let o = evaluate_design(&q, &loose_req(&q), &d, [0; space::DIMS], &prices, &l);
    assert!(o.slack(Limit::HoverThrottle).unwrap() < 0.0);
}

#[test]
fn multirotor_resize_moves_components_and_plate() {
    let l = lib();
    let q = load_example("quad_250_x.json").unwrap();
    let d = Design {
        span_m: 0.0,
        aspect: 0.0,
        cell: l.cells[0].name.clone(),
        series: 4,
        parallel: 2,
        tw: 2.5,
        prop_d_m: q.mr_d_prop * 1.4,
        pitch_m: 0.0,
        prop_blades: 2,
        prop_label: "7x3.5".into(),
    };
    let req = Requirements {
        allow_frame_resize: true,
        ..loose_req(&q)
    };
    let t = space::trial(&q, &req, &d, &l);
    let ratio = t.project.mr_frame_size / q.mr_frame_size;
    assert!(ratio > 1.2);
    assert!((t.project.mr_r_plate - q.mr_r_plate * ratio).abs() < 1e-12);
    for (a, b) in t.project.mr_components.iter().zip(&q.mr_components) {
        assert!((a.x - b.x * ratio).abs() < 1e-12);
    }
}

#[test]
fn quad_250_keeps_its_frame_unless_resize_is_allowed() {
    let l = lib();
    let q = load_example("quad_250_x.json").unwrap();
    let fit_m = space::frame_max_prop_m(&q);
    assert!(
        fit_m / INCH < 7.0,
        "a 7 in rotor must not fit a 250 mm quad"
    );
    let default_space = SearchSpace::default_for(&q, &l);
    assert!(
        default_space
            .matching_props(Family::Multirotor)
            .iter()
            .all(|pr| pr.diameter_in * INCH <= fit_m + 1e-9),
        "{:?}",
        default_space.prop_d_in
    );
    // A hand-widened range still never gives a feasible or suggested rotor that does not fit.
    let mut wide = default_space.clone();
    wide.cells.truncate(1);
    wide.series = IntRange { lo: 4, hi: 4 };
    wide.parallel = IntRange { lo: 1, hi: 2 };
    wide.tw = Range::new(2.6, 2.6, 1);
    wide.prop_d_in = Range::new(3.0, 7.0, 5);
    let req = loose_req(&q);
    let r = run_job(&job(q.clone(), req.clone(), wide.clone()));
    for o in r.outcomes.iter().filter(|o| o.feasible()) {
        assert!(o.design.prop_d_m <= fit_m + 1e-9, "{:?}", o.design);
        assert!((o.frame_size_m - q.mr_frame_size).abs() < 1e-12);
    }
    for (_, i) in pareto::top3(&r.picks) {
        assert!(r.outcomes[i].design.prop_d_m <= fit_m + 1e-9);
    }
    let seven = |r: &SweepResult| {
        r.outcomes
            .iter()
            .find(|o| (o.design.prop_d_m / INCH - 7.0).abs() < 1e-6 && o.design.parallel == 1)
            .cloned()
            .expect("7 in candidate")
    };
    let s7 = seven(&r);
    assert!(s7.slack(Limit::Clearance).unwrap() < 0.0, "{:?}", s7.checks);
    assert!(!s7.feasible());
    // With the frame allowed to grow, the 7 in rotor gets a bigger frame that fits it.
    let resize = Requirements {
        allow_frame_resize: true,
        ..req
    };
    let r2 = run_job(&job(q.clone(), resize, wide));
    let s7 = seven(&r2);
    assert!(s7.frame_size_m > 1.2 * q.mr_frame_size);
    assert!(s7.slack(Limit::Clearance).unwrap() >= 0.0);
}

#[test]
fn multirotor_current_limit_is_not_a_false_active_limit() {
    let l = lib();
    let prices = PriceTable::default();
    for name in ["quad_250_x.json", "hexa_550_x.json"] {
        let q = load_example(name).unwrap();
        let o = eval::baseline(&q, &loose_req(&q), &prices, &l);
        let motor = o.slack(Limit::Motor).expect("motor checked");
        assert!(motor > eval::NEAR_LIMIT, "{name}: motor slack {motor:.3}");
    }
}

#[test]
fn invalid_climb_or_launch_speed_fails() {
    let l = lib();
    let prices = PriceTable::default();
    for (v_y, v_launch) in [
        (0.0, 11.0),
        (-3.0, 11.0),
        (f64::NAN, 11.0),
        (12.5, 0.0),
        (12.5, f64::INFINITY),
    ] {
        let mut p = Project::default();
        p.v_y = v_y;
        p.v_launch = v_launch;
        assert!(!evaluate(&p, &l).inputs_ok, "v_y {v_y} v_launch {v_launch}");
        let o = evaluate_design(
            &p,
            &loose_req(&p),
            &fw_design(&p),
            [0; space::DIMS],
            &prices,
            &l,
        );
        assert!(
            !o.feasible() && o.model_error(),
            "v_y {v_y} v_launch {v_launch}"
        );
    }
}

#[test]
fn catalog_has_no_duplicates_and_all_values_positive() {
    let cat = prop_catalog::standard_catalog();
    assert!(cat.len() >= 40, "expected full catalog, got {}", cat.len());
    let mut labels = std::collections::HashSet::new();
    for entry in cat {
        assert!(!entry.label.trim().is_empty());
        assert!(
            labels.insert(entry.label.as_str()),
            "duplicate catalog label: {}",
            entry.label
        );
        assert!(
            entry.diameter_in.is_finite() && entry.diameter_in > 0.0,
            "{}",
            entry.label
        );
        assert!(
            entry.pitch_in.is_finite() && entry.pitch_in > 0.0,
            "{}",
            entry.label
        );
        assert!(entry.blades >= 1, "{}", entry.label);
    }
    // Verify required standard sizes are present for their categories.
    for fw_label in [
        "6x4", "7x4", "7x5", "8x4", "8x6", "9x4.5", "9x6", "10x5", "10x6", "10x7", "11x5.5",
        "11x7", "11x8", "12x6", "12x8", "13x6.5", "13x8", "14x7", "14x8.5", "15x8", "16x8",
    ] {
        assert!(
            cat.iter()
                .any(|e| e.label == fw_label && e.matches_family(Family::FixedWing)),
            "missing fixed-wing prop {fw_label}"
        );
    }
    for mr_label in [
        "3x3x3",
        "4x4.3x3",
        "5x4.3x3",
        "5x4.5",
        "5.1x4.6x3",
        "6x4",
        "6x4.5x3",
        "7x3.5",
        "7x4x3",
        "8x4.5",
        "9x4.5",
        "10x3.3",
        "10x4.5",
        "11x4.5",
        "12x4",
        "12x4.5",
        "13x4.4",
        "14x4.8",
        "15x5",
        "15x5.5",
        "16x5.4",
        "17x5.8",
        "18x6.1",
    ] {
        assert!(
            cat.iter()
                .any(|e| e.label == mr_label && e.matches_family(Family::Multirotor)),
            "missing multirotor prop {mr_label}"
        );
    }
}

#[test]
fn optimizer_picks_are_catalog_or_user_sizes() {
    let l = lib();
    let mut default_mr = Project::default();
    default_mr.set_drone_type(DroneType::Multirotor);
    let cases = [
        ("default_fixed_wing", Project::default()),
        ("default_multirotor", default_mr),
        ("quad_250_x", load_example("quad_250_x.json").unwrap()),
    ];
    for (name, p) in cases {
        let fam = Family::of(p.drone_type).unwrap();
        let req = loose_req(&p);
        let space = SearchSpace::default_for(&p, &l);
        let r = run_job(&job(p.clone(), req, space));
        let picks = [
            ("balanced", r.picks.balanced),
            ("cheapest", r.picks.cheapest),
            ("longest", r.picks.longest),
            ("lightest", r.picks.lightest),
        ];
        for (role_name, idx) in picks {
            let i = idx.unwrap_or_else(|| panic!("{name}: missing {role_name} pick"));
            let o = &r.outcomes[i];
            let d = &o.design;
            assert!(
                prop_catalog::is_catalog_or_user_prop(
                    d.prop_d_m,
                    d.pitch_m,
                    d.prop_blades,
                    fam,
                    &p.opt_user_props,
                ),
                "{name} {role_name} pick {:?} ({} blades) is not in catalog",
                d.prop_label,
                d.prop_blades
            );
            eprintln!(
                "PICK {name} {role_name}: {} ({:.2} min, {:.2} kg)",
                d.prop_label, o.endurance_min, o.mtow_kg
            );
        }
    }
}

#[test]
fn user_props_persist_and_enter_sweep() {
    let l = lib();
    // Old project JSON without opt_user_props / mr_prop_pitch / prop_blades loads cleanly.
    let old_json = r#"{"name":"Legacy","drone_type":"FixedWingConventional"}"#;
    let legacy = Project::from_json(old_json).expect("legacy project loads");
    assert!(legacy.opt_user_props.is_empty());
    assert_eq!(legacy.effective_prop_blades(), 2);

    // User entry round-trips through JSON and enters the sweep.
    let mut p = Project::default();
    p.opt_user_props.push(UserProp {
        diameter_in: 10.5,
        pitch_in: 6.3,
        blades: 3,
        category: PropCategory::FixedWing,
    });
    let json = p.to_json().unwrap();
    let loaded = Project::from_json(&json).unwrap();
    assert_eq!(loaded.opt_user_props.len(), 1);
    assert_eq!(loaded.opt_user_props[0].label(), "10.5x6.3x3");

    let space = SearchSpace::default_for(&loaded, &l);
    let matched = space.matching_props(Family::FixedWing);
    assert!(
        matched
            .iter()
            .any(|m| m.label == "10.5x6.3x3" && m.user_added),
        "user prop should be in matching_props"
    );
    assert!(
        space
            .matching_props(Family::Multirotor)
            .iter()
            .all(|m| m.label != "10.5x6.3x3"),
        "FixedWing-only user prop must not enter Multirotor sweep"
    );
    let has_in_grid = space
        .enumerate(Family::FixedWing)
        .iter()
        .any(|(_, d)| d.prop_label == "10.5x6.3x3" && d.prop_blades == 3);
    assert!(has_in_grid);
}
