// SPDX-License-Identifier: AGPL-3.0-or-later
//! Single source of navigation: phase-grouped tab sections from [`TAB_META`], level filtering,
//! prerequisite lock checks, and guided step-by-step progression.
use crate::calc::Model;
use crate::i18n::t;
use crate::project::{DroneType, Project, WizardStepState};
use crate::ui::components::StepVisual;
use crate::ui::tabs::{Phase, Tab};
use crate::ui::wizard::{self, StepId};

/// Navigation target in the left panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NavTarget {
    Tab(Tab),
}

#[derive(Clone, Debug)]
pub struct NavEntry {
    pub target: NavTarget,
    pub tab: Tab,
    pub number: usize,
    pub title: &'static str,
    pub visual: StepVisual,
    pub selected: bool,
    pub clickable: bool,
    pub locked_reason: Option<(StepId, &'static str)>,
}

#[derive(Clone, Debug)]
pub struct NavSection {
    pub phase: Phase,
    pub title: &'static str,
    pub entries: Vec<NavEntry>,
}

/// Strips "Adım N: " / "Step N: " prefix for compact display.
pub fn strip_step_prefix(title: &'static str) -> &'static str {
    for word in ["Adım", "Step"] {
        if let Some(rest) = title.strip_prefix(word) {
            let rest = rest.trim_start();
            let digits = rest.chars().take_while(|c| c.is_ascii_digit()).count();
            if digits > 0 {
                if let Some(after) = rest[digits..].strip_prefix(':') {
                    return after.trim_start();
                }
            }
        }
    }
    title
}

/// Primary wizard step corresponding to a core tab (for prerequisite checks and step-state visuals).
pub fn primary_step_for_tab(tab: Tab, dt: DroneType) -> Option<StepId> {
    match tab {
        Tab::Mission => Some(StepId::Mission),
        Tab::Weight => Some(StepId::Weight),
        Tab::Geometry => Some(StepId::Geometry),
        Tab::Multirotor => Some(StepId::MrFrame),
        Tab::Aero => Some(StepId::Aero),
        Tab::DesignPoint => Some(StepId::DesignPoint),
        Tab::Endurance => Some(StepId::Endurance),
        Tab::Propulsion => Some(StepId::Propulsion),
        Tab::Stability => Some(if dt == DroneType::Multirotor {
            StepId::MrCG
        } else {
            StepId::Stability
        }),
        Tab::Structure => Some(if dt == DroneType::Multirotor {
            StepId::MrStructure
        } else {
            StepId::Structure
        }),
        Tab::Summary => Some(StepId::Summary),
        _ => None,
    }
}

/// Returns the blocking prerequisite step and error message if `tab`'s prerequisites are invalid.
pub fn tab_prereq_error(tab: Tab, p: &Project, m: &Model) -> Option<(StepId, &'static str)> {
    let dt = p.drone_type;
    if tab == Tab::FlightSim {
        if let Err(step) = sim_gate(p, m) {
            let err = wizard::validate_step(step, p, m)
                .err()
                .unwrap_or_else(|| t("wizard.missing_step"));
            return Some((step, err));
        }
        return None;
    }
    if matches!(tab, Tab::Mission | Tab::Library) {
        return None;
    }
    if matches!(tab, Tab::Optimizer | Tab::Regulation) {
        let reqs: &[StepId] = if dt == DroneType::Multirotor {
            &[StepId::Mission, StepId::MrFrame, StepId::Weight]
        } else {
            &[StepId::Mission, StepId::Weight]
        };
        for &s in reqs {
            if let Err(err) = wizard::validate_step(s, p, m) {
                return Some((s, err));
            }
        }
        return None;
    }
    if let Some(target_step) = primary_step_for_tab(tab, dt) {
        let steps = wizard::steps_for(dt);
        for &s in &steps {
            if s == target_step {
                return None;
            }
            if let Err(err) = wizard::validate_step(s, p, m) {
                return Some((s, err));
            }
        }
        return None;
    }
    wizard::first_invalid_step(p, m).map(|(_, step, err)| (step, err))
}

fn step_state_for_tab(p: &Project, tab: Tab) -> Option<WizardStepState> {
    let step = primary_step_for_tab(tab, p.drone_type)?;
    let idx = wizard::steps_for(p.drone_type)
        .iter()
        .position(|s| *s == step)?;
    p.step_states.get(idx).copied()
}

/// Phase-grouped navigation sections for the active drone type and `UiLevel`.
pub fn nav_sections(p: &Project, m: &Model, current_tab: Tab) -> Vec<NavSection> {
    let mut num = 0usize;
    Tab::grouped_for_level(p.drone_type, p.ui_level)
        .into_iter()
        .map(|(phase, tabs)| {
            let entries = tabs
                .into_iter()
                .map(|t| {
                    num += 1;
                    let locked_reason = tab_prereq_error(t, p, m);
                    let visual = if locked_reason.is_some() {
                        StepVisual::Locked
                    } else if t == current_tab {
                        StepVisual::Current
                    } else {
                        match step_state_for_tab(p, t) {
                            Some(WizardStepState::Completed) => StepVisual::Done,
                            Some(WizardStepState::NeedsUpdate) => StepVisual::NeedsUpdate,
                            _ => StepVisual::Available,
                        }
                    };
                    NavEntry {
                        target: NavTarget::Tab(t),
                        tab: t,
                        number: num,
                        title: t.label(),
                        visual,
                        selected: t == current_tab,
                        clickable: locked_reason.is_none(),
                        locked_reason,
                    }
                })
                .collect();
            NavSection {
                phase,
                title: phase.label(),
                entries,
            }
        })
        .collect()
}

/// Flat list of visible nav entries for the active drone type and `UiLevel`.
pub fn entries(p: &Project, m: &Model, tab: Tab) -> Vec<NavEntry> {
    nav_sections(p, m, tab)
        .into_iter()
        .flat_map(|s| s.entries)
        .collect()
}

fn sync_wizard_index_for_tab(p: &mut Project, tab: Tab) {
    if let Some(step) = primary_step_for_tab(tab, p.drone_type) {
        if let Some(idx) = wizard::steps_for(p.drone_type)
            .iter()
            .position(|s| *s == step)
        {
            p.wizard_step = idx;
        }
    }
}

/// Selects a tab if it is visible at the current `UiLevel` and its prerequisites are valid.
pub fn select(p: &mut Project, tab: &mut Tab, m: &Model, target: NavTarget) -> bool {
    let NavTarget::Tab(t) = target;
    if !Tab::tabs_for_level(p.drone_type, p.ui_level).contains(&t) {
        return false;
    }
    if tab_prereq_error(t, p, m).is_some() {
        return false;
    }
    let changed = *tab != t;
    *tab = t;
    sync_wizard_index_for_tab(p, t);
    changed
}

/// Guided core tabs available at the project's current `UiLevel`.
pub fn guided_tabs(p: &Project) -> Vec<Tab> {
    Tab::guided_tabs_for(p.drone_type, p.ui_level)
}

/// Current index within [`guided_tabs`], if `tab` is part of the guided core flow.
pub fn guided_index(p: &Project, tab: Tab) -> Option<usize> {
    guided_tabs(p).into_iter().position(|t| t == tab)
}

pub fn current_index(p: &Project) -> usize {
    let n = wizard::steps_for(p.drone_type).len();
    p.wizard_step.min(n.saturating_sub(1))
}

pub fn current_step(p: &Project) -> StepId {
    wizard::steps_for(p.drone_type)
        .get(current_index(p))
        .copied()
        .unwrap_or(StepId::Summary)
}

/// Returns `true` if the guided "Next >" action can advance from `tab`.
pub fn can_go_next(p: &Project, m: &Model, tab: Tab) -> bool {
    let list = guided_tabs(p);
    let Some(cur) = list.iter().position(|t| *t == tab) else {
        return false;
    };
    if cur + 1 >= list.len() {
        return false;
    }
    if let Some(step) = primary_step_for_tab(tab, p.drone_type) {
        if wizard::validate_step(step, p, m).is_err() {
            return false;
        }
    }
    tab_prereq_error(list[cur + 1], p, m).is_none()
}

/// Marks the current guided step completed and advances `tab` to the next guided tab.
pub fn go_next(p: &mut Project, m: &Model, tab: &mut Tab) -> bool {
    if !can_go_next(p, m, *tab) {
        return false;
    }
    let list = guided_tabs(p);
    let Some(cur) = list.iter().position(|t| *t == *tab) else {
        return false;
    };
    if let Some(step) = primary_step_for_tab(*tab, p.drone_type) {
        if let Some(w_idx) = wizard::steps_for(p.drone_type)
            .iter()
            .position(|s| *s == step)
        {
            if p.step_states.len() <= w_idx {
                p.step_states.resize(w_idx + 1, WizardStepState::NotVisited);
            }
            p.step_states[w_idx] = WizardStepState::Completed;
        }
    }
    let next = list[cur + 1];
    *tab = next;
    sync_wizard_index_for_tab(p, next);
    true
}

/// Moves `tab` back to the previous guided tab.
pub fn go_back(p: &mut Project, tab: &mut Tab) -> bool {
    let list = guided_tabs(p);
    let Some(cur) = list.iter().position(|t| *t == *tab) else {
        return false;
    };
    if cur == 0 {
        return false;
    }
    let prev = list[cur - 1];
    *tab = prev;
    sync_wizard_index_for_tab(p, prev);
    true
}

/// Maps a [`StepId`] to its corresponding [`Tab`].
pub fn tab_for_step(step: StepId, dt: DroneType) -> Option<Tab> {
    Some(match step {
        StepId::Mission => Tab::Mission,
        StepId::Weight => Tab::Weight,
        StepId::Geometry => Tab::Geometry,
        StepId::Aero => Tab::Aero,
        StepId::DesignPoint => Tab::DesignPoint,
        StepId::Endurance => Tab::Endurance,
        StepId::Propulsion => Tab::Propulsion,
        StepId::Stability => Tab::Stability,
        StepId::Structure | StepId::MrStructure => Tab::Structure,
        StepId::Summary | StepId::Outputs => Tab::Summary,
        StepId::MrFrame | StepId::MrPropulsion | StepId::MrBatteryLoiter => Tab::Multirotor,
        StepId::MrCG => {
            if dt == DroneType::Multirotor {
                Tab::Stability
            } else {
                Tab::Multirotor
            }
        }
    })
}

/// Maps a warning's area/message key to the [`StepId`] where it is configured.
pub fn step_for_warning(area_key: &str, msg_key: &str, dt: DroneType) -> Option<StepId> {
    let mr = dt == DroneType::Multirotor;
    let s = match area_key {
        "area.mission" => StepId::Mission,
        "area.weight" => StepId::Weight,
        "area.geometry" => StepId::Geometry,
        "area.aero" => StepId::Aero,
        "area.design_point" => StepId::DesignPoint,
        "area.range" => {
            if mr {
                StepId::MrBatteryLoiter
            } else {
                StepId::Endurance
            }
        }
        "area.propulsion" => StepId::Propulsion,
        "area.stability" => {
            if mr {
                StepId::MrCG
            } else {
                StepId::Stability
            }
        }
        "area.structure" => StepId::Structure,
        "area.mr_structure" => StepId::MrStructure,
        "area.multirotor" => {
            if msg_key.contains("overlap") || msg_key.contains("clearance") {
                StepId::MrFrame
            } else if msg_key.contains("current") {
                StepId::MrBatteryLoiter
            } else if msg_key.contains("cg_offset") {
                StepId::MrCG
            } else {
                StepId::MrPropulsion
            }
        }
        _ => return None,
    };
    if wizard::steps_for(dt).contains(&s) {
        Some(s)
    } else {
        None
    }
}

/// Navigates to the tab corresponding to `step`, promoting `UiLevel` if needed to reach it
/// and redirecting to the first invalid prerequisite if the target tab is locked.
pub fn go_to_step(p: &mut Project, tab: &mut Tab, m: &Model, step: StepId) -> bool {
    let Some(mut target) = tab_for_step(step, p.drone_type) else {
        return false;
    };
    if let Some((blocker, _)) = tab_prereq_error(target, p, m) {
        if let Some(blocker_tab) = tab_for_step(blocker, p.drone_type) {
            target = blocker_tab;
        }
    }
    if target.min_level() > p.ui_level {
        p.set_ui_level(target.min_level());
    }
    if !Tab::tabs_for_level(p.drone_type, p.ui_level).contains(&target) {
        return false;
    }
    let changed = *tab != target;
    *tab = target;
    sync_wizard_index_for_tab(p, target);
    changed
}

/// Leaves the flight simulator back to the Mission/Summary core view.
pub fn leave_sim(tab: &mut Tab) -> bool {
    if *tab == Tab::FlightSim {
        *tab = Tab::Summary;
        true
    } else {
        false
    }
}

/// The last wizard step that must be valid before the simulator can run.
pub fn sim_last_step(dt: DroneType) -> StepId {
    if dt == DroneType::Multirotor {
        StepId::MrBatteryLoiter
    } else {
        StepId::Stability
    }
}

/// `Ok` when the simulator tab is usable, otherwise the first step to fix.
pub fn sim_gate(p: &Project, m: &Model) -> Result<(), StepId> {
    let last = sim_last_step(p.drone_type);
    for step in wizard::steps_for(p.drone_type) {
        if wizard::validate_step(step, p, m).is_err() {
            return Err(step);
        }
        if step == last {
            break;
        }
    }
    let mass = if p.drone_type == DroneType::Multirotor {
        m.mr.m_mtow
    } else {
        m.weight.m_mtow
    };
    if !(mass.is_finite() && mass > 0.0) || !p.h.is_finite() {
        return Err(StepId::Weight);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::UiLevel;

    fn setup(dt: DroneType) -> (Project, Model) {
        let mut p = Project::default();
        p.set_drone_type(dt);
        let lib = crate::calc::Library::embedded();
        let m = crate::calc::evaluate(&p, &lib);
        wizard::sync_wizard_steps(&mut p, &m);
        (p, m)
    }

    #[test]
    fn list_titles_have_no_step_prefix() {
        assert_eq!(
            strip_step_prefix("Adım 7: Yapı & Kol Boyutlandırma"),
            "Yapı & Kol Boyutlandırma"
        );
        assert_eq!(strip_step_prefix("Step 7: Structure"), "Structure");
        assert_eq!(strip_step_prefix("Görev & Atmosfer"), "Görev & Atmosfer");
        assert_eq!(strip_step_prefix("Adım sayısı"), "Adım sayısı");
    }

    #[test]
    fn phase_sections_filter_by_level_and_preserve_strict_subsets() {
        for dt in DroneType::ALL {
            let (mut p, m) = setup(dt);
            p.set_ui_level(UiLevel::Simple);
            let simple: Vec<Tab> = entries(&p, &m, Tab::Mission)
                .into_iter()
                .map(|e| e.tab)
                .collect();
            p.set_ui_level(UiLevel::Advanced);
            let advanced: Vec<Tab> = entries(&p, &m, Tab::Mission)
                .into_iter()
                .map(|e| e.tab)
                .collect();
            p.set_ui_level(UiLevel::Expert);
            let expert: Vec<Tab> = entries(&p, &m, Tab::Mission)
                .into_iter()
                .map(|e| e.tab)
                .collect();

            assert!(simple.contains(&Tab::Mission));
            assert!(simple.contains(&Tab::Optimizer));
            assert!(simple.contains(&Tab::FlightSim));
            assert!(simple.contains(&Tab::Summary));

            assert!(simple.len() < advanced.len(), "{dt:?}: simple < advanced");
            assert!(advanced.len() < expert.len(), "{dt:?}: advanced < expert");
            assert!(simple.iter().all(|t| advanced.contains(t)));
            assert!(advanced.iter().all(|t| expert.contains(t)));
            assert_eq!(expert.len(), Tab::tabs_for(dt).len());
        }
    }

    #[test]
    fn next_and_back_walk_guided_tabs() {
        let (mut p, m) = setup(DroneType::FixedWingConventional);
        let mut tab = Tab::Mission;
        assert!(go_next(&mut p, &m, &mut tab));
        assert_eq!(tab, Tab::Weight);
        assert_eq!(p.step_states[0], WizardStepState::Completed);
        let e = entries(&p, &m, tab);
        let mission = e.iter().find(|x| x.tab == Tab::Mission).unwrap();
        assert_eq!(mission.visual, StepVisual::Done);
        let weight = e.iter().find(|x| x.tab == Tab::Weight).unwrap();
        assert_eq!(weight.visual, StepVisual::Current);
        assert!(go_back(&mut p, &mut tab));
        assert_eq!(tab, Tab::Mission);
        assert!(!go_back(&mut p, &mut tab));
    }

    /// "Next" walks the visible list one entry at a time (no skipping, same order and numbers as
    /// the left panel) at every level and for every vehicle type; "Back" walks it in reverse.
    #[test]
    fn next_visits_every_visible_step_in_order() {
        for dt in DroneType::ALL {
            for level in UiLevel::ALL {
                let (mut p, m) = setup(dt);
                p.set_ui_level(level);
                let visible: Vec<Tab> = entries(&p, &m, Tab::Mission)
                    .into_iter()
                    .map(|e| e.tab)
                    .collect();
                assert_eq!(guided_tabs(&p), visible, "{dt:?} {level:?}");
                assert_eq!(visible, Tab::tabs_for_level(dt, level), "{dt:?} {level:?}");
                let mut tab = visible[0];
                let mut visited = vec![tab];
                while go_next(&mut p, &m, &mut tab) {
                    visited.push(tab);
                    let e = entries(&p, &m, tab);
                    let cur = e.iter().find(|x| x.selected).unwrap();
                    assert_eq!(cur.tab, tab);
                    assert_eq!(cur.number, visited.len(), "{dt:?} {level:?} {tab:?}");
                    assert!(visited.len() <= visible.len(), "{dt:?} {level:?}");
                }
                assert_eq!(visited, visible, "{dt:?} {level:?}");
                let mut back = vec![tab];
                while go_back(&mut p, &mut tab) {
                    back.push(tab);
                }
                back.reverse();
                assert_eq!(back, visible, "{dt:?} {level:?}");
            }
        }
    }

    /// The optimizer is the optional last step: right after the summary, right before the
    /// simulator, and "Next" leaves it without running anything.
    #[test]
    fn optimizer_is_the_optional_step_before_the_simulator() {
        for dt in DroneType::ALL {
            for level in UiLevel::ALL {
                let (mut p, m) = setup(dt);
                p.set_ui_level(level);
                let list = guided_tabs(&p);
                let opt = list.iter().position(|t| *t == Tab::Optimizer).unwrap();
                assert_eq!(list[opt + 1], Tab::FlightSim, "{dt:?} {level:?}");
                assert_eq!(Tab::Optimizer.phase(), Tab::FlightSim.phase());
                assert!(
                    list.iter().position(|t| *t == Tab::Summary).unwrap() < opt,
                    "{dt:?} {level:?}"
                );
                if level == UiLevel::Simple {
                    assert_eq!(
                        &list[list.len() - 3..],
                        &[Tab::Summary, Tab::Optimizer, Tab::FlightSim]
                    );
                }
                let before = p.clone();
                let mut tab = Tab::Optimizer;
                assert!(can_go_next(&p, &m, tab), "{dt:?} {level:?}");
                assert!(go_next(&mut p, &m, &mut tab));
                assert_eq!(tab, Tab::FlightSim);
                // Skipping the optimizer changes no design value.
                let mut a = p.clone();
                a.wizard_step = before.wizard_step;
                a.step_states = before.step_states.clone();
                assert_eq!(a.to_json().unwrap(), before.to_json().unwrap());
            }
        }
    }

    #[test]
    fn entries_have_one_selected_and_first_is_current() {
        for dt in DroneType::ALL {
            for level in UiLevel::ALL {
                let (mut p, m) = setup(dt);
                p.set_ui_level(level);
                let e = entries(&p, &m, Tab::Mission);
                assert_eq!(e.iter().filter(|x| x.selected).count(), 1);
                assert_eq!(e[0].tab, Tab::Mission);
                assert_eq!(e[0].visual, StepVisual::Current);
                for (i, x) in e.iter().enumerate() {
                    assert_eq!(x.number, i + 1, "{dt:?} {level:?}");
                    assert!(
                        !x.title.starts_with("Adım") && !x.title.starts_with("Step"),
                        "{}",
                        x.title
                    );
                }
            }
        }
    }

    #[test]
    fn invalid_step_locks_dependent_tabs_without_hiding_them() {
        let mut p = Project::default();
        p.m_avionics = 0.0; // Weight step invalid
        p.set_ui_level(UiLevel::Expert);
        let lib = crate::calc::Library::embedded();
        let m = crate::calc::evaluate(&p, &lib);

        let all = entries(&p, &m, Tab::Weight);
        assert_eq!(all.len(), Tab::tabs_for(p.drone_type).len());

        let mission_entry = all.iter().find(|e| e.tab == Tab::Mission).unwrap();
        assert_ne!(mission_entry.visual, StepVisual::Locked);
        let weight_entry = all.iter().find(|e| e.tab == Tab::Weight).unwrap();
        assert_ne!(weight_entry.visual, StepVisual::Locked);

        let aero_entry = all.iter().find(|e| e.tab == Tab::Aero).unwrap();
        assert_eq!(aero_entry.visual, StepVisual::Locked);
        assert_eq!(aero_entry.locked_reason.unwrap().0, StepId::Weight);

        let mut tab = Tab::Weight;
        assert!(!can_go_next(&p, &m, tab));
        assert!(!go_next(&mut p, &m, &mut tab));
        assert_eq!(tab, Tab::Weight);
        assert!(!select(&mut p, &mut tab, &m, NavTarget::Tab(Tab::Aero)));
        assert_eq!(tab, Tab::Weight);

        // Jumping to Structure redirects to the invalid blocker (Weight).
        go_to_step(&mut p, &mut tab, &m, StepId::Structure);
        assert_eq!(tab, Tab::Weight);
    }

    #[test]
    fn select_respects_level_and_vehicle_scope() {
        let (mut p, m) = setup(DroneType::FixedWingConventional);
        let mut tab = Tab::Mission;
        assert!(select(&mut p, &mut tab, &m, NavTarget::Tab(Tab::Aero)));
        assert_eq!(tab, Tab::Aero);

        // WindTunnel is Advanced, so rejected in Simple mode.
        assert!(!select(
            &mut p,
            &mut tab,
            &m,
            NavTarget::Tab(Tab::WindTunnel)
        ));
        p.set_ui_level(UiLevel::Advanced);
        assert!(select(
            &mut p,
            &mut tab,
            &m,
            NavTarget::Tab(Tab::WindTunnel)
        ));
        assert_eq!(tab, Tab::WindTunnel);

        // RfEmi is Expert, so rejected in Advanced mode.
        assert!(!select(&mut p, &mut tab, &m, NavTarget::Tab(Tab::RfEmi)));
        p.set_ui_level(UiLevel::Expert);
        assert!(select(&mut p, &mut tab, &m, NavTarget::Tab(Tab::RfEmi)));

        // Multirotor tab is never selectable for FixedWingConventional.
        assert!(!select(
            &mut p,
            &mut tab,
            &m,
            NavTarget::Tab(Tab::Multirotor)
        ));
    }

    #[test]
    fn warnings_map_to_existing_steps() {
        let fw = DroneType::FixedWingConventional;
        let mr = DroneType::Multirotor;
        assert_eq!(
            step_for_warning("area.geometry", "x", fw),
            Some(StepId::Geometry)
        );
        assert_eq!(
            step_for_warning("area.stability", "x", mr),
            Some(StepId::MrCG)
        );
        assert_eq!(
            step_for_warning("area.multirotor", "warn.mr.prop_overlap", mr),
            Some(StepId::MrFrame)
        );
        assert_eq!(
            step_for_warning("area.multirotor", "warn.mr.hover_current_high", mr),
            Some(StepId::MrBatteryLoiter)
        );
        assert_eq!(step_for_warning("area.general", "x", fw), None);
        assert_eq!(
            step_for_warning("area.multirotor", "warn.mr.tw_low", fw),
            None
        );
        for dt in DroneType::ALL {
            let (p, m) = setup(dt);
            for w in &m.warnings {
                if w.area_key != "area.general" {
                    let _ = step_for_warning(w.area_key, w.msg_key, p.drone_type);
                }
            }
        }
    }

    #[test]
    fn go_to_step_promotes_level_if_target_requires_it() {
        let (mut p, m) = setup(DroneType::FixedWingConventional);
        let mut tab = Tab::Mission;
        assert_eq!(p.ui_level, UiLevel::Simple);
        assert!(go_to_step(&mut p, &mut tab, &m, StepId::Stability));
        assert_eq!(tab, Tab::Stability);
        assert_eq!(p.ui_level, UiLevel::Advanced);
        // Every step of every type leads to a tab that exists for that type.
        for dt in DroneType::ALL {
            for s in wizard::steps_for(dt) {
                let t = tab_for_step(s, dt).expect("step has a tab");
                assert!(Tab::tabs_for(dt).contains(&t), "{dt:?} {s:?} -> {t:?}");
            }
        }
    }

    /// Jumping to a step opens a tab that shows that step for the drone type, and the tab's
    /// primary step agrees with it (multirotor "Weight" goes to the Weight tab, not Multirotor).
    #[test]
    fn tab_for_step_opens_a_tab_showing_that_step() {
        for dt in DroneType::ALL {
            for s in wizard::steps_for(dt) {
                if s == StepId::Outputs {
                    continue;
                }
                let tab = tab_for_step(s, dt).expect("step has a tab");
                let screen = crate::ui::steps::screen_for_tab(tab, dt);
                assert!(
                    crate::ui::steps::tests::screen_covers_step(screen, s, dt),
                    "{dt:?} {s:?} -> {tab:?} ({screen:?})"
                );
                let primary = primary_step_for_tab(tab, dt).expect("core tab");
                assert_eq!(tab_for_step(primary, dt), Some(tab), "{dt:?} {tab:?}");
            }
        }
        assert_eq!(
            tab_for_step(StepId::Weight, DroneType::Multirotor),
            Some(Tab::Weight)
        );
    }

    /// The simulator is an entry of the list; choosing another entry leaves it.
    #[test]
    fn choosing_another_entry_leaves_the_simulator() {
        for dt in DroneType::ALL {
            let (mut p, m) = setup(dt);
            let e = entries(&p, &m, Tab::FlightSim);
            assert!(e.iter().any(|x| x.tab == Tab::FlightSim && x.selected));
            let mut tab = Tab::FlightSim;
            assert!(select(&mut p, &mut tab, &m, NavTarget::Tab(Tab::Mission)));
            assert_eq!(tab, Tab::Mission);
            let mut tab = Tab::FlightSim;
            assert!(leave_sim(&mut tab));
            assert_eq!(tab, Tab::Summary);
        }
    }

    fn sample_projects() -> Vec<Project> {
        [
            include_str!("../../../examples/fixed_wing_2kg_1600mm.json"),
            include_str!("../../../examples/flying_wing_1200mm.json"),
            include_str!("../../../examples/hexa_550_x.json"),
            include_str!("../../../examples/quad_250_x.json"),
            include_str!("../../../examples/quad_275_x.json"),
            include_str!("../../../examples/vtol_quadplane.json"),
        ]
        .into_iter()
        .map(|s| Project::from_json(s).expect("sample project"))
        .collect()
    }

    #[test]
    fn sim_gate_follows_the_needed_steps_for_every_type() {
        for dt in DroneType::ALL {
            let (mut p, m) = setup(dt);
            assert_eq!(sim_gate(&p, &m), Ok(()), "{dt:?} default design");
            // A multirotor's mass has no fixed-wing avionics item; break one of its own parts.
            if dt == DroneType::Multirotor {
                p.mr_m_motor = -1.0;
            } else {
                p.m_avionics = 0.0;
            }
            let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
            assert_eq!(sim_gate(&p, &m), Err(StepId::Weight), "{dt:?}");
            let (mut p, _) = setup(dt);
            p.h = f64::NAN;
            let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
            assert_eq!(sim_gate(&p, &m), Err(StepId::Mission), "{dt:?}");
        }
        let (mut p, _) = setup(DroneType::Multirotor);
        p.mr_v_cruise = 0.0;
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        assert_eq!(sim_gate(&p, &m), Err(StepId::MrBatteryLoiter));

        let (mut p, _) = setup(DroneType::FixedWingConventional);
        p.d_spar_i = p.d_spar_o;
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        assert_eq!(sim_gate(&p, &m), Ok(()));
        p.cl_alpha_2d = 0.0;
        let m = crate::calc::evaluate(&p, &crate::calc::Library::embedded());
        assert_eq!(sim_gate(&p, &m), Err(StepId::Aero));
    }

    #[test]
    fn sim_gate_is_open_on_the_sample_projects() {
        let lib = crate::calc::Library::embedded();
        for p in sample_projects() {
            let m = crate::calc::evaluate(&p, &lib);
            assert_eq!(sim_gate(&p, &m), Ok(()), "{:?}", p.drone_type);
        }
    }
}
