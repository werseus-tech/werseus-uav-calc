// SPDX-License-Identifier: AGPL-3.0-or-later
//! Görevden başla: yeni projede isteğe bağlı başlangıç. Kullanıcı görev türünü ve birkaç ana
//! gereksinimi (faydalı yük, havada kalma, menzil) seçer; uygun drone türü ve mevcut örnek
//! projelerden (examples/) makul bir başlangıç tasarımı seçilir, basit mod görev cevapları ve
//! gereksinimler doldurulur. Yeni formül yoktur; mevcut şablon ve ön ayarlar yeniden kullanılır.
use crate::calc::presets::mission::{EnduranceGoal, Goal, Launch, PayloadClass};
use crate::project::{DesignRequirements, DroneType, MrComponent, Project};

/// Görev türü.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MissionKind {
    /// Haritalama / alan taraması.
    Survey,
    /// FPV / yarış.
    Fpv,
    /// Yük taşıma / teslimat.
    Delivery,
    /// Uzun süre havada kalma (gözetleme).
    LongEndurance,
    /// Yarışma (TEKNOFEST / SAE Aero şablonu ile).
    Competition,
}

impl MissionKind {
    pub const ALL: [MissionKind; 5] = [
        MissionKind::Survey,
        MissionKind::Fpv,
        MissionKind::Delivery,
        MissionKind::LongEndurance,
        MissionKind::Competition,
    ];
}

/// Başlangıç sorusunun cevapları.
#[derive(Clone, Debug, PartialEq)]
pub struct StarterInput {
    pub kind: MissionKind,
    /// Faydalı yük [kg].
    pub payload_kg: f64,
    /// İstenen havada kalma süresi [dk] (0 = belirtilmedi).
    pub endurance_min: f64,
    /// İstenen menzil [km] (0 = belirtilmedi).
    pub range_km: f64,
    /// Pistsiz / dikey kalkış gerekli mi?
    pub vertical: bool,
    /// Yarışma türünde seçilen yarışma şablonu kimliği.
    pub competition_id: String,
}

impl StarterInput {
    /// Görev türüne göre makul varsayılan gereksinimler.
    pub fn defaults_for(kind: MissionKind) -> Self {
        let (payload_kg, endurance_min, range_km, vertical, comp) = match kind {
            MissionKind::Survey => (0.25, 45.0, 20.0, false, ""),
            MissionKind::Fpv => (0.05, 5.0, 2.0, true, ""),
            MissionKind::Delivery => (1.0, 15.0, 5.0, true, ""),
            MissionKind::LongEndurance => (0.15, 90.0, 60.0, false, ""),
            MissionKind::Competition => (0.5, 10.0, 0.0, false, "teknofest_fixed_wing"),
        };
        StarterInput {
            kind,
            payload_kg,
            endurance_min,
            range_km,
            vertical,
            competition_id: comp.to_string(),
        }
    }
}

/// Seçilen başlangıç: tür, temel alınacak örnek proje ve basit mod görev cevapları.
#[derive(Clone, Debug, PartialEq)]
pub struct StarterPlan {
    pub drone_type: DroneType,
    /// `examples/` içindeki şablon dosyası.
    pub example: &'static str,
    pub goal: Goal,
    pub launch: Launch,
    /// Gerekçe (i18n anahtarı).
    pub reason_key: &'static str,
}

/// Yarışma şablonu döner kanat mı?
fn competition_is_rotary(id: &str) -> bool {
    id.contains("rotary")
}

/// Cevaplardan tür ve şablon seçer (saf, sezgisel; `presets::mission::suggest_type` ile aynı
/// mantık: dikey kalkış + uzun süre → VTOL, dikey + kısa → multirotor, aksi halde sabit kanat).
pub fn plan(inp: &StarterInput) -> StarterPlan {
    let long = inp.endurance_min >= 40.0 || inp.range_km >= 15.0;
    let vtol = StarterPlan {
        drone_type: DroneType::VtolQuadplane,
        example: "vtol_quadplane.json",
        goal: Goal::Mapping,
        launch: Launch::Vertical,
        reason_key: "starter.reason.vtol",
    };
    let fw = |goal, reason_key| StarterPlan {
        drone_type: DroneType::FixedWingConventional,
        example: "fixed_wing_2kg_1600mm.json",
        goal,
        launch: Launch::Hand,
        reason_key,
    };
    match inp.kind {
        MissionKind::Survey => {
            if inp.vertical {
                vtol
            } else {
                fw(Goal::Mapping, "starter.reason.survey_fw")
            }
        }
        MissionKind::Fpv => StarterPlan {
            drone_type: DroneType::Multirotor,
            example: "quad_250_x.json",
            goal: Goal::Fun,
            launch: Launch::Vertical,
            reason_key: "starter.reason.fpv",
        },
        MissionKind::Delivery => {
            if inp.vertical && long {
                StarterPlan {
                    goal: Goal::Cargo,
                    ..vtol
                }
            } else if inp.vertical {
                StarterPlan {
                    drone_type: DroneType::Multirotor,
                    example: if inp.payload_kg > 0.6 {
                        "hexa_550_x.json"
                    } else {
                        "quad_275_x.json"
                    },
                    goal: Goal::Cargo,
                    launch: Launch::Vertical,
                    reason_key: "starter.reason.delivery_mr",
                }
            } else {
                StarterPlan {
                    launch: Launch::Runway,
                    ..fw(Goal::Cargo, "starter.reason.delivery_fw")
                }
            }
        }
        MissionKind::LongEndurance => {
            if inp.vertical {
                StarterPlan {
                    goal: Goal::Photo,
                    ..vtol
                }
            } else {
                fw(Goal::Photo, "starter.reason.long_fw")
            }
        }
        MissionKind::Competition => {
            if competition_is_rotary(&inp.competition_id) {
                StarterPlan {
                    drone_type: DroneType::Multirotor,
                    example: "quad_275_x.json",
                    goal: Goal::Cargo,
                    launch: Launch::Vertical,
                    reason_key: "starter.reason.comp_rotary",
                }
            } else {
                StarterPlan {
                    launch: Launch::Runway,
                    ..fw(Goal::Cargo, "starter.reason.comp_fw")
                }
            }
        }
    }
}

/// En yakın basit mod süre sınıfı.
fn endurance_class(min: f64) -> EnduranceGoal {
    if min <= 15.0 {
        EnduranceGoal::Min10
    } else if min <= 32.0 {
        EnduranceGoal::Min20
    } else if min <= 67.0 {
        EnduranceGoal::Min45
    } else {
        EnduranceGoal::Min90
    }
}

/// Multirotor bileşen tablosundaki faydalı yük / kamera satırının kütlesini senkronize eder.
fn sync_mr_payload_component(comps: &mut Vec<MrComponent>, payload: f64) {
    let is_payload = |name: &str| {
        let lo = name.to_lowercase();
        lo.contains("payload")
            || lo.contains("camera")
            || lo.contains("kamera")
            || lo.contains("faydal")
            || lo.contains("yük")
            || lo.contains("yuk")
            || lo.contains("gimbal")
    };
    let is_core_avionics_or_batt = |name: &str| {
        let lo = name.to_lowercase();
        lo.contains("bat")
            || lo.contains("pil")
            || lo.contains("fc")
            || lo.contains("gps")
            || lo.contains("esc")
            || lo.contains("rx")
            || lo.contains("vtx")
            || lo.contains("alıc")
            || lo.contains("alic")
    };
    if let Some(c) = comps.iter_mut().find(|c| is_payload(&c.name)) {
        c.mass = payload;
    } else if let Some(c) = comps
        .iter_mut()
        .find(|c| !is_core_avionics_or_batt(&c.name))
    {
        c.mass = payload;
    } else {
        comps.push(MrComponent::new(
            crate::i18n::t("comp.default.camera_payload"),
            payload,
            0.040,
            0.0,
        ));
    }
}

/// Başlangıç projesini üretir: örnek proje (yüklenemezse varsayılan + tür), faydalı yük,
/// basit mod görev cevapları, gereksinimler ve (yarışmada) yarışma şablonu.
pub fn build(inp: &StarterInput, name: &str) -> (Project, StarterPlan) {
    let plan = plan(inp);
    let mut p = crate::project::load_example(plan.example).unwrap_or_else(|_| {
        let mut d = Project::default();
        d.set_drone_type(plan.drone_type);
        d
    });
    if p.drone_type != plan.drone_type {
        p.set_drone_type(plan.drone_type);
    }
    p.name = name.to_string();
    let payload = if inp.payload_kg.is_finite() {
        inp.payload_kg.clamp(0.0, 5.0)
    } else {
        p.m_payload
    };
    p.m_payload = payload;
    if p.drone_type.is_multirotor() {
        sync_mr_payload_component(&mut p.mr_components, payload);
    }
    let m = &mut p.simple.mission;
    m.goal = plan.goal;
    m.launch = plan.launch;
    m.endurance = endurance_class(inp.endurance_min);
    m.payload = PayloadClass::Custom;
    m.custom_payload_g = payload * 1000.0;
    p.requirements = DesignRequirements {
        endurance_min: inp.endurance_min.max(0.0),
        range_km: inp.range_km.max(0.0),
    };
    if inp.kind == MissionKind::Competition
        && crate::competition::templates::find_template(&inp.competition_id).is_some()
    {
        p.competition.selected_template_id = inp.competition_id.clone();
    }
    p.wizard_step = 0;
    p.step_states.clear();
    (p, plan)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_kind_builds_a_valid_project() {
        let lib = crate::calc::Library::embedded();
        for kind in MissionKind::ALL {
            for vertical in [false, true] {
                let mut inp = StarterInput::defaults_for(kind);
                inp.vertical = vertical;
                let (p, plan) = build(&inp, "T");
                assert_eq!(p.drone_type, plan.drone_type, "{kind:?}");
                assert!((p.m_payload - inp.payload_kg).abs() < 1e-12);
                assert_eq!(p.requirements.endurance_min, inp.endurance_min);
                let m = crate::calc::evaluate(&p, &lib);
                let mtow = if p.drone_type == DroneType::Multirotor {
                    m.mr.m_mtow
                } else {
                    m.weight.m_mtow
                };
                assert!(mtow.is_finite() && mtow > 0.0, "{kind:?} {vertical}");
            }
        }
    }

    #[test]
    fn type_choice_follows_mission() {
        let mut s = StarterInput::defaults_for(MissionKind::Survey);
        s.vertical = false;
        assert_eq!(plan(&s).drone_type, DroneType::FixedWingConventional);
        s.vertical = true;
        assert_eq!(plan(&s).drone_type, DroneType::VtolQuadplane);
        let f = StarterInput::defaults_for(MissionKind::Fpv);
        assert_eq!(plan(&f).drone_type, DroneType::Multirotor);
        let mut d = StarterInput::defaults_for(MissionKind::Delivery);
        d.vertical = true;
        d.payload_kg = 1.0;
        assert_eq!(plan(&d).example, "hexa_550_x.json");
        d.endurance_min = 60.0;
        assert_eq!(plan(&d).drone_type, DroneType::VtolQuadplane);
    }

    #[test]
    fn competition_sets_the_template() {
        let mut c = StarterInput::defaults_for(MissionKind::Competition);
        let (p, _) = build(&c, "T");
        assert_eq!(p.competition.selected_template_id, "teknofest_fixed_wing");
        c.competition_id = "teknofest_rotary_wing".into();
        let (p, plan) = build(&c, "T");
        assert_eq!(plan.drone_type, DroneType::Multirotor);
        assert_eq!(p.competition.selected_template_id, "teknofest_rotary_wing");
    }

    #[test]
    fn endurance_classes() {
        assert_eq!(endurance_class(5.0), EnduranceGoal::Min10);
        assert_eq!(endurance_class(25.0), EnduranceGoal::Min20);
        assert_eq!(endurance_class(45.0), EnduranceGoal::Min45);
        assert_eq!(endurance_class(120.0), EnduranceGoal::Min90);
    }

    #[test]
    fn multirotor_starter_syncs_mr_components_payload() {
        let mut inp = StarterInput::defaults_for(MissionKind::Delivery);
        inp.vertical = true;
        inp.endurance_min = 15.0;
        inp.payload_kg = 1.25;
        let (p, plan) = build(&inp, "DeliveryMR");
        assert_eq!(plan.drone_type, DroneType::Multirotor);
        assert!(
            p.mr_components
                .iter()
                .any(|c| (c.mass - 1.25).abs() < 1e-12),
            "mr_components should contain updated payload mass 1.25 kg: {:?}",
            p.mr_components
        );
    }
}
