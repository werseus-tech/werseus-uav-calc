// SPDX-License-Identifier: AGPL-3.0-or-later
//! Adım ekranı dağıtımı: hangi ekranın girdileri sol panele, sonuçları sağ panele,
//! grafiği merkez görünüme gideceğine buradan karar verilir.
//!
//! Ekran sekmeden (`Tab`) ve araç türünden türetilir; her seviyede aynı eşleme kullanılır. Bir
//! sekme, o araç türünün adımına ait ekranı açar (ör. multirotorda "Ağırlık" multirotor kütle
//! ekranını, "Stabilite" ağırlık merkezi ekranını açar; "Multirotor" sekmesi çerçeve, itki ve pil
//! adımlarını birlikte gösterir).
use super::step_ui;
use super::wizard::StepId;
use super::{Tab, help};
use crate::calc::{Library, Model};
use crate::i18n::t;
use crate::project::{DroneType, Project};
use egui::Ui;

/// Çizilecek ekran.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Screen {
    Mission,
    Weight,
    MrMass,
    Geometry,
    Aero,
    DesignPoint,
    Endurance,
    Propulsion,
    Stability,
    Structure,
    Summary,
    Outputs,
    MrFrame,
    MrPropulsion,
    MrBattery,
    MrCg,
    MrStructure,
    /// VTOL "Yapı" sekmesi: kanat kirişi ve rotor kolu birlikte (iki yapı adımı tek sekmede).
    VtolStructure,
    /// Uzman modundaki "Multirotor" sekmesi: çerçeve, kütle, motor, pil, AG birlikte.
    MultirotorAll,
    /// Uzman modundaki "2D Şema" sekmesi (şema merkez görünümün grafiğidir).
    Schematic,
    /// Uzman modundaki rüzgâr tüneli (başka paketin işi; merkezde yerleşim yuvasında çizilir).
    WindTunnel,
    /// Uzman modundaki canlı rüzgâr tüneli (LBM akış görüntüsü; merkez yuvasında çizilir).
    FlowTunnel,
    /// Flight simulator (draws the whole centre area).
    FlightSim,
    /// Uzman modundaki itki eğrileri sekmesi (merkezde yuvada çizilir).
    PropCurves,
    /// Structural strength and vibration screen (beam model; drawn in the centre slot).
    StructFea,
    /// Onboard computer budget panel (renders in the centre slot).
    ComputeBudget,
    /// Uzman modundaki akustik tahmin sekmesi (merkezde yerleşim yuvasında çizilir).
    Acoustics,
    /// Uzman modundaki ısıl ve güç dağıtımı sekmesi (merkezde yuvada çizilir).
    ThermalPower,
    /// Uzman modundaki mevzuat sınıf denetimi (merkezde yuvada çizilir).
    Regulation,
    /// Competition rules, comparison and aero/CAD interoperability (rendered in the centre slot).
    Competition,
    /// Bileşen kütüphanesi sekmesi (uzman modu; merkezde yerleşim yuvasında çizilir).
    Library,
    /// Uzman modundaki kontrol ayarı sekmesi (merkezde yerleşim yuvasında çizilir).
    ControlTuning,
    /// Uzman modundaki malzeme listesi ve DXF yerleşimi (merkezde yuvada çizilir).
    Bom,
    /// Uzman modundaki güvenilirlik (MTBF) sekmesi; merkezde yerleşim yuvasında çizilir.
    Reliability,
    /// Uzman modundaki ortam + görev enerji bütçesi (merkezde yuvada çizilir).
    MissionEnergy,
    /// Uzman modundaki RF / anten / EMI sekmesi (merkezde yuvada çizilir).
    RfEmi,
    /// Uçuş logu içe aktarma ve tasarım-gerçek karşılaştırması (merkez yuvası).
    FlightLog,
    SensorFov,
    /// Uzman modundaki pervane–gövde etkileşimi (merkezde yuvada çizilir).
    Downwash,
    /// Kablo demeti ve pinout (merkezde yuvada çizilir).
    Wiring,
    /// Uzman modundaki topoloji eniyileme sekmesi (merkezde yuvada çizilir).
    Topology,
    /// Itki tezgahi verisi ve SITL/HIL parametre koprusu (merkez yuvasinda).
    ThrustStand,
    /// Uzman modundaki sürü (swarm) analizi (merkez yuvasında çizilir).
    Swarm,
    /// Uzman modundaki iz ve beka (RCS / IR / GNSS sapması) sekmesi; merkezde yuvada çizilir.
    Signature,
    /// Design optimizer tab (drawn in the centre slot).
    Optimizer,
}

/// Merkezde görünümün altında yer alan, taşınmamış (başka paketin) içerik yuvası.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CenterSlot {
    Outputs,
    WindTunnel,
    FlowTunnel,
    FlightSim,
    PropCurves,
    StructFea,
    ComputeBudget,
    Acoustics,
    ThermalPower,
    Regulation,
    Competition,
    Library,
    ControlTuning,
    Bom,
    Reliability,
    MissionEnergy,
    RfEmi,
    FlightLog,
    SensorFov,
    Downwash,
    Wiring,
    Topology,
    ThrustStand,
    Swarm,
    Signature,
    Optimizer,
}

pub fn screen_for_step(step: StepId, dt: DroneType) -> Screen {
    match step {
        StepId::Mission => Screen::Mission,
        StepId::Weight => {
            if dt == DroneType::Multirotor {
                Screen::MrMass
            } else {
                Screen::Weight
            }
        }
        StepId::Geometry => Screen::Geometry,
        StepId::Aero => Screen::Aero,
        StepId::DesignPoint => Screen::DesignPoint,
        StepId::Endurance => Screen::Endurance,
        StepId::Propulsion => Screen::Propulsion,
        StepId::Stability => Screen::Stability,
        StepId::Structure => Screen::Structure,
        StepId::Summary => Screen::Summary,
        StepId::Outputs => Screen::Outputs,
        StepId::MrFrame => Screen::MrFrame,
        StepId::MrPropulsion => Screen::MrPropulsion,
        StepId::MrBatteryLoiter => Screen::MrBattery,
        StepId::MrCG => Screen::MrCg,
        StepId::MrStructure => Screen::MrStructure,
    }
}

/// Sekmenin ekranı. Adımı olan sekmelerde [`screen_for_step`] ile aynı ekranı verir.
pub fn screen_for_tab(tab: Tab, dt: DroneType) -> Screen {
    let mr = dt == DroneType::Multirotor;
    match tab {
        Tab::Summary => Screen::Summary,
        Tab::Mission => Screen::Mission,
        Tab::Weight => {
            if mr {
                Screen::MrMass
            } else {
                Screen::Weight
            }
        }
        Tab::Geometry => Screen::Geometry,
        Tab::Aero => Screen::Aero,
        Tab::DesignPoint => Screen::DesignPoint,
        Tab::Endurance => Screen::Endurance,
        Tab::Propulsion => Screen::Propulsion,
        Tab::Stability => {
            if mr {
                Screen::MrCg
            } else {
                Screen::Stability
            }
        }
        Tab::Structure => match dt {
            DroneType::Multirotor => Screen::MrStructure,
            DroneType::VtolQuadplane => Screen::VtolStructure,
            _ => Screen::Structure,
        },
        Tab::Multirotor => Screen::MultirotorAll,
        Tab::Schematic => Screen::Schematic,
        Tab::WindTunnel => Screen::WindTunnel,
        Tab::FlowTunnel => Screen::FlowTunnel,
        Tab::FlightSim => Screen::FlightSim,
        Tab::PropCurves => Screen::PropCurves,
        Tab::StructFea => Screen::StructFea,
        Tab::ComputeBudget => Screen::ComputeBudget,
        Tab::Acoustics => Screen::Acoustics,
        Tab::ThermalPower => Screen::ThermalPower,
        Tab::Regulation => Screen::Regulation,
        Tab::Competition => Screen::Competition,
        Tab::Library => Screen::Library,
        Tab::ControlTuning => Screen::ControlTuning,
        Tab::Bom => Screen::Bom,
        Tab::Reliability => Screen::Reliability,
        Tab::MissionEnergy => Screen::MissionEnergy,
        Tab::RfEmi => Screen::RfEmi,
        Tab::FlightLog => Screen::FlightLog,
        Tab::SensorFov => Screen::SensorFov,
        Tab::Downwash => Screen::Downwash,
        Tab::Wiring => Screen::Wiring,
        Tab::Topology => Screen::Topology,
        Tab::ThrustStand => Screen::ThrustStand,
        Tab::Swarm => Screen::Swarm,
        Tab::Signature => Screen::Signature,
        Tab::Optimizer => Screen::Optimizer,
    }
}

/// Etkin ekran.
pub fn current_screen(p: &Project, tab: Tab) -> Screen {
    screen_for_tab(tab, p.drone_type)
}

/// Merkezde görünümün altında çizilecek yuva (Çıktılar adımı, Özet/Çıktılar sekmesi,
/// analiz/uzman sekmeleri). Diğer ekranlarda merkez tamamen görünüme aittir.
pub fn center_slot(screen: Screen) -> Option<CenterSlot> {
    match screen {
        Screen::Outputs | Screen::Summary => Some(CenterSlot::Outputs),
        Screen::WindTunnel => Some(CenterSlot::WindTunnel),
        Screen::FlowTunnel => Some(CenterSlot::FlowTunnel),
        Screen::FlightSim => Some(CenterSlot::FlightSim),
        Screen::PropCurves => Some(CenterSlot::PropCurves),
        Screen::StructFea => Some(CenterSlot::StructFea),
        Screen::ComputeBudget => Some(CenterSlot::ComputeBudget),
        Screen::Acoustics => Some(CenterSlot::Acoustics),
        Screen::ThermalPower => Some(CenterSlot::ThermalPower),
        Screen::Regulation => Some(CenterSlot::Regulation),
        Screen::Competition => Some(CenterSlot::Competition),
        Screen::Library => Some(CenterSlot::Library),
        Screen::ControlTuning => Some(CenterSlot::ControlTuning),
        Screen::Bom => Some(CenterSlot::Bom),
        Screen::Reliability => Some(CenterSlot::Reliability),
        Screen::MissionEnergy => Some(CenterSlot::MissionEnergy),
        Screen::RfEmi => Some(CenterSlot::RfEmi),
        Screen::FlightLog => Some(CenterSlot::FlightLog),
        Screen::SensorFov => Some(CenterSlot::SensorFov),
        Screen::Downwash => Some(CenterSlot::Downwash),
        Screen::Wiring => Some(CenterSlot::Wiring),
        Screen::Topology => Some(CenterSlot::Topology),
        Screen::ThrustStand => Some(CenterSlot::ThrustStand),
        Screen::Swarm => Some(CenterSlot::Swarm),
        Screen::Signature => Some(CenterSlot::Signature),
        Screen::Optimizer => Some(CenterSlot::Optimizer),
        _ => None,
    }
}

/// Ekranın sol panelde girdisi var mı? (Çıktılar/rüzgâr tüneli yuvada, şema yalnız görünüm.)
pub fn has_inputs(screen: Screen) -> bool {
    !matches!(
        screen,
        Screen::Outputs
            | Screen::WindTunnel
            | Screen::RfEmi
            | Screen::MissionEnergy
            | Screen::Reliability
            | Screen::ThermalPower
            | Screen::ComputeBudget
            | Screen::FlowTunnel
            | Screen::FlightSim
            | Screen::Schematic
            | Screen::Signature
            | Screen::Optimizer
            | Screen::Swarm
            | Screen::ThrustStand
            | Screen::Topology
            | Screen::Wiring
            | Screen::Downwash
            | Screen::SensorFov
            | Screen::FlightLog
            | Screen::Bom
            | Screen::ControlTuning
            | Screen::Library
            | Screen::Regulation
            | Screen::Competition
            | Screen::Acoustics
            | Screen::PropCurves
            | Screen::StructFea
    )
}

/// Bu ekranın uyarı alanları (sağ panelde "bu adımın uyarıları" olarak öne alınır).
pub fn warning_areas(screen: Screen) -> &'static [&'static str] {
    match screen {
        Screen::Mission => &["area.mission"],
        Screen::Weight => &["area.weight"],
        Screen::MrMass => &["area.multirotor", "area.weight"],
        Screen::Geometry => &["area.geometry"],
        Screen::Aero => &["area.aero"],
        Screen::DesignPoint => &["area.design_point"],
        Screen::Endurance => &["area.range"],
        Screen::Propulsion => &["area.propulsion"],
        Screen::Stability => &["area.stability"],
        Screen::Structure => &["area.structure"],
        Screen::MrFrame
        | Screen::MrPropulsion
        | Screen::MrBattery
        | Screen::MrCg
        | Screen::MultirotorAll => &["area.multirotor"],
        Screen::MrStructure => &["area.mr_structure"],
        Screen::VtolStructure => &["area.structure", "area.mr_structure"],
        Screen::Summary
        | Screen::Outputs
        | Screen::Schematic
        | Screen::WindTunnel
        | Screen::Signature
        | Screen::Optimizer
        | Screen::Swarm
        | Screen::ThrustStand
        | Screen::Topology
        | Screen::Wiring
        | Screen::Downwash
        | Screen::SensorFov
        | Screen::FlightLog
        | Screen::RfEmi
        | Screen::MissionEnergy
        | Screen::Reliability
        | Screen::Bom
        | Screen::ControlTuning
        | Screen::Library
        | Screen::Regulation
        | Screen::Competition
        | Screen::ThermalPower
        | Screen::Acoustics
        | Screen::ComputeBudget
        | Screen::FlowTunnel
        | Screen::FlightSim
        | Screen::PropCurves => &[],
        Screen::StructFea => &[],
    }
}

/// Merkez görünümün "Grafik" seçeneğinin adı (yoksa `None`).
pub fn chart_label(screen: Screen) -> Option<&'static str> {
    match screen {
        Screen::Weight => Some(t("ui.chart.mass_shares")),
        Screen::Aero => Some(t("ui.chart.polar")),
        Screen::DesignPoint => Some(t("ui.chart.constraint")),
        Screen::Endurance => Some(t("ui.chart.power")),
        Screen::Schematic => Some(t("tab_schematic")),
        _ => None,
    }
}

/// Merkez görünümün grafiği. `h`: kullanılabilir yükseklik.
pub fn chart(ui: &mut Ui, screen: Screen, p: &Project, m: &Model, h: f32) {
    match screen {
        Screen::Weight => super::weight::chart(ui, p, m, h),
        Screen::Aero => super::aero::chart(ui, p, m, h),
        Screen::DesignPoint => super::design_point::chart(ui, p, m, h),
        Screen::Endurance => super::endurance::chart(ui, p, m, h),
        Screen::Schematic => super::schematic::show(ui, p, m, (h - 40.0).max(120.0)),
        _ => {}
    }
}

/// Ekranın formül bölümleri var mı? (merkez görünümün "Formüller" seçeneği)
pub fn has_formulas(screen: Screen) -> bool {
    !matches!(
        screen,
        Screen::Outputs
            | Screen::WindTunnel
            | Screen::RfEmi
            | Screen::MissionEnergy
            | Screen::Reliability
            | Screen::ThermalPower
            | Screen::ComputeBudget
            | Screen::FlowTunnel
            | Screen::FlightSim
            | Screen::Schematic
            | Screen::Wiring
            | Screen::Acoustics
            | Screen::MrStructure
            | Screen::Signature
            | Screen::Optimizer
            | Screen::Swarm
            | Screen::ThrustStand
            | Screen::Topology
            | Screen::Downwash
            | Screen::SensorFov
            | Screen::FlightLog
            | Screen::Bom
            | Screen::ControlTuning
            | Screen::Library
            | Screen::Regulation
            | Screen::PropCurves
            | Screen::StructFea
    )
}

/// Adımın akademik kaynaklı formülleri ve anlık değerlerle hesapları (`ui::formulas`). Formül
/// başlıkları uzun olduğundan dar sağ panel yerine merkez görünümde ("Formüller") çizilir.
pub fn formulas(
    ui: &mut Ui,
    screen: Screen,
    p: &Project,
    m: &Model,
    level: crate::formulas::DetailLevel,
) {
    use super::formulas as f;
    match screen {
        Screen::Mission => f::show_mission_formulas(ui, p, m, level),
        Screen::Weight | Screen::MrMass => f::show_weight_formulas(ui, p, m, level),
        Screen::Geometry => f::show_geometry_formulas(ui, p, m, level),
        Screen::Aero => f::show_aero_formulas(ui, p, m, level),
        Screen::DesignPoint => f::show_design_point_formulas(ui, p, m, level),
        Screen::Endurance => f::show_endurance_formulas(ui, p, m, level),
        Screen::Propulsion => f::show_propulsion_formulas(ui, p, m, level),
        Screen::Stability => f::show_stability_formulas(ui, p, m, level),
        Screen::Structure | Screen::VtolStructure => f::show_structure_formulas(ui, p, m, level),
        Screen::Summary => f::show_summary_formulas(ui, p, m, level),
        Screen::MrFrame => f::show_mr_frame_formulas(ui, p, m, level),
        Screen::MrPropulsion => f::show_mr_propulsion_formulas(ui, p, m, level),
        Screen::MrBattery => f::show_mr_battery_formulas(ui, p, m, level),
        Screen::MrCg => f::show_mr_cg_formulas(ui, p, m, level),
        Screen::MultirotorAll => {
            f::show_mr_frame_formulas(ui, p, m, level);
            f::show_weight_formulas(ui, p, m, level);
            f::show_mr_propulsion_formulas(ui, p, m, level);
            f::show_mr_battery_formulas(ui, p, m, level);
            f::show_mr_cg_formulas(ui, p, m, level);
        }
        Screen::MrStructure
        | Screen::Outputs
        | Screen::WindTunnel
        | Screen::RfEmi
        | Screen::MissionEnergy
        | Screen::Reliability
        | Screen::ThermalPower
        | Screen::ComputeBudget
        | Screen::FlowTunnel
        | Screen::FlightSim
        | Screen::Schematic
        | Screen::Signature
        | Screen::Optimizer
        | Screen::Swarm
        | Screen::ThrustStand
        | Screen::Topology
        | Screen::Wiring
        | Screen::Downwash
        | Screen::SensorFov
        | Screen::FlightLog
        | Screen::Bom
        | Screen::ControlTuning
        | Screen::Library
        | Screen::Regulation
        | Screen::Competition
        | Screen::Acoustics
        | Screen::PropCurves => {}
        Screen::StructFea => {}
    }
}

/// Sol panelin başındaki adım tanıtımı.
pub fn intro(ui: &mut Ui, screen: Screen) {
    let (title, what, hlp): (&str, &str, Option<&str>) = match screen {
        Screen::Mission => (
            t("wizard.step.mission.title"),
            t("wizard.step.mission.what_why"),
            Some(help::gorev()),
        ),
        Screen::Weight => (
            t("weight_heading"),
            t("weight_intro"),
            Some(help::agirlik()),
        ),
        Screen::MrMass => (t("mr.mass.title"), t("mr.mass.intro"), None),
        Screen::Geometry => (t("geo_heading"), t("geo_intro"), Some(help::geometri())),
        Screen::Aero => (t("aero.title"), t("aero.intro"), Some(help::aero())),
        Screen::DesignPoint => (t("dp_heading"), t("dp_intro"), Some(help::tasarim())),
        Screen::Endurance => (t("end_heading"), t("end_intro"), Some(help::menzil())),
        Screen::Propulsion => (t("prop_heading"), t("prop_intro"), Some(help::itki())),
        Screen::Stability => (t("stab_heading"), t("stab_intro"), Some(help::stabilite())),
        Screen::Structure | Screen::VtolStructure => {
            (t("struct_heading"), t("struct_intro"), Some(help::yapi()))
        }
        Screen::Summary => (t("summary.title"), t("summary.intro"), Some(help::ozet())),
        Screen::MrFrame => (t("mr.frame.title"), t("mr.frame.intro"), None),
        Screen::MrPropulsion => (t("mr.thrust.title"), t("mr.thrust.intro"), None),
        Screen::MrBattery => (t("mr.range.title"), t("mr.range.intro"), None),
        Screen::MrCg => (t("mr.cg.title"), t("mr.cg.intro"), None),
        Screen::MrStructure => (t("mr_struct.title"), t("mr_struct.subtitle"), None),
        Screen::MultirotorAll => (t("tab_multirotor"), t("mr.frame.intro"), None),
        Screen::Outputs
        | Screen::Schematic
        | Screen::WindTunnel
        | Screen::Signature
        | Screen::Optimizer
        | Screen::Swarm
        | Screen::ThrustStand
        | Screen::Topology
        | Screen::Wiring
        | Screen::Downwash
        | Screen::SensorFov
        | Screen::FlightLog
        | Screen::RfEmi
        | Screen::MissionEnergy
        | Screen::Reliability
        | Screen::Bom
        | Screen::ControlTuning
        | Screen::Library
        | Screen::Regulation
        | Screen::Competition
        | Screen::ThermalPower
        | Screen::Acoustics
        | Screen::ComputeBudget
        | Screen::FlowTunnel
        | Screen::FlightSim
        | Screen::PropCurves => return,
        Screen::StructFea => return,
    };
    step_ui::intro(ui, title, what, hlp);
}

/// Basit modda özgün ekranı kendisi basit moda duyarlı olan adımlar (soru paneli üstte, ardından
/// özgün ekran açık). Diğerlerinde özgün (ham değerli) ekran "Ayrıntılı değerler" altında kapalı.
fn simple_aware(step: StepId) -> bool {
    matches!(step, StepId::Aero | StepId::Geometry | StepId::DesignPoint)
}

/// Basit modda bu ekranda soruları çizilecek adımlar. "Multirotor" sekmesi (tüm multirotor
/// alanları) araç türünün çerçeve, itki ve pil adımlarının sorularını sırayla gösterir; VTOL
/// "Yapı" sekmesi kiriş ve kol adımlarını birlikte gösterir.
pub fn simple_steps_for(screen: Screen, step: StepId, dt: DroneType) -> Vec<StepId> {
    if screen == Screen::VtolStructure {
        vec![StepId::Structure, StepId::MrStructure]
    } else if screen == Screen::MultirotorAll {
        super::wizard::steps_for(dt)
            .into_iter()
            .filter(|s| {
                matches!(
                    s,
                    StepId::MrFrame | StepId::MrPropulsion | StepId::MrBatteryLoiter
                )
            })
            .collect()
    } else {
        vec![step]
    }
}

fn simple_active(p: &Project, simple_step: Option<StepId>) -> Option<StepId> {
    match simple_step {
        Some(s)
            if p.ui_level == crate::project::UiLevel::Simple
                && !matches!(s, StepId::Summary | StepId::Outputs) =>
        {
            Some(s)
        }
        _ => None,
    }
}

/// Ekranın girdileri (sol panel).
pub fn inputs(ui: &mut Ui, screen: Screen, p: &mut Project, m: &Model, lib: &Library) {
    match screen {
        Screen::Mission => super::mission::inputs(ui, p, m),
        Screen::Weight => super::weight::inputs(ui, p, m, lib),
        Screen::MrMass => super::multirotor::mass_inputs(ui, p, m, lib),
        Screen::Geometry => super::geometry::inputs_panel(ui, p, m),
        Screen::Aero => super::aero::inputs(ui, p, m),
        Screen::DesignPoint => super::design_point::inputs(ui, p, m),
        Screen::Endurance => super::endurance::inputs(ui, p, m),
        Screen::Propulsion => super::propulsion::inputs(ui, p, m),
        Screen::Stability => super::stability::inputs(ui, p, m),
        Screen::Structure => super::structure::inputs(ui, p, m),
        Screen::VtolStructure => {
            super::structure::inputs(ui, p, m);
            egui::CollapsingHeader::new(t("mr_struct.title"))
                .id_salt("vtol_struct_arm_in")
                .default_open(true)
                .show(ui, |ui| super::mr_structure::inputs(ui, p, m));
        }
        Screen::Summary => super::summary::inputs(ui, p, m),
        Screen::MrFrame => super::multirotor::frame_inputs(ui, p, m),
        Screen::MrPropulsion => super::multirotor::motors_inputs(ui, p, m),
        Screen::MrBattery => super::multirotor::battery_inputs(ui, p, m),
        Screen::MrCg => super::multirotor::cg_inputs(ui, p, m),
        Screen::MrStructure => super::mr_structure::inputs(ui, p, m),
        Screen::MultirotorAll => {
            for (i, (title, f)) in [
                (
                    t("mr.frame.heading"),
                    super::multirotor::frame_inputs as fn(&mut Ui, &mut Project, &Model),
                ),
                (t("mr.thrust.heading"), super::multirotor::motors_inputs),
                (t("mr.range.heading"), super::multirotor::battery_inputs),
                (t("mr.cg.heading"), super::multirotor::cg_inputs),
            ]
            .into_iter()
            .enumerate()
            {
                egui::CollapsingHeader::new(title)
                    .id_salt(("mr_all_in", i))
                    .default_open(i == 0)
                    .show(ui, |ui| f(ui, p, m));
                if i == 0 {
                    egui::CollapsingHeader::new(t("mr.mass.heading"))
                        .id_salt("mr_all_in_mass")
                        .default_open(false)
                        .show(ui, |ui| super::multirotor::mass_inputs(ui, p, m, lib));
                }
            }
        }
        Screen::Outputs
        | Screen::Schematic
        | Screen::WindTunnel
        | Screen::Signature
        | Screen::Optimizer
        | Screen::Swarm
        | Screen::ThrustStand
        | Screen::Topology
        | Screen::Wiring
        | Screen::Downwash
        | Screen::SensorFov
        | Screen::FlightLog
        | Screen::RfEmi
        | Screen::MissionEnergy
        | Screen::Reliability
        | Screen::Bom
        | Screen::ControlTuning
        | Screen::Library
        | Screen::Regulation
        | Screen::Competition
        | Screen::ThermalPower
        | Screen::Acoustics
        | Screen::ComputeBudget
        | Screen::FlowTunnel
        | Screen::FlightSim
        | Screen::PropCurves => {}
        Screen::StructFea => {}
    }
}

/// Sol panel içeriği: basit mod soruları + özgün girdiler (basit modda gerekiyorsa katlanmış).
pub fn left_panel(
    ui: &mut Ui,
    screen: Screen,
    simple_step: Option<StepId>,
    p: &mut Project,
    m: &Model,
    lib: &Library,
) {
    intro(ui, screen);
    match simple_active(p, simple_step) {
        Some(step) => {
            let all = simple_steps_for(screen, step, p.drone_type);
            for s in &all {
                super::simple_steps::inputs(ui, p, m, lib, *s);
            }
            if simple_aware(step) {
                inputs(ui, screen, p, m, lib);
            } else {
                ui.add_space(space_s());
                egui::CollapsingHeader::new(egui::RichText::new(t("simple.raw_values")).strong())
                    .id_salt(("simple_raw", step as u8))
                    // Sorusu olmayan (yalnız sonuç gösteren) adımlarda ham girdiler açık başlar.
                    .default_open(!all.iter().any(|s| super::simple_steps::has_questions(*s)))
                    .show(ui, |ui| inputs(ui, screen, p, m, lib));
            }
        }
        None => inputs(ui, screen, p, m, lib),
    }
}

fn space_s() -> f32 {
    super::theme::space::S
}

/// Ekranın sonuçları (sağ panel).
pub fn results(
    ui: &mut Ui,
    screen: Screen,
    p: &mut Project,
    m: &Model,
    lib: &Library,
    teach_why: &mut Option<crate::teach::ResultMetric>,
) {
    match screen {
        Screen::Mission => super::mission::results(ui, p, m),
        Screen::Weight => super::weight::results(ui, p, m),
        Screen::MrMass => super::multirotor::mass_results(ui, p, m),
        Screen::Geometry => super::geometry::results(ui, p, m),
        Screen::Aero => super::aero::results(ui, p, m),
        Screen::DesignPoint => super::design_point::results(ui, p, m),
        Screen::Endurance => super::endurance::results(ui, p, m),
        Screen::Propulsion => super::propulsion::results(ui, p, m),
        Screen::Stability => super::stability::results(ui, p, m),
        Screen::Structure => super::structure::results(ui, p, m),
        Screen::VtolStructure => {
            super::structure::results(ui, p, m);
            egui::CollapsingHeader::new(t("mr_struct.title"))
                .id_salt("vtol_struct_arm_out")
                .default_open(true)
                .show(ui, |ui| super::mr_structure::results(ui, p, m));
        }
        Screen::Summary => super::summary::results(ui, p, m, teach_why),
        Screen::MrFrame => super::multirotor::frame_results(ui, p, m),
        Screen::MrPropulsion => super::multirotor::motors_results(ui, p, m),
        Screen::MrBattery => super::multirotor::battery_results(ui, p, m),
        Screen::MrCg => super::multirotor::cg_results(ui, p, m),
        Screen::MrStructure => super::mr_structure::results(ui, p, m),
        Screen::MultirotorAll => {
            for (i, (title, f)) in [
                (
                    t("mr.frame.heading"),
                    super::multirotor::frame_results as fn(&mut Ui, &mut Project, &Model),
                ),
                (t("mr.mass.heading"), super::multirotor::mass_results),
                (t("mr.thrust.heading"), super::multirotor::motors_results),
                (t("mr.range.heading"), super::multirotor::battery_results),
                (t("mr.cg.heading"), super::multirotor::cg_results),
            ]
            .into_iter()
            .enumerate()
            {
                egui::CollapsingHeader::new(title)
                    .id_salt(("mr_all_out", i))
                    .default_open(i == 0)
                    .show(ui, |ui| f(ui, p, m));
            }
        }
        Screen::Outputs
        | Screen::Schematic
        | Screen::WindTunnel
        | Screen::Signature
        | Screen::Optimizer
        | Screen::Swarm
        | Screen::ThrustStand
        | Screen::Topology
        | Screen::Wiring
        | Screen::Downwash
        | Screen::SensorFov
        | Screen::FlightLog
        | Screen::RfEmi
        | Screen::MissionEnergy
        | Screen::Reliability
        | Screen::Bom
        | Screen::ControlTuning
        | Screen::Library
        | Screen::Regulation
        | Screen::Competition
        | Screen::ThermalPower
        | Screen::Acoustics
        | Screen::ComputeBudget
        | Screen::FlowTunnel
        | Screen::FlightSim
        | Screen::PropCurves => {}
        Screen::StructFea => {}
    }
    if matches!(screen, Screen::Stability | Screen::MrCg) {
        super::massprops::panel(ui, p, m);
    }
    let _ = lib;
}

/// Sağ paneldeki adım bölümü: basit mod sonuçları + özgün sonuçlar.
pub fn right_panel(
    ui: &mut Ui,
    screen: Screen,
    simple_step: Option<StepId>,
    p: &mut Project,
    m: &Model,
    lib: &Library,
    teach_why: &mut Option<crate::teach::ResultMetric>,
) {
    match simple_active(p, simple_step) {
        Some(step) => {
            for s in simple_steps_for(screen, step, p.drone_type) {
                super::simple_steps::results(ui, p, m, lib, s);
            }
            if simple_aware(step) {
                results(ui, screen, p, m, lib, teach_why);
            } else {
                ui.add_space(space_s());
                egui::CollapsingHeader::new(egui::RichText::new(t("simple.raw_values")).strong())
                    .id_salt(("simple_raw_out", step as u8))
                    .default_open(false)
                    .show(ui, |ui| results(ui, screen, p, m, lib, teach_why));
            }
        }
        None => results(ui, screen, p, m, lib, teach_why),
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    #[test]
    fn every_step_maps_to_a_screen_with_inputs_except_outputs() {
        for dt in DroneType::ALL {
            for step in super::super::wizard::steps_for(dt) {
                let s = screen_for_step(step, dt);
                assert_eq!(has_inputs(s), step != StepId::Outputs, "{dt:?} {step:?}");
                assert_eq!(
                    center_slot(s).is_some(),
                    matches!(step, StepId::Outputs | StepId::Summary)
                );
            }
        }
        assert_eq!(
            screen_for_step(StepId::Weight, DroneType::Multirotor),
            Screen::MrMass
        );
        assert_eq!(
            screen_for_tab(Tab::Weight, DroneType::Multirotor),
            Screen::MrMass
        );
        assert_eq!(
            screen_for_tab(Tab::Structure, DroneType::Multirotor),
            Screen::MrStructure
        );
        assert_eq!(center_slot(Screen::Summary), Some(CenterSlot::Outputs));
    }

    /// Does `screen` show the inputs of `step` (for that drone type)?
    pub(crate) fn screen_covers_step(screen: Screen, step: StepId, dt: DroneType) -> bool {
        let own = screen_for_step(step, dt);
        screen == own
            || (screen == Screen::MultirotorAll
                && matches!(
                    step,
                    StepId::MrFrame | StepId::MrPropulsion | StepId::MrBatteryLoiter
                ))
            || (screen == Screen::VtolStructure
                && matches!(step, StepId::Structure | StepId::MrStructure))
    }

    const FIXED_WING_ONLY: [Screen; 9] = [
        Screen::Weight,
        Screen::Geometry,
        Screen::Aero,
        Screen::DesignPoint,
        Screen::Endurance,
        Screen::Propulsion,
        Screen::Stability,
        Screen::Structure,
        Screen::VtolStructure,
    ];
    const MULTIROTOR_ONLY: [Screen; 8] = [
        Screen::MrMass,
        Screen::MrFrame,
        Screen::MrPropulsion,
        Screen::MrBattery,
        Screen::MrCg,
        Screen::MrStructure,
        Screen::MultirotorAll,
        Screen::VtolStructure,
    ];

    /// For every drone type, level and visible tab, the screen that opens belongs to that drone
    /// type: no fixed-wing screen on a multirotor, no multirotor screen on a fixed wing, and a
    /// tab with a design step opens that step's screen.
    #[test]
    fn every_visible_tab_opens_the_screen_of_its_drone_type() {
        use crate::project::UiLevel;
        for dt in DroneType::ALL {
            let steps = super::super::wizard::steps_for(dt);
            for level in UiLevel::ALL {
                let mut p = Project::default();
                p.set_drone_type(dt);
                p.set_ui_level(level);
                for tab in Tab::tabs_for_level(dt, level) {
                    let screen = current_screen(&p, tab);
                    if dt == DroneType::Multirotor {
                        assert!(
                            !FIXED_WING_ONLY.contains(&screen),
                            "{dt:?} {level:?} {tab:?} opens fixed-wing screen {screen:?}"
                        );
                    } else if dt != DroneType::VtolQuadplane {
                        assert!(
                            !MULTIROTOR_ONLY.contains(&screen),
                            "{dt:?} {level:?} {tab:?} opens multirotor screen {screen:?}"
                        );
                    }
                    if let Some(step) = crate::ui::shell::nav::primary_step_for_tab(tab, dt) {
                        assert!(steps.contains(&step), "{dt:?} {tab:?} -> {step:?}");
                        assert!(
                            screen_covers_step(screen, step, dt),
                            "{dt:?} {level:?} {tab:?}: {screen:?} does not show {step:?}"
                        );
                    }
                    if let Some(step) = super::super::simple_steps::step_for_tab(tab, dt) {
                        for s in simple_steps_for(screen, step, dt) {
                            assert!(steps.contains(&s), "{dt:?} {tab:?}: simple step {s:?}");
                            assert!(
                                screen_covers_step(screen, s, dt),
                                "{dt:?} {tab:?}: {screen:?} does not show simple step {s:?}"
                            );
                        }
                    }
                }
            }
        }
        assert_eq!(
            screen_for_tab(Tab::Stability, DroneType::Multirotor),
            Screen::MrCg
        );
    }

    /// Every design step of every drone type is reachable from some tab (at Expert level).
    #[test]
    fn every_design_step_is_shown_by_some_tab() {
        for dt in DroneType::ALL {
            let tabs = Tab::tabs_for(dt);
            for step in super::super::wizard::steps_for(dt) {
                if step == StepId::Outputs {
                    continue;
                }
                assert!(
                    tabs.iter()
                        .any(|t| screen_covers_step(screen_for_tab(*t, dt), step, dt)),
                    "{dt:?} {step:?} has no tab"
                );
            }
        }
    }

    /// In Simple mode the multirotor tab asks the frame, propulsion and battery questions.
    #[test]
    fn simple_multirotor_tab_asks_its_step_questions() {
        let dt = DroneType::Multirotor;
        let step = super::super::simple_steps::step_for_tab(Tab::Multirotor, dt)
            .expect("multirotor tab has a simple step");
        assert_eq!(
            simple_steps_for(screen_for_tab(Tab::Multirotor, dt), step, dt),
            vec![
                StepId::MrFrame,
                StepId::MrPropulsion,
                StepId::MrBatteryLoiter
            ]
        );
        let vtol = DroneType::VtolQuadplane;
        assert_eq!(
            simple_steps_for(screen_for_tab(Tab::Multirotor, vtol), step, vtol),
            vec![StepId::MrFrame]
        );
    }
}
