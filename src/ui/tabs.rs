// SPDX-License-Identifier: AGPL-3.0-or-later
//! Design workflow phases, tab metadata table (`TAB_META`), and level/vehicle filtering.

use crate::i18n::t;
use crate::project::{DroneType, UiLevel};

/// Design workflow phase used to group tabs in the navigation panel and filter phase cards.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Phase {
    Requirements,
    Configuration,
    Aerodynamics,
    PropulsionEnergy,
    StabilityControl,
    Structure,
    Systems,
    Verification,
    Output,
}

impl Phase {
    /// All phases in conceptual UAV design order.
    pub const ALL: [Phase; 9] = [
        Self::Requirements,
        Self::Configuration,
        Self::Aerodynamics,
        Self::PropulsionEnergy,
        Self::StabilityControl,
        Self::Structure,
        Self::Systems,
        Self::Verification,
        Self::Output,
    ];

    /// Stable settings key used to remember open/closed state in `AppSettings`.
    pub const fn key(self) -> &'static str {
        match self {
            Self::Requirements => "requirements",
            Self::Configuration => "configuration",
            Self::Aerodynamics => "aerodynamics",
            Self::PropulsionEnergy => "propulsion_energy",
            Self::StabilityControl => "stability_control",
            Self::Structure => "structure",
            Self::Systems => "systems",
            Self::Verification => "verification",
            Self::Output => "output",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Requirements => t("phase.requirements"),
            Self::Configuration => t("phase.configuration"),
            Self::Aerodynamics => t("phase.aerodynamics"),
            Self::PropulsionEnergy => t("phase.propulsion_energy"),
            Self::StabilityControl => t("phase.stability_control"),
            Self::Structure => t("phase.structure"),
            Self::Systems => t("phase.systems"),
            Self::Verification => t("phase.verification"),
            Self::Output => t("phase.output"),
        }
    }
}

/// Vehicle categories for which a tab applies.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum VehicleScope {
    /// Applies to all vehicle types (fixed wing, flying wing, multirotor, VTOL).
    All,
    /// Applies to vehicles with wings (fixed wing, V-tail, flying wing, VTOL quadplane).
    Winged,
    /// Applies to rotorcraft / VTOL configurations (multirotor, VTOL quadplane).
    Multirotor,
}

impl VehicleScope {
    pub fn matches(self, dt: DroneType) -> bool {
        match self {
            Self::All => true,
            Self::Winged => dt.has_wing(),
            Self::Multirotor => matches!(dt, DroneType::Multirotor | DroneType::VtolQuadplane),
        }
    }
}

/// Application screen tabs.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Tab {
    Summary,
    Mission,
    Multirotor,
    Weight,
    Geometry,
    Aero,
    DesignPoint,
    Endurance,
    Propulsion,
    Stability,
    Structure,
    Schematic,
    WindTunnel,
    FlowTunnel,
    FlightSim,
    PropCurves,
    StructFea,
    ComputeBudget,
    Acoustics,
    ThermalPower,
    Regulation,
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

/// Single metadata record for one [`Tab`].
///
/// Centralizes phase placement, minimum [`UiLevel`], and applicable vehicle types so navigation,
/// level filtering, and phase-scoped analysis share one source of truth.
#[derive(Clone, Copy, Debug)]
pub struct TabMeta {
    pub tab: Tab,
    pub phase: Phase,
    pub min_level: UiLevel,
    pub scope: VehicleScope,
}

/// Authoritative tab metadata table covering every [`Tab`] variant once.
///
/// Level membership:
/// - **Simple** (`UiLevel::Simple`): Core design tabs only — mission, basic geometry (`Geometry` /
///   `Multirotor`), mass & battery (`Weight`), aerodynamics (`Aero`, `DesignPoint`), propulsion &
///   endurance (`Propulsion`, `Endurance`), the `Optimizer`, the flight simulator (`FlightSim`),
///   and the summary/outputs tab (`Summary`).
/// - **Advanced** (`UiLevel::Advanced`): Adds engineering analysis and detailed sizing tabs —
///   `Library`, `WindTunnel`, `FlowTunnel`, `Downwash`, `PropCurves`, `MissionEnergy`,
///   `ThermalPower`, `Stability`, `ControlTuning`, `Structure`, `StructFea`, `Acoustics`,
///   `Schematic`, and `Bom`.
/// - **Expert** (`UiLevel::Expert`): Adds specialist integration, compliance, and test tabs —
///   `Regulation`, `Topology`, `Wiring`, `RfEmi`, `SensorFov`, `ComputeBudget`, `Signature`,
///   `Reliability`, `ThrustStand`, `FlightLog`, and `Swarm`.
pub const TAB_META: &[TabMeta] = &[
    // 1. Requirements
    TabMeta {
        tab: Tab::Mission,
        phase: Phase::Requirements,
        min_level: UiLevel::Simple,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Optimizer,
        phase: Phase::Requirements,
        min_level: UiLevel::Simple,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Regulation,
        phase: Phase::Requirements,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    // 2. Configuration & Mass
    TabMeta {
        tab: Tab::Geometry,
        phase: Phase::Configuration,
        min_level: UiLevel::Simple,
        scope: VehicleScope::Winged,
    },
    TabMeta {
        tab: Tab::Multirotor,
        phase: Phase::Configuration,
        min_level: UiLevel::Simple,
        scope: VehicleScope::Multirotor,
    },
    TabMeta {
        tab: Tab::Weight,
        phase: Phase::Configuration,
        min_level: UiLevel::Simple,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Library,
        phase: Phase::Configuration,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    // 3. Aerodynamics
    TabMeta {
        tab: Tab::Aero,
        phase: Phase::Aerodynamics,
        min_level: UiLevel::Simple,
        scope: VehicleScope::Winged,
    },
    TabMeta {
        tab: Tab::DesignPoint,
        phase: Phase::Aerodynamics,
        min_level: UiLevel::Simple,
        scope: VehicleScope::Winged,
    },
    TabMeta {
        tab: Tab::WindTunnel,
        phase: Phase::Aerodynamics,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::Winged,
    },
    TabMeta {
        tab: Tab::FlowTunnel,
        phase: Phase::Aerodynamics,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Downwash,
        phase: Phase::Aerodynamics,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    // 4. Propulsion & Energy
    TabMeta {
        tab: Tab::Propulsion,
        phase: Phase::PropulsionEnergy,
        min_level: UiLevel::Simple,
        scope: VehicleScope::Winged,
    },
    TabMeta {
        tab: Tab::Endurance,
        phase: Phase::PropulsionEnergy,
        min_level: UiLevel::Simple,
        scope: VehicleScope::Winged,
    },
    TabMeta {
        tab: Tab::PropCurves,
        phase: Phase::PropulsionEnergy,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::MissionEnergy,
        phase: Phase::PropulsionEnergy,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::ThermalPower,
        phase: Phase::PropulsionEnergy,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    // 5. Stability & Control
    TabMeta {
        tab: Tab::Stability,
        phase: Phase::StabilityControl,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::ControlTuning,
        phase: Phase::StabilityControl,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    // 6. Structure
    TabMeta {
        tab: Tab::Structure,
        phase: Phase::Structure,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::StructFea,
        phase: Phase::Structure,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Topology,
        phase: Phase::Structure,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    // 7. Systems & Integration
    TabMeta {
        tab: Tab::Acoustics,
        phase: Phase::Systems,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Wiring,
        phase: Phase::Systems,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::RfEmi,
        phase: Phase::Systems,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::SensorFov,
        phase: Phase::Systems,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::ComputeBudget,
        phase: Phase::Systems,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Signature,
        phase: Phase::Systems,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Reliability,
        phase: Phase::Systems,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    // 8. Verification & Testing
    TabMeta {
        tab: Tab::FlightSim,
        phase: Phase::Verification,
        min_level: UiLevel::Simple,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::ThrustStand,
        phase: Phase::Verification,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::FlightLog,
        phase: Phase::Verification,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Swarm,
        phase: Phase::Verification,
        min_level: UiLevel::Expert,
        scope: VehicleScope::All,
    },
    // 9. Outputs
    TabMeta {
        tab: Tab::Summary,
        phase: Phase::Output,
        min_level: UiLevel::Simple,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Schematic,
        phase: Phase::Output,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
    TabMeta {
        tab: Tab::Bom,
        phase: Phase::Output,
        min_level: UiLevel::Advanced,
        scope: VehicleScope::All,
    },
];

impl Tab {
    pub fn label(&self) -> &'static str {
        match self {
            Tab::Summary => t("tab_summary"),
            Tab::Mission => t("tab_mission"),
            Tab::Multirotor => t("tab_multirotor"),
            Tab::Weight => t("tab_weight"),
            Tab::Geometry => t("tab_geometry"),
            Tab::Aero => t("tab_aero"),
            Tab::DesignPoint => t("tab_design_point"),
            Tab::Endurance => t("tab_endurance"),
            Tab::Propulsion => t("tab_propulsion"),
            Tab::Stability => t("tab_stability"),
            Tab::Structure => t("tab_structure"),
            Tab::Schematic => t("tab_schematic"),
            Tab::WindTunnel => t("tab_windtunnel"),
            Tab::FlowTunnel => t("tab_flowtunnel"),
            Tab::FlightSim => t("flightsim.tab"),
            Tab::PropCurves => t("propcurves.tab"),
            Tab::StructFea => t("structfea.tab"),
            Tab::ComputeBudget => t("computebudget.tab"),
            Tab::Acoustics => t("acoustics.tab"),
            Tab::ThermalPower => t("thermalpower.tab"),
            Tab::Regulation => t("regulation.tab"),
            Tab::Library => t("tab_library"),
            Tab::ControlTuning => t("controltuning.tab"),
            Tab::Bom => t("bom.tab"),
            Tab::Reliability => t("tab_reliability"),
            Tab::MissionEnergy => t("tab_missionenergy"),
            Tab::RfEmi => t("tab_rfemi"),
            Tab::FlightLog => t("tab_flightlog"),
            Tab::SensorFov => t("tab_sensorfov"),
            Tab::Downwash => t("tab_downwash"),
            Tab::Wiring => t("tab_wiring"),
            Tab::Topology => t("tab_topology"),
            Tab::ThrustStand => t("tab_thruststand"),
            Tab::Swarm => t("tab_swarm"),
            Tab::Signature => t("tab_signature"),
            Tab::Optimizer => t("tab_optimizer"),
        }
    }

    pub fn meta(self) -> &'static TabMeta {
        TAB_META
            .iter()
            .find(|m| m.tab == self)
            .expect("every Tab variant must be listed in TAB_META")
    }

    pub fn phase(self) -> Phase {
        self.meta().phase
    }

    pub fn min_level(self) -> UiLevel {
        self.meta().min_level
    }

    pub fn scope(self) -> VehicleScope {
        self.meta().scope
    }

    /// Tabs available for the given drone type and UI level, in phase order.
    pub fn tabs_for_level(dt: DroneType, level: UiLevel) -> Vec<Tab> {
        TAB_META
            .iter()
            .filter(|m| m.min_level <= level && m.scope.matches(dt))
            .map(|m| m.tab)
            .collect()
    }

    /// Tabs available at `UiLevel::Expert` for the given drone type (full tab list).
    pub fn tabs_for(dt: DroneType) -> Vec<Tab> {
        Self::tabs_for_level(dt, UiLevel::Expert)
    }

    /// Tabs grouped by [`Phase`] in conceptual order, omitting empty phases.
    pub fn grouped_for_level(dt: DroneType, level: UiLevel) -> Vec<(Phase, Vec<Tab>)> {
        Phase::ALL
            .into_iter()
            .filter_map(|phase| {
                let tabs: Vec<Tab> = TAB_META
                    .iter()
                    .filter(|m| m.phase == phase && m.min_level <= level && m.scope.matches(dt))
                    .map(|m| m.tab)
                    .collect();
                if tabs.is_empty() {
                    None
                } else {
                    Some((phase, tabs))
                }
            })
            .collect()
    }

    /// Ordered core design sequence for step-by-step Next/Back guidance at `level`.
    pub fn guided_tabs_for(dt: DroneType, level: UiLevel) -> Vec<Tab> {
        let raw: &[Tab] = match dt {
            DroneType::Multirotor => &[
                Tab::Mission,
                Tab::Multirotor,
                Tab::Weight,
                Tab::Stability,
                Tab::Structure,
                Tab::Summary,
            ],
            DroneType::VtolQuadplane => &[
                Tab::Mission,
                Tab::Geometry,
                Tab::Multirotor,
                Tab::Weight,
                Tab::Aero,
                Tab::DesignPoint,
                Tab::Propulsion,
                Tab::Endurance,
                Tab::Stability,
                Tab::Structure,
                Tab::Summary,
            ],
            _ => &[
                Tab::Mission,
                Tab::Weight,
                Tab::Geometry,
                Tab::Aero,
                Tab::DesignPoint,
                Tab::Endurance,
                Tab::Propulsion,
                Tab::Stability,
                Tab::Structure,
                Tab::Summary,
            ],
        };
        raw.iter()
            .copied()
            .filter(|t| t.min_level() <= level && t.scope().matches(dt))
            .collect()
    }
}
