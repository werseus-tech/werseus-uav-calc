// SPDX-License-Identifier: AGPL-3.0-or-later
//! 3D önizleme için saf geometri: küçük vektör/matris matematiği, üçgen mesh ve temel
//! şekiller, uçak parametrelerinden sahne üretimi ve zemin ızgarası. egui/GL bağımlılığı yoktur;
//! görüntüleme `ui::viewport3d` içindedir.
pub mod aircraft;
pub mod grid;
pub mod math;
pub mod mesh;
pub mod parts;
pub mod spec;
pub mod structure;

pub use aircraft::{AircraftSpec, ControlPart, Part, PartKind, RotorPart, Scene, WheelSpec, build};
pub use math::{Mat4, Vec3};
pub use mesh::Mesh;
pub use spec::{
    CgNpBand3d, ClearanceRing3d, Diagnostics3d, PusherClearance3d, StaticMarginStatus,
    ThrustArrow3d, ViewOptions, build_diagnostics, check_pusher_clearance, from_project,
};
pub use structure::ControlRole;
