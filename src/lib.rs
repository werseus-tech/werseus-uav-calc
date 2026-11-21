// SPDX-License-Identifier: AGPL-3.0-or-later

pub mod ai;
pub mod bom;
pub mod cad;
pub mod calc;
pub mod calibration;
pub mod competition;
pub mod computebudget;
pub mod control_surface;
pub mod controltuning;
pub mod db;
pub mod downwash;
pub mod export;
pub mod fingerprint;
pub mod flightlog;
pub mod footprint;
pub mod formulas;
pub mod geom3d;
pub mod i18n;
pub mod library;
pub mod massprops;
pub mod missionenergy;
pub mod optimize;
pub mod physics;
pub mod project;
pub mod propcurves;
pub mod regulation;
pub mod reliability;
pub mod report;
pub mod report_pack;
pub mod rfemi;
pub mod sensorfov;
pub mod signature;
pub mod sim;
pub mod starter;
pub mod structfea;
pub mod support;
pub mod swarm;
pub mod teach;
pub mod thermalpower;
pub mod thruststand;
pub mod topology;
pub mod ui;
pub mod windtunnel;
pub mod wiring;

pub mod acoustics;

/// Gömülü uygulama ikonunu yükler.
pub fn load_icon() -> egui::IconData {
    let icon_bytes = include_bytes!("../assets/icon/app_icon.png");
    let img = image::load_from_memory(icon_bytes).expect("Failed to load icon");
    let rgba = img.to_rgba8();
    let (width, height) = rgba.dimensions();
    egui::IconData {
        rgba: rgba.into_raw(),
        width,
        height,
    }
}
