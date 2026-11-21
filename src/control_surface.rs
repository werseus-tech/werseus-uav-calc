// SPDX-License-Identifier: AGPL-3.0-or-later
//! Kontrol yüzeyi veri modeli (kanatçık, irtifa dümeni, istikamet dümeni, elevon,
//! ruddervator, flap).
//!
//! Bu modül veri kontratıdır. Kullananlar kontrol yüzeylerini
//! [`Project::effective_control_surfaces`] üzerinden türetir: AVL dışa aktarımı, kontrol etkinliği
//! tahmini (`calc::control_authority`), 6-DOF simülatörün kontrol türevleri (aynı formüllerle,
//! varsayılan yüzeylere göre ölçekli), 2D şema ve 3B/CAD tarafı.
//!
//! Varsayılan oranlar ders kitabı değerleridir:
//! D. P. Raymer, *Aircraft Design: A Conceptual Approach*, Bölüm 6 "Initial Sizing" —
//! "Control-Surface Sizing" alt bölümü:
//! - kanatçık (aileron): kanat kordunun ~%20–30'u, yarı açıklığın ~%50–90'ı arası;
//! - irtifa dümeni (elevator): yatay kuyruk kordunun ~%25–45'i;
//! - istikamet dümeni (rudder): dikey kuyruk kordunun ~%25–50'si.
//!
//! Tüm açıklık oranları ilgili taşıyıcı yüzeyin yarı açıklığına (sol/sağ yüzeyler) ya da
//! tam yüksekliğine/açıklığına (orta yüzeyler, ör. dikey kuyruk) göredir; 0 kök, 1 uçtur.

use crate::calc::geometry::TailKind;
use crate::project::{DroneType, Project};
use serde::{Deserialize, Serialize};

/// Kontrol yüzeyi türü.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum ControlSurfaceKind {
    /// Kanatçık — yatış (roll) kontrolü, ana kanat.
    #[default]
    Aileron,
    /// İrtifa dümeni — yunuslama (pitch) kontrolü, yatay kuyruk.
    Elevator,
    /// İstikamet dümeni — sapma (yaw) kontrolü, dikey kuyruk.
    Rudder,
    /// Elevon — kanatçık + irtifa dümeni karışımı (uçan kanat).
    Elevon,
    /// Ruddervator — irtifa + istikamet dümeni karışımı (V-kuyruk).
    Ruddervator,
    /// Flap — kalkış/iniş için kaldırma artırıcı, ana kanat.
    Flap,
}

/// Yüzeyin bulunduğu taraf. Orta (`Center`) yüzeyler simetri düzlemindedir (ör. dikey kuyruk).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum ControlSurfaceSide {
    Left,
    Right,
    #[default]
    Center,
}

fn default_hinge_bevel_deg() -> f64 {
    45.0
}

/// Tek bir kontrol yüzeyinin boyut ve hareket tanımı (oranlar boyutsuzdur).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ControlSurfaceSpec {
    pub kind: ControlSurfaceKind,
    pub side: ControlSurfaceSide,
    /// Yüzey kordunun, bulunduğu taşıyıcı yüzeyin yerel korduna oranı (0, 0.6].
    pub chord_frac: f64,
    /// Başlangıç konumu, taşıyıcı yüzeyin yarı açıklığına (orta yüzeyde tam açıklığa) oranı.
    pub span_start: f64,
    /// Bitiş konumu, aynı ölçekte; `span_start < span_end` olmalı.
    pub span_end: f64,
    /// Menteşe pahı açısı [derece]; varsayılan 45°.
    #[serde(default = "default_hinge_bevel_deg")]
    pub hinge_bevel_deg: f64,
    /// En büyük sapma açısı [derece], (0, 45].
    pub max_deflection_deg: f64,
}

impl Default for ControlSurfaceSpec {
    fn default() -> Self {
        Self {
            kind: ControlSurfaceKind::Aileron,
            side: ControlSurfaceSide::Center,
            chord_frac: 0.25,
            span_start: 0.0,
            span_end: 1.0,
            hinge_bevel_deg: default_hinge_bevel_deg(),
            max_deflection_deg: 20.0,
        }
    }
}

/// Kontrol yüzeyi doğrulama hatası.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ControlSurfaceError {
    /// `span_start` veya `span_end` [0, 1] dışında ya da sayı değil.
    SpanOutOfRange,
    /// `span_start >= span_end`.
    SpanOrder,
    /// `chord_frac` (0, 0.6] dışında.
    ChordOutOfRange,
    /// `max_deflection_deg` (0, 45] dışında.
    DeflectionOutOfRange,
}

impl std::fmt::Display for ControlSurfaceError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = match self {
            Self::SpanOutOfRange => "span fractions must be within [0, 1]",
            Self::SpanOrder => "span_start must be less than span_end",
            Self::ChordOutOfRange => "chord_frac must be within (0, 0.6]",
            Self::DeflectionOutOfRange => "max_deflection_deg must be within (0, 45]",
        };
        f.write_str(s)
    }
}

impl std::error::Error for ControlSurfaceError {}

impl ControlSurfaceSpec {
    /// Değer aralıklarını denetler: açıklık oranları [0,1], `span_start < span_end`,
    /// `chord_frac` (0, 0.6], `max_deflection_deg` (0, 45]. NaN değerler reddedilir.
    pub fn validate(&self) -> Result<(), ControlSurfaceError> {
        let unit = |v: f64| (0.0..=1.0).contains(&v);
        if !unit(self.span_start) || !unit(self.span_end) {
            return Err(ControlSurfaceError::SpanOutOfRange);
        }
        if self.span_start >= self.span_end {
            return Err(ControlSurfaceError::SpanOrder);
        }
        if !(self.chord_frac > 0.0 && self.chord_frac <= 0.6) {
            return Err(ControlSurfaceError::ChordOutOfRange);
        }
        if !(self.max_deflection_deg > 0.0 && self.max_deflection_deg <= 45.0) {
            return Err(ControlSurfaceError::DeflectionOutOfRange);
        }
        Ok(())
    }
}

/// Listenin tamamını denetler; ilk hatalı yüzeyin sırasını ve hatasını döndürür.
pub fn validate_all(specs: &[ControlSurfaceSpec]) -> Result<(), (usize, ControlSurfaceError)> {
    specs
        .iter()
        .enumerate()
        .try_for_each(|(i, s)| s.validate().map_err(|e| (i, e)))
}

/// Sol + sağ simetrik çift üretir.
fn pair(
    kind: ControlSurfaceKind,
    chord_frac: f64,
    span_start: f64,
    span_end: f64,
    max_deflection_deg: f64,
) -> [ControlSurfaceSpec; 2] {
    let left = ControlSurfaceSpec {
        kind,
        side: ControlSurfaceSide::Left,
        chord_frac,
        span_start,
        span_end,
        hinge_bevel_deg: default_hinge_bevel_deg(),
        max_deflection_deg,
    };
    let right = ControlSurfaceSpec {
        side: ControlSurfaceSide::Right,
        ..left
    };
    [left, right]
}

/// Kanatçık: kord %25 (Raymer: %20–30), yarı açıklığın %50–90'ı, ±20°.
fn ailerons() -> [ControlSurfaceSpec; 2] {
    pair(ControlSurfaceKind::Aileron, 0.25, 0.50, 0.90, 20.0)
}

/// İrtifa dümeni: kord %35 (Raymer: %25–45), yatay kuyruğun neredeyse tüm yarı açıklığı, ±25°.
fn elevators() -> [ControlSurfaceSpec; 2] {
    pair(ControlSurfaceKind::Elevator, 0.35, 0.05, 1.00, 25.0)
}

/// İstikamet dümeni: kord %35 (Raymer: %25–50), dikey kuyruk yüksekliğinin %5–95'i, ±25°.
fn rudder() -> ControlSurfaceSpec {
    ControlSurfaceSpec {
        kind: ControlSurfaceKind::Rudder,
        side: ControlSurfaceSide::Center,
        chord_frac: 0.35,
        span_start: 0.05,
        span_end: 0.95,
        hinge_bevel_deg: default_hinge_bevel_deg(),
        max_deflection_deg: 25.0,
    }
}

/// Ruddervator: irtifa ve istikamet dümeni oranlarının ortası, kord %35, ±25°.
fn ruddervators() -> [ControlSurfaceSpec; 2] {
    pair(ControlSurfaceKind::Ruddervator, 0.35, 0.05, 1.00, 25.0)
}

/// Elevon: kuyruksuz uçakta kanatçık + irtifa dümeni işlevini üstlendiği için kanatçıktan
/// daha geniş açıklık (%30–95) ve kanatçık bandında kord (%25), ±25°.
fn elevons() -> [ControlSurfaceSpec; 2] {
    pair(ControlSurfaceKind::Elevon, 0.25, 0.30, 0.95, 25.0)
}

fn defaults_for_tail(tail: TailKind) -> Vec<ControlSurfaceSpec> {
    let mut v = Vec::new();
    match tail {
        TailKind::Conventional => {
            v.extend(ailerons());
            v.extend(elevators());
            v.push(rudder());
        }
        TailKind::VTail => {
            v.extend(ailerons());
            v.extend(ruddervators());
        }
        TailKind::FlyingWing => v.extend(elevons()),
    }
    v
}

/// Platform türüne ve kuyruk tipine göre ders kitabı varsayılan kontrol yüzeyleri
/// (Raymer, *Aircraft Design: A Conceptual Approach*, Bölüm 6, kontrol yüzeyi boyutlandırma).
///
/// - Sabit kanat, klasik kuyruk: 2 kanatçık + 2 irtifa dümeni yarısı + 1 istikamet dümeni.
/// - Sabit kanat, V-kuyruk: 2 kanatçık + 2 ruddervator.
/// - Uçan kanat: 2 elevon (kuyruk tipinden bağımsız).
/// - VTOL quadplane: seçili kuyruk tipine (`tail_kind`) göre yukarıdakilerden biri.
/// - Multirotor: kontrol yüzeyi yok (boş liste).
///
/// Sabit kanatlı türlerde de `tail_kind` esas alınır; böylece hesap motorunun kullandığı
/// kuyruk geometrisiyle her zaman tutarlı kalır.
pub fn defaults_for_project(p: &Project) -> Vec<ControlSurfaceSpec> {
    match p.drone_type {
        DroneType::Multirotor => Vec::new(),
        DroneType::FlyingWing => defaults_for_tail(TailKind::FlyingWing),
        DroneType::FixedWingConventional | DroneType::FixedWingVTail | DroneType::VtolQuadplane => {
            defaults_for_tail(p.tail_kind)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};

    const EXAMPLES: [&str; 6] = [
        "fixed_wing_2kg_1600mm.json",
        "flying_wing_1200mm.json",
        "hexa_550_x.json",
        "quad_250_x.json",
        "quad_275_x.json",
        "vtol_quadplane.json",
    ];

    fn project_for(dt: DroneType) -> Project {
        let mut p = Project::default();
        p.set_drone_type(dt);
        p
    }

    #[test]
    fn defaults_for_every_drone_type_and_tail_are_valid() {
        for dt in DroneType::ALL {
            for tail in TailKind::ALL {
                let mut p = project_for(dt);
                p.tail_kind = tail;
                let d = defaults_for_project(&p);
                validate_all(&d).unwrap_or_else(|e| panic!("{dt:?}/{tail:?}: {e:?}"));
                assert_eq!(d.is_empty(), dt == DroneType::Multirotor, "{dt:?}/{tail:?}");
            }
        }
    }

    #[test]
    fn defaults_match_platform_layout() {
        let kinds = |dt: DroneType| -> Vec<ControlSurfaceKind> {
            defaults_for_project(&project_for(dt))
                .iter()
                .map(|s| s.kind)
                .collect()
        };
        use ControlSurfaceKind::*;
        assert_eq!(
            kinds(DroneType::FixedWingConventional),
            vec![Aileron, Aileron, Elevator, Elevator, Rudder]
        );
        assert_eq!(
            kinds(DroneType::FixedWingVTail),
            vec![Aileron, Aileron, Ruddervator, Ruddervator]
        );
        assert_eq!(kinds(DroneType::FlyingWing), vec![Elevon, Elevon]);
        assert!(kinds(DroneType::Multirotor).is_empty());

        let mut vtol = project_for(DroneType::VtolQuadplane);
        vtol.tail_kind = TailKind::VTail;
        assert!(
            defaults_for_project(&vtol)
                .iter()
                .any(|s| s.kind == Ruddervator)
        );
        vtol.tail_kind = TailKind::FlyingWing;
        assert!(defaults_for_project(&vtol).iter().all(|s| s.kind == Elevon));
    }

    #[test]
    fn effective_uses_defaults_only_when_empty() {
        let mut p = project_for(DroneType::FixedWingConventional);
        assert!(p.control_surfaces.is_empty());
        assert_eq!(p.effective_control_surfaces(), defaults_for_project(&p));

        let custom = vec![ControlSurfaceSpec {
            kind: ControlSurfaceKind::Flap,
            side: ControlSurfaceSide::Left,
            chord_frac: 0.3,
            span_start: 0.1,
            span_end: 0.45,
            hinge_bevel_deg: 30.0,
            max_deflection_deg: 40.0,
        }];
        p.control_surfaces = custom.clone();
        assert_eq!(p.effective_control_surfaces(), custom);
    }

    #[test]
    fn validation_rejects_out_of_range_values() {
        let ok = ControlSurfaceSpec::default();
        assert!(ok.validate().is_ok());
        let cases = [
            (
                ControlSurfaceSpec {
                    span_start: -0.1,
                    ..ok
                },
                ControlSurfaceError::SpanOutOfRange,
            ),
            (
                ControlSurfaceSpec {
                    span_end: 1.1,
                    ..ok
                },
                ControlSurfaceError::SpanOutOfRange,
            ),
            (
                ControlSurfaceSpec {
                    span_start: f64::NAN,
                    ..ok
                },
                ControlSurfaceError::SpanOutOfRange,
            ),
            (
                ControlSurfaceSpec {
                    span_start: 0.6,
                    span_end: 0.6,
                    ..ok
                },
                ControlSurfaceError::SpanOrder,
            ),
            (
                ControlSurfaceSpec {
                    chord_frac: 0.0,
                    ..ok
                },
                ControlSurfaceError::ChordOutOfRange,
            ),
            (
                ControlSurfaceSpec {
                    chord_frac: 0.61,
                    ..ok
                },
                ControlSurfaceError::ChordOutOfRange,
            ),
            (
                ControlSurfaceSpec {
                    max_deflection_deg: 0.0,
                    ..ok
                },
                ControlSurfaceError::DeflectionOutOfRange,
            ),
            (
                ControlSurfaceSpec {
                    max_deflection_deg: 45.1,
                    ..ok
                },
                ControlSurfaceError::DeflectionOutOfRange,
            ),
        ];
        for (spec, err) in cases {
            assert_eq!(spec.validate(), Err(err), "{spec:?}");
        }
        assert!(
            ControlSurfaceSpec {
                chord_frac: 0.6,
                max_deflection_deg: 45.0,
                span_start: 0.0,
                span_end: 1.0,
                ..ok
            }
            .validate()
            .is_ok()
        );
        assert_eq!(
            validate_all(&[
                ok,
                ControlSurfaceSpec {
                    span_end: 0.0,
                    ..ok
                }
            ]),
            Err((1, ControlSurfaceError::SpanOrder))
        );
    }

    #[test]
    fn spec_serde_roundtrip_and_field_defaults() {
        let p = project_for(DroneType::FixedWingConventional);
        let specs = defaults_for_project(&p);
        let json = serde_json::to_string(&specs).unwrap();
        let back: Vec<ControlSurfaceSpec> = serde_json::from_str(&json).unwrap();
        assert_eq!(back, specs);

        let partial: ControlSurfaceSpec =
            serde_json::from_str(r#"{"kind":"Rudder","chord_frac":0.4}"#).unwrap();
        assert_eq!(partial.kind, ControlSurfaceKind::Rudder);
        assert_eq!(partial.chord_frac, 0.4);
        assert_eq!(partial.hinge_bevel_deg, 45.0);
        assert!(partial.validate().is_ok());
    }

    #[test]
    fn project_roundtrip_keeps_custom_surfaces() {
        let mut p = project_for(DroneType::FixedWingVTail);
        p.control_surfaces = defaults_for_project(&p);
        p.control_surfaces[0].chord_frac = 0.3;
        let loaded = Project::from_json(&p.to_json().unwrap()).unwrap();
        assert_eq!(loaded.control_surfaces, p.control_surfaces);
    }

    #[test]
    fn empty_surfaces_are_not_written_to_json() {
        let p = Project::default();
        let json = p.to_json().unwrap();
        assert!(!json.contains("control_surfaces"));
    }

    #[test]
    fn old_json_without_field_loads_and_examples_load() {
        for f in EXAMPLES {
            let src = std::fs::read_to_string(
                std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                    .join("examples")
                    .join(f),
            )
            .unwrap();
            assert!(!src.contains("control_surfaces"), "{f}");
            let p = Project::from_json(&src).unwrap();
            assert!(p.control_surfaces.is_empty(), "{f}");
            validate_all(&p.effective_control_surfaces()).unwrap();
        }
    }

    /// Hesap motoru kontrol yüzeylerini henüz kullanmaz: alanın doldurulması tüm çıktıları
    /// bit düzeyinde değiştirmemelidir.
    #[test]
    fn calc_outputs_ignore_control_surfaces() {
        let lib = Library::embedded();
        let dump = |p: &Project| {
            let m = evaluate(p, &lib);
            let setup = crate::propcurves::setup::build(p, &m, &Default::default());
            format!("{m:?}\n{setup:?}")
        };
        let mut projects: Vec<Project> = EXAMPLES
            .iter()
            .map(|f| crate::project::load_example(f).unwrap())
            .collect();
        projects.extend(DroneType::ALL.iter().map(|&dt| project_for(dt)));
        for p in projects {
            let base = dump(&p);
            let mut with = p.clone();
            with.control_surfaces = vec![ControlSurfaceSpec {
                kind: ControlSurfaceKind::Flap,
                ..ControlSurfaceSpec::default()
            }];
            assert_eq!(base, dump(&with), "{:?}", p.drone_type);
        }
    }
}
