// SPDX-License-Identifier: AGPL-3.0-or-later
//! "Mevcut tasarımı sabitle": alt özet şeridindeki ana sonuçların sabitlenmiş bir referansa göre
//! canlı farkları (delta rozetleri). Yalnız hesap motorunun mevcut çıktılarını okur; yeni formül
//! yoktur. Saf veri + biçimlendirme; çizim `shell::status_bar` içindedir.
use crate::calc::Model;
use crate::project::{DroneType, Project};

/// Şeritte farkı gösterilen sonuçlar.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Metric {
    Mtow,
    Endurance,
    VStall,
    StaticMargin,
    HoverThrottle,
    Cost,
}

/// Karşılaştırılan ana sonuçlar. Uygulanmayan değer `NaN` (ör. multirotorda V_stall).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeyMetrics {
    pub mtow_kg: f64,
    /// Multirotorda askı süresi, diğerlerinde en uzun havada kalma [dk] (şeritteki değerle aynı).
    pub endurance_min: f64,
    pub v_stall: f64,
    pub sm: f64,
    /// Statik marj hedef bandı (alt, üst).
    pub sm_band: (f64, f64),
    pub hover_throttle: f64,
    /// Örnek fiyatlarla BOM toplamı (hesaplanmadıysa `NaN`).
    pub cost: f64,
}

impl KeyMetrics {
    /// Şeritteki değerlerin aynısı. `cost`: BOM toplamı (yoksa `f64::NAN`).
    pub fn from_model(p: &Project, m: &Model, cost: f64) -> Self {
        let mr = p.drone_type == DroneType::Multirotor;
        KeyMetrics {
            mtow_kg: if mr { m.mr.m_mtow } else { m.weight.m_mtow },
            endurance_min: if mr {
                m.mr.hover_endurance_min
            } else {
                m.perf_end.endurance_min()
            },
            v_stall: if mr { f64::NAN } else { m.cons.v_stall },
            sm: if mr { f64::NAN } else { m.stab.sm },
            sm_band: m.stab.band,
            hover_throttle: if mr { m.mr.hover_throttle } else { f64::NAN },
            cost,
        }
    }

    pub fn get(&self, metric: Metric) -> f64 {
        match metric {
            Metric::Mtow => self.mtow_kg,
            Metric::Endurance => self.endurance_min,
            Metric::VStall => self.v_stall,
            Metric::StaticMargin => self.sm,
            Metric::HoverThrottle => self.hover_throttle,
            Metric::Cost => self.cost,
        }
    }
}

/// Örnek fiyatlarla BOM toplamı (yalnız referans sabitliyken her karede hesaplanır).
pub fn bom_cost(p: &Project, m: &Model, overrides: &std::collections::HashMap<String, f64>) -> f64 {
    let lines = crate::bom::build_lines(p, m);
    crate::bom::cost::cost(&lines, overrides).grand_total
}

/// Farkın yönü (sonucun "iyi" yönüne göre).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trend {
    Better,
    Worse,
    Same,
}

/// Bir sonucun referansa göre farkı.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Delta {
    /// Mevcut − referans (sonucun kendi biriminde).
    pub value: f64,
    pub trend: Trend,
}

/// Sabitlenmiş referans.
#[derive(Clone, Debug, PartialEq)]
pub struct Baseline {
    pub label: String,
    pub metrics: KeyMetrics,
}

/// Farkı ve yönünü verir; iki değerden biri tanımsızsa `None`.
///
/// Yönler: MTOW, V_stall, askı gaz oranı ve maliyet düşükse iyi; havada kalma süresi uzunsa iyi;
/// statik marj hedef bandının ortasına yaklaşıyorsa iyi.
pub fn delta(metric: Metric, base: &KeyMetrics, cur: &KeyMetrics) -> Option<Delta> {
    let (b, c) = (base.get(metric), cur.get(metric));
    if !b.is_finite() || !c.is_finite() {
        return None;
    }
    let value = c - b;
    let eps = 1e-6 * b.abs().max(1.0);
    if value.abs() <= eps || displays_zero(metric, value) {
        return Some(Delta {
            value: 0.0,
            trend: Trend::Same,
        });
    }
    let better = match metric {
        Metric::Mtow | Metric::VStall | Metric::HoverThrottle | Metric::Cost => value < 0.0,
        Metric::Endurance => value > 0.0,
        Metric::StaticMargin => {
            if c < 0.0 && (b >= 0.0 || c < b) {
                false
            } else {
                let (lo, hi) = cur.sm_band;
                if lo.is_finite() && hi.is_finite() {
                    let mid = 0.5 * (lo + hi);
                    let (db, dc) = ((b - mid).abs(), (c - mid).abs());
                    if (db - dc).abs() <= eps {
                        return Some(Delta {
                            value,
                            trend: Trend::Same,
                        });
                    }
                    dc < db
                } else {
                    return Some(Delta {
                        value,
                        trend: Trend::Same,
                    });
                }
            }
        }
    };
    Some(Delta {
        value,
        trend: if better { Trend::Better } else { Trend::Worse },
    })
}

fn signed(v: f64, dec: usize) -> String {
    let s = format!("{:.*}", dec, v.abs());
    // "-0.0" ya da "+0" gösterme
    if s.chars().all(|c| c == '0' || c == '.') {
        return format!("±{s}");
    }
    if v < 0.0 {
        format!("−{s}")
    } else {
        format!("+{s}")
    }
}

fn displays_zero(metric: Metric, value: f64) -> bool {
    let s = match metric {
        Metric::Mtow => {
            if value.abs() < 1.0 {
                signed(value * 1000.0, 0)
            } else {
                signed(value, 2)
            }
        }
        Metric::Endurance | Metric::VStall => signed(value, 1),
        Metric::StaticMargin => signed(value * 100.0, 1),
        Metric::HoverThrottle => signed(value * 100.0, 0),
        Metric::Cost => signed(value, 0),
    };
    s.starts_with('±')
}

/// Rozet metni (ör. "+150 g", "+7.5 dk", "−0.5 m/s", "+2.0 %").
pub fn fmt_delta(metric: Metric, d: &Delta, min_unit: &str) -> String {
    match metric {
        Metric::Mtow => {
            if d.value.abs() < 1.0 {
                format!("{} g", signed(d.value * 1000.0, 0))
            } else {
                format!("{} kg", signed(d.value, 2))
            }
        }
        Metric::Endurance => format!("{} {min_unit}", signed(d.value, 1)),
        Metric::VStall => format!("{} m/s", signed(d.value, 1)),
        Metric::StaticMargin => format!("{} %", signed(d.value * 100.0, 1)),
        Metric::HoverThrottle => format!("{} %", signed(d.value * 100.0, 0)),
        Metric::Cost => signed(d.value, 0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval(p: &Project) -> Model {
        crate::calc::evaluate(p, &crate::calc::Library::embedded())
    }

    fn km(p: &Project) -> KeyMetrics {
        KeyMetrics::from_model(p, &eval(p), f64::NAN)
    }

    #[test]
    fn identical_design_gives_no_change() {
        let p = Project::default();
        let (a, b) = (km(&p), km(&p));
        for metric in [
            Metric::Mtow,
            Metric::Endurance,
            Metric::VStall,
            Metric::StaticMargin,
        ] {
            assert_eq!(delta(metric, &a, &b).unwrap().trend, Trend::Same);
        }
        // Not computed / not applicable values give no badge.
        assert!(delta(Metric::Cost, &a, &b).is_none());
        assert!(delta(Metric::HoverThrottle, &a, &b).is_none());
    }

    #[test]
    fn heavier_payload_is_worse_on_mass_and_endurance() {
        let mut p = Project::default();
        let base = km(&p);
        p.m_payload += 0.3;
        let cur = km(&p);
        let d = delta(Metric::Mtow, &base, &cur).unwrap();
        assert!((d.value - 0.3).abs() < 1e-9, "{}", d.value);
        assert_eq!(d.trend, Trend::Worse);
        assert_eq!(fmt_delta(Metric::Mtow, &d, "min"), "+300 g");
        let e = delta(Metric::Endurance, &base, &cur).unwrap();
        assert!(e.value < 0.0);
        assert_eq!(e.trend, Trend::Worse);
        let v = delta(Metric::VStall, &base, &cur).unwrap();
        assert_eq!(v.trend, Trend::Worse);
        // Reverse: lighter is better.
        let back = delta(Metric::Mtow, &cur, &base).unwrap();
        assert_eq!(back.trend, Trend::Better);
        assert!(fmt_delta(Metric::Mtow, &back, "min").starts_with('−'));
    }

    #[test]
    fn static_margin_better_when_closer_to_band_centre() {
        let mut a = km(&Project::default());
        a.sm_band = (0.05, 0.15);
        let mut b = a;
        a.sm = 0.02;
        b.sm = 0.08;
        assert_eq!(
            delta(Metric::StaticMargin, &a, &b).unwrap().trend,
            Trend::Better
        );
        b.sm = 0.25;
        assert_eq!(
            delta(Metric::StaticMargin, &a, &b).unwrap().trend,
            Trend::Worse
        );
    }

    #[test]
    fn multirotor_uses_hover_metrics() {
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        let a = km(&p);
        assert!(a.v_stall.is_nan() && a.sm.is_nan());
        assert!(a.hover_throttle.is_finite());
        p.m_payload += 0.2;
        let b = km(&p);
        assert_eq!(
            delta(Metric::HoverThrottle, &a, &b).unwrap().trend,
            Trend::Worse
        );
    }

    #[test]
    fn cost_lower_is_better_and_formats() {
        let mut a = km(&Project::default());
        let mut b = a;
        a.cost = 100.0;
        b.cost = 88.0;
        let d = delta(Metric::Cost, &a, &b).unwrap();
        assert_eq!(d.trend, Trend::Better);
        assert_eq!(fmt_delta(Metric::Cost, &d, "min"), "−12");
        assert!(
            bom_cost(
                &Project::default(),
                &eval(&Project::default()),
                &Default::default()
            ) > 0.0
        );
    }

    #[test]
    fn unstable_static_margin_is_never_better() {
        let mut base = km(&Project::default());
        base.sm_band = (0.05, 0.15);
        let mut cur = base;
        // Stable (+30%) -> unstable (-5%): closer to band center 10%, yet unstable = Worse!
        base.sm = 0.30;
        cur.sm = -0.05;
        assert_eq!(
            delta(Metric::StaticMargin, &base, &cur).unwrap().trend,
            Trend::Worse
        );
        // Already negative and moving more negative = Worse!
        base.sm = -0.02;
        cur.sm = -0.08;
        assert_eq!(
            delta(Metric::StaticMargin, &base, &cur).unwrap().trend,
            Trend::Worse
        );
    }

    #[test]
    fn sub_display_delta_is_same_trend() {
        let base = km(&Project::default());
        let mut cur = base;
        cur.mtow_kg += 0.0001; // 0.1 g -> rounds to ±0 g
        let d = delta(Metric::Mtow, &base, &cur).unwrap();
        assert_eq!(d.trend, Trend::Same);
    }
}
