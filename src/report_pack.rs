// SPDX-License-Identifier: AGPL-3.0-or-later
//! Tek tıkla yarışma teknik rapor paketi.
//!
//! Bir klasöre yazdırılabilir tek dosya HTML (gömülü SVG grafikler), Markdown (+ ayrı SVG
//! dosyaları), makine-okur JSON ve mevcut ayrıntılı Markdown tasarım raporunu yazar. İçerik
//! yalnız hesap motorunun mevcut çıktılarından ve mevcut modüllerden (yarışma kural kontrolü,
//! malzeme listesi, formül kayıt defteri, kısıt diyagramı, pervane eğrileri) üretilir; yeni
//! fizik yoktur.
//!
//! Bölüm düzeni üç şablondan biridir: TEKNOFEST tarzı teknik tasarım raporu, SAE Aero Design
//! raporu ve AUVSI SUAS tarzı teknik tasarım raporu. Hepsi yalnız öğrenci takımlarına başlangıç
//! iskeletidir; resmi biçim iddiası yoktur (resmi kural numarası da yazılmaz).
pub(crate) mod review;

use crate::calc::{Library, Model, constraint};
use crate::competition::check::{RuleStatus, check};
use crate::i18n::{Lang, t_lang, tf_lang};
use crate::project::{DroneType, Project};
use serde::Serialize;
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

/// Bölüm düzeni şablonu.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum ReportTemplate {
    /// TEKNOFEST tarzı teknik tasarım raporu bölümleri.
    Teknofest,
    /// SAE Aero Design raporu bölümleri.
    SaeAero,
    /// AUVSI SUAS tarzı teknik tasarım raporu bölümleri (taslak; resmi biçim değildir).
    Suas,
}

impl ReportTemplate {
    pub const ALL: [ReportTemplate; 3] = [
        ReportTemplate::Teknofest,
        ReportTemplate::SaeAero,
        ReportTemplate::Suas,
    ];

    pub fn label(self, lang: Lang) -> &'static str {
        match self {
            ReportTemplate::Teknofest => t_lang("rp.tpl.teknofest", lang),
            ReportTemplate::SaeAero => t_lang("rp.tpl.sae", lang),
            ReportTemplate::Suas => t_lang("rp.tpl.suas", lang),
        }
    }

    fn slug(self) -> &'static str {
        match self {
            ReportTemplate::Teknofest => "teknofest",
            ReportTemplate::SaeAero => "sae_aero",
            ReportTemplate::Suas => "suas",
        }
    }
}

/// Basit tablo.
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct Table {
    pub title: String,
    pub header: Vec<String>,
    pub rows: Vec<Vec<String>>,
}

/// SVG grafik (dosya adı kökü + başlık + SVG metni).
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct Chart {
    pub id: String,
    pub title: String,
    #[serde(skip)]
    pub svg: String,
}

/// Rapor bölümü.
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct Section {
    pub heading: String,
    /// Bölümde ne yazılması gerektiğine dair yönlendirme (takım kendi metniyle doldurur).
    pub guide: String,
    pub tables: Vec<Table>,
    pub charts: Vec<Chart>,
    pub notes: Vec<String>,
}

/// Kural kontrolü satırı (JSON uyumluluk paketi için).
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct RuleJson {
    pub id: String,
    pub description: String,
    pub metric: String,
    pub limit: f64,
    pub limit_max: Option<f64>,
    pub measured: Option<f64>,
    pub status: String,
    pub margin: Option<f64>,
}

/// Paketin tamamı.
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct ReportPack {
    pub title: String,
    pub project_name: String,
    pub platform: String,
    pub template: ReportTemplate,
    pub template_label: String,
    pub generator: String,
    pub disclaimers: Vec<String>,
    pub key_results: BTreeMap<String, f64>,
    pub competition_template: String,
    pub rule_checks: Vec<RuleJson>,
    pub sections: Vec<Section>,
}

// ------------------------------------------------------------------------------------------
// SVG yardımcıları (bağımlılıksız, yazdırmaya uygun açık tema)
// ------------------------------------------------------------------------------------------

fn esc(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

const COLORS: [&str; 6] = [
    "#2563eb", "#d97706", "#059669", "#dc2626", "#7c3aed", "#0891b2",
];

/// Bir veri serisi.
struct Series {
    name: String,
    pts: Vec<(f64, f64)>,
}

fn nice_ticks(lo: f64, hi: f64, n: usize) -> Vec<f64> {
    if !lo.is_finite() || !hi.is_finite() || hi <= lo {
        return vec![lo];
    }
    let raw = (hi - lo) / n as f64;
    let mag = 10f64.powf(raw.log10().floor());
    let step = [1.0, 2.0, 2.5, 5.0, 10.0]
        .iter()
        .map(|f| f * mag)
        .find(|s| *s >= raw)
        .unwrap_or(10.0 * mag);
    let mut v = Vec::new();
    let mut x = (lo / step).ceil() * step;
    while x <= hi + 1e-9 * step {
        v.push(x);
        x += step;
    }
    v
}

fn fmt_tick(x: f64) -> String {
    if !x.is_finite() {
        return "—".into();
    }
    let a = x.abs();
    if a < 1e-9 {
        "0".into()
    } else if a >= 100.0 {
        format!("{x:.0}")
    } else if a >= 1.0 {
        format!("{x:.1}")
    } else {
        format!("{x:.3}")
    }
}

/// Çizgi grafik. `marker`: işaretlenen nokta (ad, x, y).
fn line_chart(
    title: &str,
    x_label: &str,
    y_label: &str,
    series: &[Series],
    marker: Option<(&str, f64, f64)>,
) -> String {
    let (w, h) = (640.0, 360.0);
    let (l, r, tp, b) = (64.0, 16.0, 36.0, 48.0);
    let pts = series
        .iter()
        .flat_map(|s| s.pts.iter())
        .filter(|p| p.0.is_finite() && p.1.is_finite());
    let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for p in pts {
        x0 = x0.min(p.0);
        x1 = x1.max(p.0);
        y0 = y0.min(p.1);
        y1 = y1.max(p.1);
    }
    if let Some((_, mx, my)) = marker {
        if mx.is_finite() && my.is_finite() {
            x0 = x0.min(mx);
            x1 = x1.max(mx);
            y0 = y0.min(my);
            y1 = y1.max(my);
        }
    }
    if x0 > x1 {
        (x0, x1, y0, y1) = (0.0, 1.0, 0.0, 1.0);
    }
    y0 = y0.min(0.0);
    if (x1 - x0).abs() < 1e-12 {
        x1 = x0 + 1.0;
    }
    if (y1 - y0).abs() < 1e-12 {
        y1 = y0 + 1.0;
    }
    y1 += 0.05 * (y1 - y0);
    let sx = |x: f64| l + (x - x0) / (x1 - x0) * (w - l - r);
    let sy = |y: f64| h - b - (y - y0) / (y1 - y0) * (h - tp - b);
    let mut s = String::with_capacity(4096);
    let _ = write!(
        s,
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" font-family="sans-serif" font-size="11"><rect width="100%" height="100%" fill="#ffffff"/><text x="{}" y="20" text-anchor="middle" font-size="14" font-weight="bold">{}</text>"##,
        w / 2.0,
        esc(title)
    );
    for tx in nice_ticks(x0, x1, 8) {
        let x = sx(tx);
        let _ = write!(
            s,
            r##"<line x1="{x:.1}" y1="{tp}" x2="{x:.1}" y2="{}" stroke="#e5e7eb"/><text x="{x:.1}" y="{}" text-anchor="middle">{}</text>"##,
            h - b,
            h - b + 14.0,
            fmt_tick(tx)
        );
    }
    for ty in nice_ticks(y0, y1, 6) {
        let y = sy(ty);
        let _ = write!(
            s,
            r##"<line x1="{l}" y1="{y:.1}" x2="{}" y2="{y:.1}" stroke="#e5e7eb"/><text x="{}" y="{:.1}" text-anchor="end">{}</text>"##,
            w - r,
            l - 4.0,
            y + 4.0,
            fmt_tick(ty)
        );
    }
    let _ = write!(
        s,
        r##"<rect x="{l}" y="{tp}" width="{}" height="{}" fill="none" stroke="#9ca3af"/><text x="{}" y="{}" text-anchor="middle">{}</text><text transform="translate(14 {}) rotate(-90)" text-anchor="middle">{}</text>"##,
        w - l - r,
        h - tp - b,
        (l + w - r) / 2.0,
        h - 10.0,
        esc(x_label),
        (tp + h - b) / 2.0,
        esc(y_label)
    );
    let mut legend = String::new();
    if !series.is_empty() {
        // Lejant arka planı (eğrilerin üstünde okunur kalsın).
        let _ = write!(
            legend,
            r##"<rect x="{}" y="{}" width="166" height="{}" fill="#ffffff" fill-opacity="0.9" stroke="#e5e7eb"/>"##,
            w - r - 174.0,
            tp + 4.0,
            14.0 * series.len() as f64 + 6.0
        );
    }
    for (i, se) in series.iter().enumerate() {
        let c = COLORS[i % COLORS.len()];
        let path: Vec<String> = se
            .pts
            .iter()
            .filter(|p| p.0.is_finite() && p.1.is_finite())
            .map(|p| format!("{:.1},{:.1}", sx(p.0), sy(p.1).clamp(tp, h - b)))
            .collect();
        if path.len() >= 2 {
            let _ = write!(
                s,
                r##"<polyline fill="none" stroke="{c}" stroke-width="2" points="{}"/>"##,
                path.join(" ")
            );
        }
        let ly = tp + 14.0 + 14.0 * i as f64;
        let _ = write!(
            legend,
            r##"<line x1="{}" y1="{ly}" x2="{}" y2="{ly}" stroke="{c}" stroke-width="3"/><text x="{}" y="{}">{}</text>"##,
            w - r - 170.0,
            w - r - 152.0,
            w - r - 148.0,
            ly + 4.0,
            esc(&se.name)
        );
    }
    if let Some((name, mx, my)) = marker {
        if mx.is_finite() && my.is_finite() {
            let _ = write!(
                s,
                r##"<circle cx="{:.1}" cy="{:.1}" r="5" fill="#111827"/><text x="{:.1}" y="{:.1}" font-weight="bold">{}</text>"##,
                sx(mx),
                sy(my),
                sx(mx) + 8.0,
                sy(my) - 8.0,
                esc(name)
            );
        }
    }
    s.push_str(&legend);
    s.push_str("</svg>");
    s
}

/// Yatay çubuk grafik (ör. kütle dağılımı).
fn hbar_chart(title: &str, unit: &str, items: &[(String, f64)]) -> String {
    let n = items.len().max(1) as f64;
    let (w, row) = (640.0, 22.0);
    let h = 50.0 + n * row;
    let l = 210.0;
    let vmax = items
        .iter()
        .map(|i| i.1)
        .filter(|v| v.is_finite())
        .fold(0.0_f64, f64::max)
        .max(1e-9);
    let total: f64 = items.iter().map(|i| i.1).filter(|v| v.is_finite()).sum();
    let mut s = String::with_capacity(2048);
    let _ = write!(
        s,
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" font-family="sans-serif" font-size="11"><rect width="100%" height="100%" fill="#ffffff"/><text x="{}" y="20" text-anchor="middle" font-size="14" font-weight="bold">{}</text>"##,
        w / 2.0,
        esc(title)
    );
    for (i, (name, v)) in items.iter().enumerate() {
        let y = 36.0 + i as f64 * row;
        let bw = if v.is_finite() && *v > 0.0 {
            v / vmax * (w - l - 120.0)
        } else {
            0.0
        };
        let pct_str = if v.is_finite() && total > 0.0 {
            format!("{:.0} %", v / total * 100.0)
        } else {
            "—".into()
        };
        let _ = write!(
            s,
            r##"<text x="{}" y="{}" text-anchor="end">{}</text><rect x="{l}" y="{y}" width="{bw:.1}" height="{}" fill="{}"/><text x="{:.1}" y="{}">{} {unit} ({pct_str})</text>"##,
            l - 6.0,
            y + 14.0,
            esc(name),
            row - 6.0,
            COLORS[i % COLORS.len()],
            l + bw + 6.0,
            y + 14.0,
            fmt_tick(*v)
        );
    }
    s.push_str("</svg>");
    s
}

// ------------------------------------------------------------------------------------------
// İçerik blokları
// ------------------------------------------------------------------------------------------

fn f(v: f64, d: usize) -> String {
    if v.is_finite() {
        format!("{v:.d$}")
    } else {
        "—".into()
    }
}

fn row(cells: &[&str]) -> Vec<String> {
    cells.iter().map(|c| c.to_string()).collect()
}

fn mtow(p: &Project, m: &Model) -> f64 {
    if p.drone_type == DroneType::Multirotor {
        m.mr.m_mtow
    } else {
        m.weight.m_mtow
    }
}

fn key_results(p: &Project, m: &Model) -> BTreeMap<String, f64> {
    let mut k = BTreeMap::new();
    let mut put = |n: &str, v: f64| {
        if v.is_finite() {
            k.insert(n.to_string(), v);
        }
    };
    put("mtow_kg", mtow(p, m));
    put("payload_kg", p.m_payload);
    put("battery_kg", m.weight.m_battery);
    put("pack_wh", m.weight.pack_wh);
    if p.drone_type.has_wing() {
        put("wing_span_m", p.b);
        put("wing_area_m2", p.s);
        put("aspect_ratio", m.wing.ar);
        put("wing_loading_n_m2", m.ws);
        put("v_stall_ms", m.cons.v_stall);
        put("v_cruise_ms", p.v_cr);
        put("ld_max", m.aero.ld_max);
        put("cd0", m.aero.cd0);
        put("endurance_best_min", m.perf_end.endurance_min());
        put("endurance_cruise_min", m.perf_cr.endurance_min());
        put("range_best_km", m.perf_range.range_km());
        put("static_margin", m.stab.sm);
        put("spar_margin_of_safety", m.st.ms);
        put("static_thrust_n", m.prop.t_static);
    }
    if p.drone_type.is_multirotor() {
        put("mr_thrust_to_weight", m.mr.tw_ratio);
        put("mr_hover_throttle", m.mr.hover_throttle);
        put("mr_hover_time_min", m.mr.hover_endurance_min);
        put("mr_hover_power_w", m.mr.p_total_hover);
    }
    if p.drone_type == DroneType::Multirotor {
        put("mr_range_km", m.mr.range_best_km);
        put("mr_arm_margin_of_safety", m.mr_st.ms);
    }
    k
}

fn summary_table(p: &Project, m: &Model, lang: Lang) -> Table {
    let tl = |k: &'static str| t_lang(k, lang).to_string();
    let mut rows = vec![
        vec![tl("report.mtow"), f(mtow(p, m), 3), "kg".into()],
        vec![tl("report.m_payload"), f(p.m_payload, 3), "kg".into()],
        vec![
            tl("report.m_battery"),
            f(m.weight.m_battery, 3),
            "kg".into(),
        ],
        vec![tl("rp.pack_energy"), f(m.weight.pack_wh, 0), "Wh".into()],
    ];
    if p.drone_type.has_wing() {
        rows.extend([
            vec![tl("rp.span"), f(p.b, 3), "m".into()],
            vec![tl("rp.wing_area"), f(p.s, 3), "m²".into()],
            vec![tl("rp.wing_loading"), f(m.ws, 1), "N/m²".into()],
            vec![tl("report.v_stall"), f(m.cons.v_stall, 1), "m/s".into()],
            vec![tl("report.v_cruise"), f(p.v_cr, 1), "m/s".into()],
            vec![
                tl("rp.endurance_best"),
                f(m.perf_end.endurance_min(), 1),
                "min".into(),
            ],
            vec![
                tl("rp.range_best"),
                f(m.perf_range.range_km(), 1),
                "km".into(),
            ],
            vec![
                tl("report.static_margin"),
                f(m.stab.sm * 100.0, 1),
                "% MAC".into(),
            ],
        ]);
    }
    if p.drone_type.is_multirotor() {
        rows.extend([
            vec![tl("report.mr_tw"), f(m.mr.tw_ratio, 2), "-".into()],
            vec![
                tl("report.mr_hover_throttle"),
                f(m.mr.hover_throttle * 100.0, 0),
                "%".into(),
            ],
            vec![
                tl("report.mr_hover_time"),
                f(m.mr.hover_endurance_min, 1),
                "min".into(),
            ],
        ]);
    }
    Table {
        title: tl("rp.tbl.summary"),
        header: vec![tl("rp.col.quantity"), tl("rp.col.value"), tl("rp.col.unit")],
        rows,
    }
}

fn weight_table(p: &Project, m: &Model, lang: Lang) -> Table {
    let tl = |k: &'static str| t_lang(k, lang).to_string();
    let mut rows = Vec::new();
    if p.drone_type == DroneType::Multirotor {
        for c in &p.mr_components {
            rows.push(vec![
                c.name.clone(),
                f(c.mass * 1000.0, 0),
                f(c.x * 1000.0, 0),
                f(c.y * 1000.0, 0),
            ]);
        }
        rows.push(vec![
            tl("rp.cg"),
            f(m.mr.m_mtow * 1000.0, 0),
            f(m.mr.cg_x * 1000.0, 0),
            f(m.mr.cg_y * 1000.0, 0),
        ]);
        Table {
            title: tl("rp.tbl.weight_cg"),
            header: vec![
                tl("rp.col.item"),
                tl("rp.col.mass_g"),
                "x [mm]".into(),
                "y [mm]".into(),
            ],
            rows,
        }
    } else {
        for c in &m.stab.comps {
            rows.push(vec![
                c.name.clone(),
                f(c.mass * 1000.0, 0),
                f(c.x * 1000.0, 0),
            ]);
        }
        rows.push(vec![
            tl("rp.cg"),
            f(m.stab.cg_nose.mass * 1000.0, 0),
            f(m.stab.cg_nose.x * 1000.0, 0),
        ]);
        rows.push(vec![
            tl("rp.np"),
            String::new(),
            f(m.stab.x_np_nose * 1000.0, 0),
        ]);
        Table {
            title: tl("rp.tbl.weight_cg"),
            header: vec![
                tl("rp.col.item"),
                tl("rp.col.mass_g"),
                tl("rp.col.x_nose_mm"),
            ],
            rows,
        }
    }
}

fn weight_chart(p: &Project, m: &Model, lang: Lang) -> Chart {
    let tl = |k: &'static str| t_lang(k, lang).to_string();
    let items: Vec<(String, f64)> = if p.drone_type == DroneType::Multirotor {
        p.mr_components
            .iter()
            .map(|c| (c.name.clone(), c.mass * 1000.0))
            .collect()
    } else {
        let w = &m.weight;
        vec![
            (tl("report.m_payload"), p.m_payload * 1000.0),
            (tl("report.m_battery"), w.m_battery * 1000.0),
            (tl("rp.m_wing"), w.m_wing * 1000.0),
            (tl("rp.m_fuse_tail"), p.m_fuse_tail * 1000.0),
            (tl("rp.m_avionics"), p.m_avionics * 1000.0),
            (tl("rp.m_propulsion"), p.m_propulsion * 1000.0),
        ]
    };
    let title = tl("rp.chart.weight");
    Chart {
        id: "weight_breakdown".into(),
        svg: hbar_chart(&title, "g", &items),
        title,
    }
}

fn polar_chart(m: &Model, lang: Lang) -> Option<Chart> {
    let a = &m.aero;
    if !(a.cd0 > 0.0 && a.k > 0.0 && a.cl_max > 0.0) {
        return None;
    }
    let n = 40;
    let pts: Vec<(f64, f64)> = (0..=n)
        .map(|i| {
            let cl = a.cl_max * i as f64 / n as f64;
            (a.cd0 + a.k * cl * cl, cl)
        })
        .collect();
    let title = t_lang("rp.chart.polar", lang).to_string();
    let cl_ld = a.cl_range;
    Some(Chart {
        id: "drag_polar".into(),
        svg: line_chart(
            &title,
            "CD",
            "CL",
            &[Series {
                name: "CD = CD0 + k·CL²".into(),
                pts,
            }],
            Some(("(L/D)max", a.cd0 + a.k * cl_ld * cl_ld, cl_ld)),
        ),
        title,
    })
}

fn constraint_chart(m: &Model, lang: Lang) -> Option<Chart> {
    let c = &m.cons;
    let i = &m.cons_in;
    if !m.inputs_ok || !c.ws_max.is_finite() {
        return None;
    }
    let x_lo = 20.0;
    let x_hi = (c.ws_max * 1.45).max(c.ws * 1.2).max(90.0);
    let n = 120;
    let xs: Vec<f64> = (0..=n)
        .map(|k| x_lo + (x_hi - x_lo) * k as f64 / n as f64)
        .collect();
    let mut series: Vec<Series> = (0..4)
        .map(|j| Series {
            name: t_lang(constraint::NAMES_KEYS[j], lang).to_string(),
            pts: xs
                .iter()
                .map(|&x| (x, constraint::pw_all(x, i)[j]))
                .collect(),
        })
        .collect();
    let ymax = series
        .iter()
        .flat_map(|s| s.pts.iter().map(|p| p.1))
        .filter(|v| v.is_finite())
        .fold(0.0_f64, f64::max)
        .min(c.pw_design.max(1.0) * 4.0);
    series.push(Series {
        name: t_lang("rp.stall_limit", lang).to_string(),
        pts: vec![(c.ws_max, 0.0), (c.ws_max, ymax)],
    });
    for s in &mut series {
        for p in &mut s.pts {
            if p.1 > ymax {
                p.1 = ymax;
            }
        }
    }
    let title = t_lang("rp.chart.constraint", lang).to_string();
    Some(Chart {
        id: "constraint_diagram".into(),
        svg: line_chart(
            &title,
            "W/S [N/m²]",
            "P/W [W/N]",
            &series,
            Some((t_lang("rp.design_point", lang), c.ws, c.pw_design)),
        ),
        title,
    })
}

fn thrust_chart(p: &Project, m: &Model, lang: Lang) -> Option<Chart> {
    use crate::propcurves::setup::{self, Group};
    let st = setup::build(p, m, &Default::default());
    let mut series = Vec::new();
    for g in st.groups() {
        let Some(unit) = st.unit(g) else { continue };
        let curve = crate::propcurves::curves::sweep(unit, 0.0);
        let name = match g {
            Group::Lift => t_lang("rp.thrust_lift", lang),
            Group::Forward => t_lang("rp.thrust_forward", lang),
        };
        series.push(Series {
            name: name.to_string(),
            pts: curve
                .points
                .iter()
                .map(|c| (c.op.throttle * 100.0, c.op.thrust_n * unit.n_motors as f64))
                .collect(),
        });
    }
    if series.is_empty() {
        return None;
    }
    let title = t_lang("rp.chart.thrust", lang).to_string();
    Some(Chart {
        id: "static_thrust".into(),
        svg: line_chart(
            &title,
            t_lang("rp.axis_throttle", lang),
            t_lang("rp.axis_thrust", lang),
            &series,
            None,
        ),
        title,
    })
}

fn aero_table(p: &Project, m: &Model, lang: Lang) -> Table {
    let tl = |k: &'static str| t_lang(k, lang).to_string();
    let a = &m.aero;
    Table {
        title: tl("rp.tbl.aero"),
        header: vec![tl("rp.col.quantity"), tl("rp.col.value"), tl("rp.col.unit")],
        rows: vec![
            row(&["AR", &f(m.wing.ar, 2), "-"]),
            row(&["MAC", &f(m.wing.mac, 3), "m"]),
            row(&["CL_max", &f(a.cl_max, 2), "-"]),
            row(&["CD0", &f(a.cd0, 4), "-"]),
            row(&["e (Oswald)", &f(a.e, 3), "-"]),
            row(&["(L/D)max", &f(a.ld_max, 1), "-"]),
            row(&["Re", &f(a.re_wing, 0), "-"]),
            vec![tl("rp.airfoil"), p.airfoil.name.clone(), String::new()],
        ],
    }
}

fn propulsion_table(p: &Project, m: &Model, lang: Lang) -> Table {
    let tl = |k: &'static str| t_lang(k, lang).to_string();
    let mut rows = vec![
        vec![
            tl("rp.pack"),
            format!(
                "{}S{}P · {} Wh",
                p.n_series,
                p.n_parallel,
                f(m.weight.pack_wh, 0)
            ),
            String::new(),
        ],
        vec![
            tl("rp.pack_voltage"),
            f(m.weight.pack_voltage, 1),
            "V".into(),
        ],
    ];
    if p.drone_type.has_wing() {
        rows.extend([
            vec![
                tl("rp.prop"),
                format!(
                    "{} × {}",
                    f(p.d_prop / 0.0254, 1),
                    f(p.prop_pitch / 0.0254, 1)
                ),
                "in".into(),
            ],
            vec![tl("rp.static_thrust"), f(m.prop.t_static, 1), "N".into()],
            vec![
                tl("rp.motor_power"),
                f(m.prop.p_motor_suggest, 0),
                "W".into(),
            ],
            vec![tl("rp.peak_current"), f(m.prop.i_peak, 1), "A".into()],
            vec![tl("rp.cruise_power"), f(m.perf_cr.p_total, 0), "W".into()],
        ]);
    }
    if p.drone_type.is_multirotor() {
        rows.extend([
            vec![tl("rp.mr_prop"), f(p.mr_d_prop / 0.0254, 1), "in".into()],
            vec![
                tl("report.mr_p_hover"),
                f(m.mr.p_total_hover, 0),
                "W".into(),
            ],
            vec![tl("rp.hover_current"), f(m.mr.i_hover, 1), "A".into()],
            vec![tl("rp.max_thrust"), f(m.mr.t_max_total, 1), "N".into()],
        ]);
    }
    Table {
        title: tl("rp.tbl.propulsion"),
        header: vec![tl("rp.col.quantity"), tl("rp.col.value"), tl("rp.col.unit")],
        rows,
    }
}

fn structure_table(p: &Project, m: &Model, lang: Lang) -> Table {
    let tl = |k: &'static str| t_lang(k, lang).to_string();
    let mut rows = Vec::new();
    if p.drone_type.has_wing() {
        rows.extend([
            vec![
                tl("rp.spar"),
                format!(
                    "Ø{} / Ø{} mm",
                    f(p.d_spar_o * 1000.0, 1),
                    f(p.d_spar_i * 1000.0, 1)
                ),
                String::new(),
            ],
            vec![tl("rp.load_factor"), f(p.n_limit, 1), "g".into()],
            vec![tl("rp.sigma_max"), f(m.st.sigma_max / 1e6, 0), "MPa".into()],
            vec![tl("rp.ms_spar"), f(m.st.ms, 2), "-".into()],
        ]);
    }
    if p.drone_type == DroneType::Multirotor {
        rows.extend([
            vec![
                tl("rp.arm_sigma"),
                f(m.mr_st.sigma_max / 1e6, 0),
                "MPa".into(),
            ],
            vec![tl("rp.ms_arm"), f(m.mr_st.ms, 2), "-".into()],
            vec![
                tl("rp.arm_deflection"),
                f(m.mr_st.deflection_max * 1000.0, 2),
                "mm".into(),
            ],
        ]);
    }
    Table {
        title: tl("rp.tbl.structure"),
        header: vec![tl("rp.col.quantity"), tl("rp.col.value"), tl("rp.col.unit")],
        rows,
    }
}

fn bom_table(
    p: &Project,
    m: &Model,
    lang: Lang,
    overrides: &std::collections::HashMap<String, f64>,
) -> Table {
    let tl = |k: &'static str| t_lang(k, lang).to_string();
    let lines = crate::bom::build_lines(p, m);
    let costed = crate::bom::cost::cost(&lines, overrides);
    let mut rows: Vec<Vec<String>> = costed
        .lines
        .iter()
        .map(|l| {
            vec![
                l.line.name.clone(),
                l.line.qty.to_string(),
                f(l.total_mass_g, 0),
                f(l.line_total, 2),
            ]
        })
        .collect();
    rows.push(vec![
        tl("rp.total"),
        String::new(),
        f(costed.total_mass_g, 0),
        f(costed.grand_total, 2),
    ]);
    Table {
        title: tl("rp.tbl.bom"),
        header: vec![
            tl("rp.col.item"),
            tl("rp.col.qty"),
            tl("rp.col.mass_g"),
            tl("rp.col.cost_usd"),
        ],
        rows,
    }
}

fn rule_status_label(s: RuleStatus, lang: Lang) -> &'static str {
    match s {
        RuleStatus::Pass => t_lang("competition.status.pass", lang),
        RuleStatus::Fail => t_lang("competition.status.fail", lang),
        RuleStatus::NotApplicable => t_lang("competition.status.na", lang),
        RuleStatus::Unknown => t_lang("competition.status.unknown", lang),
    }
}

fn rules(p: &Project, m: &Model, lang: Lang) -> (String, Table, Vec<RuleJson>) {
    let tl = |k: &'static str| t_lang(k, lang).to_string();
    let header = vec![
        tl("rp.col.rule"),
        tl("rp.col.limit"),
        tl("rp.col.measured"),
        tl("rp.col.status"),
    ];
    let Some(base) =
        crate::competition::templates::find_template(&p.competition.selected_template_id)
    else {
        return (
            String::new(),
            Table {
                title: tl("rp.tbl.rules"),
                header,
                rows: Vec::new(),
            },
            Vec::new(),
        );
    };
    let tpl = p.competition.effective_template(base);
    let res = check(p, m, &tpl);
    let mut rows = Vec::new();
    let mut js = Vec::new();
    for r in &res {
        if !r.rule.enabled {
            continue;
        }
        let limit = match r.rule.limit_max {
            Some(hi) => format!(
                "{} … {}",
                r.rule.metric.format_value(r.rule.limit),
                r.rule.metric.format_value(hi)
            ),
            None => format!(
                "{} {}",
                r.rule.comparison.symbol(),
                r.rule.metric.format_value(r.rule.limit)
            ),
        };
        rows.push(vec![
            r.rule.description(lang).to_string(),
            limit,
            r.measured
                .map(|v| r.rule.metric.format_value(v))
                .unwrap_or_else(|| "—".into()),
            rule_status_label(r.status, lang).to_string(),
        ]);
        js.push(RuleJson {
            id: r.rule.id.clone(),
            description: r.rule.description(lang).to_string(),
            metric: format!("{:?}", r.rule.metric),
            limit: r.rule.limit,
            limit_max: r.rule.limit_max,
            measured: r.measured,
            status: format!("{:?}", r.status),
            margin: r.margin,
        });
    }
    (
        tpl.name(lang).to_string(),
        Table {
            title: tl("rp.tbl.rules"),
            header,
            rows,
        },
        js,
    )
}

fn formula_sections(dt: DroneType) -> Vec<crate::formulas::registry::FormulaSection> {
    use crate::formulas::registry::FormulaSection::*;
    let fw = vec![
        Weight,
        Geometry,
        Aero,
        DesignPoint,
        Endurance,
        Propulsion,
        Stability,
        Structure,
    ];
    let mr = vec![MrFrame, MrPropulsion, MrBattery, MrCg];
    match dt {
        DroneType::Multirotor => mr,
        DroneType::VtolQuadplane => fw.into_iter().chain(mr).collect(),
        _ => fw,
    }
}

fn formulas_table(p: &Project, m: &Model, lang: Lang) -> Table {
    let tl = |k: &'static str| t_lang(k, lang).to_string();
    let mut rows = Vec::new();
    for sec in formula_sections(p.drone_type) {
        for fm in crate::formulas::registry::by_section(sec) {
            rows.push(vec![
                fm.id.to_string(),
                t_lang(fm.name_key, lang).to_string(),
                fm.formula.to_string(),
                crate::i18n::with_lang(lang, || fm.substitute(p, m)),
                fm.result_unit.to_string(),
            ]);
        }
    }
    Table {
        title: tl("rp.tbl.formulas"),
        header: vec![
            "ID".into(),
            tl("rp.col.name"),
            tl("rp.col.formula"),
            tl("rp.col.substitution"),
            tl("rp.col.unit"),
        ],
        rows,
    }
}

// ------------------------------------------------------------------------------------------
// Paket kurulumu
// ------------------------------------------------------------------------------------------

/// Bir şablon bölümünün içerik anahtarları.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Block {
    Summary,
    Requirements,
    Weight,
    Aero,
    Constraint,
    Propulsion,
    Performance,
    Stability,
    Structure,
    Rules,
    Bom,
    Formulas,
}

/// Şablonun bölüm düzeni: (başlık anahtarı, yönlendirme anahtarı, bloklar).
fn layout(tpl: ReportTemplate) -> Vec<(&'static str, &'static str, Vec<Block>)> {
    use Block::*;
    match tpl {
        ReportTemplate::Teknofest => vec![
            ("rp.tf.s1", "rp.tf.g1", vec![Summary]),
            ("rp.tf.s2", "rp.tf.g2", vec![Requirements]),
            ("rp.tf.s3", "rp.tf.g3", vec![Aero, Constraint]),
            ("rp.tf.s4", "rp.tf.g4", vec![Weight, Stability]),
            ("rp.tf.s5", "rp.tf.g5", vec![Propulsion]),
            ("rp.tf.s6", "rp.tf.g6", vec![Structure]),
            ("rp.tf.s7", "rp.tf.g7", vec![Performance]),
            ("rp.tf.s8", "rp.tf.g8", vec![Rules]),
            ("rp.tf.s9", "rp.tf.g9", vec![Bom]),
            ("rp.tf.s10", "rp.tf.g10", vec![Formulas]),
        ],
        ReportTemplate::SaeAero => vec![
            ("rp.sae.s1", "rp.sae.g1", vec![Summary]),
            ("rp.sae.s2", "rp.sae.g2", vec![Requirements, Rules]),
            ("rp.sae.s3", "rp.sae.g3", vec![Constraint]),
            ("rp.sae.s4", "rp.sae.g4", vec![Aero]),
            ("rp.sae.s5", "rp.sae.g5", vec![Stability]),
            ("rp.sae.s6", "rp.sae.g6", vec![Structure]),
            ("rp.sae.s7", "rp.sae.g7", vec![Propulsion]),
            ("rp.sae.s8", "rp.sae.g8", vec![Weight]),
            ("rp.sae.s9", "rp.sae.g9", vec![Performance]),
            ("rp.sae.s10", "rp.sae.g10", vec![Bom]),
            ("rp.sae.s11", "rp.sae.g11", vec![Formulas]),
        ],
        // Teknik tasarım raporunun genel akışı (sistem mühendisliği -> sistem tasarımı ->
        // emniyet). Hesap motorunun kapsamadığı bölümler (otopilot, görüntüleme, emniyet) yalnız
        // yönlendirme metniyle gelir.
        ReportTemplate::Suas => vec![
            ("rp.suas.s1", "rp.suas.g1", vec![Summary]),
            ("rp.suas.s2", "rp.suas.g2", vec![Requirements, Rules]),
            ("rp.suas.s3", "rp.suas.g3", vec![Constraint]),
            ("rp.suas.s4", "rp.suas.g4", vec![Aero]),
            ("rp.suas.s5", "rp.suas.g5", vec![Propulsion]),
            ("rp.suas.s6", "rp.suas.g6", vec![Weight, Stability]),
            ("rp.suas.s7", "rp.suas.g7", vec![Structure]),
            ("rp.suas.s8", "rp.suas.g8", vec![Performance]),
            ("rp.suas.s9", "rp.suas.g9", vec![]),
            ("rp.suas.s10", "rp.suas.g10", vec![]),
            ("rp.suas.s11", "rp.suas.g11", vec![]),
            ("rp.suas.s12", "rp.suas.g12", vec![Bom]),
            ("rp.suas.s13", "rp.suas.g13", vec![Formulas]),
        ],
    }
}

fn heading(key: &'static str, lang: Lang) -> String {
    t_lang(key, lang).to_string()
}

/// Paketi bellekte kurar (dosya yazmaz; testlerde doğrudan kullanılır).
pub fn build(
    p: &Project,
    m: &Model,
    lang: Lang,
    tpl: ReportTemplate,
    bom_overrides: &std::collections::HashMap<String, f64>,
) -> ReportPack {
    build_with_library(&Library::embedded(), p, m, lang, tpl, bom_overrides)
}

/// Pass the same library used to evaluate the current design for saved variants.
pub fn build_with_library(
    lib: &Library,
    p: &Project,
    m: &Model,
    lang: Lang,
    tpl: ReportTemplate,
    bom_overrides: &std::collections::HashMap<String, f64>,
) -> ReportPack {
    let tl = |k: &'static str| t_lang(k, lang).to_string();
    let wing = p.drone_type.has_wing();
    let (comp_name, rule_table, rule_json) = rules(p, m, lang);
    let mut sections = Vec::new();
    for (h, g, blocks) in layout(tpl) {
        let mut sec = Section {
            heading: heading(h, lang),
            guide: heading(g, lang),
            tables: Vec::new(),
            charts: Vec::new(),
            notes: Vec::new(),
        };
        for b in blocks {
            match b {
                Block::Summary => sec.tables.push(summary_table(p, m, lang)),
                Block::Requirements => {
                    let r = &p.requirements;
                    let mut rows = vec![vec![
                        tl("rp.platform"),
                        crate::i18n::with_lang(lang, || p.drone_type.label()).to_string(),
                    ]];
                    if r.endurance_min > 0.0 {
                        rows.push(vec![
                            tl("rp.req_endurance"),
                            format!("{} min", f(r.endurance_min, 0)),
                        ]);
                    }
                    if r.range_km > 0.0 {
                        rows.push(vec![tl("rp.req_range"), format!("{} km", f(r.range_km, 1))]);
                    }
                    rows.push(vec![
                        tl("report.m_payload"),
                        format!("{} kg", f(p.m_payload, 3)),
                    ]);
                    rows.push(vec![tl("rp.altitude"), format!("{} m", f(p.h, 0))]);
                    if !comp_name.is_empty() {
                        rows.push(vec![tl("rp.competition"), comp_name.clone()]);
                    }
                    sec.tables.push(Table {
                        title: tl("rp.tbl.requirements"),
                        header: vec![tl("rp.col.quantity"), tl("rp.col.value")],
                        rows,
                    });
                }
                Block::Weight => {
                    sec.tables.push(weight_table(p, m, lang));
                    sec.charts.push(weight_chart(p, m, lang));
                }
                Block::Aero => {
                    if wing {
                        sec.tables.push(aero_table(p, m, lang));
                        if let Some(c) = polar_chart(m, lang) {
                            sec.charts.push(c);
                        }
                    } else {
                        sec.notes.push(tl("rp.note_no_wing"));
                    }
                }
                Block::Constraint => {
                    if wing {
                        if let Some(c) = constraint_chart(m, lang) {
                            sec.charts.push(c);
                        }
                    } else {
                        sec.notes.push(tl("rp.note_no_constraint"));
                    }
                }
                Block::Propulsion => {
                    sec.tables.push(propulsion_table(p, m, lang));
                    if let Some(c) = thrust_chart(p, m, lang) {
                        sec.charts.push(c);
                    }
                }
                Block::Performance => {
                    let mut rows = Vec::new();
                    if wing {
                        for (k, pt) in [
                            ("rp.pt_cruise", &m.perf_cr),
                            ("rp.pt_endurance", &m.perf_end),
                            ("rp.pt_range", &m.perf_range),
                        ] {
                            rows.push(vec![
                                tl(k),
                                f(pt.v, 1),
                                f(pt.p_total, 0),
                                f(pt.endurance_min(), 1),
                                f(pt.range_km(), 1),
                            ]);
                        }
                    }
                    if p.drone_type.is_multirotor() {
                        rows.push(vec![
                            tl("rp.pt_hover"),
                            "0".into(),
                            f(m.mr.p_total_hover, 0),
                            f(m.mr.hover_endurance_min, 1),
                            "—".into(),
                        ]);
                    }
                    if p.drone_type == DroneType::Multirotor {
                        rows.push(vec![
                            tl("rp.pt_cruise"),
                            f(p.mr_v_cruise, 1),
                            f(m.mr.p_total_cruise, 0),
                            f(m.mr.cruise_endurance_min, 1),
                            f(m.mr.range_km, 1),
                        ]);
                    }
                    sec.tables.push(Table {
                        title: tl("rp.tbl.performance"),
                        header: vec![
                            tl("rp.col.point"),
                            "V [m/s]".into(),
                            "P [W]".into(),
                            tl("rp.col.time_min"),
                            tl("rp.col.range_km"),
                        ],
                        rows,
                    });
                }
                Block::Stability => {
                    if wing {
                        sec.tables.push(Table {
                            title: tl("rp.tbl.stability"),
                            header: vec![
                                tl("rp.col.quantity"),
                                tl("rp.col.value"),
                                tl("rp.col.unit"),
                            ],
                            rows: vec![
                                vec![
                                    tl("report.static_margin"),
                                    f(m.stab.sm * 100.0, 1),
                                    "% MAC".into(),
                                ],
                                vec![
                                    tl("rp.sm_band"),
                                    format!(
                                        "{} – {}",
                                        f(m.stab.band.0 * 100.0, 0),
                                        f(m.stab.band.1 * 100.0, 0)
                                    ),
                                    "% MAC".into(),
                                ],
                                vec![tl("rp.cg"), f(m.stab.cg_nose.x * 1000.0, 0), "mm".into()],
                                vec![tl("rp.np"), f(m.stab.x_np_nose * 1000.0, 0), "mm".into()],
                            ],
                        });
                    } else {
                        sec.notes.push(tf_lang(
                            "rp.note_mr_cg_fmt",
                            lang,
                            &[f(m.mr.cg_offset_d * 1000.0, 1)],
                        ));
                    }
                }
                Block::Structure => sec.tables.push(structure_table(p, m, lang)),
                Block::Rules => {
                    sec.notes.push(tl("rp.rules_disclaimer"));
                    sec.tables.push(rule_table.clone());
                }
                Block::Bom => {
                    sec.notes.push(tl("rp.bom_note"));
                    sec.tables.push(bom_table(p, m, lang, bom_overrides));
                }
                Block::Formulas => sec.tables.push(formulas_table(p, m, lang)),
            }
        }
        sections.push(sec);
    }
    // Preserve template-specific numbering and keep the formula appendix last.
    let index = sections.len().saturating_sub(1);
    sections.insert(index, review::section(p, m, lib, lang));
    ReportPack {
        title: tf_lang("rp.title_fmt", lang, &[tpl.label(lang)]),
        project_name: p.name.clone(),
        platform: crate::i18n::with_lang(lang, || p.drone_type.label()).to_string(),
        template: tpl,
        template_label: tpl.label(lang).to_string(),
        generator: format!("WerSeuS – UAV Calc v{}", env!("CARGO_PKG_VERSION")),
        disclaimers: {
            let mut d = vec![tl("rp.disclaimer_format")];
            if tpl == ReportTemplate::Suas {
                d.push(tl("rp.suas.disclaimer"));
            }
            d.push(tl("rp.rules_disclaimer"));
            d.push(tl("report.disclaimer_note"));
            d
        },
        key_results: key_results(p, m),
        competition_template: comp_name,
        rule_checks: rule_json,
        sections,
    }
}

// ------------------------------------------------------------------------------------------
// Çıktı biçimleri
// ------------------------------------------------------------------------------------------

fn md_cell(s: &str) -> String {
    esc(s).replace('|', "\\|").replace(['\n', '\r'], " ")
}

/// Markdown (grafikler `charts/<id>.svg` dosyalarına bağlanır).
pub fn to_markdown(r: &ReportPack, lang: Lang) -> String {
    let mut s = String::with_capacity(16384);
    let _ = writeln!(s, "# {} — {}\n", r.title, r.project_name);
    let _ = writeln!(
        s,
        "**{}**: {} · **{}**: {}\n",
        t_lang("report.platform", lang),
        r.platform,
        t_lang("report.generator", lang),
        r.generator
    );
    for d in &r.disclaimers {
        let _ = writeln!(s, "> {d}\n");
    }
    for (i, sec) in r.sections.iter().enumerate() {
        let _ = writeln!(s, "## {}. {}\n", i + 1, sec.heading);
        let _ = writeln!(s, "*{}*\n", sec.guide);
        for n in &sec.notes {
            let _ = writeln!(s, "> {n}\n");
        }
        for c in &sec.charts {
            let _ = writeln!(s, "![{}](charts/{}.svg)\n", c.title, c.id);
        }
        for tb in &sec.tables {
            let _ = writeln!(s, "**{}**\n", tb.title);
            let _ = writeln!(
                s,
                "| {} |",
                tb.header
                    .iter()
                    .map(|h| md_cell(h))
                    .collect::<Vec<_>>()
                    .join(" | ")
            );
            let _ = writeln!(s, "|{}", "---|".repeat(tb.header.len()));
            for rw in &tb.rows {
                let _ = writeln!(
                    s,
                    "| {} |",
                    rw.iter()
                        .map(|c| md_cell(c))
                        .collect::<Vec<_>>()
                        .join(" | ")
                );
            }
            s.push('\n');
        }
    }
    s
}

/// Yazdırılabilir tek dosya HTML (SVG grafikler gömülü; dış kaynak yok).
pub fn to_html(r: &ReportPack, lang: Lang) -> String {
    let mut s = String::with_capacity(65536);
    let html_lang = match lang {
        Lang::Tr => "tr",
        Lang::En => "en",
    };
    let _ = write!(
        s,
        r##"<!doctype html><html lang="{html_lang}"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>{} — {}</title><style>
:root{{color-scheme:light}}body{{font-family:system-ui,-apple-system,"Segoe UI",sans-serif;color:#111827;background:#ffffff;max-width:900px;margin:24px auto;padding:0 16px;line-height:1.45}}
h1{{font-size:24px;margin-bottom:4px}}h2{{font-size:18px;border-bottom:2px solid #2563eb;padding-bottom:4px;margin-top:28px}}
.meta{{color:#4b5563;font-size:13px}}.guide{{color:#4b5563;font-style:italic;font-size:13px;border-left:3px solid #d1d5db;padding-left:8px}}
.note{{background:#fef3c7;border-left:4px solid #d97706;padding:6px 10px;font-size:13px;margin:8px 0}}
table{{border-collapse:collapse;width:100%;margin:8px 0 16px;font-size:12.5px}}th,td{{border:1px solid #d1d5db;padding:4px 6px;text-align:left;vertical-align:top}}th{{background:#f3f4f6}}
caption{{text-align:left;font-weight:600;padding:4px 0}}figure{{margin:12px 0;page-break-inside:avoid}}figure svg{{max-width:100%;height:auto;border:1px solid #e5e7eb}}figcaption{{font-size:12px;color:#4b5563}}
@media print{{body{{margin:0;max-width:none}}h2{{page-break-after:avoid}}table,figure{{page-break-inside:avoid}}}}
</style></head><body>"##,
        esc(&r.title),
        esc(&r.project_name)
    );
    let _ = write!(
        s,
        "<h1>{}</h1><p class=\"meta\"><b>{}</b> · {}: {} · {}: {}</p>",
        esc(&r.title),
        esc(&r.project_name),
        esc(t_lang("report.platform", lang)),
        esc(&r.platform),
        esc(t_lang("report.generator", lang)),
        esc(&r.generator)
    );
    for d in &r.disclaimers {
        let _ = write!(s, "<div class=\"note\">{}</div>", esc(d));
    }
    for (i, sec) in r.sections.iter().enumerate() {
        let _ = write!(
            s,
            "<h2>{}. {}</h2><p class=\"guide\">{}</p>",
            i + 1,
            esc(&sec.heading),
            esc(&sec.guide)
        );
        for n in &sec.notes {
            let _ = write!(s, "<div class=\"note\">{}</div>", esc(n));
        }
        for c in &sec.charts {
            let _ = write!(
                s,
                "<figure>{}<figcaption>{}</figcaption></figure>",
                c.svg,
                esc(&c.title)
            );
        }
        for tb in &sec.tables {
            let _ = write!(s, "<table><caption>{}</caption><tr>", esc(&tb.title));
            for h in &tb.header {
                let _ = write!(s, "<th>{}</th>", esc(h));
            }
            s.push_str("</tr>");
            for rw in &tb.rows {
                s.push_str("<tr>");
                for c in rw {
                    let _ = write!(s, "<td>{}</td>", esc(c));
                }
                s.push_str("</tr>");
            }
            s.push_str("</table>");
        }
    }
    s.push_str("</body></html>\n");
    s
}

/// Dosya adı için güvenli kök.
fn safe_name(s: &str) -> String {
    let out: String = s
        .chars()
        .map(|c| {
            if c.is_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let out = out.trim_matches('_').to_string();
    if out.is_empty() {
        "project".into()
    } else {
        out
    }
}

/// `parent` altında `base` adlı yeni bir klasör açar. Aynı adda klasör varsa üzerine yazmaz;
/// `base_2`, `base_3`, ... dener (ilk boş ad). Klasör atomik `create_dir` ile açıldığı için iki
/// dışa aktarım aynı klasörü paylaşamaz.
fn create_unique_dir(parent: &Path, base: &str) -> Result<PathBuf, String> {
    std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    for n in 1..10_000u32 {
        let name = if n == 1 {
            base.to_string()
        } else {
            format!("{base}_{n}")
        };
        let dir = parent.join(name);
        match std::fs::create_dir(&dir) {
            Ok(()) => return Ok(dir),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e.to_string()),
        }
    }
    Err(format!("no free folder name for {base}"))
}

/// Paketi `parent` altında yeni bir klasöre yazar ve klasörün yolunu döner. Klasör:
/// `report.html`, `report.md`, `report.json`, `design_report_full.md`, `charts/*.svg`.
/// Önceki bir dışa aktarımın klasörü asla ezilmez (bkz. [`create_unique_dir`]).
pub fn write_package(
    parent: &Path,
    p: &Project,
    m: &Model,
    lang: Lang,
    tpl: ReportTemplate,
    bom_overrides: &std::collections::HashMap<String, f64>,
) -> Result<PathBuf, String> {
    write_package_with_library(&Library::embedded(), parent, p, m, lang, tpl, bom_overrides)
}

/// Export with the active design library, including locally installed catalogues.
pub fn write_package_with_library(
    lib: &Library,
    parent: &Path,
    p: &Project,
    m: &Model,
    lang: Lang,
    tpl: ReportTemplate,
    bom_overrides: &std::collections::HashMap<String, f64>,
) -> Result<PathBuf, String> {
    let r = build_with_library(lib, p, m, lang, tpl, bom_overrides);
    let dir = create_unique_dir(
        parent,
        &format!("{}_{}_report", safe_name(&p.name), tpl.slug()),
    )?;
    let charts = dir.join("charts");
    std::fs::create_dir_all(&charts).map_err(|e| e.to_string())?;
    let w = |name: &Path, body: &str| std::fs::write(name, body).map_err(|e| e.to_string());
    for sec in &r.sections {
        for c in &sec.charts {
            w(&charts.join(format!("{}.svg", c.id)), &c.svg)?;
        }
    }
    w(&dir.join("report.html"), &to_html(&r, lang))?;
    w(&dir.join("report.md"), &to_markdown(&r, lang))?;
    let json = serde_json::to_string_pretty(&r).map_err(|e| e.to_string())?;
    w(&dir.join("report.json"), &json)?;
    w(
        &dir.join("design_report_full.md"),
        &crate::report::generate_markdown_report(p, m, lang),
    )?;
    Ok(dir)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval(p: &Project) -> Model {
        crate::calc::evaluate(p, &crate::calc::Library::embedded())
    }

    #[test]
    fn every_type_template_and_language_builds() {
        for dt in DroneType::ALL {
            let mut p = Project::default();
            p.set_drone_type(dt);
            let m = eval(&p);
            for tpl in ReportTemplate::ALL {
                for lang in [Lang::Tr, Lang::En] {
                    let r = build(&p, &m, lang, tpl, &Default::default());
                    assert!(r.sections.len() >= 10, "{dt:?} {tpl:?}");
                    let html = to_html(&r, lang);
                    assert!(html.starts_with("<!doctype html>"));
                    assert!(html.contains("<svg"), "{dt:?}: charts embedded");
                    assert!(!html.contains("src=\"http"), "no external resources");
                    let md = to_markdown(&r, lang);
                    assert!(md.contains("charts/weight_breakdown.svg"));
                    // Every text key resolved (an unknown key would be printed as itself).
                    for k in ["rp.", "report."] {
                        assert!(!md.contains(k), "{dt:?} {tpl:?} {lang:?}: unresolved {k}");
                    }
                    let json: serde_json::Value =
                        serde_json::from_str(&serde_json::to_string(&r).unwrap()).unwrap();
                    assert!(json["key_results"]["mtow_kg"].as_f64().unwrap() > 0.0);
                    // The disclaimer about example rule values is always present.
                    assert!(html.contains(&esc(t_lang("rp.rules_disclaimer", lang))));
                }
            }
        }
    }

    #[test]
    fn fixed_wing_has_polar_constraint_and_thrust_charts() {
        let p = Project::default();
        let r = build(
            &p,
            &eval(&p),
            Lang::En,
            ReportTemplate::SaeAero,
            &Default::default(),
        );
        let ids: Vec<&str> = r
            .sections
            .iter()
            .flat_map(|s| s.charts.iter().map(|c| c.id.as_str()))
            .collect();
        for want in [
            "drag_polar",
            "constraint_diagram",
            "weight_breakdown",
            "static_thrust",
        ] {
            assert!(ids.contains(&want), "{want} missing: {ids:?}");
        }
        assert!(!r.rule_checks.is_empty());
        // Formula appendix lists registry formulas with substitutions.
        let f = r.sections.last().unwrap();
        assert!(f.tables[0].rows.len() > 10);
    }

    #[test]
    fn templates_have_distinct_layouts() {
        let p = Project::default();
        let m = eval(&p);
        let a = build(
            &p,
            &m,
            Lang::Tr,
            ReportTemplate::Teknofest,
            &Default::default(),
        );
        let b = build(
            &p,
            &m,
            Lang::Tr,
            ReportTemplate::SaeAero,
            &Default::default(),
        );
        assert_ne!(a.sections[1].heading, b.sections[1].heading);
        assert_ne!(a.sections.len(), b.sections.len());
        let c = build(&p, &m, Lang::Tr, ReportTemplate::Suas, &Default::default());
        for other in [&a, &b] {
            assert_ne!(c.sections[1].heading, other.sections[1].heading);
            assert_ne!(c.sections.len(), other.sections.len());
        }
    }

    #[test]
    fn suas_template_is_marked_as_an_unofficial_draft() {
        let p = Project::default();
        let m = eval(&p);
        for lang in [Lang::Tr, Lang::En] {
            let r = build(&p, &m, lang, ReportTemplate::Suas, &Default::default());
            let note = t_lang("rp.suas.disclaimer", lang);
            assert!(r.disclaimers.iter().any(|d| d == note), "{lang:?}");
            assert!(to_html(&r, lang).contains(&esc(note)), "{lang:?}");
            assert!(to_markdown(&r, lang).contains(note), "{lang:?}");
            // The label says "draft" in both languages.
            let label = ReportTemplate::Suas.label(lang).to_lowercase();
            assert!(
                label.contains("draft") || label.contains("taslak"),
                "{label}"
            );
            // Sections the calculator cannot fill still carry a writing guide.
            assert!(r.sections.iter().all(|s| !s.guide.is_empty()));
        }
        // The other templates do not carry the SUAS note.
        let tf = build(
            &p,
            &m,
            Lang::En,
            ReportTemplate::Teknofest,
            &Default::default(),
        );
        let note = t_lang("rp.suas.disclaimer", Lang::En);
        assert!(!tf.disclaimers.iter().any(|d| d == note));
    }

    #[test]
    fn re_export_with_the_same_name_does_not_overwrite() {
        let tmp = std::env::temp_dir().join(format!("wsr_pack_reexport_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        let p = Project::default();
        let m = eval(&p);
        let write = || {
            write_package(
                &tmp,
                &p,
                &m,
                Lang::En,
                ReportTemplate::Suas,
                &Default::default(),
            )
            .unwrap()
        };
        let first = write();
        // Mark the first export so we can see that it survives.
        std::fs::write(first.join("team_notes.txt"), "keep me").unwrap();
        let second = write();
        let third = write();
        let name = |d: &Path| d.file_name().unwrap().to_string_lossy().into_owned();
        assert_eq!(name(&second), format!("{}_2", name(&first)));
        assert_eq!(name(&third), format!("{}_3", name(&first)));
        assert_eq!(
            std::fs::read_to_string(first.join("team_notes.txt")).unwrap(),
            "keep me"
        );
        assert!(!second.join("team_notes.txt").exists());
        for d in [&first, &second, &third] {
            assert!(d.join("report.html").is_file());
        }
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn svg_text_is_escaped_and_invalid_inputs_do_not_panic() {
        let s = hbar_chart(
            "a<b & \"c\"",
            "g",
            &[("x<y".into(), 1.0), ("nan".into(), f64::NAN)],
        );
        assert!(s.contains("a&lt;b &amp; &quot;c&quot;"));
        let mut p = Project::default();
        p.s = 0.0;
        p.b = f64::NAN;
        p.name = "../evil <name>".into();
        let m = eval(&p);
        let r = build(
            &p,
            &m,
            Lang::Tr,
            ReportTemplate::Teknofest,
            &Default::default(),
        );
        let _ = to_html(&r, Lang::Tr);
        assert_eq!(safe_name(&p.name), "evil__name");
    }

    #[test]
    fn writes_a_complete_folder() {
        let tmp = std::env::temp_dir().join(format!("wsr_pack_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let p = Project::default();
        let dir = write_package(
            &tmp,
            &p,
            &eval(&p),
            Lang::En,
            ReportTemplate::Teknofest,
            &Default::default(),
        )
        .unwrap();
        for f in [
            "report.html",
            "report.md",
            "report.json",
            "design_report_full.md",
        ] {
            assert!(dir.join(f).is_file(), "{f}");
        }
        assert!(dir.join("charts").join("constraint_diagram.svg").is_file());
        let _ = std::fs::remove_dir_all(&tmp);
        // Optional: keep sample packages for a manual look (set WSR_REPORT_SAMPLE_DIR).
        if let Ok(out) = std::env::var("WSR_REPORT_SAMPLE_DIR") {
            let out = std::path::PathBuf::from(out);
            std::fs::create_dir_all(&out).unwrap();
            for (file, tpl, lang) in [
                (
                    "fixed_wing_2kg_1600mm.json",
                    ReportTemplate::Teknofest,
                    Lang::Tr,
                ),
                (
                    "fixed_wing_2kg_1600mm.json",
                    ReportTemplate::SaeAero,
                    Lang::En,
                ),
                ("quad_250_x.json", ReportTemplate::Teknofest, Lang::En),
            ] {
                let p = crate::project::load_example(file).unwrap();
                write_package(&out, &p, &eval(&p), lang, tpl, &Default::default()).unwrap();
            }
        }
    }

    #[test]
    fn non_finite_ticks_and_hbar_render_dash() {
        assert_eq!(fmt_tick(f64::NAN), "—");
        assert_eq!(fmt_tick(f64::INFINITY), "—");
        assert_eq!(fmt_tick(f64::NEG_INFINITY), "—");
        let svg = hbar_chart(
            "Test",
            "kg",
            &[
                ("Valid".into(), 1.5),
                ("WingMass".into(), f64::NAN),
                ("BoomMass".into(), f64::INFINITY),
            ],
        );
        assert!(!svg.contains("NaN"));
        assert!(!svg.contains("inf"));
        assert!(svg.contains("—"));
    }
}
