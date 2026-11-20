// SPDX-License-Identifier: AGPL-3.0-or-later
//! Interoperability import/export:
//! (a) Airfoil `.dat` (Selig and Lednicer formats)
//! (b) XFLR5 plane XML (`explane` format)
//! (c) AVL geometry (`.avl`)

use crate::cad::airfoil::{AirfoilProfile, generate_naca4_points, split_airfoil_surfaces};
use crate::calc::Model;
use crate::calc::geometry::TailKind;
use crate::control_surface::{ControlSurfaceKind, ControlSurfaceSide, ControlSurfaceSpec};
use crate::i18n::{Lang, t_lang};
use crate::project::Project;
use std::fmt::Write as _;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AirfoilDatFormat {
    #[default]
    Selig,
    Lednicer,
}

impl AirfoilDatFormat {
    pub const ALL: [AirfoilDatFormat; 2] = [AirfoilDatFormat::Selig, AirfoilDatFormat::Lednicer];

    pub fn label_key(self) -> &'static str {
        match self {
            AirfoilDatFormat::Selig => "competition.interop.fmt_selig",
            AirfoilDatFormat::Lednicer => "competition.interop.fmt_lednicer",
        }
    }
}

fn resolve_points(profile: &AirfoilProfile) -> Vec<[f64; 2]> {
    let finite: Vec<[f64; 2]> = profile
        .points
        .iter()
        .copied()
        .filter(|p| p[0].is_finite() && p[1].is_finite())
        .collect();
    if finite.len() >= 6 {
        return finite;
    }
    if profile.is_naca && profile.naca_code.len() == 4 {
        if let Ok(pts) = generate_naca4_points(
            &profile.naca_code,
            profile.num_points.clamp(40, 200),
            profile.closed_te,
        ) {
            return pts;
        }
    }
    Vec::new()
}

/// Parses either a Selig or Lednicer `.dat` airfoil coordinate file without panicking.
pub fn parse_airfoil_dat(content: &str, lang: Lang) -> Result<AirfoilProfile, String> {
    let mut name: Option<String> = None;
    let mut pairs: Vec<[f64; 2]> = Vec::new();
    let mut bad_lines = 0usize;

    for raw_line in content.lines() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') || line.starts_with(';') {
            continue;
        }
        let tokens: Vec<&str> = line
            .split(|c: char| c.is_whitespace() || c == ',')
            .filter(|s| !s.is_empty())
            .collect();

        if tokens.len() == 2 {
            if let (Ok(x), Ok(y)) = (tokens[0].parse::<f64>(), tokens[1].parse::<f64>()) {
                if x.is_finite() && y.is_finite() {
                    pairs.push([x, y]);
                    continue;
                }
            }
        }

        if pairs.is_empty() && name.is_none() {
            name = Some(line.to_string());
        } else {
            bad_lines += 1;
        }
    }

    // Mostly non-coordinate content (e.g. a different file type) is rejected rather than guessed.
    if pairs.len() < 6 || bad_lines > pairs.len() {
        return Err(t_lang("competition.err.dat_too_few", lang).to_string());
    }

    let profile_name = name.unwrap_or_else(|| "Custom Airfoil".to_string());

    // Detect Lednicer: first pair is `(n_upper, n_lower)` integer counts >= 3,
    // and remaining pairs match `n_upper + n_lower`.
    let first = pairs[0];
    let is_int_ge_3 = |v: f64| (3.0..=2000.0).contains(&v) && (v - v.round()).abs() < 1e-6;
    let mut coords = if is_int_ge_3(first[0]) && is_int_ge_3(first[1]) {
        let nu = first[0].round() as usize;
        let nl = first[1].round() as usize;
        let rem = &pairs[1..];
        if rem.len() == nu + nl {
            let upper_le_to_te = &rem[..nu];
            let lower_le_to_te = &rem[nu..];
            let mut selig_order = Vec::with_capacity(nu + nl);
            for pt in upper_le_to_te.iter().rev() {
                selig_order.push(*pt);
            }
            let skip_le = match (selig_order.last(), lower_le_to_te.first()) {
                (Some(u_le), Some(l_le)) => (u_le[0] - l_le[0]).hypot(u_le[1] - l_le[1]) < 1e-7,
                _ => false,
            };
            for pt in lower_le_to_te.iter().skip(usize::from(skip_le)) {
                selig_order.push(*pt);
            }
            selig_order
        } else {
            // A count header that does not match the rows would otherwise be read as a
            // coordinate far outside the unit chord and silently distort the profile.
            return Err(t_lang("competition.err.dat_lednicer_count", lang).to_string());
        }
    } else {
        pairs
    };

    if coords.len() < 10 {
        return Err(t_lang("competition.err.dat_too_few", lang).to_string());
    }

    let min_x = coords.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
    let max_x = coords
        .iter()
        .map(|p| p[0])
        .fold(f64::NEG_INFINITY, f64::max);
    let span_x = max_x - min_x;
    if !span_x.is_finite() || span_x <= 1e-6 {
        return Err(t_lang("competition.err.dat_degenerate", lang).to_string());
    }

    // Normalize coordinates if exported in percent (0..100) or non-unit chord / shifted LE.
    if max_x > 2.0 || min_x.abs() > 0.05 || (span_x - 1.0).abs() > 0.05 {
        for p in &mut coords {
            p[0] = (p[0] - min_x) / span_x;
            p[1] /= span_x;
        }
    }

    let num_points = coords.len();
    Ok(AirfoilProfile {
        name: profile_name,
        is_naca: false,
        naca_code: String::new(),
        closed_te: false,
        num_points,
        points: coords,
    })
}

/// Exports an `AirfoilProfile` as Selig or Lednicer `.dat` text.
pub fn export_airfoil_dat(
    profile: &AirfoilProfile,
    format: AirfoilDatFormat,
    lang: Lang,
) -> Result<String, String> {
    let pts = resolve_points(profile);
    if pts.len() < 6 {
        return Err(t_lang("competition.err.airfoil_no_points", lang).to_string());
    }
    let title = if profile.name.trim().is_empty() {
        "Airfoil"
    } else {
        profile.name.trim()
    };

    let mut out = String::new();
    match format {
        AirfoilDatFormat::Selig => {
            let _ = writeln!(out, "{title}");
            for p in &pts {
                let _ = writeln!(out, "  {:10.6}  {:10.6}", p[0], p[1]);
            }
        }
        AirfoilDatFormat::Lednicer => {
            let surfaces = split_airfoil_surfaces(&pts)
                .ok_or_else(|| t_lang("competition.err.airfoil_no_points", lang).to_string())?;
            let _ = writeln!(out, "{title}");
            let _ = writeln!(
                out,
                "  {:.6}  {:.6}",
                surfaces.upper.len() as f64,
                surfaces.lower.len() as f64
            );
            let _ = writeln!(out);
            for p in &surfaces.upper {
                let _ = writeln!(out, "  {:10.6}  {:10.6}", p[0], p[1]);
            }
            let _ = writeln!(out);
            for p in &surfaces.lower {
                let _ = writeln!(out, "  {:10.6}  {:10.6}", p[0], p[1]);
            }
        }
    }
    Ok(out)
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

fn xml_unescape(s: &str) -> String {
    s.replace("&lt;", "<")
        .replace("&gt;", ">")
        .replace("&quot;", "\"")
        .replace("&apos;", "'")
        .replace("&amp;", "&")
}

/// Exports the wing (and tail if present) as an XFLR5 plane XML (`explane`) file.
pub fn export_xflr5_plane_xml(p: &Project, m: &Model, lang: Lang) -> Result<String, String> {
    if !p.drone_type.has_wing() {
        return Err(t_lang("competition.err.not_winged", lang).to_string());
    }
    if !p.b.is_finite() || p.b <= 0.0 || !p.s.is_finite() || p.s <= 0.0 || p.taper <= 0.0 {
        return Err(t_lang("competition.err.invalid_wing", lang).to_string());
    }

    let half_b = 0.5 * p.b;
    let c_r = m.wing.c_r;
    let c_t = m.wing.c_t;
    let x_tip = half_b * p.sweep_le_deg.to_radians().tan();
    let wing_foil = xml_escape(if p.airfoil.name.trim().is_empty() {
        "NACA 2412"
    } else {
        p.airfoil.name.trim()
    });
    let plane_name = xml_escape(if p.name.trim().is_empty() {
        "WerSeuS UAV"
    } else {
        p.name.trim()
    });
    let mtow = if m.inputs_ok && m.weight.m_mtow.is_finite() {
        m.weight.m_mtow
    } else {
        1.0
    };
    let x_wing = if p.x_root_le.is_finite() {
        p.x_root_le
    } else {
        0.0
    };

    let mut xml = String::new();
    let _ = writeln!(xml, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
    let _ = writeln!(xml, "<!DOCTYPE explane>");
    let _ = writeln!(xml, "<explane version=\"1.0\">");
    let _ = writeln!(xml, "    <Units>");
    let _ = writeln!(
        xml,
        "        <length_unit_to_meter>1</length_unit_to_meter>"
    );
    let _ = writeln!(xml, "        <mass_unit_to_kg>1</mass_unit_to_kg>");
    let _ = writeln!(xml, "    </Units>");
    let _ = writeln!(xml, "    <Plane>");
    let _ = writeln!(xml, "        <Name>{plane_name}</Name>");
    let _ = writeln!(
        xml,
        "        <Description>Exported from WerSeuS UAV Calc</Description>"
    );
    let _ = writeln!(xml, "        <Inertia>");
    let _ = writeln!(xml, "            <Volume_Mass>{mtow:.4}</Volume_Mass>");
    let _ = writeln!(xml, "        </Inertia>");
    let _ = writeln!(xml, "        <has_body>false</has_body>");

    write_xflr5_wing_block(
        &mut xml,
        "Main Wing",
        "MAINWING",
        [x_wing, 0.0, 0.0],
        true,
        false,
        &[
            Xflr5Section {
                y: 0.0,
                chord: c_r,
                x_offset: 0.0,
                dihedral: 0.0,
                twist: 0.0,
                foil: &wing_foil,
            },
            Xflr5Section {
                y: half_b,
                chord: c_t,
                x_offset: x_tip,
                dihedral: 0.0,
                twist: 0.0,
                foil: &wing_foil,
            },
        ],
    );

    let c_tail = if p.c_tail.is_finite() && p.c_tail > 0.01 {
        p.c_tail
    } else {
        0.10
    };
    match p.tail_kind {
        TailKind::Conventional => {
            if p.s_h.is_finite() && p.s_h > 0.0 {
                let half_bh = 0.5 * (p.s_h / c_tail);
                let x_h = x_wing + m.wing.x_le_mac + p.l_h - 0.25 * c_tail;
                let h_foil = xml_escape(p.tail_airfoil_h.name.trim());
                write_xflr5_wing_block(
                    &mut xml,
                    "Horizontal Stabilizer",
                    "ELEVATOR",
                    [x_h, 0.0, 0.0],
                    true,
                    false,
                    &[
                        Xflr5Section {
                            y: 0.0,
                            chord: c_tail,
                            x_offset: 0.0,
                            dihedral: 0.0,
                            twist: 0.0,
                            foil: &h_foil,
                        },
                        Xflr5Section {
                            y: half_bh,
                            chord: c_tail,
                            x_offset: 0.0,
                            dihedral: 0.0,
                            twist: 0.0,
                            foil: &h_foil,
                        },
                    ],
                );
            }
            if p.s_v.is_finite() && p.s_v > 0.0 {
                let b_v = p.s_v / c_tail;
                let x_v = x_wing + m.wing.x_le_mac + p.l_v - 0.25 * c_tail;
                let v_foil = xml_escape(p.tail_airfoil_v.name.trim());
                write_xflr5_wing_block(
                    &mut xml,
                    "Vertical Fin",
                    "FIN",
                    [x_v, 0.0, 0.0],
                    false,
                    true,
                    &[
                        Xflr5Section {
                            y: 0.0,
                            chord: c_tail,
                            x_offset: 0.0,
                            dihedral: 0.0,
                            twist: 0.0,
                            foil: &v_foil,
                        },
                        Xflr5Section {
                            y: b_v,
                            chord: c_tail,
                            x_offset: 0.0,
                            dihedral: 0.0,
                            twist: 0.0,
                            foil: &v_foil,
                        },
                    ],
                );
            }
        }
        TailKind::VTail => {
            if p.s_vtail.is_finite() && p.s_vtail > 0.0 {
                let half_bv = 0.5 * (p.s_vtail / c_tail);
                let x_v = x_wing + m.wing.x_le_mac + p.l_h - 0.25 * c_tail;
                let v_foil = xml_escape(p.tail_airfoil_v.name.trim());
                write_xflr5_wing_block(
                    &mut xml,
                    "V-Tail",
                    "ELEVATOR",
                    [x_v, 0.0, 0.0],
                    true,
                    false,
                    &[
                        Xflr5Section {
                            y: 0.0,
                            chord: c_tail,
                            x_offset: 0.0,
                            dihedral: p.gamma_v_deg,
                            twist: 0.0,
                            foil: &v_foil,
                        },
                        Xflr5Section {
                            y: half_bv,
                            chord: c_tail,
                            x_offset: 0.0,
                            dihedral: p.gamma_v_deg,
                            twist: 0.0,
                            foil: &v_foil,
                        },
                    ],
                );
            }
        }
        TailKind::FlyingWing => {}
    }

    let _ = writeln!(xml, "    </Plane>");
    let _ = writeln!(xml, "</explane>");
    Ok(xml)
}

struct Xflr5Section<'a> {
    y: f64,
    chord: f64,
    x_offset: f64,
    dihedral: f64,
    twist: f64,
    foil: &'a str,
}

fn write_xflr5_wing_block(
    xml: &mut String,
    name: &str,
    wing_type: &str,
    pos: [f64; 3],
    symmetric: bool,
    is_fin: bool,
    sections: &[Xflr5Section<'_>],
) {
    let _ = writeln!(xml, "        <wing>");
    let _ = writeln!(xml, "            <Name>{name}</Name>");
    let _ = writeln!(xml, "            <Type>{wing_type}</Type>");
    let _ = writeln!(
        xml,
        "            <Position>{:.4}, {:.4}, {:.4}</Position>",
        pos[0], pos[1], pos[2]
    );
    let _ = writeln!(xml, "            <Tilt_angle>0.000</Tilt_angle>");
    let _ = writeln!(xml, "            <Symetric>{symmetric}</Symetric>");
    let _ = writeln!(xml, "            <isFin>{is_fin}</isFin>");
    let _ = writeln!(xml, "            <isDoubleFin>false</isDoubleFin>");
    let _ = writeln!(xml, "            <isSymFin>false</isSymFin>");
    let _ = writeln!(xml, "            <Sections>");
    for sec in sections {
        let _ = writeln!(xml, "                <Section>");
        let _ = writeln!(
            xml,
            "                    <y_position>{:.6}</y_position>",
            sec.y
        );
        let _ = writeln!(xml, "                    <Chord>{:.6}</Chord>", sec.chord);
        let _ = writeln!(
            xml,
            "                    <xOffset>{:.6}</xOffset>",
            sec.x_offset
        );
        let _ = writeln!(
            xml,
            "                    <Dihedral>{:.3}</Dihedral>",
            sec.dihedral
        );
        let _ = writeln!(xml, "                    <Twist>{:.3}</Twist>", sec.twist);
        let _ = writeln!(
            xml,
            "                    <x_number_of_panels>13</x_number_of_panels>"
        );
        let _ = writeln!(
            xml,
            "                    <x_panel_distribution>COSINE</x_panel_distribution>"
        );
        let _ = writeln!(
            xml,
            "                    <y_number_of_panels>19</y_number_of_panels>"
        );
        let _ = writeln!(
            xml,
            "                    <y_panel_distribution>COSINE</y_panel_distribution>"
        );
        let _ = writeln!(
            xml,
            "                    <Left_Side_FoilName>{}</Left_Side_FoilName>",
            sec.foil
        );
        let _ = writeln!(
            xml,
            "                    <Right_Side_FoilName>{}</Right_Side_FoilName>",
            sec.foil
        );
        let _ = writeln!(xml, "                </Section>");
    }
    let _ = writeln!(xml, "            </Sections>");
    let _ = writeln!(xml, "        </wing>");
}

#[derive(Clone, Debug, PartialEq)]
pub struct Xflr5ImportSummary {
    pub wingspan_m: f64,
    pub wing_area_m2: f64,
    pub taper: f64,
    pub sweep_le_deg: f64,
    pub airfoil_name: Option<String>,
    pub sections_count: usize,
}

fn extract_tag_inner<'a>(block: &'a str, tag: &str) -> Option<&'a str> {
    let open = format!("<{tag}");
    let close = format!("</{tag}>");
    let start_open = block.find(&open)?;
    let after_open = &block[start_open + open.len()..];
    // Ensure tag boundary (space or '>')
    let first = after_open.chars().next()?;
    if first != '>' && !first.is_whitespace() {
        return None;
    }
    let gt = after_open.find('>')?;
    let content_start = start_open + open.len() + gt + 1;
    let rel_end = block[content_start..].find(&close)?;
    Some(block[content_start..content_start + rel_end].trim())
}

fn extract_all_blocks<'a>(haystack: &'a str, tag: &str) -> Vec<&'a str> {
    let open = format!("<{tag}");
    let close = format!("</{tag}>");
    let mut out = Vec::new();
    let mut pos = 0;
    while let Some(rel) = haystack[pos..].find(&open) {
        let start = pos + rel;
        let after_open = &haystack[start + open.len()..];
        let Some(first) = after_open.chars().next() else {
            break;
        };
        if first != '>' && !first.is_whitespace() {
            pos = start + open.len();
            continue;
        }
        let Some(gt) = after_open.find('>') else {
            break;
        };
        let inner_start = start + open.len() + gt + 1;
        let Some(rel_end) = haystack[inner_start..].find(&close) else {
            break;
        };
        out.push(&haystack[inner_start..inner_start + rel_end]);
        pos = inner_start + rel_end + close.len();
    }
    out
}

fn parse_tag_f64(block: &str, tag: &str) -> Option<f64> {
    extract_tag_inner(block, tag)?
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
}

fn try_apply_foil_name(name: &str, target: &mut AirfoilProfile) {
    let clean = xml_unescape(name).trim().to_string();
    if clean.is_empty() {
        return;
    }
    let upper = clean.to_ascii_uppercase();
    let digits_opt = upper
        .strip_prefix("NACA")
        .map(str::trim)
        .filter(|d| d.len() == 4 && d.chars().all(|c| c.is_ascii_digit()));
    if let Some(code) = digits_opt {
        if let Ok(prof) = AirfoilProfile::from_naca4(code, target.num_points.clamp(40, 200), true) {
            *target = prof;
            return;
        }
    }
    if target.name != clean {
        target.name = clean;
    }
}

/// Imports an XFLR5 plane XML (`explane`) into the project's wing geometry (and tail if present).
pub fn import_xflr5_plane_xml(
    xml: &str,
    p: &mut Project,
    lang: Lang,
) -> Result<Xflr5ImportSummary, String> {
    if !xml.contains("<explane") && !xml.contains("<Plane") && !xml.contains("<wing") {
        return Err(t_lang("competition.err.xflr5_not_explane", lang).to_string());
    }

    let length_scale = extract_tag_inner(xml, "Units")
        .and_then(|u| parse_tag_f64(u, "length_unit_to_meter"))
        .filter(|&s| s > 0.0)
        .unwrap_or(1.0);

    let wings = extract_all_blocks(xml, "wing");
    if wings.is_empty() {
        return Err(t_lang("competition.err.xflr5_no_wing", lang).to_string());
    }

    struct ParsedWing {
        wing_type: String,
        is_fin: bool,
        symmetric: bool,
        pos_x: Option<f64>,
        sections: Vec<(f64, f64, f64, f64, Option<String>)>, // y, chord, x_off, dihedral, foil
    }

    let mut parsed_wings = Vec::new();
    for wb in wings {
        let wing_type = extract_tag_inner(wb, "Type")
            .unwrap_or("")
            .to_ascii_uppercase();
        let is_fin = extract_tag_inner(wb, "isFin").is_some_and(|v| v.eq_ignore_ascii_case("true"));
        let symmetric = extract_tag_inner(wb, "Symetric")
            .map(|v| !v.eq_ignore_ascii_case("false"))
            .unwrap_or(true);
        let pos_x = extract_tag_inner(wb, "Position")
            .and_then(|s| s.split(',').next())
            .and_then(|s| s.trim().parse::<f64>().ok())
            .filter(|v| v.is_finite())
            .map(|v| v * length_scale);

        let sec_blocks = extract_all_blocks(wb, "Section");
        let mut secs = Vec::new();
        for sb in sec_blocks {
            let Some(y) = parse_tag_f64(sb, "y_position") else {
                continue;
            };
            let Some(c) = parse_tag_f64(sb, "Chord") else {
                continue;
            };
            let x_off = parse_tag_f64(sb, "xOffset").unwrap_or(0.0);
            let dihedral = parse_tag_f64(sb, "Dihedral").unwrap_or(0.0);
            let foil = extract_tag_inner(sb, "Left_Side_FoilName")
                .or_else(|| extract_tag_inner(sb, "Right_Side_FoilName"))
                .map(str::to_string);
            if c > 0.0 && y >= 0.0 {
                secs.push((
                    y * length_scale,
                    c * length_scale,
                    x_off * length_scale,
                    dihedral,
                    foil,
                ));
            }
        }
        secs.sort_by(|a, b| a.0.total_cmp(&b.0));
        parsed_wings.push(ParsedWing {
            wing_type,
            is_fin,
            symmetric,
            pos_x,
            sections: secs,
        });
    }

    let main = parsed_wings
        .iter()
        .find(|w| w.wing_type == "MAINWING")
        .or_else(|| {
            parsed_wings
                .iter()
                .find(|w| !w.is_fin && w.wing_type != "ELEVATOR" && w.wing_type != "FIN")
        })
        .ok_or_else(|| t_lang("competition.err.xflr5_no_wing", lang).to_string())?;

    if main.sections.len() < 2 {
        return Err(t_lang("competition.err.xflr5_sections", lang).to_string());
    }

    let (Some(root), Some(tip)) = (main.sections.first(), main.sections.last()) else {
        return Err(t_lang("competition.err.xflr5_sections", lang).to_string());
    };
    let y0 = root.0;
    let y1 = tip.0;
    let half_span = y1 - y0;
    if !half_span.is_finite() || half_span <= 1e-5 {
        return Err(t_lang("competition.err.xflr5_sections", lang).to_string());
    }

    let mut half_area = 0.0_f64;
    for pair in main.sections.windows(2) {
        let dy = pair[1].0 - pair[0].0;
        if dy > 0.0 {
            half_area += 0.5 * (pair[0].1 + pair[1].1) * dy;
        }
    }
    let sym_factor = if main.symmetric { 2.0 } else { 1.0 };
    let b = half_span * sym_factor;
    let s = half_area * sym_factor;
    let c_root = root.1;
    let c_tip = tip.1;
    let taper = (c_tip / c_root).clamp(0.05, 2.0);
    let x0 = root.2;
    let x1 = tip.2;
    let sweep_le_deg = ((x1 - x0) / half_span).atan().to_degrees();

    if !b.is_finite() || !s.is_finite() || b <= 0.0 || s <= 0.0 {
        return Err(t_lang("competition.err.xflr5_sections", lang).to_string());
    }

    p.b = b;
    p.s = s;
    p.taper = taper;
    p.sweep_le_deg = sweep_le_deg;
    if let Some(px) = main.pos_x {
        if px >= 0.0 {
            p.x_root_le = px;
        }
    }

    let foil_name = root.4.clone();
    if let Some(ref fname) = foil_name {
        try_apply_foil_name(fname, &mut p.airfoil);
        if p.airfoil.is_naca && p.airfoil.naca_code.len() == 4 {
            p.tc_w = p.airfoil.max_thickness();
        }
    }

    // Apply tail surfaces if present
    let elev = parsed_wings.iter().find(|w| w.wing_type == "ELEVATOR");
    let fin = parsed_wings
        .iter()
        .find(|w| w.wing_type == "FIN" || w.is_fin);
    let area_of = |secs: &[(f64, f64, f64, f64, Option<String>)], sym: bool| -> f64 {
        let mut a = 0.0_f64;
        for w in secs.windows(2) {
            let dy = (w[1].0 - w[0].0).max(0.0);
            a += 0.5 * (w[0].1 + w[1].1) * dy;
        }
        if sym { a * 2.0 } else { a }
    };
    if let Some(e) = elev {
        if e.sections.len() >= 2 {
            let a_e = area_of(&e.sections, e.symmetric);
            let dih = e.sections[0].3;
            if dih.abs() > 10.0 && fin.is_none() {
                p.tail_kind = TailKind::VTail;
                p.s_vtail = a_e;
                p.gamma_v_deg = dih.abs().clamp(15.0, 60.0);
                if let Some(ref f) = e.sections[0].4 {
                    try_apply_foil_name(f, &mut p.tail_airfoil_v);
                }
            } else {
                p.s_h = a_e;
                if let Some(ref f) = e.sections[0].4 {
                    try_apply_foil_name(f, &mut p.tail_airfoil_h);
                }
            }
            p.c_tail = e.sections[0].1;
        }
    }
    if let Some(f) = fin {
        if f.sections.len() >= 2 {
            p.tail_kind = TailKind::Conventional;
            p.s_v = area_of(&f.sections, f.symmetric);
            if let Some(ref fnm) = f.sections[0].4 {
                try_apply_foil_name(fnm, &mut p.tail_airfoil_v);
            }
        }
    }

    Ok(Xflr5ImportSummary {
        wingspan_m: b,
        wing_area_m2: s,
        taper,
        sweep_le_deg,
        airfoil_name: foil_name.map(|s| xml_unescape(&s)),
        sections_count: main.sections.len(),
    })
}

fn avl_airfoil_directive(profile: &AirfoilProfile) -> String {
    if profile.is_naca && profile.naca_code.len() == 4 {
        format!("NACA\n{}", profile.naca_code)
    } else {
        let clean: String = profile
            .name
            .trim()
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        let file = if clean.is_empty() {
            "airfoil.dat".to_string()
        } else {
            format!("{clean}.dat")
        };
        format!("AFILE\n{file}")
    }
}

/// AVL `CONTROL` declarations of one control surface kind: `(name, sign of the duplicated
/// (mirrored) half)`. Ailerons deflect antisymmetrically (`SgnDup = -1`), elevators, flaps and
/// rudders symmetrically; an elevon is both an elevator and an aileron, a ruddervator both an
/// elevator and a rudder (AVL adds several CONTROL lines on the same section; see the AVL user
/// guide, M. Drela and H. Youngren, *AVL 3.36 User Primer*, "CONTROL" keyword).
fn avl_controls(kind: ControlSurfaceKind) -> &'static [(&'static str, f64)] {
    match kind {
        ControlSurfaceKind::Aileron => &[("aileron", -1.0)],
        ControlSurfaceKind::Elevator => &[("elevator", 1.0)],
        ControlSurfaceKind::Rudder => &[("rudder", 1.0)],
        ControlSurfaceKind::Flap => &[("flap", 1.0)],
        ControlSurfaceKind::Elevon => &[("elevator", 1.0), ("aileron", -1.0)],
        ControlSurfaceKind::Ruddervator => &[("elevator", 1.0), ("rudder", -1.0)],
    }
}

/// Control surfaces that sit on a lifting surface, as `(span_start, span_end, chord_frac,
/// kind)` on the fraction of that surface's half span (YDUPLICATE surfaces) or full height
/// (the fin). For mirrored surfaces the right-hand spec is used (AVL mirrors it; the default
/// left and right specs are identical).
fn avl_surface_controls(
    specs: &[ControlSurfaceSpec],
    kinds: &[ControlSurfaceKind],
    mirrored: bool,
) -> Vec<(f64, f64, f64, ControlSurfaceKind)> {
    let mut v: Vec<(f64, f64, f64, ControlSurfaceKind)> = Vec::new();
    for s in specs
        .iter()
        .filter(|s| kinds.contains(&s.kind) && s.validate().is_ok())
    {
        let keep = if mirrored {
            s.side == ControlSurfaceSide::Right
                || (s.side == ControlSurfaceSide::Left
                    && !specs
                        .iter()
                        .any(|o| o.kind == s.kind && o.side == ControlSurfaceSide::Right))
                || s.side == ControlSurfaceSide::Center
        } else {
            true
        };
        if keep {
            v.push((s.span_start, s.span_end, s.chord_frac, s.kind));
        }
    }
    v
}

/// Writes the SECTION blocks of a straight-tapered surface from `root` to `tip` (each
/// `(x_le, y, z, chord)`), with extra sections at the ends of every control surface and the
/// matching `CONTROL` lines (hinge at `1 - chord_frac` of the local chord, hinge axis along
/// the hinge line, deflection gain 1 deg per deg).
fn avl_sections(
    out: &mut String,
    root: (f64, f64, f64, f64),
    tip: (f64, f64, f64, f64),
    foil: &str,
    controls: &[(f64, f64, f64, ControlSurfaceKind)],
) {
    let mut stations = vec![0.0, 1.0];
    for &(a, b, ..) in controls {
        stations.push(a);
        stations.push(b);
    }
    stations.sort_by(|a, b| a.total_cmp(b));
    stations.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let lerp = |a: f64, b: f64, f: f64| a + (b - a) * f;
    for f in stations {
        let (x, y, z, c) = (
            lerp(root.0, tip.0, f),
            lerp(root.1, tip.1, f),
            lerp(root.2, tip.2, f),
            lerp(root.3, tip.3, f),
        );
        let _ = writeln!(out, "SECTION");
        let _ = writeln!(out, "{x:.6} {y:.6} {z:.6} {c:.6} 0.0");
        let _ = writeln!(out, "{foil}");
        for &(a, b, cf, kind) in controls {
            if f >= a - 1e-9 && f <= b + 1e-9 {
                for &(name, sgn) in avl_controls(kind) {
                    let _ = writeln!(out, "CONTROL");
                    let _ = writeln!(out, "#Cname   Cgain  Xhinge  HingeVec     SgnDup");
                    let _ = writeln!(out, "{name}  1.0  {:.4}  0.0 0.0 0.0  {sgn:.1}", 1.0 - cf);
                }
            }
        }
    }
}

/// Exports the design as an Athena Vortex Lattice (`.avl`) geometry file.
pub fn export_avl(p: &Project, m: &Model, lang: Lang) -> Result<String, String> {
    if !p.drone_type.has_wing() {
        return Err(t_lang("competition.err.not_winged", lang).to_string());
    }
    if !p.b.is_finite() || p.b <= 0.0 || !p.s.is_finite() || p.s <= 0.0 || p.taper <= 0.0 {
        return Err(t_lang("competition.err.invalid_wing", lang).to_string());
    }

    let name = if p.name.trim().is_empty() {
        "WerSeuS UAV"
    } else {
        p.name.trim()
    };
    let mach = if m.inputs_ok && m.aero.mach.is_finite() {
        m.aero.mach
    } else {
        0.05
    };
    let cd0 = if m.inputs_ok && m.aero.cd0.is_finite() {
        m.aero.cd0
    } else {
        0.025
    };
    let mtow = if m.inputs_ok && m.weight.m_mtow.is_finite() {
        m.weight.m_mtow
    } else {
        1.0
    };
    let x_wing = if p.x_root_le.is_finite() {
        p.x_root_le
    } else {
        0.0
    };
    let x_ref = if m.inputs_ok && m.stab.cg_nose.x.is_finite() {
        m.stab.cg_nose.x
    } else {
        x_wing + m.wing.x_le_mac + 0.25 * m.wing.mac
    };
    let half_b = 0.5 * p.b;
    let c_r = m.wing.c_r;
    let c_t = m.wing.c_t;
    let x_tip = x_wing + half_b * p.sweep_le_deg.to_radians().tan();
    let wing_foil_dir = avl_airfoil_directive(&p.airfoil);

    let mut out = String::new();
    let _ = writeln!(out, "{name}");
    let _ = writeln!(
        out,
        "# Exported from WerSeuS UAV Calc | MTOW = {mtow:.4} kg"
    );
    let _ = writeln!(out, "# Mach");
    let _ = writeln!(out, "{mach:.4}");
    let _ = writeln!(out, "# IYsym   IZsym   Zsym");
    let _ = writeln!(out, "0       0       0.0");
    let _ = writeln!(out, "# Sref    Cref    Bref");
    let _ = writeln!(out, "{:.6} {:.6} {:.6}", p.s, m.wing.mac, p.b);
    let _ = writeln!(out, "# Xref    Yref    Zref");
    let _ = writeln!(out, "{x_ref:.6} 0.0     0.0");
    let _ = writeln!(out, "# CDp");
    let _ = writeln!(out, "{cd0:.6}");
    let _ = writeln!(out);

    let _ = writeln!(out, "SURFACE");
    let _ = writeln!(out, "Main Wing");
    let _ = writeln!(out, "# Nchordwise  Cspace   Nspanwise  Sspace");
    let _ = writeln!(out, "12            1.0      24         1.0");
    let _ = writeln!(out, "YDUPLICATE");
    let _ = writeln!(out, "0.0");
    let _ = writeln!(out, "ANGLE");
    let _ = writeln!(out, "0.0");
    let _ = writeln!(out, "# Xle    Yle    Zle     Chord   Ainc");
    let surfaces = p.effective_control_surfaces();
    use ControlSurfaceKind as K;
    avl_sections(
        &mut out,
        (x_wing, 0.0, 0.0, c_r),
        (x_tip, half_b, 0.0, c_t),
        &wing_foil_dir,
        &avl_surface_controls(&surfaces, &[K::Aileron, K::Flap, K::Elevon], true),
    );

    let c_tail = if p.c_tail.is_finite() && p.c_tail > 0.01 {
        p.c_tail
    } else {
        0.10
    };
    match p.tail_kind {
        TailKind::Conventional => {
            if p.s_h.is_finite() && p.s_h > 0.0 {
                let half_bh = 0.5 * (p.s_h / c_tail);
                let x_h = x_wing + m.wing.x_le_mac + p.l_h - 0.25 * c_tail;
                let h_foil = avl_airfoil_directive(&p.tail_airfoil_h);
                let _ = writeln!(out);
                let _ = writeln!(out, "SURFACE");
                let _ = writeln!(out, "Horizontal Stabilizer");
                let _ = writeln!(out, "8 1.0 12 1.0");
                let _ = writeln!(out, "YDUPLICATE");
                let _ = writeln!(out, "0.0");
                avl_sections(
                    &mut out,
                    (x_h, 0.0, 0.0, c_tail),
                    (x_h, half_bh, 0.0, c_tail),
                    &h_foil,
                    &avl_surface_controls(&surfaces, &[K::Elevator], true),
                );
            }
            if p.s_v.is_finite() && p.s_v > 0.0 {
                let b_v = p.s_v / c_tail;
                let x_v = x_wing + m.wing.x_le_mac + p.l_v - 0.25 * c_tail;
                let v_foil = avl_airfoil_directive(&p.tail_airfoil_v);
                let _ = writeln!(out);
                let _ = writeln!(out, "SURFACE");
                let _ = writeln!(out, "Vertical Fin");
                let _ = writeln!(out, "8 1.0 10 1.0");
                avl_sections(
                    &mut out,
                    (x_v, 0.0, 0.0, c_tail),
                    (x_v, 0.0, b_v, c_tail),
                    &v_foil,
                    &avl_surface_controls(&surfaces, &[K::Rudder], false),
                );
            }
        }
        TailKind::VTail => {
            if p.s_vtail.is_finite() && p.s_vtail > 0.0 {
                let half_panel = 0.5 * (p.s_vtail / c_tail);
                let rad = p.gamma_v_deg.to_radians();
                let y_tip = half_panel * rad.cos();
                let z_tip = half_panel * rad.sin();
                let x_v = x_wing + m.wing.x_le_mac + p.l_h - 0.25 * c_tail;
                let v_foil = avl_airfoil_directive(&p.tail_airfoil_v);
                let _ = writeln!(out);
                let _ = writeln!(out, "SURFACE");
                let _ = writeln!(out, "V-Tail");
                let _ = writeln!(out, "8 1.0 12 1.0");
                let _ = writeln!(out, "YDUPLICATE");
                let _ = writeln!(out, "0.0");
                avl_sections(
                    &mut out,
                    (x_v, 0.0, 0.0, c_tail),
                    (x_v, y_tip, z_tip, c_tail),
                    &v_foil,
                    &avl_surface_controls(&surfaces, &[K::Ruddervator], true),
                );
            }
        }
        TailKind::FlyingWing => {}
    }

    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};
    use crate::project::DroneType;

    #[test]
    fn selig_and_lednicer_dat_roundtrip_and_errors() {
        let prof = AirfoilProfile::from_naca4("2412", 60, true).unwrap();

        let selig_txt = export_airfoil_dat(&prof, AirfoilDatFormat::Selig, Lang::En).unwrap();
        let parsed_selig = parse_airfoil_dat(&selig_txt, Lang::En).unwrap();
        assert_eq!(parsed_selig.name, "NACA 2412");
        assert!((parsed_selig.max_thickness() - 0.12).abs() < 0.005);
        assert!((parsed_selig.max_camber() - 0.02).abs() < 0.005);

        let led_txt = export_airfoil_dat(&prof, AirfoilDatFormat::Lednicer, Lang::En).unwrap();
        let parsed_led = parse_airfoil_dat(&led_txt, Lang::En).unwrap();
        assert_eq!(parsed_led.name, "NACA 2412");
        assert!((parsed_led.max_thickness() - 0.12).abs() < 0.005);
        assert!((parsed_led.max_camber() - 0.02).abs() < 0.005);

        // Sample Lednicer file with float counts ("6.000000 6.000000")
        let sample_lednicer = "\
CLARK Y LEDNICER
  6.000000   6.000000

  0.000000   0.000000
  0.100000   0.054500
  0.300000   0.091500
  0.500000   0.087000
  0.750000   0.052000
  1.000000   0.000000

  0.000000   0.000000
  0.100000  -0.019000
  0.300000  -0.026000
  0.500000  -0.022000
  0.750000  -0.012000
  1.000000   0.000000
";
        let clark = parse_airfoil_dat(sample_lednicer, Lang::Tr).unwrap();
        assert_eq!(clark.name, "CLARK Y LEDNICER");
        assert_eq!(clark.points.len(), 11);
        assert!((clark.max_thickness() - 0.117).abs() < 0.006);

        // Bad files must return Err cleanly without panicking
        assert!(parse_airfoil_dat("", Lang::En).is_err());
        assert!(parse_airfoil_dat("JUST A HEADER\n1.0 0.0\n0.5 0.1\n", Lang::Tr).is_err());
        assert!(
            parse_airfoil_dat(
                "DEGENERATE\n0 0\n0 1\n0 2\n0 3\n0 4\n0 5\n0 6\n0 7\n0 8\n0 9\n",
                Lang::En
            )
            .is_err()
        );
    }

    #[test]
    fn xflr5_plane_xml_roundtrip_preserves_wing_and_tail_geometry() {
        let lib = Library::embedded();
        let orig = Project::default();
        let m = evaluate(&orig, &lib);

        let xml = export_xflr5_plane_xml(&orig, &m, Lang::En).unwrap();
        assert!(xml.contains("<explane"));
        assert!(xml.contains("<Type>MAINWING</Type>"));
        assert!(xml.contains("<Type>ELEVATOR</Type>"));
        assert!(xml.contains("<Type>FIN</Type>"));

        let mut imported = Project::default();
        imported.b = 0.9;
        imported.s = 0.15;
        imported.taper = 0.9;
        imported.sweep_le_deg = 0.0;
        let summary = import_xflr5_plane_xml(&xml, &mut imported, Lang::En).unwrap();

        assert!((imported.b - orig.b).abs() < 1e-4);
        assert!((imported.s - orig.s).abs() < 1e-4);
        assert!((imported.taper - orig.taper).abs() < 1e-4);
        assert!((imported.sweep_le_deg - orig.sweep_le_deg).abs() < 1e-3);
        assert!((imported.s_h - orig.s_h).abs() < 1e-4);
        assert!((imported.s_v - orig.s_v).abs() < 1e-4);
        assert_eq!(summary.sections_count, 2);

        // Multi-section XFLR5 sample (e.g. mm units)
        let sample_mm = r#"<explane version="1.0">
            <Units><length_unit_to_meter>0.001</length_unit_to_meter></Units>
            <Plane>
                <wing>
                    <Type>MAINWING</Type>
                    <Symetric>true</Symetric>
                    <Sections>
                        <Section><y_position>0</y_position><Chord>250</Chord><xOffset>0</xOffset><Left_Side_FoilName>NACA 4412</Left_Side_FoilName></Section>
                        <Section><y_position>500</y_position><Chord>250</Chord><xOffset>0</xOffset></Section>
                        <Section><y_position>800</y_position><Chord>150</Chord><xOffset>60</xOffset></Section>
                    </Sections>
                </wing>
            </Plane>
        </explane>"#;
        let mut p2 = Project::default();
        import_xflr5_plane_xml(sample_mm, &mut p2, Lang::En).unwrap();
        assert!((p2.b - 1.6).abs() < 1e-6);
        assert!((p2.s - 0.37).abs() < 1e-6);
        assert_eq!(p2.airfoil.naca_code, "4412");

        // Bad XML returns Err cleanly
        assert!(import_xflr5_plane_xml("<not_xflr5/>", &mut p2, Lang::Tr).is_err());
        assert!(
            import_xflr5_plane_xml("<explane><Plane></Plane></explane>", &mut p2, Lang::En)
                .is_err()
        );
    }

    #[test]
    fn avl_export_contains_reference_values_surfaces_and_airfoils() {
        let lib = Library::embedded();
        let p = Project::default();
        let m = evaluate(&p, &lib);

        let avl = export_avl(&p, &m, Lang::En).unwrap();
        assert!(avl.contains("# Sref    Cref    Bref"));
        assert!(avl.contains("# Xref    Yref    Zref"));
        assert!(avl.contains("SURFACE\nMain Wing"));
        assert!(avl.contains("NACA\n2412"));
        assert!(avl.contains("SURFACE\nHorizontal Stabilizer"));
        assert!(avl.contains("SURFACE\nVertical Fin"));

        let mut mr = Project::default();
        mr.set_drone_type(DroneType::Multirotor);
        let mm = evaluate(&mr, &lib);
        assert!(export_avl(&mr, &mm, Lang::En).is_err());
        assert!(export_xflr5_plane_xml(&mr, &mm, Lang::Tr).is_err());
    }

    /// `(surface name, [(y, z, chord, [(control, xhinge, sgn)])])` from an AVL file.
    #[allow(clippy::type_complexity)]
    fn avl_sections_of(avl: &str) -> Vec<(String, Vec<(f64, f64, f64, Vec<(String, f64, f64)>)>)> {
        let lines: Vec<&str> = avl.lines().filter(|l| !l.starts_with('#')).collect();
        let mut out: Vec<(String, Vec<(f64, f64, f64, Vec<(String, f64, f64)>)>)> = Vec::new();
        let mut i = 0;
        while i < lines.len() {
            match lines[i].trim() {
                "SURFACE" => {
                    out.push((lines[i + 1].trim().to_string(), Vec::new()));
                    i += 2;
                }
                "SECTION" => {
                    let v: Vec<f64> = lines[i + 1]
                        .split_whitespace()
                        .map(|x| x.parse().unwrap())
                        .collect();
                    out.last_mut()
                        .unwrap()
                        .1
                        .push((v[1], v[2], v[3], Vec::new()));
                    i += 2;
                }
                "CONTROL" => {
                    let f: Vec<&str> = lines[i + 1].split_whitespace().collect();
                    assert_eq!(f.len(), 7, "CONTROL line: {}", lines[i + 1]);
                    let sec = out
                        .last_mut()
                        .unwrap()
                        .1
                        .last_mut()
                        .expect("CONTROL after SECTION");
                    sec.3.push((
                        f[0].to_string(),
                        f[2].parse().unwrap(),
                        f[6].parse().unwrap(),
                    ));
                    i += 2;
                }
                _ => i += 1,
            }
        }
        out
    }

    #[test]
    fn avl_export_writes_control_blocks_from_the_control_surfaces() {
        let lib = Library::embedded();
        let p = crate::project::load_example("fixed_wing_2kg_1600mm.json").unwrap();
        let m = evaluate(&p, &lib);
        let avl = export_avl(&p, &m, Lang::En).unwrap();
        let surf = avl_sections_of(&avl);
        let wing = &surf.iter().find(|s| s.0 == "Main Wing").unwrap().1;
        let cs = p.effective_control_surfaces();
        let ail = cs
            .iter()
            .find(|s| s.kind == ControlSurfaceKind::Aileron && s.side == ControlSurfaceSide::Right)
            .unwrap();
        // Root, aileron start, aileron end, tip.
        let half_b = 0.5 * p.b;
        let ys: Vec<f64> = wing.iter().map(|s| s.0).collect();
        let expect = [0.0, ail.span_start * half_b, ail.span_end * half_b, half_b];
        assert_eq!(ys.len(), 4, "{ys:?}");
        for (a, b) in ys.iter().zip(expect) {
            assert!((a - b).abs() < 1e-5, "{ys:?}");
        }
        // The chord stays on the straight taper.
        let c_mid = m.wing.c_r + (m.wing.c_t - m.wing.c_r) * ail.span_start;
        assert!((wing[1].2 - c_mid).abs() < 1e-5);
        // Aileron only on the two sections that bound it, antisymmetric, hinge at 1 - cf.
        for (k, sec) in wing.iter().enumerate() {
            let has = sec.3.iter().any(|c| c.0 == "aileron");
            assert_eq!(has, k == 1 || k == 2, "section {k}");
            for c in &sec.3 {
                assert_eq!(c.2, -1.0);
                assert!((c.1 - (1.0 - ail.chord_frac)).abs() < 1e-4);
            }
        }
        let tail = &surf
            .iter()
            .find(|s| s.0 == "Horizontal Stabilizer")
            .unwrap()
            .1;
        assert!(
            tail.iter()
                .any(|s| s.3.iter().any(|c| c.0 == "elevator" && c.2 == 1.0))
        );
        let fin = &surf.iter().find(|s| s.0 == "Vertical Fin").unwrap().1;
        assert!(fin.iter().any(|s| s.3.iter().any(|c| c.0 == "rudder")));

        // Flying wing: elevons are both elevator (symmetric) and aileron (antisymmetric).
        let fw = crate::project::load_example("flying_wing_1200mm.json").unwrap();
        let avl = export_avl(&fw, &evaluate(&fw, &lib), Lang::En).unwrap();
        let wing = &avl_sections_of(&avl)[0].1;
        let names: Vec<&(String, f64, f64)> = wing.iter().flat_map(|s| s.3.iter()).collect();
        assert!(names.iter().any(|c| c.0 == "elevator" && c.2 == 1.0));
        assert!(names.iter().any(|c| c.0 == "aileron" && c.2 == -1.0));

        // V-tail: ruddervators are elevator and (antisymmetric) rudder.
        let mut vt = Project::default();
        vt.set_drone_type(DroneType::FixedWingVTail);
        vt.tail_kind = TailKind::VTail;
        let avl = export_avl(&vt, &evaluate(&vt, &lib), Lang::En).unwrap();
        let v = &avl_sections_of(&avl)
            .into_iter()
            .find(|s| s.0 == "V-Tail")
            .unwrap()
            .1;
        let c: Vec<&(String, f64, f64)> = v.iter().flat_map(|s| s.3.iter()).collect();
        assert!(c.iter().any(|c| c.0 == "elevator" && c.2 == 1.0));
        assert!(c.iter().any(|c| c.0 == "rudder" && c.2 == -1.0));

        // A user-defined flap shows up as a symmetric "flap" control.
        let mut pf = p.clone();
        pf.control_surfaces = p.effective_control_surfaces();
        for side in [ControlSurfaceSide::Left, ControlSurfaceSide::Right] {
            pf.control_surfaces.push(ControlSurfaceSpec {
                kind: ControlSurfaceKind::Flap,
                side,
                chord_frac: 0.3,
                span_start: 0.1,
                span_end: 0.45,
                hinge_bevel_deg: 45.0,
                max_deflection_deg: 30.0,
            });
        }
        let avl = export_avl(&pf, &evaluate(&pf, &lib), Lang::En).unwrap();
        let wing = &avl_sections_of(&avl)[0].1;
        assert_eq!(wing.len(), 6);
        assert!(
            wing.iter()
                .any(|s| s.3.iter().any(|c| c.0 == "flap" && c.2 == 1.0))
        );
    }

    #[test]
    fn fixture_files_parse_in_both_dat_formats_and_agree() {
        let selig =
            parse_airfoil_dat(include_str!("../../tests/data/sample_selig.dat"), Lang::En).unwrap();
        let led = parse_airfoil_dat(
            include_str!("../../tests/data/sample_lednicer.dat"),
            Lang::Tr,
        )
        .unwrap();
        assert_eq!(selig.name, "SAMPLE SELIG 12");
        assert_eq!(led.name, "SAMPLE LEDNICER 12");
        assert_eq!(selig.points.len(), 13);
        // Lednicer shares the leading-edge point between surfaces, so it collapses to one.
        assert_eq!(led.points.len(), 13);
        for (a, b) in selig.points.iter().zip(led.points.iter()) {
            assert!((a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9);
        }
        assert!((selig.max_thickness() - led.max_thickness()).abs() < 1e-9);
    }

    #[test]
    fn dat_export_then_import_preserves_points_for_both_formats() {
        let src =
            parse_airfoil_dat(include_str!("../../tests/data/sample_selig.dat"), Lang::En).unwrap();
        for fmt in AirfoilDatFormat::ALL {
            let txt = export_airfoil_dat(&src, fmt, Lang::En).unwrap();
            let back = parse_airfoil_dat(&txt, Lang::En).unwrap();
            assert_eq!(back.name, src.name);
            assert_eq!(back.points.len(), src.points.len(), "{fmt:?}");
            for (a, b) in src.points.iter().zip(back.points.iter()) {
                assert!(
                    (a[0] - b[0]).abs() < 1e-5 && (a[1] - b[1]).abs() < 1e-5,
                    "{fmt:?}: {a:?} vs {b:?}"
                );
            }
        }
    }

    #[test]
    fn lednicer_count_mismatch_is_an_error_not_a_distorted_profile() {
        let bad = include_str!("../../tests/data/sample_lednicer.dat")
            .replace("7.       7.", "7.       9.");
        let err = parse_airfoil_dat(&bad, Lang::En).unwrap_err();
        assert!(!err.is_empty());
    }

    #[test]
    fn malformed_inputs_return_errors_without_panicking() {
        let dat_cases = [
            "",
            "\u{feff}",
            "name only",
            "ŞÇĞÜİÖ başlık\n0,0\n1,1\n",
            "X\nNaN NaN\ninf 0\n1e999 0\n0 0\n1 0\n0.5 0.1\n",
            "<?xml version=\"1.0\"?><explane></explane>",
            "1 2 3\n4 5 6\n7 8 9\n",
        ];
        for c in dat_cases {
            assert!(parse_airfoil_dat(c, Lang::En).is_err(), "accepted: {c:?}");
        }

        let xml_cases = [
            "",
            "<explane",
            "<explane><wing",
            "<explane><wing>",
            "<explane><wing><Sections><Section><y_position>0",
            "<explane><wing><Type>MAINWING</Type><Sections>\
             <Section><y_position>0</y_position><Chord>0.2</Chord></Section>\
             </Sections></wing></explane>",
            "<explane><wing><Sections>\
             <Section><y_position>abc</y_position><Chord>-1</Chord></Section>\
             <Section><y_position>NaN</y_position><Chord>0.2</Chord></Section>\
             </Sections></wing></explane>",
            "<explane><wingspan>1</wingspan><wingé>ü</wingé></explane>",
            "<explane><Units><length_unit_to_meter>-5</length_unit_to_meter></Units>\
             <wing><Sections>\
             <Section><y_position>0</y_position><Chord>0.2</Chord></Section>\
             <Section><y_position>0</y_position><Chord>0.2</Chord></Section>\
             </Sections></wing></explane>",
        ];
        for c in xml_cases {
            let mut p = Project::default();
            let before = p.clone();
            assert!(
                import_xflr5_plane_xml(c, &mut p, Lang::Tr).is_err(),
                "accepted: {c:?}"
            );
            assert_eq!(p.b, before.b, "project modified on failed import");
            assert_eq!(p.s, before.s, "project modified on failed import");
        }
    }

    #[test]
    fn xflr5_fixture_imports_multi_section_wing_and_tail() {
        let mut p = Project::default();
        let sum = import_xflr5_plane_xml(
            include_str!("../../tests/data/sample_plane_xflr5.xml"),
            &mut p,
            Lang::En,
        )
        .unwrap();
        assert_eq!(sum.sections_count, 3);
        assert!((p.b - 1.8).abs() < 1e-9);
        assert!((p.s - 0.504).abs() < 1e-9);
        assert!((p.taper - 0.6).abs() < 1e-9);
        assert!((p.sweep_le_deg - (0.06_f64 / 0.9).atan().to_degrees()).abs() < 1e-9);
        assert!((p.x_root_le - 0.2).abs() < 1e-9);
        assert_eq!(p.airfoil.naca_code, "2412");
        assert_eq!(p.tail_kind, TailKind::Conventional);
        assert!((p.s_h - 0.09).abs() < 1e-9);
        assert!((p.s_v - 0.03).abs() < 1e-9);
        assert!((p.c_tail - 0.15).abs() < 1e-9);
        assert_eq!(p.tail_airfoil_h.naca_code, "0009");
    }

    #[test]
    fn xflr5_vtail_roundtrip_keeps_area_and_dihedral() {
        let lib = Library::embedded();
        let mut orig = Project::default();
        orig.set_drone_type(DroneType::FixedWingVTail);
        orig.tail_kind = TailKind::VTail;
        let m = evaluate(&orig, &lib);
        let xml = export_xflr5_plane_xml(&orig, &m, Lang::En).unwrap();
        assert!(!xml.contains("<Type>FIN</Type>"));

        let mut back = Project::default();
        import_xflr5_plane_xml(&xml, &mut back, Lang::En).unwrap();
        assert_eq!(back.tail_kind, TailKind::VTail);
        assert!((back.s_vtail - orig.s_vtail).abs() < 1e-4);
        assert!((back.gamma_v_deg - orig.gamma_v_deg).abs() < 1e-3);
        assert!((back.b - orig.b).abs() < 1e-4);
        assert!((back.s - orig.s).abs() < 1e-4);
    }

    #[test]
    fn avl_header_follows_the_avl_order_and_reference_values_match_the_project() {
        let lib = Library::embedded();
        let p = Project::default();
        let m = evaluate(&p, &lib);
        let avl = export_avl(&p, &m, Lang::En).unwrap();
        // AVL reads header values positionally; comment lines start with '#'.
        let data: Vec<&str> = avl
            .lines()
            .map(str::trim)
            .filter(|l| !l.is_empty() && !l.starts_with('#'))
            .collect();
        let nums = |l: &str| -> Vec<f64> {
            l.split_whitespace()
                .map(|t| t.parse::<f64>().unwrap())
                .collect()
        };
        assert_eq!(nums(data[1]).len(), 1, "Mach");
        assert_eq!(nums(data[2]).len(), 3, "iYsym iZsym Zsym");
        let refs = nums(data[3]);
        assert!((refs[0] - p.s).abs() < 1e-5, "Sref");
        assert!((refs[1] - m.wing.mac).abs() < 1e-5, "Cref");
        assert!((refs[2] - p.b).abs() < 1e-5, "Bref");
        assert_eq!(nums(data[4]).len(), 3, "Xref Yref Zref");
        assert_eq!(data[6], "SURFACE");
        // Tip section of the main wing (its last section; control-surface ends add sections
        // in between) sits at half span.
        let wing = &avl_sections_of(&avl)[0].1;
        let tip = wing.last().unwrap();
        assert!((tip.0 - 0.5 * p.b).abs() < 1e-5);
        assert!((tip.2 - m.wing.c_t).abs() < 1e-5);
    }
}
