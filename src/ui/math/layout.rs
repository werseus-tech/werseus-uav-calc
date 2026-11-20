// SPDX-License-Identifier: AGPL-3.0-or-later
//! Box layout for parsed formulas.
//!
//! Every node becomes a box with a width, an ascent above and a descent below its baseline.
//! Coordinates inside a box are relative to its left end on the baseline, y pointing down.
//! Proportions follow common textbook typesetting (script size 70 %, fraction bar on the math
//! axis, operator spacing in em).

use super::MathStyle;
use crate::formulas::markup::{AtomKind, Node, Row, RowKind};
use egui::epaint::text::{FontsView, LayoutJob, TextFormat};
use egui::{Color32, FontFamily, FontId, Galley, Painter, Pos2, Shape, Stroke, Vec2, vec2};
use std::sync::Arc;

/// Script size relative to its base.
const SCRIPT_SCALE: f32 = 0.7;
/// Size reduction for fractions nested inside fractions.
const NESTED_FRAC_SCALE: f32 = 0.85;
/// Smallest font size used for scripts, in points.
const MIN_SIZE: f32 = 6.5;
/// Height of the math axis (fraction bar, middle of `−`) above the baseline, in em.
const AXIS: f32 = 0.27;
/// Ascent and descent used for text when stacking, in em.
const TEXT_ASC: f32 = 0.76;
const TEXT_DESC: f32 = 0.22;
/// Operator spacing in em.
const THIN: f32 = 0.17;
const MEDIUM: f32 = 0.22;
const THICK: f32 = 0.28;

enum Item {
    Text {
        /// Top-left corner of the galley.
        off: Vec2,
        galley: Arc<Galley>,
        color: Color32,
    },
    Path {
        pts: Vec<Vec2>,
        width: f32,
        color: Color32,
    },
}

#[derive(Default)]
struct BoxL {
    w: f32,
    asc: f32,
    desc: f32,
    items: Vec<Item>,
}

impl BoxL {
    fn space(w: f32) -> Self {
        Self {
            w,
            ..Default::default()
        }
    }

    /// Places `other` with its origin at (`dx`, `dy`) relative to this box's origin.
    fn put(&mut self, other: BoxL, dx: f32, dy: f32) {
        let d = vec2(dx, dy);
        for it in other.items {
            self.items.push(match it {
                Item::Text { off, galley, color } => Item::Text {
                    off: off + d,
                    galley,
                    color,
                },
                Item::Path { pts, width, color } => Item::Path {
                    pts: pts.into_iter().map(|p| p + d).collect(),
                    width,
                    color,
                },
            });
        }
    }
}

/// A laid-out formula ready to paint.
pub struct MathBox {
    inner: BoxL,
}

impl MathBox {
    pub fn width(&self) -> f32 {
        self.inner.w.max(0.0)
    }

    pub fn height(&self) -> f32 {
        (self.inner.asc + self.inner.desc).max(0.0)
    }

    pub fn is_finite(&self) -> bool {
        let b = &self.inner;
        [b.w, b.asc, b.desc].iter().all(|v| v.is_finite())
            && b.items.iter().all(|it| match it {
                Item::Text { off, .. } => off.x.is_finite() && off.y.is_finite(),
                Item::Path { pts, width, .. } => {
                    width.is_finite() && pts.iter().all(|p| p.x.is_finite() && p.y.is_finite())
                }
            })
    }

    /// Paints with the top-left corner at `top_left`.
    pub fn paint(&self, painter: &Painter, top_left: Pos2) {
        let origin = top_left + vec2(0.0, self.inner.asc);
        for it in &self.inner.items {
            match it {
                Item::Text { off, galley, color } => {
                    painter.galley(origin + *off, galley.clone(), *color);
                }
                Item::Path { pts, width, color } => {
                    let pts: Vec<Pos2> = pts.iter().map(|p| origin + *p).collect();
                    painter.add(Shape::line(pts, Stroke::new(*width, *color)));
                }
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Cls {
    Ord,
    Bin,
    Rel,
    Punct,
    Op,
    Open,
    None,
}

struct Lay<'a, 'b> {
    fonts: &'a mut FontsView<'b>,
    color: Color32,
}

#[derive(Clone, Copy)]
struct St {
    size: f32,
    /// Top level of a line (fractions keep full size).
    display: bool,
    /// Inside a script: operator spacing is tightened.
    script: bool,
}

impl St {
    fn script(self) -> St {
        St {
            size: (self.size * SCRIPT_SCALE).max(MIN_SIZE),
            display: false,
            script: true,
        }
    }

    fn frac_part(self) -> St {
        St {
            size: if self.display {
                self.size
            } else {
                (self.size * NESTED_FRAC_SCALE).max(MIN_SIZE)
            },
            display: false,
            script: self.script,
        }
    }

    fn stroke(self) -> f32 {
        (self.size * 0.055).max(1.0)
    }
}

/// Replaces symbols the loaded fonts cannot draw with ASCII look-alikes.
pub(super) fn displayable(fonts: &mut FontsView<'_>, s: &str) -> String {
    let font_id = FontId::proportional(14.0);
    if fonts.has_glyphs(&font_id, s) {
        return s.to_string();
    }
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        let mut buf = [0u8; 4];
        if fonts.has_glyphs(&font_id, c.encode_utf8(&mut buf)) {
            out.push(c);
            continue;
        }
        out.push_str(match c {
            '⇒' => "=>",
            '→' => "->",
            '∓' => "-/+",
            '∝' => "~",
            '…' => "...",
            _ => "?",
        });
    }
    out
}

/// A single lowercase Greek letter, which is set in italics like a variable.
fn is_greek_variable(s: &str) -> bool {
    let mut it = s.chars();
    matches!((it.next(), it.next()), (Some(c), None) if ('\u{03B1}'..='\u{03C9}').contains(&c))
}

/// A one-letter variable (Latin or Greek) that is set in italics.
fn is_italic_variable(s: &str) -> bool {
    (s.chars().count() == 1 && s.chars().all(|c| c.is_ascii_alphabetic())) || is_greek_variable(s)
}

impl Lay<'_, '_> {
    fn text(&mut self, s: &str, size: f32, italics: bool) -> BoxL {
        // The default proportional font draws pi like the Cyrillic "p"; the monospace font has the
        // textbook shapes for Greek letters.
        let greek_family = is_greek_variable(s)
            && self
                .fonts
                .has_glyphs(&FontId::new(14.0, FontFamily::Monospace), s);
        let s = &displayable(self.fonts, s);
        let format = TextFormat {
            font_id: if greek_family {
                FontId::new(size, FontFamily::Monospace)
            } else {
                FontId::proportional(size)
            },
            color: self.color,
            italics,
            ..Default::default()
        };
        let galley = self
            .fonts
            .layout_job(LayoutJob::single_section(s.to_string(), format));
        let baseline = galley
            .rows
            .first()
            .and_then(|r| r.glyphs.first().map(|g| r.pos.y + g.pos.y))
            .unwrap_or(size * 0.8);
        let mut w = galley.size().x;
        if italics {
            // Room for the slanted top of the last glyph.
            w += size * 0.06;
        }
        BoxL {
            w,
            asc: size * TEXT_ASC,
            desc: size * TEXT_DESC,
            items: vec![Item::Text {
                off: vec2(0.0, -baseline),
                galley,
                color: self.color,
            }],
        }
    }

    fn path(&self, pts: Vec<Vec2>, width: f32) -> Item {
        Item::Path {
            pts,
            width,
            color: self.color,
        }
    }

    fn atom(&mut self, kind: AtomKind, s: &str, st: St) -> BoxL {
        match kind {
            AtomKind::Ident => self.text(s, st.size, is_italic_variable(s)),
            AtomKind::Large => {
                let big = st.size * if st.script { 1.0 } else { 1.35 };
                let mut b = self.text(s, big, false);
                // Centre the symbol on the math axis.
                let shift = (TEXT_ASC - TEXT_DESC) * 0.5 * big - AXIS * st.size;
                let mut out = BoxL {
                    w: b.w,
                    asc: b.asc - shift,
                    desc: b.desc + shift,
                    items: Vec::new(),
                };
                let items = std::mem::take(&mut b.items);
                out.put(
                    BoxL {
                        items,
                        ..Default::default()
                    },
                    0.0,
                    shift,
                );
                out
            }
            _ => self.text(s, st.size, false),
        }
    }

    fn class(node: &Node) -> Cls {
        match node {
            Node::Atom(k, _) => match k {
                AtomKind::Bin => Cls::Bin,
                AtomKind::Rel => Cls::Rel,
                AtomKind::Punct => Cls::Punct,
                AtomKind::OpName | AtomKind::Large => Cls::Op,
                AtomKind::Open => Cls::Open,
                _ => Cls::Ord,
            },
            Node::Scripts { base, .. } => Self::class(base),
            Node::Space(_) | Node::Align | Node::NewLine => Cls::None,
            _ => Cls::Ord,
        }
    }

    fn hlist(&mut self, nodes: &[Node], st: St) -> BoxL {
        let mut out = BoxL::default();
        let mut prev = Cls::None;
        let mut first = true;
        for n in nodes {
            let mut cls = Self::class(n);
            // A binary operator with nothing to its left is a sign.
            if cls == Cls::Bin
                && matches!(
                    prev,
                    Cls::None | Cls::Bin | Cls::Rel | Cls::Open | Cls::Punct
                )
                && !matches!(n, Node::Space(_))
            {
                cls = Cls::Ord;
            }
            let em = st.size;
            let gap = if first || cls == Cls::None || prev == Cls::None {
                0.0
            } else if st.script {
                match (prev, cls) {
                    (Cls::Rel, _) | (_, Cls::Rel) => THIN * 0.6 * em,
                    (Cls::Op, Cls::Ord) => THIN * em,
                    _ => 0.0,
                }
            } else {
                match (prev, cls) {
                    (Cls::Bin, _) | (_, Cls::Bin) => MEDIUM * em,
                    (Cls::Rel, _) | (_, Cls::Rel) => THICK * em,
                    (Cls::Punct, _) => THIN * em,
                    (Cls::Op, Cls::Ord | Cls::Open | Cls::Op) => THIN * em,
                    (Cls::Ord, Cls::Op) => THIN * em,
                    _ => 0.0,
                }
            };
            let b = self.node(n, st);
            let x = out.w + gap;
            out.asc = out.asc.max(b.asc);
            out.desc = out.desc.max(b.desc);
            out.w = x + b.w;
            out.put(b, x, 0.0);
            if !matches!(n, Node::Space(_)) {
                first = false;
            }
            if cls != Cls::None {
                prev = cls;
            }
        }
        if nodes.is_empty() {
            out.asc = st.size * TEXT_ASC;
            out.desc = st.size * TEXT_DESC;
        }
        out
    }

    fn node(&mut self, n: &Node, st: St) -> BoxL {
        match n {
            Node::Atom(k, s) => self.atom(*k, s, st),
            Node::Space(em) => BoxL::space(em * st.size),
            Node::Group(g) => self.hlist(g, st),
            Node::Frac(a, b) => self.frac(a, b, st),
            Node::Sqrt(a) => self.sqrt(a, st),
            Node::Scripts { base, sub, sup } => {
                self.scripts(base, sub.as_deref(), sup.as_deref(), st)
            }
            Node::Delim { open, close, body } => self.delim(*open, *close, body, st),
            Node::Align | Node::NewLine => BoxL::default(),
        }
    }

    fn frac(&mut self, a: &[Node], b: &[Node], st: St) -> BoxL {
        let inner = st.frac_part();
        let num = self.hlist(a, inner);
        let den = self.hlist(b, inner);
        let s = st.size;
        let t = st.stroke();
        let gap = s * if st.display { 0.16 } else { 0.12 };
        let pad = s * 0.12;
        let axis = AXIS * s;
        let w = num.w.max(den.w) + 2.0 * pad;
        let num_y = -(axis + t * 0.5 + gap + num.desc);
        let den_y = -axis + t * 0.5 + gap + den.asc;
        let mut out = BoxL {
            w,
            asc: axis + t * 0.5 + gap + num.asc + num.desc,
            desc: den.asc + den.desc + gap + t * 0.5 - axis,
            items: Vec::new(),
        };
        let bar = self.path(vec![vec2(s * 0.05, -axis), vec2(w - s * 0.05, -axis)], t);
        out.items.push(bar);
        let (nx, dx) = ((w - num.w) * 0.5, (w - den.w) * 0.5);
        out.put(num, nx, num_y);
        out.put(den, dx, den_y);
        out
    }

    fn sqrt(&mut self, a: &[Node], st: St) -> BoxL {
        let body = self.hlist(a, st);
        let s = st.size;
        let t = st.stroke();
        let gap = s * 0.12;
        let top = -(body.asc + gap + t * 0.5);
        let bottom = body.desc + gap * 0.5;
        let h = bottom - top;
        // The radical widens a little for tall content.
        let rw = s * 0.5 + (h - s).max(0.0) * 0.12;
        let hook_y = bottom - (s * 0.42).min(h * 0.6);
        let x_end = rw + s * 0.05 + body.w + s * 0.08;
        let mut out = BoxL {
            w: x_end + s * 0.06,
            asc: -top + t * 0.5,
            desc: bottom + t * 0.5,
            items: Vec::new(),
        };
        let p0 = vec2(s * 0.02, hook_y + s * 0.04);
        let p1 = vec2(s * 0.12, hook_y);
        let p2 = vec2(rw * 0.55, bottom);
        let p3 = vec2(rw, top);
        let p4 = vec2(x_end, top);
        out.items.push(self.path(vec![p0, p1, p2, p3, p4], t));
        // Heavier down-stroke, as in printed radicals.
        out.items.push(self.path(vec![p1, p2], t * 1.7));
        out.put(body, rw + s * 0.05, 0.0);
        out
    }

    fn scripts(&mut self, base: &Node, sub: Option<&[Node]>, sup: Option<&[Node]>, st: St) -> BoxL {
        let b = self.node(base, st);
        let s = st.size;
        let ss = st.script();
        let italic_base = matches!(base, Node::Atom(AtomKind::Ident, t) if is_italic_variable(t));
        let sup_box = sup.map(|n| self.hlist(n, ss));
        let sub_box = sub.map(|n| self.hlist(n, ss));
        let mut up = sup_box
            .as_ref()
            .map(|p| (b.asc - s * 0.32).max(s * 0.38).max(p.desc + s * 0.12))
            .unwrap_or(0.0);
        let mut down = sub_box
            .as_ref()
            .map(|q| (b.desc - s * 0.05).max(s * 0.2).max(q.asc - s * 0.42))
            .unwrap_or(0.0);
        if let (Some(p), Some(q)) = (&sup_box, &sub_box) {
            let clearance = (up - p.desc) - (q.asc - down);
            let need = s * 0.1;
            if clearance < need {
                down += need - clearance;
            }
            up = up.max(p.desc + s * 0.1);
        }
        let bw = b.w;
        let mut out = BoxL {
            w: bw,
            asc: b.asc,
            desc: b.desc,
            items: Vec::new(),
        };
        out.put(b, 0.0, 0.0);
        let mut extra: f32 = 0.0;
        if let Some(p) = sup_box {
            let x = bw + s * if italic_base { 0.04 } else { 0.02 };
            out.asc = out.asc.max(up + p.asc);
            out.desc = out.desc.max(p.desc - up);
            extra = extra.max(x - bw + p.w);
            out.put(p, x, -up);
        }
        if let Some(q) = sub_box {
            // Tuck the subscript under a slanted letter.
            let x = bw + s * if italic_base { -0.03 } else { 0.01 };
            out.asc = out.asc.max(q.asc - down);
            out.desc = out.desc.max(down + q.desc);
            extra = extra.max(x - bw + q.w);
            out.put(q, x, down);
        }
        out.w = bw + extra + s * 0.04;
        out
    }

    /// One side of a tall bracket pair drawn as a path of width `dw`, starting at `x0`.
    fn bracket_path(c: char, x0: f32, dw: f32, top: f32, bottom: f32) -> Vec<Vec2> {
        let h = bottom - top;
        match c {
            '(' | ')' => {
                let n = 18;
                (0..=n)
                    .map(|i| {
                        let f = i as f32 / n as f32;
                        let bulge = (std::f32::consts::PI * f).sin();
                        let x = if c == '(' {
                            dw * 0.85 - dw * 0.6 * bulge
                        } else {
                            dw * 0.15 + dw * 0.6 * bulge
                        };
                        vec2(x0 + x, top + f * h)
                    })
                    .collect()
            }
            '[' => vec![
                vec2(x0 + dw * 0.8, top),
                vec2(x0 + dw * 0.3, top),
                vec2(x0 + dw * 0.3, bottom),
                vec2(x0 + dw * 0.8, bottom),
            ],
            ']' => vec![
                vec2(x0 + dw * 0.2, top),
                vec2(x0 + dw * 0.7, top),
                vec2(x0 + dw * 0.7, bottom),
                vec2(x0 + dw * 0.2, bottom),
            ],
            '{' | '}' => {
                let (a, m) = if c == '{' { (0.8, 0.2) } else { (0.2, 0.8) };
                let mid = (top + bottom) * 0.5;
                vec![
                    vec2(x0 + dw * a, top),
                    vec2(x0 + dw * 0.5, top + h * 0.08),
                    vec2(x0 + dw * 0.5, mid - h * 0.06),
                    vec2(x0 + dw * m, mid),
                    vec2(x0 + dw * 0.5, mid + h * 0.06),
                    vec2(x0 + dw * 0.5, bottom - h * 0.08),
                    vec2(x0 + dw * a, bottom),
                ]
            }
            _ => vec![vec2(x0 + dw * 0.5, top), vec2(x0 + dw * 0.5, bottom)],
        }
    }

    fn delim_side(&mut self, out: &mut BoxL, c: char, small: bool, top: f32, bottom: f32, st: St) {
        if c == ' ' {
            return;
        }
        let s = st.size;
        if small {
            let g = self.text(&c.to_string(), s, false);
            let x = out.w;
            out.w += g.w;
            out.put(g, x, 0.0);
            return;
        }
        let h = bottom - top;
        let dw = (s * 0.32 + h * 0.05).min(s * 0.6);
        let t = st.stroke() * 1.1;
        let pts = Self::bracket_path(c, out.w, dw, top, bottom);
        out.items.push(self.path(pts, t));
        out.w += dw;
        out.asc = out.asc.max(-top + t);
        out.desc = out.desc.max(bottom + t);
    }

    fn delim(&mut self, open: char, close: char, body: &[Node], st: St) -> BoxL {
        let inner = self.hlist(body, st);
        let s = st.size;
        let small = inner.asc <= s * (TEXT_ASC + 0.08) && inner.desc <= s * (TEXT_DESC + 0.08);
        let mut out = BoxL {
            w: 0.0,
            asc: inner.asc,
            desc: inner.desc,
            items: Vec::new(),
        };
        let top = -(inner.asc + s * 0.06);
        let bottom = inner.desc + s * 0.06;
        self.delim_side(&mut out, open, small, top, bottom, st);
        let pad = if small { 0.0 } else { s * 0.04 };
        let x = out.w + pad;
        out.w = x + inner.w + pad;
        out.put(inner, x, 0.0);
        self.delim_side(&mut out, close, small, top, bottom, st);
        out
    }
}

/// Lays out display rows: left parts right-aligned on a shared column, right parts (starting
/// with their relation) left-aligned after it.
pub(super) fn rows(fonts: &mut FontsView<'_>, rows: &[Row], style: &MathStyle) -> MathBox {
    let size = if style.size.is_finite() {
        style.size.clamp(MIN_SIZE, 200.0)
    } else {
        14.0
    };
    let st = St {
        size,
        display: true,
        script: false,
    };
    let mut lay = Lay {
        fonts,
        color: style.color,
    };
    let mut laid = Vec::with_capacity(rows.len());
    for r in rows {
        lay.color = match r.kind {
            RowKind::Formula => style.color,
            RowKind::Substitution => style.sub_color,
        };
        let l = (!r.left.is_empty()).then(|| lay.hlist(&r.left, st));
        let rb = lay.hlist(&r.right, st);
        laid.push((l, rb));
    }
    let col = laid
        .iter()
        .filter_map(|(l, _)| l.as_ref().map(|b| b.w))
        .fold(0.0_f32, f32::max);
    let gap = if col > 0.0 { THICK * size } else { 0.0 };
    let line_gap = size * 0.42;
    let mut out = BoxL::default();
    let mut y = 0.0_f32;
    for (i, (l, r)) in laid.into_iter().enumerate() {
        let asc = r.asc.max(l.as_ref().map_or(0.0, |b| b.asc));
        let desc = r.desc.max(l.as_ref().map_or(0.0, |b| b.desc));
        if i == 0 {
            out.asc = asc;
        } else {
            y += line_gap + asc;
        }
        let rw = r.w;
        if let Some(l) = l {
            let x = col - l.w;
            out.put(l, x, y);
        }
        out.put(r, col + gap, y);
        out.w = out.w.max(col + gap + rw);
        y += desc;
    }
    out.desc = y;
    if rows.is_empty() {
        out.asc = 0.0;
        out.desc = 0.0;
    }
    MathBox { inner: out }
}
