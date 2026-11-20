// SPDX-License-Identifier: AGPL-3.0-or-later
//! Layout and headless rendering checks for the formula renderer.

use super::*;
use crate::calc::{Library, Model, evaluate};
use crate::formulas::markup::{self, Node};
use crate::i18n::{Lang, with_lang};
use crate::project::{DroneType, Project};
use crate::ui::theme::{self, ThemeChoice};
use egui::epaint::{ClippedShape, Primitive, Shape};
use egui::{Pos2, Rect, TextureId, vec2};
use std::collections::HashMap;

fn fixtures() -> Vec<(Project, Model)> {
    [DroneType::FixedWingConventional, DroneType::Multirotor]
        .into_iter()
        .map(|dt| {
            let mut p = Project::default();
            p.set_drone_type(dt);
            let m = evaluate(&p, &Library::embedded());
            (p, m)
        })
        .collect()
}

fn ready_ctx(choice: ThemeChoice) -> egui::Context {
    let ctx = egui::Context::default();
    theme::install(&ctx, choice);
    let mut out = ctx.run_ui(egui::RawInput::default(), |_ui| {});
    out.textures_delta.clear();
    ctx
}

fn style(size: f32) -> MathStyle {
    MathStyle {
        size,
        color: theme::DARK.text,
        sub_color: theme::DARK.success,
    }
}

/// Every (formula, substitution) markup pair of the registry for both drone types and languages.
fn all_pairs() -> Vec<(&'static str, &'static str, String)> {
    let mut out = Vec::new();
    for (p, m) in fixtures() {
        for lang in [Lang::Tr, Lang::En] {
            for f in crate::formulas::all() {
                let sub = with_lang(lang, || (f.substitute_markup)(&p, &m));
                out.push((f.id, f.tex, sub));
            }
        }
    }
    out
}

#[test]
fn every_registry_formula_and_substitution_lays_out_with_finite_size() {
    let ctx = ready_ctx(ThemeChoice::Dark);
    for (id, tex, sub) in all_pairs() {
        for size in [7.0, 15.0, 32.0] {
            let rows = markup::equation_rows(tex).unwrap_or_else(|e| panic!("{id}: {e}"));
            let b = layout_rows(&ctx, &rows, &style(size)).expect("finite");
            assert!(b.width() > 0.0 && b.height() > 0.0, "{id}");
            assert!(b.width() < 4000.0 && b.height() < 1000.0, "{id}");
            let rows = markup::derivation(tex, &sub).unwrap_or_else(|e| panic!("{id}: {e}"));
            assert!(rows.len() >= 2, "{id}: derivation has no substitution rows");
            let d = layout_rows(&ctx, &rows, &style(size)).expect("finite");
            assert!(d.height() > b.height(), "{id}: substitution rows missing");
        }
    }
}

#[test]
fn odd_inputs_lay_out_without_panicking() {
    let ctx = ready_ctx(ThemeChoice::Light);
    for src in [
        "",
        "x",
        "{}",
        "^{2}",
        r"\frac{}{}",
        r"\sqrt{}",
        r"\left( \right)",
        r"\left. x \right|",
        r"\left\{ \frac{a}{b} \right\}",
        r"\sum_{i}^{n} x_i",
        r"a \\ \\ b",
        r"x^{y^{z^{w}}}",
        r"\frac{\frac{\frac{1}{2}}{3}}{4}",
        r"\sqrt{\sqrt{\sqrt{\frac{a}{b}}}}",
        "((((((x))))))",
        r"\quad\qquad\,\;\!",
    ] {
        let rows = markup::equation_rows(src).unwrap_or_else(|e| panic!("{src}: {e}"));
        for size in [f32::NAN, -5.0, 0.0, 14.0, 1e9] {
            let b = layout_rows(&ctx, &rows, &style(size)).expect("finite");
            assert!(b.width().is_finite() && b.height().is_finite(), "{src}");
        }
    }
}

#[test]
fn fractions_stack_and_scripts_shift() {
    let ctx = ready_ctx(ThemeChoice::Dark);
    let measure = |src: &str| {
        let rows = markup::equation_rows(src).unwrap();
        let b = layout_rows(&ctx, &rows, &style(15.0)).unwrap();
        (b.width(), b.height())
    };
    let (w_inline, h_inline) = measure("a/b");
    let (_, h_frac) = measure(r"\frac{a}{b}");
    let (_, h_nested) = measure(r"\frac{\frac{a}{b}}{c}");
    assert!(h_frac > h_inline * 1.5, "fraction is not stacked");
    assert!(h_nested > h_frac, "nested fraction not taller");
    let (w_sup, h_sup) = measure("a^{2}");
    assert!(w_sup < w_inline * 1.2 && h_sup > h_inline);
    let (w_small, h_small) = measure("(x)");
    let (w_big, h_big) = measure(r"(\frac{x}{y})");
    assert!(h_big > h_small && w_big > w_small);
}

fn collect_chars(nodes: &[Node], out: &mut String) {
    for n in nodes {
        match n {
            Node::Atom(_, s) => out.push_str(s),
            Node::Group(g) | Node::Sqrt(g) => collect_chars(g, out),
            Node::Frac(a, b) => {
                collect_chars(a, out);
                collect_chars(b, out);
            }
            Node::Scripts { base, sub, sup } => {
                collect_chars(std::slice::from_ref(base.as_ref()), out);
                for s in [sub, sup].into_iter().flatten() {
                    collect_chars(s, out);
                }
            }
            Node::Delim { open, close, body } => {
                out.push(*open);
                out.push(*close);
                collect_chars(body, out);
            }
            _ => {}
        }
    }
}

#[test]
fn every_rendered_character_has_a_glyph() {
    let ctx = ready_ctx(ThemeChoice::Dark);
    let mut chars = String::from("αβγδεζηθκλμνξπρστφχψωΓΔΘΛΠΣΦΨΩ·×±∓÷≤≥≈≠⇒→∝∑∞°∂…−");
    for (_, tex, sub) in all_pairs() {
        for src in [tex, sub.as_str()] {
            collect_chars(&markup::parse(src).expect("parses"), &mut chars);
        }
    }
    let chars = ctx.fonts_mut(|f| layout::displayable(f, &chars));
    let mut missing = std::collections::BTreeSet::new();
    for size in [10.0, 15.0] {
        let font_id = egui::FontId::proportional(size);
        for ch in chars.chars() {
            if ch.is_whitespace() {
                continue;
            }
            if !ctx.fonts_mut(|f| f.has_glyphs(&font_id, &ch.to_string())) {
                missing.insert(format!("'{ch}' U+{:04X}", ch as u32));
            }
        }
    }
    assert!(missing.is_empty(), "missing glyphs: {missing:?}");
}

fn run_frame(
    ctx: &egui::Context,
    size: egui::Vec2,
    f: &mut dyn FnMut(&mut egui::Ui),
) -> egui::FullOutput {
    let mut input = egui::RawInput::default();
    input.screen_rect = Some(Rect::from_min_size(Pos2::ZERO, size));
    ctx.run_ui(input, |ui| f(ui))
}

fn has_paths(shapes: &[ClippedShape]) -> bool {
    fn walk(s: &Shape) -> bool {
        match s {
            Shape::Vec(v) => v.iter().any(walk),
            Shape::Path(_) => true,
            _ => false,
        }
    }
    shapes.iter().any(|c| walk(&c.shape))
}

const SAMPLE_IDS: [&str; 6] = ["f06", "f02", "f17", "f29", "f50", "f24"];

fn sample_ui(ui: &mut egui::Ui, p: &Project, m: &Model, choice: ThemeChoice) {
    let tk = theme::tokens_for(choice.theme());
    let st = MathStyle {
        size: theme::font::BODY + 2.0,
        color: tk.text,
        sub_color: tk.success,
    };
    for id in SAMPLE_IDS {
        let f = crate::formulas::get(id).expect("registered");
        let sub = (f.substitute_markup)(p, m);
        show_derivation(ui, f.tex, f.formula, &sub, &st);
        ui.add_space(theme::space::M);
    }
}

#[test]
fn headless_render_in_both_themes_and_narrow_width() {
    let fx = fixtures();
    let (p, m) = &fx[0];
    for choice in [ThemeChoice::Dark, ThemeChoice::Light] {
        for width in [900.0, 160.0] {
            let ctx = ready_ctx(choice);
            for _ in 0..2 {
                let mut out = run_frame(&ctx, vec2(width, 1400.0), &mut |ui| {
                    egui::CentralPanel::default().show(ui, |ui| {
                        sample_ui(ui, p, m, choice);
                        // A broken markup string falls back to plain text.
                        show_formula(ui, r"\frac{a}{", "a / b", &style(15.0));
                    });
                });
                out.textures_delta.clear();
                assert!(
                    has_paths(&out.shapes),
                    "no fraction bars or radicals painted"
                );
                let prims = ctx.tessellate(out.shapes, out.pixels_per_point);
                assert!(!prims.is_empty());
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Optional PNG preview (set WERSEUS_MATH_PREVIEW_DIR to a folder to write the images)
// ---------------------------------------------------------------------------------------------

fn apply_textures(
    textures: &mut HashMap<TextureId, egui::ColorImage>,
    delta: &egui::TexturesDelta,
) {
    for (id, d) in delta
        .set
        .iter()
        .flat_map(|(id, ds)| ds.iter().map(move |d| (id, d)))
    {
        let egui::ImageData::Color(img) = &d.image;
        match d.pos {
            None => {
                textures.insert(*id, (**img).clone());
            }
            Some([x0, y0]) => {
                if let Some(t) = textures.get_mut(id) {
                    for y in 0..img.size[1] {
                        for x in 0..img.size[0] {
                            let (tx, ty) = (x0 + x, y0 + y);
                            if tx < t.size[0] && ty < t.size[1] {
                                t.pixels[ty * t.size[0] + tx] = img.pixels[y * img.size[0] + x];
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Minimal software rasterizer for egui meshes (premultiplied alpha, nearest texel).
fn rasterize(
    prims: &[egui::ClippedPrimitive],
    textures: &HashMap<TextureId, egui::ColorImage>,
    ppp: f32,
    w: usize,
    h: usize,
) -> Vec<[f32; 4]> {
    let mut px = vec![[0.0f32; 4]; w * h];
    for cp in prims {
        let Primitive::Mesh(mesh) = &cp.primitive else {
            continue;
        };
        let tex = textures.get(&mesh.texture_id);
        let clip = cp.clip_rect;
        let cx0 = ((clip.min.x * ppp).max(0.0)) as usize;
        let cy0 = ((clip.min.y * ppp).max(0.0)) as usize;
        let cx1 = ((clip.max.x * ppp).min(w as f32)) as usize;
        let cy1 = ((clip.max.y * ppp).min(h as f32)) as usize;
        for tri in mesh.indices.as_chunks::<3>().0 {
            let v = [
                &mesh.vertices[tri[0] as usize],
                &mesh.vertices[tri[1] as usize],
                &mesh.vertices[tri[2] as usize],
            ];
            let p: Vec<(f32, f32)> = v.iter().map(|v| (v.pos.x * ppp, v.pos.y * ppp)).collect();
            let area =
                (p[1].0 - p[0].0) * (p[2].1 - p[0].1) - (p[2].0 - p[0].0) * (p[1].1 - p[0].1);
            if area.abs() < 1e-9 {
                continue;
            }
            let minx = p
                .iter()
                .map(|q| q.0)
                .fold(f32::MAX, f32::min)
                .floor()
                .max(cx0 as f32) as usize;
            let maxx = p
                .iter()
                .map(|q| q.0)
                .fold(f32::MIN, f32::max)
                .ceil()
                .min(cx1 as f32) as usize;
            let miny = p
                .iter()
                .map(|q| q.1)
                .fold(f32::MAX, f32::min)
                .floor()
                .max(cy0 as f32) as usize;
            let maxy = p
                .iter()
                .map(|q| q.1)
                .fold(f32::MIN, f32::max)
                .ceil()
                .min(cy1 as f32) as usize;
            for y in miny..maxy {
                for x in minx..maxx {
                    let (sx, sy) = (x as f32 + 0.5, y as f32 + 0.5);
                    let w0 = ((p[1].0 - sx) * (p[2].1 - sy) - (p[2].0 - sx) * (p[1].1 - sy)) / area;
                    let w1 = ((p[2].0 - sx) * (p[0].1 - sy) - (p[0].0 - sx) * (p[2].1 - sy)) / area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                        continue;
                    }
                    let mut c = [0.0f32; 4];
                    for (k, wk) in [w0, w1, w2].into_iter().enumerate() {
                        let col = v[k].color.to_array();
                        for i in 0..4 {
                            c[i] += wk * col[i] as f32 / 255.0;
                        }
                    }
                    if let Some(t) = tex {
                        let u = w0 * v[0].uv.x + w1 * v[1].uv.x + w2 * v[2].uv.x;
                        let vv = w0 * v[0].uv.y + w1 * v[1].uv.y + w2 * v[2].uv.y;
                        let tx = ((u * t.size[0] as f32) as usize).min(t.size[0] - 1);
                        let ty = ((vv * t.size[1] as f32) as usize).min(t.size[1] - 1);
                        let s = t.pixels[ty * t.size[0] + tx].to_array();
                        for i in 0..4 {
                            c[i] *= s[i] as f32 / 255.0;
                        }
                    }
                    let d = &mut px[y * w + x];
                    for i in 0..4 {
                        d[i] = c[i] + d[i] * (1.0 - c[3]);
                    }
                }
            }
        }
    }
    px
}

#[test]
fn write_png_preview_when_requested() {
    let Ok(dir) = std::env::var("WERSEUS_MATH_PREVIEW_DIR") else {
        return;
    };
    std::fs::create_dir_all(&dir).expect("preview dir");
    let fx = fixtures();
    let (p, m) = &fx[0];
    let ppp = 2.0;
    let size = vec2(620.0, 980.0);
    for choice in [ThemeChoice::Light, ThemeChoice::Dark] {
        for lang in [Lang::En] {
            let ctx = egui::Context::default();
            theme::install(&ctx, choice);
            ctx.set_pixels_per_point(ppp);
            let mut textures = HashMap::new();
            let mut last = None;
            for _ in 0..3 {
                let mut out = with_lang(lang, || {
                    run_frame(&ctx, size, &mut |ui| {
                        egui::CentralPanel::default().show(ui, |ui| sample_ui(ui, p, m, choice));
                    })
                });
                apply_textures(&mut textures, &out.textures_delta);
                out.textures_delta.clear();
                last = Some(out);
            }
            let out = last.expect("frame");
            let prims = ctx.tessellate(out.shapes, out.pixels_per_point);
            let (w, h) = (
                (size.x * out.pixels_per_point) as usize,
                (size.y * out.pixels_per_point) as usize,
            );
            let px = rasterize(&prims, &textures, out.pixels_per_point, w, h);
            let mut img = image::RgbaImage::new(w as u32, h as u32);
            for (i, c) in px.iter().enumerate() {
                let a = c[3].clamp(0.0, 1.0);
                let un = |v: f32| {
                    if a > 0.0 {
                        ((v / a).clamp(0.0, 1.0) * 255.0) as u8
                    } else {
                        0
                    }
                };
                img.put_pixel(
                    (i % w) as u32,
                    (i / w) as u32,
                    image::Rgba([un(c[0]), un(c[1]), un(c[2]), (a * 255.0) as u8]),
                );
            }
            let name = match choice {
                ThemeChoice::Light => "formulas_light.png",
                ThemeChoice::Dark => "formulas_dark.png",
            };
            img.save(std::path::Path::new(&dir).join(name))
                .expect("save png");
        }
    }
}
