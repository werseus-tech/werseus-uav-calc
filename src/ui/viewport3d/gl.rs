// SPDX-License-Identifier: AGPL-3.0-or-later
//! eframe/glow üzerinden küçük mesh çizici (`egui::PaintCallback` içinde çalışır).
//!
//! Tasarım:
//! - Kendi çok örneklemeli (MSAA) çerçeve tamponuna çizer, sonra görünüm dikdörtgenine kopyalar
//!   (blit). Böylece ana pencerenin derinlik tamponuna ve MSAA ayarına bağımlı değildir; kenarlar
//!   yumuşak görünür.
//! - Tek gölgelendirici: yarım küre ortam ışığı + ana ve dolgu yönlü ışıklar + parça başına
//!   Blinn-Phong parlama, iki yüzlü aydınlatma (pervane diskleri ve ince yüzeyler arkadan da
//!   görünür). Aynı gölgelendirici zeminde yumuşak bir temas gölgesi (elips lekesi) de çizer.
//! - Herhangi bir adım başarısız olursa `failed` bayrağı kalkar; arayüz bir sonraki karede
//!   sessizce 2D şemaya düşer.
//!
//! GL durumu: egui her geri çağrıdan sonra kendi durumunu yeniden kurar (`prepare_painting`);
//! burada ayrıca değiştirdiğimiz her şeyi (çerçeve tamponu, derinlik, makas, VAO) geri alırız.
use crate::geom3d::{Mat4, Mesh, PartKind, Scene};
use eframe::glow::{self, HasContext};
use std::sync::Arc;

/// 3D viewport lighting & presentation preset.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum LightingPreset {
    #[default]
    Studio,
    Outdoor,
    Blueprint,
}

/// Per-frame transforms and visibility for individual moving parts (flight simulator).
#[derive(Clone, Default)]
pub struct DynamicParts {
    pub control_models: Vec<[f32; 16]>,
    pub prop_models: Vec<[f32; 16]>,
    pub disc_alphas: Vec<f32>,
}

/// Bir karede çizim için gereken her şey (UI iş parçacığında hazırlanır, kopyalanır).
#[derive(Clone)]
pub struct FrameData {
    pub view_proj: [f32; 16],
    pub eye: [f32; 3],
    /// Ana ışık yönü (yüzeyden ışığa, birim).
    pub light_dir: [f32; 3],
    /// Dolgu ışığı yönü (ana ışığın karşı tarafı, daha sönük).
    pub fill_dir: [f32; 3],
    /// Yarım küre ortam ışığı: gökyüzü (yukarı bakan) ve zemin (aşağı bakan) rengi.
    pub sky: [f32; 3],
    pub ground: [f32; 3],
    /// Tür → [pürüzlülük, metaliklik, malzeme kimliği, detay ölçeği].
    pub materials: Vec<(PartKind, [f32; 4])>,
    /// Sahne sınır küresi: [merkez.x, merkez.y, merkez.z, yarıçap].
    pub scene_bounds: [f32; 4],
    /// Patlatılmış görünümde tür başına kayma.
    pub offsets: Vec<(PartKind, [f32; 3])>,
    /// Zemin temas gölgesi: (merkez x, merkez y, yarı boy x, yarı boy y), zemin z'si, koyuluk.
    pub shadow: [f32; 4],
    pub ground_z: f32,
    pub shadow_alpha: f32,
    pub clear: [f32; 4],
    pub grid_minor: [f32; 4],
    pub grid_major: [f32; 4],
    /// Tür → renk (RGBA, 0..1). Listede olmayan tür çizilmez.
    pub colors: Vec<(PartKind, [f32; 4])>,
    pub scene: Arc<Scene>,
    pub scene_version: u64,
    /// Optional per-part transforms for moving control surfaces and spinning props.
    pub dynamic: Option<DynamicParts>,
    /// Zemin ızgarası çizgileri (x,y,z çiftleri) ve ana çizgi ayrımı.
    pub grid: Arc<GridData>,
    /// İsteğe bağlı dünya ortamı ağı (uçuş simülatörü arazi/pist/şehir).
    pub world: Option<Arc<crate::sim::terrain::WorldMesh>>,
    pub world_kind: f32,
    pub world_vp: [f32; 16],
    pub world_inv_vp: [f32; 16],
    pub world_eye: [f32; 3],
    pub world_light: [f32; 3],
    pub world_fill: [f32; 3],
    pub sky_zenith: [f32; 3],
    pub sky_mid: [f32; 3],
    pub fog_color: [f32; 3],
    pub fog_range: [f32; 2],
    /// Lighting / presentation preset (Studio, Outdoor, Blueprint).
    pub lighting_preset: LightingPreset,
}

#[derive(Default)]
pub struct GridData {
    pub minor: Vec<[f32; 3]>,
    pub major: Vec<[f32; 3]>,
    pub version: u64,
}

struct GpuBuf {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    ibo: glow::Buffer,
    count: i32,
}

struct GpuMesh {
    kind: PartKind,
    buf: GpuBuf,
}

struct GpuRotorMesh {
    prop: Option<GpuBuf>,
    disc: Option<GpuBuf>,
}

struct GpuLines {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    minor: i32,
    major: i32,
}

struct GpuWorld {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    ibo: glow::Buffer,
    count: i32,
}

struct Target {
    fbo: glow::Framebuffer,
    color: glow::Renderbuffer,
    depth: glow::Renderbuffer,
    /// MSAA kullanılıyorsa örneklemesiz ara tampon: önce buraya çözülür (aynı biçim), sonra
    /// pencereye kopyalanır. Böylece pencere tamponunun biçimi (RGB8/sRGB) farklı olsa da
    /// çok örnekli kopyalama kuralı (biçimler aynı olmalı) çiğnenmez.
    resolve: Option<(glow::Framebuffer, glow::Renderbuffer)>,
    w: i32,
    h: i32,
}

pub struct Renderer {
    program: glow::Program,
    u_vp: Option<glow::UniformLocation>,
    u_model: Option<glow::UniformLocation>,
    u_inv_vp: Option<glow::UniformLocation>,
    u_color: Option<glow::UniformLocation>,
    u_light: Option<glow::UniformLocation>,
    u_eye: Option<glow::UniformLocation>,
    u_fill: Option<glow::UniformLocation>,
    u_sky: Option<glow::UniformLocation>,
    u_gcol: Option<glow::UniformLocation>,
    u_sky_zenith: Option<glow::UniformLocation>,
    u_sky_mid: Option<glow::UniformLocation>,
    u_fog_col: Option<glow::UniformLocation>,
    u_fog_range: Option<glow::UniformLocation>,
    u_world_kind: Option<glow::UniformLocation>,
    u_mat: Option<glow::UniformLocation>,
    u_scene_bounds: Option<glow::UniformLocation>,
    u_mode: Option<glow::UniformLocation>,
    u_preset: Option<glow::UniformLocation>,
    u_shadow: Option<glow::UniformLocation>,
    u_ground: Option<glow::UniformLocation>,
    u_off: Option<glow::UniformLocation>,
    shadow_quad: Option<(glow::VertexArray, glow::Buffer)>,
    a_pos: u32,
    a_nrm: Option<u32>,
    a_col: Option<u32>,
    meshes: Vec<GpuMesh>,
    control_meshes: Vec<Option<GpuBuf>>,
    rotor_meshes: Vec<GpuRotorMesh>,
    scene_version: u64,
    lines: Option<GpuLines>,
    grid_version: u64,
    world: Option<GpuWorld>,
    world_version: u64,
    target: Option<Target>,
    samples: i32,
}

const VS: &str = r#"
precision highp float;
in vec3 a_pos;
in vec3 a_nrm;
in vec4 a_col;
uniform mat4 u_vp;
uniform mat4 u_model;
uniform mat4 u_inv_vp;
uniform float u_mode;
uniform vec4 u_shadow;
uniform float u_ground;
uniform vec3 u_off;
out vec3 v_nrm;
out vec3 v_pos;
out vec3 v_local;
out vec2 v_uv;
out vec4 v_col;
void main() {
    if (u_mode > 2.5) {
        vec4 wp = u_inv_vp * vec4(a_pos.xy, 1.0, 1.0);
        v_pos = wp.xyz / max(abs(wp.w), 1e-5) * sign(wp.w == 0.0 ? 1.0 : wp.w);
        v_nrm = vec3(0.0, 0.0, 1.0);
        v_local = vec3(0.0);
        v_uv = a_pos.xy;
        v_col = vec4(1.0);
        gl_Position = vec4(a_pos.xy, 0.9999, 1.0);
        return;
    }
    if (u_mode > 1.5) {
        // Zemin lekesi: birim kare (-1..1) → elips kutusu, zemin düzleminde.
        vec3 p = vec3(u_shadow.xy + a_pos.xy * u_shadow.zw, u_ground);
        v_nrm = a_nrm;
        v_pos = p;
        v_local = vec3(0.0);
        v_uv = a_pos.xy;
        v_col = a_col;
        gl_Position = u_vp * vec4(p, 1.0);
        return;
    }
    vec4 wp = u_model * vec4(a_pos + u_off, 1.0);
    v_nrm = mat3(u_model) * a_nrm;
    v_pos = wp.xyz;
    v_local = a_pos;
    v_uv = a_pos.xy;
    v_col = a_col;
    gl_Position = u_vp * wp;
}
"#;

// u_mode: 0 = unlit lines, 1 = lit mesh, 2 = ground contact shadow, 3 = sky dome gradient.
const FS: &str = r#"
precision highp float;
in vec3 v_nrm;
in vec3 v_pos;
in vec3 v_local;
in vec2 v_uv;
in vec4 v_col;
uniform vec4 u_color;
uniform vec3 u_light;
uniform vec3 u_fill;
uniform vec3 u_eye;
uniform vec3 u_sky;
uniform vec3 u_gcol;
uniform vec3 u_sky_zenith;
uniform vec3 u_sky_mid;
uniform vec3 u_fog_col;
uniform vec2 u_fog_range;
uniform float u_world_kind;
uniform vec4 u_mat;
uniform vec4 u_scene_bounds;
uniform float u_mode;
uniform float u_preset;
out vec4 o_color;

float hash21(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

float vnoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

float fbm(vec2 p) {
    float v = 0.0;
    float a = 0.5;
    for (int i = 0; i < 3; i++) {
        v += a * vnoise(p);
        p = p * 2.03 + vec2(17.1, 31.7);
        a *= 0.5;
    }
    return v;
}

vec3 shade_world_albedo(vec3 base, vec3 n) {
    float wk = u_world_kind;
    if (v_pos.z < 0.15 && n.z > 0.85) {
        if (v_col.g > v_col.r * 1.12) {
            float nc = fbm(v_pos.xy * 0.09);
            float nf = vnoise(v_pos.xy * 0.65);
            float stripe = 0.0;
            if (wk < 1.5) {
                stripe = 0.045 * sin(v_pos.y * 0.70 + nc * 1.5) * smoothstep(0.25, 0.80, nc);
            }
            return base * (0.86 + 0.26 * nc + 0.08 * (nf - 0.5) + stripe);
        }
        if (v_pos.z > 0.032 && max(v_col.r, v_col.g) > 0.52) {
            float g = vnoise(v_pos.xy * 4.5);
            return base * (0.86 + 0.16 * g);
        }
        if (max(v_col.r, v_col.b) < 0.48) {
            float grain = vnoise(v_pos.xy * 3.5) * 0.65 + vnoise(v_pos.xy * 13.0) * 0.35;
            vec3 res = base * (0.86 + 0.28 * grain);
            if (wk > 0.5 && wk < 2.5 && v_pos.x > -22.0 && v_pos.x < 242.0 && abs(v_pos.y) < 7.8) {
                float td1 = exp(-pow((v_pos.x - 24.0) / 18.0, 2.0));
                float td2 = exp(-pow((v_pos.x - 198.0) / 18.0, 2.0));
                float tracks = exp(-pow((abs(v_pos.y) - 1.35) / 0.55, 2.0));
                float streak = vnoise(vec2(v_pos.x * 0.22, v_pos.y * 2.5));
                float rubber = (td1 + td2) * tracks * smoothstep(0.25, 0.85, streak);
                float center = 0.12 * exp(-v_pos.y * v_pos.y * 0.18);
                res *= (1.0 - 0.34 * rubber - center);
            }
            return res;
        }
    }
    if (wk > 1.5 && wk < 2.5 && v_pos.z > 0.15) {
        if (abs(n.z) < 0.35 && !(v_col.b > v_col.r * 1.4 && v_col.r < 0.25)) {
            float wg = vnoise(vec2(v_pos.x + v_pos.y, v_pos.z) * 1.4);
            float floor_band = smoothstep(0.0, 0.14, abs(fract(v_pos.z / 3.8) - 0.5));
            float ao = mix(0.68, 1.0, smoothstep(0.0, 6.5, v_pos.z));
            return base * ao * (0.90 + 0.14 * wg) * mix(0.88, 1.0, floor_band);
        }
        if (n.z > 0.85) {
            float rg = fbm(v_pos.xy * 0.45);
            return base * (0.84 + 0.28 * rg);
        }
    }
    if (wk > 2.5 && v_pos.z > 0.05) {
        if (v_col.b > 0.65 && v_col.r > 0.60) {
            return base * (0.94 + 0.10 * vnoise(v_pos.xy * 0.35));
        }
        if (v_col.g > v_col.r * 1.08) {
            return base * (0.85 + 0.28 * fbm(v_pos.xy * 0.09));
        }
        float strata = fbm(vec2(v_pos.x * 0.06 + v_pos.y * 0.06, v_pos.z * 0.22));
        float crag = vnoise(v_pos.xy * 0.28);
        return base * (0.76 + 0.36 * strata + 0.12 * crag);
    }
    return base;
}

float ggx_d(float noh, float a2) {
    float d = noh * noh * (a2 - 1.0) + 1.0;
    return a2 / (3.14159265 * d * d + 1e-5);
}

float smith_g1(float nov, float k) {
    return nov / (nov * (1.0 - k) + k + 1e-5);
}

vec3 ggx_spec(vec3 n, vec3 v, vec3 l, float r, vec3 f0) {
    float nol = max(dot(n, l), 0.0);
    if (nol <= 0.001) {
        return vec3(0.0);
    }
    vec3 hv = l + v;
    float h2 = dot(hv, hv);
    if (h2 <= 1e-8) {
        return vec3(0.0);
    }
    vec3 h = hv * inversesqrt(h2);
    float nov = max(dot(n, v), 1e-4);
    float noh = max(dot(n, h), 0.0);
    float voh = max(dot(v, h), 0.0);
    float a = r * r;
    float a2 = a * a;
    float D = ggx_d(noh, a2);
    float rk = r + 1.0;
    float k = (rk * rk) * 0.125;
    float G = smith_g1(nol, k) * smith_g1(nov, k);
    vec3 F = f0 + (vec3(1.0) - f0) * pow(clamp(1.0 - voh, 0.0, 1.0), 5.0);
    return (D * G * F) / (4.0 * nov * nol + 1e-4) * nol;
}

vec3 env_refl(vec3 r) {
    float hz = r.z;
    vec3 horizon = mix(u_gcol, u_sky, 0.62) + vec3(0.18, 0.21, 0.26);
    vec3 zenith = u_sky * 1.18 + vec3(0.04, 0.07, 0.12);
    vec3 nadir = u_gcol * 0.78;
    vec3 col = hz >= 0.0
        ? mix(horizon, zenith, smoothstep(0.0, 0.65, hz))
        : mix(horizon, nadir, smoothstep(0.0, 0.55, -hz));
    float hband = 1.0 - smoothstep(0.0, 0.16, abs(hz));
    return col + vec3(0.16, 0.19, 0.24) * hband;
}

float triplanar_noise(vec3 p, vec3 w, float scale) {
    float nxy = vnoise(p.xy * scale);
    float nxz = vnoise(p.xz * scale);
    float nyz = vnoise(p.yz * scale);
    return nxy * w.z + nxz * w.y + nyz * w.x;
}

vec3 twill_2x2(vec2 uv) {
    vec2 cell = floor(uv);
    vec2 f = fract(uv);
    float m = fract((cell.x + cell.y + 0.5) * 0.25) * 4.0;
    float is_warp = step(m, 2.0);
    float cu = sin(clamp(f.y, 0.0, 1.0) * 3.14159265);
    float cv = sin(clamp(f.x, 0.0, 1.0) * 3.14159265);
    float crown = mix(cv, cu, is_warp);
    float valley = smoothstep(0.0, 0.36, cu * cv);
    float luma = mix(0.62, 0.76, is_warp) + 0.28 * crown;
    return vec3(luma, mix(0.66, 1.0, valley), is_warp);
}

vec4 shade_aircraft(vec3 base, vec3 n, vec3 v, float base_alpha) {
    float roughness = clamp(u_mat.x, 0.04, 0.98);
    float metallic = clamp(u_mat.y, 0.0, 1.0);
    float mat_id = u_mat.z;
    float detail_scale = max(u_mat.w, 0.1);

    float sc_r = max(u_scene_bounds.w, 0.05);
    float dist = length(u_eye - v_pos);

    vec3 w = abs(n);
    w = max(w, vec3(1e-4));
    w = pow(w, vec3(4.0));
    w /= max(w.x + w.y + w.z, 1e-4);

    vec3 albedo = base;
    float r_eff = roughness;
    float micro_ao = 1.0;
    float aniso_shift = 1.0;

    if (mat_id >= 0.5 && mat_id < 1.5) {
        // Carbon fiber 2x2 twill weave in aircraft object space
        float freq = (88.0 * detail_scale) / clamp(sc_r, 0.25, 2.4);
        vec3 tw_xy = twill_2x2(v_local.xy * freq);
        vec3 tw_xz = twill_2x2(v_local.xz * freq);
        vec3 tw_yz = twill_2x2(v_local.yz * freq);
        vec3 tw = tw_xy * w.z + tw_xz * w.y + tw_yz * w.x;
        float w_fade = 1.0 - smoothstep(sc_r * 1.5, sc_r * 4.8, dist);
        albedo *= mix(0.84, tw.x, w_fade);
        micro_ao = mix(1.0, tw.y, w_fade);
        vec3 hv = u_light + v;
        float h2 = dot(hv, hv);
        vec3 h_dir = h2 > 1e-8 ? hv * inversesqrt(h2) : n;
        vec3 t_warp = abs(n.z) < 0.9 ? normalize(cross(n, vec3(0.0, 0.0, 1.0))) : vec3(1.0, 0.0, 0.0);
        float th = abs(dot(t_warp, h_dir));
        float aniso = mix(th, 1.0 - th, tw.z);
        aniso_shift = mix(1.0, 0.85 + 0.35 * aniso, w_fade);
        r_eff = clamp(roughness * mix(1.12, 0.86, tw.z), 0.06, 0.96);
    } else if (mat_id < 0.5) {
        // Matte/satin composite with scale-adaptive panel seam grooves and micro-grain
        float spacing = max(sc_r * 0.30, 0.08) / detail_scale;
        float gw = clamp(0.022 + dist / (spacing * 520.0), 0.018, 0.13);
        vec3 cell_d = abs(fract(v_local / spacing) - 0.5);
        vec3 edge_d = 0.5 - cell_d;
        vec3 groove = 1.0 - smoothstep(vec3(0.0), vec3(gw), edge_d);
        vec3 axis_mask = clamp(1.0 - abs(n) * 0.85, 0.0, 1.0);
        float p_fade = 1.0 - smoothstep(sc_r * 3.0, sc_r * 9.0, dist);
        float seam = max(groove.x * axis_mask.x, max(groove.y * axis_mask.y, groove.z * axis_mask.z)) * p_fade;
        float grain = triplanar_noise(v_local, w, (95.0 * detail_scale) / clamp(sc_r, 0.25, 2.5));
        albedo *= (0.97 + 0.06 * grain) * (1.0 - 0.16 * seam);
        micro_ao = 1.0 - 0.25 * seam;
        r_eff = clamp(mix(roughness + (grain - 0.5) * 0.04, 0.88, seam), 0.06, 0.96);
    } else if (mat_id >= 1.5 && mat_id < 2.5) {
        // Dark tinted canopy glazing
        albedo = base * 0.55;
        r_eff = clamp(roughness, 0.04, 0.25);
    } else if (mat_id >= 2.5 && mat_id < 3.5) {
        // Brushed anodized aluminum / alloy hardware
        float bfreq = (220.0 * detail_scale) / clamp(sc_r, 0.25, 2.4);
        float bz = vnoise(vec2(v_local.z * bfreq, (v_local.x + v_local.y) * bfreq * 0.08));
        float bx = vnoise(vec2(v_local.x * bfreq, (v_local.y + v_local.z) * bfreq * 0.08));
        float lathe = mix(bx, bz, clamp(1.0 - abs(n.z) * 0.85, 0.0, 1.0));
        float micro_groove = 0.5 + 0.5 * sin(mix(v_local.x, v_local.z, 1.0 - abs(n.z)) * bfreq * 1.6);
        float b_fade = 1.0 - smoothstep(sc_r * 1.5, sc_r * 5.0, dist);
        float band = mix(0.96, 0.88 + 0.16 * lathe + 0.04 * micro_groove, b_fade);
        albedo *= band;
        r_eff = clamp(roughness + (0.5 - lathe) * 0.06 * b_fade, 0.06, 0.90);
    } else {
        // Matte polymer / rubber / ply
        float stipple = triplanar_noise(v_local, w, (130.0 * detail_scale) / clamp(sc_r, 0.25, 2.5));
        float s_fade = 1.0 - smoothstep(sc_r * 1.5, sc_r * 5.0, dist);
        albedo *= mix(1.0, 0.94 + 0.12 * stipple, s_fade);
        r_eff = clamp(roughness + (stipple - 0.5) * 0.05 * s_fade, 0.08, 0.98);
    }

    float hemi = 0.5 + 0.5 * n.z;
    vec3 amb = mix(u_gcol, u_sky, hemi);
    float rel_z = (v_local.z - u_scene_bounds.z) / sc_r;
    float belly_ao = mix(0.64, 1.0, smoothstep(-0.65, 0.35, rel_z + 0.35 * n.z));
    float ao = clamp(belly_ao * micro_ao * (0.74 + 0.26 * hemi), 0.32, 1.0);

    float nov = max(dot(n, v), 0.0);
    float kd = max(dot(n, u_light), 0.0);
    float fd = max(dot(n, u_fill), 0.0);

    vec3 diff_light = amb * (0.60 * ao)
        + vec3(1.0, 0.98, 0.95) * (0.58 * kd)
        + vec3(0.78, 0.87, 1.0) * (0.24 * fd);
    float spec_boost = 1.0;
    float env_boost = 1.0;
    vec3 rim_col = vec3(0.85, 0.92, 1.0);
    float rim_str = 0.10;

    if (u_preset >= 0.5 && u_preset < 1.5) {
        // Outdoor: warm golden-hour sun key + bright sky-blue hemisphere + punchy reflections
        diff_light = amb * (0.66 * ao)
            + vec3(1.0, 0.88, 0.70) * (0.76 * kd)
            + vec3(0.62, 0.82, 1.0) * (0.22 * fd);
        spec_boost = 1.28;
        env_boost = 1.38;
        rim_col = vec3(1.0, 0.90, 0.74);
        rim_str = 0.14;
    } else if (u_preset >= 1.5) {
        // Blueprint: technical cobalt/cyan presentation with crisp rim & panel seams
        float luma = dot(albedo, vec3(0.299, 0.587, 0.114));
        vec3 bp_base = mix(vec3(0.06, 0.18, 0.38), vec3(0.22, 0.56, 0.86), clamp(luma, 0.0, 1.0));
        albedo = mix(bp_base, albedo, 0.16);
        float spacing = max(sc_r * 0.28, 0.07);
        float gw = clamp(0.024 + dist / (spacing * 460.0), 0.02, 0.14);
        vec3 cell_d = abs(fract(v_local / spacing) - 0.5);
        vec3 edge_d = 0.5 - cell_d;
        vec3 groove = 1.0 - smoothstep(vec3(0.0), vec3(gw), edge_d);
        vec3 axis_mask = clamp(1.0 - abs(n) * 0.85, 0.0, 1.0);
        float p_fade = 1.0 - smoothstep(sc_r * 3.5, sc_r * 10.0, dist);
        float bp_seam = max(groove.x * axis_mask.x, max(groove.y * axis_mask.y, groove.z * axis_mask.z)) * p_fade;
        float rim_edge = pow(clamp(1.0 - nov, 0.0, 1.0), 2.0);
        vec3 bp_light = vec3(0.32, 0.54, 0.82) * (0.48 * ao)
            + vec3(0.62, 0.88, 1.0) * (0.62 * kd)
            + vec3(0.34, 0.66, 0.94) * (0.24 * fd);
        vec3 bp_col = albedo * bp_light
            + vec3(0.32, 0.88, 1.0) * (0.68 * rim_edge + 0.34 * bp_seam);
        return vec4(bp_col, base_alpha);
    }

    vec3 refl_dir = reflect(-v, n);
    vec3 env = env_refl(refl_dir);

    if (mat_id >= 1.5 && mat_id < 2.5) {
        float fresnel = 0.06 + (1.0 - 0.06) * pow(clamp(1.0 - nov, 0.0, 1.0), 5.0);
        vec3 spec1 = ggx_spec(n, v, u_light, r_eff, vec3(0.06)) * (1.65 * spec_boost);
        vec3 spec2 = ggx_spec(n, v, u_fill, r_eff, vec3(0.06)) * (0.95 * spec_boost);
        vec3 col = albedo * diff_light * (1.0 - fresnel * 0.7)
            + env * (fresnel * 1.15 * env_boost * ao)
            + (spec1 + spec2);
        float out_a = base_alpha > 0.35
            ? clamp(base_alpha + fresnel * 0.26, 0.0, 0.96)
            : base_alpha;
        return vec4(col, out_a);
    }

    vec3 f0 = mix(vec3(0.04), albedo, metallic);
    vec3 fresnel_v = f0 + (vec3(1.0) - f0) * pow(clamp(1.0 - nov, 0.0, 1.0), 5.0);
    vec3 spec1 = ggx_spec(n, v, u_light, r_eff, f0) * (1.10 * aniso_shift * spec_boost);
    vec3 spec2 = ggx_spec(n, v, u_fill, r_eff, f0) * (0.38 * aniso_shift * spec_boost);

    float refl_amt = mix(0.18 * (1.0 - r_eff), 0.95 - 0.55 * r_eff, metallic);
    vec3 env_term = env * fresnel_v * (refl_amt * env_boost * ao);
    vec3 diff_term = albedo * (1.0 - metallic) * diff_light;
    vec3 rim = rim_col * (pow(clamp(1.0 - nov, 0.0, 1.0), 3.0) * rim_str * ao);

    return vec4(diff_term + env_term + (spec1 + spec2) * ao + rim, base_alpha);
}

void main() {
    if (u_mode > 2.5) {
        vec3 dv = v_pos - u_eye;
        float dlen2 = dot(dv, dv);
        vec3 dir = dlen2 > 1e-12 ? normalize(dv) : vec3(1.0, 0.0, 0.0);
        float llen2 = dot(u_light, u_light);
        vec3 ldir = llen2 > 1e-12 ? normalize(u_light) : vec3(0.0, 0.0, 1.0);
        float h = clamp(dir.z, 0.0, 1.0);
        vec3 sky_c = mix(u_fog_col, u_sky_mid, smoothstep(0.0, 0.28, h));
        sky_c = mix(sky_c, u_sky_zenith, smoothstep(0.18, 0.88, h));
        float sun = pow(max(dot(dir, ldir), 0.0), 28.0);
        sky_c += vec3(1.0, 0.94, 0.80) * (0.28 * sun);
        if (dir.z < 0.0) {
            sky_c = mix(u_fog_col, u_gcol, clamp(-dir.z * 4.0, 0.0, 0.65));
        }
        o_color = vec4(sky_c, 1.0);
        return;
    }
    if (u_mode > 1.5) {
        // Süper elips uzaklığı: uçak izine yakın, kenarları yumuşak leke.
        vec2 q = abs(v_uv);
        float d = pow(max(q.x * q.x * q.x + q.y * q.y * q.y, 1e-12), 1.0 / 3.0);
        float a = 1.0 - smoothstep(0.35, 1.0, d);
        o_color = vec4(0.0, 0.0, 0.0, u_color.a * a * a);
        return;
    }
    vec3 base = u_color.rgb * v_col.rgb;
    vec3 c = base;
    float alpha = u_color.a * v_col.a;
    if (u_mode > 0.5) {
        float nlen2 = dot(v_nrm, v_nrm);
        vec3 n = nlen2 > 1e-12 ? normalize(v_nrm) : vec3(0.0, 0.0, 1.0);
        vec3 ev = u_eye - v_pos;
        float elen2 = dot(ev, ev);
        vec3 v = elen2 > 1e-12 ? normalize(ev) : vec3(0.0, 0.0, 1.0);
        if (dot(n, v) < 0.0) { n = -n; }
        if (u_world_kind >= -0.5) {
            base = shade_world_albedo(base, n);
            vec3 amb = mix(u_gcol, u_sky, 0.5 + 0.5 * n.z);
            float kd = max(dot(n, u_light), 0.0);
            float fd = max(dot(n, u_fill), 0.0);
            vec3 diff = amb * 0.58 + vec3(1.0, 0.96, 0.90) * (0.58 * kd) + vec3(0.78, 0.86, 1.0) * (0.18 * fd);
            c = base * diff;
            if (u_fog_range.y > u_fog_range.x) {
                float dist = length(u_eye - v_pos);
                float fog_t = smoothstep(u_fog_range.x, u_fog_range.y, dist);
                c = mix(c, u_fog_col, fog_t);
            }
        } else {
            vec4 res = shade_aircraft(base, n, v, alpha);
            c = res.rgb;
            alpha = res.a;
        }
    }
    o_color = vec4(c, alpha);
}
"#;

/// Birim kare (-1..1, z=0) iki üçgen; zemin lekesi için.
fn make_quad(
    gl: &glow::Context,
    a_pos: u32,
    a_nrm: Option<u32>,
    a_col: Option<u32>,
) -> Result<(glow::VertexArray, glow::Buffer), String> {
    let v: [f32; 18] = [
        -1.0, -1.0, 0.0, 1.0, -1.0, 0.0, 1.0, 1.0, 0.0, -1.0, -1.0, 0.0, 1.0, 1.0, 0.0, -1.0, 1.0,
        0.0,
    ];
    unsafe {
        let vao = gl.create_vertex_array()?;
        gl.bind_vertex_array(Some(vao));
        let vbo = gl.create_buffer()?;
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
        gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &f32_bytes(&v), glow::STATIC_DRAW);
        gl.enable_vertex_attrib_array(a_pos);
        gl.vertex_attrib_pointer_f32(a_pos, 3, glow::FLOAT, false, 12, 0);
        if let Some(n) = a_nrm {
            gl.disable_vertex_attrib_array(n);
            gl.vertex_attrib_3_f32(n, 0.0, 0.0, 1.0);
        }
        if let Some(c) = a_col {
            gl.disable_vertex_attrib_array(c);
            gl.vertex_attrib_4_f32(c, 1.0, 1.0, 1.0, 1.0);
        }
        gl.bind_vertex_array(None);
        Ok((vao, vbo))
    }
}

fn f32_bytes(v: &[f32]) -> Vec<u8> {
    v.iter().flat_map(|f| f.to_ne_bytes()).collect()
}

fn u32_bytes(v: &[u32]) -> Vec<u8> {
    v.iter().flat_map(|f| f.to_ne_bytes()).collect()
}

impl Renderer {
    /// Gölgelendiriciyi derler. Eski (GLSL 1.20/ES 1.00) sürümlerde `Err` döner → 2D'ye düşülür.
    pub fn new(gl: &glow::Context) -> Result<Self, String> {
        let sv = eframe::egui_glow::ShaderVersion::get(gl);
        if !sv.is_new_shader_interface() {
            return Err("GLSL 1.30+ gerekli".into());
        }
        let header = sv.version_declaration();
        unsafe {
            let program = gl.create_program()?;
            let mut shaders = Vec::new();
            for (kind, src) in [(glow::VERTEX_SHADER, VS), (glow::FRAGMENT_SHADER, FS)] {
                let sh = gl.create_shader(kind)?;
                gl.shader_source(sh, &format!("{header}{src}"));
                gl.compile_shader(sh);
                if !gl.get_shader_compile_status(sh) {
                    let log = gl.get_shader_info_log(sh);
                    gl.delete_shader(sh);
                    gl.delete_program(program);
                    return Err(log);
                }
                gl.attach_shader(program, sh);
                shaders.push(sh);
            }
            gl.link_program(program);
            for sh in shaders {
                gl.detach_shader(program, sh);
                gl.delete_shader(sh);
            }
            if !gl.get_program_link_status(program) {
                let log = gl.get_program_info_log(program);
                gl.delete_program(program);
                return Err(log);
            }
            let a_pos = gl
                .get_attrib_location(program, "a_pos")
                .ok_or_else(|| "a_pos yok".to_string())?;
            let a_nrm = gl.get_attrib_location(program, "a_nrm");
            let a_col = gl.get_attrib_location(program, "a_col");
            let max_samples = gl.get_parameter_i32(glow::MAX_SAMPLES);
            // Bazı sürücüler hata kodu bırakır; temizle.
            while gl.get_error() != glow::NO_ERROR {}
            Ok(Self {
                u_vp: gl.get_uniform_location(program, "u_vp"),
                u_model: gl.get_uniform_location(program, "u_model"),
                u_inv_vp: gl.get_uniform_location(program, "u_inv_vp"),
                u_color: gl.get_uniform_location(program, "u_color"),
                u_light: gl.get_uniform_location(program, "u_light"),
                u_eye: gl.get_uniform_location(program, "u_eye"),
                u_fill: gl.get_uniform_location(program, "u_fill"),
                u_sky: gl.get_uniform_location(program, "u_sky"),
                u_gcol: gl.get_uniform_location(program, "u_gcol"),
                u_sky_zenith: gl.get_uniform_location(program, "u_sky_zenith"),
                u_sky_mid: gl.get_uniform_location(program, "u_sky_mid"),
                u_fog_col: gl.get_uniform_location(program, "u_fog_col"),
                u_fog_range: gl.get_uniform_location(program, "u_fog_range"),
                u_world_kind: gl.get_uniform_location(program, "u_world_kind"),
                u_mat: gl.get_uniform_location(program, "u_mat"),
                u_scene_bounds: gl.get_uniform_location(program, "u_scene_bounds"),
                u_mode: gl.get_uniform_location(program, "u_mode"),
                u_preset: gl.get_uniform_location(program, "u_preset"),
                u_shadow: gl.get_uniform_location(program, "u_shadow"),
                u_ground: gl.get_uniform_location(program, "u_ground"),
                u_off: gl.get_uniform_location(program, "u_off"),
                shadow_quad: None,
                program,
                a_pos,
                a_nrm,
                a_col,
                meshes: Vec::new(),
                control_meshes: Vec::new(),
                rotor_meshes: Vec::new(),
                scene_version: u64::MAX,
                lines: None,
                grid_version: u64::MAX,
                world: None,
                world_version: u64::MAX,
                target: None,
                samples: max_samples.clamp(0, 4),
            })
        }
    }

    unsafe fn bind_attribs(
        &self,
        gl: &glow::Context,
        stride: i32,
        with_normal: bool,
        with_color: bool,
    ) {
        unsafe {
            gl.enable_vertex_attrib_array(self.a_pos);
            gl.vertex_attrib_pointer_f32(self.a_pos, 3, glow::FLOAT, false, stride, 0);
            if let Some(n) = self.a_nrm {
                if with_normal {
                    gl.enable_vertex_attrib_array(n);
                    gl.vertex_attrib_pointer_f32(n, 3, glow::FLOAT, false, stride, 12);
                } else {
                    gl.disable_vertex_attrib_array(n);
                    gl.vertex_attrib_3_f32(n, 0.0, 0.0, 1.0);
                }
            }
            if let Some(c) = self.a_col {
                if with_color {
                    gl.enable_vertex_attrib_array(c);
                    gl.vertex_attrib_pointer_f32(c, 4, glow::FLOAT, false, stride, 24);
                } else {
                    gl.disable_vertex_attrib_array(c);
                    gl.vertex_attrib_4_f32(c, 1.0, 1.0, 1.0, 1.0);
                }
            }
        }
    }

    unsafe fn free_buf(gl: &glow::Context, b: GpuBuf) {
        unsafe {
            gl.delete_vertex_array(b.vao);
            gl.delete_buffer(b.vbo);
            gl.delete_buffer(b.ibo);
        }
    }

    fn free_meshes(&mut self, gl: &glow::Context) {
        unsafe {
            for m in self.meshes.drain(..) {
                Self::free_buf(gl, m.buf);
            }
            for c in self.control_meshes.drain(..).flatten() {
                Self::free_buf(gl, c);
            }
            for r in self.rotor_meshes.drain(..) {
                if let Some(p) = r.prop {
                    Self::free_buf(gl, p);
                }
                if let Some(d) = r.disc {
                    Self::free_buf(gl, d);
                }
            }
        }
    }

    fn upload_mesh(&self, gl: &glow::Context, m: &Mesh) -> Result<Option<GpuBuf>, String> {
        if m.is_empty() || !m.is_valid() {
            return Ok(None);
        }
        let mut inter = Vec::with_capacity(m.positions.len() * 6);
        for (p, n) in m.positions.iter().zip(&m.normals) {
            inter.extend_from_slice(p);
            inter.extend_from_slice(n);
        }
        unsafe {
            let vao = gl.create_vertex_array()?;
            gl.bind_vertex_array(Some(vao));
            let vbo = gl.create_buffer()?;
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &f32_bytes(&inter), glow::STATIC_DRAW);
            let ibo = gl.create_buffer()?;
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ibo));
            gl.buffer_data_u8_slice(
                glow::ELEMENT_ARRAY_BUFFER,
                &u32_bytes(&m.indices),
                glow::STATIC_DRAW,
            );
            self.bind_attribs(gl, 24, true, false);
            gl.bind_vertex_array(None);
            Ok(Some(GpuBuf {
                vao,
                vbo,
                ibo,
                count: m.indices.len() as i32,
            }))
        }
    }

    fn upload_scene(&mut self, gl: &glow::Context, scene: &Scene) -> Result<(), String> {
        self.free_meshes(gl);
        for part in &scene.parts {
            if let Some(buf) = self.upload_mesh(gl, &part.mesh)? {
                self.meshes.push(GpuMesh {
                    kind: part.kind,
                    buf,
                });
            }
        }
        for ctl in &scene.controls {
            let buf = self.upload_mesh(gl, &ctl.mesh)?;
            self.control_meshes.push(buf);
        }
        for rot in &scene.rotors {
            let prop = self.upload_mesh(gl, &rot.prop)?;
            let disc = self.upload_mesh(gl, &rot.disc)?;
            self.rotor_meshes.push(GpuRotorMesh { prop, disc });
        }
        Ok(())
    }

    fn upload_grid(&mut self, gl: &glow::Context, g: &GridData) -> Result<(), String> {
        unsafe {
            if let Some(l) = self.lines.take() {
                gl.delete_vertex_array(l.vao);
                gl.delete_buffer(l.vbo);
            }
            if g.minor.is_empty() && g.major.is_empty() {
                return Ok(());
            }
            let mut data = Vec::with_capacity((g.minor.len() + g.major.len()) * 3);
            for p in g.minor.iter().chain(&g.major) {
                data.extend_from_slice(p);
            }
            let vao = gl.create_vertex_array()?;
            gl.bind_vertex_array(Some(vao));
            let vbo = gl.create_buffer()?;
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &f32_bytes(&data), glow::STATIC_DRAW);
            self.bind_attribs(gl, 12, false, false);
            gl.bind_vertex_array(None);
            self.lines = Some(GpuLines {
                vao,
                vbo,
                minor: g.minor.len() as i32,
                major: g.major.len() as i32,
            });
        }
        Ok(())
    }

    fn upload_world(
        &mut self,
        gl: &glow::Context,
        w: Option<&crate::sim::terrain::WorldMesh>,
    ) -> Result<(), String> {
        unsafe {
            if let Some(old) = self.world.take() {
                gl.delete_vertex_array(old.vao);
                gl.delete_buffer(old.vbo);
                gl.delete_buffer(old.ibo);
            }
            let Some(wm) = w else {
                return Ok(());
            };
            if wm.indices.is_empty() || !wm.is_valid() {
                return Ok(());
            }
            let mut inter = Vec::with_capacity(wm.positions.len() * 10);
            for ((p, n), c) in wm.positions.iter().zip(&wm.normals).zip(&wm.colors) {
                inter.extend_from_slice(p);
                inter.extend_from_slice(n);
                inter.extend_from_slice(c);
            }
            let vao = gl.create_vertex_array()?;
            gl.bind_vertex_array(Some(vao));
            let vbo = gl.create_buffer()?;
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &f32_bytes(&inter), glow::STATIC_DRAW);
            let ibo = gl.create_buffer()?;
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ibo));
            gl.buffer_data_u8_slice(
                glow::ELEMENT_ARRAY_BUFFER,
                &u32_bytes(&wm.indices),
                glow::STATIC_DRAW,
            );
            self.bind_attribs(gl, 40, true, true);
            gl.bind_vertex_array(None);
            self.world = Some(GpuWorld {
                vao,
                vbo,
                ibo,
                count: wm.indices.len() as i32,
            });
        }
        Ok(())
    }

    fn ensure_target(&mut self, gl: &glow::Context, w: i32, h: i32) -> Result<(), String> {
        if let Some(t) = &self.target {
            if t.w == w && t.h == h {
                return Ok(());
            }
        }
        unsafe {
            self.free_target(gl);
            // Önce MSAA dene; olmazsa örneklemesiz.
            for samples in [self.samples, 0] {
                let fbo = gl.create_framebuffer()?;
                gl.bind_framebuffer(glow::FRAMEBUFFER, Some(fbo));
                let color = gl.create_renderbuffer()?;
                gl.bind_renderbuffer(glow::RENDERBUFFER, Some(color));
                if samples > 0 {
                    gl.renderbuffer_storage_multisample(
                        glow::RENDERBUFFER,
                        samples,
                        glow::RGBA8,
                        w,
                        h,
                    );
                } else {
                    gl.renderbuffer_storage(glow::RENDERBUFFER, glow::RGBA8, w, h);
                }
                gl.framebuffer_renderbuffer(
                    glow::FRAMEBUFFER,
                    glow::COLOR_ATTACHMENT0,
                    glow::RENDERBUFFER,
                    Some(color),
                );
                let depth = gl.create_renderbuffer()?;
                gl.bind_renderbuffer(glow::RENDERBUFFER, Some(depth));
                if samples > 0 {
                    gl.renderbuffer_storage_multisample(
                        glow::RENDERBUFFER,
                        samples,
                        glow::DEPTH_COMPONENT24,
                        w,
                        h,
                    );
                } else {
                    gl.renderbuffer_storage(glow::RENDERBUFFER, glow::DEPTH_COMPONENT24, w, h);
                }
                gl.framebuffer_renderbuffer(
                    glow::FRAMEBUFFER,
                    glow::DEPTH_ATTACHMENT,
                    glow::RENDERBUFFER,
                    Some(depth),
                );
                gl.bind_renderbuffer(glow::RENDERBUFFER, None);
                let ok =
                    gl.check_framebuffer_status(glow::FRAMEBUFFER) == glow::FRAMEBUFFER_COMPLETE;
                while gl.get_error() != glow::NO_ERROR {}
                let mut resolve = None;
                let mut ok = ok;
                if ok && samples > 0 {
                    let rfbo = gl.create_framebuffer()?;
                    gl.bind_framebuffer(glow::FRAMEBUFFER, Some(rfbo));
                    let rcol = gl.create_renderbuffer()?;
                    gl.bind_renderbuffer(glow::RENDERBUFFER, Some(rcol));
                    gl.renderbuffer_storage(glow::RENDERBUFFER, glow::RGBA8, w, h);
                    gl.framebuffer_renderbuffer(
                        glow::FRAMEBUFFER,
                        glow::COLOR_ATTACHMENT0,
                        glow::RENDERBUFFER,
                        Some(rcol),
                    );
                    gl.bind_renderbuffer(glow::RENDERBUFFER, None);
                    if gl.check_framebuffer_status(glow::FRAMEBUFFER) == glow::FRAMEBUFFER_COMPLETE
                    {
                        resolve = Some((rfbo, rcol));
                    } else {
                        gl.delete_framebuffer(rfbo);
                        gl.delete_renderbuffer(rcol);
                        ok = false;
                    }
                    while gl.get_error() != glow::NO_ERROR {}
                }
                if ok {
                    self.samples = samples;
                    self.target = Some(Target {
                        fbo,
                        color,
                        depth,
                        resolve,
                        w,
                        h,
                    });
                    return Ok(());
                }
                gl.bind_framebuffer(glow::FRAMEBUFFER, None);
                gl.delete_framebuffer(fbo);
                gl.delete_renderbuffer(color);
                gl.delete_renderbuffer(depth);
            }
        }
        Err("çerçeve tamponu oluşturulamadı".into())
    }

    fn free_target(&mut self, gl: &glow::Context) {
        if let Some(t) = self.target.take() {
            unsafe {
                gl.delete_framebuffer(t.fbo);
                gl.delete_renderbuffer(t.color);
                gl.delete_renderbuffer(t.depth);
                if let Some((f, c)) = t.resolve {
                    gl.delete_framebuffer(f);
                    gl.delete_renderbuffer(c);
                }
            }
        }
    }

    /// Çizim MSAA ile başarısız olduysa örneklemesiz yola geçer. Geçilebildiyse `true`
    /// (o zaman bir sonraki kare yeniden denenir; değilse 2D'ye düşülür).
    pub fn disable_msaa(&mut self, gl: &glow::Context) -> bool {
        if self.samples == 0 {
            return false;
        }
        self.samples = 0;
        self.free_target(gl);
        unsafe {
            gl.bind_framebuffer(glow::FRAMEBUFFER, None);
            while gl.get_error() != glow::NO_ERROR {}
        }
        true
    }

    /// Bir kareyi çizer. `info` egui'nin geri çağrı bilgisidir.
    pub fn paint(
        &mut self,
        gl: &glow::Context,
        info: &egui::PaintCallbackInfo,
        out_fbo: Option<glow::Framebuffer>,
        f: &FrameData,
    ) -> Result<(), String> {
        let vp = info.viewport_in_pixels();
        let (w, h) = (vp.width_px, vp.height_px);
        if w <= 0 || h <= 0 {
            return Ok(());
        }
        if self.scene_version != f.scene_version {
            self.upload_scene(gl, &f.scene)?;
            self.scene_version = f.scene_version;
        }
        if self.grid_version != f.grid.version {
            self.upload_grid(gl, &f.grid)?;
            self.grid_version = f.grid.version;
        }
        let target_world_ver = f.world.as_ref().map_or(u64::MAX - 1, |wm| wm.version);
        if self.world_version != target_world_ver {
            self.upload_world(gl, f.world.as_deref())?;
            self.world_version = target_world_ver;
        }
        self.ensure_target(gl, w, h)?;
        let Some(target) = &self.target else {
            return Err("hedef yok".into());
        };
        unsafe {
            // egui'den kalan bayat GL hatası bu karede yanlış alarm vermesin.
            while gl.get_error() != glow::NO_ERROR {}
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(target.fbo));
            gl.viewport(0, 0, w, h);
            gl.disable(glow::SCISSOR_TEST);
            gl.color_mask(true, true, true, true);
            gl.depth_mask(true);
            gl.clear_color(f.clear[0], f.clear[1], f.clear[2], 1.0);
            gl.clear_depth_f32(1.0);
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.disable(glow::CULL_FACE);
            gl.disable(glow::BLEND);

            gl.use_program(Some(self.program));
            let ident = Mat4::IDENTITY.to_cols_array();
            gl.uniform_matrix_4_f32_slice(self.u_model.as_ref(), false, &ident);
            gl.uniform_3_f32(self.u_sky.as_ref(), f.sky[0], f.sky[1], f.sky[2]);
            gl.uniform_3_f32(self.u_gcol.as_ref(), f.ground[0], f.ground[1], f.ground[2]);
            gl.uniform_3_f32(
                self.u_sky_zenith.as_ref(),
                f.sky_zenith[0],
                f.sky_zenith[1],
                f.sky_zenith[2],
            );
            gl.uniform_3_f32(
                self.u_sky_mid.as_ref(),
                f.sky_mid[0],
                f.sky_mid[1],
                f.sky_mid[2],
            );
            gl.uniform_3_f32(
                self.u_fog_col.as_ref(),
                f.fog_color[0],
                f.fog_color[1],
                f.fog_color[2],
            );
            gl.uniform_2_f32(self.u_fog_range.as_ref(), f.fog_range[0], f.fog_range[1]);

            if self.world.is_some() {
                if self.shadow_quad.is_none() {
                    self.shadow_quad = Some(make_quad(gl, self.a_pos, self.a_nrm, self.a_col)?);
                }
                if let Some((vao, _)) = &self.shadow_quad {
                    gl.disable(glow::DEPTH_TEST);
                    gl.depth_mask(false);
                    gl.uniform_matrix_4_f32_slice(self.u_inv_vp.as_ref(), false, &f.world_inv_vp);
                    gl.uniform_3_f32(
                        self.u_eye.as_ref(),
                        f.world_eye[0],
                        f.world_eye[1],
                        f.world_eye[2],
                    );
                    gl.uniform_3_f32(
                        self.u_light.as_ref(),
                        f.world_light[0],
                        f.world_light[1],
                        f.world_light[2],
                    );
                    gl.uniform_1_f32(self.u_mode.as_ref(), 3.0);
                    gl.bind_vertex_array(Some(*vao));
                    gl.draw_arrays(glow::TRIANGLES, 0, 6);
                    gl.depth_mask(true);
                    gl.enable(glow::DEPTH_TEST);
                }
            }

            if let Some(world) = &self.world {
                gl.uniform_matrix_4_f32_slice(self.u_vp.as_ref(), false, &f.world_vp);
                gl.uniform_matrix_4_f32_slice(self.u_model.as_ref(), false, &ident);
                gl.uniform_1_f32(self.u_world_kind.as_ref(), f.world_kind);
                gl.uniform_3_f32(
                    self.u_light.as_ref(),
                    f.world_light[0],
                    f.world_light[1],
                    f.world_light[2],
                );
                gl.uniform_3_f32(
                    self.u_eye.as_ref(),
                    f.world_eye[0],
                    f.world_eye[1],
                    f.world_eye[2],
                );
                gl.uniform_3_f32(
                    self.u_fill.as_ref(),
                    f.world_fill[0],
                    f.world_fill[1],
                    f.world_fill[2],
                );
                gl.uniform_3_f32(self.u_off.as_ref(), 0.0, 0.0, 0.0);
                gl.uniform_4_f32(self.u_mat.as_ref(), 0.90, 0.0, 4.0, 1.0);
                gl.uniform_4_f32(self.u_color.as_ref(), 1.0, 1.0, 1.0, 1.0);
                gl.uniform_1_f32(self.u_mode.as_ref(), 1.0);
                gl.bind_vertex_array(Some(world.vao));
                gl.draw_elements(glow::TRIANGLES, world.count, glow::UNSIGNED_INT, 0);
            }
            gl.uniform_1_f32(self.u_world_kind.as_ref(), -1.0);
            let preset_f = match f.lighting_preset {
                LightingPreset::Studio => 0.0_f32,
                LightingPreset::Outdoor => 1.0_f32,
                LightingPreset::Blueprint => 2.0_f32,
            };
            gl.uniform_1_f32(self.u_preset.as_ref(), preset_f);
            gl.uniform_2_f32(self.u_fog_range.as_ref(), 0.0, 0.0);
            let sb = if f.scene_bounds.iter().all(|v| v.is_finite()) {
                [
                    f.scene_bounds[0],
                    f.scene_bounds[1],
                    f.scene_bounds[2],
                    f.scene_bounds[3].max(0.05),
                ]
            } else {
                [0.0, 0.0, 0.0, 0.5]
            };
            gl.uniform_4_f32(self.u_scene_bounds.as_ref(), sb[0], sb[1], sb[2], sb[3]);
            gl.uniform_matrix_4_f32_slice(self.u_vp.as_ref(), false, &f.view_proj);
            gl.uniform_matrix_4_f32_slice(self.u_model.as_ref(), false, &ident);
            gl.uniform_3_f32(
                self.u_light.as_ref(),
                f.light_dir[0],
                f.light_dir[1],
                f.light_dir[2],
            );
            gl.uniform_3_f32(self.u_eye.as_ref(), f.eye[0], f.eye[1], f.eye[2]);
            gl.uniform_3_f32(
                self.u_fill.as_ref(),
                f.fill_dir[0],
                f.fill_dir[1],
                f.fill_dir[2],
            );

            let color_of = |k: PartKind| f.colors.iter().find(|(c, _)| *c == k).map(|(_, c)| *c);
            let mat_of = |k: PartKind| {
                f.materials
                    .iter()
                    .find(|(c, _)| *c == k)
                    .map(|(_, m)| *m)
                    .unwrap_or([0.45, 0.0, 0.0, 1.0])
            };

            let off_of = |k: PartKind| {
                f.offsets
                    .iter()
                    .find(|(c, _)| *c == k)
                    .map(|(_, o)| *o)
                    .unwrap_or([0.0; 3])
            };
            // Alfası 1'den küçük renkler (Yapı biçiminde dış yüzey, pervane diski) son geçişte.
            let is_clear =
                |k: PartKind| k.translucent() || color_of(k).is_some_and(|c| c[3] < 0.999);
            let has_dyn = f.dynamic.is_some();
            // 1) Opak parçalar
            gl.uniform_1_f32(self.u_mode.as_ref(), 1.0);
            for m in self.meshes.iter().filter(|m| {
                !is_clear(m.kind)
                    && !(has_dyn && matches!(m.kind, PartKind::Control | PartKind::Prop))
            }) {
                let Some(c) = color_of(m.kind) else { continue };
                let o = off_of(m.kind);
                gl.uniform_3_f32(self.u_off.as_ref(), o[0], o[1], o[2]);
                let mt = mat_of(m.kind);
                gl.uniform_4_f32(self.u_mat.as_ref(), mt[0], mt[1], mt[2], mt[3]);
                gl.uniform_4_f32(self.u_color.as_ref(), c[0], c[1], c[2], c[3]);
                gl.bind_vertex_array(Some(m.buf.vao));
                gl.draw_elements(glow::TRIANGLES, m.buf.count, glow::UNSIGNED_INT, 0);
            }
            if let Some(dynp) = &f.dynamic {
                gl.uniform_3_f32(self.u_off.as_ref(), 0.0, 0.0, 0.0);
                if let Some(c) = color_of(PartKind::Control) {
                    let mt = mat_of(PartKind::Control);
                    gl.uniform_4_f32(self.u_mat.as_ref(), mt[0], mt[1], mt[2], mt[3]);
                    gl.uniform_4_f32(self.u_color.as_ref(), c[0], c[1], c[2], c[3]);
                    for (idx, buf_opt) in self.control_meshes.iter().enumerate() {
                        let Some(buf) = buf_opt else { continue };
                        let mat = dynp.control_models.get(idx).unwrap_or(&ident);
                        gl.uniform_matrix_4_f32_slice(self.u_model.as_ref(), false, mat);
                        gl.bind_vertex_array(Some(buf.vao));
                        gl.draw_elements(glow::TRIANGLES, buf.count, glow::UNSIGNED_INT, 0);
                    }
                }
                if let Some(c) = color_of(PartKind::Prop) {
                    let mt = mat_of(PartKind::Prop);
                    gl.uniform_4_f32(self.u_mat.as_ref(), mt[0], mt[1], mt[2], mt[3]);
                    gl.uniform_4_f32(self.u_color.as_ref(), c[0], c[1], c[2], c[3]);
                    for (idx, rot) in self.rotor_meshes.iter().enumerate() {
                        let Some(buf) = &rot.prop else { continue };
                        let mat = dynp.prop_models.get(idx).unwrap_or(&ident);
                        gl.uniform_matrix_4_f32_slice(self.u_model.as_ref(), false, mat);
                        gl.bind_vertex_array(Some(buf.vao));
                        gl.draw_elements(glow::TRIANGLES, buf.count, glow::UNSIGNED_INT, 0);
                    }
                }
                gl.uniform_matrix_4_f32_slice(self.u_model.as_ref(), false, &ident);
            }
            gl.uniform_3_f32(self.u_off.as_ref(), 0.0, 0.0, 0.0);
            // 1b) Zemin temas gölgesi (derinliğe yazmadan, ızgaranın altında)
            if f.shadow_alpha > 0.0 && f.shadow[2] > 0.0 && f.shadow[3] > 0.0 {
                if self.shadow_quad.is_none() {
                    self.shadow_quad = Some(make_quad(gl, self.a_pos, self.a_nrm, self.a_col)?);
                }
                if let Some((vao, _)) = &self.shadow_quad {
                    gl.enable(glow::BLEND);
                    gl.blend_func_separate(
                        glow::SRC_ALPHA,
                        glow::ONE_MINUS_SRC_ALPHA,
                        glow::ONE,
                        glow::ONE_MINUS_SRC_ALPHA,
                    );
                    gl.depth_mask(false);
                    gl.uniform_1_f32(self.u_mode.as_ref(), 2.0);
                    gl.uniform_4_f32(
                        self.u_shadow.as_ref(),
                        f.shadow[0],
                        f.shadow[1],
                        f.shadow[2],
                        f.shadow[3],
                    );
                    gl.uniform_1_f32(self.u_ground.as_ref(), f.ground_z);
                    gl.uniform_4_f32(self.u_color.as_ref(), 0.0, 0.0, 0.0, f.shadow_alpha);
                    gl.bind_vertex_array(Some(*vao));
                    gl.draw_arrays(glow::TRIANGLES, 0, 6);
                    gl.depth_mask(true);
                    gl.disable(glow::BLEND);
                }
            }
            // 2) Zemin ızgarası (aydınlatmasız çizgiler)
            if let Some(l) = &self.lines {
                gl.enable(glow::BLEND);
                gl.blend_func_separate(
                    glow::SRC_ALPHA,
                    glow::ONE_MINUS_SRC_ALPHA,
                    glow::ONE,
                    glow::ONE_MINUS_SRC_ALPHA,
                );
                gl.depth_mask(false);
                gl.uniform_1_f32(self.u_mode.as_ref(), 0.0);
                gl.bind_vertex_array(Some(l.vao));
                let c = f.grid_minor;
                gl.uniform_4_f32(self.u_color.as_ref(), c[0], c[1], c[2], c[3]);
                if l.minor > 0 {
                    gl.draw_arrays(glow::LINES, 0, l.minor);
                }
                let c = f.grid_major;
                gl.uniform_4_f32(self.u_color.as_ref(), c[0], c[1], c[2], c[3]);
                if l.major > 0 {
                    gl.draw_arrays(glow::LINES, l.minor, l.major);
                }
            }
            // 3) Yarı saydam pervane diskleri (derinliğe yazmadan)
            gl.enable(glow::BLEND);
            gl.blend_func_separate(
                glow::SRC_ALPHA,
                glow::ONE_MINUS_SRC_ALPHA,
                glow::ONE,
                glow::ONE_MINUS_SRC_ALPHA,
            );
            gl.depth_mask(false);
            gl.uniform_1_f32(self.u_mode.as_ref(), 1.0);
            if let Some(dynp) = &f.dynamic {
                if let Some(c) = color_of(PartKind::Rotor) {
                    let mt = mat_of(PartKind::Rotor);
                    gl.uniform_4_f32(self.u_mat.as_ref(), mt[0], mt[1], mt[2], mt[3]);
                    gl.uniform_3_f32(self.u_off.as_ref(), 0.0, 0.0, 0.0);
                    gl.uniform_matrix_4_f32_slice(self.u_model.as_ref(), false, &ident);
                    for (idx, rot) in self.rotor_meshes.iter().enumerate() {
                        let Some(buf) = &rot.disc else { continue };
                        let alpha = dynp.disc_alphas.get(idx).copied().unwrap_or(0.0);
                        if alpha <= 0.005 {
                            continue;
                        }
                        gl.uniform_4_f32(self.u_color.as_ref(), c[0], c[1], c[2], c[3] * alpha);
                        gl.bind_vertex_array(Some(buf.vao));
                        gl.draw_elements(glow::TRIANGLES, buf.count, glow::UNSIGNED_INT, 0);
                    }
                }
            }
            for m in self
                .meshes
                .iter()
                .filter(|m| is_clear(m.kind) && !(has_dyn && m.kind == PartKind::Rotor))
            {
                let Some(c) = color_of(m.kind) else { continue };
                let o = off_of(m.kind);
                gl.uniform_3_f32(self.u_off.as_ref(), o[0], o[1], o[2]);
                let mt = mat_of(m.kind);
                gl.uniform_4_f32(self.u_mat.as_ref(), mt[0], mt[1], mt[2], mt[3]);
                gl.uniform_4_f32(self.u_color.as_ref(), c[0], c[1], c[2], c[3]);
                gl.bind_vertex_array(Some(m.buf.vao));
                gl.draw_elements(glow::TRIANGLES, m.buf.count, glow::UNSIGNED_INT, 0);
            }
            gl.bind_vertex_array(None);
            gl.depth_mask(true);
            gl.disable(glow::DEPTH_TEST);

            // 4) MSAA ise önce örneklemesiz ara tampona çöz.
            let mut src = target.fbo;
            if let Some((rfbo, _)) = target.resolve {
                gl.bind_framebuffer(glow::READ_FRAMEBUFFER, Some(target.fbo));
                gl.bind_framebuffer(glow::DRAW_FRAMEBUFFER, Some(rfbo));
                gl.blit_framebuffer(
                    0,
                    0,
                    w,
                    h,
                    0,
                    0,
                    w,
                    h,
                    glow::COLOR_BUFFER_BIT,
                    glow::NEAREST,
                );
                src = rfbo;
            }
            // 5) Görünüm dikdörtgenine kopyala (makas egui'nin kırpma alanına göre).
            let clip = info.clip_rect_in_pixels();
            gl.bind_framebuffer(glow::READ_FRAMEBUFFER, Some(src));
            gl.bind_framebuffer(glow::DRAW_FRAMEBUFFER, out_fbo);
            gl.enable(glow::SCISSOR_TEST);
            gl.scissor(
                clip.left_px,
                clip.from_bottom_px,
                clip.width_px,
                clip.height_px,
            );
            gl.blit_framebuffer(
                0,
                0,
                w,
                h,
                vp.left_px,
                vp.from_bottom_px,
                vp.left_px + w,
                vp.from_bottom_px + h,
                glow::COLOR_BUFFER_BIT,
                glow::NEAREST,
            );
            gl.bind_framebuffer(glow::FRAMEBUFFER, out_fbo);
            gl.use_program(None);
            let err = gl.get_error();
            if err != glow::NO_ERROR {
                while gl.get_error() != glow::NO_ERROR {}
                return Err(format!("GL hata kodu {err:#x}"));
            }
        }
        Ok(())
    }
}

/// Bir renk (0..255) → GL rengi (0..1).
pub fn rgba(c: egui::Color32, alpha: f32) -> [f32; 4] {
    [
        c.r() as f32 / 255.0,
        c.g() as f32 / 255.0,
        c.b() as f32 / 255.0,
        alpha.clamp(0.0, 1.0),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn byte_packing_roundtrips() {
        let b = f32_bytes(&[1.0, -2.5]);
        assert_eq!(b.len(), 8);
        assert_eq!(f32::from_ne_bytes([b[4], b[5], b[6], b[7]]), -2.5);
        assert_eq!(u32_bytes(&[7, 9]).len(), 8);
        let c = rgba(egui::Color32::from_rgb(255, 0, 51), 2.0);
        assert_eq!(c, [1.0, 0.0, 0.2, 1.0]);
    }

    #[test]
    fn lighting_preset_and_shader_guards_are_configured() {
        assert_eq!(LightingPreset::default(), LightingPreset::Studio);
        assert!(FS.contains("uniform float u_preset;"));
        assert!(FS.contains("max(q.x * q.x * q.x + q.y * q.y * q.y, 1e-12)"));
    }
}
