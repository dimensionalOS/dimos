// Copyright 2026 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! A camera's frames drawn offscreen with wgpu (Metal, Vulkan, GL; lavapipe without a GPU): the sun's shadow map, linear light in half floats with multisampling, then the stage's tone curve to 8-bit sRGB.

use std::collections::{BTreeSet, HashMap};

use glam::{Mat3, Mat4, Vec3};
use wgpu::util::DeviceExt;

use crate::lut::Agx;
use crate::scene::{Mujoco, Scene, Vertex};

const LIGHT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const SHOWN: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;

/// How a camera draws.
#[derive(Clone, Debug)]
pub struct Options {
    pub width: u32,
    pub height: u32,
    /// Vertical field of view, degrees.
    pub fovy: f32,
    /// Nothing nearer the lens than this, meters.
    pub near: f32,
    pub shadows: bool,
    /// Texels on a side of the sun's shadow map.
    pub shadow_size: u32,
    /// Multisamples a pixel (1 or 4).
    pub samples: u32,
    /// The tone curve: "agx", "neutral", "linear", "none" ("filmic" is shown without one), None: the raw clipped light MuJoCo writes.
    pub tone_map: Option<String>,
    /// MuJoCo's headlight; None: on only when the stage brings no lights.
    pub headlight: Option<bool>,
    /// The stage's lamps (RectLight, DiskLight, SphereLight) light it.
    pub lamps: bool,
    /// The stage's grade: AgX look contrast and saturation, and a vignette.
    pub grade: crate::scene::Grade,
    pub mujoco: Mujoco,
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct FrameUniform {
    view_proj: [[f32; 4]; 4],
    light_view_proj: [[f32; 4]; 4],
    eye: [f32; 4],
    /// Toward the sun, and 1 when it casts shadows.
    to_sun: [f32; 4],
    /// The sun's irradiance, and 1 when there is a sun.
    sun: [f32; 4],
    /// Ambient light, and the number of lamps.
    ambient: [f32; 4],
    /// The headlight's diffuse (its ambient is in `ambient`).
    headlight: [f32; 4],
    /// A shadow-map texel's width in the world, which a lookup steps off its surface.
    shadow_texel: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct LampUniform {
    /// Position, and 1 when it shines every way.
    position: [f32; 4],
    /// The way it faces, and its cone's cosine (-1: none).
    axis: [f32; 4],
    /// Intensity, and its cone's softness.
    intensity: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct MaterialUniform {
    color: [f32; 4],
    emission: [f32; 4],
    /// Roughness, opacity, textured.
    params: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct ToneUniform {
    egamut: [[f32; 4]; 3],
    /// Low stop, high stop, curve, LUT size.
    range: [f32; 4],
    /// AgX look contrast and saturation, the vignette's darkening at the corners.
    grade: [f32; 4],
}

const SHADER: &str = r#"
struct Frame { view_proj: mat4x4<f32>, light_view_proj: mat4x4<f32>, eye: vec4<f32>, to_sun: vec4<f32>, sun: vec4<f32>, ambient: vec4<f32>, headlight: vec4<f32>, shadow_texel: vec4<f32> };
struct Lamp { position: vec4<f32>, axis: vec4<f32>, intensity: vec4<f32> };
struct Mat { color: vec4<f32>, emission: vec4<f32>, params: vec4<f32> };
@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var shadow_map: texture_depth_2d;
@group(0) @binding(2) var shadow_sampler: sampler_comparison;
@group(0) @binding(3) var<storage, read> lamps: array<Lamp>;
@group(1) @binding(0) var<uniform> mat: Mat;
@group(1) @binding(1) var albedo: texture_2d<f32>;
@group(1) @binding(2) var albedo_sampler: sampler;
@group(2) @binding(0) var<uniform> model: mat4x4<f32>;

const SPECULAR: f32 = __SPECULAR__;

struct VOut { @builtin(position) clip: vec4<f32>, @location(0) world: vec3<f32>, @location(1) normal: vec3<f32>, @location(2) uv: vec2<f32> };

@vertex fn vs(@location(0) position: vec3<f32>, @location(1) normal: vec3<f32>, @location(2) uv: vec2<f32>) -> VOut {
    var o: VOut;
    let world = model * vec4<f32>(position, 1.0);
    o.clip = frame.view_proj * world;
    o.world = world.xyz;
    // A body's model matrix is rigid, so it turns normals as it turns points.
    o.normal = (model * vec4<f32>(normal, 0.0)).xyz;
    o.uv = uv;
    return o;
}

fn sunlit(world: vec3<f32>, n: vec3<f32>) -> f32 {
    if (frame.to_sun.w < 0.5) { return 1.0; }
    let texel = 1.0 / f32(textureDimensions(shadow_map).x);
    // Offset along the normal by a texel's width, so a surface does not shadow itself.
    let p = frame.light_view_proj * vec4<f32>(world + n * frame.shadow_texel.x, 1.0);
    let uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0) { return 1.0; }
    var lit = 0.0;
    for (var i = -1; i <= 1; i++) {
        for (var j = -1; j <= 1; j++) {
            lit += textureSampleCompareLevel(shadow_map, shadow_sampler, uv + vec2<f32>(f32(i), f32(j)) * texel, p.z);
        }
    }
    return lit / 9.0;
}

// MuJoCo's Phong: a light's diffuse times n.l, and its specular times pow(n.h, shininess * 128) where n.l > 0.
fn phong(n: vec3<f32>, l: vec3<f32>, view: vec3<f32>, base: vec3<f32>) -> vec3<f32> {
    let ndl = max(dot(n, l), 0.0);
    let shininess = 1.0 - mat.params.x;
    let spec = select(0.0, SPECULAR * shininess * pow(max(dot(n, normalize(l + view)), 0.0), max(shininess * 128.0, 1.0)), ndl > 0.0);
    return base * ndl + vec3<f32>(spec);
}

fn shade(v: VOut, front: bool) -> vec4<f32> {
    var base = mat.color.rgb;
    if (mat.params.z > 0.5) { base *= textureSample(albedo, albedo_sampler, vec2<f32>(v.uv.x, 1.0 - v.uv.y)).rgb; }
    var n = normalize(v.normal);
    if (!front) { n = -n; }
    let view = normalize(frame.eye.xyz - v.world);
    var light = base * frame.ambient.rgb + mat.emission.rgb;
    if (frame.sun.w > 0.5) {
        light += frame.sun.rgb * phong(n, frame.to_sun.xyz, view, base) * sunlit(v.world, n);
    }
    light += frame.headlight.rgb * phong(n, view, view, base);
    let count = u32(frame.ambient.w);
    for (var i = 0u; i < count; i++) {
        let lamp = lamps[i];
        let to_lamp = lamp.position.xyz - v.world;
        let d2 = max(dot(to_lamp, to_lamp), 1e-6);
        let l = to_lamp * inverseSqrt(d2);
        let off_axis = dot(lamp.axis.xyz, -l);
        var facing = select(max(off_axis, 0.0), 1.0, lamp.position.w > 0.5);
        // UsdLux shaping: nothing outside the cone, its outer `softness` share fading in.
        if (lamp.axis.w > -1.0) {
            let edge = lamp.axis.w;
            facing *= smoothstep(edge, mix(edge, 1.0, lamp.intensity.w) + 1e-4, off_axis);
        }
        light += lamp.intensity.rgb * facing / d2 * phong(n, l, view, base);
    }
    return vec4<f32>(light, mat.params.y);
}

@fragment fn fs(v: VOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    return shade(v, front);
}
"#;

// The dome's latlong texture behind everything, looked up along each pixel's ray as Hydra Storm does (+Y its top row, +Z its middle column).
const SKY: &str = r#"
struct Sky { inverse_view_proj: mat4x4<f32>, eye: vec4<f32>, dome_from_world: mat3x3<f32>, radiance: vec4<f32> };
@group(0) @binding(0) var<uniform> sky: Sky;
@group(0) @binding(1) var dome: texture_2d<f32>;
@group(0) @binding(2) var dome_sampler: sampler;

struct VOut { @builtin(position) clip: vec4<f32>, @location(0) ndc: vec2<f32> };

@vertex fn vs(@builtin(vertex_index) i: u32) -> VOut {
    let xy = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0;
    var o: VOut;
    o.clip = vec4<f32>(xy, 0.0, 1.0);
    o.ndc = xy;
    return o;
}

@fragment fn fs(v: VOut) -> @location(0) vec4<f32> {
    // A point on the near plane (depth 1, reversed) along the pixel's ray.
    let near = sky.inverse_view_proj * vec4<f32>(v.ndc, 1.0, 1.0);
    let d = normalize(sky.dome_from_world * (near.xyz / near.w - sky.eye.xyz));
    let pi = 3.14159265;
    let uv = vec2<f32>((atan2(d.z, d.x) + 0.5 * pi) / (2.0 * pi), acos(clamp(d.y, -1.0, 1.0)) / pi);
    return vec4<f32>(sky.radiance.rgb * textureSampleLevel(dome, dome_sampler, fract(uv), 0.0).rgb, 1.0);
}
"#;

const SHADOW: &str = r#"
struct Frame { view_proj: mat4x4<f32>, light_view_proj: mat4x4<f32> };
@group(0) @binding(0) var<uniform> frame: Frame;
@group(1) @binding(0) var<uniform> model: mat4x4<f32>;

@vertex fn vs(@location(0) position: vec3<f32>) -> @builtin(position) vec4<f32> {
    return frame.light_view_proj * model * vec4<f32>(position, 1.0);
}
"#;

const TONE: &str = r#"
struct Tone { egamut: mat3x3<f32>, range: vec4<f32>, grade: vec4<f32> };
@group(0) @binding(0) var light: texture_2d<f32>;
@group(0) @binding(1) var lut: texture_3d<f32>;
@group(0) @binding(2) var lut_sampler: sampler;
@group(0) @binding(3) var<uniform> tone: Tone;

@vertex fn vs(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    let xy = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u));
    return vec4<f32>(xy * 2.0 - 1.0, 0.0, 1.0);
}

// The sRGB transfer curve IEC 61966-2-1 defines.
fn srgb(x: vec3<f32>) -> vec3<f32> {
    let c = clamp(x, vec3<f32>(0.0), vec3<f32>(1.0));
    return select(1.055 * pow(c, vec3<f32>(1.0 / 2.4)) - 0.055, 12.92 * c, c <= vec3<f32>(0.0031308));
}

// Khronos PBR Neutral (KhronosGroup/ToneMapping), as look.py's pbr_neutral.
fn neutral(color: vec3<f32>) -> vec3<f32> {
    let start = 0.8 - 0.04;
    let desaturation = 0.15;
    let low = min(color.r, min(color.g, color.b));
    let offset = select(0.04, low - 6.25 * low * low, low < 0.08);
    var c = color - offset;
    let peak = max(c.r, max(c.g, c.b));
    if (peak < start) { return c; }
    let span = 1.0 - start;
    let new_peak = 1.0 - span * span / (peak + span - start);
    c *= new_peak / peak;
    let g = 1.0 - 1.0 / (desaturation * (peak - new_peak) + 1.0);
    return mix(c, vec3<f32>(new_peak), g);
}

@fragment fn fs(@builtin(position) p: vec4<f32>) -> @location(0) vec4<f32> {
    // A vignette: the light falls off as the squared distance from the middle, by `grade.z` at the corners.
    let size = vec2<f32>(textureDimensions(light));
    let off = (p.xy - 0.5 * size) / (0.5 * size);
    let c = textureLoad(light, vec2<i32>(p.xy), 0).rgb * (1.0 - tone.grade.z * 0.5 * dot(off, off));
    let curve = tone.range.z;
    // No curve: the light clipped at 1, as MuJoCo writes it.
    if (curve < 0.5) { return vec4<f32>(clamp(c, vec3<f32>(0.0), vec3<f32>(1.0)), 1.0); }
    if (curve < 1.5) { return vec4<f32>(srgb(c), 1.0); }
    if (curve > 2.5) { return vec4<f32>(srgb(neutral(c)), 1.0); }
    // AgX: Linear Rec.709 -> E-Gamut, the lg2 allocation, the LUT, then Rec.1886's 2.4 power to sRGB (look.py's agx).
    let low = tone.range.x;
    let high = tone.range.y;
    let stops = log2(max(tone.egamut * c, vec3<f32>(exp2(low))));
    var encoded = clamp((stops - low) / (high - low), vec3<f32>(0.0), vec3<f32>(1.0));
    // An AgX look in its log encoding (Blender's log-style grading): contrast about middle grey, then saturation.
    let pivot = (log2(0.18) - low) / (high - low);
    encoded = clamp(vec3<f32>(pivot) + tone.grade.x * (encoded - vec3<f32>(pivot)), vec3<f32>(0.0), vec3<f32>(1.0));
    let luma = dot(encoded, vec3<f32>(0.2126, 0.7152, 0.0722));
    encoded = clamp(vec3<f32>(luma) + tone.grade.y * (encoded - vec3<f32>(luma)), vec3<f32>(0.0), vec3<f32>(1.0));
    let n = tone.range.w;
    let at = (encoded * (n - 1.0) + 0.5) / n;
    // The LUT's red runs slowest, so it is the texture's depth.
    let code = textureSampleLevel(lut, lut_sampler, vec3<f32>(at.b, at.g, at.r), 0.0).rgb;
    return vec4<f32>(srgb(pow(clamp(code, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.4))), 1.0);
}
"#;

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct SkyUniform {
    inverse_view_proj: [[f32; 4]; 4],
    eye: [f32; 4],
    dome_from_world: [[f32; 4]; 3],
    radiance: [f32; 4],
}

/// The dome's texture drawn behind the stage.
struct Sky {
    pipeline: wgpu::RenderPipeline,
    bind: wgpu::BindGroup,
    buffer: wgpu::Buffer,
    uniform: SkyUniform,
}

struct Draw {
    buffer: wgpu::Buffer,
    count: u32,
    material: usize,
    /// Its body's slot in the bodies' uniform buffer, 0 for the world's own.
    slot: u32,
}

pub struct Renderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pub adapter: wgpu::AdapterInfo,
    options: Options,
    frame_buffer: wgpu::Buffer,
    frame_bind: wgpu::BindGroup,
    shadow_bind: wgpu::BindGroup,
    bodies_buffer: wgpu::Buffer,
    bodies_bind: wgpu::BindGroup,
    materials: Vec<(wgpu::BindGroup, bool)>,
    opaque: wgpu::RenderPipeline,
    blended: wgpu::RenderPipeline,
    shadow_pipeline: wgpu::RenderPipeline,
    tone_pipeline: wgpu::RenderPipeline,
    tone_bind: wgpu::BindGroup,
    statics: Vec<Draw>,
    moving: Vec<Draw>,
    /// A model matrix's slot in the bodies' uniform buffer: the device's dynamic-offset alignment.
    slot: u64,
    /// The bodies that move, by the slot their model matrix has.
    slots: Vec<usize>,
    shadow: wgpu::Texture,
    shadow_view: wgpu::TextureView,
    /// The shadow of the world's own parts, drawn once and copied under the moving bodies' each frame.
    static_shadow: Option<wgpu::Texture>,
    shadow_drawn: bool,
    multisampled: Option<wgpu::TextureView>,
    light: wgpu::TextureView,
    depth: wgpu::TextureView,
    shown: wgpu::Texture,
    shown_view: wgpu::TextureView,
    readback: wgpu::Buffer,
    row: u32,
    sky: Vec3,
    /// The dome's texture, drawn over `sky` when it has one.
    sky_texture: Option<Sky>,
    light_view_proj: Mat4,
    frame: FrameUniform,
}

fn texture(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    path: &str,
    raw: bool,
) -> Result<wgpu::TextureView, String> {
    let image = image::open(path)
        .map_err(|e| format!("{path}: {e}"))?
        .to_rgba8();
    let levels = 32 - image.width().max(image.height()).leading_zeros();
    let format = if raw {
        wgpu::TextureFormat::Rgba8Unorm
    } else {
        wgpu::TextureFormat::Rgba8UnormSrgb
    };
    let made = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(path),
        size: wgpu::Extent3d {
            width: image.width(),
            height: image.height(),
            depth_or_array_layers: 1,
        },
        mip_level_count: levels,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let mut level = image;
    for mip in 0..levels {
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &made,
                mip_level: mip,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &level,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(4 * level.width()),
                rows_per_image: Some(level.height()),
            },
            wgpu::Extent3d {
                width: level.width(),
                height: level.height(),
                depth_or_array_layers: 1,
            },
        );
        let (w, h) = ((level.width() / 2).max(1), (level.height() / 2).max(1));
        level = image::imageops::resize(&level, w, h, image::imageops::FilterType::Triangle);
    }
    Ok(made.create_view(&Default::default()))
}

/// A latlong HDR image (half floats, linear) and its mean radiance over the sphere, each row weighted by the solid angle it spans.
fn latlong(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    path: &str,
) -> Result<(wgpu::TextureView, Vec3), String> {
    let image = image::open(path)
        .map_err(|e| format!("{path}: {e}"))?
        .to_rgba32f();
    let (width, height) = image.dimensions();
    let (mut sum, mut weights) = (Vec3::ZERO, 0.0);
    for (y, row) in image.rows().enumerate() {
        let weight = (std::f32::consts::PI * (y as f32 + 0.5) / height as f32).sin();
        for pixel in row {
            sum += Vec3::new(pixel[0], pixel[1], pixel[2]) * weight;
            weights += weight;
        }
    }
    let texels: Vec<u16> = image.as_raw().iter().map(|&c| half(c)).collect();
    let made = device.create_texture_with_data(
        queue,
        &wgpu::TextureDescriptor {
            label: Some(path),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        },
        wgpu::util::TextureDataOrder::LayerMajor,
        bytemuck::cast_slice(&texels),
    );
    Ok((
        made.create_view(&Default::default()),
        sum / weights.max(f32::EPSILON),
    ))
}

fn uniform_entry(
    binding: u32,
    visibility: wgpu::ShaderStages,
    dynamic: bool,
) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Uniform,
            has_dynamic_offset: dynamic,
            min_binding_size: None,
        },
        count: None,
    }
}

fn texture_entry(
    binding: u32,
    sample_type: wgpu::TextureSampleType,
    dimension: wgpu::TextureViewDimension,
) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::FRAGMENT,
        ty: wgpu::BindingType::Texture {
            sample_type,
            view_dimension: dimension,
            multisampled: false,
        },
        count: None,
    }
}

fn sampler_entry(binding: u32, kind: wgpu::SamplerBindingType) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::FRAGMENT,
        ty: wgpu::BindingType::Sampler(kind),
        count: None,
    }
}

fn curve(tone_map: Option<&str>) -> f32 {
    match tone_map {
        None => 0.0,
        Some("agx") => 2.0,
        Some("neutral") => 3.0,
        Some("linear" | "none") => 1.0,
        Some(other) => {
            tracing::warn!("{other} tone mapping is not implemented; showing it without a curve");
            1.0
        }
    }
}

impl Renderer {
    /// A renderer of `scene` without the parts of `hidden` bodies; `slot_of` names each moving body's parts.
    pub fn new(
        scene: &Scene,
        moving: &BTreeSet<usize>,
        hidden: &BTreeSet<usize>,
        agx: &Agx,
        options: Options,
    ) -> Result<Renderer, String> {
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
            backends: wgpu::Backends::from_env().unwrap_or(wgpu::Backends::PRIMARY),
            ..Default::default()
        });
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            force_fallback_adapter: false,
            compatible_surface: None,
        }))
        .map_err(|e| {
            format!(
                "no GPU adapter (a software one, lavapipe or llvmpipe, does without a GPU): {e}"
            )
        })?;
        let info = adapter.get_info();
        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            label: Some("sim2 camera"),
            required_features: wgpu::Features::empty(),
            required_limits: wgpu::Limits::downlevel_defaults().using_resolution(adapter.limits()),
            memory_hints: wgpu::MemoryHints::MemoryUsage,
            trace: wgpu::Trace::Off,
        }))
        .map_err(|e| e.to_string())?;
        let samples = if options.samples > 1 { 4 } else { 1 };
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("shade"),
            source: wgpu::ShaderSource::Wgsl(
                SHADER
                    .replace("__SPECULAR__", &format!("{:?}", options.mujoco.specular))
                    .into(),
            ),
        });
        let shadow_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("shadow"),
            source: wgpu::ShaderSource::Wgsl(SHADOW.into()),
        });
        let tone_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("tone"),
            source: wgpu::ShaderSource::Wgsl(TONE.into()),
        });

        let shadow_size = if options.shadows {
            options.shadow_size.max(1)
        } else {
            1
        };
        let shadow_texture = |usage| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: Some("shadow"),
                size: wgpu::Extent3d {
                    width: shadow_size,
                    height: shadow_size,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: DEPTH,
                usage,
                view_formats: &[],
            })
        };
        let shadow = shadow_texture(
            wgpu::TextureUsages::RENDER_ATTACHMENT
                | wgpu::TextureUsages::TEXTURE_BINDING
                | wgpu::TextureUsages::COPY_DST,
        );
        let shadow_view = shadow.create_view(&Default::default());
        let shadow_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });

        let frame_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("frame"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let lamps: Vec<LampUniform> = if options.lamps {
            scene
                .lamps
                .iter()
                .map(|l| LampUniform {
                    position: [
                        l.position.x,
                        l.position.y,
                        l.position.z,
                        if l.omni { 1.0 } else { 0.0 },
                    ],
                    axis: [l.axis.x, l.axis.y, l.axis.z, l.cone],
                    intensity: [l.intensity.x, l.intensity.y, l.intensity.z, l.softness],
                })
                .collect()
        } else {
            Vec::new()
        };
        // A storage buffer may not be empty, so a stage without lamps has one dark one.
        let lamp_data = if lamps.is_empty() {
            vec![LampUniform::zeroed_lamp()]
        } else {
            lamps.clone()
        };
        let lamp_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("lamps"),
            contents: bytemuck::cast_slice(&lamp_data),
            usage: wgpu::BufferUsages::STORAGE,
        });
        let frame_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("frame"),
            entries: &[
                uniform_entry(0, wgpu::ShaderStages::VERTEX_FRAGMENT, false),
                texture_entry(
                    1,
                    wgpu::TextureSampleType::Depth,
                    wgpu::TextureViewDimension::D2,
                ),
                sampler_entry(2, wgpu::SamplerBindingType::Comparison),
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let frame_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("frame"),
            layout: &frame_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: frame_buffer.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&shadow_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&shadow_sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: lamp_buffer.as_entire_binding(),
                },
            ],
        });
        let shadow_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("shadow"),
            entries: &[uniform_entry(0, wgpu::ShaderStages::VERTEX, false)],
        });
        let shadow_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("shadow"),
            layout: &shadow_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: frame_buffer.as_entire_binding(),
            }],
        });

        // Slot 0 is the world's own frame; each moving body that is drawn has the next.
        let slot = u64::from(device.limits().min_uniform_buffer_offset_alignment)
            .max(std::mem::size_of::<Mat4>() as u64);
        let slots: Vec<usize> = moving
            .iter()
            .copied()
            .filter(|body| {
                !hidden.contains(body) && scene.parts.iter().any(|p| p.body == Some(*body))
            })
            .collect();
        let slot_of: HashMap<usize, u32> = slots
            .iter()
            .enumerate()
            .map(|(i, &body)| (body, i as u32 + 1))
            .collect();
        let bodies_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("bodies"),
            size: slot * (slots.len() as u64 + 1),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(
            &bodies_buffer,
            0,
            bytemuck::bytes_of(&Mat4::IDENTITY.to_cols_array()),
        );
        let model_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("model"),
            entries: &[uniform_entry(0, wgpu::ShaderStages::VERTEX, true)],
        });
        let bodies_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("bodies"),
            layout: &model_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &bodies_buffer,
                    offset: 0,
                    size: wgpu::BufferSize::new(64),
                }),
            }],
        });

        let material_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("material"),
            entries: &[
                uniform_entry(0, wgpu::ShaderStages::FRAGMENT, false),
                texture_entry(
                    1,
                    wgpu::TextureSampleType::Float { filterable: true },
                    wgpu::TextureViewDimension::D2,
                ),
                sampler_entry(2, wgpu::SamplerBindingType::Filtering),
            ],
        });
        let repeat = device.create_sampler(&wgpu::SamplerDescriptor {
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let white = device
            .create_texture_with_data(
                &queue,
                &wgpu::TextureDescriptor {
                    label: Some("white"),
                    size: wgpu::Extent3d {
                        width: 1,
                        height: 1,
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format: wgpu::TextureFormat::Rgba8UnormSrgb,
                    usage: wgpu::TextureUsages::TEXTURE_BINDING,
                    view_formats: &[],
                },
                wgpu::util::TextureDataOrder::LayerMajor,
                &[255, 255, 255, 255],
            )
            .create_view(&Default::default());
        let mut files: HashMap<(String, bool), wgpu::TextureView> = HashMap::new();
        let mut materials = Vec::new();
        for material in &scene.materials {
            let view = match &material.texture {
                Some(file) => {
                    if !files.contains_key(file) {
                        files.insert(file.clone(), texture(&device, &queue, &file.0, file.1)?);
                    }
                    files.get(file).unwrap_or(&white)
                }
                None => &white,
            };
            let uniform = MaterialUniform {
                color: [material.color[0], material.color[1], material.color[2], 1.0],
                emission: [
                    material.emission[0],
                    material.emission[1],
                    material.emission[2],
                    0.0,
                ],
                params: [
                    material.roughness,
                    material.opacity,
                    if material.texture.is_some() { 1.0 } else { 0.0 },
                    0.0,
                ],
            };
            let buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("material"),
                contents: bytemuck::bytes_of(&uniform),
                usage: wgpu::BufferUsages::UNIFORM,
            });
            let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("material"),
                layout: &material_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: buffer.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Sampler(&repeat),
                    },
                ],
            });
            materials.push((bind, material.opacity < 1.0));
        }

        let (mut statics, mut moved) = (Vec::new(), Vec::new());
        for part in &scene.parts {
            let shown = part.body.is_none_or(|body| !hidden.contains(&body));
            let opacity = scene
                .materials
                .get(part.material)
                .map_or(1.0, |m| m.opacity);
            if !shown || part.vertices.is_empty() || opacity <= 0.0 {
                continue;
            }
            let slot = part
                .body
                .and_then(|body| slot_of.get(&body).copied())
                .unwrap_or(0);
            let draw = Draw {
                buffer: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("part"),
                    contents: bytemuck::cast_slice(&part.vertices),
                    usage: wgpu::BufferUsages::VERTEX,
                }),
                count: part.vertices.len() as u32,
                material: part.material,
                slot,
            };
            if slot == 0 {
                statics.push(draw)
            } else {
                moved.push(draw)
            }
        }

        let vertex_layout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Vertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2],
        };
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shade"),
            bind_group_layouts: &[&frame_layout, &material_layout, &model_layout],
            push_constant_ranges: &[],
        });
        // Reversed depth (1 near, 0 at infinity): even across a building, a hair's breadth in front stays in front.
        let shade_pipeline = |label: &str, blend: Option<wgpu::BlendState>, write: bool| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs"),
                    compilation_options: Default::default(),
                    buffers: std::slice::from_ref(&vertex_layout),
                },
                primitive: wgpu::PrimitiveState {
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH,
                    depth_write_enabled: write,
                    depth_compare: wgpu::CompareFunction::Greater,
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: samples,
                    ..Default::default()
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs"),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: LIGHT,
                        blend,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                multiview: None,
                cache: None,
            })
        };
        let opaque = shade_pipeline("opaque", None, true);
        let blended = shade_pipeline("blended", Some(wgpu::BlendState::ALPHA_BLENDING), false);
        let shadow_pipeline_layout =
            device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("shadow"),
                bind_group_layouts: &[&shadow_layout, &model_layout],
                push_constant_ranges: &[],
            });
        let shadow_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("shadow"),
            layout: Some(&shadow_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shadow_shader,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[vertex_layout],
            },
            primitive: wgpu::PrimitiveState {
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            fragment: None,
            multiview: None,
            cache: None,
        });

        let lut = device.create_texture_with_data(
            &queue,
            &wgpu::TextureDescriptor {
                label: Some("agx"),
                size: wgpu::Extent3d {
                    width: agx.size,
                    height: agx.size,
                    depth_or_array_layers: agx.size,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D3,
                // Half floats: filterable on every backend, and finer than the LUT's 16-bit code values need near 1.
                format: wgpu::TextureFormat::Rgba16Float,
                usage: wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            },
            wgpu::util::TextureDataOrder::LayerMajor,
            bytemuck::cast_slice(
                &agx.lut
                    .iter()
                    .map(|c| c.map(|v| half(v.clamp(0.0, 1.0))))
                    .map(|[r, g, b]| [r, g, b, half(1.0)])
                    .collect::<Vec<[u16; 4]>>(),
            ),
        );
        let lut_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let column = |j: usize| {
            [
                agx.rec709_to_egamut[0][j],
                agx.rec709_to_egamut[1][j],
                agx.rec709_to_egamut[2][j],
                0.0,
            ]
        };
        let tone = ToneUniform {
            egamut: [column(0), column(1), column(2)],
            range: [
                agx.log2_range[0],
                agx.log2_range[1],
                curve(options.tone_map.as_deref()),
                agx.size as f32,
            ],
            grade: [
                options.grade.contrast,
                options.grade.saturation,
                options.grade.vignette,
                0.0,
            ],
        };
        let tone_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("tone"),
            contents: bytemuck::bytes_of(&tone),
            usage: wgpu::BufferUsages::UNIFORM,
        });
        let tone_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("tone"),
            entries: &[
                texture_entry(
                    0,
                    wgpu::TextureSampleType::Float { filterable: false },
                    wgpu::TextureViewDimension::D2,
                ),
                texture_entry(
                    1,
                    wgpu::TextureSampleType::Float { filterable: true },
                    wgpu::TextureViewDimension::D3,
                ),
                sampler_entry(2, wgpu::SamplerBindingType::Filtering),
                uniform_entry(3, wgpu::ShaderStages::FRAGMENT, false),
            ],
        });
        let tone_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("tone"),
            bind_group_layouts: &[&tone_layout],
            push_constant_ranges: &[],
        });
        let tone_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("tone"),
            layout: Some(&tone_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &tone_shader,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: &tone_shader,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(SHOWN.into())],
            }),
            multiview: None,
            cache: None,
        });

        let size = wgpu::Extent3d {
            width: options.width,
            height: options.height,
            depth_or_array_layers: 1,
        };
        let target = |format, count, usage| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: None,
                size,
                mip_level_count: 1,
                sample_count: count,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage,
                view_formats: &[],
            })
        };
        let multisampled = (samples > 1).then(|| {
            target(LIGHT, samples, wgpu::TextureUsages::RENDER_ATTACHMENT)
                .create_view(&Default::default())
        });
        let light = target(
            LIGHT,
            1,
            wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
        )
        .create_view(&Default::default());
        let depth = target(DEPTH, samples, wgpu::TextureUsages::RENDER_ATTACHMENT)
            .create_view(&Default::default());
        let shown = target(
            SHOWN,
            1,
            wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        );
        let shown_view = shown.create_view(&Default::default());
        let row = (options.width * 4).div_ceil(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT)
            * wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let readback = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("readback"),
            size: u64::from(row) * u64::from(options.height),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let lut_view = lut.create_view(&Default::default());
        let tone_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("tone"),
            layout: &tone_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&light),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&lut_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&lut_sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: tone_buffer.as_entire_binding(),
                },
            ],
        });

        // The sun's shadow covers the whole stage from outside it, as lights.py stands MuJoCo's sun outside it.
        let (low, high) = scene.bounds;
        let center = (low + high) / 2.0;
        let reach = ((high - low).length() / 2.0).max(f32::EPSILON);
        let shadows = options.shadows && scene.sun.as_ref().is_some_and(|s| s.shadows);
        let (light_view_proj, to_sun, sun) = match &scene.sun {
            Some(s) => {
                let d = s.direction.normalize_or(Vec3::NEG_Z);
                let up = if d.z.abs() > 0.99 { Vec3::Y } else { Vec3::Z };
                let view = Mat4::look_at_rh(center - d * reach, center, up);
                let proj = Mat4::orthographic_rh(-reach, reach, -reach, reach, 0.0, 2.0 * reach);
                (
                    proj * view,
                    [-d.x, -d.y, -d.z, if shadows { 1.0 } else { 0.0 }],
                    [s.irradiance.x, s.irradiance.y, s.irradiance.z, 1.0],
                )
            }
            None => (Mat4::IDENTITY, [0.0, 0.0, 1.0, 0.0], [0.0; 4]),
        };
        let lit_by_stage = scene.sun.is_some() || scene.dome.is_some() || !lamps.is_empty();
        let headlight = options.headlight.unwrap_or(!lit_by_stage);
        let dome = scene.dome.as_ref().map_or(Vec3::ZERO, |d| d.radiance);
        // A textured dome lights a surface with its mean radiance; its sky is drawn from the texture itself.
        let (sky_texture, dome_light) = match scene.dome.as_ref().and_then(|d| d.texture.as_ref()) {
            Some((file, dome_from_world)) => {
                let (view, mean) = latlong(&device, &queue, file)?;
                tracing::info!(dome = %file, ?mean, "the dome's sky is its texture");
                let sky = Self::sky(&device, &view, dome, *dome_from_world, samples);
                (Some(sky), dome * mean)
            }
            None => (None, dome),
        };
        let ambient = dome_light
            + if headlight {
                Vec3::splat(options.mujoco.headlight_ambient)
            } else {
                Vec3::ZERO
            };
        let diffuse = if headlight {
            options.mujoco.headlight_diffuse
        } else {
            0.0
        };
        let frame = FrameUniform {
            view_proj: Mat4::IDENTITY.to_cols_array_2d(),
            light_view_proj: light_view_proj.to_cols_array_2d(),
            eye: [0.0; 4],
            to_sun,
            sun,
            ambient: [ambient.x, ambient.y, ambient.z, lamps.len() as f32],
            headlight: [diffuse, diffuse, diffuse, 0.0],
            shadow_texel: [2.0 * reach / shadow_size as f32, 0.0, 0.0, 0.0],
        };
        let static_shadow = (shadows && !moved.is_empty()).then(|| {
            shadow_texture(wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC)
        });
        tracing::info!(adapter = %info.name, backend = ?info.backend, parts = statics.len() + moved.len(), moving = slots.len(), lamps = lamps.len(), "camera renderer ready");
        Ok(Renderer {
            device,
            queue,
            adapter: info,
            options,
            frame_buffer,
            frame_bind,
            shadow_bind,
            bodies_buffer,
            bodies_bind,
            materials,
            opaque,
            blended,
            shadow_pipeline,
            tone_pipeline,
            tone_bind,
            statics,
            slot,
            moving: moved,
            slots,
            shadow,
            shadow_view,
            static_shadow,
            shadow_drawn: !shadows,
            multisampled,
            light,
            depth,
            shown,
            shown_view,
            readback,
            row,
            // MuJoCo's skybox shows the dome; without one, black.
            sky: dome_light,
            sky_texture,
            light_view_proj,
            frame,
        })
    }

    /// The pipeline drawing a dome's latlong `texture` times `radiance` behind the stage.
    fn sky(
        device: &wgpu::Device,
        texture: &wgpu::TextureView,
        radiance: Vec3,
        dome_from_world: Mat3,
        samples: u32,
    ) -> Sky {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("sky"),
            source: wgpu::ShaderSource::Wgsl(SKY.into()),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("sky"),
            entries: &[
                uniform_entry(0, wgpu::ShaderStages::FRAGMENT, false),
                texture_entry(
                    1,
                    wgpu::TextureSampleType::Float { filterable: true },
                    wgpu::TextureViewDimension::D2,
                ),
                sampler_entry(2, wgpu::SamplerBindingType::Filtering),
            ],
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("sky"),
            address_mode_u: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let columns = dome_from_world.to_cols_array_2d();
        let uniform = SkyUniform {
            inverse_view_proj: Mat4::IDENTITY.to_cols_array_2d(),
            eye: [0.0; 4],
            dome_from_world: columns.map(|[x, y, z]| [x, y, z, 0.0]),
            radiance: radiance.extend(1.0).to_array(),
        };
        let buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("sky"),
            contents: bytemuck::bytes_of(&uniform),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("sky"),
            layout: &layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: buffer.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(texture),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
            ],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sky"),
            bind_group_layouts: &[&layout],
            push_constant_ranges: &[],
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("sky"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: Default::default(),
            // Under everything: it neither tests nor writes depth, and is drawn first.
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::Always,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: samples,
                ..Default::default()
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(LIGHT.into())],
            }),
            multiview: None,
            cache: None,
        });
        Sky {
            pipeline,
            bind,
            buffer,
            uniform,
        }
    }

    fn draw_shadows<'a>(
        &'a self,
        encoder: &mut wgpu::CommandEncoder,
        target: &wgpu::TextureView,
        clear: bool,
        draws: &'a [Draw],
    ) {
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("shadow"),
            color_attachments: &[],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: target,
                depth_ops: Some(wgpu::Operations {
                    load: if clear {
                        wgpu::LoadOp::Clear(1.0)
                    } else {
                        wgpu::LoadOp::Load
                    },
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
        });
        pass.set_pipeline(&self.shadow_pipeline);
        pass.set_bind_group(0, &self.shadow_bind, &[]);
        for draw in draws {
            pass.set_bind_group(1, &self.bodies_bind, &[draw.slot * self.slot as u32]);
            pass.set_vertex_buffer(0, draw.buffer.slice(..));
            pass.draw(0..draw.count, 0..1);
        }
    }

    /// One RGB frame (rows top down) seen from `eye` with the camera's optical axes `optical` (columns x right, y down, z forward in the world), each moving body at `poses` (its world-from-body, by body).
    pub fn render(
        &mut self,
        eye: Vec3,
        optical: glam::Mat3,
        poses: &HashMap<usize, Mat4>,
    ) -> Result<Vec<u8>, String> {
        let options = &self.options;
        // The optical frame's y is down and z forward; a GL camera's y is up and it looks down -z.
        let camera = Mat4::from_cols(
            optical.x_axis.extend(0.0),
            (-optical.y_axis).extend(0.0),
            (-optical.z_axis).extend(0.0),
            eye.extend(1.0),
        );
        let projection = Mat4::perspective_infinite_reverse_rh(
            options.fovy.to_radians(),
            options.width as f32 / options.height as f32,
            options.near,
        );
        self.frame.view_proj = (projection * camera.inverse()).to_cols_array_2d();
        self.frame.eye = [eye.x, eye.y, eye.z, 1.0];
        self.frame.light_view_proj = self.light_view_proj.to_cols_array_2d();
        self.queue
            .write_buffer(&self.frame_buffer, 0, bytemuck::bytes_of(&self.frame));
        if let Some(sky) = &mut self.sky_texture {
            sky.uniform.inverse_view_proj =
                (projection * camera.inverse()).inverse().to_cols_array_2d();
            sky.uniform.eye = self.frame.eye;
            self.queue
                .write_buffer(&sky.buffer, 0, bytemuck::bytes_of(&sky.uniform));
        }
        for (index, body) in self.slots.iter().enumerate() {
            let pose = poses.get(body).copied().unwrap_or(Mat4::IDENTITY);
            self.queue.write_buffer(
                &self.bodies_buffer,
                self.slot * (index as u64 + 1),
                bytemuck::bytes_of(&pose.to_cols_array()),
            );
        }
        let mut encoder = self.device.create_command_encoder(&Default::default());
        let size = self.shadow.size();
        if let Some(static_shadow) = &self.static_shadow {
            if !self.shadow_drawn {
                let view = static_shadow.create_view(&Default::default());
                self.draw_shadows(&mut encoder, &view, true, &self.statics);
                self.shadow_drawn = true;
            }
            encoder.copy_texture_to_texture(
                static_shadow.as_image_copy(),
                self.shadow.as_image_copy(),
                size,
            );
            self.draw_shadows(&mut encoder, &self.shadow_view, false, &self.moving);
        } else if !self.shadow_drawn {
            self.draw_shadows(&mut encoder, &self.shadow_view, true, &self.statics);
            self.shadow_drawn = true;
        }
        {
            let (view, resolve) = match &self.multisampled {
                Some(multisampled) => (multisampled, Some(&self.light)),
                None => (&self.light, None),
            };
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("shade"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view,
                    resolve_target: resolve,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: f64::from(self.sky.x),
                            g: f64::from(self.sky.y),
                            b: f64::from(self.sky.z),
                            a: 1.0,
                        }),
                        store: if resolve.is_some() {
                            wgpu::StoreOp::Discard
                        } else {
                            wgpu::StoreOp::Store
                        },
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(0.0),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            if let Some(sky) = &self.sky_texture {
                pass.set_pipeline(&sky.pipeline);
                pass.set_bind_group(0, &sky.bind, &[]);
                pass.draw(0..3, 0..1);
            }
            pass.set_bind_group(0, &self.frame_bind, &[]);
            // Opaque first, then what shows through, over it.
            for blend in [false, true] {
                pass.set_pipeline(if blend { &self.blended } else { &self.opaque });
                for draw in self.statics.iter().chain(&self.moving) {
                    let Some((material, translucent)) = self.materials.get(draw.material) else {
                        continue;
                    };
                    if *translucent != blend {
                        continue;
                    }
                    pass.set_bind_group(1, material, &[]);
                    pass.set_bind_group(2, &self.bodies_bind, &[draw.slot * self.slot as u32]);
                    pass.set_vertex_buffer(0, draw.buffer.slice(..));
                    pass.draw(0..draw.count, 0..1);
                }
            }
        }
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("tone"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.shown_view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            pass.set_pipeline(&self.tone_pipeline);
            pass.set_bind_group(0, &self.tone_bind, &[]);
            pass.draw(0..3, 0..1);
        }
        let (width, height) = (self.options.width, self.options.height);
        encoder.copy_texture_to_buffer(
            self.shown.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &self.readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(self.row),
                    rows_per_image: Some(height),
                },
            },
            wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
        );
        self.queue.submit([encoder.finish()]);
        let slice = self.readback.slice(..);
        slice.map_async(wgpu::MapMode::Read, |_| {});
        self.device
            .poll(wgpu::PollType::Wait)
            .map_err(|e| e.to_string())?;
        let mut rgb = Vec::with_capacity((width * height * 3) as usize);
        {
            let data = slice.get_mapped_range();
            for line in data.chunks_exact(self.row as usize).take(height as usize) {
                for [r, g, b, _] in line.as_chunks::<4>().0.iter().take(width as usize) {
                    rgb.extend_from_slice(&[*r, *g, *b]);
                }
            }
        }
        self.readback.unmap();
        Ok(rgb)
    }
}

/// A value in [0, 65504] (half's largest) as IEEE half-float bits, rounded to nearest.
fn half(value: f32) -> u16 {
    let value = value.clamp(0.0, 65504.0);
    if value < f32::powi(2.0, -14) {
        // Subnormal: steps of 2^-24.
        return (value * f32::powi(2.0, 24)).round() as u16;
    }
    let bits = value.to_bits();
    let exponent = ((bits >> 23) & 0xff) as i32 - 127 + 15;
    let mantissa = bits & 0x7f_ffff;
    // Round the 23-bit mantissa to 10 bits; a carry rolls into the exponent, as the bit layout allows.
    let rounded = (((exponent as u32) << 10) | (mantissa >> 13)) + ((mantissa >> 12) & 1);
    rounded as u16
}

impl LampUniform {
    fn zeroed_lamp() -> LampUniform {
        bytemuck::Zeroable::zeroed()
    }
}
