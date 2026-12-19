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

//! What a camera draws of a composed USD stage, read with openusd (no pxr): its drawn gprims as triangles with their UsdPreviewSurface materials, each on the body that carries it, and its lights in the units lights.py gives MuJoCo.

use std::collections::HashMap;
use std::f32::consts::{PI, TAU};

use glam::{DMat4, DVec3, Mat3, Vec2, Vec3};
use openusd::{gf, sdf, tf, usd, vt};
use openusd_schemas::shade::{read_preview_surface, Channel, MaterialBindingAPI};

/// What MuJoCo's own renderer does by default, which a camera draws as: its headlight, a material's specular, the geom groups it shows (mjvOption.geomgroup) and how finely it draws a round geom (mjVisual.quality numslices and numstacks).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Mujoco {
    pub headlight_ambient: f32,
    pub headlight_diffuse: f32,
    pub specular: f32,
    pub drawn_groups: Vec<bool>,
    pub slices: usize,
    pub stacks: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub uv: [f32; 2],
}

/// A UsdPreviewSurface as the camera shades it.
#[derive(Clone, Debug)]
pub struct Material {
    pub color: [f32; 3],
    /// A texture file multiplying `color`, decoded from sRGB unless its shader says raw.
    pub texture: Option<(String, bool)>,
    pub roughness: f32,
    pub opacity: f32,
    pub emission: [f32; 3],
}

/// Triangles of one material, in the frame of the body that carries them (the world's when none moves them).
pub struct Part {
    /// The body (by the caller's index) the gprims ride, None for the world's own.
    pub body: Option<usize>,
    pub material: usize,
    pub vertices: Vec<Vertex>,
}

/// A sun: light travelling along `direction`, a Lambert surface facing it lit `irradiance` (MuJoCo's diffuse).
pub struct Sun {
    pub direction: Vec3,
    pub irradiance: Vec3,
    pub shadows: bool,
}

/// A lamp (RectLight, DiskLight, SphereLight) as a point at its center: radiant intensity `intensity` along its axis, falling off as cos(angle) off it unless it shines every way.
pub struct Lamp {
    pub position: Vec3,
    /// The way it faces (its -Z), unused when `omni`.
    pub axis: Vec3,
    pub intensity: Vec3,
    pub omni: bool,
    /// UsdLux shaping: the cosine of the cone's half-angle (-1: no cone), and the share of it that fades (softness).
    pub cone: f32,
    pub softness: f32,
}

/// A dome (DomeLight): radiance `radiance` from every way, times its latlong texture's along the way when it has one.
pub struct Dome {
    pub radiance: Vec3,
    /// The texture file and the rotation taking a world direction into its frame: Hydra Storm's latlong, +Y its top row and +Z its middle column.
    pub texture: Option<(String, Mat3)>,
}

/// The look a stage's RenderSettings grade it with: an AgX look's contrast (about middle grey) and saturation, and a vignette's darkening at the corners.
#[derive(Clone, Copy, Debug)]
pub struct Grade {
    pub contrast: f32,
    pub saturation: f32,
    pub vignette: f32,
}

impl Default for Grade {
    fn default() -> Self {
        Grade {
            contrast: 1.0,
            saturation: 1.0,
            vignette: 0.0,
        }
    }
}

pub struct Scene {
    pub materials: Vec<Material>,
    pub parts: Vec<Part>,
    pub sun: Option<Sun>,
    /// The dome: the ambient light on every surface and the sky behind them.
    pub dome: Option<Dome>,
    pub lamps: Vec<Lamp>,
    /// The tone curve the stage's RenderSettings name (look.py's stage_tone_map), None when it names none.
    pub tone_map: Option<String>,
    /// Whether the stage's RenderSettings say its lamps light it (`dimos:look:sceneLamps`), None when they say nothing.
    pub scene_lamps: Option<bool>,
    /// `dimos:look:agxContrast`, `dimos:look:agxSaturation` and `dimos:look:vignette` on the RenderSettings.
    pub grade: Grade,
    /// The world's bounds over every drawn part, at rest.
    pub bounds: (Vec3, Vec3),
}

/// How a gprim's prim path relates to the world's bodies: None when the prim is no body, else the body (and whether it moves).
pub type BodyOf<'a> = dyn Fn(&str) -> Option<(usize, bool)> + 'a;

fn token(prim: &usd::Prim, name: &str) -> Option<String> {
    let attribute = prim.attribute(name);
    if let Ok(Some(value)) = attribute.get::<tf::Token>() {
        return Some(value.as_str().to_string());
    }
    attribute.get::<String>().ok().flatten()
}

fn number(prim: &usd::Prim, name: &str) -> Option<f64> {
    match prim.attribute(name).get::<vt::Value>().ok().flatten()? {
        vt::Value::Double(v) => Some(v),
        vt::Value::Float(v) => Some(f64::from(v)),
        vt::Value::Half(v) => Some(f64::from(v.to_f32())),
        vt::Value::Int(v) => Some(f64::from(v)),
        _ => None,
    }
}

fn color(prim: &usd::Prim, name: &str) -> Option<Vec3> {
    match prim.attribute(name).get::<vt::Value>().ok().flatten()? {
        vt::Value::Vec3f(v) => Some(Vec3::new(v.x, v.y, v.z)),
        vt::Value::Vec3d(v) => Some(Vec3::new(v.x as f32, v.y as f32, v.z as f32)),
        _ => None,
    }
}

fn flag(prim: &usd::Prim, name: &str) -> Option<bool> {
    prim.attribute(name).get::<bool>().ok().flatten()
}

fn interpolation(attribute: &usd::Attribute) -> String {
    attribute
        .metadata::<tf::Token>("interpolation")
        .ok()
        .flatten()
        .map_or_else(|| "vertex".to_string(), |t| t.as_str().to_string())
}

/// Not drawn: a guide or proxy, invisible, or compiled into a group MuJoCo does not draw.
fn undrawn(prim: &usd::Prim, mujoco: &Mujoco) -> bool {
    let group = number(prim, "mjc:group").map_or(0, |group| group as usize);
    if !mujoco.drawn_groups.get(group).copied().unwrap_or(false) {
        return true;
    }
    let mut at = Some(prim.clone());
    while let Some(here) = at {
        if matches!(token(&here, "purpose").as_deref(), Some("guide" | "proxy"))
            || token(&here, "visibility").as_deref() == Some("invisible")
        {
            return true;
        }
        at = here.parent();
    }
    false
}

/// A gprim's triangles in its own frame.
fn shape(prim: &usd::Prim, kind: &str, mujoco: &Mujoco) -> Option<Vec<Vertex>> {
    let (slices, stacks) = (mujoco.slices.max(3), mujoco.stacks.max(2));
    let size = |name: &str, fallback: f64| number(prim, name).unwrap_or(fallback) as f32;
    Some(match kind {
        "Mesh" => mesh(prim)?,
        "Cube" => cuboid(Vec3::splat(size("size", 2.0) / 2.0)),
        "Cylinder" => along(
            cylinder(size("radius", 1.0), size("height", 2.0) / 2.0, slices),
            token(prim, "axis"),
        ),
        "Capsule" => along(
            sphere(
                size("radius", 0.5),
                size("height", 1.0) / 2.0,
                slices,
                stacks,
            ),
            token(prim, "axis"),
        ),
        "Sphere" => sphere(size("radius", 1.0), 0.0, slices, stacks),
        "Plane" => along(
            plane(size("width", 2.0) / 2.0, size("length", 2.0) / 2.0),
            token(prim, "axis"),
        ),
        _ => return None,
    })
}

fn along(mut vertices: Vec<Vertex>, axis: Option<String>) -> Vec<Vertex> {
    let turn = match axis.as_deref() {
        Some("X") => Mat3::from_cols(Vec3::Z, Vec3::Y, -Vec3::X),
        Some("Y") => Mat3::from_cols(Vec3::X, Vec3::Z, -Vec3::Y),
        _ => return vertices,
    };
    for vertex in &mut vertices {
        vertex.position = (turn * Vec3::from(vertex.position)).into();
        vertex.normal = (turn * Vec3::from(vertex.normal)).into();
    }
    vertices
}

fn plane(half_width: f32, half_length: f32) -> Vec<Vertex> {
    let corner = |x: f32, y: f32| Vertex {
        position: [x * half_width, y * half_length, 0.0],
        normal: [0.0, 0.0, 1.0],
        uv: [(x + 1.0) / 2.0, (y + 1.0) / 2.0],
    };
    let quad = [
        corner(-1.0, -1.0),
        corner(1.0, -1.0),
        corner(1.0, 1.0),
        corner(-1.0, 1.0),
    ];
    [0, 1, 2, 0, 2, 3].iter().map(|&i| quad[i]).collect()
}

fn cuboid(half: Vec3) -> Vec<Vertex> {
    let mut out = Vec::new();
    for axis in 0..3 {
        for sign in [-1.0f32, 1.0] {
            let mut normal = Vec3::ZERO;
            normal[axis] = sign;
            let (u, w) = ((axis + 1) % 3, (axis + 2) % 3);
            let corner = |a: f32, b: f32| {
                let mut position = normal * half;
                position[u] = a * half[u];
                position[w] = b * half[w];
                Vertex {
                    position: position.into(),
                    normal: normal.into(),
                    uv: [(a + 1.0) / 2.0, (b + 1.0) / 2.0],
                }
            };
            let quad = [
                corner(-1.0, -1.0),
                corner(1.0, -1.0),
                corner(1.0, 1.0),
                corner(-1.0, 1.0),
            ];
            let order = if sign > 0.0 {
                [0, 1, 2, 0, 2, 3]
            } else {
                [0, 2, 1, 0, 3, 2]
            };
            out.extend(order.iter().map(|&i| quad[i]));
        }
    }
    out
}

fn cylinder(radius: f32, half: f32, slices: usize) -> Vec<Vertex> {
    let mut out = Vec::new();
    let around = |i: usize| {
        let angle = i as f32 / slices as f32 * TAU;
        (angle.cos(), angle.sin(), i as f32 / slices as f32)
    };
    for i in 0..slices {
        let ((c0, s0, u0), (c1, s1, u1)) = (around(i), around(i + 1));
        let side = |c: f32, s: f32, z: f32, u: f32| Vertex {
            position: [radius * c, radius * s, z],
            normal: [c, s, 0.0],
            uv: [u, (z / half + 1.0) / 2.0],
        };
        out.extend([
            side(c0, s0, -half, u0),
            side(c1, s1, -half, u1),
            side(c1, s1, half, u1),
        ]);
        out.extend([
            side(c0, s0, -half, u0),
            side(c1, s1, half, u1),
            side(c0, s0, half, u0),
        ]);
        for (z, up) in [(half, 1.0f32), (-half, -1.0)] {
            let cap = |c: f32, s: f32| Vertex {
                position: [radius * c, radius * s, z],
                normal: [0.0, 0.0, up],
                uv: [(c + 1.0) / 2.0, (s + 1.0) / 2.0],
            };
            let fan = [cap(0.0, 0.0), cap(c0, s0), cap(c1, s1)];
            out.extend(if up > 0.0 {
                fan
            } else {
                [fan[0], fan[2], fan[1]]
            });
        }
    }
    out
}

/// A sphere, or a capsule when its halves sit `half` apart along z.
fn sphere(radius: f32, half: f32, slices: usize, stacks: usize) -> Vec<Vertex> {
    let mut out = Vec::new();
    let at = |i: usize, j: usize| {
        let around = i as f32 / slices as f32 * TAU;
        let up = j as f32 / stacks as f32 * PI - PI / 2.0;
        let normal = Vec3::new(up.cos() * around.cos(), up.cos() * around.sin(), up.sin());
        let shift = if normal.z >= 0.0 { half } else { -half };
        Vertex {
            position: (normal * radius + Vec3::Z * shift).into(),
            normal: normal.into(),
            uv: [i as f32 / slices as f32, j as f32 / stacks as f32],
        }
    };
    for i in 0..slices {
        for j in 0..stacks {
            out.extend([
                at(i, j),
                at(i + 1, j),
                at(i + 1, j + 1),
                at(i, j),
                at(i + 1, j + 1),
                at(i, j + 1),
            ]);
        }
    }
    out
}

/// The element a primvar of `interpolation` holds for one corner of one face.
fn element(interpolation: &str, corner: usize, point: usize, face: usize) -> usize {
    match interpolation {
        "faceVarying" => corner,
        "uniform" => face,
        "constant" => 0,
        _ => point,
    }
}

fn mesh(prim: &usd::Prim) -> Option<Vec<Vertex>> {
    let points = prim.attribute("points").get::<Vec<gf::Vec3f>>().ok()??;
    let counts = prim
        .attribute("faceVertexCounts")
        .get::<Vec<i32>>()
        .ok()??;
    let indices = prim
        .attribute("faceVertexIndices")
        .get::<Vec<i32>>()
        .ok()??;
    let left_handed = token(prim, "orientation").as_deref() == Some("leftHanded");
    let st = prim.attribute("primvars:st");
    let uvs = st.get::<Vec<gf::Vec2f>>().ok().flatten();
    let uv_indices = prim
        .attribute("primvars:st:indices")
        .get::<Vec<i32>>()
        .ok()
        .flatten();
    let uv_interpolation = interpolation(&st);
    let normal_attribute = prim.attribute("normals");
    let normals = normal_attribute.get::<Vec<gf::Vec3f>>().ok().flatten();
    let normal_interpolation = interpolation(&normal_attribute);
    let point = |i: usize| {
        points
            .get(i)
            .map_or(Vec3::ZERO, |v| Vec3::new(v.x, v.y, v.z))
    };
    let uv = |corner: usize, vertex: usize, face: usize| {
        let Some(uvs) = &uvs else { return Vec2::ZERO };
        let at = element(&uv_interpolation, corner, vertex, face);
        let at = uv_indices.as_ref().map_or(Some(at), |ix| {
            ix.get(at).and_then(|&i| usize::try_from(i).ok())
        });
        at.and_then(|at| uvs.get(at))
            .map_or(Vec2::ZERO, |v| Vec2::new(v.x, v.y))
    };
    let authored_normal = |corner: usize, vertex: usize, face: usize| {
        let normals = normals.as_ref()?;
        normals
            .get(element(&normal_interpolation, corner, vertex, face))
            .map(|v| Vec3::new(v.x, v.y, v.z))
    };
    let mut out = Vec::with_capacity(indices.len() * 2);
    let mut start = 0usize;
    for (face, &count) in counts.iter().enumerate() {
        let count = usize::try_from(count).unwrap_or(0);
        // A polygon as a fan from its first corner.
        for k in 1..count.saturating_sub(1) {
            let mut corners = [start, start + k, start + k + 1];
            if left_handed {
                corners.swap(1, 2);
            }
            let vertices = corners.map(|c| {
                indices
                    .get(c)
                    .and_then(|&i| usize::try_from(i).ok())
                    .unwrap_or(0)
            });
            let positions = vertices.map(point);
            let flat = (positions[1] - positions[0])
                .cross(positions[2] - positions[0])
                .normalize_or_zero();
            for j in 0..3 {
                let normal = authored_normal(corners[j], vertices[j], face).map_or(flat, |n| {
                    if left_handed {
                        -n
                    } else {
                        n
                    }
                });
                out.push(Vertex {
                    position: positions[j].into(),
                    normal: normal.into(),
                    uv: uv(corners[j], vertices[j], face).into(),
                });
            }
        }
        start += count;
    }
    Some(out)
}

fn display_color(prim: &usd::Prim) -> Option<Vec3> {
    let colors = prim
        .attribute("primvars:displayColor")
        .get::<Vec<gf::Vec3f>>()
        .ok()
        .flatten()?;
    colors.first().map(|c| Vec3::new(c.x, c.y, c.z))
}

/// A value an input is connected to (a material's interface input), as read_preview_surface leaves it unset.
fn connected(stage: &usd::Stage, shader: &usd::Prim, input: &str) -> Option<vt::Value> {
    let target = shader
        .attribute(input)
        .connections()
        .ok()?
        .into_iter()
        .next()?;
    stage
        .attribute(target)
        .ok()?
        .get::<vt::Value>()
        .ok()
        .flatten()
}

/// Whether the UsdUVTexture feeding `shader`'s diffuseColor declares its file raw (linear) rather than sRGB or auto.
fn raw_texture(stage: &usd::Stage, shader: &usd::Prim) -> bool {
    let Some(target) = shader
        .attribute("inputs:diffuseColor")
        .connections()
        .ok()
        .and_then(|c| c.into_iter().next())
    else {
        return false;
    };
    let Ok(texture) = stage.prim(target.prim_path()) else {
        return false;
    };
    token(&texture, "inputs:sourceColorSpace").as_deref() == Some("raw")
}

/// A color primvar's value on `prim` or the nearest ancestor authoring it (a placed copy's reaches its meshes).
fn inherited_color(prim: &usd::Prim, name: &str) -> Option<Vec3> {
    let mut at = Some(prim.clone());
    while let Some(here) = at {
        let attribute = here.attribute(name);
        if let Some(c) = color(&here, name) {
            return Some(c);
        }
        if let Ok(Some(values)) = attribute.get::<Vec<gf::Vec3f>>() {
            if let Some(c) = values.first() {
                return Some(Vec3::new(c.x, c.y, c.z));
            }
        }
        at = here.parent();
    }
    None
}

/// The color a UsdPrimvarReader feeding diffuseColor (directly or as its UsdUVTexture's scale) reads for `gprim`.
fn primvar_tint(stage: &usd::Stage, shader: &usd::Prim, gprim: &usd::Prim) -> Option<Vec3> {
    let source = |prim: &usd::Prim, input: &str| {
        let target = prim
            .attribute(input)
            .connections()
            .ok()?
            .into_iter()
            .next()?;
        stage.prim(target.prim_path()).ok()
    };
    let mut reader = source(shader, "inputs:diffuseColor")?;
    if token(&reader, "info:id").as_deref() == Some("UsdUVTexture") {
        reader = source(&reader, "inputs:scale")?;
    }
    if !token(&reader, "info:id").is_some_and(|id| id.starts_with("UsdPrimvarReader")) {
        return None;
    }
    let varname = token(&reader, "inputs:varname")?;
    inherited_color(gprim, &format!("primvars:{varname}"))
        .or_else(|| color(&reader, "inputs:fallback"))
}

struct Materials<'a> {
    stage: &'a usd::Stage,
    textures: bool,
    known: HashMap<String, usize>,
    list: Vec<Material>,
}

impl Materials<'_> {
    /// The material a gprim is drawn with: its bound UsdPreviewSurface, else its displayColor.
    fn of(&mut self, prim: &usd::Prim) -> usize {
        let bound = MaterialBindingAPI::from_prim_unchecked(prim.clone())
            .bound_material("", true)
            .ok()
            .flatten();
        let shown = display_color(prim).unwrap_or(Vec3::splat(0.5));
        // displayOpacity is a primvar array (one value, or one per element): its first value, as displayColor's.
        let opacity = prim
            .attribute("primvars:displayOpacity")
            .get::<Vec<f32>>()
            .ok()
            .flatten()
            .and_then(|values| values.first().copied())
            .or_else(|| number(prim, "primvars:displayOpacity").map(|v| v as f32))
            .unwrap_or(1.0);
        let surface_shader = bound.as_ref().and_then(|material| {
            read_preview_surface(self.stage, material.path())
                .ok()
                .flatten()
                .and_then(|surface| self.stage.prim(surface.shader).ok())
        });
        let tint = surface_shader
            .as_ref()
            .and_then(|shader| primvar_tint(self.stage, shader, prim));
        let key = match &bound {
            Some(material) => format!("{} {tint:?}", material.path()),
            None => format!("{shown:?} {opacity}"),
        };
        if let Some(&index) = self.known.get(&key) {
            return index;
        }
        let mut material = Material {
            color: shown.into(),
            texture: None,
            roughness: 0.5,
            opacity,
            emission: [0.0; 3],
        };
        if let Some(bound) = &bound {
            if let Ok(Some(mut surface)) = read_preview_surface(self.stage, bound.path()) {
                let shader = self.stage.prim(surface.shader.clone()).ok();
                if let Some(shader) = &shader {
                    if !surface.diffuse_color.is_set() {
                        if let Some(vt::Value::Vec3f(c)) =
                            connected(self.stage, shader, "inputs:diffuseColor")
                        {
                            surface.diffuse_color = Channel::Value(c);
                        }
                    }
                    for (input, channel) in [
                        ("inputs:roughness", &mut surface.roughness),
                        ("inputs:opacity", &mut surface.opacity),
                    ] {
                        if let (false, Some(vt::Value::Float(v))) =
                            (channel.is_set(), connected(self.stage, shader, input))
                        {
                            *channel = Channel::Value(v);
                        }
                    }
                }
                match &surface.diffuse_color {
                    Channel::Value(c) => material.color = [c.x, c.y, c.z],
                    Channel::Texture(file) if self.textures => {
                        material.color = [1.0; 3];
                        let raw = shader.as_ref().is_some_and(|s| raw_texture(self.stage, s));
                        material.texture = Some((
                            file.resolved_path()
                                .unwrap_or(file.asset_path())
                                .to_string(),
                            raw,
                        ));
                    }
                    // A texture not drawn, as MuJoCo's mjVIS_TEXTURE off: the material's own color, white.
                    Channel::Texture(_) => material.color = [1.0; 3],
                    // UsdPreviewSurface's own default.
                    Channel::Unset => material.color = [0.18; 3],
                }
                if let Some(tint) = tint {
                    material.color = tint.into();
                }
                if let Channel::Value(v) = surface.roughness {
                    material.roughness = v;
                }
                if let Channel::Value(v) = surface.opacity {
                    material.opacity = v;
                }
                if let Channel::Value(c) = surface.emissive_color {
                    material.emission = [c.x, c.y, c.z];
                }
            }
        }
        self.list.push(material);
        self.known.insert(key, self.list.len() - 1);
        self.list.len() - 1
    }
}

/// A light's radiance as lights.py's _radiance reads it: color times intensity times 2^exposure.
fn radiance(prim: &usd::Prim) -> Vec3 {
    if flag(prim, "inputs:enableColorTemperature").unwrap_or(false) {
        tracing::warn!(light = %prim.path(), "a light's color temperature is not applied; it shines its color");
    }
    let tint = color(prim, "inputs:color").unwrap_or(Vec3::ONE);
    let intensity = number(prim, "inputs:intensity").unwrap_or(1.0) as f32;
    let exposure = number(prim, "inputs:exposure").unwrap_or(0.0) as f32;
    tint * intensity * exposure.exp2()
}

/// The linear exposure of the camera a RenderSettings renders through (UsdGeomCamera's ComputeLinearExposureScale), else 1.
fn exposure_scale(stage: &usd::Stage, settings: &usd::Prim) -> f32 {
    let Some(camera) = settings
        .relationship("camera")
        .targets()
        .ok()
        .and_then(|t| t.into_iter().next())
    else {
        return 1.0;
    };
    let Ok(camera) = stage.prim(camera) else {
        return 1.0;
    };
    let get = |name: &str, fallback: f64| number(&camera, name).unwrap_or(fallback);
    (get("exposure:time", 1.0)
        * get("exposure:iso", 100.0)
        * get("exposure", 0.0).exp2()
        * get("exposure:responsivity", 1.0)
        / (100.0 * get("exposure:fStop", 1.0).powi(2))) as f32
}

/// The tone curve a RenderSettings names (look.py's _RTX_TONE_MAPS and _NAMED_TONE_MAPS).
fn tone_map(settings: &usd::Prim) -> Option<String> {
    let rtx = number(settings, "omni:rtx:post:tonemap:op").and_then(|op| match op as i32 {
        0 => Some("none"),
        1 => Some("linear"),
        4 | 5 => Some("filmic"),
        _ => None,
    });
    let named = token(settings, "dimos:look:toneMap")
        .map(|name| name.to_lowercase())
        .and_then(|name| match name.as_str() {
            "agx" => Some("agx"),
            "neutral" => Some("neutral"),
            "filmic" | "aces" | "acesfilmic" => Some("filmic"),
            "linear" => Some("linear"),
            "none" => Some("none"),
            _ => None,
        });
    rtx.or(named).map(str::to_string)
}

/// A matrix without its scale or shear: the rigid frame a body is posed by.
fn rigid(matrix: &DMat4) -> DMat4 {
    let (_, rotation, translation) = matrix.to_scale_rotation_translation();
    DMat4::from_rotation_translation(rotation.normalize(), translation)
}

fn usd_error(error: impl std::fmt::Display) -> String {
    error.to_string()
}

/// Read the stage at `path`: each drawn gprim on the body `body_of` names for its nearest prim that is one (in that body's rest frame when it moves, the world's otherwise), and its lights with the sun `sun_strength` times its USD irradiance.
pub fn load(
    path: &str,
    body_of: &BodyOf,
    textures: bool,
    sun_strength: f32,
    mujoco: &Mujoco,
) -> Result<Scene, String> {
    let stage = usd::Stage::builder()
        .schema_registry(openusd_schemas::schema_registry())
        .open(path)
        .map_err(usd_error)?;
    let mut paths = Vec::new();
    stage
        // Into instances too: a placed copy is often an instanceable reference.
        .traverse(usd::PrimPredicate::DEFAULT_PROXIES, |p| {
            paths.push(p.clone())
        })
        .map_err(usd_error)?;
    let mut xforms = openusd_schemas::geom::XformCache::new(None);
    let mut world = |prim: &usd::Prim| -> Result<DMat4, String> {
        Ok(DMat4::from_cols_array(
            &xforms.local_to_world_transform(prim).map_err(usd_error)?.0,
        ))
    };
    let mut materials = Materials {
        stage: &stage,
        textures,
        known: HashMap::new(),
        list: Vec::new(),
    };
    let mut grouped: HashMap<(Option<usize>, usize), Vec<Vertex>> = HashMap::new();
    let (mut low, mut high) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    let (mut sun, mut dome, mut lamps) = (None, None, Vec::new());
    let mut settings = None;
    let mut bodies: HashMap<String, Option<(usize, bool, DMat4)>> = HashMap::new();
    for path in &paths {
        let prim = stage.prim(path.clone()).map_err(usd_error)?;
        let kind = prim
            .type_name()
            .ok()
            .flatten()
            .map(|t| t.as_str().to_string())
            .unwrap_or_default();
        match kind.as_str() {
            "RenderSettings" => {
                settings.get_or_insert(prim);
                continue;
            }
            "DistantLight" | "DomeLight" | "DomeLight_1" | "RectLight" | "DiskLight"
            | "SphereLight" => {
                if undrawn(&prim, mujoco) {
                    continue;
                }
                let placed = world(&prim)?;
                let light = radiance(&prim);
                let diffuse = number(&prim, "inputs:diffuse").unwrap_or(1.0) as f32;
                let normalized = flag(&prim, "inputs:normalize").unwrap_or(false);
                match kind.as_str() {
                    "DistantLight" => {
                        let direction =
                            placed.transform_vector3(DVec3::NEG_Z).normalize().as_vec3();
                        // Unnormalized, a sun is a disc of half-angle inputs:angle of that radiance (lights.py's _sun_irradiance).
                        let disc = if normalized {
                            1.0
                        } else {
                            PI * (number(&prim, "inputs:angle").unwrap_or(0.53) as f32)
                                .to_radians()
                                .sin()
                                .powi(2)
                        };
                        let irradiance = light * sun_strength * disc / PI * diffuse;
                        let shadows = flag(&prim, "inputs:shadow:enable").unwrap_or(true);
                        sun.get_or_insert(Sun {
                            direction,
                            irradiance,
                            shadows,
                        });
                    }
                    "RectLight" | "DiskLight" | "SphereLight" => {
                        let (scale, _, _) = placed.to_scale_rotation_translation();
                        let area = match kind.as_str() {
                            "RectLight" => {
                                number(&prim, "inputs:width").unwrap_or(1.0)
                                    * number(&prim, "inputs:height").unwrap_or(1.0)
                                    * scale.x
                                    * scale.y
                            }
                            _ => {
                                std::f64::consts::PI
                                    * (number(&prim, "inputs:radius").unwrap_or(0.5) * scale.x)
                                        .powi(2)
                            }
                        } as f32;
                        // A Lambert emitter's intensity is its radiance times the area it shows; normalized, its power is the same whatever its size.
                        let shown = if normalized { 1.0 } else { area };
                        lamps.push(Lamp {
                            position: placed.transform_point3(DVec3::ZERO).as_vec3(),
                            axis: placed.transform_vector3(DVec3::NEG_Z).normalize().as_vec3(),
                            intensity: light * shown * diffuse,
                            omni: kind == "SphereLight",
                            cone: number(&prim, "inputs:shaping:cone:angle")
                                .filter(|a| *a < 90.0)
                                .map_or(-1.0, |a| (a as f32).to_radians().cos()),
                            softness: number(&prim, "inputs:shaping:cone:softness")
                                .unwrap_or(0.0)
                                .clamp(0.0, 1.0) as f32,
                        });
                    }
                    _ => {
                        let file = prim
                            .attribute("inputs:texture:file")
                            .get::<sdf::AssetPath>()
                            .ok()
                            .flatten()
                            .filter(|f| !f.is_empty());
                        let format = token(&prim, "inputs:texture:format");
                        let texture = match file {
                            // Without textures (MuJoCo's mjVIS_TEXTURE off) a dome is its color alone.
                            Some(_) if !textures => None,
                            Some(_)
                                if !matches!(
                                    format.as_deref(),
                                    None | Some("automatic" | "latlong")
                                ) =>
                            {
                                tracing::warn!(dome = %path, ?format, "only a latlong dome texture is drawn; this dome is its color");
                                None
                            }
                            Some(file) => {
                                // DomeLight's top pole is its +Y; DomeLight_1's is the poleAxis it names, the stage's up axis for "scene".
                                let pole_z = kind == "DomeLight_1"
                                    && match token(&prim, "poleAxis").as_deref() {
                                        Some("Z") => true,
                                        Some("Y") => false,
                                        _ => openusd_schemas::geom::stage_up_axis(&stage)
                                            .is_ok_and(|a| a == openusd_schemas::geom::UpAxis::Z),
                                    };
                                let pole = if pole_z {
                                    Mat3::from_rotation_x(-PI / 2.0)
                                } else {
                                    Mat3::IDENTITY
                                };
                                let (_, rotation, _) = placed.to_scale_rotation_translation();
                                let world_from_dome =
                                    Mat3::from_quat(rotation.normalize().as_quat());
                                Some((
                                    file.resolved_path()
                                        .unwrap_or(file.asset_path())
                                        .to_string(),
                                    pole * world_from_dome.transpose(),
                                ))
                            }
                            None => None,
                        };
                        // Blender's World strength is sky radiance L, and a Lambert surface sends back a·L.
                        dome.get_or_insert(Dome {
                            radiance: light * diffuse,
                            texture,
                        });
                    }
                }
                continue;
            }
            _ => {}
        }
        let Some(local) = shape(&prim, &kind, mujoco) else {
            continue;
        };
        if local.is_empty() || undrawn(&prim, mujoco) {
            continue;
        }
        // The nearest prim, itself or above, that is a body of the world.
        let mut carrier = None;
        let mut at = Some(prim.clone());
        while let Some(here) = at {
            let key = here.path().to_string();
            if !bodies.contains_key(&key) {
                let found = body_of(&key)
                    .map(|(body, moves)| world(&here).map(|placed| (body, moves, rigid(&placed))))
                    .transpose()?;
                bodies.insert(key.clone(), found);
            }
            if let Some(found) = bodies.get(&key).copied().flatten() {
                carrier = Some(found);
                break;
            }
            at = here.parent();
        }
        let placed = world(&prim)?;
        let (body, frame) = match carrier {
            Some((body, true, rest)) => (Some(body), rest.inverse() * placed),
            Some((body, false, _)) => (Some(body), placed),
            None => (None, placed),
        };
        let normals = frame.inverse().transpose();
        let material = materials.of(&prim);
        let out = grouped.entry((body, material)).or_default();
        for vertex in local {
            let at_rest = placed
                .transform_point3(DVec3::from(Vec3::from(vertex.position)))
                .as_vec3();
            low = low.min(at_rest);
            high = high.max(at_rest);
            out.push(Vertex {
                position: frame
                    .transform_point3(DVec3::from(Vec3::from(vertex.position)))
                    .as_vec3()
                    .into(),
                normal: normals
                    .transform_vector3(DVec3::from(Vec3::from(vertex.normal)))
                    .normalize_or_zero()
                    .as_vec3()
                    .into(),
                uv: vertex.uv,
            });
        }
    }
    let (tone_map, exposure) = settings
        .as_ref()
        .map_or((None, 1.0), |s| (tone_map(s), exposure_scale(&stage, s)));
    let scene_lamps = settings
        .as_ref()
        .and_then(|s| flag(s, "dimos:look:sceneLamps"));
    let graded = |name: &str, fallback: f32| {
        settings
            .as_ref()
            .and_then(|s| number(s, name))
            .map_or(fallback, |v| v as f32)
    };
    let grade = Grade {
        contrast: graded("dimos:look:agxContrast", 1.0),
        saturation: graded("dimos:look:agxSaturation", 1.0),
        vignette: graded("dimos:look:vignette", 0.0),
    };
    // The camera's exposure scales every light it sees (lights.py's _camera_exposure_scale).
    if let Some(sun) = &mut sun {
        sun.irradiance *= exposure;
    }
    if let Some(dome) = &mut dome {
        dome.radiance *= exposure;
    }
    for lamp in &mut lamps {
        lamp.intensity *= exposure;
    }
    let mut parts: Vec<Part> = grouped
        .into_iter()
        .map(|((body, material), vertices)| Part {
            body,
            material,
            vertices,
        })
        .collect();
    parts.sort_by_key(|p| (p.body, p.material));
    Ok(Scene {
        materials: materials.list,
        parts,
        sun,
        dome,
        lamps,
        tone_map,
        scene_lamps,
        grade,
        bounds: (low, high),
    })
}
