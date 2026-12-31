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

//! Loads the JSON a Python scene_export.export_scene_cache call wrote: the same triangles, planes and rounded geoms RaySceneRaycaster.load extracts from a USD scene, so casting itself has no USD or MuJoCo dependency.

use std::collections::BTreeMap;

use serde::Deserialize;
use sim2_ray_scene::scene::{Body, RoundedGeom, Scene};
use sim2_ray_scene::shapes::{Mat3, Rounded, Vec3};

#[derive(Deserialize)]
struct CachedBody {
    body_path: String,
    vertices: Vec<[f32; 3]>,
    faces: Vec<[u32; 3]>,
    radius: f64,
}

// A moving shape's offset is relative to body_path's pose; a static one's (body_path: None) is its fixed world pose.
#[derive(Deserialize)]
struct CachedShape {
    body_path: Option<String>,
    local_pos: Vec3,
    local_mat: Mat3,
}

#[derive(Deserialize)]
struct CachedPlane {
    #[serde(flatten)]
    shape: CachedShape,
    half_size: Vec3,
}

#[derive(Deserialize)]
struct CachedRounded {
    #[serde(flatten)]
    shape: CachedShape,
    kind: i32,
    size: Vec3,
    radius: f64,
}

#[derive(Deserialize)]
struct CachedGeoms {
    scene_revision: i64,
    excluded_bodies: Vec<String>,
    fixed_vertices: Vec<[f32; 3]>,
    fixed_faces: Vec<[u32; 3]>,
    bodies: Vec<CachedBody>,
    planes: Vec<CachedPlane>,
    rounded: Vec<CachedRounded>,
}

/// A loaded cache: the ray-cast scene plus how to pose its moving parts from a WorldState.
pub struct LoadedScene {
    pub scene: Scene,
    pub scene_revision: i64,
    /// The bodies the export left out of the scene (the lidar's own housing and robot).
    pub excluded_bodies: Vec<String>,
    /// Each ray-scene body row's WorldState path, in Scene::bodies order.
    pub body_paths: Vec<String>,
    /// Each plane/rounded geom's owning body path (None: posed once, never moves again).
    pub plane_bodies: Vec<Option<String>>,
    pub rounded_bodies: Vec<Option<String>>,
    /// Each shape's pose relative to its body (or the world, when it never moves).
    pub plane_local: Vec<(Vec3, Mat3)>,
    pub rounded_local: Vec<(Vec3, Mat3)>,
}

fn matmul(a: &Mat3, b: &Vec3) -> Vec3 {
    [
        a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
        a[3] * b[0] + a[4] * b[1] + a[5] * b[2],
        a[6] * b[0] + a[7] * b[1] + a[8] * b[2],
    ]
}

fn matmat(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [0.0; 9];
    for row in 0..3 {
        for col in 0..3 {
            out[row * 3 + col] = (0..3).map(|k| a[row * 3 + k] * b[k * 3 + col]).sum();
        }
    }
    out
}

/// A unit quaternion (x, y, z, w) as a row-major rotation matrix, the layout dimos-sim2-ray-scene's Mat3 takes.
pub fn quat_to_mat3(x: f64, y: f64, z: f64, w: f64) -> Mat3 {
    let norm = (x * x + y * y + z * z + w * w).sqrt();
    let (x, y, z, w) = (x / norm, y / norm, z / norm, w / norm);
    [
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y - z * w),
        2.0 * (x * z + y * w),
        2.0 * (x * y + z * w),
        1.0 - 2.0 * (x * x + z * z),
        2.0 * (y * z - x * w),
        2.0 * (x * z - y * w),
        2.0 * (y * z + x * w),
        1.0 - 2.0 * (x * x + y * y),
    ]
}

/// Load a scene_export.export_scene_cache JSON file.
pub fn load(path: &str) -> Result<LoadedScene, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("reading {path}: {e}"))?;
    let cached: CachedGeoms =
        serde_json::from_str(&text).map_err(|e| format!("parsing {path}: {e}"))?;
    let fixed = if cached.fixed_faces.is_empty() {
        None
    } else {
        Some(
            sim2_ray_scene::embree::Mesh::new(&cached.fixed_vertices, &cached.fixed_faces)
                .map_err(|e| format!("static mesh: {e}"))?,
        )
    };
    let mut body_paths = Vec::with_capacity(cached.bodies.len());
    let mut bodies = Vec::with_capacity(cached.bodies.len());
    for body in cached.bodies {
        body_paths.push(body.body_path);
        bodies.push(Body {
            mesh: sim2_ray_scene::embree::Mesh::new(&body.vertices, &body.faces)
                .map_err(|e| format!("body mesh: {e}"))?,
            radius: body.radius,
        });
    }
    let mut planes = Vec::with_capacity(cached.planes.len());
    let mut plane_bodies = Vec::with_capacity(cached.planes.len());
    let mut plane_local = Vec::with_capacity(cached.planes.len());
    for plane in cached.planes {
        planes.push(plane.half_size);
        plane_bodies.push(plane.shape.body_path);
        plane_local.push((plane.shape.local_pos, plane.shape.local_mat));
    }
    let mut rounded = Vec::with_capacity(cached.rounded.len());
    let mut rounded_bodies = Vec::with_capacity(cached.rounded.len());
    let mut rounded_local = Vec::with_capacity(cached.rounded.len());
    for geom in cached.rounded {
        let kind = Rounded::from_mjtgeom(geom.kind)
            .ok_or_else(|| format!("mjtGeom {} is not a rounded shape", geom.kind))?;
        rounded.push(RoundedGeom {
            kind,
            size: geom.size,
            radius: geom.radius,
        });
        rounded_bodies.push(geom.shape.body_path);
        rounded_local.push((geom.shape.local_pos, geom.shape.local_mat));
    }
    Ok(LoadedScene {
        scene: Scene {
            fixed,
            bodies,
            planes,
            rounded,
        },
        scene_revision: cached.scene_revision,
        excluded_bodies: cached.excluded_bodies,
        body_paths,
        plane_bodies,
        rounded_bodies,
        plane_local,
        rounded_local,
    })
}

/// Each row's world position and rotation from `poses` (a WorldState's named body poses), combining a moving shape's local offset with its body's current pose.
pub fn posed(
    paths: &[Option<String>],
    local: &[(Vec3, Mat3)],
    poses: &BTreeMap<String, (Vec3, Mat3)>,
) -> Result<(Vec<Vec3>, Vec<Mat3>), String> {
    let mut world_pos = Vec::with_capacity(paths.len());
    let mut world_mat = Vec::with_capacity(paths.len());
    for (path, (local_pos, local_mat)) in paths.iter().zip(local) {
        match path {
            None => {
                world_pos.push(*local_pos);
                world_mat.push(*local_mat);
            }
            Some(path) => {
                let (body_pos, body_mat) = poses
                    .get(path)
                    .ok_or_else(|| format!("no current pose for body {path}"))?;
                let rotated = matmul(body_mat, local_pos);
                world_pos.push([
                    body_pos[0] + rotated[0],
                    body_pos[1] + rotated[1],
                    body_pos[2] + rotated[2],
                ]);
                world_mat.push(matmat(body_mat, local_mat));
            }
        }
    }
    Ok((world_pos, world_mat))
}
