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

//! The solids of one USD (usda or usdc, its references and payloads composed by `openusd`), each
//! with the tf frames it could hang off: its own prim's and every ancestor's, nearest first.
//!
//! A prim's tf frame is the one a `dimos:frame:<id>` relationship names it by (DimosFramesAPI),
//! else its prim path under `namespace`, as a HardwareModule names its frames.

use std::collections::HashMap;
use std::path::Path;

use nalgebra::{Isometry3, Matrix3, Point3, Rotation3, Translation3, UnitQuaternion, Vector3};
use openusd::gf::{Mat4d, Vec3f};
use openusd::tf::Token;
use openusd::usd::{self, Prim, PrimPredicate};
use openusd_schemas::geom::XformCache;
use rayon::prelude::*;

use crate::shapes::{bounding_sphere_of, mesh_solid, MeshMode, Solid};

const FRAME_RELATIONSHIP: &str = "dimos:frame:";

/// Which of a USD's geometry stands for the body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Geometry {
    /// Collision prims when the USD has any, else what renders.
    Auto,
    /// Prims with PhysicsCollisionAPI.
    Collision,
    /// Visible prims of purpose default or render.
    Render,
}

/// How solids are built.
#[derive(Clone, Copy, Debug)]
pub struct Build {
    pub geometry: Geometry,
    pub padding: f32,
    pub mesh_mode: MeshMode,
    pub mesh_resolution: f32,
}

/// A solid of the USD, in its prim's frame (scale baked in), with where it could hang on tf.
#[derive(Clone, Debug)]
pub struct Shape {
    pub prim: String,
    /// (tf frame, that frame -> this solid), the prim's own frame first, then each ancestor's.
    pub anchors: Vec<(String, Isometry3<f64>)>,
    pub solid: Solid,
    /// A sphere holding the padded solid, in its own frame.
    pub center: Vector3<f32>,
    pub radius: f32,
}

/// A prim read before its solid is built.
struct Found {
    prim: String,
    anchors: Vec<(String, Isometry3<f64>)>,
    /// Prim frame -> its (scaled, sheared) geometry: what is left of its world transform once rigid.
    stretch: Matrix3<f64>,
    geometry: Raw,
    collision: bool,
    render: bool,
}

enum Raw {
    Sphere(f64),
    Cube(f64),
    Cylinder {
        radius: f64,
        height: f64,
        axis: usize,
    },
    Capsule {
        radius: f64,
        height: f64,
        axis: usize,
    },
    Mesh {
        points: Vec<Vec3f>,
        counts: Vec<i32>,
        indices: Vec<i32>,
    },
}

/// Every solid of the USD at `path`, its frames named under `namespace`.
pub fn read_shapes(path: &Path, namespace: &str, build: Build) -> Result<Vec<Shape>, String> {
    let path = path
        .to_str()
        .ok_or_else(|| format!("{} is not UTF-8", path.display()))?;
    let stage = usd::Stage::builder()
        .schema_registry(openusd_schemas::schema_registry())
        .open(path)
        .map_err(|e| format!("cannot open {path}: {e}"))?;
    for error in stage.composition_errors() {
        tracing::warn!(%error, usd = path, "USD composition error; what it reaches may be missing");
    }
    let mut paths = Vec::new();
    stage
        .traverse(PrimPredicate::DEFAULT_PROXIES, |p| paths.push(p.clone()))
        .map_err(|e| e.to_string())?;
    let prims: Vec<Prim> = paths
        .into_iter()
        .filter_map(|p| stage.prim(p).ok())
        .collect();

    let named = named_frames(&prims);
    let frame_of = |prim: &Prim| -> String {
        let path = prim.path().to_string();
        let bare = path.trim_start_matches('/');
        named
            .get(bare)
            .cloned()
            .unwrap_or_else(|| join(namespace, bare))
    };

    let mut cache = XformCache::new(None);
    let mut found = Vec::new();
    for prim in &prims {
        let Some(geometry) = raw_geometry(prim)? else {
            continue;
        };
        let world = matrix(
            &cache
                .local_to_world_transform(prim)
                .map_err(|e| e.to_string())?,
        );
        let (_, stretch) = polar(&world);
        let mut anchors = Vec::new();
        for ancestor in prim.ancestors() {
            // The ops from the prim up to, not including, the ancestor's own.
            let ancestor_from_prim = matrix(
                &cache
                    .relative_transform(prim, &ancestor)
                    .map_err(|e| e.to_string())?
                    .0,
            );
            anchors.push((frame_of(&ancestor), rigid(&ancestor_from_prim)));
        }
        found.push(Found {
            prim: prim.path().to_string(),
            anchors,
            stretch,
            geometry,
            collision: has_api(prim, "PhysicsCollisionAPI")?
                && enabled(prim, "physics:collisionEnabled")?,
            render: rendered(prim)?,
        });
    }
    let use_collision = match build.geometry {
        Geometry::Collision => true,
        Geometry::Render => false,
        Geometry::Auto => found.iter().any(|f| f.collision),
    };
    let shapes: Vec<Shape> = found
        .into_par_iter()
        .filter(|f| if use_collision { f.collision } else { f.render })
        .filter_map(|f| shape(f, build))
        .collect();
    Ok(shapes)
}

fn shape(found: Found, build: Build) -> Option<Shape> {
    let pad = build.padding;
    let scale = |axis: usize| found.stretch.column(axis).norm();
    let largest = scale(0).max(scale(1)).max(scale(2));
    let radial = |axis: usize| scale((axis + 1) % 3).max(scale((axis + 2) % 3));
    let solid = match found.geometry {
        Raw::Sphere(radius) => Solid::Sphere {
            radius: (radius * largest) as f32 + pad,
        },
        Raw::Cube(size) => Solid::Box {
            half: Vector3::new(scale(0), scale(1), scale(2)).map(|s| (size / 2.0 * s) as f32 + pad),
        },
        Raw::Cylinder {
            radius,
            height,
            axis,
        } => Solid::Cylinder {
            radius: (radius * radial(axis)) as f32 + pad,
            half_height: (height / 2.0 * scale(axis)) as f32 + pad,
            axis,
        },
        Raw::Capsule {
            radius,
            height,
            axis,
        } => Solid::Capsule {
            radius: (radius * radial(axis)) as f32 + pad,
            half_height: (height / 2.0 * scale(axis)) as f32,
            axis,
        },
        Raw::Mesh {
            points,
            counts,
            indices,
        } => {
            let vertices: Vec<Point3<f32>> = points
                .iter()
                .map(|p| {
                    (found.stretch * Vector3::new(p.x as f64, p.y as f64, p.z as f64))
                        .cast::<f32>()
                        .into()
                })
                .collect();
            let triangles = triangulate(&counts, &indices, vertices.len());
            let solid = mesh_solid(
                &vertices,
                &triangles,
                pad,
                build.mesh_mode,
                build.mesh_resolution,
            )?;
            let (center, radius) = match &solid {
                Solid::Hull(_) => bounding_sphere_of(&vertices, pad),
                other => other.bounding_sphere(),
            };
            return Some(Shape {
                prim: found.prim,
                anchors: found.anchors,
                solid,
                center,
                radius,
            });
        }
    };
    let (center, radius) = solid.bounding_sphere();
    Some(Shape {
        prim: found.prim,
        anchors: found.anchors,
        solid,
        center,
        radius,
    })
}

/// The prim's geometry with the schema fallbacks for what it leaves unauthored; None for a non-gprim.
fn raw_geometry(prim: &Prim) -> Result<Option<Raw>, String> {
    let type_name = prim.type_name().map_err(|e| e.to_string())?;
    let Some(type_name) = type_name else {
        return Ok(None);
    };
    let number = |name: &str, fallback: f64| -> Result<f64, String> {
        let attribute = prim.attribute(name);
        if let Some(value) = attribute.get::<f64>().map_err(|e| e.to_string())? {
            return Ok(value);
        }
        Ok(attribute
            .get::<f32>()
            .map_err(|e| e.to_string())?
            .map_or(fallback, f64::from))
    };
    let axis = || -> Result<usize, String> {
        let axis: Option<Token> = prim.attribute("axis").get().map_err(|e| e.to_string())?;
        Ok(match axis.as_ref().map(Token::as_str) {
            Some("X") => 0,
            Some("Y") => 1,
            _ => 2,
        })
    };
    Ok(Some(match type_name.as_str() {
        "Sphere" => Raw::Sphere(number("radius", 1.0)?),
        "Cube" => Raw::Cube(number("size", 2.0)?),
        "Cylinder" => Raw::Cylinder {
            radius: number("radius", 1.0)?,
            height: number("height", 2.0)?,
            axis: axis()?,
        },
        "Capsule" => Raw::Capsule {
            radius: number("radius", 0.5)?,
            height: number("height", 1.0)?,
            axis: axis()?,
        },
        "Mesh" => {
            let get = |name: &str| prim.attribute(name);
            let points: Option<Vec<Vec3f>> = get("points").get().map_err(|e| e.to_string())?;
            let counts: Option<Vec<i32>> =
                get("faceVertexCounts").get().map_err(|e| e.to_string())?;
            let indices: Option<Vec<i32>> =
                get("faceVertexIndices").get().map_err(|e| e.to_string())?;
            match (points, counts, indices) {
                (Some(points), Some(counts), Some(indices)) => Raw::Mesh {
                    points,
                    counts,
                    indices,
                },
                _ => return Ok(None),
            }
        }
        _ => return Ok(None),
    }))
}

/// Fan-triangulated faces, skipping any face naming a vertex that is not there.
fn triangulate(counts: &[i32], indices: &[i32], vertices: usize) -> Vec<[u32; 3]> {
    let mut triangles = Vec::with_capacity(indices.len());
    let mut at = 0usize;
    for &count in counts {
        let count = count.max(0) as usize;
        let Some(face) = indices.get(at..at + count) else {
            break;
        };
        at += count;
        if face.iter().any(|&i| i < 0 || i as usize >= vertices) {
            continue;
        }
        for k in 1..count.saturating_sub(1) {
            triangles.push([face[0] as u32, face[k] as u32, face[k + 1] as u32]);
        }
    }
    triangles
}

/// prim path (no leading "/") -> tf frame, from every `dimos:frame:<id>` relationship.
fn named_frames(prims: &[Prim]) -> HashMap<String, String> {
    let mut named = HashMap::new();
    for prim in prims {
        let Ok(relationships) = prim.relationships() else {
            continue;
        };
        for relationship in relationships {
            let Some(id) = relationship.name().strip_prefix(FRAME_RELATIONSHIP) else {
                continue;
            };
            if let Ok(targets) = relationship.targets() {
                if let [target] = targets.as_slice() {
                    named.insert(
                        target.to_string().trim_start_matches('/').to_string(),
                        id.replace(':', "/"),
                    );
                }
            }
        }
    }
    named
}

fn has_api(prim: &Prim, api: &str) -> Result<bool, String> {
    Ok(prim
        .api_schemas()
        .map_err(|e| e.to_string())?
        .iter()
        .any(|a| a.as_str() == api))
}

/// A bool attribute's value, true when unauthored.
fn enabled(prim: &Prim, name: &str) -> Result<bool, String> {
    Ok(prim
        .attribute(name)
        .get::<bool>()
        .map_err(|e| e.to_string())?
        .unwrap_or(true))
}

/// Visible, with purpose default or render, itself and every ancestor.
fn rendered(prim: &Prim) -> Result<bool, String> {
    for p in prim.ancestors() {
        let token = |name: &str| -> Result<Option<String>, String> {
            let value: Option<Token> = p.attribute(name).get().map_err(|e| e.to_string())?;
            Ok(value.map(|t| t.as_str().to_string()))
        };
        if token("visibility")?.as_deref() == Some("invisible") {
            return Ok(false);
        }
        if matches!(token("purpose")?.as_deref(), Some("guide" | "proxy")) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// USD's row-vector matrix as a column-vector one.
fn matrix(m: &Mat4d) -> nalgebra::Matrix4<f64> {
    nalgebra::Matrix4::from_row_slice(&m.0).transpose()
}

/// The rotation and the stretch left (M = R * S) of a transform's linear part.
fn polar(m: &nalgebra::Matrix4<f64>) -> (Rotation3<f64>, Matrix3<f64>) {
    let linear: Matrix3<f64> = m.fixed_view::<3, 3>(0, 0).into();
    let svd = linear.svd(true, true);
    let (u, v_t) = (svd.u.unwrap(), svd.v_t.unwrap());
    let mut rotation = u * v_t;
    if rotation.determinant() < 0.0 {
        // A mirror: keep the rotation proper and leave the flip in the stretch.
        rotation = -rotation;
    }
    let stretch = rotation.transpose() * linear;
    (Rotation3::from_matrix_unchecked(rotation), stretch)
}

fn rigid(m: &nalgebra::Matrix4<f64>) -> Isometry3<f64> {
    let (rotation, _) = polar(m);
    Isometry3::from_parts(
        Translation3::new(m[(0, 3)], m[(1, 3)], m[(2, 3)]),
        UnitQuaternion::from_rotation_matrix(&rotation),
    )
}

/// A frame id under `namespace`.
pub fn join(namespace: &str, frame: &str) -> String {
    if namespace.is_empty() {
        frame.to_string()
    } else {
        format!("{namespace}/{frame}")
    }
}
