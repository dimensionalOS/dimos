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

//! The ray scene of a view's compiled world, as RayScene builds it from MuJoCo's: the static boxes and meshes in one BVH, each moving body's in its own frame, planes and rounded geoms apart; and where the view poses each moving part.

use std::collections::{BTreeMap, BTreeSet};

use sim2_ray_scene::embree::Mesh;
use sim2_ray_scene::scene::{Body, Poses, RoundedGeom, Scene};
use sim2_ray_scene::shapes::Rounded;

use crate::math::{mul_mat_t_vec, mul_mat_vec, sub, Mat3, Vec3};
use crate::shapes::{Shapes, BOX, MESH, PLANE};
use crate::view::View;

/// A box's corners and triangles at unit half size (ray_scene.py's _BOX_CORNERS, _BOX_FACES).
const BOX_FACES: [[u32; 3]; 12] = [
    [0, 2, 3],
    [0, 3, 1],
    [4, 5, 7],
    [4, 7, 6],
    [0, 1, 5],
    [0, 5, 4],
    [2, 6, 7],
    [2, 7, 3],
    [0, 4, 6],
    [0, 6, 2],
    [1, 3, 7],
    [1, 7, 5],
];

fn box_corner(index: usize) -> Vec3 {
    [(index >> 2) & 1, (index >> 1) & 1, index & 1].map(|bit| if bit == 1 { 1.0 } else { -1.0 })
}

pub struct RayWorld {
    pub scene: Scene,
    bodies: Vec<usize>,
    planes: Vec<usize>,
    rounded: Vec<usize>,
}

/// The poses a cast reads, owned.
pub struct OwnedPoses {
    body_pos: Vec<Vec3>,
    body_mat: Vec<Mat3>,
    plane_pos: Vec<Vec3>,
    plane_mat: Vec<Mat3>,
    rounded_pos: Vec<Vec3>,
    rounded_mat: Vec<Mat3>,
}

impl OwnedPoses {
    pub fn view(&self) -> Poses<'_> {
        Poses {
            body_pos: &self.body_pos,
            body_mat: &self.body_mat,
            plane_pos: &self.plane_pos,
            plane_mat: &self.plane_mat,
            rounded_pos: &self.rounded_pos,
            rounded_mat: &self.rounded_mat,
        }
    }
}

/// Whether a cast over `groups` hits geom g: mj_ray skips a fully transparent geom too.
fn seen(shapes: &Shapes, geom: usize, groups: &[i32], blind: &BTreeSet<usize>) -> bool {
    groups.contains(&shapes.geom_group[geom])
        && !blind.contains(&shapes.geom_body[geom])
        && shapes.geom_alpha[geom] > 0.0
}

/// A geom's triangles in its own frame: a box's from its half sizes, a mesh's as compiled.
fn geom_mesh(shapes: &Shapes, geom: usize) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    if shapes.geom_type[geom] == BOX {
        let size = shapes.geom_size[geom];
        let corners = (0..8)
            .map(|i| {
                let c = box_corner(i);
                [c[0] * size[0], c[1] * size[1], c[2] * size[2]]
            })
            .collect();
        return (corners, BOX_FACES.to_vec());
    }
    let mesh = usize::try_from(shapes.geom_mesh[geom]).unwrap_or_default();
    let (start, count) = (shapes.mesh_vertadr[mesh], shapes.mesh_vertnum[mesh]);
    let (face_start, face_count) = (shapes.mesh_faceadr[mesh], shapes.mesh_facenum[mesh]);
    (
        shapes.mesh_vert[start..start + count]
            .iter()
            .map(|v| v.map(f64::from))
            .collect(),
        shapes.mesh_face[face_start..face_start + face_count].to_vec(),
    )
}

/// The geoms' triangles as `view` poses them, in the frame at `origin` turned by `rotation` (world when None).
fn triangles(
    view: &View,
    geoms: &[usize],
    frame: Option<(Vec3, Mat3)>,
) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let (mut vertices, mut faces) = (Vec::new(), Vec::new());
    for &geom in geoms {
        let (local, triangles) = geom_mesh(&view.shapes, geom);
        let (position, rotation) = view.geom_pose(geom);
        let offset = vertices.len() as u32;
        for vertex in local {
            let world = add3(mul_mat_vec(&rotation, vertex), position);
            vertices.push(match &frame {
                Some((origin, turned)) => mul_mat_t_vec(turned, sub(world, *origin)),
                None => world,
            });
        }
        faces.extend(triangles.into_iter().map(|face| face.map(|i| i + offset)));
    }
    (vertices, faces)
}

fn add3(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn as_f32(vertices: &[Vec3]) -> Vec<[f32; 3]> {
    vertices.iter().map(|v| v.map(|x| x as f32)).collect()
}

impl RayWorld {
    /// A cast of what `view`'s geoms in `groups` show, posed as `view` is now, without the bodies in `blind`.
    pub fn new(view: &View, groups: &[i32], blind: &BTreeSet<usize>) -> Result<RayWorld, String> {
        let shapes = &view.shapes;
        let geoms: Vec<usize> = (0..shapes.geom_type.len())
            .filter(|&g| seen(shapes, g, groups, blind))
            .collect();
        let triangulated = |g: usize| matches!(shapes.geom_type[g], BOX | MESH);
        let moves = |g: usize| shapes.body_weld[shapes.geom_body[g]] != 0;
        for &g in &geoms {
            let kind = shapes.geom_type[g];
            if !triangulated(g) && kind != PLANE && Rounded::from_mjtgeom(kind).is_none() {
                return Err(format!(
                    "a ray scene cannot cast against mjtGeom {kind} geoms"
                ));
            }
        }
        let fixed: Vec<usize> = geoms
            .iter()
            .copied()
            .filter(|&g| triangulated(g) && !moves(g))
            .collect();
        let mut by_body: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for &g in geoms.iter().filter(|&&g| triangulated(g) && moves(g)) {
            by_body.entry(shapes.geom_body[g]).or_default().push(g);
        }
        let fixed = if fixed.is_empty() {
            None
        } else {
            let (vertices, faces) = triangles(view, &fixed, None);
            Some(Mesh::new(&as_f32(&vertices), &faces))
        };
        let bodies = by_body
            .iter()
            .map(|(&body, geoms)| {
                let (vertices, faces) =
                    triangles(view, geoms, Some((view.xpos[body], view.xmat[body])));
                let radius = vertices
                    .iter()
                    .map(|v| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt())
                    .fold(0.0, f64::max);
                Body {
                    mesh: Mesh::new(&as_f32(&vertices), &faces),
                    radius,
                }
            })
            .collect();
        let planes: Vec<usize> = geoms
            .iter()
            .copied()
            .filter(|&g| shapes.geom_type[g] == PLANE)
            .collect();
        let rounded: Vec<usize> = geoms
            .iter()
            .copied()
            .filter(|&g| !triangulated(g) && shapes.geom_type[g] != PLANE)
            .collect();
        let scene = Scene {
            fixed,
            bodies,
            planes: planes.iter().map(|&g| shapes.geom_size[g]).collect(),
            rounded: rounded
                .iter()
                .filter_map(|&g| {
                    Rounded::from_mjtgeom(shapes.geom_type[g]).map(|kind| RoundedGeom {
                        kind,
                        size: shapes.geom_size[g],
                        radius: shapes.geom_rbound[g],
                    })
                })
                .collect(),
        };
        Ok(RayWorld {
            scene,
            bodies: by_body.into_keys().collect(),
            planes,
            rounded,
        })
    }

    /// Where `view` poses the moving bodies, planes and rounded geoms now.
    pub fn poses(&self, view: &View) -> OwnedPoses {
        let geoms = |list: &[usize]| -> (Vec<Vec3>, Vec<Mat3>) {
            list.iter().map(|&g| view.geom_pose(g)).unzip()
        };
        let (plane_pos, plane_mat) = geoms(&self.planes);
        let (rounded_pos, rounded_mat) = geoms(&self.rounded);
        OwnedPoses {
            body_pos: self.bodies.iter().map(|&b| view.xpos[b]).collect(),
            body_mat: self.bodies.iter().map(|&b| view.xmat[b]).collect(),
            plane_pos,
            plane_mat,
            rounded_pos,
            rounded_mat,
        }
    }
}
