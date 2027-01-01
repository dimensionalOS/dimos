// Copyright 2026-2027 Dimensional Inc.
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

//! What a sensor's rays can hit: static triangles in one BVH, each moving body's triangles in a BVH of its own frame, planes, and MuJoCo's rounded geoms.

use crate::embree::Mesh;
use crate::shapes::{self, Mat3, Rounded, Vec3};

/// A moving body's triangles in its own frame, and the radius about its origin that holds them.
pub struct Body {
    pub mesh: Mesh,
    pub radius: f64,
}

/// A rounded geom's type, MuJoCo size and bounding radius (geom_rbound).
pub struct RoundedGeom {
    pub kind: Rounded,
    pub size: Vec3,
    pub radius: f64,
}

pub struct Scene {
    pub fixed: Option<Mesh>,
    pub bodies: Vec<Body>,
    /// Each plane's half sizes (MuJoCo's geom_size): 0 is unbounded.
    pub planes: Vec<Vec3>,
    pub rounded: Vec<RoundedGeom>,
}

/// Where the scene's moving parts are this cast: world positions and rotations of each body, plane and rounded geom, in the scene's order.
pub struct Poses<'a> {
    pub body_pos: &'a [Vec3],
    pub body_mat: &'a [Mat3],
    pub plane_pos: &'a [Vec3],
    pub plane_mat: &'a [Mat3],
    pub rounded_pos: &'a [Vec3],
    pub rounded_mat: &'a [Mat3],
}

/// Keep the squared radius in f64 so small, distant shapes reach the intersection test.
struct Bound {
    center: Vec3,
    outside: f64,
    behind: f64,
}

impl Bound {
    fn new(center: Vec3, origin: Vec3, radius: f64) -> Bound {
        let center = shapes::sub(center, origin);
        Bound {
            center,
            outside: shapes::dot(center, center) - radius * radius,
            behind: -radius,
        }
    }

    /// Whether the ray from the origin passes through it.
    fn near(&self, direction: Vec3) -> bool {
        let along = shapes::dot(self.center, direction);
        along * along > self.outside && along > self.behind
    }
}

impl Scene {
    /// Distance to the nearest hit within `max_range` (-1 on a miss) and its normal, of each world-frame unit direction from `origin`.
    pub fn cast(
        &self,
        poses: &Poses,
        origin: Vec3,
        directions: &[Vec3],
        max_range: f64,
    ) -> Vec<(f64, Vec3)> {
        let bodies: Vec<Bound> = self
            .bodies
            .iter()
            .zip(poses.body_pos)
            .map(|(body, pos)| Bound::new(*pos, origin, body.radius))
            .collect();
        let rounded: Vec<Bound> = self
            .rounded
            .iter()
            .zip(poses.rounded_pos)
            .map(|(geom, pos)| Bound::new(*pos, origin, geom.radius))
            .collect();
        let fixed = self
            .fixed
            .as_ref()
            .map(|mesh| mesh.cast_many(origin, directions));
        directions
            .iter()
            .enumerate()
            .map(|(ray, &direction)| {
                let mut best = (f64::INFINITY, [0.0; 3]);
                // Nearer replaces, so a tie keeps the hit found first, in RayScene's order.
                let mut nearer = |hit: (f64, Vec3)| {
                    if hit.0 < best.0 {
                        best = hit;
                    }
                };
                for (plane, size) in self.planes.iter().enumerate() {
                    nearer(shapes::plane(
                        poses.plane_pos[plane],
                        &poses.plane_mat[plane],
                        *size,
                        origin,
                        direction,
                    ));
                }
                if let Some(fixed) = &fixed {
                    nearer(fixed[ray]);
                }
                for (index, body) in self.bodies.iter().enumerate() {
                    if !bodies[index].near(direction) {
                        continue;
                    }
                    let rotation = &poses.body_mat[index];
                    let local_origin =
                        shapes::to_local(rotation, bodies[index].center).map(|offset| -offset);
                    let (dist, normal) = body
                        .mesh
                        .cast(local_origin, shapes::to_local(rotation, direction));
                    nearer((dist, shapes::to_world(rotation, normal)));
                }
                for (index, geom) in self.rounded.iter().enumerate() {
                    if !rounded[index].near(direction) {
                        continue;
                    }
                    let pos = poses.rounded_pos[index];
                    let (dist, normal) = shapes::rounded(
                        geom.kind,
                        pos,
                        &poses.rounded_mat[index],
                        geom.size,
                        origin,
                        direction,
                    );
                    if dist >= 0.0 {
                        nearer((dist, normal));
                    }
                }
                if best.0 <= max_range {
                    best
                } else {
                    (-1.0, [0.0; 3])
                }
            })
            .collect()
    }
}
