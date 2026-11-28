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

//! Solids in their own frame, already inflated by the padding, each answering "is this point inside".
//!
//! Primitives are tested analytically. A mesh is either an occupancy grid (`exact`: the solid
//! voxelized by majority-vote ray parity along x, y and z, so a non-convex mesh keeps its
//! concavities; every point within the padding is cleared, and at most one cell diagonal more)
//! or its convex hull's planes pushed out by the padding (`hull`).

use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use parry3d::math::Vector as ParryVector;
use parry3d::query::PointQuery;
use parry3d::shape::TriMesh;
use rayon::prelude::*;

/// How a mesh is tested.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeshMode {
    /// The mesh itself, voxelized at the configured resolution.
    Exact,
    /// Its convex hull: fast and exact for convex meshes, larger than a non-convex one.
    Hull,
}

/// A padded solid in its own frame.
#[derive(Clone, Debug)]
pub enum Solid {
    Sphere {
        radius: f32,
    },
    /// Half extents per axis.
    Box {
        half: Vector3<f32>,
    },
    /// Along `axis` (0, 1 or 2).
    Cylinder {
        radius: f32,
        half_height: f32,
        axis: usize,
    },
    Capsule {
        radius: f32,
        half_height: f32,
        axis: usize,
    },
    Grid(Arc<Occupancy>),
    /// Planes as (outward normal, offset): inside when normal . p <= offset for all.
    Hull(Arc<Vec<[f32; 4]>>),
}

impl Solid {
    #[inline]
    pub fn contains(&self, p: &Point3<f32>) -> bool {
        match self {
            Solid::Sphere { radius } => p.coords.norm_squared() <= radius * radius,
            Solid::Box { half } => {
                p.x.abs() <= half.x && p.y.abs() <= half.y && p.z.abs() <= half.z
            }
            Solid::Cylinder {
                radius,
                half_height,
                axis,
            } => {
                let (along, radial_sq) = split_axis(p, *axis);
                along.abs() <= *half_height && radial_sq <= radius * radius
            }
            Solid::Capsule {
                radius,
                half_height,
                axis,
            } => {
                let (along, radial_sq) = split_axis(p, *axis);
                let beyond = (along.abs() - half_height).max(0.0);
                radial_sq + beyond * beyond <= radius * radius
            }
            Solid::Grid(grid) => grid.contains(p),
            Solid::Hull(planes) => planes
                .iter()
                .all(|[nx, ny, nz, offset]| nx * p.x + ny * p.y + nz * p.z <= *offset),
        }
    }

    /// The center and radius of a sphere holding the solid, in its own frame.
    pub fn bounding_sphere(&self) -> (Vector3<f32>, f32) {
        let along = |axis: usize, length: f32| {
            let mut v = Vector3::zeros();
            v[axis] = length;
            v
        };
        match self {
            Solid::Sphere { radius } => (Vector3::zeros(), *radius),
            Solid::Box { half } => (Vector3::zeros(), half.norm()),
            Solid::Cylinder {
                radius,
                half_height,
                axis,
            } => (
                Vector3::zeros(),
                (along(*axis, *half_height) + along((axis + 1) % 3, *radius)).norm(),
            ),
            Solid::Capsule {
                radius,
                half_height,
                ..
            } => (Vector3::zeros(), half_height + radius),
            Solid::Grid(grid) => {
                let size = grid.cell
                    * Vector3::new(
                        grid.dims[0] as f32,
                        grid.dims[1] as f32,
                        grid.dims[2] as f32,
                    );
                (grid.origin + size / 2.0, size.norm() / 2.0)
            }
            Solid::Hull(_) => unreachable!("a hull's sphere comes from its vertices"),
        }
    }
}

#[inline]
fn split_axis(p: &Point3<f32>, axis: usize) -> (f32, f32) {
    let along = p[axis];
    (along, p.coords.norm_squared() - along * along)
}

/// A solid as a bit grid over its padded bounds.
#[derive(Clone, Debug)]
pub struct Occupancy {
    /// The corner of cell (0, 0, 0).
    pub origin: Vector3<f32>,
    pub cell: f32,
    pub dims: [usize; 3],
    bits: Vec<u64>,
}

impl Occupancy {
    #[inline]
    pub fn contains(&self, p: &Point3<f32>) -> bool {
        let local = (p.coords - self.origin) / self.cell;
        if local.x < 0.0 || local.y < 0.0 || local.z < 0.0 {
            return false;
        }
        let (i, j, k) = (local.x as usize, local.y as usize, local.z as usize);
        if i >= self.dims[0] || j >= self.dims[1] || k >= self.dims[2] {
            return false;
        }
        let index = (k * self.dims[1] + j) * self.dims[0] + i;
        self.bits[index >> 6] >> (index & 63) & 1 == 1
    }

    /// Cells set out of all.
    pub fn filled(&self) -> (usize, usize) {
        let set = self
            .bits
            .iter()
            .map(|word| word.count_ones() as usize)
            .sum();
        (set, self.dims.iter().product())
    }
}

/// A triangle mesh as the solid `mode` tests, inflated by `padding`; None for an empty one.
pub fn mesh_solid(
    vertices: &[Point3<f32>],
    triangles: &[[u32; 3]],
    padding: f32,
    mode: MeshMode,
    resolution: f32,
) -> Option<Solid> {
    if vertices.is_empty() || triangles.is_empty() {
        return None;
    }
    match mode {
        MeshMode::Hull => {
            hull_planes(vertices, padding).map(|planes| Solid::Hull(Arc::new(planes)))
        }
        MeshMode::Exact => Some(Solid::Grid(Arc::new(voxelize(
            vertices, triangles, padding, resolution,
        )?))),
    }
}

/// The convex hull's face planes, each pushed out by `padding`.
fn hull_planes(vertices: &[Point3<f32>], padding: f32) -> Option<Vec<[f32; 4]>> {
    let points: Vec<ParryVector> = vertices
        .iter()
        .map(|v| ParryVector::new(v.x, v.y, v.z))
        .collect();
    let (hull_vertices, hull_triangles) = parry3d::transformation::try_convex_hull(&points).ok()?;
    let centroid = hull_vertices
        .iter()
        .fold(ParryVector::ZERO, |sum, v| sum + *v)
        / hull_vertices.len() as f32;
    let mut planes: Vec<[f32; 4]> = Vec::new();
    for [a, b, c] in hull_triangles {
        let (a, b, c) = (
            hull_vertices[a as usize],
            hull_vertices[b as usize],
            hull_vertices[c as usize],
        );
        let normal = (b - a).cross(c - a);
        let length = normal.length();
        if length <= f32::EPSILON {
            continue;
        }
        // Outward, whichever way the hull wound the triangle.
        let normal = if normal.dot(a - centroid) < 0.0 {
            -normal / length
        } else {
            normal / length
        };
        let plane = [normal.x, normal.y, normal.z, normal.dot(a) + padding];
        // Coplanar triangles of one face give the same plane.
        if !planes
            .iter()
            .any(|p| (0..4).all(|i| (p[i] - plane[i]).abs() <= 1e-5))
        {
            planes.push(plane);
        }
    }
    (planes.len() >= 4).then_some(planes)
}

/// The mesh's solid plus everything within `padding` of its surface, as cells of `resolution`.
fn voxelize(
    vertices: &[Point3<f32>],
    triangles: &[[u32; 3]],
    padding: f32,
    resolution: f32,
) -> Option<Occupancy> {
    let (mut low, mut high) = (vertices[0].coords, vertices[0].coords);
    for v in vertices {
        low = low.inf(&v.coords);
        high = high.sup(&v.coords);
    }
    // Cells reaching one past the padding, so the grid's edge is always empty.
    let margin = Vector3::repeat(padding + resolution);
    let origin = low - margin;
    let span = high + margin - origin;
    let dims = [0, 1, 2].map(|axis| ((span[axis] / resolution).ceil() as usize).max(1));
    let cells = dims.iter().product::<usize>();
    let center = |i: usize, j: usize, k: usize| {
        origin + Vector3::new(i as f32 + 0.5, j as f32 + 0.5, k as f32 + 0.5) * resolution
    };

    // Votes per cell: inside along each axis's ray (crossing parity), so a mesh with a hole still mostly fills.
    let mut votes = vec![0u8; cells];
    let index = |i: usize, j: usize, k: usize| (k * dims[1] + j) * dims[0] + i;
    for axis in 0..3 {
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        let mut crossings: Vec<Vec<f32>> = vec![Vec::new(); dims[u] * dims[v]];
        for triangle in triangles {
            let [a, b, c] = triangle.map(|t| vertices[t as usize].coords - origin);
            let cells_under = |axis: usize| {
                let (low, high) = (
                    a[axis].min(b[axis]).min(c[axis]),
                    a[axis].max(b[axis]).max(c[axis]),
                );
                centers_within(low, high, resolution, dims[axis])
            };
            for cu in cells_under(u) {
                for cv in cells_under(v) {
                    let (pu, pv) = (
                        (cu as f32 + 0.5) * resolution,
                        (cv as f32 + 0.5) * resolution,
                    );
                    if let Some(depth) = ray_crossing(&a, &b, &c, axis, u, v, pu, pv) {
                        crossings[cv * dims[u] + cu].push(depth);
                    }
                }
            }
        }
        for cv in 0..dims[v] {
            for cu in 0..dims[u] {
                let column = &mut crossings[cv * dims[u] + cu];
                if column.len() < 2 {
                    continue;
                }
                column.sort_unstable_by(f32::total_cmp);
                for pair in column.as_chunks::<2>().0 {
                    for along in centers_within(pair[0], pair[1], resolution, dims[axis]) {
                        let mut cell = [0usize; 3];
                        (cell[axis], cell[u], cell[v]) = (along, cu, cv);
                        votes[index(cell[0], cell[1], cell[2])] += 1;
                    }
                }
            }
        }
    }

    // Outside cells within the padding (plus half a cell diagonal, so no point within it is missed) of the surface.
    let surface = TriMesh::new(
        vertices
            .iter()
            .map(|p| ParryVector::new(p.x, p.y, p.z))
            .collect(),
        triangles.to_vec(),
    )
    .ok()?;
    let reach = padding + resolution * 3f32.sqrt() / 2.0;
    let near: Vec<bool> = (0..cells)
        .into_par_iter()
        .map(|cell| {
            if votes[cell] >= 2 {
                return true;
            }
            let (i, j, k) = (
                cell % dims[0],
                (cell / dims[0]) % dims[1],
                cell / (dims[0] * dims[1]),
            );
            let c = center(i, j, k);
            surface.distance_to_local_point(ParryVector::new(c.x, c.y, c.z), false) <= reach
        })
        .collect();
    let mut bits = vec![0u64; cells.div_ceil(64)];
    for (cell, _) in near.iter().enumerate().filter(|(_, inside)| **inside) {
        bits[cell >> 6] |= 1 << (cell & 63);
    }
    Some(Occupancy {
        origin,
        cell: resolution,
        dims,
        bits,
    })
}

/// The cells (of `count` along one axis) whose centers lie in [low, high].
fn centers_within(low: f32, high: f32, resolution: f32, count: usize) -> std::ops::Range<usize> {
    let first = (low / resolution - 0.5).ceil().max(0.0) as usize;
    let end = ((high / resolution - 0.5).floor() + 1.0).max(0.0) as usize;
    first.min(count)..end.min(count)
}

/// Where the ray along `axis` through (pu, pv) crosses the triangle, as a coordinate on `axis`.
#[allow(clippy::too_many_arguments)]
fn ray_crossing(
    a: &Vector3<f32>,
    b: &Vector3<f32>,
    c: &Vector3<f32>,
    axis: usize,
    u: usize,
    v: usize,
    pu: f32,
    pv: f32,
) -> Option<f32> {
    let (mut b, mut c) = (b, c);
    let corner = |p: &Vector3<f32>| (p[u], p[v]);
    // Counterclockwise in (u, v), so every edge function is >= 0 inside.
    if cross(corner(a), corner(b), corner(c)) < 0.0 {
        std::mem::swap(&mut b, &mut c);
    }
    let (pa, pb, pc) = (corner(a), corner(b), corner(c));
    let point = (pu, pv);
    let mut weights = [0.0f32; 3];
    // Each edge's weight goes to the corner across from it.
    for (slot, (from, to)) in [(pb, pc), (pc, pa), (pa, pb)].into_iter().enumerate() {
        let e = edge(from, to, point);
        // On an edge: only the side that owns it (top-left), so a ray through an edge shared by two triangles counts once.
        let owns = (to.1 - from.1) > 0.0 || ((to.1 - from.1) == 0.0 && (to.0 - from.0) < 0.0);
        if e < 0.0 || (e == 0.0 && !owns) {
            return None;
        }
        weights[slot] = e;
    }
    let sum: f32 = weights.iter().sum();
    (sum > 0.0).then(|| (weights[0] * a[axis] + weights[1] * b[axis] + weights[2] * c[axis]) / sum)
}

/// Twice the signed area of (p, q, r).
fn cross(p: (f32, f32), q: (f32, f32), r: (f32, f32)) -> f32 {
    (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0)
}

/// Which side of the edge `from -> to` the point is on, computed from its endpoints in one fixed order so the edge two triangles share gives them exactly opposite values.
fn edge(from: (f32, f32), to: (f32, f32), point: (f32, f32)) -> f32 {
    if (from.0, from.1) <= (to.0, to.1) {
        cross(from, to, point)
    } else {
        -cross(to, from, point)
    }
}

/// The vertices of a hull's solid, for its bounding sphere.
pub fn bounding_sphere_of(points: &[Point3<f32>], padding: f32) -> (Vector3<f32>, f32) {
    let (mut low, mut high) = (points[0].coords, points[0].coords);
    for p in points {
        low = low.inf(&p.coords);
        high = high.sup(&p.coords);
    }
    let center = (low + high) / 2.0;
    let radius = points
        .iter()
        .map(|p| (p.coords - center).norm())
        .fold(0.0, f32::max);
    (center, radius + padding)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An L-shaped prism (non-convex), 0..2 x 0..2 x 0..1 minus the 1..2 x 1..2 corner.
    fn l_shape() -> (Vec<Point3<f32>>, Vec<[u32; 3]>) {
        let outline = [
            (0.0, 0.0),
            (2.0, 0.0),
            (2.0, 1.0),
            (1.0, 1.0),
            (1.0, 2.0),
            (0.0, 2.0),
        ];
        let mut vertices = Vec::new();
        for z in [0.0, 1.0] {
            for (x, y) in outline {
                vertices.push(Point3::new(x, y, z));
            }
        }
        // Caps: the L as two convex quads; the walls: two triangles per outline edge.
        let mut triangles: Vec<[u32; 3]> = Vec::new();
        for [a, b, c] in [[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 5]] {
            triangles.push([a, b, c]);
            triangles.push([a + 6, b + 6, c + 6]);
        }
        for i in 0..6u32 {
            let j = (i + 1) % 6;
            triangles.push([i, j, j + 6]);
            triangles.push([i, j + 6, i + 6]);
        }
        (vertices, triangles)
    }

    #[test]
    fn primitives_are_inflated_by_the_padding() {
        let padded = |solid: Solid, inside: [f32; 3], outside: [f32; 3]| {
            assert!(
                solid.contains(&Point3::from(inside)),
                "{solid:?} holds {inside:?}"
            );
            assert!(
                !solid.contains(&Point3::from(outside)),
                "{solid:?} leaves {outside:?}"
            );
        };
        // A 0.5 m sphere with 0.1 of padding, and so on.
        padded(
            Solid::Sphere { radius: 0.6 },
            [0.59, 0.0, 0.0],
            [0.61, 0.0, 0.0],
        );
        padded(
            Solid::Box {
                half: Vector3::new(1.1, 0.6, 0.1),
            },
            [1.05, 0.5, 0.0],
            [1.0, 0.65, 0.0],
        );
        padded(
            Solid::Cylinder {
                radius: 0.3,
                half_height: 1.0,
                axis: 2,
            },
            [0.2, 0.2, 0.9],
            [0.0, 0.0, 1.05],
        );
        padded(
            Solid::Capsule {
                radius: 0.3,
                half_height: 1.0,
                axis: 0,
            },
            [1.25, 0.0, 0.0],
            [1.2, 0.25, 0.0],
        );
    }

    #[test]
    fn an_exact_mesh_keeps_its_concavity_and_a_hull_does_not() {
        let (vertices, triangles) = l_shape();
        let exact = mesh_solid(&vertices, &triangles, 0.05, MeshMode::Exact, 0.02).unwrap();
        let hull = mesh_solid(&vertices, &triangles, 0.05, MeshMode::Hull, 0.02).unwrap();
        let notch = Point3::new(1.5, 1.5, 0.5);
        let body = Point3::new(0.5, 1.5, 0.5);
        let just_outside = Point3::new(-0.04, 0.5, 0.5);
        let beyond_padding = Point3::new(-0.15, 0.5, 0.5);
        assert!(exact.contains(&body) && exact.contains(&just_outside));
        assert!(!exact.contains(&notch) && !exact.contains(&beyond_padding));
        assert!(hull.contains(&body) && hull.contains(&notch) && hull.contains(&just_outside));
        assert!(!hull.contains(&beyond_padding));
        // A cube whose quads split along diagonals the cell centers lie on: each shared edge still counts once.
        let corners: Vec<Point3<f32>> = (0..8)
            .map(|i| {
                Point3::new(
                    [-0.2, 0.2][i & 1],
                    [-0.2, 0.2][i >> 1 & 1],
                    [-0.2, 0.2][i >> 2],
                )
            })
            .collect();
        let quads = [
            [0, 1, 3, 2],
            [4, 6, 7, 5],
            [0, 4, 5, 1],
            [2, 3, 7, 6],
            [0, 2, 6, 4],
            [1, 5, 7, 3],
        ];
        let cube: Vec<[u32; 3]> = quads
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
            .collect();
        let cube = mesh_solid(&corners, &cube, 0.03, MeshMode::Exact, 0.01).unwrap();
        assert!([0.0, 0.1, 0.22]
            .iter()
            .all(|&x| cube.contains(&Point3::new(x, 0.0, 0.0))));
        assert!(!cube.contains(&Point3::new(0.3, 0.0, 0.0)));
    }
}
