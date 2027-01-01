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

//! MuJoCo's ray casts (engine_ray.c) against its analytic geoms: planes, spheres, capsules, ellipsoids and cylinders.

pub type Vec3 = [f64; 3];
/// A geom's world rotation as MuJoCo's geom_xmat holds it: row major, columns the geom's axes.
pub type Mat3 = [f64; 9];

/// mjMINVAL: below it a quantity counts as zero.
const MIN_VALUE: f64 = 1e-15;

/// The rounded geom types, numbered as mjtGeom numbers them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rounded {
    Sphere = 2,
    Capsule = 3,
    Ellipsoid = 4,
    Cylinder = 5,
}

impl Rounded {
    pub fn from_mjtgeom(kind: i32) -> Option<Rounded> {
        [
            Rounded::Sphere,
            Rounded::Capsule,
            Rounded::Ellipsoid,
            Rounded::Cylinder,
        ]
        .into_iter()
        .find(|rounded| *rounded as i32 == kind)
    }
}

pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// mat' * v: a world vector in the frame `mat` rotates to the world.
pub fn to_local(mat: &Mat3, v: Vec3) -> Vec3 {
    [
        mat[0] * v[0] + mat[3] * v[1] + mat[6] * v[2],
        mat[1] * v[0] + mat[4] * v[1] + mat[7] * v[2],
        mat[2] * v[0] + mat[5] * v[1] + mat[8] * v[2],
    ]
}

/// mat * v: a vector of the frame `mat` rotates to the world, in the world.
pub fn to_world(mat: &Mat3, v: Vec3) -> Vec3 {
    [
        mat[0] * v[0] + mat[1] * v[1] + mat[2] * v[2],
        mat[3] * v[0] + mat[4] * v[1] + mat[5] * v[2],
        mat[6] * v[0] + mat[7] * v[1] + mat[8] * v[2],
    ]
}

fn unit(v: Vec3) -> Vec3 {
    let length = dot(v, v).sqrt();
    if length < MIN_VALUE {
        return [0.0; 3];
    }
    v.map(|x| x / length)
}

/// The plane through `pos` with normal `mat`'s z axis, hit from its front only, within its half sizes where they are positive (RayScene's _plane, MuJoCo's ray_plane).
pub fn plane(pos: Vec3, mat: &Mat3, size: Vec3, origin: Vec3, direction: Vec3) -> (f64, Vec3) {
    let point = to_local(mat, sub(origin, pos));
    let toward = to_local(mat, direction);
    let normal = [mat[2], mat[5], mat[8]];
    if toward[2] >= -MIN_VALUE {
        return (f64::INFINITY, normal);
    }
    let dist = -point[2] / toward[2];
    if dist < 0.0 {
        return (f64::INFINITY, normal);
    }
    for axis in 0..2 {
        if size[axis] > 0.0 && (point[axis] + dist * toward[axis]).abs() > size[axis] {
            return (f64::INFINITY, normal);
        }
    }
    (dist, normal)
}

/// MuJoCo's ray_quad: the smallest non-negative root of a x^2 + 2 b x + c (-1 if none), and both roots.
fn quadratic(a: f64, b: f64, c: f64) -> (f64, [f64; 2]) {
    let det = b * b - a * c;
    if det < MIN_VALUE {
        return (-1.0, [-1.0, -1.0]);
    }
    let det = det.sqrt();
    let roots = [(-b - det) / a, (-b + det) / a];
    let smallest = if roots[0] >= 0.0 {
        roots[0]
    } else if roots[1] >= 0.0 {
        roots[1]
    } else {
        -1.0
    };
    (smallest, roots)
}

/// MuJoCo's ray_sphere: the distance along `direction` to the sphere of squared radius `radius_sqr`, -1 on a miss.
fn sphere_distance(pos: Vec3, radius_sqr: f64, origin: Vec3, direction: Vec3) -> f64 {
    let dif = sub(origin, pos);
    let a = dot(direction, direction);
    let b = dot(direction, dif);
    let c = dot(dif, dif) - radius_sqr;
    quadratic(a, b, c).0
}

/// Distance along a world ray to a rounded geom (-1 on a miss) and the outward unit normal where it hits, as mj_ray finds them.
pub fn rounded(
    kind: Rounded,
    pos: Vec3,
    mat: &Mat3,
    size: Vec3,
    origin: Vec3,
    direction: Vec3,
) -> (f64, Vec3) {
    let miss = (-1.0, [0.0; 3]);
    match kind {
        Rounded::Sphere => {
            let x = sphere_distance(pos, size[0] * size[0], origin, direction);
            if x < 0.0 {
                return miss;
            }
            let hit = [0, 1, 2].map(|i| origin[i] + x * direction[i] - pos[i]);
            (x, unit(hit))
        }
        Rounded::Capsule => {
            let bound = size[0] + size[1];
            if sphere_distance(pos, bound * bound, origin, direction) < 0.0 {
                return miss;
            }
            let (lpnt, lvec) = (to_local(mat, sub(origin, pos)), to_local(mat, direction));
            let mut x = -1.0;
            let radius_sqr = size[0] * size[0];
            // The round side, between the caps.
            let mut a = lvec[0] * lvec[0] + lvec[1] * lvec[1];
            let b = lvec[0] * lpnt[0] + lvec[1] * lpnt[1];
            let c = lpnt[0] * lpnt[0] + lpnt[1] * lpnt[1] - radius_sqr;
            let (side, _) = quadratic(a, b, c);
            if side >= 0.0 && (lpnt[2] + side * lvec[2]).abs() <= size[1] {
                x = side;
            }
            // The caps: each sphere's half beyond its end of the segment.
            a += lvec[2] * lvec[2];
            for end in [1.0, -1.0] {
                let ldif = [lpnt[0], lpnt[1], lpnt[2] - end * size[1]];
                let (_, roots) = quadratic(a, dot(lvec, ldif), dot(ldif, ldif) - radius_sqr);
                for root in roots {
                    if root >= 0.0
                        && end * (lpnt[2] + root * lvec[2]) >= size[1]
                        && (x < 0.0 || root < x)
                    {
                        x = root;
                    }
                }
            }
            if x < 0.0 {
                return miss;
            }
            let hit = [0, 1, 2].map(|i| lpnt[i] + x * lvec[i]);
            let axis = hit[2].clamp(-size[1], size[1]);
            (x, unit(to_world(mat, [hit[0], hit[1], hit[2] - axis])))
        }
        Rounded::Ellipsoid => {
            let (lpnt, lvec) = (to_local(mat, sub(origin, pos)), to_local(mat, direction));
            let s = size.map(|r| 1.0 / (r * r));
            let a = s[0] * lvec[0] * lvec[0] + s[1] * lvec[1] * lvec[1] + s[2] * lvec[2] * lvec[2];
            let b = s[0] * lvec[0] * lpnt[0] + s[1] * lvec[1] * lpnt[1] + s[2] * lvec[2] * lpnt[2];
            let c = s[0] * lpnt[0] * lpnt[0] + s[1] * lpnt[1] * lpnt[1] + s[2] * lpnt[2] * lpnt[2]
                - 1.0;
            let (x, _) = quadratic(a, b, c);
            if x < 0.0 {
                return miss;
            }
            let hit = [0, 1, 2].map(|i| (lpnt[i] + x * lvec[i]) * s[i]);
            (x, unit(to_world(mat, hit)))
        }
        Rounded::Cylinder => {
            let bound = size[0] * size[0] + size[1] * size[1];
            if sphere_distance(pos, bound, origin, direction) < 0.0 {
                return miss;
            }
            let (lpnt, lvec) = (to_local(mat, sub(origin, pos)), to_local(mat, direction));
            let mut x = -1.0;
            let mut normal = [0.0; 3];
            // The flat ends, within the radius.
            if lvec[2].abs() > MIN_VALUE {
                for end in [-1.0, 1.0] {
                    let cap = (end * size[1] - lpnt[2]) / lvec[2];
                    if cap >= 0.0 {
                        let p0 = lpnt[0] + cap * lvec[0];
                        let p1 = lpnt[1] + cap * lvec[1];
                        if p0 * p0 + p1 * p1 <= size[0] * size[0] && (x < 0.0 || cap < x) {
                            x = cap;
                            normal = [0.0, 0.0, end];
                        }
                    }
                }
            }
            // The round side, between the ends.
            let a = lvec[0] * lvec[0] + lvec[1] * lvec[1];
            let b = lvec[0] * lpnt[0] + lvec[1] * lpnt[1];
            let c = lpnt[0] * lpnt[0] + lpnt[1] * lpnt[1] - size[0] * size[0];
            let (side, _) = quadratic(a, b, c);
            if side >= 0.0 && (lpnt[2] + side * lvec[2]).abs() <= size[1] && (x < 0.0 || side < x) {
                x = side;
                normal = [lpnt[0] + side * lvec[0], lpnt[1] + side * lvec[1], 0.0];
            }
            if x < 0.0 {
                return miss;
            }
            (x, unit(to_world(mat, normal)))
        }
    }
}
