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

//! Small dense linear algebra: 3x3 rotation/vector helpers and a cyclic-Jacobi symmetric eigensolver (also 4x4).

pub type Mat3 = [[f64; 3]; 3];
pub type Vec3 = [f64; 3];

pub fn identity() -> Mat3 {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

pub fn mat_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            for (k, b_row) in b.iter().enumerate() {
                out[i][j] += a[i][k] * b_row[j];
            }
        }
    }
    out
}

pub fn transpose(a: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[j][i];
        }
    }
    out
}

pub fn mat_vec(a: &Mat3, v: &Vec3) -> Vec3 {
    let mut out = [0.0; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i] += a[i][j] * v[j];
        }
    }
    out
}

pub fn add(a: &Vec3, b: &Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub(a: &Vec3, b: &Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale(v: &Vec3, k: f64) -> Vec3 {
    [v[0] * k, v[1] * k, v[2] * k]
}

pub fn norm(v: &Vec3) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// The cross-product matrix: `skew(v) * u == v x u`.
pub fn skew(v: &Vec3) -> Mat3 {
    [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]
}

pub fn add_mat(a: &Mat3, b: &Mat3) -> Mat3 {
    std::array::from_fn(|i| std::array::from_fn(|j| a[i][j] + b[i][j]))
}

pub fn sub_mat(a: &Mat3, b: &Mat3) -> Mat3 {
    std::array::from_fn(|i| std::array::from_fn(|j| a[i][j] - b[i][j]))
}

pub fn det(m: &Mat3) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// The inverse of `m` (adjugate over determinant), or None when it is singular.
pub fn inverse(m: &Mat3) -> Option<Mat3> {
    let determinant = det(m);
    if determinant.abs() < f64::EPSILON {
        return None;
    }
    let cofactor =
        |r0: usize, c0: usize, r1: usize, c1: usize| m[r0][c0] * m[r1][c1] - m[r0][c1] * m[r1][c0];
    Some([
        [
            cofactor(1, 1, 2, 2) / determinant,
            -cofactor(0, 1, 2, 2) / determinant,
            cofactor(0, 1, 1, 2) / determinant,
        ],
        [
            -cofactor(1, 0, 2, 2) / determinant,
            cofactor(0, 0, 2, 2) / determinant,
            -cofactor(0, 0, 1, 2) / determinant,
        ],
        [
            cofactor(1, 0, 2, 1) / determinant,
            -cofactor(0, 0, 2, 1) / determinant,
            cofactor(0, 0, 1, 1) / determinant,
        ],
    ])
}
/// Rotation about +z by `yaw` radians.
pub fn rot_z(yaw: f64) -> Mat3 {
    let (s, c) = yaw.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

/// `rotation` split as rot_z(yaw) * tilt: the turn about z and the roll and pitch left after it.
pub fn yaw_and_tilt(rotation: &Mat3) -> (Mat3, Mat3) {
    let turn = rot_z(rotation[1][0].atan2(rotation[0][0]));
    let tilt = mat_mul(&transpose(&turn), rotation);
    (turn, tilt)
}

/// Rotation matrix -> quaternion `[w, x, y, z]` (Shepperd's method, Eigen's branch structure).
pub fn quat_from_mat(m: &Mat3) -> [f64; 4] {
    let trace = m[0][0] + m[1][1] + m[2][2];
    if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [
            0.25 * s,
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
        ]
    } else if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
        let s = (1.0 + m[0][0] - m[1][1] - m[2][2]).sqrt() * 2.0;
        [
            (m[2][1] - m[1][2]) / s,
            0.25 * s,
            (m[0][1] + m[1][0]) / s,
            (m[0][2] + m[2][0]) / s,
        ]
    } else if m[1][1] > m[2][2] {
        let s = (1.0 + m[1][1] - m[0][0] - m[2][2]).sqrt() * 2.0;
        [
            (m[0][2] - m[2][0]) / s,
            (m[0][1] + m[1][0]) / s,
            0.25 * s,
            (m[1][2] + m[2][1]) / s,
        ]
    } else {
        let s = (1.0 + m[2][2] - m[0][0] - m[1][1]).sqrt() * 2.0;
        [
            (m[1][0] - m[0][1]) / s,
            (m[0][2] + m[2][0]) / s,
            (m[1][2] + m[2][1]) / s,
            0.25 * s,
        ]
    }
}

/// Quaternion `[w, x, y, z]` -> rotation matrix.
pub fn mat_from_quat(q: &[f64; 4]) -> Mat3 {
    let [w, x, y, z] = *q;
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
        ],
        [
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
        ],
        [
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

/// Quaternion `[w, x, y, z]` of any length -> rotation matrix (normalized first, so the matrix is orthonormal).
pub fn rotation_from_quat(q: &[f64; 4]) -> Mat3 {
    let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    mat_from_quat(&q.map(|v| v / norm))
}

/// The rotation `share` of the way from `from` to `to` along the shorter arc (quaternion slerp; nlerp when they nearly coincide).
pub fn slerp(from: &Mat3, to: &Mat3, share: f64) -> Mat3 {
    let quat_from = quat_from_mat(from);
    let mut quat_to = quat_from_mat(to);
    let mut dot: f64 = (0..4).map(|i| quat_from[i] * quat_to[i]).sum();
    if dot < 0.0 {
        quat_to = quat_to.map(|v| -v);
        dot = -dot;
    }
    let angle = dot.min(1.0).acos();
    let (weight_from, weight_to) = if angle.sin() > f64::EPSILON.sqrt() {
        (
            ((1.0 - share) * angle).sin() / angle.sin(),
            (share * angle).sin() / angle.sin(),
        )
    } else {
        (1.0 - share, share)
    };
    rotation_from_quat(&std::array::from_fn(|i| {
        weight_from * quat_from[i] + weight_to * quat_to[i]
    }))
}

/// Turn angle of rotation `r` (rad), from both its trace and its skew part, so it reads 0 for R * R^T even when R is slightly non-orthonormal.
pub fn rotation_angle(r: &Mat3) -> f64 {
    let skew = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
    (norm(&skew) / 2.0).atan2((r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0)
}

/// Geodesic rotation angle between two orientations, in radians (Eigen `angularDistance`).
pub fn angular_distance(r1: &Mat3, r2: &Mat3) -> f64 {
    let q1 = quat_from_mat(r1);
    let q2 = quat_from_mat(r2);
    // d = q1 * conj(q2)
    let (w1, x1, y1, z1) = (q1[0], q1[1], q1[2], q1[3]);
    let (w2, x2, y2, z2) = (q2[0], -q2[1], -q2[2], -q2[3]);
    let dw = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2;
    let dx = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2;
    let dy = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2;
    let dz = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2;
    2.0 * (dx * dx + dy * dy + dz * dz).sqrt().atan2(dw.abs())
}

/// Jacobi sweeps stop once the off-diagonal sum of squares is below this (converged to f64 precision).
const JACOBI_CONVERGED_OFF_DIAGONAL: f64 = 1e-30;
/// An off-diagonal entry this small is already zero; rotating it would divide by ~0.
const JACOBI_ZERO_ENTRY: f64 = 1e-300;

/// Symmetric N x N eigendecomposition: (values ascending, vectors), column `vectors[..][i]` for `values[i]`; index loops read clearer here.
#[allow(clippy::needless_range_loop)]
pub fn jacobi_eigen<const N: usize>(mut a: [[f64; N]; N]) -> ([f64; N], [[f64; N]; N]) {
    let mut v = [[0.0; N]; N];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for _sweep in 0..64 {
        let mut off = 0.0;
        for p in 0..N {
            for q in (p + 1)..N {
                off += a[p][q] * a[p][q];
            }
        }
        if off < JACOBI_CONVERGED_OFF_DIAGONAL {
            break;
        }
        for p in 0..(N - 1) {
            for q in (p + 1)..N {
                if a[p][q].abs() < JACOBI_ZERO_ENTRY {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = if theta >= 0.0 {
                    1.0 / (theta + (theta * theta + 1.0).sqrt())
                } else {
                    -1.0 / (-theta + (theta * theta + 1.0).sqrt())
                };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                let apq = a[p][q];
                a[p][p] -= t * apq;
                a[q][q] += t * apq;
                a[p][q] = 0.0;
                a[q][p] = 0.0;
                for i in 0..N {
                    if i == p || i == q {
                        continue;
                    }
                    let aip = a[i][p];
                    let aiq = a[i][q];
                    a[i][p] = c * aip - s * aiq;
                    a[p][i] = a[i][p];
                    a[i][q] = s * aip + c * aiq;
                    a[q][i] = a[i][q];
                }
                for row in v.iter_mut() {
                    let vip = row[p];
                    let viq = row[q];
                    row[p] = c * vip - s * viq;
                    row[q] = s * vip + c * viq;
                }
            }
        }
    }
    // Sort ascending by eigenvalue, permuting eigenvector columns to match.
    let mut order: [usize; N] = [0; N];
    for (i, slot) in order.iter_mut().enumerate() {
        *slot = i;
    }
    order.sort_by(|&i, &j| {
        a[i][i]
            .partial_cmp(&a[j][j])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut values = [0.0; N];
    let mut vectors = [[0.0; N]; N];
    for (dst, &src) in order.iter().enumerate() {
        values[dst] = a[src][src];
        for row in 0..N {
            vectors[row][dst] = v[row][src];
        }
    }
    (values, vectors)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A turn quaternion with |q| = 1 - 1.3e-6, as odometry quaternions arrive.
    pub(crate) fn short_quat() -> [f64; 4] {
        let q = [0.9, 0.3, -0.2, 0.1];
        let scale = (1.0 - 1.3e-6) / q.iter().map(|v| v * v).sum::<f64>().sqrt();
        q.map(|v| v * scale)
    }

    #[test]
    fn rotation_from_quat_is_orthonormal_for_a_non_unit_quaternion() {
        let r = rotation_from_quat(&short_quat());
        let rrt = mat_mul(&r, &transpose(&r));
        for (i, row) in rrt.iter().enumerate() {
            for (j, v) in row.iter().enumerate() {
                assert!(
                    (v - if i == j { 1.0 } else { 0.0 }).abs() < 1e-14,
                    "R R^T [{i}][{j}] = {v}"
                );
            }
        }
    }

    #[test]
    fn rotation_angle_reads_zero_for_a_non_orthonormal_matrix_against_itself() {
        let r = mat_from_quat(&short_quat());
        let same = mat_mul(&r, &transpose(&r));
        // the trace alone reads a phantom turn here
        let cos = ((same[0][0] + same[1][1] + same[2][2] - 1.0) / 2.0).clamp(-1.0, 1.0);
        assert!(cos.acos() > 1e-3);
        assert!(rotation_angle(&same) < 1e-12);
    }

    #[test]
    fn rotation_angle_matches_known_turns() {
        for angle in [1e-6, 0.004, 0.5, 2.0, 3.1] {
            assert!(
                (rotation_angle(&rot_z(angle)) - angle).abs() < 1e-12,
                "{angle}"
            );
        }
    }
}
