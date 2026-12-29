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

pub fn mat_mul(left: &Mat3, right: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for row in 0..3 {
        for column in 0..3 {
            for (shared_index, b_row) in right.iter().enumerate() {
                out[row][column] += left[row][shared_index] * b_row[column];
            }
        }
    }
    out
}

pub fn transpose(matrix: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for row in 0..3 {
        for column in 0..3 {
            out[row][column] = matrix[column][row];
        }
    }
    out
}

pub fn mat_vec(matrix: &Mat3, vector: &Vec3) -> Vec3 {
    let mut out = [0.0; 3];
    for row in 0..3 {
        for column in 0..3 {
            out[row] += matrix[row][column] * vector[column];
        }
    }
    out
}

pub fn add(left: &Vec3, right: &Vec3) -> Vec3 {
    [left[0] + right[0], left[1] + right[1], left[2] + right[2]]
}

pub fn sub(left: &Vec3, right: &Vec3) -> Vec3 {
    [left[0] - right[0], left[1] - right[1], left[2] - right[2]]
}

pub fn scale(vector: &Vec3, scalar: f64) -> Vec3 {
    [vector[0] * scalar, vector[1] * scalar, vector[2] * scalar]
}

pub fn norm(vector: &Vec3) -> f64 {
    (vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]).sqrt()
}

/// The cross-product matrix: `skew(vector) * u == vector x u`.
pub fn skew(vector: &Vec3) -> Mat3 {
    [
        [0.0, -vector[2], vector[1]],
        [vector[2], 0.0, -vector[0]],
        [-vector[1], vector[0], 0.0],
    ]
}

pub fn add_mat(left: &Mat3, right: &Mat3) -> Mat3 {
    std::array::from_fn(|row| std::array::from_fn(|column| left[row][column] + right[row][column]))
}

pub fn sub_mat(left: &Mat3, right: &Mat3) -> Mat3 {
    std::array::from_fn(|row| std::array::from_fn(|column| left[row][column] - right[row][column]))
}

pub fn det(matrix: &Mat3) -> f64 {
    matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1])
        - matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0])
        + matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0])
}

/// The inverse of `matrix` (adjugate over determinant), or None when it is singular.
pub fn inverse(matrix: &Mat3) -> Option<Mat3> {
    let determinant = det(matrix);
    if determinant.abs() < f64::EPSILON {
        return None;
    }
    let cofactor =
        |first_row: usize, first_column: usize, second_row: usize, second_column: usize| {
            matrix[first_row][first_column] * matrix[second_row][second_column]
                - matrix[first_row][second_column] * matrix[second_row][first_column]
        };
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
    let (sin, cos) = yaw.sin_cos();
    [[cos, -sin, 0.0], [sin, cos, 0.0], [0.0, 0.0, 1.0]]
}

/// `rotation` split as rot_z(yaw) * tilt: the turn about z and the roll and pitch left after it.
pub fn yaw_and_tilt(rotation: &Mat3) -> (Mat3, Mat3) {
    let turn = rot_z(rotation[1][0].atan2(rotation[0][0]));
    let tilt = mat_mul(&transpose(&turn), rotation);
    (turn, tilt)
}

/// Rotation matrix -> quaternion `[w, x, y, z]` (Shepperd's method, Eigen's branch structure).
pub fn quat_from_mat(matrix: &Mat3) -> [f64; 4] {
    let trace = matrix[0][0] + matrix[1][1] + matrix[2][2];
    if trace > 0.0 {
        let scale_factor = (trace + 1.0).sqrt() * 2.0;
        [
            0.25 * scale_factor,
            (matrix[2][1] - matrix[1][2]) / scale_factor,
            (matrix[0][2] - matrix[2][0]) / scale_factor,
            (matrix[1][0] - matrix[0][1]) / scale_factor,
        ]
    } else if matrix[0][0] > matrix[1][1] && matrix[0][0] > matrix[2][2] {
        let scale_factor = (1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]).sqrt() * 2.0;
        [
            (matrix[2][1] - matrix[1][2]) / scale_factor,
            0.25 * scale_factor,
            (matrix[0][1] + matrix[1][0]) / scale_factor,
            (matrix[0][2] + matrix[2][0]) / scale_factor,
        ]
    } else if matrix[1][1] > matrix[2][2] {
        let scale_factor = (1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]).sqrt() * 2.0;
        [
            (matrix[0][2] - matrix[2][0]) / scale_factor,
            (matrix[0][1] + matrix[1][0]) / scale_factor,
            0.25 * scale_factor,
            (matrix[1][2] + matrix[2][1]) / scale_factor,
        ]
    } else {
        let scale_factor = (1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]).sqrt() * 2.0;
        [
            (matrix[1][0] - matrix[0][1]) / scale_factor,
            (matrix[0][2] + matrix[2][0]) / scale_factor,
            (matrix[1][2] + matrix[2][1]) / scale_factor,
            0.25 * scale_factor,
        ]
    }
}

/// Quaternion `[w, x, y, z]` -> rotation matrix.
pub fn mat_from_quat(quaternion: &[f64; 4]) -> Mat3 {
    let [w, x, y, z] = *quaternion;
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
pub fn rotation_from_quat(quaternion: &[f64; 4]) -> Mat3 {
    let norm = (quaternion[0] * quaternion[0]
        + quaternion[1] * quaternion[1]
        + quaternion[2] * quaternion[2]
        + quaternion[3] * quaternion[3])
        .sqrt();
    mat_from_quat(&quaternion.map(|component| component / norm))
}

/// The rotation `share` of the way from `from` to `to` along the shorter arc (quaternion slerp; nlerp when they nearly coincide).
pub fn slerp(from: &Mat3, to: &Mat3, share: f64) -> Mat3 {
    let quat_from = quat_from_mat(from);
    let mut quat_to = quat_from_mat(to);
    let mut dot: f64 = (0..4)
        .map(|component| quat_from[component] * quat_to[component])
        .sum();
    if dot < 0.0 {
        quat_to = quat_to.map(|component| -component);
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
    rotation_from_quat(&std::array::from_fn(|component| {
        weight_from * quat_from[component] + weight_to * quat_to[component]
    }))
}

/// Turn angle of rotation `rotation` (rad), from both its trace and its skew part, so it reads 0 for R * R^T even when R is slightly non-orthonormal.
pub fn rotation_angle(rotation: &Mat3) -> f64 {
    let skew = [
        rotation[2][1] - rotation[1][2],
        rotation[0][2] - rotation[2][0],
        rotation[1][0] - rotation[0][1],
    ];
    (norm(&skew) / 2.0).atan2((rotation[0][0] + rotation[1][1] + rotation[2][2] - 1.0) / 2.0)
}

/// Geodesic rotation angle between two orientations, in radians (Eigen `angularDistance`).
pub fn angular_distance(first_rotation: &Mat3, second_rotation: &Mat3) -> f64 {
    let first_quat = quat_from_mat(first_rotation);
    let second_quat = quat_from_mat(second_rotation);
    // d = first_quat * conj(second_quat)
    let (first_w, first_x, first_y, first_z) =
        (first_quat[0], first_quat[1], first_quat[2], first_quat[3]);
    let (second_w, second_x, second_y, second_z) = (
        second_quat[0],
        -second_quat[1],
        -second_quat[2],
        -second_quat[3],
    );
    let dw = first_w * second_w - first_x * second_x - first_y * second_y - first_z * second_z;
    let dx = first_w * second_x + first_x * second_w + first_y * second_z - first_z * second_y;
    let dy = first_w * second_y - first_x * second_z + first_y * second_w + first_z * second_x;
    let dz = first_w * second_z + first_x * second_y - first_y * second_x + first_z * second_w;
    2.0 * (dx * dx + dy * dy + dz * dz).sqrt().atan2(dw.abs())
}

/// Jacobi sweeps stop once the off-diagonal sum of squares is below this (converged to f64 precision).
const JACOBI_CONVERGED_OFF_DIAGONAL: f64 = 1e-30;
/// An off-diagonal entry this small is already zero; rotating it would divide by ~0.
const JACOBI_ZERO_ENTRY: f64 = 1e-300;

/// Symmetric N x N eigendecomposition: (values ascending, vectors), column `vectors[..][i]` for `values[i]`; index loops read clearer here.
#[allow(clippy::needless_range_loop)]
pub fn jacobi_eigen<const N: usize>(mut matrix: [[f64; N]; N]) -> ([f64; N], [[f64; N]; N]) {
    let mut eigenvectors = [[0.0; N]; N];
    for (diagonal, row) in eigenvectors.iter_mut().enumerate() {
        row[diagonal] = 1.0;
    }
    for _sweep in 0..64 {
        let mut off = 0.0;
        for pivot_row in 0..N {
            for pivot_column in (pivot_row + 1)..N {
                off += matrix[pivot_row][pivot_column] * matrix[pivot_row][pivot_column];
            }
        }
        if off < JACOBI_CONVERGED_OFF_DIAGONAL {
            break;
        }
        for pivot_row in 0..(N - 1) {
            for pivot_column in (pivot_row + 1)..N {
                if matrix[pivot_row][pivot_column].abs() < JACOBI_ZERO_ENTRY {
                    continue;
                }
                let theta = (matrix[pivot_column][pivot_column] - matrix[pivot_row][pivot_row])
                    / (2.0 * matrix[pivot_row][pivot_column]);
                let tangent = if theta >= 0.0 {
                    1.0 / (theta + (theta * theta + 1.0).sqrt())
                } else {
                    -1.0 / (-theta + (theta * theta + 1.0).sqrt())
                };
                let cosine = 1.0 / (tangent * tangent + 1.0).sqrt();
                let sine = tangent * cosine;
                let apq = matrix[pivot_row][pivot_column];
                matrix[pivot_row][pivot_row] -= tangent * apq;
                matrix[pivot_column][pivot_column] += tangent * apq;
                matrix[pivot_row][pivot_column] = 0.0;
                matrix[pivot_column][pivot_row] = 0.0;
                for other_index in 0..N {
                    if other_index == pivot_row || other_index == pivot_column {
                        continue;
                    }
                    let aip = matrix[other_index][pivot_row];
                    let aiq = matrix[other_index][pivot_column];
                    matrix[other_index][pivot_row] = cosine * aip - sine * aiq;
                    matrix[pivot_row][other_index] = matrix[other_index][pivot_row];
                    matrix[other_index][pivot_column] = sine * aip + cosine * aiq;
                    matrix[pivot_column][other_index] = matrix[other_index][pivot_column];
                }
                for row in eigenvectors.iter_mut() {
                    let vip = row[pivot_row];
                    let viq = row[pivot_column];
                    row[pivot_row] = cosine * vip - sine * viq;
                    row[pivot_column] = sine * vip + cosine * viq;
                }
            }
        }
    }
    // Sort ascending by eigenvalue, permuting eigenvector columns to match.
    let mut order: [usize; N] = [0; N];
    for (index, slot) in order.iter_mut().enumerate() {
        *slot = index;
    }
    order.sort_by(|&first, &second| {
        matrix[first][first]
            .partial_cmp(&matrix[second][second])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut values = [0.0; N];
    let mut vectors = [[0.0; N]; N];
    for (dst, &src) in order.iter().enumerate() {
        values[dst] = matrix[src][src];
        for row in 0..N {
            vectors[row][dst] = eigenvectors[row][src];
        }
    }
    (values, vectors)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A turn quaternion with |q| = 1 - 1.3e-6, as odometry quaternions arrive.
    pub(crate) fn short_quat() -> [f64; 4] {
        let quaternion = [0.9, 0.3, -0.2, 0.1];
        let scale = (1.0 - 1.3e-6)
            / quaternion
                .iter()
                .map(|component| component * component)
                .sum::<f64>()
                .sqrt();
        quaternion.map(|component| component * scale)
    }

    #[test]
    fn rotation_from_quat_is_orthonormal_for_a_non_unit_quaternion() {
        let rotation = rotation_from_quat(&short_quat());
        let rrt = mat_mul(&rotation, &transpose(&rotation));
        for (row_index, row) in rrt.iter().enumerate() {
            for (column_index, entry) in row.iter().enumerate() {
                assert!(
                    (entry - if row_index == column_index { 1.0 } else { 0.0 }).abs() < 1e-14,
                    "R R^T [{row_index}][{column_index}] = {entry}"
                );
            }
        }
    }

    #[test]
    fn rotation_angle_reads_zero_for_a_non_orthonormal_matrix_against_itself() {
        let rotation = mat_from_quat(&short_quat());
        let same = mat_mul(&rotation, &transpose(&rotation));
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
