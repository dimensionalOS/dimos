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

//! Rotations as MuJoCo's engine computes them (mju_mulQuat, mju_quat2Mat, ...), so a pose posed here is the one MujocoView posed, and as scipy's Rotation turns a quaternion into a matrix.

pub type Vec3 = [f64; 3];
/// w, x, y, z.
pub type Quat = [f64; 4];
/// Row major.
pub type Mat3 = [f64; 9];

/// MuJoCo's mjMINVAL.
const MIN_VAL: f64 = 1e-15;

pub const IDENTITY_QUAT: Quat = [1.0, 0.0, 0.0, 0.0];

pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// mju_mulQuat.
pub fn mul_quat(a: Quat, b: Quat) -> Quat {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

/// mju_normalize4: a quaternion too short to scale becomes the identity, one within MIN_VAL of unit is kept.
pub fn normalize4(q: Quat) -> Quat {
    let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if norm < MIN_VAL {
        IDENTITY_QUAT
    } else if (norm - 1.0).abs() > MIN_VAL {
        q.map(|x| x / norm)
    } else {
        q
    }
}

/// mju_quat2Mat.
pub fn quat2mat(q: Quat) -> Mat3 {
    if q == IDENTITY_QUAT {
        return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    }
    let (q00, q01, q02, q03) = (q[0] * q[0], q[0] * q[1], q[0] * q[2], q[0] * q[3]);
    let (q11, q12, q13) = (q[1] * q[1], q[1] * q[2], q[1] * q[3]);
    let (q22, q23, q33) = (q[2] * q[2], q[2] * q[3], q[3] * q[3]);
    [
        q00 + q11 - q22 - q33,
        2.0 * (q12 - q03),
        2.0 * (q13 + q02),
        2.0 * (q12 + q03),
        q00 - q11 + q22 - q33,
        2.0 * (q23 - q01),
        2.0 * (q13 - q02),
        2.0 * (q23 + q01),
        q00 - q11 - q22 + q33,
    ]
}

/// mju_mat2Quat: from the largest of the four components.
pub fn mat2quat(m: &Mat3) -> Quat {
    let q = if m[0] + m[4] + m[8] > 0.0 {
        let w = 0.5 * (1.0 + m[0] + m[4] + m[8]).sqrt();
        [
            w,
            0.25 * (m[7] - m[5]) / w,
            0.25 * (m[2] - m[6]) / w,
            0.25 * (m[3] - m[1]) / w,
        ]
    } else if m[0] > m[4] && m[0] > m[8] {
        let x = 0.5 * (1.0 + m[0] - m[4] - m[8]).sqrt();
        [
            0.25 * (m[7] - m[5]) / x,
            x,
            0.25 * (m[1] + m[3]) / x,
            0.25 * (m[2] + m[6]) / x,
        ]
    } else if m[4] > m[8] {
        let y = 0.5 * (1.0 - m[0] + m[4] - m[8]).sqrt();
        [
            0.25 * (m[2] - m[6]) / y,
            0.25 * (m[1] + m[3]) / y,
            y,
            0.25 * (m[5] + m[7]) / y,
        ]
    } else {
        let z = 0.5 * (1.0 - m[0] - m[4] + m[8]).sqrt();
        [
            0.25 * (m[3] - m[1]) / z,
            0.25 * (m[2] + m[6]) / z,
            0.25 * (m[5] + m[7]) / z,
            z,
        ]
    };
    normalize4(q)
}

/// mju_rotVecQuat.
pub fn rot_vec_quat(v: Vec3, q: Quat) -> Vec3 {
    if v == [0.0; 3] {
        return [0.0; 3];
    }
    if q == IDENTITY_QUAT {
        return v;
    }
    let t = [
        q[0] * v[0] + q[2] * v[2] - q[3] * v[1],
        q[0] * v[1] + q[3] * v[0] - q[1] * v[2],
        q[0] * v[2] + q[1] * v[1] - q[2] * v[0],
    ];
    [
        v[0] + 2.0 * (q[2] * t[2] - q[3] * t[1]),
        v[1] + 2.0 * (q[3] * t[0] - q[1] * t[2]),
        v[2] + 2.0 * (q[1] * t[1] - q[2] * t[0]),
    ]
}

/// mju_axisAngle2Quat.
pub fn axis_angle2quat(axis: Vec3, angle: f64) -> Quat {
    if angle == 0.0 {
        return IDENTITY_QUAT;
    }
    let s = (angle * 0.5).sin();
    [(angle * 0.5).cos(), axis[0] * s, axis[1] * s, axis[2] * s]
}

/// mju_mulMatVec3.
pub fn mul_mat_vec(m: &Mat3, v: Vec3) -> Vec3 {
    [
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
        m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
        m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
    ]
}

/// mju_mulMatTVec3: the transpose of `m` times `v`.
pub fn mul_mat_t_vec(m: &Mat3, v: Vec3) -> Vec3 {
    [
        m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
        m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
        m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
    ]
}

/// The conjugate: a unit quaternion's inverse.
pub fn conjugate(q: Quat) -> Quat {
    [q[0], -q[1], -q[2], -q[3]]
}

/// scipy's Rotation.from_quat(wxyz, scalar_first=True).as_matrix(): normalized, then its own formula.
pub fn scipy_matrix(q: Quat) -> Mat3 {
    let norm = (q[1] * q[1] + q[2] * q[2] + q[3] * q[3] + q[0] * q[0]).sqrt();
    let (w, x, y, z) = (q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm);
    let (x2, y2, z2, w2) = (x * x, y * y, z * z, w * w);
    let (xy, zw, xz, yw, yz, xw) = (x * y, z * w, x * z, y * w, y * z, x * w);
    [
        x2 - y2 - z2 + w2,
        2.0 * (xy - zw),
        2.0 * (xz + yw),
        2.0 * (xy + zw),
        -x2 + y2 - z2 + w2,
        2.0 * (yz - xw),
        2.0 * (xz - yw),
        2.0 * (yz + xw),
        -x2 - y2 + z2 + w2,
    ]
}
