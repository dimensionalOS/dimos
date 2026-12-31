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

//! Body and camera pose math, ported from `sim2/sensors/camera/renderers/usdcam.py`'s `transform`/`_view`.

/// A 4x4 homogeneous transform, row-major (`m[row][col]`), as numpy's `.tolist()` gives one.
pub type Mat4 = [[f64; 4]; 4];

/// Where a camera's USD Camera prim rides: a moving body's index, or `None` for the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mount {
    pub body: Option<usize>,
    pub offset: Mat4,
}

/// The rotation matrix of a unit quaternion (x, y, z, w), as `scipy.spatial.transform.Rotation.from_quat` builds one.
pub fn quaternion_to_matrix(q: [f64; 4]) -> [[f64; 3]; 3] {
    let [x, y, z, w] = q;
    let (xx, yy, zz) = (x * x, y * y, z * z);
    let (xy, xz, yz) = (x * y, x * z, y * z);
    let (wx, wy, wz) = (w * x, w * y, w * z);
    [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]
}

/// The homogeneous transform rotating by `rotation`, then moving by `translation` (usdcam.py's `transform`).
pub fn homogeneous(rotation: [[f64; 3]; 3], translation: [f64; 3]) -> Mat4 {
    let mut m = [[0.0; 4]; 4];
    for row in 0..3 {
        m[row][..3].copy_from_slice(&rotation[row]);
        m[row][3] = translation[row];
    }
    m[3] = [0.0, 0.0, 0.0, 1.0];
    m
}

/// A body's world pose from its WorldState row: position (x, y, z) then orientation (qx, qy, qz, qw).
pub fn body_pose(position: [f64; 3], orientation_xyzw: [f64; 4]) -> Mat4 {
    homogeneous(quaternion_to_matrix(orientation_xyzw), position)
}

pub fn matmul4(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut out = [[0.0; 4]; 4];
    for (row, out_row) in out.iter_mut().enumerate() {
        for (col, cell) in out_row.iter_mut().enumerate() {
            *cell = (0..4).map(|k| a[row][k] * b[k][col]).sum();
        }
    }
    out
}

/// A camera's world-from-USD-Camera-prim pose: `mount.offset` for the world, else its carrying body's pose times it.
pub fn view_pose(mount: &Mount, body_poses: &[Mat4]) -> Option<Mat4> {
    match mount.body {
        None => Some(mount.offset),
        Some(body) => body_poses
            .get(body)
            .map(|pose| matmul4(pose, &mount.offset)),
    }
}

/// usdcam's eye position and optical-axes columns from a camera's world pose: rotation times diag(1, -1, -1) (usdcam.py's USD_FROM_OPTICAL).
pub fn eye_and_optical_axes(view: &Mat4) -> ([f32; 3], [[f32; 3]; 3]) {
    let eye = [view[0][3] as f32, view[1][3] as f32, view[2][3] as f32];
    let signs = [1.0, -1.0, -1.0];
    let mut columns = [[0.0f32; 3]; 3];
    for (col, sign) in signs.iter().enumerate() {
        for row in 0..3 {
            columns[col][row] = (view[row][col] * sign) as f32;
        }
    }
    (eye, columns)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identity_quaternion_gives_identity_rotation() {
        let r = quaternion_to_matrix([0.0, 0.0, 0.0, 1.0]);
        assert_eq!(r, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    }

    #[test]
    fn a_90_degree_yaw_rotates_x_onto_y() {
        // A quaternion for +90 deg about z: (0, 0, sin(45deg), cos(45deg)).
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let r = quaternion_to_matrix([0.0, 0.0, h, h]);
        let rotated = [
            r[0][0] * 1.0 + r[0][1] * 0.0 + r[0][2] * 0.0,
            r[1][0] * 1.0 + r[1][1] * 0.0 + r[1][2] * 0.0,
            r[2][0] * 1.0 + r[2][1] * 0.0 + r[2][2] * 0.0,
        ];
        assert!((rotated[0] - 0.0).abs() < 1e-9);
        assert!((rotated[1] - 1.0).abs() < 1e-9);
        assert!((rotated[2] - 0.0).abs() < 1e-9);
    }

    #[test]
    fn world_mounted_camera_ignores_body_poses() {
        let mount = Mount {
            body: None,
            offset: homogeneous(
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                [1.0, 2.0, 3.0],
            ),
        };
        let view = view_pose(&mount, &[]).unwrap();
        assert_eq!(view, mount.offset);
    }

    #[test]
    fn body_mounted_camera_composes_the_bodys_pose_with_its_offset() {
        let body = body_pose([5.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]);
        let mount = Mount {
            body: Some(0),
            offset: homogeneous(
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                [0.0, 0.0, 1.0],
            ),
        };
        let view = view_pose(&mount, &[body]).unwrap();
        // The body sits at x=5 with identity rotation, offset 1m up: the camera is at (5, 0, 1).
        assert_eq!([view[0][3], view[1][3], view[2][3]], [5.0, 0.0, 1.0]);
    }

    #[test]
    fn an_unknown_body_has_no_view() {
        let mount = Mount {
            body: Some(3),
            offset: homogeneous(
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                [0.0, 0.0, 0.0],
            ),
        };
        assert!(view_pose(&mount, &[]).is_none());
    }

    #[test]
    fn eye_and_optical_axes_flip_y_and_z_for_the_ros_optical_frame() {
        let view = homogeneous(
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            [1.0, 2.0, 3.0],
        );
        let (eye, axes) = eye_and_optical_axes(&view);
        assert_eq!(eye, [1.0, 2.0, 3.0]);
        // x stays, y and z (columns 1 and 2) flip sign.
        assert_eq!(axes, [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]);
    }
}
