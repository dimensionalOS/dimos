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

//! Clouds and IMU readings as the Python sensors encode them (PointCloud2.from_numpy, Imu), stamped with world time.

use dimos_module::lcm_msgs::geometry_msgs::{Quaternion, Vector3};
use dimos_module::lcm_msgs::sensor_msgs::{Imu, PointCloud2, PointField};
use dimos_module::lcm_msgs::std_msgs::{Header, Time};

use crate::math::{Quat, Vec3};

/// Timestamped.ros_timestamp: whole seconds, and the rest truncated to nanoseconds.
pub fn header(frame_id: &str, seconds: f64) -> Header {
    let sec = seconds.trunc();
    Header {
        seq: 0,
        stamp: Time {
            sec: sec as i32,
            nsec: ((seconds - sec) * 1e9) as i32,
        },
        frame_id: frame_id.to_string(),
    }
}

/// x, y, z and a zero intensity per point (float32), then each extra u32 field: PointCloud2.lcm_encode's layout.
pub fn cloud(frame_id: &str, seconds: f64, points: &[[f32; 3]], extra_u32: &[&str]) -> PointCloud2 {
    let field = |name: &str, offset: usize, datatype: i32| PointField {
        name: name.into(),
        offset: offset as i32,
        datatype: datatype as u8,
        count: 1,
    };
    // Every field is 4 bytes: float32 x, y, z and intensity, then the u32 extras.
    const FIELD: usize = size_of::<f32>();
    let base = ["x", "y", "z", "intensity"];
    let mut fields: Vec<PointField> = base
        .iter()
        .enumerate()
        .map(|(i, name)| field(name, FIELD * i, PointField::FLOAT32 as i32))
        .collect();
    // An empty cloud carries only the base fields, as Python's does.
    if !points.is_empty() {
        fields.extend(
            extra_u32
                .iter()
                .enumerate()
                .map(|(i, name)| field(name, FIELD * (base.len() + i), PointField::UINT32 as i32)),
        );
    }
    let step = FIELD * fields.len();
    let mut data = Vec::with_capacity(step * points.len());
    for point in points {
        for x in point {
            data.extend_from_slice(&x.to_le_bytes());
        }
        // Zero intensity, then zero for each extra field (a cast lands all at once).
        data.resize(data.len() + step - size_of::<[f32; 3]>(), 0);
    }
    let width = points.len() as i32;
    PointCloud2 {
        header: header(frame_id, seconds),
        height: i32::from(!points.is_empty()),
        width,
        fields,
        is_bigendian: false,
        point_step: step as i32,
        row_step: step as i32 * width,
        data,
        is_dense: true,
    }
}

/// An IMU reading: angular velocity and specific force in the sensor's axes, its orientation (w, x, y, z).
pub fn imu(
    frame_id: &str,
    seconds: f64,
    gyro: Vec3,
    accelerometer: Vec3,
    orientation: Quat,
) -> Imu {
    let vector = |v: Vec3| Vector3 {
        x: v[0],
        y: v[1],
        z: v[2],
    };
    Imu {
        header: header(frame_id, seconds),
        orientation: Quaternion {
            x: orientation[1],
            y: orientation[2],
            z: orientation[3],
            w: orientation[0],
        },
        angular_velocity: vector(gyro),
        linear_acceleration: vector(accelerometer),
        ..Default::default()
    }
}
