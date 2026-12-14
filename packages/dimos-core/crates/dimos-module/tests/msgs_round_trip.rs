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

//! Round-trip encode/decode tests for generated LCM types.

dimos_module::messages!(
    dir = "../../../dimos/messages",
    geometry_msgs::PoseWithCovariance,
    sensor_msgs::Imu,
    std_msgs::Header
);

use crate::lcm_msgs::geometry_msgs::{Point, Pose, PoseWithCovariance, Quaternion, Vector3};
use crate::lcm_msgs::sensor_msgs::Imu;
use crate::lcm_msgs::std_msgs::Header;

#[test]
fn vector3_round_trip() {
    let original = Vector3 {
        x: 1.5,
        y: -2.0,
        z: 3.25,
    };
    let encoded = original.encode();
    let decoded = Vector3::decode(&encoded).unwrap();
    assert_eq!(original, decoded);
}

#[test]
fn pose_round_trip() {
    let original = Pose {
        position: Point {
            x: 1.0,
            y: 2.0,
            z: 3.0,
        },
        orientation: Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        },
    };
    let encoded = original.encode();
    let decoded = Pose::decode(&encoded).unwrap();
    assert_eq!(original, decoded);
}

#[test]
fn header_with_string_round_trip() {
    let original = Header {
        seq: 42,
        stamp: crate::lcm_msgs::std_msgs::Time {
            sec: 1234,
            nsec: 5678,
        },
        frame_id: "base_link".to_string(),
    };
    let encoded = original.encode();
    let decoded = Header::decode(&encoded).unwrap();
    assert_eq!(original, decoded);
}

#[test]
fn imu_with_fixed_arrays_round_trip() {
    let mut original = Imu {
        linear_acceleration: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 9.81,
        },
        orientation: Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        },
        ..Default::default()
    };
    original.orientation_covariance[0] = 0.01;
    original.orientation_covariance[4] = 0.01;
    original.orientation_covariance[8] = 0.01;
    let encoded = original.encode();
    let decoded = Imu::decode(&encoded).unwrap();
    assert_eq!(original, decoded);
}

#[test]
fn pose_with_covariance_manual_default_round_trip() {
    let mut original = PoseWithCovariance {
        pose: Pose {
            position: Point {
                x: 10.0,
                y: 20.0,
                z: 30.0,
            },
            orientation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.707,
                w: 0.707,
            },
        },
        ..Default::default()
    };
    original.covariance[0] = 1.0;
    original.covariance[35] = 1.0;
    let encoded = original.encode();
    let decoded = PoseWithCovariance::decode(&encoded).unwrap();
    assert_eq!(original, decoded);
}

#[test]
fn default_values_round_trip() {
    // Ensure default-constructed types survive round-trip
    let original = Vector3::default();
    let decoded = Vector3::decode(&original.encode()).unwrap();
    assert_eq!(original, decoded);
}

#[test]
fn hash_mismatch_returns_error() {
    let encoded = Vector3 {
        x: 1.0,
        y: 2.0,
        z: 3.0,
    }
    .encode();
    // Try to decode as Pose (different hash) — should fail
    let result = Pose::decode(&encoded);
    assert!(result.is_err());
}

#[test]
fn types_dimos_module_takes_are_shared_not_copied() {
    // Header is one of dimos-module's own types, so messages! re-exports it.
    let header: dimos_module::lcm_msgs::std_msgs::Header = Header::default();
    let original = PoseWithCovariance::default();
    assert_eq!(header, Header::default());
    assert_eq!(
        PoseWithCovariance::decode(&original.encode()).unwrap(),
        original
    );
}
