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

//! The G1 29-DoF's joints in motor order, and rt/lowstate as dimos JointState and Imu.

use dimos_module::Output;
use tracing::warn;

use crate::wire::LowState;
use dimos_module::lcm_msgs::geometry_msgs::{Quaternion, Vector3};
use dimos_module::lcm_msgs::sensor_msgs::{Imu, JointState};
use dimos_module::lcm_msgs::std_msgs::Header;

/// Motor index -> joint name, as Unitree's G1 MJCF names the joints.
pub const JOINT_NAMES: [&str; 29] = [
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
];

pub fn motor_index(joint: &str) -> Option<usize> {
    JOINT_NAMES.iter().position(|name| *name == joint)
}

fn header(frame_id: &str) -> Header {
    Header {
        seq: 0,
        stamp: dimos_module::time::now(),
        frame_id: frame_id.into(),
    }
}

/// Position, velocity and estimated torque of the 29 joints.
pub fn joint_state(state: &LowState) -> JointState {
    let motors = &state.motor_state[..JOINT_NAMES.len()];
    JointState {
        header: header(""),
        name: JOINT_NAMES.iter().map(|name| (*name).into()).collect(),
        position: motors.iter().map(|motor| f64::from(motor.q)).collect(),
        velocity: motors.iter().map(|motor| f64::from(motor.dq)).collect(),
        effort: motors
            .iter()
            .map(|motor| f64::from(motor.tau_est))
            .collect(),
    }
}

/// The pelvis IMU in `frame_id`: orientation (Unitree sends w x y z), rad/s and m/s^2, no covariance given.
pub fn imu(state: &LowState, frame_id: &str) -> Imu {
    let imu = &state.imu_state;
    let [w, x, y, z] = imu.quaternion.map(f64::from);
    let vector = |v: [f32; 3]| Vector3 {
        x: f64::from(v[0]),
        y: f64::from(v[1]),
        z: f64::from(v[2]),
    };
    Imu {
        header: header(frame_id),
        orientation: Quaternion { x, y, z, w },
        angular_velocity: vector(imu.gyroscope),
        linear_acceleration: vector(imu.accelerometer),
        ..Imu::default()
    }
}

/// Where rt/lowstate goes: the joint_state and pelvis_imu outputs.
#[derive(Clone)]
pub struct StateOutputs {
    pub joint_state: Output<JointState>,
    pub pelvis_imu: Output<Imu>,
    pub imu_frame_id: String,
}

impl StateOutputs {
    pub async fn publish(&self, low_state: &LowState) {
        let results = [
            self.joint_state.publish(&joint_state(low_state)).await,
            self.pelvis_imu
                .publish(&imu(low_state, &self.imu_frame_id))
                .await,
        ];
        for error in results.into_iter().filter_map(Result::err) {
            warn!(%error, "cannot publish the G1's state");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unitree_reference_state_as_dimos_messages() {
        let bytes = crate::wire::tests::unhex(include_str!("../tests/fixtures/lowstate.hex"));
        let (state, _) =
            rustdds::cdr_encoding::from_bytes::<LowState, byteorder::LittleEndian>(&bytes[4..])
                .unwrap();
        let joints = joint_state(&state);
        assert_eq!(joints.name.len(), 29);
        assert_eq!(joints.name[3], "left_knee_joint");
        assert_eq!(joints.position[3], f64::from(0.2_f32 * 3.0));
        let imu = imu(&state, "pelvis");
        assert_eq!(imu.header.frame_id, "pelvis");
        assert_eq!(imu.orientation.w, f64::from(0.9_f32));
        assert_eq!(imu.orientation.x, f64::from(0.1_f32));
        assert_eq!(imu.linear_acceleration.z, f64::from(9.8_f32));
    }

    #[test]
    fn motor_order_is_unitrees() {
        assert_eq!(motor_index("waist_yaw_joint"), Some(12));
        assert_eq!(motor_index("left_shoulder_pitch_joint"), Some(15));
        assert_eq!(motor_index("right_wrist_yaw_joint"), Some(28));
        assert_eq!(motor_index("head_joint"), None);
    }
}
