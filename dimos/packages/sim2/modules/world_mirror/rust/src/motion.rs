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

//! How a body moves, as the world's BodyState says, and how a frame fixed on it moves.

use dimos_module::nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion, Vector3};

use crate::lcm_msgs::world_msgs::BodyState;

/// A body's pose and its motion at its origin, world axes; the acceleration without gravity.
#[derive(Debug, Clone, PartialEq)]
pub struct Motion {
    pub pose: Isometry3<f64>,
    pub velocity: Vector3<f64>,
    pub angular_velocity: Vector3<f64>,
    pub acceleration: Vector3<f64>,
    pub angular_acceleration: Vector3<f64>,
}

impl Motion {
    /// From a BodyState's pose (x, y, z, qx, qy, qz, qw), velocity and acceleration (linear then angular).
    pub fn new(pose: [f64; 7], velocity: [f64; 6], acceleration: [f64; 6]) -> Self {
        let [x, y, z, qx, qy, qz, qw] = pose;
        let [vx, vy, vz, wx, wy, wz] = velocity;
        let [ax, ay, az, bx, by, bz] = acceleration;
        Self {
            pose: Isometry3::from_parts(
                Translation3::new(x, y, z),
                UnitQuaternion::from_quaternion(Quaternion::new(qw, qx, qy, qz)),
            ),
            velocity: Vector3::new(vx, vy, vz),
            angular_velocity: Vector3::new(wx, wy, wz),
            acceleration: Vector3::new(ax, ay, az),
            angular_acceleration: Vector3::new(bx, by, bz),
        }
    }

    pub fn of(state: &BodyState) -> Self {
        Self::new(state.pose, state.velocity, state.acceleration)
    }

    /// The motion of a frame fixed at `on_body` (its pose in the body's frame): the same turn, and its origin carried round by it.
    pub fn fixed_at(&self, on_body: &Isometry3<f64>) -> Self {
        let lever = self.pose.rotation * on_body.translation.vector;
        let spin = self.angular_velocity;
        Self {
            pose: self.pose * on_body,
            velocity: self.velocity + spin.cross(&lever),
            angular_velocity: spin,
            // Tangential and centripetal acceleration on top of the origin's.
            acceleration: self.acceleration
                + self.angular_acceleration.cross(&lever)
                + spin.cross(&spin.cross(&lever)),
            angular_acceleration: self.angular_acceleration,
        }
    }

    /// What an IMU whose frame moves so reads in `gravity` (world axes): gyro and accelerometer in its own axes, and its orientation.
    pub fn imu_reading(&self, gravity: &Vector3<f64>) -> ImuReading {
        let to_sensor = self.pose.rotation.inverse();
        ImuReading {
            angular_velocity: to_sensor * self.angular_velocity,
            // At rest it reads gravity's reaction, as an accelerometer does.
            linear_acceleration: to_sensor * (self.acceleration - gravity),
            orientation: self.pose.rotation,
        }
    }
}

/// An IMU's reading: its gyro and accelerometer in its own axes, and its orientation in the world.
#[derive(Debug, Clone, PartialEq)]
pub struct ImuReading {
    pub angular_velocity: Vector3<f64>,
    pub linear_acceleration: Vector3<f64>,
    pub orientation: UnitQuaternion<f64>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn close(a: &Vector3<f64>, b: [f64; 3]) -> bool {
        (a - Vector3::from(b)).norm() < 1e-12
    }

    #[test]
    fn a_frame_on_a_spinning_body_is_carried_round_and_pulled_in() {
        // Turned a quarter about z and spinning at 2 rad/s about z, speeding up at 1 rad/s².
        let turn = UnitQuaternion::from_euler_angles(0.0, 0.0, FRAC_PI_2);
        let q = turn.quaternion();
        let body = Motion::new(
            [1.0, 0.0, 0.0, q.i, q.j, q.k, q.w],
            [0.0, 0.0, 0.0, 0.0, 0.0, 2.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        );
        // 0.5 m along the body's x, which the turn points along the world's y.
        let at = body.fixed_at(&Isometry3::translation(0.5, 0.0, 0.0));
        assert!(close(&at.pose.translation.vector, [1.0, 0.5, 0.0]));
        assert!(close(&at.velocity, [-1.0, 0.0, 0.0]));
        assert!(close(&at.acceleration, [-0.5, -2.0, 0.0]));
        assert_eq!(at.angular_velocity, body.angular_velocity);
        // Turned a quarter about z, the frame's x is the world's y: the centripetal pull (-y) reads along its -x.
        let reading = at.imu_reading(&Vector3::new(0.0, 0.0, -9.81));
        assert!(close(&reading.linear_acceleration, [-2.0, 0.5, 9.81]));
        assert!(close(&reading.angular_velocity, [0.0, 0.0, 2.0]));
    }
}
