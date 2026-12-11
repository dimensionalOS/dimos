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

//! XArmConfig's fields (dimos/robot/xarm/module.py), as the launch line carries them.

use std::time::Duration;

use dimos_module::native_config;

use crate::arm::Timeouts;
use crate::estimate::TfJoint;

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// The arm's controller, e.g. "192.168.1.185".
    pub ip: String,
    #[validate(range(exclusive_min = 0.0))]
    pub connect_timeout_s: f64,
    /// How long to wait for the controller to answer a request.
    #[validate(range(exclusive_min = 0.0))]
    pub reply_timeout_s: f64,
    /// How long to wait for the motors to turn on.
    #[validate(range(exclusive_min = 0.0))]
    pub enable_timeout_s: f64,
    /// How often the joints are read and joint_state goes out.
    #[validate(range(exclusive_min = 0.0))]
    pub read_hz: f64,
    /// How often the gripper is read (at most read_hz).
    #[validate(range(exclusive_min = 0.0))]
    pub gripper_read_hz: f64,
    /// Joint targets are refused once this many readings in a row are missed.
    #[validate(range(min = 1))]
    pub stale_after_readings: u32,
    /// The arm joints' names on the graph, base to tip: the USD's moving joints besides the gripper's.
    pub arm_joints: Vec<String>,
    /// The gripper joint's name on the graph: the moving joint the gripper's other joints follow.
    pub gripper_joint: String,
    /// Steer by the joint angles on tf (another module's estimate) instead of the encoders.
    pub joints_from_tf: bool,
    /// Each arm joint's tf edge and placement, in the arm's order, to read where the joints are back from tf.
    pub tf_joints: Vec<TfJoint>,
    /// The gripper joint's angle when closed (rad), from the USD's joint limit.
    #[validate(range(exclusive_min = 0.0))]
    pub gripper_closed_rad: f64,
    /// How far a joint target may be from where the joint is, in seconds at max_joint_speed.
    #[validate(range(exclusive_min = 0.0))]
    pub jump_limit_s: f64,
    /// The arm joints' top speed (rad/s).
    #[validate(range(exclusive_min = 0.0))]
    pub max_joint_speed: f64,
    /// How long the arm keeps a joint speed without a newer one before it stops by itself.
    #[validate(range(exclusive_min = 0.0))]
    pub velocity_hold_s: f64,
}

impl Config {
    pub fn timeouts(&self) -> Timeouts {
        Timeouts {
            connect: Duration::from_secs_f64(self.connect_timeout_s),
            reply: Duration::from_secs_f64(self.reply_timeout_s),
            enable: Duration::from_secs_f64(self.enable_timeout_s),
        }
    }

    /// How old a reading (or a joint's newest tf edge) may be before it goes stale.
    pub fn stale_after_s(&self) -> f64 {
        f64::from(self.stale_after_readings) / self.read_hz
    }
}
