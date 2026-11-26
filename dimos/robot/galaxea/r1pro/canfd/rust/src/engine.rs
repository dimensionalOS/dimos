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

//! The send side without any IO: r1-canfd's commanders and joint trackers, fed by received frames and dimos
//! commands, stepped by the module's vendor-rate loops into a [`FrameSink`]. The module decides whether the frames
//! reach the bus (`transmit`) or only the frame log (shadow).

use lcm_msgs::geometry_msgs::Twist as TwistMsg;
use lcm_msgs::sensor_msgs::JointState;
use r1_canfd::arm::Side;
use r1_canfd::commander::{ChassisAuthority, Commanders, FrameSink};
use r1_canfd::decode::Decoded;
use r1_canfd::frame::Frame;
use r1_canfd::joint_tracker::{ArmTracker, TorsoTracker, TrackerSettings};
use r1_canfd::odometry::Pose2d;
use r1_canfd::swerve::Twist;

/// The opening r1_gripper_controller takes is in mm (0 closed .. 100 open); dimos sends metres (connection.py's
/// `_GRIPPER_MM_PER_M`).
const MM_PER_M: f64 = 1000.0;

/// One command input, by the CAN frame it ends up on (PROTOCOL.md).
pub enum Command {
    /// 0x031: linear.x / linear.y (m/s) and angular.z (rad/s) through chassis_control_node's loop.
    Chassis(TwistMsg),
    /// 0x041 through jt's torso tracker: position = the 4 torso targets.
    Torso(JointState),
    /// 0x050 / 0x060 through jt's arm tracker: position = the 7 arm targets.
    Arm(Side, JointState),
    /// 0x051 / 0x061 through r1_gripper_controller: jaw opening in m.
    Gripper(Side, f64),
}

impl Command {
    pub fn kind(&self) -> &'static str {
        match self {
            Command::Chassis(_) => "cmd_vel",
            Command::Torso(_) => "torso_command",
            Command::Arm(Side::Left, _) => "left_arm_command",
            Command::Arm(Side::Right, _) => "right_arm_command",
            Command::Gripper(Side::Left, _) => "left_gripper_command",
            Command::Gripper(Side::Right, _) => "right_gripper_command",
        }
    }
}

/// Wheel odometry after one 0x030 frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelOdometry {
    pub timestamp_ns: u64,
    pub pose: Pose2d,
    pub twist: Twist,
}

pub struct Engine {
    pub commanders: Commanders,
    pub left_arm: ArmTracker,
    pub right_arm: ArmTracker,
    pub torso: TorsoTracker,
}

impl Engine {
    pub fn new(
        authority: ChassisAuthority,
        run_gripper_startup: bool,
        trackers: TrackerSettings,
    ) -> Engine {
        Engine {
            commanders: Commanders::new(authority, run_gripper_startup),
            left_arm: ArmTracker::new(Side::Left, &trackers),
            right_arm: ArmTracker::new(Side::Right, &trackers),
            torso: TorsoTracker::new(&trackers),
        }
    }

    /// Route one received frame; returns the wheel odometry when it was a 0x030.
    pub fn on_frame(&mut self, frame: &Frame) -> Option<WheelOdometry> {
        match self.commanders.on_frame(frame) {
            Decoded::MotorStatus(_) => {
                let odometry = &self.commanders.chassis.odometry;
                Some(WheelOdometry {
                    timestamp_ns: frame.timestamp_ns,
                    pose: odometry.pose,
                    twist: odometry.twist,
                })
            }
            Decoded::ArmFeedback(feedback) => {
                let arm = if feedback.side == Side::Left {
                    &mut self.left_arm
                } else {
                    &mut self.right_arm
                };
                arm.on_arm_feedback(&feedback);
                None
            }
            Decoded::TorsoFeedback(feedback) => {
                self.torso.on_torso_feedback(&feedback);
                None
            }
            _ => None,
        }
    }

    /// Apply one dimos command; `Err` says why it was dropped (logged by the caller).
    pub fn command(&mut self, command: Command) -> Result<(), String> {
        match command {
            Command::Chassis(msg) => {
                self.commanders.chassis.set_twist(Twist {
                    vx_m_s: msg.linear.x,
                    vy_m_s: msg.linear.y,
                    wz_rad_s: msg.angular.z,
                });
                Ok(())
            }
            Command::Gripper(Side::Left, opening_m) => {
                self.commanders.left_gripper.set(opening_m * MM_PER_M);
                Ok(())
            }
            Command::Gripper(Side::Right, opening_m) => {
                self.commanders.right_gripper.set(opening_m * MM_PER_M);
                Ok(())
            }
            Command::Arm(side, msg) => {
                let arm = if side == Side::Left {
                    &mut self.left_arm
                } else {
                    &mut self.right_arm
                };
                arm.on_target(&msg.position, &msg.velocity)
                    .map_err(|error| error.to_string())
            }
            Command::Torso(msg) => self
                .torso
                .on_target(&msg.position, &msg.velocity)
                .map_err(|error| error.to_string()),
        }
    }

    /// r1_gripper_controller's 2 ms pass, both sides.
    pub fn tick_grippers(&mut self, sink: &mut impl FrameSink) {
        self.commanders.tick_grippers(sink);
    }

    /// chassis_control_node's 20 ms pass.
    pub fn tick_chassis(&mut self, sink: &mut impl FrameSink) {
        self.commanders.tick_chassis(sink);
    }

    /// HDAS's 0.5 s fan pass, given thermal_zone0 in millidegrees C.
    pub fn tick_fan(&mut self, millicelsius: i64, sink: &mut impl FrameSink) {
        sink.push(self.commanders.fan.tick(millicelsius));
    }

    /// jt's 5 ms target loop: re-apply each arm's target and hand both arms the torso planner's position.
    pub fn tick_arm_targets(&mut self) {
        let torso = self.torso.position();
        self.left_arm.apply_target(torso);
        self.right_arm.apply_target(torso);
    }

    /// jt's 4 ms arm planner pass, both sides (a side sends nothing until its first target).
    pub fn tick_arms(&mut self, sink: &mut impl FrameSink) {
        for arm in [&mut self.left_arm, &mut self.right_arm] {
            if let Some(frame) = arm.tick() {
                sink.push(frame);
            }
        }
    }

    /// jt's 5 ms torso planner pass (sends only while moving).
    pub fn tick_torso(&mut self, sink: &mut impl FrameSink) {
        if let Some(frame) = self.torso.tick() {
            sink.push(frame);
        }
    }
}
