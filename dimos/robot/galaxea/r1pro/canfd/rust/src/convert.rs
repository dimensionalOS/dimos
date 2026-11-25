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

//! One decoded CAN frame -> at most one dimos message, stamped with the frame's kernel receive time.
//!
//! Units: IMU orientation from the vendor's roll/pitch/yaw degrees (ZYX), gyro deg/s -> rad/s (deg/s is inferred,
//! the vendor copies it raw), accel g -> m/s^2. Joints in rad, rad/s, Nm; grippers as the jaw opening in metres,
//! the r1pro connection's convention. Wheel speeds stay in the vendor's m/s at the contact patch (UNVERIFIED, the
//! only capture was parked), not rad/s.

use lcm_msgs::diagnostic_msgs::{DiagnosticArray, DiagnosticStatus, KeyValue};
use lcm_msgs::geometry_msgs::{Quaternion, Vector3};
use lcm_msgs::sensor_msgs::{BatteryState, Imu, JointState};
use lcm_msgs::std_msgs::{Bool, Header, Time};
use r1_canfd::arm::{ArmFeedback, GripperFeedback, MotorTemperatures};
use r1_canfd::chassis::MotorStatus;
use r1_canfd::imu::ImuLocation;
use r1_canfd::power::Bms;
use r1_canfd::status::{ArmStatus, Board, ErrorReport, ErrorSource, MotorError, Version};
use r1_canfd::torso::TorsoFeedback;
use r1_canfd::{decode, Decoded, Frame};

/// Torso joints in CAN order, as dimos/robot/galaxea/r1pro/joints.py names them.
pub const TORSO_JOINTS: [&str; 4] = [
    "torso_joint1",
    "torso_joint2",
    "torso_joint3",
    "torso_joint4",
];
pub const LEFT_ARM_JOINTS: [&str; 7] = [
    "left_arm_joint1",
    "left_arm_joint2",
    "left_arm_joint3",
    "left_arm_joint4",
    "left_arm_joint5",
    "left_arm_joint6",
    "left_arm_joint7",
];
pub const RIGHT_ARM_JOINTS: [&str; 7] = [
    "right_arm_joint1",
    "right_arm_joint2",
    "right_arm_joint3",
    "right_arm_joint4",
    "right_arm_joint5",
    "right_arm_joint6",
    "right_arm_joint7",
];
/// joints.py GRIPPER_JOINTS.
pub const GRIPPER_JOINTS: [&str; 2] = ["left_gripper", "right_gripper"];
/// URDF steer joints for the vendor's fl, fr, r order (joint1 at +y front, joint2 at -y front, joint3 at the rear).
pub const STEER_JOINTS: [&str; 3] = [
    "steer_motor_joint1",
    "steer_motor_joint2",
    "steer_motor_joint3",
];
pub const WHEEL_JOINTS: [&str; 3] = [
    "wheel_motor_joint1",
    "wheel_motor_joint2",
    "wheel_motor_joint3",
];

const MM_PER_M: f64 = 1000.0;

/// Names and frames the messages carry; everything else comes from the frame.
#[derive(Clone, Debug)]
pub struct Naming {
    /// frame_id of joint_state, wheel_state, battery and diagnostics.
    pub frame_id: String,
    pub chassis_imu_frame_id: String,
    pub torso_imu_frame_id: String,
    /// Prepended to every joint name ("r1pro/" gives the coordinator names the r1pro connection publishes).
    pub joint_name_prefix: String,
    /// Full-pack capacity in the BMS's own units, the denominator of `percentage`.
    pub battery_full_capacity: f64,
    /// Interface name, used as the diagnostics hardware_id.
    pub interface: String,
}

#[derive(Clone, Debug)]
pub enum Message {
    ChassisImu(Imu),
    TorsoImu(Imu),
    Battery(BatteryState),
    JointState(JointState),
    WheelState(JointState),
    Estop(Bool),
    Diagnostics(DiagnosticArray),
}

/// The messages one frame yields, usually one. Empty for frames that feed no output: observed commands, the RC
/// remote, wrist F/T, hands and unknown IDs. 0x033 chassis errors give both an estop and a diagnostics message.
pub fn convert(naming: &Naming, frame: &Frame) -> Vec<Message> {
    let header = |frame_id: &str| header(frame_id, frame.timestamp_ns);
    let diagnostics = |status: DiagnosticStatus| {
        Message::Diagnostics(DiagnosticArray {
            header: header(&naming.frame_id),
            status: vec![status],
        })
    };
    let hardware_id = format!("{} 0x{:03X}", naming.interface, frame.id);
    let joints = header(&naming.frame_id);
    match decode(frame) {
        Decoded::Imu(imu) => vec![match imu.location {
            ImuLocation::Chassis => {
                Message::ChassisImu(imu_message(header(&naming.chassis_imu_frame_id), &imu))
            }
            ImuLocation::Torso => {
                Message::TorsoImu(imu_message(header(&naming.torso_imu_frame_id), &imu))
            }
        }],
        Decoded::Bms(bms) => vec![Message::Battery(battery_message(joints, &bms, naming))],
        Decoded::TorsoFeedback(torso) => {
            vec![Message::JointState(torso_message(joints, &torso, naming))]
        }
        Decoded::ArmFeedback(arm) => vec![Message::JointState(arm_message(joints, &arm, naming))],
        Decoded::GripperFeedback(gripper) => gripper_message(joints, &gripper, naming)
            .map(Message::JointState)
            .into_iter()
            .collect(),
        Decoded::MotorStatus(status) => {
            vec![Message::WheelState(wheel_message(joints, &status, naming))]
        }
        Decoded::EmergencyStop(_) => vec![Message::Estop(Bool { data: true })],
        Decoded::Errors(report) if report.source == ErrorSource::Chassis => vec![
            Message::Estop(Bool {
                data: report.emergency_stop(),
            }),
            diagnostics(error_status(&report, hardware_id)),
        ],
        Decoded::Errors(report) => vec![diagnostics(error_status(&report, hardware_id))],
        Decoded::ArmStatus(status) => vec![diagnostics(arm_status(&status, hardware_id))],
        Decoded::MotorTemperatures(temperatures) => {
            vec![diagnostics(temperature_status(&temperatures, hardware_id))]
        }
        Decoded::Version { board, version } => {
            vec![diagnostics(version_status(board, &version, hardware_id))]
        }
        Decoded::Malformed { id, data, needed } => vec![diagnostics(DiagnosticStatus {
            level: DiagnosticStatus::WARN,
            name: "r1pro_canfd/malformed".into(),
            message: format!(
                "0x{id:03X} carried {} bytes, its layout needs {needed}",
                data.len()
            ),
            hardware_id,
            values: vec![],
        })],
        _ => vec![],
    }
}

pub fn header(frame_id: &str, timestamp_ns: u64) -> Header {
    Header {
        seq: 0,
        stamp: Time {
            sec: (timestamp_ns / 1_000_000_000) as i32,
            nsec: (timestamp_ns % 1_000_000_000) as i32,
        },
        frame_id: frame_id.to_string(),
    }
}

fn vector([x, y, z]: [f64; 3]) -> Vector3 {
    Vector3 { x, y, z }
}

fn imu_message(header: Header, imu: &r1_canfd::imu::Imu) -> Imu {
    let [x, y, z, w] = imu.quaternion_xyzw();
    Imu {
        header,
        orientation: Quaternion { x, y, z, w },
        // All zero: covariance unknown (sensor_msgs/Imu convention).
        orientation_covariance: [0.0; 9],
        angular_velocity: vector(imu.gyro_rad_s()),
        angular_velocity_covariance: [0.0; 9],
        linear_acceleration: vector(imu.acceleration_m_s2()),
        linear_acceleration_covariance: [0.0; 9],
    }
}

fn battery_message(header: Header, bms: &Bms, naming: &Naming) -> BatteryState {
    BatteryState {
        header,
        voltage: bms.voltage_v as f32,
        temperature: f32::NAN,
        // Sign convention unproven (the capture was discharging at a few amps).
        current: bms.current_a as f32,
        // The BMS capacity unit is not Ah, so charge and capacity stay unmeasured.
        charge: f32::NAN,
        capacity: f32::NAN,
        design_capacity: f32::NAN,
        percentage: (bms.charge_percent(naming.battery_full_capacity) / 100.0) as f32,
        // No charging flag is proven anywhere in 0x021.
        power_supply_status: BatteryState::POWER_SUPPLY_STATUS_UNKNOWN as u8,
        power_supply_health: BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN as u8,
        power_supply_technology: BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN as u8,
        present: true,
        cell_voltage: vec![],
        cell_temperature: vec![],
        location: String::new(),
        serial_number: String::new(),
    }
}

fn names(prefix: &str, joints: &[&str]) -> Vec<String> {
    joints
        .iter()
        .map(|joint| format!("{prefix}{joint}"))
        .collect()
}

fn torso_message(header: Header, torso: &TorsoFeedback, naming: &Naming) -> JointState {
    JointState {
        header,
        name: names(&naming.joint_name_prefix, &TORSO_JOINTS),
        position: torso.position_rad.to_vec(),
        velocity: torso.velocity_rad_s.to_vec(),
        effort: torso.torque_nm.to_vec(),
    }
}

fn arm_message(header: Header, arm: &ArmFeedback, naming: &Naming) -> JointState {
    let joints = match arm.side {
        r1_canfd::arm::Side::Left => &LEFT_ARM_JOINTS,
        r1_canfd::arm::Side::Right => &RIGHT_ARM_JOINTS,
    };
    JointState {
        header,
        name: names(&naming.joint_name_prefix, joints),
        position: arm.position_rad.to_vec(),
        velocity: arm.velocity_rad_s.to_vec(),
        effort: arm.torque_nm.to_vec(),
    }
}

/// Position only: the opening in metres. The frame's velocity and torque are the motor's, not the jaw's. None where
/// the motor angle is outside the vendor's linkage table (the vendor logs "out of limit" and publishes 0).
fn gripper_message(
    header: Header,
    gripper: &GripperFeedback,
    naming: &Naming,
) -> Option<JointState> {
    let joint = match gripper.side {
        r1_canfd::arm::Side::Left => GRIPPER_JOINTS[0],
        r1_canfd::arm::Side::Right => GRIPPER_JOINTS[1],
    };
    Some(JointState {
        header,
        name: names(&naming.joint_name_prefix, &[joint]),
        position: vec![gripper.opening_mm? / MM_PER_M],
        velocity: vec![],
        effort: vec![],
    })
}

/// Steer joints: angle (rad) and rate (rad/s). Wheel joints: position NaN (not on the bus), velocity = the vendor's
/// contact-patch speed in m/s, UNVERIFIED and not converted to rad/s.
fn wheel_message(header: Header, status: &MotorStatus, naming: &Naming) -> JointState {
    let prefix = &naming.joint_name_prefix;
    JointState {
        header,
        name: [names(prefix, &STEER_JOINTS), names(prefix, &WHEEL_JOINTS)].concat(),
        position: [status.steer_angle_rad.to_vec(), vec![f64::NAN; 3]].concat(),
        velocity: [
            status.steer_rate_rad_s.to_vec(),
            status.wheel_speed_m_s.to_vec(),
        ]
        .concat(),
        effort: vec![],
    }
}

fn key_value(key: impl Into<String>, value: impl ToString) -> KeyValue {
    KeyValue {
        key: key.into(),
        value: value.to_string(),
    }
}

fn motor_values(motors: &[MotorError]) -> Vec<KeyValue> {
    motors
        .iter()
        .map(|motor| {
            let names = if motor.errors.is_empty() {
                String::new()
            } else {
                format!(" {}", motor.errors.join(","))
            };
            key_value(motor.motor, format!("0x{:08X}{names}", motor.code))
        })
        .collect()
}

fn level(any_error: bool) -> i8 {
    if any_error {
        DiagnosticStatus::ERROR
    } else {
        DiagnosticStatus::OK
    }
}

fn error_status(report: &ErrorReport, hardware_id: String) -> DiagnosticStatus {
    let source = match report.source {
        ErrorSource::Chassis => "chassis",
        ErrorSource::Vcu => "vcu",
        ErrorSource::Torso => "torso",
    };
    DiagnosticStatus {
        level: level(report.any_error()),
        name: format!("r1pro_canfd/{source}_errors"),
        message: if report.any_error() {
            "motor error".into()
        } else {
            "ok".into()
        },
        hardware_id,
        values: motor_values(&report.motors),
    }
}

fn arm_status(status: &ArmStatus, hardware_id: String) -> DiagnosticStatus {
    let side = status.side.name();
    let mut values = motor_values(&status.motors);
    if let Some(version) = &status.acu_version {
        values.push(key_value("acu_hardware", &version.hardware));
        values.push(key_value("acu_software", &version.software));
    }
    DiagnosticStatus {
        level: level(status.any_error()),
        name: format!("r1pro_canfd/{side}_arm_errors"),
        message: if status.any_error() {
            "motor error".into()
        } else {
            "ok".into()
        },
        hardware_id,
        values,
    }
}

fn temperature_status(temperatures: &MotorTemperatures, hardware_id: String) -> DiagnosticStatus {
    let side = temperatures.side.name();
    let values = (0..temperatures.mos_c.len())
        .flat_map(|joint| {
            [
                key_value(
                    format!("{side}_arm_joint{} mos_c", joint + 1),
                    temperatures.mos_c[joint],
                ),
                key_value(
                    format!("{side}_arm_joint{} winding_c", joint + 1),
                    temperatures.winding_c[joint],
                ),
            ]
        })
        .collect();
    DiagnosticStatus {
        level: DiagnosticStatus::OK,
        name: format!("r1pro_canfd/{side}_arm_temperatures"),
        message: "degC".into(),
        hardware_id,
        values,
    }
}

fn version_status(board: Board, version: &Version, hardware_id: String) -> DiagnosticStatus {
    let board = match board {
        Board::Ccu => "ccu",
        Board::Vcu => "vcu",
        Board::Tcu => "tcu",
    };
    DiagnosticStatus {
        level: DiagnosticStatus::OK,
        name: format!("r1pro_canfd/{board}_version"),
        message: version.software.clone(),
        hardware_id,
        values: vec![
            key_value("hardware", &version.hardware),
            key_value("software", &version.software),
        ],
    }
}
