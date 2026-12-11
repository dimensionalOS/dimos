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

//! One CAN frame -> dimos messages in SI units (wheel speeds stay the vendor's contact-patch m/s, unverified).

use crate::lcm_msgs::diagnostic_msgs::{DiagnosticArray, DiagnosticStatus, KeyValue};
use crate::lcm_msgs::geometry_msgs::{Quaternion, Vector3};
use crate::lcm_msgs::sensor_msgs::{BatteryState, Imu, JointState};
use crate::lcm_msgs::std_msgs::{Bool, Header, Time};
use r1_canfd::arm::{ArmFeedback, GripperFeedback, MotorTemperatures};
use r1_canfd::chassis::MotorStatus;
use r1_canfd::imu::ImuLocation;
use r1_canfd::power::Bms;
use r1_canfd::status::{ArmStatus, Board, ErrorReport, ErrorSource, MotorError, Version};
use r1_canfd::torso::TorsoFeedback;
use r1_canfd::{decode, Decoded, Frame};

/// The vendor gripper takes mm (0 closed .. 100 open); dimos sends metres.
pub(crate) const MM_PER_M: f64 = 1000.0;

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
    /// Joint names in CAN order: torso 4, each arm 7, grippers left/right, steer and wheel fl/fr/r.
    pub torso_joints: Vec<String>,
    pub left_arm_joints: Vec<String>,
    pub right_arm_joints: Vec<String>,
    pub gripper_joints: Vec<String>,
    pub steer_joints: Vec<String>,
    pub wheel_joints: Vec<String>,
    /// Drive wheel radius in metres, turning the bus's contact-patch m/s into the wheel joints' rad/s.
    pub wheel_radius_m: f64,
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

/// A frame's messages: none for commands, RC, F/T, hands and unknown IDs; 0x033 gives estop plus diagnostics.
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

fn names(prefix: &str, joints: &[String]) -> Vec<String> {
    joints
        .iter()
        .map(|joint| format!("{prefix}{joint}"))
        .collect()
}

fn torso_message(header: Header, torso: &TorsoFeedback, naming: &Naming) -> JointState {
    JointState {
        header,
        name: names(&naming.joint_name_prefix, &naming.torso_joints),
        position: torso.position_rad.to_vec(),
        velocity: torso.velocity_rad_s.to_vec(),
        effort: torso.torque_nm.to_vec(),
    }
}

fn arm_message(header: Header, arm: &ArmFeedback, naming: &Naming) -> JointState {
    let joints = match arm.side {
        r1_canfd::arm::Side::Left => &naming.left_arm_joints,
        r1_canfd::arm::Side::Right => &naming.right_arm_joints,
    };
    JointState {
        header,
        name: names(&naming.joint_name_prefix, joints),
        position: arm.position_rad.to_vec(),
        velocity: arm.velocity_rad_s.to_vec(),
        effort: arm.torque_nm.to_vec(),
    }
}

/// Jaw opening in metres only; None outside the vendor's linkage table (where the vendor publishes 0).
fn gripper_message(
    header: Header,
    gripper: &GripperFeedback,
    naming: &Naming,
) -> Option<JointState> {
    let joint = match gripper.side {
        r1_canfd::arm::Side::Left => &naming.gripper_joints[0],
        r1_canfd::arm::Side::Right => &naming.gripper_joints[1],
    };
    Some(JointState {
        header,
        name: names(&naming.joint_name_prefix, std::slice::from_ref(joint)),
        position: vec![gripper.opening_mm? / MM_PER_M],
        velocity: vec![],
        effort: vec![],
    })
}

/// Steer joints in rad and rad/s; wheel joints in rad/s, with no position (the bus carries none, so NaN).
fn wheel_message(header: Header, status: &MotorStatus, naming: &Naming) -> JointState {
    let prefix = &naming.joint_name_prefix;
    JointState {
        header,
        name: [
            names(prefix, &naming.steer_joints),
            names(prefix, &naming.wheel_joints),
        ]
        .concat(),
        position: [status.steer_angle_rad.to_vec(), vec![f64::NAN; 3]].concat(),
        velocity: [
            status.steer_rate_rad_s.to_vec(),
            status
                .wheel_speed_m_s
                .iter()
                .map(|speed| speed / naming.wheel_radius_m)
                .collect(),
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
