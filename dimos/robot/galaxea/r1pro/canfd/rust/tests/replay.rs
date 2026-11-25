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

//! Replays a trimmed slice of a real 20 s capture (robot standing, arms holding, base parked; up to 60 frames per
//! feedback ID, 3 per other ID) through the module's conversion and checks the published units.

use std::collections::BTreeMap;
use std::path::Path;

use dimos_r1pro_canfd::convert::{
    convert, Message, Naming, GRIPPER_JOINTS, LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, STEER_JOINTS,
    TORSO_JOINTS, WHEEL_JOINTS,
};
use lcm_msgs::sensor_msgs::{BatteryState, Imu, JointState};
use r1_canfd::candump;

const PREFIX: &str = "r1pro/";

fn naming() -> Naming {
    Naming {
        frame_id: "base_link".into(),
        chassis_imu_frame_id: "imu_chassis_link".into(),
        torso_imu_frame_id: "imu_torso_link".into(),
        joint_name_prefix: PREFIX.into(),
        battery_full_capacity: 3500.0,
        interface: "can0".into(),
    }
}

#[derive(Default)]
struct Published {
    chassis_imu: Vec<Imu>,
    torso_imu: Vec<Imu>,
    battery: Vec<BatteryState>,
    joint_state: Vec<JointState>,
    wheel_state: Vec<JointState>,
    estop: usize,
    diagnostics: Vec<lcm_msgs::diagnostic_msgs::DiagnosticArray>,
    frame_stamps_ns: Vec<u64>,
}

fn replay() -> Published {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/can0_trimmed.log");
    let text = std::fs::read_to_string(&path).unwrap();
    let naming = naming();
    let mut published = Published::default();
    for line in candump::parse_str(&text).unwrap() {
        let frame = line.frame;
        for message in convert(&naming, &frame) {
            published.frame_stamps_ns.push(frame.timestamp_ns);
            match message {
                Message::ChassisImu(msg) => published.chassis_imu.push(msg),
                Message::TorsoImu(msg) => published.torso_imu.push(msg),
                Message::Battery(msg) => published.battery.push(msg),
                Message::JointState(msg) => published.joint_state.push(msg),
                Message::WheelState(msg) => published.wheel_state.push(msg),
                Message::Estop(_) => published.estop += 1,
                Message::Diagnostics(msg) => published.diagnostics.push(msg),
            }
        }
    }
    published
}

fn stamp_ns(header: &lcm_msgs::std_msgs::Header) -> u64 {
    header.stamp.sec as u64 * 1_000_000_000 + header.stamp.nsec as u64
}

#[test]
fn imus_read_one_g_with_unit_quaternions() {
    let published = replay();
    assert_eq!(
        (published.chassis_imu.len(), published.torso_imu.len()),
        (60, 60)
    );
    for (imus, frame_id) in [
        (&published.chassis_imu, "imu_chassis_link"),
        (&published.torso_imu, "imu_torso_link"),
    ] {
        for imu in imus {
            assert_eq!(imu.header.frame_id, frame_id);
            let a = &imu.linear_acceleration;
            let norm = (a.x * a.x + a.y * a.y + a.z * a.z).sqrt();
            assert!((norm - 9.81).abs() < 0.1, "{frame_id} |a| = {norm} m/s^2");
            let q = &imu.orientation;
            let q_norm = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
            assert!((q_norm - 1.0).abs() < 1e-9, "{frame_id} |q| = {q_norm}");
            let w = &imu.angular_velocity;
            // Standing still: a few deg/s at most, so well under 0.2 rad/s once converted.
            assert!(
                w.x.abs().max(w.y.abs()).max(w.z.abs()) < 0.2,
                "{frame_id} gyro {w:?}"
            );
        }
    }
}

#[test]
fn battery_is_54_4_volts() {
    let published = replay();
    assert!(!published.battery.is_empty());
    for battery in &published.battery {
        assert!(
            (battery.voltage - 54.41).abs() < 0.02,
            "{} V",
            battery.voltage
        );
        assert!(
            battery.percentage > 0.9 && battery.percentage <= 1.0,
            "{}",
            battery.percentage
        );
        assert_eq!(
            battery.power_supply_status,
            BatteryState::POWER_SUPPLY_STATUS_UNKNOWN as u8
        );
        assert_eq!(battery.header.frame_id, "base_link");
    }
}

fn prefixed(joints: &[&str]) -> Vec<String> {
    joints
        .iter()
        .map(|joint| format!("{PREFIX}{joint}"))
        .collect()
}

#[test]
fn joint_states_use_the_r1pro_joint_names_in_order() {
    let published = replay();
    let mut by_names: BTreeMap<Vec<String>, Vec<&JointState>> = BTreeMap::new();
    for msg in &published.joint_state {
        assert_eq!(msg.position.len(), msg.name.len());
        by_names.entry(msg.name.clone()).or_default().push(msg);
    }
    let groups = [
        prefixed(&TORSO_JOINTS),
        prefixed(&LEFT_ARM_JOINTS),
        prefixed(&RIGHT_ARM_JOINTS),
        prefixed(&GRIPPER_JOINTS[..1]),
        prefixed(&GRIPPER_JOINTS[1..]),
    ];
    assert_eq!(
        by_names.len(),
        groups.len(),
        "{:?}",
        by_names.keys().collect::<Vec<_>>()
    );
    for group in &groups {
        let msgs = &by_names[group];
        assert_eq!(msgs.len(), 60, "{group:?}");
        for msg in msgs {
            assert!(msg
                .position
                .iter()
                .all(|p| p.is_finite() && p.abs() < std::f64::consts::PI + 0.01));
            if group.len() > 1 {
                assert_eq!(
                    (msg.velocity.len(), msg.effort.len()),
                    (group.len(), group.len())
                );
            }
        }
    }
    // The capture's grippers: left about closed, right about open (metres of jaw opening).
    let left = by_names[&groups[3]][0].position[0];
    let right = by_names[&groups[4]][0].position[0];
    assert!(
        left < 0.01 && right > 0.09 && right < 0.11,
        "left {left} m, right {right} m"
    );
}

#[test]
fn wheel_state_is_steer_then_wheel() {
    let published = replay();
    assert_eq!(published.wheel_state.len(), 60);
    let names = [prefixed(&STEER_JOINTS), prefixed(&WHEEL_JOINTS)].concat();
    for msg in &published.wheel_state {
        assert_eq!(msg.name, names);
        assert!(msg.position[..3].iter().all(|angle| angle.is_finite()));
        assert!(msg.position[3..].iter().all(|position| position.is_nan()));
        // Parked.
        assert!(
            msg.velocity[3..].iter().all(|speed| speed.abs() < 0.05),
            "{:?}",
            msg.velocity
        );
    }
}

#[test]
fn no_estop_and_clean_diagnostics_in_the_capture() {
    let published = replay();
    assert_eq!(published.estop, 0);
    assert!(!published.diagnostics.is_empty());
    for array in &published.diagnostics {
        for status in &array.status {
            assert_eq!(status.level, 0, "{} {}", status.name, status.message);
        }
    }
}

#[test]
fn stamps_are_the_frame_times() {
    let published = replay();
    let mut stamps: Vec<u64> = published
        .chassis_imu
        .iter()
        .map(|imu| stamp_ns(&imu.header))
        .collect();
    stamps.extend(
        published
            .joint_state
            .iter()
            .map(|msg| stamp_ns(&msg.header)),
    );
    for stamp in stamps {
        assert!(published.frame_stamps_ns.contains(&stamp), "{stamp}");
    }
    // 1795639172.671070 s, the capture's first feedback frame (0x062; the 0x061 before it is a command), to the us.
    assert_eq!(
        *published.frame_stamps_ns.iter().min().unwrap(),
        1_795_639_172_671_070_000
    );
}

/// Expand joints.py's `NAME = tuple(f"stem{i}" for i in range(a, b))` and `NAME = ("x", "y")` lines.
fn joints_py_tuple(source: &str, name: &str) -> Option<Vec<String>> {
    let line = source
        .lines()
        .find(|line| line.starts_with(&format!("{name} = ")))?;
    let rhs = line.split_once(" = ")?.1;
    if let Some(body) = rhs.strip_prefix("tuple(f\"") {
        let (stem, rest) = body.split_once("{i}\"")?;
        let range = rest.split_once("range(")?.1.split_once(')')?.0;
        let (start, end) = range.split_once(',')?;
        let (start, end): (usize, usize) = (start.trim().parse().ok()?, end.trim().parse().ok()?);
        return Some((start..end).map(|i| format!("{stem}{i}")).collect());
    }
    let inner = rhs.strip_prefix('(')?.strip_suffix(')')?;
    Some(
        inner
            .split(',')
            .map(|item| item.trim().trim_matches('"').to_string())
            .filter(|s| !s.is_empty())
            .collect(),
    )
}

#[test]
fn names_match_joints_py() {
    let joints_py = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../joints.py");
    // A nix build sees only this crate; the checkout always has joints.py.
    let Ok(source) = std::fs::read_to_string(&joints_py) else {
        eprintln!(
            "{} not present, skipping the cross-check",
            joints_py.display()
        );
        return;
    };
    for (name, ours) in [
        ("TORSO_JOINTS", &TORSO_JOINTS[..]),
        ("LEFT_ARM_JOINTS", &LEFT_ARM_JOINTS[..]),
        ("RIGHT_ARM_JOINTS", &RIGHT_ARM_JOINTS[..]),
        ("GRIPPER_JOINTS", &GRIPPER_JOINTS[..]),
    ] {
        assert_eq!(
            joints_py_tuple(&source, name).as_deref(),
            Some(&ours.iter().map(|s| s.to_string()).collect::<Vec<_>>()[..]),
            "{name}"
        );
    }
    for joint in STEER_JOINTS.iter().chain(&WHEEL_JOINTS) {
        let stem = joint.trim_end_matches(char::is_numeric);
        assert!(
            source.contains(&format!("f\"{stem}{{i}}\" for i in range(1, 4)")),
            "{joint}"
        );
    }
}

#[test]
fn estop_on_0x001_and_the_chassis_error_bit() {
    let frame = |id: u32, data: Vec<u8>| r1_canfd::Frame {
        timestamp_ns: 1,
        id,
        extended: false,
        flags: 0,
        data,
    };
    let estop = |messages: Vec<Message>| {
        messages.into_iter().find_map(|message| match message {
            Message::Estop(msg) => Some(msg.data),
            _ => None,
        })
    };
    assert_eq!(estop(convert(&naming(), &frame(0x001, vec![]))), Some(true));
    let mut errors = vec![0u8; 12];
    assert_eq!(
        estop(convert(&naming(), &frame(0x033, errors.clone()))),
        Some(false)
    );
    // steer_motor_fl's word, bit 10 = EMERGENCY_STOP.
    errors[6..8].copy_from_slice(&(1u16 << 10).to_be_bytes());
    let messages = convert(&naming(), &frame(0x033, errors));
    assert!(matches!(&messages[1], Message::Diagnostics(array) if array.status[0].level == 2));
    assert_eq!(estop(messages), Some(true));
}
