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

//! The send side over the trimmed capture, as the module's loops would step it in shadow mode.

use std::path::Path;

use dimos_r1pro_canfd::engine::{Command, Engine};
use dimos_r1pro_canfd::lcm_msgs::sensor_msgs::JointState;
use r1_canfd::arm::{ArmFeedback, Side};
use r1_canfd::candump;
use r1_canfd::commander::ChassisAuthority;
use r1_canfd::encode::OutgoingFrame;
use r1_canfd::frame::Frame;
use r1_canfd::joint_tracker::{TrackerSettings, PERIODS};

fn frames() -> Vec<Frame> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/can0_trimmed.log");
    let text = std::fs::read_to_string(path).unwrap();
    candump::parse_str(&text)
        .unwrap()
        .into_iter()
        .map(|line| line.frame)
        .collect()
}

/// Every loop on the capture's own clock: (period in ns, next due).
fn replay(
    engine: &mut Engine,
    frames: &[Frame],
    mut on_frame: impl FnMut(&mut Engine, &Frame),
) -> Vec<OutgoingFrame> {
    let period_ns = |seconds: f64| (seconds * 1e9) as u64;
    let periods = [
        period_ns(r1_canfd::gripper_controller::OTG_CYCLE_S),
        period_ns(r1_canfd::chassis_controller::LOOP_PERIOD_S),
        period_ns(PERIODS.target_loop),
        period_ns(PERIODS.arm),
        period_ns(PERIODS.torso),
    ];
    let mut next = [0u64; 5];
    let mut sent = Vec::new();
    for frame in frames {
        engine.on_frame(frame);
        on_frame(engine, frame);
        for (index, period) in periods.iter().enumerate() {
            if frame.timestamp_ns < next[index] {
                continue;
            }
            next[index] = frame.timestamp_ns + period;
            match index {
                0 => engine.tick_grippers(&mut sent),
                1 => engine.tick_chassis(&mut sent),
                2 => engine.tick_arm_targets(),
                3 => engine.tick_arms(&mut sent),
                _ => engine.tick_torso(&mut sent),
            }
        }
    }
    sent
}

fn captured(frames: &[Frame], id: u32) -> Vec<u8> {
    frames
        .iter()
        .find(|frame| frame.id == id)
        .unwrap()
        .data
        .clone()
}

#[test]
fn shadow_idle_matches_the_vendor_frames() {
    let frames = frames();
    let mut engine = Engine::new(
        ChassisAuthority::Gatekeeper,
        false,
        TrackerSettings::vendor(None).unwrap(),
    );
    engine.command(Command::Gripper(Side::Left, 0.0)).unwrap();
    let mut odometry = 0;
    let sent = replay(&mut engine, &frames, |_, frame| {
        odometry += (frame.id == 0x030) as usize
    });
    let of = |id: u32| sent.iter().filter(move |frame| frame.id == id);
    assert!(
        of(0x031).count() > 10 && of(0x051).count() > 100,
        "{}",
        sent.len()
    );
    assert!(
        of(0x031).all(|frame| frame.data == captured(&frames, 0x031)),
        "parked chassis: all zero"
    );
    assert!(
        of(0x051).all(|frame| frame.data == captured(&frames, 0x051)),
        "left gripper held closed"
    );
    assert_eq!(
        of(0x050).count() + of(0x060).count() + of(0x041).count(),
        0,
        "no arm or torso target, nothing sent"
    );
    assert!(odometry > 0);
}

#[test]
fn an_arm_target_moves_then_holds() {
    let frames = frames();
    let mut engine = Engine::new(
        ChassisAuthority::Gatekeeper,
        false,
        TrackerSettings::vendor(None).unwrap(),
    );
    let mut commanded = false;
    let sent = replay(&mut engine, &frames, |engine, frame| {
        if commanded || frame.id != 0x052 {
            return;
        }
        // what connection.py sends: 7 positions, velocity = tracking_speed, effort [0]
        let feedback = ArmFeedback::decode(Side::Left, &frame.data).unwrap();
        let mut position = feedback.position_rad.to_vec();
        position[3] -= 0.05;
        let target = JointState {
            position,
            velocity: vec![0.5; 7],
            effort: vec![0.0],
            ..Default::default()
        };
        engine.command(Command::Arm(Side::Left, target)).unwrap();
        commanded = true;
    });
    let left: Vec<_> = sent.iter().filter(|frame| frame.id == 0x050).collect();
    assert!(left.len() > 20, "{}", left.len());
    assert!(
        sent.iter().all(|frame| frame.id != 0x060),
        "the right arm got no target"
    );
    let short = JointState {
        position: vec![0.0; 6],
        ..Default::default()
    };
    assert!(engine.command(Command::Arm(Side::Right, short)).is_err());
}
