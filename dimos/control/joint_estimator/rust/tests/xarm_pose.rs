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

//! The estimator's poses of the xArm 6 USD, as its hardware module serves it, against Python's USD reader at random joint positions (tests/fixtures, from dimos.robot.assets.model).

use std::collections::HashMap;

use dimos_joint_estimator::kinematics::Kinematics;
use dimos_module::nalgebra::Matrix4;

#[derive(serde::Deserialize)]
struct Case {
    positions: HashMap<String, f64>,
    edges: Vec<Expected>,
}

#[derive(serde::Deserialize)]
struct Expected {
    parent: String,
    child: String,
    matrix: [[f64; 4]; 4],
}

#[test]
fn links_and_fingers_pose_like_python() {
    let mut kinematics = Kinematics::default();
    let count = kinematics
        .add_served_usd(include_str!("fixtures/xarm6_served.usda"))
        .unwrap();
    // Six arm joints, the gripper's drive_joint and its five following finger joints.
    assert_eq!(count, 12);
    let cases: Vec<Case> = serde_json::from_str(include_str!("fixtures/xarm6_edges.json")).unwrap();
    for case in cases {
        let edges = kinematics.pose(&case.positions);
        assert_eq!(edges.len(), case.edges.len());
        for expected in case.edges {
            let edge = edges
                .iter()
                .find(|e| e.parent == expected.parent && e.child == expected.child)
                .unwrap_or_else(|| panic!("no edge {} -> {}", expected.parent, expected.child));
            let want = Matrix4::from_fn(|r, c| expected.matrix[r][c]);
            let got = edge.pose.to_homogeneous();
            assert!(
                (got - want).abs().max() < 1e-5,
                "{} -> {}: {got} vs {want}",
                expected.parent,
                expected.child
            );
        }
    }
}
