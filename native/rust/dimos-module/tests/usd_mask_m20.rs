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

#[path = "common/fixtures.rs"]
mod fixtures;

use std::sync::LazyLock;

use dimos_module::usd::mask::{mask_cloud, Body, Mode, Options, PointCloud, Transform};

static M20: LazyLock<String> = LazyLock::new(|| fixture("usd/m20.usda"));

fn fixture(path: &str) -> String {
    std::fs::read_to_string(fixtures::fixtures().join(path)).expect("the fixture reads")
}

fn m20() -> Body {
    Body::from_usd(
        M20.as_str(),
        &Options {
            padding_m: 0.0,
            links: None,
        },
    )
    .unwrap()
}

#[test]
fn the_m20_loads_its_links_shapes_and_joints() {
    let body = m20();
    assert_eq!(body.root_link(), "base_link");
    // 9 Cubes and 18 Cylinders carry PhysicsCollisionAPI; the visual meshes and sites do not
    assert_eq!(body.shape_count(), 27);
    let names = body.label_names();
    assert_eq!(names.len(), 17);
    assert_eq!(names[0], "/M20/base_link");
    assert_eq!(names[1], "/M20/base_link/fl_hipx");
    assert!(names.contains(&"/M20/base_link/fl_hipx/fl_hipy/fl_knee/fl_wheel".to_string()));
    assert!(names.contains(&"/M20/base_link/hr_hipx/hr_hipy/hr_knee/hr_wheel".to_string()));
    let mut joints: Vec<&str> = body.needed_joints().collect();
    joints.sort();
    let mut expected: Vec<String> = ["fl", "fr", "hl", "hr"]
        .iter()
        .flat_map(|leg| ["hipx", "hipy", "knee", "wheel"].map(|part| format!("{leg}_{part}_joint")))
        .collect();
    expected.sort();
    assert_eq!(joints, expected);
}

#[test]
fn the_m20s_base_and_front_left_wheel_are_labeled() {
    let body = m20();
    let posed = body.pose(|_| Some(0.0), &Transform::IDENTITY).unwrap();
    assert_eq!(posed.label([0.0, 0.0, 0.0]), 1);
    assert_eq!(posed.label([3.0, 0.0, 0.0]), 0);
    // the fl wheel (radius 0.09) rests at (0.3141, 0.226576, -0.5) in base_link; its bottom is clear of the knee
    let wheel = posed.label([0.3141, 0.226576, -0.58]) as usize;
    assert_eq!(
        body.label_names()[wheel - 1],
        "/M20/base_link/fl_hipx/fl_hipy/fl_knee/fl_wheel"
    );
    let cloud = PointCloud::from_xyz(&[[0.0, 0.0, 0.0], [3.0, 0.0, 0.0]]);
    assert_eq!(mask_cloud(&posed, &cloud, Mode::Filter).unwrap().width, 1);
}
