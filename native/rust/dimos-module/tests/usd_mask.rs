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

use std::f64::consts::FRAC_PI_2;
use std::sync::LazyLock;

use dimos_module::usd::mask::{
    cloud_labels, mask_cloud, mask_cloud_with_labels, Body, BodyMask, Error, Mode, Options,
    PointCloud, PointField, Transform,
};

static ARM: LazyLock<String> = LazyLock::new(|| fixture("usd/base_and_arm.usda"));

fn fixture(path: &str) -> String {
    std::fs::read_to_string(fixtures::fixtures().join(path)).expect("the fixture reads")
}

fn arm(padding_m: f64) -> Body {
    Body::from_usd(
        ARM.as_str(),
        &Options {
            padding_m,
            links: None,
        },
    )
    .unwrap()
}

fn field(name: &str, offset: u32, datatype: u8) -> PointField {
    PointField {
        name: name.into(),
        offset,
        datatype,
        count: 1,
    }
}

/// A little-endian cloud: intensity (f32) at 0, x/y/z (f32) at 4..16, ring (u16) at 16, two pad bytes.
fn rich_cloud(points: &[[f32; 3]]) -> PointCloud {
    let mut data = Vec::new();
    for (i, p) in points.iter().enumerate() {
        data.extend_from_slice(&(i as f32 * 10.0).to_le_bytes());
        for v in p {
            data.extend_from_slice(&v.to_le_bytes());
        }
        data.extend_from_slice(&(i as u16 + 100).to_le_bytes());
        data.extend_from_slice(&[0xAB, 0xCD]);
    }
    PointCloud {
        height: 1,
        width: points.len() as u32,
        fields: vec![
            field("intensity", 0, PointField::FLOAT32),
            field("x", 4, PointField::FLOAT32),
            field("y", 8, PointField::FLOAT32),
            field("z", 12, PointField::FLOAT32),
            field("ring", 16, PointField::UINT16),
        ],
        is_bigendian: false,
        point_step: 20,
        row_step: 20 * points.len() as u32,
        data,
        is_dense: true,
    }
}

// on the base box, on the arm's rod, off the body, on the arm's tip
const POINTS: [[f32; 3]; 4] = [
    [0.0, 0.0, 0.0],
    [0.0, 0.0, 1.0],
    [3.0, 0.0, 0.0],
    [0.0, 0.0, 1.7],
];

#[test]
fn the_fixture_loads_links_in_traversal_order() {
    let body = arm(0.0);
    assert_eq!(body.label_names(), ["/robot/base", "/robot/arm"]);
    assert_eq!(body.shape_count(), 3);
    assert_eq!(body.root_link(), "base");
    assert_eq!(body.root_link_path(), "/robot/base");
    assert_eq!(body.needed_joints().collect::<Vec<_>>(), ["elbow"]);
    assert_eq!(
        body.label_field_name(),
        r#"["enum",["/robot/base","/robot/arm"]]"#
    );
}

#[test]
fn a_known_point_gets_its_links_label_and_overlaps_go_to_the_first_link() {
    let posed = arm(0.0).pose(|_| Some(0.0), &Transform::IDENTITY).unwrap();
    assert_eq!(posed.label([0.0, 0.0, 0.0]), 1);
    assert_eq!(posed.label([0.0, 0.0, 1.0]), 2);
    assert_eq!(posed.label([0.0, 0.0, 1.3]), 2);
    assert_eq!(posed.label([3.0, 0.0, 0.0]), 0);
    assert_eq!(posed.label([f64::NAN, 0.0, 0.0]), 0);
    // the rod's lower cap dips into the box: the base comes first
    assert_eq!(posed.label([0.0, 0.0, 0.45]), 1);
    // a capsule is round at its ends, not a cylinder
    assert_eq!(posed.label([0.09, 0.0, 1.55]), 0);
    assert_eq!(posed.label([0.0, 0.0, 1.55]), 2);
}

#[test]
fn the_elbow_swings_the_arm_about_y() {
    let posed = arm(0.0)
        .pose(|_| Some(FRAC_PI_2), &Transform::IDENTITY)
        .unwrap();
    assert_eq!(posed.label([1.0, 0.0, 0.5]), 2);
    assert_eq!(posed.label([0.0, 0.0, 1.0]), 0);
    assert!(
        matches!(arm(0.0).pose(|_| None, &Transform::IDENTITY), Err(Error::MissingJoint(j)) if j == "elbow")
    );
}

#[test]
fn padding_puts_a_point_near_the_surface_on_the_body() {
    let near = [0.55, 0.0, 0.0];
    assert_eq!(
        arm(0.0)
            .pose(|_| Some(0.0), &Transform::IDENTITY)
            .unwrap()
            .label(near),
        0
    );
    assert_eq!(
        arm(0.1)
            .pose(|_| Some(0.0), &Transform::IDENTITY)
            .unwrap()
            .label(near),
        1
    );
    assert!(matches!(
        Body::from_usd(
            ARM.as_str(),
            &Options {
                padding_m: -1.0,
                links: None
            }
        ),
        Err(Error::Padding(_))
    ));
}

#[test]
fn the_cloud_frame_is_placed_in_the_root() {
    // the cloud's frame sits 2 m along x in the root
    let posed = arm(0.0)
        .pose(|_| Some(0.0), &Transform::from_translation([2.0, 0.0, 0.0]))
        .unwrap();
    assert_eq!(posed.label([-2.0, 0.0, 0.0]), 1);
    assert_eq!(posed.label([0.0, 0.0, 0.0]), 0);
}

#[test]
fn filter_keeps_only_off_body_points_byte_for_byte() {
    let posed = arm(0.0).pose(|_| Some(0.0), &Transform::IDENTITY).unwrap();
    let cloud = rich_cloud(&POINTS);
    let out = mask_cloud(&posed, &cloud, Mode::Filter).unwrap();
    assert_eq!(
        (out.height, out.width, out.point_step, out.row_step),
        (1, 1, 20, 20)
    );
    assert_eq!(out.fields, cloud.fields);
    assert_eq!(out.data, cloud.data[40..60]);
}

#[test]
fn label_keeps_every_point_and_appends_the_label_field() {
    let posed = arm(0.0).pose(|_| Some(0.0), &Transform::IDENTITY).unwrap();
    let cloud = rich_cloud(&POINTS);
    let out = mask_cloud(&posed, &cloud, Mode::Label).unwrap();
    assert_eq!(
        (out.height, out.width, out.point_step, out.row_step),
        (1, 4, 21, 84)
    );
    assert_eq!(out.fields[..5], cloud.fields[..]);
    assert_eq!(
        out.fields[5],
        field(
            r#"["enum",["/robot/base","/robot/arm"]]"#,
            20,
            PointField::UINT8
        )
    );
    let labels: Vec<u8> = out.data.chunks(21).map(|p| p[20]).collect();
    assert_eq!(labels, [1, 2, 0, 2]);
    for (old, new) in cloud.data.chunks(20).zip(out.data.chunks(21)) {
        assert_eq!(old, &new[..20]);
    }
}

#[test]
fn precomputed_labels_give_the_same_clouds() {
    let posed = arm(0.0).pose(|_| Some(0.0), &Transform::IDENTITY).unwrap();
    let cloud = rich_cloud(&POINTS);
    let labels = cloud_labels(&posed, &cloud).unwrap();
    assert_eq!(labels, [1, 2, 0, 2]);
    for mode in [Mode::Filter, Mode::Label] {
        assert_eq!(
            mask_cloud_with_labels(posed.label_names(), &cloud, &labels, mode).unwrap(),
            mask_cloud(&posed, &cloud, mode).unwrap()
        );
    }
    assert!(matches!(
        mask_cloud_with_labels(posed.label_names(), &cloud, &[1], Mode::Filter),
        Err(Error::BadLabels(_))
    ));
    assert!(matches!(
        mask_cloud_with_labels(posed.label_names(), &cloud, &[0, 0, 0, 3], Mode::Label),
        Err(Error::BadLabels(_))
    ));
}

#[test]
fn float64_big_endian_organized_clouds_with_row_padding() {
    let posed = arm(0.0).pose(|_| Some(0.0), &Transform::IDENTITY).unwrap();
    // 2 rows of 2 points, x/y/z as big-endian f64 at 8..32 after an 8-byte tag, 4 pad bytes per row
    let mut data = Vec::new();
    for row in POINTS.chunks(2) {
        for p in row {
            data.extend_from_slice(&[7; 8]);
            for v in p {
                data.extend_from_slice(&(*v as f64).to_be_bytes());
            }
        }
        data.extend_from_slice(&[0; 4]);
    }
    let cloud = PointCloud {
        height: 2,
        width: 2,
        fields: vec![
            field("x", 8, PointField::FLOAT64),
            field("y", 16, PointField::FLOAT64),
            field("z", 24, PointField::FLOAT64),
        ],
        is_bigendian: true,
        point_step: 32,
        row_step: 68,
        data,
        is_dense: true,
    };
    assert_eq!(cloud_labels(&posed, &cloud).unwrap(), [1, 2, 0, 2]);
    let filtered = mask_cloud(&posed, &cloud, Mode::Filter).unwrap();
    assert_eq!((filtered.height, filtered.width), (1, 1));
    assert_eq!(filtered.data, cloud.data[68..100]);
    let labeled = mask_cloud(&posed, &cloud, Mode::Label).unwrap();
    assert_eq!(
        (
            labeled.height,
            labeled.width,
            labeled.point_step,
            labeled.row_step
        ),
        (2, 2, 33, 66)
    );
    assert_eq!(
        labeled.data.chunks(33).map(|p| p[32]).collect::<Vec<_>>(),
        [1, 2, 0, 2]
    );
}

#[test]
fn clouds_without_usable_xyz_are_refused() {
    let posed = arm(0.0).pose(|_| Some(0.0), &Transform::IDENTITY).unwrap();
    let mut cloud = PointCloud::from_xyz(&POINTS);
    cloud.fields.retain(|f| f.name != "z");
    assert_eq!(
        mask_cloud(&posed, &cloud, Mode::Filter),
        Err(Error::MissingField("z"))
    );
    let mut cloud = PointCloud::from_xyz(&POINTS);
    cloud.fields[0].datatype = PointField::INT32;
    assert!(matches!(
        mask_cloud(&posed, &cloud, Mode::Label),
        Err(Error::BadCloud(_))
    ));
    let mut cloud = PointCloud::from_xyz(&POINTS);
    cloud.data.truncate(20);
    assert!(matches!(
        mask_cloud(&posed, &cloud, Mode::Label),
        Err(Error::BadCloud(_))
    ));
    let mut cloud = PointCloud::from_xyz(&POINTS);
    cloud.fields[2].offset = 10;
    assert!(matches!(
        mask_cloud(&posed, &cloud, Mode::Filter),
        Err(Error::BadCloud(_))
    ));
}

#[test]
fn links_are_chosen_by_path_or_name() {
    let only = |links: &[&str]| Options {
        padding_m: 0.0,
        links: Some(links.iter().map(|s| s.to_string()).collect()),
    };
    let body = Body::from_usd(ARM.as_str(), &only(&["arm"])).unwrap();
    assert_eq!(body.label_names(), ["/robot/arm"]);
    let body = Body::from_usd(ARM.as_str(), &only(&["/robot/base"])).unwrap();
    assert_eq!(body.label_names(), ["/robot/base"]);
    // the base alone needs no joint
    assert_eq!(body.needed_joints().count(), 0);
    assert!(body.pose(|_| None, &Transform::IDENTITY).is_ok());
    assert!(matches!(
        Body::from_usd(ARM.as_str(), &only(&["leg"])),
        Err(Error::UnknownLink(_))
    ));
}

#[test]
fn the_body_mask_poses_at_each_clouds_instant() {
    let mut mask = BodyMask::new(arm(0.0), Transform::IDENTITY, 10.0);
    assert!(mask.on_body(0.0, &[[0.0, 0.0, 1.0]]).is_err());
    mask.push_joint_state(0.0, [("elbow".to_string(), 0.0)]);
    mask.push_joint_state(1.0, [("elbow".to_string(), FRAC_PI_2)]);
    assert_eq!(
        mask.on_body(0.0, &[[0.0, 0.0, 1.0], [1.0, 0.0, 0.5]])
            .unwrap(),
        [true, false]
    );
    assert_eq!(
        mask.on_body(1.0, &[[0.0, 0.0, 1.0], [1.0, 0.0, 0.5]])
            .unwrap(),
        [false, true]
    );
    assert_eq!(
        mask.labels(1.0, &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.5]])
            .unwrap(),
        [1, 2]
    );
    let out = mask
        .mask_cloud(0.0, &PointCloud::from_xyz(&POINTS), Mode::Filter)
        .unwrap();
    assert_eq!(out.width, 1);
}

#[test]
fn label_names_are_json_escaped() {
    let usda = r#"#usda 1.0
def Xform "robot" ( apiSchemas = ["PhysicsRigidBodyAPI"] ) {
    def Sphere "ball" ( prepend apiSchemas = ["PhysicsCollisionAPI"] ) { double radius = 1 }
}"#;
    let body = Body::from_usd(
        usda,
        &Options {
            padding_m: 0.0,
            links: None,
        },
    )
    .unwrap();
    assert_eq!(body.label_field_name(), r#"["enum",["/robot"]]"#);
}
