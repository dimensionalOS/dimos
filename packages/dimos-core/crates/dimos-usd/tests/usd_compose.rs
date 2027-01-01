// Copyright 2026-2027 Dimensional Inc.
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

//! Composing served hardware USDs: one root, mounted parts under their mounts' prims, paths repathed.

mod common;

#[path = "common/fixtures.rs"]
mod fixtures;

use std::collections::BTreeMap;
use std::sync::LazyLock;

use dimos_usd::{compose_parsed, layers, ComposeError, Composition};
use openusd::sdf::{AbstractData, Data, Path, SpecType};
use openusd::vt;

static FRAME: LazyLock<Vec<u8>> = LazyLock::new(|| fixture("usd/frame.usda"));
static ARM: LazyLock<Vec<u8>> = LazyLock::new(|| fixture("usd/arm.usda"));
static GRIPPER: LazyLock<Vec<u8>> = LazyLock::new(|| fixture("usd/gripper.usda"));
static FLOWBASE: LazyLock<Vec<u8>> = LazyLock::new(|| fixture("usd/flowbase.usda"));
static M20: LazyLock<Vec<u8>> = LazyLock::new(|| fixture("usd/m20.usda"));

fn fixture(path: &str) -> Vec<u8> {
    std::fs::read(fixtures::fixtures().join(path)).expect("the fixture reads")
}

/// Parse each served part (namespace, its bytes) as the fetcher does, then compose them.
fn compose(
    parts: &[(&str, &[u8])],
    root: Option<&str>,
) -> Result<Option<Composition>, ComposeError> {
    let mut parsed = BTreeMap::new();
    for (namespace, bytes) in parts {
        parsed.insert(namespace.to_string(), layers::parse(bytes, namespace)?);
    }
    compose_parsed(&parsed, root)
}

/// Each part as its HardwareModule would serve it, at its namespace.
fn served() -> Vec<(&'static str, String)> {
    let frame_mounts = [
        ("Frame/base_link/flowbase_mount", "flowbase"),
        ("Frame/base_link/left_mount", "left_arm"),
        ("Frame/base_link/right_mount", "right_arm"),
    ];
    let arm_mounts = [("Arm/link1/link2/wrist", "gripper")];
    let serve = |raw, namespace, mounts: &[(&str, &str)]| match common::served_usd(
        raw, namespace, mounts,
    ) {
        Ok(usda) => usda,
        Err(error) => panic!("serving {namespace}: {error}"),
    };
    vec![
        ("robot", serve(FRAME.as_slice(), "robot", &frame_mounts)),
        (
            "robot/flowbase",
            serve(FLOWBASE.as_slice(), "robot/flowbase", &[]),
        ),
        (
            "robot/left_arm",
            serve(ARM.as_slice(), "robot/left_arm", &arm_mounts),
        ),
        (
            "robot/right_arm",
            serve(ARM.as_slice(), "robot/right_arm", &arm_mounts),
        ),
        (
            "robot/left_arm/gripper",
            serve(GRIPPER.as_slice(), "robot/left_arm/gripper", &[]),
        ),
    ]
}

fn parsed(usda: &str) -> Data {
    match layers::parse(usda.as_bytes(), "composed") {
        Ok(data) => data,
        Err(error) => panic!("{error}\n{usda}"),
    }
}

fn path(text: &str) -> Path {
    match Path::new(text) {
        Ok(path) => path,
        Err(error) => panic!("{text}: {error}"),
    }
}

fn is_prim(data: &Data, at: &str) -> bool {
    data.spec_type(&path(at)) == Some(SpecType::Prim)
}

fn targets(data: &Data, relationship: &str) -> Vec<String> {
    match data.try_field(&path(relationship), "targetPaths") {
        Ok(Some(value)) => match value.into_owned() {
            vt::Value::PathListOp(op) => op
                .compose_over(&[])
                .iter()
                .map(|p| p.as_str().to_string())
                .collect(),
            other => panic!("{relationship} holds {other:?}"),
        },
        _ => panic!("{relationship} has no targets"),
    }
}

#[test]
fn mounted_parts_go_under_their_mounts_with_paths_repathed() {
    let parts = served();
    let inputs: Vec<(&str, &[u8])> = parts
        .iter()
        .map(|(namespace, usda)| (*namespace, usda.as_bytes()))
        .collect();
    let composition = match compose(&inputs, None) {
        Ok(Some(composition)) => composition,
        other => panic!("{other:?}"),
    };
    assert_eq!(composition.root, "robot");
    assert!(
        composition.unplaced.is_empty(),
        "{:?}",
        composition.unplaced
    );
    let mounted: Vec<(&str, &str)> = composition
        .mounted
        .iter()
        .map(|m| (m.namespace.as_str(), m.prim.as_str()))
        .collect();
    // Parents before children: the gripper's mount is a frame of the left arm, so it goes last.
    assert_eq!(
        mounted,
        [
            ("robot/flowbase", "/robot/Frame/base_link/flowbase_mount"),
            ("robot/left_arm", "/robot/Frame/base_link/left_mount"),
            ("robot/right_arm", "/robot/Frame/base_link/right_mount"),
            (
                "robot/left_arm/gripper",
                "/robot/Frame/base_link/left_mount/Arm/link1/link2/wrist"
            ),
        ]
    );
    let world = parsed(&composition.usda);
    for prim in [
        "/robot/Frame/base_link/collision",
        "/robot/Frame/base_link/flowbase_mount/Flowbase/collision",
        "/robot/Frame/base_link/left_mount/Arm/link1/collision",
        "/robot/Frame/base_link/left_mount/Arm/link1/link2/collision",
        "/robot/Frame/base_link/right_mount/Arm/link1/link2/collision",
        "/robot/Frame/base_link/left_mount/Arm/link1/link2/wrist/Gripper/collision",
        "/robot/physicsScene",
    ] {
        assert!(
            is_prim(&world, prim),
            "{prim} missing:\n{}",
            composition.usda
        );
    }
    // Nothing is left at the parts' own namespaces, and a mounted part's PhysicsScene is gone.
    for gone in [
        "/robot/left_arm",
        "/robot/right_arm",
        "/robot/flowbase",
        "/robot/Frame/base_link/left_mount/Arm/armScene",
    ] {
        assert!(
            !is_prim(&world, gone),
            "{gone} should not be in:\n{}",
            composition.usda
        );
    }
    // Each identical arm's joint names its own bodies.
    for side in ["left", "right"] {
        let arm = format!("/robot/Frame/base_link/{side}_mount/Arm");
        assert_eq!(
            targets(&world, &format!("{arm}/elbow.physics:body0")),
            [format!("{arm}/link1")]
        );
        assert_eq!(
            targets(&world, &format!("{arm}/elbow.physics:body1")),
            [format!("{arm}/link1/link2")]
        );
    }
    let gripper = "/robot/Frame/base_link/left_mount/Arm/link1/link2/wrist/Gripper";
    assert_eq!(
        targets(&world, &format!("{gripper}.dimos:test:collider")),
        [format!("{gripper}/collision")]
    );
    // The root's mount prims keep their own type and transform.
    assert!(matches!(
        world.try_field(&path("/robot/Frame/base_link/left_mount"), "typeName").ok().flatten().map(|v| v.into_owned()),
        Some(vt::Value::Token(token)) if token.as_str() == "Xform"
    ));
}

#[test]
fn a_part_whose_mount_is_missing_waits() {
    let parts = served();
    let inputs: Vec<(&str, &[u8])> = parts
        .iter()
        .filter(|(namespace, _)| *namespace == "robot" || *namespace == "robot/left_arm/gripper")
        .map(|(namespace, usda)| (*namespace, usda.as_bytes()))
        .collect();
    let composition = match compose(&inputs, None) {
        Ok(Some(composition)) => composition,
        other => panic!("{other:?}"),
    };
    assert!(composition.mounted.is_empty());
    assert_eq!(composition.unplaced, ["robot/left_arm/gripper"]);
}

#[test]
fn two_unrelated_unmounted_parts_are_refused() {
    let parts = served();
    let inputs: Vec<(&str, &[u8])> = parts
        .iter()
        .filter(|(namespace, _)| namespace.ends_with("_arm"))
        .map(|(namespace, usda)| (*namespace, usda.as_bytes()))
        .collect();
    assert!(matches!(
        compose(&inputs, None),
        Err(ComposeError::SeveralRoots(_))
    ));
    // Naming the root resolves it: the other arm waits for a mount nobody offers.
    let composition = match compose(&inputs, Some("robot/left_arm")) {
        Ok(Some(composition)) => composition,
        other => panic!("{other:?}"),
    };
    assert_eq!(composition.unplaced, ["robot/right_arm"]);
}

#[test]
fn the_m20_composes_alone_unchanged() {
    let composition = match compose(&[("", M20.as_slice())], None) {
        Ok(Some(composition)) => composition,
        other => panic!("{other:?}"),
    };
    assert_eq!(composition.root, "");
    let (before, after) = (
        layers::parse(M20.as_slice(), ""),
        layers::parse(composition.usda.as_bytes(), ""),
    );
    let (Ok(before), Ok(after)) = (before, after) else {
        panic!("the M20 does not round trip");
    };
    let frames = |data: &Data| match layers::world_frame_prims(data) {
        Ok(frames) => frames,
        Err(error) => panic!("{error}"),
    };
    assert_eq!(frames(&before), frames(&after));
    assert!(frames(&after).contains_key("M20/base_link/base_link"));
    let specs = |data: &Data| {
        let mut paths: Vec<String> = data
            .spec_paths()
            .iter()
            .map(|p| p.as_str().to_string())
            .collect();
        paths.sort();
        paths
    };
    assert_eq!(specs(&before), specs(&after));
    assert_eq!(layers::asset_paths(&after).unwrap().len(), 17);
}

#[test]
fn parts_serving_the_same_relative_path_point_at_their_own_namespaces() {
    let arm_with_mesh = String::from_utf8_lossy(ARM.as_slice()).replacen(
        "def Xform \"link1\" (\n",
        "def Xform \"link1\" (\n        prepend references = @./files/mesh.usda@\n",
        1,
    );
    let frame_mounts = [
        ("Frame/base_link/left_mount", "left_arm"),
        ("Frame/base_link/right_mount", "right_arm"),
    ];
    let serve = |raw: &[u8], namespace, mounts: &[(&str, &str)]| match common::served_usd(
        raw, namespace, mounts,
    ) {
        Ok(usda) => usda,
        Err(error) => panic!("serving {namespace}: {error}"),
    };
    let parts = [
        ("robot", serve(FRAME.as_slice(), "robot", &frame_mounts)),
        (
            "robot/left_arm",
            serve(arm_with_mesh.as_bytes(), "robot/left_arm", &[]),
        ),
        (
            "robot/right_arm",
            serve(arm_with_mesh.as_bytes(), "robot/right_arm", &[]),
        ),
    ];
    let inputs: Vec<(&str, &[u8])> = parts
        .iter()
        .map(|(namespace, usda)| (*namespace, usda.as_bytes()))
        .collect();
    let composition = match compose(&inputs, None) {
        Ok(Some(composition)) => composition,
        other => panic!("{other:?}"),
    };
    assert_eq!(composition.mounted.len(), 2);
    assert_eq!(
        layers::asset_paths(&parsed(&composition.usda)).unwrap(),
        [
            "robot/left_arm/files/mesh.usda",
            "robot/right_arm/files/mesh.usda"
        ]
    );
}

#[test]
fn assets_inside_dictionaries_and_time_samples_are_named() {
    let usda = r#"#usda 1.0
def Xform "Robot" (
    assetInfo = {
        asset identifier = @files/robot.usda@
    }
)
{
    asset texture.timeSamples = {
        0: @files/day.png@,
        1: @files/night.png@,
    }
}
"#;
    assert_eq!(
        layers::asset_paths(&parsed(usda)).unwrap(),
        ["files/day.png", "files/night.png", "files/robot.usda"]
    );
}
