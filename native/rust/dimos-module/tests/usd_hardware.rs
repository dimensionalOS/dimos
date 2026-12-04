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

//! The Rust port of HardwareModule's USD handling answers as Python does, for every case in tests/fixtures/usd_hardware/<case>/golden.json.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use dimos_module::usd::hardware::{Hardware, HardwareUsd, TfEdge};
use openusd::sdf;
use serde_json::Value;

// Float32 values in the USDs (quatf, point3f) round differently through Python's rpy round trip.
const TOLERANCE: f64 = 1e-6;
// Python's resolve_usd_assets anchors a URL as if it were a relative file, so its HardwareFiles refuses it; the port leaves URLs alone.
const PYTHON_ANCHORS_URLS: &str = "skel_url";

// Read when the test runs, as cargo (and the nix test run) sets it, since the build's own checkout may be gone by then.
fn fixtures() -> PathBuf {
    let crate_dir =
        std::env::var_os("CARGO_MANIFEST_DIR").expect("the test runner sets CARGO_MANIFEST_DIR");
    Path::new(&crate_dir).join("tests/fixtures/usd_hardware")
}

fn pairs(value: &Value) -> Vec<(String, String)> {
    value
        .as_object()
        .map(|object| {
            object
                .iter()
                .map(|(key, value)| (key.clone(), value.as_str().unwrap().to_string()))
                .collect()
        })
        .unwrap_or_default()
}

fn strings(value: &Value) -> Vec<String> {
    value
        .as_array()
        .unwrap()
        .iter()
        .map(|item| item.as_str().unwrap().to_string())
        .collect()
}

fn floats(value: &Value) -> Vec<f64> {
    value
        .as_array()
        .unwrap()
        .iter()
        .map(|item| item.as_f64().unwrap())
        .collect()
}

fn edge_matches(edge: &TfEdge, expected: &Value) -> bool {
    let expected = expected.as_array().unwrap();
    edge.parent == expected[0].as_str().unwrap()
        && edge.child == expected[1].as_str().unwrap()
        && close(&edge.translation, &floats(&expected[2]))
        && close(&edge.rotation, &floats(&expected[3]))
}

fn close(actual: &[f64], expected: &[f64]) -> bool {
    actual.len() == expected.len()
        && actual
            .iter()
            .zip(expected)
            .all(|(a, b)| (a - b).abs() < TOLERANCE)
}

/// Every spec and field of a USDA layer, so two exports of one layer compare equal whatever their formatting.
fn specs(usda: &str) -> BTreeMap<String, BTreeMap<String, String>> {
    let layer =
        sdf::Layer::from_bytes("compare", usda.as_bytes().to_vec()).expect("the layer parses");
    let data = layer.data();
    data.spec_paths()
        .into_iter()
        .map(|path| {
            let fields = data
                .list_fields(&path)
                .unwrap_or_default()
                .into_iter()
                .map(|field| {
                    let value = data
                        .try_field(&path, &field)
                        .ok()
                        .flatten()
                        .map(|value| format!("{:?}", value.as_ref()));
                    (field, value.unwrap_or_default())
                })
                .collect();
            (path.as_str().to_string(), fields)
        })
        .collect()
}

fn same_layer(actual: &str, expected: &str) -> std::result::Result<(), String> {
    let (actual, expected) = (specs(actual), specs(expected));
    if actual == expected {
        return Ok(());
    }
    let mut differences = Vec::new();
    for path in actual
        .keys()
        .chain(expected.keys())
        .collect::<BTreeSet<_>>()
    {
        if actual.get(path) != expected.get(path) {
            differences.push(format!(
                "{path}: rust {:?} != python {:?}",
                actual.get(path),
                expected.get(path)
            ));
        }
    }
    Err(differences.join("; "))
}

/// The mismatches of one case, each naming what differs.
fn compare(case: &Value) -> Vec<String> {
    let name = case["name"].as_str().unwrap();
    let root = fixtures().join(name);
    let rooted = |text: &str| text.replace("{root}", &root.to_string_lossy());
    let expect = &case["expect"];
    let usd = match case["inline"].as_str() {
        Some(text) => HardwareUsd::from_layer(text, None),
        None => HardwareUsd::from_file(root.join(case["usd"].as_str().unwrap())),
    }
    .expect("the USD opens");
    let hardware = Hardware {
        usd,
        usd_hashes: pairs(&case["usd_hashes"]).into_iter().collect(),
        tf_frames_local: pairs(&case["local"]),
        mounts: pairs(&case["mounts"]),
        namespace: case["namespace"].as_str().unwrap().to_string(),
        attached_to: case["attached_to"].as_str().map(str::to_string),
    };
    let mut mismatches = Vec::new();
    let mut check = |what: &str, same: bool, detail: String| {
        if !same {
            mismatches.push(format!("{what}: {detail}"));
        }
    };

    let top = hardware.usd.top_frame().unwrap();
    check("top_frame", top == expect["top_frame"], top.to_string());
    let tf_usd = hardware.tf_usd();
    let frames: Vec<String> = tf_usd.tf_frames().unwrap().into_iter().collect();
    check(
        "tf_frames",
        frames == strings(&expect["tf_frames"]),
        format!("{frames:?}"),
    );
    let edges: Vec<Vec<String>> = tf_usd
        .tf_edges()
        .unwrap()
        .into_iter()
        .map(|(p, c)| vec![p, c])
        .collect();
    let expected_edges: Vec<Vec<String>> = expect["tf_edges"]
        .as_array()
        .unwrap()
        .iter()
        .map(strings)
        .collect();
    check("tf_edges", edges == expected_edges, format!("{edges:?}"));
    let statics = tf_usd.static_transforms().unwrap();
    let expected_statics = expect["static_transforms"].as_array().unwrap();
    let same_statics = statics.len() == expected_statics.len()
        && statics
            .iter()
            .zip(expected_statics)
            .all(|(edge, expected)| edge_matches(edge, expected));
    check("static_transforms", same_statics, format!("{statics:?}"));
    let ids = hardware.frame_ids().unwrap();
    let expected_ids: BTreeMap<String, String> = pairs(&expect["frame_ids"]).into_iter().collect();
    check("frame_ids", ids == expected_ids, format!("{ids:?}"));
    let edge_ids: Vec<Vec<String>> = hardware
        .edge_ids(&[])
        .unwrap()
        .into_iter()
        .map(|(p, c)| vec![p, c])
        .collect();
    let expected_edge_ids: Vec<Vec<String>> = expect["edge_ids"]
        .as_array()
        .unwrap()
        .iter()
        .map(strings)
        .collect();
    check(
        "edge_ids",
        edge_ids == expected_edge_ids,
        format!("{edge_ids:?}"),
    );
    let mount = hardware.mount_edge().unwrap();
    let same_mount = match (&mount, &expect["mount_edge"]) {
        (None, Value::Null) => true,
        (Some(edge), expected) if !expected.is_null() => edge_matches(edge, expected),
        _ => false,
    };
    check("mount_edge", same_mount, format!("{mount:?}"));
    let statics_with_ids = hardware.static_edges().unwrap();
    check(
        "static_edges",
        statics_with_ids.len() == statics.len() + usize::from(mount.is_some()),
        format!("{statics_with_ids:?}"),
    );

    if let Some(hashed) = expect["hashed_usd"].as_str() {
        let usda = hardware.base_usd().unwrap().usda().unwrap();
        if let Err(difference) = same_layer(&usda, hashed) {
            check("hashed_usd", false, difference);
        }
    }
    let problems = hardware.skeleton_problems().unwrap();
    let expected_problems: Vec<String> = strings(&expect["skeleton_problems"])
        .iter()
        .map(|p| rooted(p))
        .collect();
    check(
        "skeleton_problems",
        problems == expected_problems,
        format!("{problems:#?}"),
    );
    if let Some(report) = expect["skeleton_report"].as_str() {
        let actual = hardware.skeleton_report(&problems);
        check("skeleton_report", actual == rooted(report), actual.clone());
    }

    let files = hardware.files();
    match (&files, expect["files"]["error"].as_str()) {
        (Err(error), Some(expected)) => {
            check("files", error.0 == rooted(expected), error.0.clone())
        }
        (Ok(_), Some(_)) if name == PYTHON_ANCHORS_URLS => {}
        (Ok(files), None) => {
            let uris: BTreeMap<String, String> = files
                .files()
                .iter()
                .map(|(uri, path)| (uri.clone(), path.to_string_lossy().into_owned()))
                .collect();
            let expected_uris: BTreeMap<String, String> = pairs(&expect["files"]["uris"])
                .into_iter()
                .map(|(uri, path)| (uri, rooted(&path)))
                .collect();
            check("files.uris", uris == expected_uris, format!("{uris:?}"));
            let usda = String::from_utf8(files.root_usda().to_vec()).unwrap();
            if let Err(difference) =
                same_layer(&usda, expect["files"]["root_usda"].as_str().unwrap())
            {
                check("files.root_usda", false, difference);
            }
        }
        (actual, expected) => check(
            "files",
            false,
            format!("rust {actual:?}, python {expected:?}"),
        ),
    }
    mismatches
}

#[test]
fn every_case_answers_as_python_does() {
    let mut cases: Vec<PathBuf> = std::fs::read_dir(fixtures())
        .unwrap()
        .map(|entry| entry.unwrap().path().join("golden.json"))
        .filter(|golden| golden.is_file())
        .collect();
    cases.sort();
    assert!(
        !cases.is_empty(),
        "no golden.json under {}",
        fixtures().display()
    );
    let mut failures = Vec::new();
    for golden in cases {
        let case: Value = serde_json::from_str(&std::fs::read_to_string(&golden).unwrap()).unwrap();
        let case = &case;
        let name = case["name"].as_str().unwrap();
        let mismatches = compare(case);
        println!(
            "{name}: {}",
            if mismatches.is_empty() {
                "matches".to_string()
            } else {
                mismatches.join(" | ")
            }
        );
        if !mismatches.is_empty() {
            failures.push(name.to_string());
        }
    }
    assert!(
        failures.is_empty(),
        "cases that differ from Python: {failures:?}"
    );
}

#[test]
fn a_url_is_left_alone_and_the_files_beside_it_are_provided() {
    let root = fixtures().join(PYTHON_ANCHORS_URLS);
    let hardware = Hardware {
        usd: HardwareUsd::from_file(root.join("robot.usda")).unwrap(),
        usd_hashes: BTreeMap::new(),
        tf_frames_local: Vec::new(),
        mounts: Vec::new(),
        namespace: String::new(),
        attached_to: None,
    };
    let files = hardware.files().unwrap();
    let uris: Vec<&str> = files.files().keys().map(String::as_str).collect();
    assert_eq!(
        uris,
        ["files/materials.usda", "files/mesh.usda", "files/skin.png"]
    );
    assert!(String::from_utf8_lossy(files.root_usda())
        .contains("@omniverse://localhost/Robot/arm.usd@"));
}

#[test]
fn a_reply_is_the_whole_file_or_empty_for_what_it_does_not_provide() {
    let root = fixtures().join("skel_ok");
    let hardware = Hardware {
        usd: HardwareUsd::from_file(root.join("robot.usda")).unwrap(),
        usd_hashes: BTreeMap::new(),
        tf_frames_local: Vec::new(),
        mounts: Vec::new(),
        namespace: "robot".to_string(),
        attached_to: None,
    };
    let files = hardware.files().unwrap();
    assert_eq!(files.reply("root.usda"), files.root_usda());
    assert_eq!(files.announcement().0, "root.usda");
    assert_eq!(files.reply("files/skin.png"), b"png");
    assert!(files.reply("files/nothing.png").is_empty());
    assert!(files.reply("skin.png").is_empty());
}
