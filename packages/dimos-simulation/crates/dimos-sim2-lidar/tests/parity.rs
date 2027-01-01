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

//! The native sweep against a reference cloud for a static WorldState on pushers.usda: the fixtures froze the retired Python LidarSweep's cloud, so a change to the cast shows up here.

use std::path::PathBuf;

use dimos_module::lcm_msgs::sensor_msgs::PointCloud2;
use dimos_module::lcm_msgs::world_msgs::WorldState;
use dimos_sim2_lidar::pattern::AiryScan;
use dimos_sim2_lidar::response::ResponseModel;
use dimos_sim2_lidar::scene_cache;
use dimos_sim2_lidar::sweep::{LidarSweep, LidarSweepConfig};
use dimos_sim2_world::unix_time;
use serde::Deserialize;

#[derive(Deserialize)]
struct Case {
    frame_id: String,
    keep_every: i64,
    scan_hz: f64,
    motion_hz: f64,
    min_range: f64,
    max_range: f64,
    step_ns: i64,
    wall_start_ns: i64,
    sequences: i64,
}

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures")
        .join(name)
}

/// The Airy's beam table, as sim2's lidar module sends it (airy_pattern_fields()).
#[derive(Deserialize)]
struct AiryBeams {
    airy_elevation: Vec<f64>,
    airy_azimuth_offset: Vec<f64>,
    airy_azimuth_steps: i64,
    airy_frame_rate: f64,
}

fn airy(keep_every: i64) -> AiryScan {
    let beams: AiryBeams =
        serde_json::from_str(&std::fs::read_to_string(fixture("airy_beams.json")).unwrap())
            .unwrap();
    AiryScan {
        keep_every,
        elevation: beams.airy_elevation,
        azimuth_offset: beams.airy_azimuth_offset,
        azimuth_steps: beams.airy_azimuth_steps,
        frame_rate: beams.airy_frame_rate,
    }
    .validated()
    .unwrap()
}

fn f32_at(data: &[u8], offset: usize) -> f32 {
    f32::from_le_bytes(data[offset..offset + 4].try_into().unwrap())
}

#[test]
fn the_native_sweep_matches_the_python_sweep_for_a_static_world_state() {
    let case: Case =
        serde_json::from_str(&std::fs::read_to_string(fixture("parity_case.json")).unwrap())
            .unwrap();
    let scene = scene_cache::load(fixture("parity_scene.json").to_str().unwrap()).unwrap();
    let template =
        WorldState::decode(&std::fs::read(fixture("parity_state.lcm")).unwrap()).unwrap();
    let python =
        PointCloud2::decode(&std::fs::read(fixture("parity_python_cloud.lcm")).unwrap()).unwrap();

    let config = LidarSweepConfig {
        frame_id: case.frame_id.clone(),
        world_frame_id: "world".to_string(),
        scan_hz: case.scan_hz,
        motion_hz: case.motion_hz,
        min_range: case.min_range,
        max_range: case.max_range,
        response: ResponseModel::inert(case.max_range),
        seed: 0,
        max_pose_gap_ns: 10_000_000,
        publish_truth: false,
    };
    let pattern = Box::new(airy(case.keep_every));
    let mut sweep = LidarSweep::new(config, pattern, case.step_ns).unwrap();
    let mut native = None;
    for sequence in 0..case.sequences {
        let mut state = template.clone();
        state.sequence = sequence;
        state.timestamp = unix_time(case.wall_start_ns + sequence * case.step_ns);
        if let Some(start) = sweep.due(&state).unwrap() {
            if let Some((raw, _)) = sweep.cast(start, &scene).unwrap() {
                native = Some(raw);
                break;
            }
        }
    }
    let native = native.expect("the native sweep cast within the case's sequences");

    assert_eq!(native.header.frame_id, python.header.frame_id);
    assert_eq!(native.header.stamp, python.header.stamp);
    assert_eq!(native.fields, python.fields);
    assert_eq!(native.point_step, python.point_step);
    assert_eq!(native.width, python.width, "point count");
    assert!(
        native.width > 100,
        "the case must see enough of the scene to mean something"
    );
    let step = native.point_step as usize;
    for point in 0..native.width as usize {
        let base = point * step;
        for axis in 0..3 {
            let (a, b) = (
                f32_at(&native.data, base + 4 * axis),
                f32_at(&python.data, base + 4 * axis),
            );
            // Embree casts float32 rays on both sides; the rest is float64 math in a different order.
            assert!(
                (a - b).abs() < 1e-4,
                "point {point} axis {axis}: {a} vs {b}"
            );
        }
        // offset_time, tag and line are exact.
        assert_eq!(
            native.data[base + 16..base + step],
            python.data[base + 16..base + step],
            "point {point}"
        );
    }
}
