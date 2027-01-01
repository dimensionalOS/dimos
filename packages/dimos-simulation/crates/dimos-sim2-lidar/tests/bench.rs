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

//! Per-sweep time of the native sweep on the parity case (opt-in: cargo test --release --test bench -- --ignored --nocapture); tests/parity.rs's case, the Airy's keep_every from SIM2_LIDAR_BENCH_KEEP_EVERY (M20 default 2).

use std::path::PathBuf;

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
    scan_hz: f64,
    motion_hz: f64,
    min_range: f64,
    max_range: f64,
    step_ns: i64,
    wall_start_ns: i64,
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

#[test]
#[ignore]
fn native_sweep_time() {
    let case: Case =
        serde_json::from_str(&std::fs::read_to_string(fixture("parity_case.json")).unwrap())
            .unwrap();
    let scene = scene_cache::load(fixture("parity_scene.json").to_str().unwrap()).unwrap();
    let template =
        WorldState::decode(&std::fs::read(fixture("parity_state.lcm")).unwrap()).unwrap();
    let keep_every: i64 =
        std::env::var("SIM2_LIDAR_BENCH_KEEP_EVERY").map_or(2, |v| v.parse().unwrap());
    let sweeps: usize = std::env::var("SIM2_LIDAR_BENCH_SWEEPS").map_or(50, |v| v.parse().unwrap());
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
    let mut sweep = LidarSweep::new(config, Box::new(airy(keep_every)), case.step_ns).unwrap();
    let mut times = Vec::new();
    let mut points = 0;
    let mut sequence = 0;
    while times.len() < sweeps {
        let mut state = template.clone();
        state.sequence = sequence;
        state.timestamp = unix_time(case.wall_start_ns + sequence * case.step_ns);
        sequence += 1;
        if let Some(start) = sweep.due(&state).unwrap() {
            let began = std::time::Instant::now();
            let cloud = sweep.cast(start, &scene).unwrap();
            times.push(began.elapsed().as_secs_f64());
            points = cloud.map_or(0, |(raw, _)| raw.width);
        }
    }
    times.remove(0);
    times.sort_by(f64::total_cmp);
    println!(
        "native keep_every={keep_every}: {:.2} ms/sweep median wall, {points} points",
        1000.0 * times[times.len() / 2]
    );
}
