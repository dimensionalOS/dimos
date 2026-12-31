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

//! An analytic, self-contained check of the whole pipeline (sampling, sweep scheduling, ray cast, PointCloud2 encoding): a lidar straight above an infinite ground plane must see the ground at exactly its height, for a fixed, static WorldState (the same scenario the native-vs-Python parity check uses).

use dimos_module::lcm_msgs::world_msgs::WorldState;
use dimos_sim2_lidar::pattern::{Rays, ScanPattern};
use dimos_sim2_lidar::response::ResponseModel;
use dimos_sim2_lidar::scene_cache::LoadedScene;
use dimos_sim2_lidar::sweep::{LidarSweep, LidarSweepConfig};
use dimos_sim2_world::{named_world_state, unix_time, NamedCbor};
use sim2_ray_scene::scene::Scene;

/// One ray, straight down in the sensor frame, fired once a sweep.
struct StraightDown;

impl ScanPattern for StraightDown {
    fn rays(&self, _start_ns: i64, _duration_ns: i64) -> Rays {
        Rays {
            directions: vec![[0.0, 0.0, -1.0]],
            offsets_ns: vec![0],
            lines: vec![0],
        }
    }
}

fn ground_plane_scene() -> LoadedScene {
    LoadedScene {
        scene: Scene {
            fixed: None,
            bodies: Vec::new(),
            planes: vec![[0.0, 0.0, 0.0]], // unbounded, z = 0 in world frame
            rounded: Vec::new(),
        },
        scene_revision: 1,
        excluded_bodies: Vec::new(),
        body_paths: Vec::new(),
        plane_bodies: vec![None],
        rounded_bodies: Vec::new(),
        plane_local: vec![(
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        )],
        rounded_local: Vec::new(),
    }
}

fn lidar_at_height(sequence: i64, height: f64) -> WorldState {
    let template = WorldState {
        sequence,
        timestamp: unix_time(1_700_000_000_000_000_000),
        model_revision: 12345,
        ..Default::default()
    };
    #[rustfmt::skip]
    let row = [
        0.0, 0.0, height, // position
        0.0, 0.0, 0.0, 1.0, // identity orientation
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, // velocity/acceleration
    ];
    named_world_state(
        &template,
        &["lidar"],
        &[row],
        &[],
        &[],
        Vec::<NamedCbor>::new(),
        None,
    )
    .expect("a well-formed fixture")
}

#[test]
fn a_lidar_above_a_ground_plane_sees_it_at_exactly_its_height() {
    let height = 2.0;
    let scene = ground_plane_scene();
    let config = LidarSweepConfig {
        frame_id: "lidar".to_string(),
        world_frame_id: "world".to_string(),
        scan_hz: 10.0,
        motion_hz: 200.0,
        min_range: 0.05,
        max_range: 40.0,
        response: ResponseModel::inert(40.0),
        seed: 0,
        max_pose_gap_ns: 10_000_000,
        publish_truth: true,
    };
    // 1 ms steps (a 1 kHz controller), as the sim's sequence counts them.
    let step_ns = 1_000_000;
    let mut sweep = LidarSweep::new(config, Box::new(StraightDown), step_ns).unwrap();

    let mut result = None;
    for sequence in 0..=200 {
        let state = lidar_at_height(sequence, height);
        if let Some(start) = sweep.due(&state).unwrap() {
            result = sweep.cast(start, &scene).unwrap();
            if result.is_some() {
                break;
            }
        }
    }
    let (raw, world) = result.expect("a sweep became due and cast within 200 steps");

    assert_eq!(raw.width, 1, "one ray fired, one point back");
    let point: [f32; 3] = [
        f32::from_le_bytes(raw.data[0..4].try_into().unwrap()),
        f32::from_le_bytes(raw.data[4..8].try_into().unwrap()),
        f32::from_le_bytes(raw.data[8..12].try_into().unwrap()),
    ];
    assert!((point[0]).abs() < 1e-5);
    assert!((point[1]).abs() < 1e-5);
    assert!((point[2] + height as f32).abs() < 1e-4, "{point:?}");

    let world = world.expect("publish_truth was set");
    let world_point: [f32; 3] = [
        f32::from_le_bytes(world.data[0..4].try_into().unwrap()),
        f32::from_le_bytes(world.data[4..8].try_into().unwrap()),
        f32::from_le_bytes(world.data[8..12].try_into().unwrap()),
    ];
    assert!(
        world_point[0].abs() < 1e-5 && world_point[1].abs() < 1e-5 && world_point[2].abs() < 1e-4
    );
}
