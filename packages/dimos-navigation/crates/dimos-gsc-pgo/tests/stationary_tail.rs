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

//! Stationary tail: standing still, the live handling goes idle.

use std::sync::Arc;

use dimos_gsc_pgo::closure_candidate::ClosureCandidate;
use dimos_gsc_pgo::gsc_pgo::{CloudWithPose, Config, GscPgo, Mode, PoseWithTime};
use dimos_gsc_pgo::mat3::{self, Vec3};

/// A source's answer for the newest keyframe that found no match, so GSC proposes by position (the scheduling under test).
fn answer_newest(pgo: &mut GscPgo) {
    let query_time = pgo.key_poses().last().expect("a keyframe").time;
    pgo.add_closure_candidate(ClosureCandidate {
        ts: query_time,
        source: "test".into(),
        query_time,
        match_time: f64::NAN,
        guess_position: [0.0; 3],
        guess_orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
        guess_covariance: [0.0; 36],
        score: 0.0,
        look_alikes: 0,
        distinctiveness: f64::NAN,
        rank: -1,
        proposed: false,
        guess_yaw: f64::NAN,
        walked: -1,
        inlier_probability: f64::NAN,
        match_map: String::new(),
    });
}

/// A 12 m room (floor, ceiling, 2 m walls) and three pillars, every 0.1 m.
fn room() -> Vec<Vec3> {
    let mut points = Vec::new();
    let steps = |from: f64, to: f64| {
        let step_count = ((to - from) / 0.1).round() as usize;
        (0..=step_count).map(move |step_index| from + step_index as f64 * 0.1)
    };
    for floor_x in steps(-6.0, 6.0) {
        for floor_y in steps(-6.0, 6.0) {
            points.extend([[floor_x, floor_y, 0.0], [floor_x, floor_y, 2.0]]);
        }
    }
    for height in steps(0.0, 2.0) {
        for wall_offset in steps(-6.0, 6.0) {
            points.extend([
                [wall_offset, -6.0, height],
                [wall_offset, 6.0, height],
                [-6.0, wall_offset, height],
                [6.0, wall_offset, height],
            ]);
        }
        for (cx, cy, half) in [(0.0, 0.0, 0.8), (-4.5, 1.5, 0.4), (4.0, -1.0, 0.5)] {
            for edge_offset in steps(-half, half) {
                points.extend([
                    [cx + edge_offset, cy - half, height],
                    [cx + edge_offset, cy + half, height],
                    [cx - half, cy + edge_offset, height],
                    [cx + half, cy + edge_offset, height],
                ]);
            }
        }
    }
    points
}

/// The scan at `at` heading `yaw`, timed `time`.
fn scan(world: &[Vec3], yaw: f64, at: Vec3, time: f64) -> CloudWithPose {
    let to_body = mat3::transpose(&mat3::rot_z(yaw));
    let cloud: Vec<[f32; 3]> = world
        .iter()
        .filter(|point| mat3::norm(&mat3::sub(point, &at)) < 8.0)
        .map(|point| {
            mat3::mat_vec(&to_body, &mat3::sub(point, &at)).map(|component| component as f32)
        })
        .collect();
    let mut pose = PoseWithTime::new(mat3::rot_z(yaw), at);
    pose.set_time(time.floor() as i32, (time.fract() * 1e9).round() as u32);
    CloudWithPose {
        cloud: Some(Arc::new(cloud)),
        pose,
    }
}

/// Repeated scans the idle test stands still for at most (5 minutes of data at 10 Hz).
const MAX_IDLE_TAIL_SCANS: usize = 3000;

/// Three laps of the 6 m square, 0.1 m a scan, live.
fn walk(pgo: &mut GscPgo, world: &[Vec3]) -> (f64, Vec3, f64) {
    let corners: [[f64; 2]; 5] = [
        [-3.0, -3.0],
        [3.0, -3.0],
        [3.0, 3.0],
        [-3.0, 3.0],
        [-3.0, -3.0],
    ];
    let mut time = 0.0;
    let mut last = (0.0, [-3.0, -3.0, 0.5], 0.0);
    for leg in corners.windows(2).cycle().take(3 * 4) {
        let (start_corner, end_corner) = (leg[0], leg[1]);
        let yaw = (end_corner[1] - start_corner[1]).atan2(end_corner[0] - start_corner[0]);
        for step_index in 0..=60 {
            let fraction = step_index as f64 / 60.0;
            let at = [
                start_corner[0] + fraction * (end_corner[0] - start_corner[0]),
                start_corner[1] + fraction * (end_corner[1] - start_corner[1]),
                0.5,
            ];
            let keyframe = pgo.add_key_pose(&scan(world, yaw, at, time));
            if keyframe {
                answer_newest(pgo);
                pgo.step_closure_search(false);
                pgo.update();
            }
            last = (yaw, at, time);
            time += 0.1;
        }
    }
    last
}

#[test]
fn standing_still_starts_no_fast_match_and_goes_idle() {
    let world = room();
    // live; the test is about scheduling, so no occupancy gate
    let mut pgo = GscPgo::new(Config {
        mode: Mode::Fast,
        closure_min_occupancy: 0,
        ..Config::default()
    });
    let (solve_finished, solve_finished_events) = std::sync::mpsc::channel();
    pgo.notify_when_solved(move || {
        let _ = solve_finished.send(());
    });
    let (yaw, at, mut time) = walk(&mut pgo, &world);
    let before = pgo.fast_matches_dispatched();
    assert!(before > 0, "the walk started no fast match");
    // solves the walk already finished are not waited on again
    solve_finished_events.try_iter().count();
    let mut idle = false;
    for _ in 0..MAX_IDLE_TAIL_SCANS {
        time += 0.1;
        if pgo.add_key_pose(&scan(&world, yaw, at, time)) {
            answer_newest(&mut pgo);
            pgo.step_closure_search(false);
        }
        pgo.update();
        if pgo.solve_idle() {
            idle = true;
            break;
        }
        // a solve is running: sleep until it finishes, then land it
        if pgo.solve_started().is_some() {
            solve_finished_events.recv().expect("solve thread hung up");
            pgo.wait_for_solve();
        }
    }
    assert!(idle, "the solve never went idle");
    assert_eq!(
        pgo.fast_matches_dispatched() - before,
        0,
        "fast matches started while standing still"
    );
}
