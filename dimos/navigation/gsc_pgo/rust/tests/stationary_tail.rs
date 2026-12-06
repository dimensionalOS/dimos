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

//! Stationary tail: standing still, the live handling goes idle; stepping the closure search every scan never does.

use std::sync::Arc;

use dimos_gsc_pgo::gsc_pgo::{CloudWithPose, Config, GscPgo, Mode, PoseWithTime};
use dimos_gsc_pgo::mat3::{self, Vec3};

/// A 12 m room (floor, ceiling, 2 m walls) and three pillars, every 0.1 m.
fn room() -> Vec<Vec3> {
    let mut points = Vec::new();
    let steps = |from: f64, to: f64| {
        let n = ((to - from) / 0.1).round() as usize;
        (0..=n).map(move |i| from + i as f64 * 0.1)
    };
    for x in steps(-6.0, 6.0) {
        for y in steps(-6.0, 6.0) {
            points.extend([[x, y, 0.0], [x, y, 2.0]]);
        }
    }
    for z in steps(0.0, 2.0) {
        for s in steps(-6.0, 6.0) {
            points.extend([[s, -6.0, z], [s, 6.0, z], [-6.0, s, z], [6.0, s, z]]);
        }
        for (cx, cy, half) in [(0.0, 0.0, 0.8), (-4.5, 1.5, 0.4), (4.0, -1.0, 0.5)] {
            for s in steps(-half, half) {
                points.extend([
                    [cx + s, cy - half, z],
                    [cx + s, cy + half, z],
                    [cx - half, cy + s, z],
                    [cx + half, cy + s, z],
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
        .filter(|p| mat3::norm(&mat3::sub(p, &at)) < 8.0)
        .map(|p| mat3::mat_vec(&to_body, &mat3::sub(p, &at)).map(|v| v as f32))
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
/// Repeated scans the every-scan test stands still for (10 s of data at 10 Hz).
const EVERY_SCAN_TAIL_SCANS: usize = 100;

/// Three laps of the 6 m square, 0.1 m a scan, live (`Mode::Fast`) or lockstep (`Mode::Deterministic`, as pgo-eval replays).
fn walk(pgo: &mut GscPgo, world: &[Vec3], lockstep: bool) -> (f64, Vec3, f64) {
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
        let (a, b) = (leg[0], leg[1]);
        let yaw = (b[1] - a[1]).atan2(b[0] - a[0]);
        for i in 0..=60 {
            let f = i as f64 / 60.0;
            let at = [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), 0.5];
            let keyframe = pgo.add_key_pose(&scan(world, yaw, at, time));
            if lockstep {
                if keyframe {
                    pgo.search_for_closure_pairs();
                }
                pgo.wait_for_due_solve();
            } else if keyframe {
                pgo.step_closure_search(false);
                pgo.update();
            }
            last = (yaw, at, time);
            time += 0.1;
        }
    }
    last
}

/// A pgo for the room in `mode`; the room's sparse scans fill little of the descriptor, and the test is about scheduling.
fn room_pgo(mode: Mode) -> GscPgo {
    let mut pgo = GscPgo::new(Config {
        mode,
        closure_min_occupancy: 0,
        ..Config::default()
    });
    pgo.set_wait_for_due_jobs(mode == Mode::Deterministic);
    pgo
}

#[test]
fn standing_still_starts_no_fast_match_and_goes_idle() {
    let world = room();
    let mut pgo = room_pgo(Mode::Fast);
    let (solve_finished, solve_finished_events) = std::sync::mpsc::channel();
    pgo.notify_when_solved(move || {
        let _ = solve_finished.send(());
    });
    let (yaw, at, mut time) = walk(&mut pgo, &world, false);
    let before = pgo.fast_matches_dispatched();
    assert!(before > 0, "the walk started no fast match");
    // solves the walk already finished are not waited on again
    solve_finished_events.try_iter().count();
    let mut idle = false;
    for _ in 0..MAX_IDLE_TAIL_SCANS {
        time += 0.1;
        if pgo.add_key_pose(&scan(&world, yaw, at, time)) {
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

#[test]
fn a_closure_search_step_on_every_repeated_scan_keeps_starting_fast_matches() {
    let world = room();
    let mut pgo = room_pgo(Mode::Deterministic);
    let (yaw, at, mut time) = walk(&mut pgo, &world, true);
    let before = pgo.fast_matches_dispatched();
    assert!(before > 0, "the walk started no fast match");
    for _ in 0..EVERY_SCAN_TAIL_SCANS {
        time += 0.1;
        pgo.add_key_pose(&scan(&world, yaw, at, time));
        pgo.search_for_closure_pairs();
        pgo.wait_for_due_solve();
    }
    let started = pgo.fast_matches_dispatched() - before;
    assert!(started > 1, "{started} fast matches started standing still");
}
