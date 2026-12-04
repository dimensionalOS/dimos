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

//! Closure candidates from outside (`closure_candidates = external`) do exactly what the in-process scan context does.

use std::sync::Arc;

use dimos_gsc_pgo::closure_candidate::{candidates_of, ClosureCandidate};
use dimos_gsc_pgo::gsc_pgo::{
    ClosureCandidates, CloudWithPose, Config, GscPgo, Mode, PoseWithTime,
};
use dimos_gsc_pgo::mat3::{self, Vec3};
use dimos_scan_context::index::ScanContextIndex;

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

/// Three laps of a 6 m square, lockstep; `external` indexes each keyframe cloud outside and sends its candidates over the wire.
fn laps(candidates: ClosureCandidates) -> GscPgo {
    let config = Config {
        mode: Mode::Deterministic,
        closure_min_occupancy: 0,
        closure_candidates: candidates,
        ..Config::default()
    };
    let mut outside = ScanContextIndex::new(config.scan_context());
    let n_sectors = config.scan_context().n_sectors;
    let mut pgo = GscPgo::new(config);
    pgo.set_wait_for_due_jobs(true);
    let world = room();
    let corners: [[f64; 2]; 5] = [
        [-3.0, -3.0],
        [3.0, -3.0],
        [3.0, 3.0],
        [-3.0, 3.0],
        [-3.0, -3.0],
    ];
    let mut time = 0.0;
    for leg in corners.windows(2).cycle().take(3 * 4) {
        let (a, b) = (leg[0], leg[1]);
        let yaw = (b[1] - a[1]).atan2(b[0] - a[0]);
        for i in 0..=60 {
            let f = i as f64 / 60.0;
            let at = [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), 0.5];
            if pgo.add_key_pose(&scan(&world, yaw, at, time)) {
                if candidates == ClosureCandidates::External {
                    let cloud = pgo.newest_keyframe_cloud().cloned();
                    outside.add_keyframe(cloud.as_deref().map(|cloud| &cloud[..]));
                    let times: Vec<f64> = pgo.key_poses().iter().map(|kp| kp.time).collect();
                    if let Some(answer) = outside.query_newest() {
                        // the whole walk, as scan-context-offline sends it
                        let matches = answer.walk.matches(usize::MAX);
                        let sent = candidates_of(
                            &answer,
                            &matches,
                            usize::MAX,
                            |k| times[k],
                            n_sectors,
                            "test",
                            time,
                        );
                        for sent in sent {
                            pgo.add_closure_candidate(
                                ClosureCandidate::decode(&sent.encode()).unwrap(),
                            );
                        }
                    }
                }
                pgo.search_for_closure_pairs();
            }
            pgo.wait_for_due_solve();
            time += 0.1;
        }
    }
    pgo.land_remaining_closure_search();
    pgo
}

/// The same proposals, look-alike places, outcomes and solved poses, bit for bit.
#[test]
fn external_candidates_match_the_in_process_index() {
    let (internal, external) = (
        laps(ClosureCandidates::Internal),
        laps(ClosureCandidates::External),
    );
    let searches = |pgo: &GscPgo| -> Vec<(usize, i64, &str, usize, Vec<usize>)> {
        pgo.closure_diagnostics()
            .iter()
            .map(|d| {
                (
                    d.source_id,
                    d.target_id,
                    d.outcome,
                    d.look_alike_places,
                    d.look_alike_keyframes.clone(),
                )
            })
            .collect()
    };
    assert!(
        searches(&internal).iter().any(|s| s.2 == "accepted"),
        "the laps closed no loop: {:?}",
        searches(&internal)
    );
    assert_eq!(searches(&internal), searches(&external));
    let poses = |pgo: &GscPgo| -> Vec<[u64; 3]> {
        pgo.key_poses()
            .iter()
            .map(|kp| kp.translation_global.map(f64::to_bits))
            .collect()
    };
    assert_eq!(poses(&internal), poses(&external));
}
