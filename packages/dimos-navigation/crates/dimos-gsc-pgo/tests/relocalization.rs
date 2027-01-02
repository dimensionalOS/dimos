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

//! Relocalization gating: one false cross-map candidate changes nothing; separated agreeing ones place the premap.

use std::sync::Arc;

use dimos_gsc_pgo::closure_candidate::ClosureCandidate;
use dimos_gsc_pgo::gsc_pgo::{CloudWithPose, Config, GscPgo, Mode, PoseWithTime, PremapTfMode};
use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::relocalization::premap::{Premap, PremapKeyframe, PremapLandmark};
use dimos_gsc_pgo::solve::{Edge, Noise};

/// A 60 m hall (floor, 2 m walls at y = ±5): pillars every 10 m west of x = 0 (look-alike places), unique ones east.
fn hall() -> Vec<Vec3> {
    let mut points = Vec::new();
    let steps = |from: f64, to: f64| {
        let step_count = ((to - from) / 0.1).round() as usize;
        (0..=step_count).map(move |step_index| from + step_index as f64 * 0.1)
    };
    for floor_x in steps(-30.0, 30.0) {
        for floor_y in steps(-5.0, 5.0) {
            points.push([floor_x, floor_y, 0.0]);
        }
    }
    let mut pillars: Vec<(f64, f64, f64)> = Vec::new();
    for period in 0..3 {
        let base_x = -25.0 + 10.0 * period as f64;
        pillars.extend([(base_x, 2.0, 0.5), (base_x + 3.0, -2.5, 0.3)]);
    }
    pillars.extend([
        (3.0, 1.5, 0.4),
        (6.0, -3.0, 0.7),
        (9.5, 2.2, 0.3),
        (14.0, -1.0, 0.5),
        (17.0, 3.1, 0.6),
        (21.0, -2.4, 0.35),
        (25.0, 0.8, 0.45),
        (28.0, -3.5, 0.8),
    ]);
    for height in steps(0.0, 2.0) {
        for floor_x in steps(-30.0, 30.0) {
            points.extend([[floor_x, -5.0, height], [floor_x, 5.0, height]]);
        }
        for (cx, cy, half) in &pillars {
            for edge_offset in steps(-half, *half) {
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

/// The body-frame cloud seen from `at` heading `yaw` (8 m reach).
fn cloud(world: &[Vec3], yaw: f64, at: Vec3) -> Vec<[f32; 3]> {
    let to_body = mat3::transpose(&mat3::rot_z(yaw));
    world
        .iter()
        .filter(|point| mat3::norm(&mat3::sub(point, &at)) < 8.0)
        .map(|point| {
            mat3::mat_vec(&to_body, &mat3::sub(point, &at)).map(|component| component as f32)
        })
        .collect()
}

/// The premap's frame: map <- premap (where the live run's map has it).
fn truth() -> (Mat3, Vec3) {
    (mat3::rot_z(0.6), [7.0, -4.0, 0.3])
}

/// A premap of the hall every 0.5 m along y = 0, posed in its own frame, held by exact odometry edges.
fn premap(world: &[Vec3]) -> Premap {
    let (placement_rotation, placement_translation) = truth();
    let back = mat3::transpose(&placement_rotation);
    let keyframes: Vec<PremapKeyframe> = (0..=112)
        .map(|keyframe_index| {
            let at = [-28.0 + 0.5 * keyframe_index as f64, 0.0, 0.5];
            PremapKeyframe {
                time: 5000.0 + keyframe_index as f64,
                rotation: back,
                position: mat3::mat_vec(&back, &mat3::sub(&at, &placement_translation)),
                cloud: Some(Arc::new(cloud(world, 0.0, at))),
                odometry: None,
            }
        })
        .collect();
    let noise = Noise::from_covariance(&std::array::from_fn(|row| {
        std::array::from_fn(|col| match (row == col, row) {
            (false, _) => 0.0,
            (true, 3 | 4) => 1e-4,
            (true, _) => 1e-6,
        })
    }))
    .unwrap();
    let odometry_edges = keyframes
        .windows(2)
        .enumerate()
        .map(|(window_index, pair)| {
            let from_back = mat3::transpose(&pair[0].rotation);
            Edge::correlated(
                window_index,
                window_index + 1,
                mat3::mat_mul(&from_back, &pair[1].rotation),
                mat3::mat_vec(&from_back, &mat3::sub(&pair[1].position, &pair[0].position)),
                noise,
            )
        })
        .collect();
    Premap {
        name: "v1".into(),
        keyframes,
        odometry_edges,
        ..Premap::default()
    }
}

/// A cross-map candidate: the live keyframe at `query_time` looks like premap keyframe `target`, Scan Context's heading from the live body to the premap's at `guess_yaw`.
fn cross_map(query_time: f64, target: usize, guess_yaw: f64) -> ClosureCandidate {
    ClosureCandidate {
        ts: query_time,
        source: "test".into(),
        query_time,
        match_time: 5000.0 + target as f64,
        guess_position: [0.0; 3],
        guess_orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
        guess_covariance: [0.0; 36],
        score: 0.9,
        look_alikes: 0,
        distinctiveness: f64::NAN,
        rank: -1,
        proposed: true,
        guess_yaw,
        walked: -1,
        inlier_probability: f64::NAN,
        match_map: "v1".into(),
    }
}

/// Walk the hall west to east (exact odometry); at each live x in `candidates`, a cross-map candidate onto the premap keyframe at x + offset.
fn walk(candidates: &[(f64, f64)], tf_mode: PremapTfMode) -> GscPgo {
    walk_heading(candidates, tf_mode, 0.0)
}

/// `walk` with the live robot's body turned by `live_yaw` (the premap's keyframes face along x).
fn walk_heading(candidates: &[(f64, f64)], tf_mode: PremapTfMode, live_yaw: f64) -> GscPgo {
    let world = hall();
    let config = Config {
        mode: Mode::Deterministic,
        premap_tf_mode: tf_mode,
        ..Config::default()
    };
    let mut pgo = GscPgo::new(config);
    pgo.set_wait_for_due_jobs(true);
    pgo.load_premap(premap(&world));
    let mut sent = vec![false; candidates.len()];
    for step_index in 0..=560 {
        let current_x = -28.0 + 0.1 * step_index as f64;
        let time = 0.1 * step_index as f64;
        let at = [current_x, 0.0, 0.5];
        let mut pose = PoseWithTime::new(mat3::rot_z(live_yaw), at);
        pose.set_time(time.floor() as i32, (time.fract() * 1e9).round() as u32);
        let scan = CloudWithPose {
            cloud: Some(Arc::new(cloud(&world, live_yaw, at))),
            pose,
        };
        if pgo.add_key_pose(&scan) {
            let kf_time = pgo.key_poses().last().unwrap().time;
            for (candidate_index, &(live_x, offset)) in candidates.iter().enumerate() {
                if !sent[candidate_index] && current_x >= live_x {
                    sent[candidate_index] = true;
                    let target = ((current_x + offset + 28.0) / 0.5).round() as usize;
                    // premap heading minus live heading, as Scan Context's yaw_from_shift gives it
                    pgo.add_closure_candidate(cross_map(kf_time, target, -live_yaw));
                }
            }
            pgo.search_for_closure_pairs();
        }
        pgo.wait_for_due_solve();
    }
    pgo.land_remaining_closure_search();
    pgo.finish();
    pgo
}

fn poses(pgo: &GscPgo) -> Vec<[u64; 6]> {
    pgo.key_poses()
        .iter()
        .map(|kp| {
            let [translation_x, translation_y, translation_z] =
                kp.translation_global.map(f64::to_bits);
            let rotation = kp.rotation_global;
            [
                translation_x,
                translation_y,
                translation_z,
                rotation[0][0].to_bits(),
                rotation[0][1].to_bits(),
                rotation[1][0].to_bits(),
            ]
        })
        .collect()
}

/// One false cross-map candidate (a look-alike 10 m off that ICP fits) stays a hypothesis: no placement, no tf, live map bit-identical.
#[test]
fn one_false_cross_map_candidate_changes_nothing() {
    let baseline = walk(&[], PremapTfMode::PremapOnly);
    let with_false = walk(&[(-20.0, 10.0)], PremapTfMode::PremapOnly);
    let outcomes: Vec<&str> = with_false
        .relocalization_events()
        .iter()
        .map(|event| event.outcome)
        .collect();
    assert_eq!(
        outcomes,
        vec!["hypothesis"],
        "the look-alike fits but stays a hypothesis"
    );
    assert!(with_false.premap_placement().is_none());
    assert!(with_false.premap_transforms("map", "world").is_empty());
    assert_eq!(poses(&baseline), poses(&with_false));
    assert_eq!(
        baseline.translation_offset().map(f64::to_bits),
        with_false.translation_offset().map(f64::to_bits)
    );
    assert_eq!(
        baseline
            .rotation_offset()
            .map(|rotation| rotation.map(f64::to_bits)),
        with_false
            .rotation_offset()
            .map(|rotation| rotation.map(f64::to_bits))
    );
}

/// Separated right fits agree and place the premap (the false one left out), a later one passes the yank gate, both tf modes publish.
#[test]
fn separated_agreeing_cross_map_fits_place_the_premap() {
    let candidates = [(-20.0, 10.0), (2.0, 0.0), (12.0, 0.0), (22.0, 0.0)];
    let pgo = walk(&candidates, PremapTfMode::PremapOnly);
    let events: Vec<(&str, usize)> = pgo
        .relocalization_events()
        .iter()
        .map(|event| (event.outcome, event.source))
        .collect();
    let outcome_count = |outcome: &str| events.iter().filter(|event| event.0 == outcome).count();
    assert_eq!(outcome_count("hypothesis"), 3, "{events:?}");
    assert_eq!(outcome_count("anchor"), 2, "{events:?}");
    assert_eq!(outcome_count("accepted"), 1, "{events:?}");
    let placement = pgo.premap_placement().expect("placed");
    let (rotation, translation) = truth();
    let error = mat3::norm(&mat3::sub(&placement.translation, &translation));
    let yaw_error = mat3::angular_distance(&placement.rotation, &rotation);
    assert!(
        error < 0.05 && yaw_error < 0.5f64.to_radians(),
        "{error} m, {yaw_error} rad"
    );
    // the live map: keyframe 0 where it started, the rest on the exact odometry
    let first = pgo.key_poses().get(0);
    assert_eq!(first.translation_global, [-28.0, 0.0, 0.5]);
    let worst = pgo
        .key_poses()
        .iter()
        .map(|kp| mat3::norm(&mat3::sub(&kp.translation_global, &kp.translation_local)))
        .fold(0.0, f64::max);
    assert!(worst < 0.02, "the live map moved {worst} m");
    // every premap keyframe solved where it is in the map
    let premap_worst = pgo
        .premap_map_poses()
        .unwrap()
        .iter()
        .zip(&pgo.premap().unwrap().keyframes)
        .map(|((_, solved), keyframe)| {
            let true_position =
                mat3::add(&mat3::mat_vec(&rotation, &keyframe.position), &translation);
            mat3::norm(&mat3::sub(solved, &true_position))
        })
        .fold(0.0, f64::max);
    assert!(
        premap_worst < 0.05,
        "premap keyframes off by {premap_worst} m"
    );
    // tf, premap_only: map -> map/v1 at the placement
    let tf = pgo.premap_transforms("map", "world");
    assert_eq!(tf.len(), 1);
    assert_eq!((tf[0].0.as_str(), tf[0].1.as_str()), ("map", "map/v1"));
    assert_eq!(tf[0].3, placement.translation);
    // tf, relocalization_module: world -> map/v1 at the first placement, world -> map the correction since
    let module = walk(&candidates, PremapTfMode::RelocalizationModule);
    let tf = module.premap_transforms("map", "world");
    let frames: Vec<(&str, &str)> = tf
        .iter()
        .map(|transform| (transform.0.as_str(), transform.1.as_str()))
        .collect();
    assert_eq!(frames, vec![("world", "map/v1"), ("world", "map")]);
    let module_placement = module.premap_placement().unwrap();
    assert_eq!(tf[0].3, module_placement.first_translation);
    // map seen from world, then the premap seen from map, is the premap seen from world
    let premap_in_world = mat3::add(
        &mat3::mat_vec(&tf[1].2, &module_placement.translation),
        &tf[1].3,
    );
    assert!(mat3::norm(&mat3::sub(&premap_in_world, &tf[0].3)) < 1e-9);
}

/// A live robot turned 90 degrees from the premap's keyframes still places the premap: the cross-map fit starts at the matched heading, not opposite it.
#[test]
fn a_turned_live_robot_places_the_premap() {
    let candidates = [(2.0, 0.0), (12.0, 0.0), (22.0, 0.0)];
    let pgo = walk_heading(
        &candidates,
        PremapTfMode::PremapOnly,
        std::f64::consts::FRAC_PI_2,
    );
    let placement = pgo.premap_placement().expect("placed");
    let (rotation, translation) = truth();
    let error = mat3::norm(&mat3::sub(&placement.translation, &translation));
    let yaw_error = mat3::angular_distance(&placement.rotation, &rotation);
    assert!(
        error < 0.05 && yaw_error < 0.5f64.to_radians(),
        "{error} m, {yaw_error} rad"
    );
}

/// Tags fixed in the hall (id, world xy at 1 m height): far enough apart that each is its own place.
const TAGS: [(u64, [f64; 2]); 3] = [(21, [-20.0, 3.0]), (30, [0.0, -3.0]), (31, [20.0, 3.0])];

/// Walk the hall with no cross-map candidate at all, sighting each tag (body frame, 5 cm sd) once level with it.
fn walk_with_tags(premap_tags: &[u64]) -> GscPgo {
    let world = hall();
    let config = Config {
        mode: Mode::Deterministic,
        ..Config::default()
    };
    let mut pgo = GscPgo::new(config);
    pgo.set_wait_for_due_jobs(true);
    let mut with_tags = premap(&world);
    let (placement_rotation, placement_translation) = truth();
    let back = mat3::transpose(&placement_rotation);
    let variance = 0.05f64.powi(2);
    let covariance = [
        [variance, 0.0, 0.0],
        [0.0, variance, 0.0],
        [0.0, 0.0, variance],
    ];
    for &(id, [tag_x, tag_y]) in TAGS.iter().filter(|(id, _)| premap_tags.contains(id)) {
        let world_position = [tag_x, tag_y, 1.0];
        with_tags.landmarks.push(PremapLandmark {
            id,
            time: 5000.0 + ((tag_x + 28.0) / 0.5).round(),
            position: mat3::mat_vec(&back, &mat3::sub(&world_position, &placement_translation)),
            covariance: mat3::mat_mul(&mat3::mat_mul(&back, &covariance), &placement_rotation),
        });
    }
    pgo.load_premap(with_tags);
    let mut information = [[0.0; 6]; 6];
    for axis_index in 0..3 {
        information[3 + axis_index][3 + axis_index] = 1.0 / variance;
    }
    let mut seen = [false; TAGS.len()];
    for step_index in 0..=560 {
        let current_x = -28.0 + 0.1 * step_index as f64;
        let time = 0.1 * step_index as f64;
        let at = [current_x, 0.0, 0.5];
        for (tag_index, &(id, [tx, ty])) in TAGS.iter().enumerate() {
            if !seen[tag_index] && current_x >= tx {
                seen[tag_index] = true;
                pgo.add_landmark_factor(
                    time,
                    id,
                    mat3::identity(),
                    [tx - current_x, ty, 0.5],
                    information,
                    0.9999,
                );
            }
        }
        let mut pose = PoseWithTime::new(mat3::identity(), at);
        pose.set_time(time.floor() as i32, (time.fract() * 1e9).round() as u32);
        let scan = CloudWithPose {
            cloud: Some(Arc::new(cloud(&world, 0.0, at))),
            pose,
        };
        if pgo.add_key_pose(&scan) {
            pgo.search_for_closure_pairs();
        }
        pgo.wait_for_due_solve();
    }
    pgo.land_remaining_closure_search();
    pgo.finish();
    pgo
}

/// Tags alone place it: two separated tags the premap also placed give its yaw and position, a third agrees.
#[test]
fn separated_tags_alone_place_the_premap() {
    let pgo = walk_with_tags(&[21, 30, 31]);
    let placement = pgo.premap_placement().expect("placed by tags");
    let (rotation, translation) = truth();
    let error = mat3::norm(&mat3::sub(&placement.first_translation, &translation));
    let yaw_error = mat3::angular_distance(&placement.first_rotation, &rotation);
    assert!(
        error < 0.3 && yaw_error < 1f64.to_radians(),
        "{error} m, {yaw_error} rad"
    );
    assert!(
        pgo.relocalization_events().is_empty(),
        "no lidar fit was involved"
    );
    // the solve keeps it there: the tags bridge the two maps
    let solved = pgo.premap_placement().unwrap();
    assert!(mat3::norm(&mat3::sub(&solved.translation, &translation)) < 0.3);
}

/// One tag the premap knows gives no yaw: it never places the premap on its own.
#[test]
fn one_tag_alone_never_places_the_premap() {
    let pgo = walk_with_tags(&[30]);
    assert!(pgo.premap_placement().is_none());
}

/// With a premap, place recognition indexes each keyframe's cloud with the ones before it (as the premap's are aggregated).
#[test]
fn with_a_premap_place_recognition_sees_the_keyframes_before() {
    let world = hall();
    let keyframe_clouds = |with_premap: bool| -> Vec<usize> {
        let mut pgo = GscPgo::new(Config {
            ..Config::default()
        });
        if with_premap {
            pgo.load_premap(premap(&world));
        }
        let mut sizes = Vec::new();
        for scan_index in 0..60 {
            let at = [-28.0 + 0.1 * scan_index as f64, 0.0, 0.5];
            let mut pose = PoseWithTime::new(mat3::identity(), at);
            pose.set_time(scan_index / 10, (scan_index % 10) as u32 * 100_000_000);
            let scan = CloudWithPose {
                cloud: Some(Arc::new(cloud(&world, 0.0, at))),
                pose,
            };
            if pgo.add_key_pose(&scan) {
                sizes.push(pgo.newest_keyframe_cloud().unwrap().len());
            }
        }
        sizes
    };
    let (alone, aggregated) = (keyframe_clouds(false), keyframe_clouds(true));
    assert!(alone.len() > 3 && alone.len() == aggregated.len());
    // without one, the scan as it arrived; with one, later keyframes reach farther than any single scan
    assert!(aggregated[aggregated.len() - 1] != alone[alone.len() - 1]);
}
