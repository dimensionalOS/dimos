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

//! `graph_simplify` on a drifting robot lapping a square: keeps every true closure and stays close to the full graph.

use dimos_gsc_pgo::gsc_pgo::{CloudWithPose, Config, GscPgo, PoseWithTime};
use dimos_gsc_pgo::mat3;
use dimos_gsc_pgo::solve::Noise;

/// (keyframe poses, keyframe count, solve nodes) of a cloud-less run of six laps of a 12 m square.
fn run(simplify: bool) -> (Vec<[f64; 3]>, usize, usize, Vec<[f64; 3]>) {
    let config = Config {
        auto_aggregate_cloud_size: 0,
        odometry_error_estimate_from_lidar_range: false,
        graph_simplify: simplify,
        graph_simplify_frontier_keyframes: 15,
        graph_simplify_pass_gap_keyframes: 15,
        graph_simplify_localized_keyframes: 40,
        // odometry drifts 1e-4 rad per 0.3 m step: a random walk reaching one 48 m lap's drift at 1 sd
        robot_calibration: dimos_gsc_pgo::gsc_pgo::RobotCalibration {
            odometry_error_estimate: dimos_gsc_pgo::gsc_pgo::OdometryErrorEstimateTable {
                yaw_per_sqrt_m: 2.3e-3,
                ..Default::default()
            },
            ..Default::default()
        },
        ..Config::default()
    };
    let mut pgo = GscPgo::new(config);
    pgo.set_wait_for_due_jobs(true);
    // truth: 0.3 m steps around the square; odometry: the same turning 0.3% too far with a small heading bias
    let mut truth: Vec<[f64; 3]> = Vec::new();
    let (mut truth_x, mut truth_y, mut yaw) = (0.0f64, 0.0f64, 0.0f64);
    let (mut ox, mut oy, mut oyaw) = (0.0f64, 0.0f64, 0.0f64);
    for step in 0..6 * 160 {
        let turn = if step % 40 == 39 {
            std::f64::consts::FRAC_PI_2
        } else {
            0.0
        };
        truth_x += 0.3 * yaw.cos();
        truth_y += 0.3 * yaw.sin();
        yaw += turn;
        ox += 0.3 * oyaw.cos();
        oy += 0.3 * oyaw.sin();
        oyaw += turn * 1.003 + 0.0001;
        let mut pose = PoseWithTime::new(mat3::rot_z(oyaw), [ox, oy, 0.0]);
        pose.set_time(1000 + step, 0);
        if !pgo.add_key_pose(&CloudWithPose { cloud: None, pose }) {
            pgo.wait_for_due_solve();
            continue;
        }
        truth.push([truth_x, truth_y, yaw]);
        let truth_count = truth.len();
        // every 5th keyframe past the first lap: a closure onto the same corner of the square from truth
        if truth_count > 80 && truth_count.is_multiple_of(5) {
            let here = truth[truth_count - 1];
            let target = (0..truth_count - 60)
                .filter(|&candidate_index| !pgo.key_poses().is_removed(candidate_index))
                .min_by(|&index_a, &index_b| {
                    let distance = |keyframe_index: usize| {
                        (truth[keyframe_index][0] - here[0])
                            .hypot(truth[keyframe_index][1] - here[1])
                    };
                    distance(index_a).total_cmp(&distance(index_b))
                })
                .unwrap();
            let target_truth = truth[target];
            let (cos_yaw, sin_yaw) = (target_truth[2].cos(), target_truth[2].sin());
            let (dx, dy) = (here[0] - target_truth[0], here[1] - target_truth[1]);
            // heading known to 1 mrad, position to 3 cm (a scalar variance would make the heading loose through each lever)
            let covariance = std::array::from_fn(|row| {
                std::array::from_fn(|col| {
                    if row != col {
                        0.0
                    } else if row < 3 {
                        1e-6
                    } else {
                        1e-3
                    }
                })
            });
            pgo.commit_closure_with_noise(
                truth_count - 1,
                target,
                mat3::rot_z(here[2] - target_truth[2]),
                [
                    cos_yaw * dx + sin_yaw * dy,
                    -sin_yaw * dx + cos_yaw * dy,
                    0.0,
                ],
                0.001,
                Noise::from_covariance(&covariance).unwrap(),
            );
        }
        pgo.wait_for_due_solve();
    }
    pgo.finish();
    let kept = pgo
        .committed_closures()
        .iter()
        .filter(|closure| closure.gnc_weight > 0.5)
        .count();
    // GNC gives up a 1 - closure_gnc_inlier_probability share of closures that match their covariance, and no more
    let committed = pgo.committed_closures().len();
    let allowed = (1.0 - Config::default().closure_gnc_inlier_probability) * committed as f64;
    assert!(
        (committed - kept) as f64 <= allowed,
        "simplify {simplify}: {} of {committed} closures from the truth rejected, {allowed} allowed",
        committed - kept
    );
    let poses = (0..pgo.key_poses().len())
        .map(|keyframe_index| pgo.key_poses().position(keyframe_index))
        .collect();
    (
        poses,
        pgo.key_poses().len(),
        pgo.simplify_stats().solve_nodes,
        truth,
    )
}

#[test]
fn a_simplified_graph_solves_close_to_the_full_one() {
    let (full, keyframes, _, truth) = run(false);
    let (simplified, simplified_keyframes, nodes, _) = run(true);
    let worst = |poses: &[[f64; 3]]| {
        poses
            .iter()
            .zip(&truth)
            .map(|(pose, truth_pose)| (pose[0] - truth_pose[0]).hypot(pose[1] - truth_pose[1]))
            .fold(0.0, f64::max)
    };
    let (worst_full, worst_simplified) = (worst(&full), worst(&simplified));
    let median = |poses: &[[f64; 3]]| {
        let mut errors: Vec<f64> = poses
            .iter()
            .zip(&truth)
            .map(|(pose, truth_pose)| (pose[0] - truth_pose[0]).hypot(pose[1] - truth_pose[1]))
            .collect();
        errors.sort_by(f64::total_cmp);
        errors[errors.len() / 2]
    };
    let (median_full, median_simplified) = (median(&full), median(&simplified));
    assert_eq!(keyframes, simplified_keyframes);
    assert!(
        nodes * 2 < keyframes,
        "{nodes} nodes for {keyframes} keyframes"
    );
    let largest = full
        .iter()
        .zip(&simplified)
        .map(|(full_pose, simplified_pose)| mat3::norm(&mat3::sub(full_pose, simplified_pose)))
        .fold(0.0, f64::max);
    eprintln!(
        "{nodes} nodes for {keyframes} keyframes; vs truth median {median_full:.3} / {median_simplified:.3} m, worst \
         {worst_full:.3} / {worst_simplified:.3} m (full / simplified); largest difference {largest:.3} m"
    );
    assert!(
        median_simplified < 0.08,
        "median vs truth {median_simplified} m simplified"
    );
    assert!(largest < 0.5, "largest difference {largest} m");
}
