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

//! `solve_with_priors` landmark sightings correct a drifting closure-free square: rough-range bearings, or one tag pose.

use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::solve::landmarks::known_inverse;
use dimos_gsc_pgo::solve::{solve_with_priors, Edge, GncBentState, LandmarkSighting, SolveConfig};

mod common;
use common::{noise, odometry, truth, N};

/// A bearing + range as a point and covariance: `range_variance` along the ray, `range² · bearing_variance` across it.
fn bearing_and_range(
    direction: &Vec3,
    range: f64,
    bearing_variance: f64,
    range_variance: f64,
) -> (Vec3, Mat3) {
    let bearing = mat3::scale(direction, 1.0 / mat3::norm(direction));
    let across = range * range * bearing_variance;
    let covariance = std::array::from_fn(|row| {
        std::array::from_fn(|col| {
            let along = bearing[row] * bearing[col];
            range_variance * along + across * ((row == col) as u8 as f64 - along)
        })
    });
    (mat3::scale(&bearing, range), covariance)
}

#[test]
fn bearings_with_rough_ranges_pull_a_drifting_path_back() {
    let truth = truth();
    let (edges, rotations, positions) = odometry(&truth);
    let drifted = (0..N)
        .map(|keyframe_index| {
            mat3::norm(&mat3::sub(
                &positions[keyframe_index],
                &truth[keyframe_index].1,
            ))
        })
        .fold(0.0, f64::max);
    // three posts seen from every keyframe within 35 m: bearing to 0.01 rad, range only to within half of itself
    let posts: [Vec3; 3] = [[20.0, -10.0, 2.0], [55.0, 25.0, 2.0], [-12.0, 30.0, 2.0]];
    let bearing_sigma: f64 = 0.01;
    let mut sightings = Vec::new();
    for (keyframe_index, &(yaw, at)) in truth.iter().enumerate() {
        for (landmark, post) in posts.iter().enumerate() {
            let body = mat3::mat_vec(&mat3::transpose(&mat3::rot_z(yaw)), &mat3::sub(post, &at));
            let range = mat3::norm(&body);
            if range > 35.0 {
                continue;
            }
            // the bearing off by up to its sigma about the vertical, the range by up to its sigma
            let off = noise(keyframe_index * 3 + landmark, 4.0) * bearing_sigma;
            let direction = mat3::mat_vec(&mat3::rot_z(off), &mat3::scale(&body, 1.0 / range));
            let range_sigma = 0.5 * range;
            let guessed = range + noise(keyframe_index * 3 + landmark, 5.0) * range_sigma;
            let (position, covariance) = bearing_and_range(
                &direction,
                guessed,
                bearing_sigma.powi(2),
                range_sigma.powi(2),
            );
            sightings.push(LandmarkSighting::point(
                keyframe_index,
                landmark,
                position,
                covariance,
            ));
        }
    }
    // a wrong data association: a sighting of post 0 labelled post 1
    let wrong = sightings
        .iter()
        .position(|sighting| sighting.landmark == 0 && sighting.keyframe > 100)
        .expect("post 0 seen late");
    sightings[wrong].landmark = 1;
    let free: Vec<bool> = (0..N).map(|keyframe_index| keyframe_index > 0).collect();
    let config = SolveConfig {
        covariance_tip: None,
        gnc_inlier_probability: 0.95,
        gnc_mu_growth: 1.4,
        gnc_max_rounds: 100,
        gnc_relative_cost_tolerance: 1e-5,
        gnc_least_start_mu: 1e-6,
        gnc_least_previous_cost: 1e-7,
        gnc_bent_state: GncBentState::Rc4,
        evidence_core: false,
        learned_evidence: true,
        factorization_threads: 1,
        lm_relative_error_tolerance: 1e-5,
        lm_max_iterations: 100,
        seed_start: Vec::new(),
        planar: false,
        trace_probes: dimos_gsc_pgo::gsc_pgo::Config::default()
            .odometry_error_estimate_trace_probes,
        yaw_min_spread_over_noise: dimos_gsc_pgo::gsc_pgo::Config::default()
            .world_position_yaw_min_spread_over_noise,
        trace: false,
    };
    let solution = solve_with_priors(
        &rotations,
        &positions,
        &free,
        &edges,
        &[],
        &[],
        &sightings,
        &config,
    );
    let worst = (0..N)
        .map(|keyframe_index| {
            mat3::norm(&mat3::sub(
                &solution.positions[keyframe_index],
                &truth[keyframe_index].1,
            ))
        })
        .fold(0.0, f64::max);
    let post_error = posts
        .iter()
        .zip(&solution.landmarks)
        .map(|(post, landmark_position)| mat3::norm(&mat3::sub(post, landmark_position)))
        .fold(0.0, f64::max);
    eprintln!(
        "{} sightings; dead-reckoned worst {drifted:.2} m, with sightings {worst:.2} m; posts off at most {post_error:.2} m",
        sightings.len()
    );
    assert_eq!(
        solution.sighting_weights[wrong], 0.0,
        "the mislabelled sighting is voted out"
    );
    assert!(
        solution
            .sighting_weights
            .iter()
            .filter(|&&weight| weight == 1.0)
            .count()
            >= sightings.len() - 2,
        "nearly every sighting kept"
    );
    assert!(drifted > 3.0, "the odometry error estimates ({drifted} m)");
    assert!(
        worst < drifted / 3.0,
        "every keyframe much closer to the truth than the odometry (worst {worst} m)"
    );
    assert!(
        post_error < 1.0,
        "the posts triangulated (off {post_error} m)"
    );
}

#[test]
fn one_tag_seen_at_both_ends_closes_heading_and_position() {
    // a full-pose tag near the start, seen only from the first and last 3 keyframes, pins heading as a point cannot
    let truth = truth();
    let (edges, rotations, positions) = odometry(&truth);
    let heading = |rotation: &Mat3| rotation[1][0].atan2(rotation[0][0]);
    let wrap = |angle: f64| {
        (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
    };
    let last = N - 1;
    let drifted_heading = wrap(heading(&rotations[last]) - truth[last].0).abs();
    let drifted = mat3::norm(&mat3::sub(&positions[last], &truth[last].1));
    let (tag_yaw, tag): (f64, Vec3) = (2.0, [2.0, -3.0, 1.0]);
    let (position_sigma, rotation_sigma) = (0.02_f64, 0.01_f64);
    let mut covariance = [[0.0; 6]; 6];
    for axis in 0..3 {
        covariance[axis][axis] = rotation_sigma.powi(2);
        covariance[3 + axis][3 + axis] = position_sigma.powi(2);
    }
    let sightings: Vec<LandmarkSighting> = (0..3)
        .chain(last - 2..=last)
        .map(|keyframe_index| {
            let (yaw, at) = truth[keyframe_index];
            let back = mat3::transpose(&mat3::rot_z(yaw));
            LandmarkSighting {
                keyframe: keyframe_index,
                landmark: 0,
                rotation: mat3::rot_z(tag_yaw - yaw + noise(keyframe_index, 7.0) * rotation_sigma),
                position: mat3::add(
                    &mat3::mat_vec(&back, &mat3::sub(&tag, &at)),
                    &[
                        noise(keyframe_index, 8.0) * position_sigma,
                        noise(keyframe_index, 9.0) * position_sigma,
                        0.0,
                    ],
                ),
                information: known_inverse(&covariance),
                inlier_probability: f64::NAN,
            }
        })
        .collect();
    let free: Vec<bool> = (0..N).map(|keyframe_index| keyframe_index > 0).collect();
    let config = SolveConfig {
        covariance_tip: None,
        gnc_inlier_probability: 0.95,
        gnc_mu_growth: 1.4,
        gnc_max_rounds: 100,
        gnc_relative_cost_tolerance: 1e-5,
        gnc_least_start_mu: 1e-6,
        gnc_least_previous_cost: 1e-7,
        gnc_bent_state: GncBentState::Rc4,
        evidence_core: false,
        learned_evidence: true,
        factorization_threads: 1,
        lm_relative_error_tolerance: 1e-5,
        lm_max_iterations: 100,
        seed_start: Vec::new(),
        planar: false,
        trace_probes: dimos_gsc_pgo::gsc_pgo::Config::default()
            .odometry_error_estimate_trace_probes,
        yaw_min_spread_over_noise: dimos_gsc_pgo::gsc_pgo::Config::default()
            .world_position_yaw_min_spread_over_noise,
        trace: false,
    };
    let solution = solve_with_priors(
        &rotations,
        &positions,
        &free,
        &edges,
        &[],
        &[],
        &sightings,
        &config,
    );
    let solved_heading = wrap(heading(&solution.rotations[last]) - truth[last].0).abs();
    let solved = mat3::norm(&mat3::sub(&solution.positions[last], &truth[last].1));
    let tag_heading = wrap(heading(&solution.landmark_rotations[0]) - tag_yaw).abs();
    eprintln!(
        "last keyframe: heading off {drifted_heading:.3} -> {solved_heading:.3} rad, position {drifted:.2} -> {solved:.2} m; \
         tag heading off {tag_heading:.3} rad"
    );
    assert!(
        solution
            .sighting_weights
            .iter()
            .all(|&weight| weight == 1.0),
        "every sighting kept"
    );
    assert!(
        drifted_heading > 0.05 && drifted > 1.0,
        "the odometry error estimates"
    );
    assert!(
        solved_heading < 0.03,
        "heading closed ({solved_heading} rad)"
    );
    assert!(solved < 0.2, "position closed ({solved} m)");
    assert!(
        tag_heading < 0.03,
        "the tag's rotation solved ({tag_heading} rad)"
    );
}

#[test]
fn unknown_dimensions_carry_no_information() {
    // ROS's -1 and an infinite variance are both unknown; the rest inverts on its own
    let mut covariance = [[0.0; 6]; 6];
    covariance[0][0] = -1.0;
    covariance[1][1] = f64::INFINITY;
    covariance[2][2] = 4.0;
    for (axis, row) in covariance.iter_mut().enumerate().skip(3) {
        row[axis] = 0.25;
    }
    covariance[3][4] = 0.1;
    covariance[4][3] = 0.1;
    let information = known_inverse(&covariance);
    assert!(information[0]
        .iter()
        .chain(&information[1])
        .all(|&value| value == 0.0));
    assert!((information[2][2] - 0.25).abs() < 1e-12);
    let det = 0.25 * 0.25 - 0.1 * 0.1;
    assert!((information[3][3] - 0.25 / det).abs() < 1e-9);
    assert!((information[3][4] + 0.1 / det).abs() < 1e-9);
}

#[test]
fn factors_before_the_first_keyframe_wait_for_it() {
    // a fix or sighting can reach the module before its first scan; there is nothing to solve yet
    let mut pgo = dimos_gsc_pgo::gsc_pgo::GscPgo::new(dimos_gsc_pgo::gsc_pgo::Config::default());
    let point = LandmarkSighting::point(
        0,
        0,
        [1.0, 0.0, 0.0],
        [[0.01, 0.0, 0.0], [0.0, 0.01, 0.0], [0.0, 0.0, 0.01]],
    );
    pgo.add_landmark_factor(
        0.0,
        7,
        point.rotation,
        point.position,
        point.information,
        f64::NAN,
    );
    pgo.add_coordinate_factor(
        0.0,
        0,
        [0.0; 3],
        [0.0; 3],
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    );
    assert!(!pgo.update());
    assert!(!pgo.finish());
}

/// A drifting 200 m square loop with a tag seen at its start and end: the sightings' world spread (known inlier, default).
fn drifted_loop_tag_spread() -> (f64, f64) {
    let steps = 800;
    let truth: Vec<(f64, Vec3)> = (0..steps)
        .map(|keyframe_index| {
            let (side, along) = (keyframe_index / 200, (keyframe_index % 200) as f64);
            let yaw = side as f64 * std::f64::consts::FRAC_PI_2;
            let corner = [[0.0, 0.0], [200.0, 0.0], [200.0, 200.0], [0.0, 200.0]][side];
            (
                yaw,
                [
                    corner[0] + along * yaw.cos(),
                    corner[1] + along * yaw.sin(),
                    0.0,
                ],
            )
        })
        .collect();
    let (heading_sigma, step_sigma): (f64, f64) = (1e-3, 0.005);
    // the heading's steady drift over the loop: 16x the sd the odometry states for it
    let heading_bias = 16.0 * heading_sigma / (steps as f64).sqrt();
    let edges: Vec<Edge> = (1..steps)
        .map(|keyframe_index| {
            let ((yaw_a, position_a), (yaw_b, position_b)) =
                (truth[keyframe_index - 1], truth[keyframe_index]);
            Edge {
                from: keyframe_index - 1,
                to: keyframe_index,
                rotation: mat3::rot_z(
                    yaw_b - yaw_a + heading_bias + noise(keyframe_index, 1.0) * heading_sigma,
                ),
                translation: mat3::mat_vec(
                    &mat3::transpose(&mat3::rot_z(yaw_a)),
                    &mat3::sub(&position_b, &position_a),
                ),
                variances: [
                    1e-8,
                    1e-8,
                    heading_sigma.powi(2),
                    step_sigma.powi(2),
                    step_sigma.powi(2),
                    1e-8,
                ],
                noise: None,
            }
        })
        .collect();
    let (mut rotations, mut positions) = (vec![mat3::identity()], vec![[0.0; 3]]);
    for edge in &edges {
        let (rotation, position) = (rotations[edge.from], positions[edge.from]);
        rotations.push(mat3::mat_mul(&rotation, &edge.rotation));
        positions.push(mat3::add(
            &position,
            &mat3::mat_vec(&rotation, &edge.translation),
        ));
    }
    let tag: Vec3 = [3.0, -2.0, 0.5];
    let sigma: f64 = 0.05;
    let seen: Vec<usize> = (0..3).chain(steps - 3..steps).collect();
    let sightings: Vec<LandmarkSighting> = seen
        .iter()
        .map(|&keyframe_index| {
            let (yaw, at) = truth[keyframe_index];
            let body = mat3::mat_vec(&mat3::transpose(&mat3::rot_z(yaw)), &mat3::sub(&tag, &at));
            LandmarkSighting::point(
                keyframe_index,
                0,
                body,
                std::array::from_fn(|row| {
                    std::array::from_fn(|col| (row == col) as u8 as f64 * sigma * sigma)
                }),
            )
        })
        .collect();
    let spread = |inlier_probability: f64| {
        let sightings: Vec<LandmarkSighting> = sightings
            .iter()
            .map(|sighting| LandmarkSighting {
                inlier_probability,
                ..*sighting
            })
            .collect();
        let config = SolveConfig {
            covariance_tip: None,
            gnc_inlier_probability: 0.95,
            gnc_mu_growth: 1.4,
            gnc_max_rounds: 100,
            gnc_relative_cost_tolerance: 1e-5,
            gnc_least_start_mu: 1e-6,
            gnc_least_previous_cost: 1e-7,
            gnc_bent_state: GncBentState::Rc4,
            evidence_core: false,
            learned_evidence: false,
            factorization_threads: 1,
            lm_relative_error_tolerance: 1e-5,
            lm_max_iterations: 100,
            seed_start: Vec::new(),
            planar: false,
            trace_probes: dimos_gsc_pgo::gsc_pgo::Config::default()
                .odometry_error_estimate_trace_probes,
            yaw_min_spread_over_noise: dimos_gsc_pgo::gsc_pgo::Config::default()
                .world_position_yaw_min_spread_over_noise,
            trace: false,
        };
        let free: Vec<bool> = (0..steps)
            .map(|keyframe_index| keyframe_index > 0)
            .collect();
        let solution = solve_with_priors(
            &rotations,
            &positions,
            &free,
            &edges,
            &[],
            &[],
            &sightings,
            &config,
        );
        let world: Vec<Vec3> = sightings
            .iter()
            .map(|sighting| {
                mat3::add(
                    &solution.positions[sighting.keyframe],
                    &mat3::mat_vec(&solution.rotations[sighting.keyframe], &sighting.position),
                )
            })
            .collect();
        world
            .iter()
            .flat_map(|point_a| {
                world
                    .iter()
                    .map(move |point_b| mat3::norm(&mat3::sub(point_a, point_b)))
            })
            .fold(0.0, f64::max)
    };
    (spread(1.0), spread(f64::NAN))
}

#[test]
fn a_tag_re_seen_across_a_drifted_loop_closes_it_as_a_known_inlier() {
    let (known, unmarked) = drifted_loop_tag_spread();
    assert!(
        known < 0.5,
        "the tag's sightings meet once the loop closes ({known} m apart)"
    );
    // at the default inlier probability the re-sightings are beyond the cutoff from the drifted start and GNC drops them
    assert!(
        unmarked > 5.0,
        "a solve from the drifted odometry leaves them {unmarked} m apart"
    );
}
