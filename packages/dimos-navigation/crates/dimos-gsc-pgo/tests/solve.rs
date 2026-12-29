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

//! The pose graph on a drifted square: a true closure closes it, a false one is voted out.

use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::solve::{consistent_closures, solve, Edge, GncBentState, SolveConfig};

const SIDE: usize = 40;

type Poses = Vec<(Mat3, Vec3)>;

/// A closed square walk of 4 * SIDE 1 m steps: true poses, and odometry over-turning each keyframe by `yaw_bias`.
fn square(yaw_bias: f64) -> (Poses, Poses) {
    let (mut truth, mut odometry) = (Vec::new(), Vec::new());
    let (mut true_yaw, mut drift_yaw) = (0.0f64, 0.0f64);
    let (mut true_xy, mut drift_xy) = ([0.0; 3], [0.0; 3]);
    for step_index in 0..4 * SIDE + 1 {
        truth.push((mat3::rot_z(true_yaw), true_xy));
        odometry.push((mat3::rot_z(drift_yaw), drift_xy));
        let turn = if (step_index + 1) % SIDE == 0 {
            std::f64::consts::FRAC_PI_2
        } else {
            0.0
        };
        true_xy = mat3::add(
            &true_xy,
            &mat3::mat_vec(&mat3::rot_z(true_yaw), &[1.0, 0.0, 0.0]),
        );
        drift_xy = mat3::add(
            &drift_xy,
            &mat3::mat_vec(&mat3::rot_z(drift_yaw), &[1.0, 0.0, 0.0]),
        );
        true_yaw += turn;
        drift_yaw += turn + yaw_bias;
    }
    (truth, odometry)
}

fn between(poses: &[(Mat3, Vec3)], from: usize, to: usize, variances: [f64; 6]) -> Edge {
    let back = mat3::transpose(&poses[from].0);
    Edge {
        from,
        to,
        rotation: mat3::mat_mul(&back, &poses[to].0),
        translation: mat3::mat_vec(&back, &mat3::sub(&poses[to].1, &poses[from].1)),
        variances,
        noise: None,
    }
}

#[test]
fn a_true_closure_closes_the_drift_and_a_false_one_is_rejected() {
    let (truth, odometry) = square(0.0005);
    let last = truth.len() - 1;
    let odometry_edges: Vec<Edge> = (1..=last)
        .map(|step_index| {
            between(
                &odometry,
                step_index - 1,
                step_index,
                [1e-8, 1e-8, 1e-5, 1e-4, 1e-4, 1e-6],
            )
        })
        .collect();
    // the true closure: the walk ends where it started; the false one claims a far corner is the start
    let true_closure = between(&truth, 0, last, [1e-3; 6]);
    let mut false_closure = between(&truth, 0, 2 * SIDE, [1e-3; 6]);
    false_closure.translation = [0.0, 0.5, 0.0];
    let drifted_end = mat3::norm(&odometry[last].1);
    let solution = solve(
        &odometry.iter().map(|pose| pose.0).collect::<Vec<_>>(),
        &odometry.iter().map(|pose| pose.1).collect::<Vec<_>>(),
        &(0..odometry.len())
            .map(|step_index| step_index > 0)
            .collect::<Vec<_>>(),
        &odometry_edges,
        &[true_closure, false_closure],
        &SolveConfig {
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
        },
    );
    assert_eq!(solution.closure_weights, vec![1.0, 0.0]);
    let closed_end = mat3::norm(&solution.positions[last]);
    assert!(
        drifted_end > 1.0,
        "the odometry should drift: {drifted_end}"
    );
    assert!(
        closed_end < 0.05,
        "the closure should close the end onto the start: {closed_end}"
    );
}

/// On a closure-free chain, the solver's relative position covariance must equal the summed per-step odometry noise.
#[test]
fn relative_covariance_of_a_chain_is_its_odometry_error_estimate() {
    let (translation_variance, rotation_variances) = (1e-4, [1e-6, 1e-6, 3e-6]);
    let keyframe_count = 30;
    let (mut rotations, mut positions) = (Vec::new(), Vec::new());
    let (mut yaw, mut position) = (0.0f64, [0.0; 3]);
    for _ in 0..keyframe_count {
        rotations.push(mat3::rot_z(yaw));
        positions.push(position);
        position = mat3::add(
            &position,
            &mat3::mat_vec(&mat3::rot_z(yaw), &[1.0, 0.0, 0.1]),
        );
        yaw += 0.1;
    }
    let odometry: Vec<Edge> = (0..keyframe_count - 1)
        .map(|step_index| {
            let back = mat3::transpose(&rotations[step_index]);
            Edge {
                from: step_index,
                to: step_index + 1,
                rotation: mat3::mat_mul(&back, &rotations[step_index + 1]),
                translation: mat3::mat_vec(
                    &back,
                    &mat3::sub(&positions[step_index + 1], &positions[step_index]),
                ),
                variances: [
                    rotation_variances[0],
                    rotation_variances[1],
                    rotation_variances[2],
                    translation_variance,
                    translation_variance,
                    translation_variance,
                ],
                noise: None,
            }
        })
        .collect();
    let free: Vec<bool> = (0..keyframe_count)
        .map(|step_index| step_index > 0)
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
    let solution = solve(&rotations, &positions, &free, &odometry, &[], &config);
    assert_eq!(solution.relative_position_covariance.len(), keyframe_count);
    let newest = positions[keyframe_count - 1];
    let sandwich = |rotation: &Mat3, variances: [f64; 3]| -> Mat3 {
        std::array::from_fn(|row| {
            std::array::from_fn(|col| {
                (0..3)
                    .map(|axis| rotation[row][axis] * variances[axis] * rotation[col][axis])
                    .sum()
            })
        })
    };
    for keyframe_index in 0..keyframe_count {
        let mut expected = [[0.0; 3]; 3];
        for step_index in keyframe_index..keyframe_count - 1 {
            let translation = sandwich(&rotations[step_index], [translation_variance; 3]);
            // the step's rotation noise, in the turned-to keyframe's axes, swings the newest one about it
            let lever = mat3::skew(&mat3::sub(&newest, &positions[step_index + 1]));
            let rotation = mat3::mat_mul(&lever, &rotations[step_index + 1]);
            let swing = sandwich(&rotation, rotation_variances);
            for row in 0..3 {
                for col in 0..3 {
                    expected[row][col] += translation[row][col] + swing[row][col];
                }
            }
        }
        let got = solution.relative_position_covariance[keyframe_index];
        for row in 0..3 {
            for col in 0..3 {
                let scale = expected[row][row]
                    .abs()
                    .max(expected[col][col].abs())
                    .max(1e-12);
                assert!(
                    (got[row][col] - expected[row][col]).abs() <= 1e-3 * scale,
                    "keyframe {keyframe_index} [{row}][{col}]: solver {} vs chain {}",
                    got[row][col],
                    expected[row][col]
                );
            }
        }
    }
}

/// The square plus `revisit` steps back along its first side, odometry yaw random-walking `yaw_sd` rad per keyframe.
fn revisited_square(yaw_sd: f64, revisit: usize) -> (Poses, Poses) {
    let mut seed = 0x2545F4914F6CDD1Du64;
    let mut gauss = || {
        let mut uniform = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let (radius_uniform, angle_uniform) = (uniform().max(1e-12), uniform());
        (-2.0 * radius_uniform.ln()).sqrt() * (2.0 * std::f64::consts::PI * angle_uniform).cos()
    };
    let (mut truth, mut odometry) = (Vec::new(), Vec::new());
    let (mut true_yaw, mut drift_yaw) = (0.0f64, 0.0f64);
    let (mut true_xy, mut drift_xy) = ([0.0; 3], [0.0; 3]);
    for step_index in 0..4 * SIDE + revisit + 1 {
        truth.push((mat3::rot_z(true_yaw), true_xy));
        odometry.push((mat3::rot_z(drift_yaw), drift_xy));
        let turn = if (step_index + 1) % SIDE == 0 && step_index < 4 * SIDE {
            std::f64::consts::FRAC_PI_2
        } else {
            0.0
        };
        true_xy = mat3::add(
            &true_xy,
            &mat3::mat_vec(&mat3::rot_z(true_yaw), &[1.0, 0.0, 0.0]),
        );
        drift_xy = mat3::add(
            &drift_xy,
            &mat3::mat_vec(&mat3::rot_z(drift_yaw), &[1.0, 0.0, 0.0]),
        );
        true_yaw += turn;
        drift_yaw += turn + yaw_sd * gauss();
    }
    (truth, odometry)
}

/// Solves the revisited square with 5 true closures plus 9 look-alikes that agree with the drifted odometry.
fn look_alike_square() -> (Vec<f64>, f64, f64) {
    let (yaw_sd, revisit, closure_var) = (0.003, 5, 1e-4);
    let (truth, odometry) = revisited_square(yaw_sd, revisit);
    let last = truth.len() - 1;
    let honest = [1e-8, 1e-8, yaw_sd * yaw_sd, 1e-6, 1e-6, 1e-6];
    let odometry_edges: Vec<Edge> = (1..=last)
        .map(|step_index| between(&odometry, step_index - 1, step_index, honest))
        .collect();
    let mut closures: Vec<Edge> = (0..revisit)
        .map(|revisit_index| {
            between(
                &truth,
                revisit_index,
                4 * SIDE + revisit_index,
                [closure_var; 6],
            )
        })
        .collect();
    closures.extend((0..9).map(|look_alike_index| {
        between(
            &odometry,
            look_alike_index,
            4 * SIDE + look_alike_index % revisit,
            [closure_var; 6],
        )
    }));
    let solution = solve(
        &odometry.iter().map(|pose| pose.0).collect::<Vec<_>>(),
        &odometry.iter().map(|pose| pose.1).collect::<Vec<_>>(),
        &(0..odometry.len())
            .map(|step_index| step_index > 0)
            .collect::<Vec<_>>(),
        &odometry_edges,
        &closures,
        &SolveConfig {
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
        },
    );
    let gap = |positions: &[Vec3]| mat3::norm(&mat3::sub(&positions[4 * SIDE], &positions[0]));
    (
        solution.closure_weights,
        gap(&odometry.iter().map(|pose| pose.1).collect::<Vec<_>>()),
        gap(&solution.positions),
    )
}

#[test]
fn a_cold_solve_follows_a_larger_group_of_look_alikes_that_agree_with_the_drift() {
    let (weights, drifted, solved) = look_alike_square();
    eprintln!("{weights:?} drifted {drifted} solved {solved}");
    assert_eq!(weights, [vec![0.0; 5], vec![1.0; 9]].concat());
    assert!(
        solved > 0.9 * drifted,
        "the revisit should stay drifted: {solved} of {drifted}"
    );
}

/// Two laps of a circle with +-1 deg/step yaw drift on lap two: two true closures agree, a misplaced one does not.
#[test]
fn closures_agree_around_a_drifting_cycle() {
    let (steps_per_lap, radius) = (200, 20.0);
    let turn = std::f64::consts::TAU / steps_per_lap as f64;
    let chord = 2.0 * radius * (turn / 2.0).sin();
    let drift = 1.0_f64.to_radians();
    let (yaw_variance, xy_variance) = (drift * drift, 1e-6);
    let truth = |step_index: usize| -> (Mat3, Vec3) {
        let yaw = step_index as f64 * turn;
        (
            mat3::rot_z(yaw),
            [radius * yaw.sin(), radius * (1.0 - yaw.cos()), 0.0],
        )
    };
    let odometry: Vec<Edge> = (0..2 * steps_per_lap)
        .map(|step_index| Edge {
            from: step_index,
            to: step_index + 1,
            // +-drift from a fixed hash, on the second lap only
            rotation: mat3::rot_z(
                turn + if step_index >= steps_per_lap {
                    drift
                        * ((step_index as f64 * 12.9898).sin() * 43758.5453)
                            .rem_euclid(1.0)
                            .mul_add(2.0, -1.0)
                            .signum()
                } else {
                    0.0
                },
            ),
            translation: mat3::mat_vec(&mat3::rot_z(turn / 2.0), &[chord, 0.0, 0.0]),
            variances: [
                1e-8,
                1e-8,
                yaw_variance,
                xy_variance,
                xy_variance,
                xy_variance,
            ],
            noise: None,
        })
        .collect();
    let closure = |from: usize, to: usize, offset: Vec3| {
        let (from_pose, to_pose) = (truth(from), truth(to));
        let back = mat3::transpose(&from_pose.0);
        Edge {
            from,
            to,
            rotation: mat3::mat_mul(&back, &to_pose.0),
            translation: mat3::add(
                &mat3::mat_vec(&back, &mat3::sub(&to_pose.1, &from_pose.1)),
                &offset,
            ),
            variances: [1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4],
            noise: None,
        }
    };
    let closures = [
        closure(50, 50 + steps_per_lap, [0.0; 3]),
        closure(120, 120 + steps_per_lap, [0.0; 3]),
        closure(150, 150 + steps_per_lap, [8.0, 0.0, 0.0]),
    ];
    let config = SolveConfig {
        covariance_tip: None,
        gnc_inlier_probability: 0.99,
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
    assert_eq!(
        consistent_closures(&closures, &odometry, &config),
        vec![true, true, false]
    );
    // at a hundredth of the yaw variance the drift is out of reach, so the true pair disagrees too
    let tight: Vec<Edge> = odometry
        .iter()
        .map(|edge| Edge {
            variances: [
                1e-8,
                1e-8,
                yaw_variance / 100.0,
                xy_variance,
                xy_variance,
                xy_variance,
            ],
            ..*edge
        })
        .collect();
    assert_eq!(
        consistent_closures(&closures, &tight, &config),
        vec![false, false, false]
    );
}
