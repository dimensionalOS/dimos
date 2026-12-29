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

//! With closures stated 30x too loose, learning odometry noise alone underestimates it; learning closures too fixes both.

use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::solve::{solve, Edge, GncBentState, SolveConfig};

mod common;
use common::normal;

/// Laps of a 20 m square (1 m keyframes), closures back one lap; returns odometry, dead reckoning and closures.
fn graph(closure_reported_over_true: f64) -> (Vec<Edge>, Vec<Mat3>, Vec<Vec3>, Vec<Edge>) {
    let (xy, yaw, closure) = (1e-4_f64, 1e-5_f64, 1e-4_f64);
    let keyframe_count = 400;
    let truth: Vec<(f64, Vec3)> = {
        let mut out = vec![(0.0, [0.0; 3])];
        for keyframe_index in 1..keyframe_count {
            let (heading, position) = out[keyframe_index - 1];
            let turn = if keyframe_index % 20 == 0 {
                std::f64::consts::FRAC_PI_2
            } else {
                0.0
            };
            out.push((
                heading + turn,
                mat3::add(&position, &[heading.cos(), heading.sin(), 0.0]),
            ));
        }
        out
    };
    let relative = |from_keyframe: usize, to_keyframe: usize| {
        let ((ya, pa), (yb, pb)) = (truth[from_keyframe], truth[to_keyframe]);
        (
            yb - ya,
            mat3::mat_vec(&mat3::transpose(&mat3::rot_z(ya)), &mat3::sub(&pb, &pa)),
        )
    };
    let odometry: Vec<Edge> = (1..keyframe_count)
        .map(|keyframe_index| {
            let (turn, step) = relative(keyframe_index - 1, keyframe_index);
            Edge {
                from: keyframe_index - 1,
                to: keyframe_index,
                rotation: mat3::rot_z(turn + yaw.sqrt() * normal(keyframe_index, 1.0)),
                translation: [
                    step[0] + xy.sqrt() * normal(keyframe_index, 2.0),
                    step[1] + xy.sqrt() * normal(keyframe_index, 3.0),
                    0.0,
                ],
                variances: [1e-8, 1e-8, yaw, xy, xy, 1e-8],
                noise: None,
            }
        })
        .collect();
    let (mut rotations, mut positions): (Vec<Mat3>, Vec<Vec3>) =
        (vec![mat3::identity()], vec![[0.0; 3]]);
    for edge in &odometry {
        let (rotation, position) = (rotations[edge.from], positions[edge.from]);
        rotations.push(mat3::mat_mul(&rotation, &edge.rotation));
        positions.push(mat3::add(
            &position,
            &mat3::mat_vec(&rotation, &edge.translation),
        ));
    }
    // closure noise on all six axes, one shared variance per axis kind
    let closures: Vec<Edge> = (80..keyframe_count)
        .step_by(2)
        .map(|keyframe_index| {
            let (turn, offset) = relative(keyframe_index - 80, keyframe_index);
            let tilt = |stream: f64| (closure * 1e-2).sqrt() * normal(keyframe_index, stream);
            let tilt_rotation = mat3::mat_from_quat(&{
                let (half_tilt_x, half_tilt_y) = (tilt(7.0) / 2.0, tilt(8.0) / 2.0);
                let quat_norm =
                    (1.0 + half_tilt_x * half_tilt_x + half_tilt_y * half_tilt_y).sqrt();
                [
                    1.0 / quat_norm,
                    half_tilt_x / quat_norm,
                    half_tilt_y / quat_norm,
                    0.0,
                ]
            });
            Edge {
                from: keyframe_index - 80,
                to: keyframe_index,
                rotation: mat3::mat_mul(&mat3::rot_z(turn + tilt(4.0)), &tilt_rotation),
                translation: [
                    offset[0] + closure.sqrt() * normal(keyframe_index, 5.0),
                    offset[1] + closure.sqrt() * normal(keyframe_index, 6.0),
                    offset[2] + closure.sqrt() * normal(keyframe_index, 9.0),
                ],
                // rotation stated 10x looser than translation
                variances: [10e-2, 10e-2, 10e-2, 1.0, 1.0, 1.0]
                    .map(|factor| factor * closure * closure_reported_over_true),
                noise: None,
            }
        })
        .collect();
    (odometry, rotations, positions, closures)
}

/// Helmert variance-component iteration; returns the learned (odometry xy, odometry yaw, closure rot, closure trans) scales.
fn helmert(with_closures: bool) -> (f64, f64, f64, f64) {
    let (mut odometry, rotations, positions, mut closures) = graph(30.0);
    let free: Vec<bool> = (0..rotations.len())
        .map(|keyframe_index| keyframe_index > 0)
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
    let mut scale = [1.0_f64; 4];
    for iteration in 0..15 {
        let solution = solve(&rotations, &positions, &free, &odometry, &closures, &config);
        let Some(evidence) = solution.odometry_error_estimate_evidence else {
            panic!("not factored at iteration {iteration}, scales {scale:?}");
        };
        for (group, (source, rows)) in [(0, [3, 4].as_slice()), (2, [2].as_slice())]
            .into_iter()
            .enumerate()
        {
            let ratio = evidence[source].0 / evidence[source].1;
            scale[group] *= ratio;
            for edge in odometry.iter_mut() {
                for &variance_index in rows {
                    edge.variances[variance_index] *= ratio;
                }
            }
        }
        if with_closures {
            for group in 0..2 {
                let ratio = evidence[4 + group].0 / evidence[4 + group].1;
                scale[2 + group] *= ratio;
                for edge in closures.iter_mut() {
                    for variance_index in 3 * group..3 * group + 3 {
                        edge.variances[variance_index] *= ratio;
                    }
                }
            }
        }
    }
    (scale[0], scale[1], scale[2], scale[3])
}

#[test]
fn learning_the_closures_too_keeps_the_odometry_honest() {
    let (xy_alone, yaw_alone, ..) = helmert(false);
    let (xy, yaw, rotation, closure) = helmert(true);
    eprintln!(
        "odometry alone: xy x{xy_alone:.3} yaw x{yaw_alone:.3} (true 1); jointly: xy x{xy:.3} yaw x{yaw:.3}, closure \
         rotation x{rotation:.4} (true 1/300), translation x{closure:.4} (true 1/30)"
    );
    assert!(
        xy_alone < 0.5,
        "alone, the odometry looks better than it is (xy x{xy_alone})"
    );
    assert!(
        xy.ln().abs() < 0.5 && yaw.ln().abs() < 0.7,
        "jointly the odometry is right (xy x{xy}, yaw x{yaw})"
    );
    assert!(
        (closure * 30.0).ln().abs() < 0.7,
        "jointly the closures are right (x{closure})"
    );
}
