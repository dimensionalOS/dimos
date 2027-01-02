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

//! `odometry_error_estimate_evidence` recovers odometry noise stated 25x too high (xy) and 7x too low (yaw).

use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::solve::{solve, Edge, GncBentState, SolveConfig};

mod common;
use common::normal;

#[test]
fn residuals_measure_translation_and_heading_noise_apart() {
    // laps of a 20 m square, 1 m keyframes, exact closures at every corner after the first lap
    let (true_xy, true_yaw) = (4e-6_f64, 2e-5_f64);
    let (reported_xy, reported_yaw) = (true_xy * 25.0, true_yaw / 7.0);
    let keyframe_count = 400;
    let truth: Vec<(f64, Vec3)> = {
        let mut out = vec![(0.0, [0.0; 3])];
        for keyframe_index in 1..keyframe_count {
            let (yaw, position) = out[keyframe_index - 1];
            let turn = if keyframe_index % 20 == 0 {
                std::f64::consts::FRAC_PI_2
            } else {
                0.0
            };
            out.push((
                yaw + turn,
                mat3::add(&position, &[yaw.cos(), yaw.sin(), 0.0]),
            ));
        }
        out
    };
    let odometry: Vec<Edge> = (1..keyframe_count)
        .map(|keyframe_index| {
            let ((yaw_a, position_a), (yaw_b, position_b)) =
                (truth[keyframe_index - 1], truth[keyframe_index]);
            let step = mat3::mat_vec(
                &mat3::transpose(&mat3::rot_z(yaw_a)),
                &mat3::sub(&position_b, &position_a),
            );
            Edge {
                from: keyframe_index - 1,
                to: keyframe_index,
                rotation: mat3::rot_z(
                    yaw_b - yaw_a + true_yaw.sqrt() * normal(keyframe_index, 1.0),
                ),
                translation: [
                    step[0] + true_xy.sqrt() * normal(keyframe_index, 2.0),
                    step[1] + true_xy.sqrt() * normal(keyframe_index, 3.0),
                    0.0,
                ],
                variances: [1e-8, 1e-8, reported_yaw, reported_xy, reported_xy, 1e-8],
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
    let closures: Vec<Edge> = (80..keyframe_count)
        .step_by(20)
        .map(|keyframe_index| {
            let target = keyframe_index % 80;
            let ((yaw_t, pt), (yaw_s, ps)) = (truth[target], truth[keyframe_index]);
            Edge {
                from: target,
                to: keyframe_index,
                rotation: mat3::rot_z(yaw_s - yaw_t),
                translation: mat3::mat_vec(
                    &mat3::transpose(&mat3::rot_z(yaw_t)),
                    &mat3::sub(&ps, &pt),
                ),
                variances: [1e-8; 6],
                noise: None,
            }
        })
        .collect();
    let free: Vec<bool> = (0..keyframe_count)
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
    // Helmert's iteration: rescale each source by its ratio and re-solve until the ratios settle at 1
    let mut odometry = odometry;
    let mut scale = [1.0_f64; 4];
    let mut evidence = [(0.0, 0.0); 6];
    for _ in 0..20 {
        let solution = solve(&rotations, &positions, &free, &odometry, &closures, &config);
        evidence = solution.odometry_error_estimate_evidence.expect("factored");
        for (source, ks) in [(0, [3, 4].as_slice()), (2, [2].as_slice())] {
            let ratio = evidence[source].0 / evidence[source].1;
            scale[source] *= ratio;
            for edge in odometry.iter_mut() {
                for &variance_index in ks {
                    edge.variances[variance_index] *= ratio;
                }
            }
        }
    }
    let ratio = |source: usize| scale[source];
    eprintln!(
        "xy: x{:.3} of reported (true 1/25 = 0.04, redundancy {:.1}); yaw: x{:.2} (true 7, redundancy {:.1})",
        ratio(0),
        evidence[0].1,
        ratio(2),
        evidence[2].1
    );
    assert!(
        evidence[0].1 > 1.0 && evidence[2].1 > 1.0,
        "the loops give redundancy"
    );
    assert!((ratio(0) / 0.04).ln().abs() < 0.7, "xy ratio {}", ratio(0));
    assert!((ratio(2) / 7.0).ln().abs() < 0.5, "yaw ratio {}", ratio(2));
}
