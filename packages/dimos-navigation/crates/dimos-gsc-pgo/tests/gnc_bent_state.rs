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

//! huge_l1 0.0.6: far-off closures bend the chain in GNC's loose rounds, then are rejected; the map must be the odometry chain.

use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::solve::{solve, Edge, GncBentState, SolveConfig};

/// Keyframes on a straight 1 m-step walk: long enough that the bend's levers leave a warm-started LM stuck.
const KEYFRAMES: usize = 1500;
/// An odometry step's stated translation variance (m²).
const STEP_VARIANCE: f64 = 1e-4;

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

/// Max distance (m) of the solve from the odometry chain, and its final cost, once GNC rejected every closure.
fn rejected_closures(handling: GncBentState) -> (f64, f64) {
    let poses: Vec<(Mat3, Vec3)> = (0..KEYFRAMES)
        .map(|keyframe_index| (mat3::identity(), [keyframe_index as f64, 0.0, 0.0]))
        .collect();
    let odometry: Vec<Edge> = (1..KEYFRAMES)
        .map(|keyframe_index| {
            between(
                &poses,
                keyframe_index - 1,
                keyframe_index,
                [
                    1e-8,
                    1e-8,
                    1e-5,
                    STEP_VARIANCE,
                    STEP_VARIANCE,
                    STEP_VARIANCE,
                ],
            )
        })
        .collect();
    // three closures far off the odometry: each puts a far end of the walk back at an early keyframe, turned a little
    let closures: Vec<Edge> = (0..3)
        .map(|closure_index| Edge {
            translation: [0.0; 3],
            rotation: mat3::rot_z(0.3 * closure_index as f64),
            ..between(
                &poses,
                closure_index * KEYFRAMES / 6,
                KEYFRAMES - 1 - 7 * closure_index,
                [1e-3; 6],
            )
        })
        .collect();
    let solution = solve(
        &poses.iter().map(|pose| pose.0).collect::<Vec<_>>(),
        &poses.iter().map(|pose| pose.1).collect::<Vec<_>>(),
        &(0..KEYFRAMES)
            .map(|keyframe_index| keyframe_index > 0)
            .collect::<Vec<_>>(),
        &odometry,
        &closures,
        &SolveConfig {
            covariance_tip: None,
            gnc_inlier_probability: 0.95,
            gnc_mu_growth: 1.4,
            gnc_max_rounds: 100,
            gnc_relative_cost_tolerance: 1e-5,
            gnc_least_start_mu: 1e-6,
            gnc_least_previous_cost: 1e-7,
            gnc_bent_state: handling,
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
        },
    );
    assert_eq!(
        solution.closure_weights,
        vec![0.0; 3],
        "GNC should reject every closure that far off the odometry"
    );
    assert!(solution.converged);
    let from_odometry = (0..KEYFRAMES)
        .map(|keyframe_index| {
            mat3::norm(&mat3::sub(
                &solution.positions[keyframe_index],
                &poses[keyframe_index].1,
            ))
        })
        .fold(0.0, f64::max);
    eprintln!(
        "{handling:?}: {from_odometry} m from the odometry chain, final cost {:e}",
        solution.error
    );
    (from_odometry, solution.error)
}

/// The all-rejected optimum, within LM's stop (a drop under 1e-5 x (cost + 1)) and one odometry step's stated sd.
fn assert_at_the_odometry((from_odometry, error): (f64, f64)) {
    assert!(
        error < 1e-5,
        "final cost {error:e}, the all-rejected optimum is 0"
    );
    assert!(
        from_odometry < STEP_VARIANCE.sqrt(),
        "{from_odometry} m from the odometry chain (the optimum)"
    );
}

#[test]
fn rc4_polish_from_the_start_undoes_the_bend() {
    assert_at_the_odometry(rejected_closures(GncBentState::Rc4));
}

#[test]
fn gtsam_rounds_from_the_start_leave_no_bend() {
    assert_at_the_odometry(rejected_closures(GncBentState::Gtsam));
}
