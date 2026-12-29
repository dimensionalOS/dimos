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

//! Shared synthetic trajectories and deterministic noise for the integration tests.
#![allow(dead_code)]

use dimos_gsc_pgo::mat3::{self, Mat3, Vec3};
use dimos_gsc_pgo::solve::Edge;

pub const N: usize = 160;

/// True (yaw, position) of each keyframe on a 40 m square, 1 m apart.
pub fn truth() -> Vec<(f64, Vec3)> {
    (0..N)
        .map(|keyframe_index| {
            let (side, along) = (keyframe_index / 40, (keyframe_index % 40) as f64);
            let yaw = side as f64 * std::f64::consts::FRAC_PI_2;
            let corner = [[0.0, 0.0], [40.0, 0.0], [40.0, 40.0], [0.0, 40.0]][side];
            (
                yaw,
                [
                    corner[0] + along * yaw.cos(),
                    corner[1] + along * yaw.sin(),
                    0.0,
                ],
            )
        })
        .collect()
}

/// Deterministic noise uniform on [-1, 1).
pub fn noise(keyframe_index: usize, stream: f64) -> f64 {
    ((keyframe_index as f64 * 12.9898 + stream * 78.233).sin() * 43758.5453).rem_euclid(1.0) * 2.0
        - 1.0
}

/// Odometry along `truth` with errors matching its stated variances, and its dead-reckoned poses.
pub fn odometry(truth: &[(f64, Vec3)]) -> (Vec<Edge>, Vec<Mat3>, Vec<Vec3>) {
    let (heading_sigma, step_sigma) = (0.02, 0.03);
    // uniform on [-sqrt3 sigma, sqrt3 sigma] has standard deviation sigma
    let noise_sampler = |keyframe_index: usize, stream: f64, sigma: f64| {
        noise(keyframe_index, stream) * 3f64.sqrt() * sigma
    };
    let edges: Vec<Edge> = (1..N)
        .map(|keyframe_index| {
            let ((yaw_a, previous_position), (yaw_b, current_position)) =
                (truth[keyframe_index - 1], truth[keyframe_index]);
            let step = mat3::mat_vec(
                &mat3::transpose(&mat3::rot_z(yaw_a)),
                &mat3::sub(&current_position, &previous_position),
            );
            Edge {
                from: keyframe_index - 1,
                to: keyframe_index,
                rotation: mat3::rot_z(
                    yaw_b - yaw_a + noise_sampler(keyframe_index, 1.0, heading_sigma),
                ),
                translation: [
                    step[0] + noise_sampler(keyframe_index, 2.0, step_sigma),
                    step[1] + noise_sampler(keyframe_index, 3.0, step_sigma),
                    step[2],
                ],
                variances: [
                    1e-6,
                    1e-6,
                    heading_sigma.powi(2),
                    step_sigma.powi(2),
                    step_sigma.powi(2),
                    1e-6,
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
    (edges, rotations, positions)
}

/// Deterministic uniform on (0, 1).
pub fn uniform(keyframe_index: usize, stream: f64) -> f64 {
    ((keyframe_index as f64 * 12.9898 + stream * 78.233).sin() * 43758.5453)
        .rem_euclid(1.0)
        .max(1e-12)
}

/// Deterministic standard normal (Box-Muller).
pub fn normal(keyframe_index: usize, stream: f64) -> f64 {
    (-2.0 * uniform(keyframe_index, stream).ln()).sqrt()
        * (std::f64::consts::TAU * uniform(keyframe_index, stream + 0.5)).cos()
}
