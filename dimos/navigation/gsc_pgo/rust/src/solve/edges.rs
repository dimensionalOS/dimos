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

//! Pose-graph edges: relative poses with their noise, from the odometry (its error estimate per step) and the closures.

use crate::gsc_pgo::{CommittedClosure, Config};
use crate::mat3::{self, Mat3, Vec3};
use crate::solve::noise::{Mat6, Noise};
use crate::solve::residuals::Linearized;
use crate::store::KeyFrames;

/// Relative pose `from` -> `to` in `from`'s frame (R_to = R_from rotation, p_to = p_from + R_from translation).
#[derive(Clone, Copy, Debug)]
pub struct Edge {
    pub from: usize,
    pub to: usize,
    pub rotation: Mat3,
    pub translation: Vec3,
    /// Per residual component (rotation, then translation), its variance: the covariance's diagonal when `noise` is set.
    pub variances: [f64; 6],
    /// Correlated noise (a closure's fit covariance); None = independent components at `variances`.
    pub noise: Option<Noise>,
}

impl Edge {
    /// An edge with correlated `noise` (its variances the covariance's diagonal).
    pub fn correlated(from: usize, to: usize, rotation: Mat3, translation: Vec3, noise: Noise) -> Edge {
        Edge {
            from,
            to,
            rotation,
            translation,
            variances: std::array::from_fn(|k| noise.covariance[k][k]),
            noise: Some(noise),
        }
    }
    /// Its covariance in `Edge` order (the variances on the diagonal when uncorrelated).
    pub fn covariance(&self) -> Mat6 {
        match &self.noise {
            Some(noise) => noise.covariance,
            None => std::array::from_fn(|i| std::array::from_fn(|j| if i == j { self.variances[i] } else { 0.0 })),
        }
    }
    /// The 3x3 covariance block of components `row..row + 3` with `col..col + 3` (0 = rotation, 3 = translation).
    pub fn covariance_block(&self, row: usize, col: usize) -> Mat3 {
        let covariance = self.covariance();
        std::array::from_fn(|i| std::array::from_fn(|j| covariance[row + i][col + j]))
    }
    /// The residual and Jacobians whitened when correlated, with each component's divisor (its variances when
    /// uncorrelated, 1 once whitened): the whitened square is Σ r_k² / divisor_k.
    pub(crate) fn whitened(&self, (r, jf, jt): Linearized) -> (Linearized, [f64; 6]) {
        match &self.noise {
            Some(noise) => (
                (noise.whiten(&r), noise.whiten_jacobian(&jf), noise.whiten_jacobian(&jt)),
                [1.0; 6],
            ),
            None => ((r, jf, jt), self.variances),
        }
    }
    /// Its whitened squared residual r.
    pub(crate) fn whitened_square(&self, r: &[f64; 6]) -> f64 {
        match &self.noise {
            Some(noise) => noise.whiten(r).iter().map(|v| v * v).sum(),
            None => (0..6).map(|k| r[k] * r[k] / self.variances[k]).sum(),
        }
    }
}

/// An edge's roll, pitch and z components (`Edge` order), which a planar solve holds.
pub(crate) const OUT_OF_PLANE: [usize; 3] = [0, 1, 5];

/// `SolveConfig::planar`: the edges with their roll, pitch and z components weightless (zero by construction, held anyway).
pub(crate) fn in_plane(edges: &[Edge]) -> Vec<Edge> {
    edges
        .iter()
        .map(|e| {
            let mut e = *e;
            for k in OUT_OF_PLANE {
                e.variances[k] = f64::INFINITY;
            }
            e.noise = e.noise.map(|noise| noise.in_plane());
            e
        })
        .collect()
}

/// The reported odometry variance of one keyframe step (xy, z, yaw, roll/pitch) from the keyframes' fixed data.
pub(crate) fn step_variances(
    config: &Config,
    from: &crate::store::KeyFixed,
    to: &crate::store::KeyFixed,
) -> [f64; 4] {
    let distance = mat3::norm(&mat3::sub(&to.translation_local, &from.translation_local));
    let turn = mat3::angular_distance(&from.rotation_local, &to.rotation_local);
    motion_variances(config, distance, turn)
}

/// The reported odometry variance (xy, z, yaw, roll/pitch) of `distance` m travelled while turning `turn` rad.
pub fn motion_variances(config: &Config, distance: f64, turn: f64) -> [f64; 4] {
    let c = config;
    let variances = [
        (
            c.odometry_error_estimate_xy_per_sqrt_m,
            c.odometry_error_estimate_xy_per_sqrt_rad,
        ),
        (
            c.odometry_error_estimate_z_per_sqrt_m,
            c.odometry_error_estimate_z_per_sqrt_rad,
        ),
        (
            c.odometry_error_estimate_yaw_per_sqrt_m,
            c.odometry_error_estimate_yaw_per_sqrt_rad,
        ),
        (
            c.odometry_error_estimate_tilt_per_sqrt_m,
            c.odometry_error_estimate_tilt_per_sqrt_rad,
        ),
    ]
    .map(|(per_m, per_rad)| per_m * per_m * distance + per_rad * per_rad * turn);
    // planar_pose_graph: the odometry has no z or tilt to drift
    if c.planar_pose_graph {
        [variances[0], 0.0, variances[2], 0.0]
    } else {
        variances
    }
}

/// The mean of `step_variances` over the odometry so far (before two keyframes, a step of the keyframe thresholds).
pub(crate) fn mean_step_variances(key_poses: &KeyFrames, config: &Config) -> [f64; 4] {
    if key_poses.len() < 2 {
        return motion_variances(
            config,
            config.keyframe_min_distance_meters,
            config.keyframe_min_rotation_degrees.to_radians(),
        );
    }
    let mut sum = [0.0; 4];
    for k in 1..key_poses.len() {
        let step = step_variances(config, key_poses.fixed(k - 1), key_poses.fixed(k));
        for c in 0..4 {
            sum[c] += step[c];
        }
    }
    sum.map(|s| s / (key_poses.len() - 1) as f64)
}

/// The odometry as pose-graph edges: each step's `step_variances` times `noise` (xy, z, yaw, roll/pitch ratios).
pub(crate) fn odometry_edges(
    key_poses: &KeyFrames,
    config: &Config,
    noise: [f64; 4],
) -> Vec<Edge> {
    (1..key_poses.len())
        .map(|k| (k - 1, [key_poses.fixed(k - 1), key_poses.fixed(k)]))
        .map(|(i, pair)| {
            let back = mat3::transpose(&pair[0].rotation_local);
            let step = step_variances(config, pair[0], pair[1]);
            let [xy, z, yaw, tilt]: [f64; 4] = std::array::from_fn(|c| step[c] * noise[c]);
            Edge {
                from: i,
                to: i + 1,
                rotation: mat3::mat_mul(&back, &pair[1].rotation_local),
                translation: mat3::mat_vec(
                    &back,
                    &mat3::sub(&pair[1].translation_local, &pair[0].translation_local),
                ),
                variances: [tilt, tilt, yaw, xy, xy, z],
                noise: None,
            }
        })
        .collect()
}

/// Committed closures as pose-graph edges, each at its fit's covariance (`CommittedClosure::noise`).
pub(crate) fn closure_edges(closures: impl Iterator<Item = CommittedClosure>) -> Vec<Edge> {
    closures
        .map(|l| Edge::correlated(l.target_id, l.source_id, l.rotation_offset, l.translation_offset, l.noise))
        .collect()
}
