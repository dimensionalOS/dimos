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
    pub fn correlated(
        from: usize,
        to: usize,
        rotation: Mat3,
        translation: Vec3,
        noise: Noise,
    ) -> Edge {
        Edge {
            from,
            to,
            rotation,
            translation,
            variances: std::array::from_fn(|component| noise.covariance[component][component]),
            noise: Some(noise),
        }
    }
    /// Its covariance in `Edge` order (the variances on the diagonal when uncorrelated).
    pub fn covariance(&self) -> Mat6 {
        match &self.noise {
            Some(noise) => noise.covariance,
            None => std::array::from_fn(|row| {
                std::array::from_fn(|col| if row == col { self.variances[row] } else { 0.0 })
            }),
        }
    }
    /// The 3x3 covariance block of components `row..row + 3` with `col..col + 3` (0 = rotation, 3 = translation).
    pub fn covariance_block(&self, row: usize, col: usize) -> Mat3 {
        let covariance = self.covariance();
        std::array::from_fn(|row_offset| {
            std::array::from_fn(|col_offset| covariance[row + row_offset][col + col_offset])
        })
    }
    /// The residual and Jacobians, whitened when correlated, with each component's divisor (variance, or 1 once whitened).
    pub(crate) fn whitened(&self, (residual, jf, jt): Linearized) -> (Linearized, [f64; 6]) {
        match &self.noise {
            Some(noise) => (
                (
                    noise.whiten(&residual),
                    noise.whiten_jacobian(&jf),
                    noise.whiten_jacobian(&jt),
                ),
                [1.0; 6],
            ),
            None => ((residual, jf, jt), self.variances),
        }
    }
    /// The same edge with its covariance times `factor` (> 0): its information divided by `factor`.
    pub fn with_covariance_scaled(&self, factor: f64) -> Edge {
        let mut scaled = *self;
        scaled.variances = self.variances.map(|variance| variance * factor);
        scaled.noise = self.noise.map(|noise| Noise {
            covariance: noise
                .covariance
                .map(|row| row.map(|covariance_value| covariance_value * factor)),
            whitening: noise
                .whitening
                .map(|row| row.map(|whitening_value| whitening_value / factor.sqrt())),
        });
        scaled
    }
    /// Its whitened squared residual `residual`.
    pub(crate) fn whitened_square(&self, residual: &[f64; 6]) -> f64 {
        match &self.noise {
            Some(noise) => noise
                .whiten(residual)
                .iter()
                .map(|value| value * value)
                .sum(),
            None => (0..6)
                .map(|component| {
                    residual[component] * residual[component] / self.variances[component]
                })
                .sum(),
        }
    }
}

/// An edge's roll, pitch and z components (`Edge` order), which a planar solve holds.
pub(crate) const OUT_OF_PLANE: [usize; 3] = [0, 1, 5];

/// `SolveConfig::planar`: the edges with their roll, pitch and z components weightless (zero by construction, held anyway).
pub(crate) fn in_plane(edges: &[Edge]) -> Vec<Edge> {
    edges
        .iter()
        .map(|edge| {
            let mut planar = *edge;
            for component in OUT_OF_PLANE {
                planar.variances[component] = f64::INFINITY;
            }
            planar.noise = planar.noise.map(|noise| noise.in_plane());
            planar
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
    let error_estimate = &config.robot_calibration.odometry_error_estimate;
    let variances = [
        (error_estimate.xy_per_sqrt_m, error_estimate.xy_per_sqrt_rad),
        (error_estimate.z_per_sqrt_m, error_estimate.z_per_sqrt_rad),
        (
            error_estimate.yaw_per_sqrt_m,
            error_estimate.yaw_per_sqrt_rad,
        ),
        (
            error_estimate.tilt_per_sqrt_m,
            error_estimate.tilt_per_sqrt_rad,
        ),
    ]
    .map(|(per_m, per_rad)| per_m * per_m * distance + per_rad * per_rad * turn);
    // planar_pose_graph: the odometry has no z or tilt to drift
    if config.planar_pose_graph {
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
    for keyframe in 1..key_poses.len() {
        let step = step_variances(
            config,
            key_poses.fixed(keyframe - 1),
            key_poses.fixed(keyframe),
        );
        for component in 0..4 {
            sum[component] += step[component];
        }
    }
    sum.map(|total| total / (key_poses.len() - 1) as f64)
}

/// The odometry as pose-graph edges, each at its step's `step_variances`.
pub(crate) fn odometry_edges(key_poses: &KeyFrames, config: &Config) -> Vec<Edge> {
    (1..key_poses.len())
        .map(|keyframe| {
            (
                keyframe - 1,
                [key_poses.fixed(keyframe - 1), key_poses.fixed(keyframe)],
            )
        })
        .map(|(from, pair)| {
            let back = mat3::transpose(&pair[0].rotation_local);
            let [xy, z_variance, yaw, tilt] = step_variances(config, pair[0], pair[1]);
            Edge {
                from,
                to: from + 1,
                rotation: mat3::mat_mul(&back, &pair[1].rotation_local),
                translation: mat3::mat_vec(
                    &back,
                    &mat3::sub(&pair[1].translation_local, &pair[0].translation_local),
                ),
                variances: [tilt, tilt, yaw, xy, xy, z_variance],
                noise: None,
            }
        })
        .collect()
}

/// Committed closures as pose-graph edges, each at its fit's covariance (`CommittedClosure::noise`).
pub(crate) fn closure_edges(closures: impl Iterator<Item = CommittedClosure>) -> Vec<Edge> {
    closures
        .map(|closure| {
            Edge::correlated(
                closure.target_id,
                closure.source_id,
                closure.rotation_offset,
                closure.translation_offset,
                closure.noise,
            )
        })
        .collect()
}

/// Whether a closure's `ends` are both within `span` of some other closure's, so it shares most of its scans with it.
pub fn in_pass_group_of(ends: (usize, usize), others: &[(usize, usize)], span: usize) -> bool {
    others
        .iter()
        .any(|other| ends.0.abs_diff(other.0) <= span && ends.1.abs_diff(other.1) <= span)
}

/// Correlation of two closures' errors from their shared scans, |A ∩ B| / sqrt(|A| |B|), for per-scan-mean errors.
pub fn shared_scans(first_ends: (usize, usize), second_ends: (usize, usize), half: usize) -> f64 {
    let window = |scan: usize| (scan.saturating_sub(half), scan + half);
    let inside = |scan: usize, (start, end): (usize, usize)| start <= scan && scan <= end;
    let (first_window, second_window) = (window(first_ends.0), window(second_ends.0));
    let overlap = (first_window.1.min(second_window.1) + 1)
        .saturating_sub(first_window.0.max(second_window.0));
    let (first_end_alone, second_end_alone) = (
        !inside(first_ends.1, first_window),
        !inside(second_ends.1, second_window),
    );
    let both = overlap
        + (first_end_alone && inside(first_ends.1, second_window)) as usize
        + (second_end_alone && inside(second_ends.1, first_window)) as usize
        + (first_ends.1 == second_ends.1 && first_end_alone && second_end_alone) as usize;
    let size =
        |(start, end): (usize, usize), alone: bool| (end - start + 1 + alone as usize) as f64;
    both as f64
        / (size(first_window, first_end_alone) * size(second_window, second_end_alone)).sqrt()
}

/// Each closure's covariance times 1 + Σ correlations with the others, so closures sharing scans count about once together.
pub fn pass_grouped(closures: &[Edge], ends: &[(usize, usize)], config: &Config) -> Vec<Edge> {
    let half = config.target_half_range(1);
    closures
        .iter()
        .enumerate()
        .map(|(index, edge)| {
            let shared: f64 = (0..ends.len())
                .filter(|&other_index| other_index != index)
                .map(|other_index| shared_scans(ends[index], ends[other_index], half))
                .sum();
            edge.with_covariance_scaled(1.0 + shared)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Identical closures correlate fully, disjoint ones not at all, and a far closure keeps its own covariance.
    #[test]
    fn closures_count_their_shared_scans_once() {
        let config = Config::default();
        let half = config.target_half_range(1);
        assert_eq!(shared_scans((100, 500), (100, 500), half), 1.0);
        assert_eq!(shared_scans((100, 500), (300, 900), half), 0.0);
        // targets 5 apart (half 5): 6 of each 11-keyframe submap shared, different sources outside both: 6 / 12
        assert!((shared_scans((100, 500), (105, 504), half) - 0.5).abs() < 1e-15);
        let noise = Noise::from_covariance(&std::array::from_fn(|row| {
            std::array::from_fn(|col| {
                if row == col {
                    1e-4 * (row + 1) as f64
                } else if row + col == 5 {
                    1e-5
                } else {
                    0.0
                }
            })
        }))
        .unwrap();
        let edge = |from, to| Edge::correlated(from, to, mat3::identity(), [1.0, 0.0, 0.0], noise);
        let closures = [edge(100, 500), edge(105, 504), edge(300, 900)];
        let ends: Vec<(usize, usize)> = closures.iter().map(|edge| (edge.from, edge.to)).collect();
        let grouped = pass_grouped(&closures, &ends, &config);
        for (closure, group_scale) in [(0, 1.5), (1, 1.5), (2, 1.0)] {
            for component in 0..6 {
                let want = closures[closure].variances[component] * group_scale;
                assert!((grouped[closure].variances[component] - want).abs() <= 1e-14 * want);
            }
            // the whitening still inverts the covariance: |U r|^2 = r^T C^-1 r on a residual along one axis
            let residual = [0.0, 0.0, 0.0, 0.01, 0.0, 0.0];
            let direct =
                crate::solve::noise::Noise::from_covariance(&grouped[closure].covariance())
                    .unwrap();
            let (grouped_square, direct_square) = (
                grouped[closure].whitened_square(&residual),
                direct
                    .whiten(&residual)
                    .iter()
                    .map(|value| value * value)
                    .sum::<f64>(),
            );
            assert!(
                (grouped_square - direct_square).abs() <= 1e-9 * direct_square,
                "{grouped_square} vs {direct_square}"
            );
        }
    }
}
