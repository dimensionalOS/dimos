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
            variances: std::array::from_fn(|k| noise.covariance[k][k]),
            noise: Some(noise),
        }
    }
    /// Its covariance in `Edge` order (the variances on the diagonal when uncorrelated).
    pub fn covariance(&self) -> Mat6 {
        match &self.noise {
            Some(noise) => noise.covariance,
            None => std::array::from_fn(|i| {
                std::array::from_fn(|j| if i == j { self.variances[i] } else { 0.0 })
            }),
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
                (
                    noise.whiten(&r),
                    noise.whiten_jacobian(&jf),
                    noise.whiten_jacobian(&jt),
                ),
                [1.0; 6],
            ),
            None => ((r, jf, jt), self.variances),
        }
    }
    /// The same edge with its covariance times `factor` (> 0): its information divided by `factor`.
    pub fn with_covariance_scaled(&self, factor: f64) -> Edge {
        let mut e = *self;
        e.variances = self.variances.map(|v| v * factor);
        e.noise = self.noise.map(|noise| Noise {
            covariance: noise.covariance.map(|row| row.map(|v| v * factor)),
            whitening: noise.whitening.map(|row| row.map(|v| v / factor.sqrt())),
        });
        e
    }
    /// The same edge with its rotation block's covariance times `rotation` and its translation block's times
    /// `translation` (both > 0; the cross block times their geometric mean: S C S with S = diag(sqrt of each)).
    pub fn with_covariance_blocks_scaled(&self, rotation: f64, translation: f64) -> Edge {
        let s: [f64; 6] = std::array::from_fn(|k| {
            if k < 3 {
                rotation.sqrt()
            } else {
                translation.sqrt()
            }
        });
        let mut e = *self;
        e.variances = std::array::from_fn(|k| self.variances[k] * s[k] * s[k]);
        e.noise = self.noise.map(|noise| {
            let covariance = std::array::from_fn(|i| {
                std::array::from_fn(|j| noise.covariance[i][j] * s[i] * s[j])
            });
            // S C S = (S^-1 U^T U S^-1)^-1: the whitening's columns divided by S
            Noise {
                covariance,
                whitening: std::array::from_fn(|i| {
                    std::array::from_fn(|j| noise.whitening[i][j] / s[j])
                }),
            }
        });
        e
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
            c.robot_calibration.odometry_error_estimate.xy_per_sqrt_m,
            c.robot_calibration.odometry_error_estimate.xy_per_sqrt_rad,
        ),
        (
            c.robot_calibration.odometry_error_estimate.z_per_sqrt_m,
            c.robot_calibration.odometry_error_estimate.z_per_sqrt_rad,
        ),
        (
            c.robot_calibration.odometry_error_estimate.yaw_per_sqrt_m,
            c.robot_calibration.odometry_error_estimate.yaw_per_sqrt_rad,
        ),
        (
            c.robot_calibration.odometry_error_estimate.tilt_per_sqrt_m,
            c.robot_calibration
                .odometry_error_estimate
                .tilt_per_sqrt_rad,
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
pub(crate) fn odometry_edges(key_poses: &KeyFrames, config: &Config, noise: [f64; 4]) -> Vec<Edge> {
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
        .map(|l| {
            Edge::correlated(
                l.target_id,
                l.source_id,
                l.rotation_offset,
                l.translation_offset,
                l.noise,
            )
        })
        .collect()
}

/// Whether a closure with `ends` (target, source) falls in the pass group of any of `others`: both ends within `span`
/// of one's, so it shares most of its scans with that one (`shared_scans`).
pub fn in_pass_group_of(ends: (usize, usize), others: &[(usize, usize)], span: usize) -> bool {
    others
        .iter()
        .any(|other| ends.0.abs_diff(other.0) <= span && ends.1.abs_diff(other.1) <= span)
}

/// Correlation of two closures' errors from the scans they use (`ends`: target, source; the target's submap is the
/// keyframes within `half` of it): |A ∩ B| / sqrt(|A| |B|), exact when each error is the mean of independent per-scan
/// contributions over its scans.
pub fn shared_scans(a: (usize, usize), b: (usize, usize), half: usize) -> f64 {
    let window = |t: usize| (t.saturating_sub(half), t + half);
    let inside = |k: usize, (lo, hi): (usize, usize)| lo <= k && k <= hi;
    let (wa, wb) = (window(a.0), window(b.0));
    let overlap = (wa.1.min(wb.1) + 1).saturating_sub(wa.0.max(wb.0));
    let (a_alone, b_alone) = (!inside(a.1, wa), !inside(b.1, wb));
    let both = overlap
        + (a_alone && inside(a.1, wb)) as usize
        + (b_alone && inside(b.1, wa)) as usize
        + (a.1 == b.1 && a_alone && b_alone) as usize;
    let size = |(lo, hi): (usize, usize), alone: bool| (hi - lo + 1 + alone as usize) as f64;
    both as f64 / (size(wa, a_alone) * size(wb, b_alone)).sqrt()
}

/// Each closure at its measured covariance (`ClosureSearch::measured_noise`) times its effective count 1 + Σ_j rho_ij
/// (`shared_scans` over the other committed closures): n measurements at correlation rho carry the information of n independent ones at variance x (1 + (n - 1) rho), so closures that share scans count once together.
pub fn pass_grouped(closures: &[Edge], ends: &[(usize, usize)], config: &Config) -> Vec<Edge> {
    let half = config.target_half_range(1);
    closures
        .iter()
        .enumerate()
        .map(|(i, e)| {
            let shared: f64 = (0..ends.len())
                .filter(|&j| j != i)
                .map(|j| shared_scans(ends[i], ends[j], half))
                .sum();
            e.with_covariance_scaled(1.0 + shared)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Shared scans: identical closures correlate fully, disjoint ones not at all, and a closure's covariance grows by
    /// 1 + the correlations with the others (a far closure keeps its own).
    #[test]
    fn closures_count_their_shared_scans_once() {
        let config = Config::default();
        let half = config.target_half_range(1);
        assert_eq!(shared_scans((100, 500), (100, 500), half), 1.0);
        assert_eq!(shared_scans((100, 500), (300, 900), half), 0.0);
        // targets 5 apart (half 5): 6 of each 11-keyframe submap shared, different sources outside both: 6 / 12
        assert!((shared_scans((100, 500), (105, 504), half) - 0.5).abs() < 1e-15);
        let noise = Noise::from_covariance(&std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                if i == j {
                    1e-4 * (i + 1) as f64
                } else if i + j == 5 {
                    1e-5
                } else {
                    0.0
                }
            })
        }))
        .unwrap();
        let edge = |from, to| Edge::correlated(from, to, mat3::identity(), [1.0, 0.0, 0.0], noise);
        let closures = [edge(100, 500), edge(105, 504), edge(300, 900)];
        let ends: Vec<(usize, usize)> = closures.iter().map(|e| (e.from, e.to)).collect();
        let grouped = pass_grouped(&closures, &ends, &config);
        let k = |_: usize| 1.0;
        for (c, n) in [(0, 1.5), (1, 1.5), (2, 1.0)] {
            for i in 0..6 {
                let want = closures[c].variances[i] * k(i) * n;
                assert!((grouped[c].variances[i] - want).abs() <= 1e-14 * want);
            }
            // the whitening still inverts the covariance: |U r|^2 = r^T C^-1 r on a residual along one axis
            let r = [0.0, 0.0, 0.0, 0.01, 0.0, 0.0];
            let direct =
                crate::solve::noise::Noise::from_covariance(&grouped[c].covariance()).unwrap();
            let (a, b) = (
                grouped[c].whitened_square(&r),
                direct.whiten(&r).iter().map(|v| v * v).sum::<f64>(),
            );
            assert!((a - b).abs() <= 1e-9 * b, "{a} vs {b}");
        }
    }
}
