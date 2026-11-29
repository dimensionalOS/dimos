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

/// Per closure (`ends`: its target and source keyframes), the size of its pass group: closures whose targets and
/// sources both lie within `span` keyframes of another's, chained transitively.
pub fn pass_group_sizes(ends: &[(usize, usize)], span: usize) -> Vec<usize> {
    let mut parent: Vec<usize> = (0..ends.len()).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    // by source, so each closure is compared only with the ones whose source is within span after it
    let mut order: Vec<usize> = (0..ends.len()).collect();
    order.sort_by_key(|&i| (ends[i].1, i));
    for (at, &i) in order.iter().enumerate() {
        for &j in order[at + 1..].iter().take_while(|&&j| ends[j].1 - ends[i].1 <= span) {
            if ends[i].0.abs_diff(ends[j].0) <= span {
                let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                parent[a.max(b)] = a.min(b);
            }
        }
    }
    let roots: Vec<usize> = (0..ends.len()).map(|i| root(&mut parent, i)).collect();
    let mut size = vec![0usize; ends.len()];
    for &r in &roots {
        size[r] += 1;
    }
    roots.iter().map(|&r| size[r]).collect()
}

/// Whether a closure with `ends` (target, source) falls in the pass group of any of `others`: both ends within `span`
/// of one's (the link `pass_group_sizes` chains on), so the solve would count it in that group's one measurement.
pub fn in_pass_group_of(ends: (usize, usize), others: &[(usize, usize)], span: usize) -> bool {
    others.iter().any(|other| ends.0.abs_diff(other.0) <= span && ends.1.abs_diff(other.1) <= span)
}

/// Rule: closures in one pass group (span 2·`target_half_range(1)`) share one error, so each covariance is × its size.
pub fn pass_grouped(closures: &[Edge], ends: &[(usize, usize)], config: &Config) -> Vec<Edge> {
    let sizes = pass_group_sizes(ends, 2 * config.target_half_range(1));
    closures.iter().zip(sizes).map(|(e, n)| if n > 1 { e.with_covariance_scaled(n as f64) } else { *e }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pass_groups_chain_only_overlapping_closures() {
        // span 10: two pass pairs far apart are two groups; a chain whose neighbours overlap is one
        let separate = [(100, 500), (104, 506), (300, 900), (309, 895)];
        assert_eq!(pass_group_sizes(&separate, 10), vec![2, 2, 2, 2]);
        let chained = [(100, 500), (108, 509), (116, 518), (124, 527), (100, 530)];
        assert_eq!(pass_group_sizes(&chained, 10), vec![4, 4, 4, 4, 1]);
        // the same sources at targets past the span are separate closures
        assert_eq!(pass_group_sizes(&[(100, 500), (111, 500)], 10), vec![1, 1]);
        assert_eq!(pass_group_sizes(&[], 10), Vec::<usize>::new());
    }

    #[test]
    fn pass_grouped_scales_each_covariance_by_its_group_size() {
        let config = Config::default();
        assert_eq!(2 * config.target_half_range(1), 10);
        let noise = Noise::from_covariance(&std::array::from_fn(|i| {
            std::array::from_fn(|j| if i == j { 1e-4 * (i + 1) as f64 } else if i + j == 5 { 1e-5 } else { 0.0 })
        }))
        .unwrap();
        let edge = |from, to| Edge::correlated(from, to, mat3::identity(), [1.0, 0.0, 0.0], noise);
        let closures = [edge(100, 500), edge(105, 504), edge(110, 511), edge(300, 900)];
        let ends: Vec<(usize, usize)> = closures.iter().map(|e| (e.from, e.to)).collect();
        let grouped = pass_grouped(&closures, &ends, &config);
        let r = [1e-3, -2e-3, 3e-3, 0.01, -0.02, 0.005];
        for (k, n) in [(0, 3.0), (1, 3.0), (2, 3.0), (3, 1.0)] {
            let (before, after) = (closures[k].covariance(), grouped[k].covariance());
            for i in 0..6 {
                assert_eq!(grouped[k].variances[i], closures[k].variances[i] * n);
                for j in 0..6 {
                    assert!((after[i][j] - before[i][j] * n).abs() <= 1e-15 * before[i][j].abs());
                }
            }
            // its information is one n-th: the whitened square shrinks by n
            let (w, w0) = (grouped[k].whitened_square(&r), closures[k].whitened_square(&r));
            assert!((w * n - w0).abs() <= 1e-12 * w0);
        }
    }
}
