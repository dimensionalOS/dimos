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

//! How much more error the committed closures have than their fits' covariances state, measured from the closures
//! themselves (variance component estimation, Förstner 1979 / Koch 1999): two closures of one pass predict each other
//! through the odometry between their sources and between their targets, and per component (rotation, translation; the
//! components `RobotCalibration::icp_distrust` states) the median of that disagreement's chi-square against both stated
//! covariances over the chi-square's own median is the factor that component's covariance misses by.

use crate::mat3::{self, Mat3, Vec3};
use crate::solve::noise::Mat6;
use crate::solve::residuals::{exp, log};

/// The factors (>= 1; rotation, translation) the closures' stated covariances miss their errors by, and how many closure
/// pairs measured them.
/// Pairs are closures whose targets and sources are both within `span` keyframes (their target submaps touch), so the
/// odometry between them adds next to nothing; two such closures share scans, which only makes them agree more, so the
/// factor is a lower bound. Under 1 (fits better than stated) it stays 1: a fit's covariance is its best case.
/// `closures`: (target, source, rotation, translation, covariance in `Edge` order); `local(k)`: keyframe k's odometry pose.
pub fn loop_error_variance_scale(
    closures: &[(usize, usize, Mat3, Vec3, Mat6)],
    local: impl Fn(usize) -> (Mat3, Vec3),
    span: usize,
) -> ([f64; 2], usize) {
    // the odometry pose of keyframe b in keyframe a's frame
    let relative = |a: usize, b: usize| {
        let ((ra, pa), (rb, pb)) = (local(a), local(b));
        let back = mat3::transpose(&ra);
        (mat3::mat_mul(&back, &rb), mat3::mat_vec(&back, &mat3::sub(&pb, &pa)))
    };
    let (mut rotation_chi2, mut translation_chi2) = (Vec::new(), Vec::new());
    for i in 0..closures.len() {
        let (ti, si, rotation_offset_i, translation_offset_i, ci_cov) = &closures[i];
        for (tj, sj, rotation_offset_j, translation_offset_j, cj_cov) in &closures[i + 1..] {
            if si == sj || si.abs_diff(*sj) > span || ti.abs_diff(*tj) > span {
                continue;
            }
            let (source_step, target_step) = (relative(*si, *sj), relative(*ti, *tj));
            // closure j's residual (the solve's: rotation Log((Rt Rm)ᵀ Rs), translation Rtᵀ (ps - pt) - t) with target i at
            // the origin, source i placed by closure i perturbed by d, source j by the odometry from it
            let residual = |d: &[f64; 6]| -> [f64; 6] {
                let rotation_i: Mat3 = mat3::mat_mul(rotation_offset_i, &exp([d[0], d[1], d[2]]));
                let position_i: Vec3 = mat3::add(translation_offset_i, &[d[3], d[4], d[5]]);
                let rotation_j = mat3::mat_mul(&rotation_i, &source_step.0);
                let position_j = mat3::add(&position_i, &mat3::mat_vec(&rotation_i, &source_step.1));
                let (target_rotation, target_position) = target_step;
                let w = log(&mat3::mat_mul(
                    &mat3::transpose(&mat3::mat_mul(&target_rotation, rotation_offset_j)),
                    &rotation_j,
                ));
                let t = mat3::sub(
                    &mat3::mat_vec(&mat3::transpose(&target_rotation), &mat3::sub(&position_j, &target_position)),
                    translation_offset_j,
                );
                [w[0], w[1], w[2], t[0], t[1], t[2]]
            };
            let r0 = residual(&[0.0; 6]);
            // closure i's error carried into closure j's residual (forward differences)
            let step = 1e-6;
            let mut jacobian: Mat6 = [[0.0; 6]; 6];
            for c in 0..6 {
                let mut d = [0.0; 6];
                d[c] = step;
                let r = residual(&d);
                for (row, (v, v0)) in jacobian.iter_mut().zip(r.iter().zip(&r0)) {
                    row[c] = (v - v0) / step;
                }
            }
            let carried = crate::solve::noise::mat6_mul(
                &crate::solve::noise::mat6_mul(&jacobian, ci_cov),
                &crate::solve::noise::transpose6(&jacobian),
            );
            let covariance: Mat6 = std::array::from_fn(|a| std::array::from_fn(|b| cj_cov[a][b] + carried[a][b]));
            // each component against its own block (its marginal covariance)
            let block_chi2 = |at: usize| {
                let block: Mat3 = std::array::from_fn(|a| std::array::from_fn(|b| covariance[at + a][at + b]));
                let r: Vec3 = [r0[at], r0[at + 1], r0[at + 2]];
                mat3::inverse(&block).map(|inverse| r.iter().zip(mat3::mat_vec(&inverse, &r)).map(|(a, b)| a * b).sum::<f64>())
            };
            if let (Some(rotation), Some(translation)) = (block_chi2(0), block_chi2(3)) {
                rotation_chi2.push(rotation);
                translation_chi2.push(translation);
            }
        }
    }
    let pairs = rotation_chi2.len();
    // each component's median over the chi-square median on its 3 dof
    let factor = |mut chi2: Vec<f64>| {
        if chi2.is_empty() {
            return 1.0;
        }
        chi2.sort_by(f64::total_cmp);
        (chi2[chi2.len() / 2] / crate::solve::landmarks::chi2_inverse(0.5, 3)).max(1.0)
    };
    ([factor(rotation_chi2), factor(translation_chi2)], pairs)
}

/// `edge` with its rotation block's covariance x `factors[0]` and its translation block's x `factors[1]` (the cross terms
/// by the square roots, so the correlations stay).
pub fn scaled_components(edge: &crate::solve::Edge, factors: [f64; 2]) -> crate::solve::Edge {
    let s: [f64; 6] = std::array::from_fn(|k| factors[k / 3].sqrt());
    let covariance = edge.covariance();
    match crate::solve::Noise::from_covariance(&std::array::from_fn(|i| std::array::from_fn(|j| covariance[i][j] * s[i] * s[j]))) {
        Some(noise) => crate::solve::Edge::correlated(edge.from, edge.to, edge.rotation, edge.translation, noise),
        None => edge.clone(),
    }
}
