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

//! Chance the newest scan overlaps an earlier, unclosed stretch: PPK of each keyframe's position uncertainty with a sensor-range blob.

use crate::gsc_pgo::{Config, GscPgo};
use crate::mat3::{self, add_mat, det, skew, sub_mat, Mat3, Vec3};
use crate::solve::odometry_edges;
use crate::store::KeyFrames;

#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "native", derive(serde::Serialize))]
pub struct LoopOverlap {
    /// Chance the newest scan overlaps an earlier unresolved stretch (keyframes a sensor range apart are independent).
    pub unresolved_loop_probability: f64,
    /// log10 of hazard H (probability = 1 - e^-H), finite where probability underflows; -inf if nothing can overlap.
    pub log10_hazard: f64,
    /// Display pressure in [0, 1]: log-compressed hazard below 0.5 (`soft_pressure_half_log10_hazard`), linear above.
    pub soft_pressure: f64,
    /// Sum over those keyframes of the overlap chance (resolved or not).
    pub expected_overlaps: f64,
    /// The keyframe with the highest unresolved overlap chance, and that chance.
    pub most_likely_keyframe: usize,
    pub most_likely_probability: f64,
}

pub(crate) type Sums = [Mat3; 4];

/// `v^T m^-1 v` for a symmetric positive-definite `m` (Cramer's rule).
fn quadratic_inverse(matrix: &Mat3, vector: &Vec3) -> f64 {
    let determinant = det(matrix);
    let adjugate: Mat3 = std::array::from_fn(|row| {
        std::array::from_fn(|column| {
            let (rows, columns) = (
                [(column + 1) % 3, (column + 2) % 3],
                [(row + 1) % 3, (row + 2) % 3],
            );
            matrix[rows[0]][columns[0]] * matrix[rows[1]][columns[1]]
                - matrix[rows[0]][columns[1]] * matrix[rows[1]][columns[0]]
        })
    });
    (0..3)
        .map(|row| {
            (0..3)
                .map(|column| vector[row] * adjugate[row][column] * vector[column])
                .sum::<f64>()
        })
        .sum::<f64>()
        / determinant
}

/// Prefix sums over odometry steps so any lever-arm sum is O(1); `scale` multiplies each source's variances (None = as stated).
pub(crate) fn odometry_error_estimate_sums(
    key_poses: &KeyFrames,
    config: &Config,
    scale: Option<[f64; 4]>,
) -> Vec<Sums> {
    let zero = [[0.0; 3]; 3];
    let mut sums = vec![[zero; 4]];
    for mut edge in odometry_edges(key_poses, config) {
        if let Some(scale) = scale {
            // `Edge` order: tilt, tilt, yaw, xy, xy, z
            for (variance, source) in edge.variances.iter_mut().zip([3, 3, 2, 0, 0, 1]) {
                *variance *= scale[source];
            }
        }
        let (from, to) = (&key_poses.get(edge.from), &key_poses.get(edge.to));
        let world = |rotation: &Mat3, variances: [f64; 3]| -> Mat3 {
            let scaled: Mat3 = std::array::from_fn(|row| {
                std::array::from_fn(|column| rotation[row][column] * variances[column])
            });
            mat3::mat_mul(&scaled, &mat3::transpose(rotation))
        };
        let translation = world(
            &from.rotation_global,
            [edge.variances[3], edge.variances[4], edge.variances[5]],
        );
        let rotation = world(
            &to.rotation_global,
            [edge.variances[0], edge.variances[1], edge.variances[2]],
        );
        let lever = skew(&to.translation_global);
        let rotation_lever = mat3::mat_mul(&rotation, &mat3::transpose(&lever));
        let lever_rotation_lever = mat3::mat_mul(&lever, &rotation_lever);
        let last = sums.last().unwrap();
        sums.push([
            add_mat(&last[0], &translation),
            add_mat(&last[1], &rotation),
            add_mat(&last[2], &rotation_lever),
            add_mat(&last[3], &lever_rotation_lever),
        ]);
    }
    sums
}

/// Position covariance of keyframe `to` (at `newest`) as seen from keyframe `reference`, along the odometry chain.
pub(crate) fn odometry_covariance(
    sums: &[Sums],
    reference: usize,
    to: usize,
    newest: &Vec3,
) -> Mat3 {
    let last = &sums[to];
    let between: Sums =
        std::array::from_fn(|component| sub_mat(&last[component], &sums[reference][component]));
    let lever = skew(newest);
    let cross = mat3::mat_mul(&lever, &between[2]);
    let swing = sub_mat(
        &add_mat(
            &mat3::mat_mul(
                &mat3::mat_mul(&lever, &between[1]),
                &mat3::transpose(&lever),
            ),
            &between[3],
        ),
        &add_mat(&cross, &mat3::transpose(&cross)),
    );
    add_mat(&between[0], &swing)
}

/// The odometry chain's covariance (`Edge` order) of keyframe `to`'s pose relative to `reference`, translation taken at point `at`.
pub(crate) fn odometry_relative_covariance(
    sums: &[Sums],
    reference: usize,
    to: usize,
    at: &Vec3,
) -> crate::solve::Mat6 {
    let rotation = sub_mat(&sums[to][1], &sums[reference][1]);
    let rotation_lever = sub_mat(&sums[to][2], &sums[reference][2]);
    let cross = sub_mat(
        &mat3::transpose(&rotation_lever),
        &mat3::mat_mul(&skew(at), &rotation),
    );
    crate::solve::noise::blocks6(
        &rotation,
        &mat3::transpose(&cross),
        &cross,
        &odometry_covariance(sums, reference, to, at),
    )
}

/// Squared Mahalanobis distance a 3-D Gaussian stays under with probability `probability` (inverse chi-square, 3 dof).
pub(crate) fn chi2_inverse_3dof(probability: f64) -> f64 {
    crate::solve::landmarks::chi2_inverse(probability, 3)
}

/// The x where the increasing `cdf` reaches `probability`: bracketed by doubling, then bisected until no f64 lies between the bounds.
pub(crate) fn chi2_inverse(probability: f64, cdf: impl Fn(f64) -> f64) -> f64 {
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    while hi.is_finite() && cdf(hi) < probability {
        (lo, hi) = (hi, 2.0 * hi);
    }
    loop {
        let midpoint = 0.5 * (lo + hi);
        if midpoint <= lo || midpoint >= hi {
            return midpoint;
        }
        if cdf(midpoint) < probability {
            lo = midpoint;
        } else {
            hi = midpoint;
        }
    }
}

/// Whether `keyframe_a` and `keyframe_b` could be one place: offset within `cutoff` Mahalanobis of their odometry drift plus `radius`.
pub(crate) fn could_be_same_place(
    key_poses: &KeyFrames,
    sums: &[Sums],
    keyframe_a: usize,
    keyframe_b: usize,
    radius: f64,
    cutoff: f64,
) -> bool {
    let (from, to) = (keyframe_a.min(keyframe_b), keyframe_a.max(keyframe_b));
    let (p_from, p_to) = (key_poses.position(from), key_poses.position(to));
    let covariance = add_mat(
        &odometry_covariance(sums, from, to, &p_to),
        &[
            [radius * radius, 0.0, 0.0],
            [0.0, radius * radius, 0.0],
            [0.0, 0.0, radius * radius],
        ],
    );
    quadratic_inverse(&covariance, &mat3::sub(&p_to, &p_from)) <= cutoff
}

/// What the loop-overlap pressure reads; `keyframe_reach` is (sum, count), `solved_relative_covariance` is (tip, covs).
pub(crate) struct OverlapInputs<'a> {
    pub(crate) key_poses: &'a KeyFrames,
    pub(crate) config: &'a Config,
    pub(crate) keyframe_reach: (f64, usize),
    pub(crate) solved_relative_covariance: Option<(usize, &'a [Mat3])>,
}

/// Owned `OverlapInputs`, taken by a pressure job at dispatch.
#[derive(Clone)]
pub(crate) struct OverlapSnapshot {
    key_poses: KeyFrames,
    config: Config,
    keyframe_reach: (f64, usize),
    solved_relative_covariance: Option<(usize, std::sync::Arc<Vec<Mat3>>)>,
    committed_closures: crate::store::Closures,
}

impl OverlapSnapshot {
    pub(crate) fn inputs(&self) -> OverlapInputs<'_> {
        OverlapInputs {
            key_poses: &self.key_poses,
            config: &self.config,
            keyframe_reach: self.keyframe_reach,
            solved_relative_covariance: self
                .solved_relative_covariance
                .as_ref()
                .map(|(tip, covariance)| (*tip, covariance.as_slice())),
        }
    }
    /// (keyframes, committed closures): what a pressure job's cost grows with.
    pub(crate) fn size(&self) -> (usize, usize) {
        (self.key_poses.len(), self.committed_closures.len())
    }
}

impl GscPgo {
    /// O(1) snapshot of the pressure inputs (shared handles, no copies).
    pub(crate) fn overlap_snapshot(&self) -> OverlapSnapshot {
        OverlapSnapshot {
            key_poses: self.key_poses.clone(),
            config: self.config.clone(),
            keyframe_reach: self.keyframe_reach,
            solved_relative_covariance: self.solved_relative_covariance.clone(),
            committed_closures: self.committed_closures.clone(),
        }
    }
}

impl<'a> OverlapInputs<'a> {
    /// Mirrors `GscPgo::newest_closure_target`.
    fn newest_closure_target(&self) -> usize {
        (self.key_poses.len() - 1).saturating_sub(self.config.target_half_range(1) + 1)
    }
    /// Earlier keyframes' uncertainty as seen from `reference`; None before any scan reach (sensor range = mean).
    pub(crate) fn overlap_model(&self, reference: usize) -> Option<OverlapModel<'a>> {
        let (reach_sum, reach_count) = self.keyframe_reach;
        let sensor_range = reach_sum / reach_count.max(1) as f64;
        if sensor_range <= 0.0 || reference == 0 || reference >= self.key_poses.len() {
            return None;
        }
        let newest = self.key_poses.position(reference);
        let sums = odometry_error_estimate_sums(self.key_poses, self.config, None);
        let (solved_tip, solved) = match self.solved_relative_covariance {
            Some((tip, covariance)) if tip <= reference => (tip, covariance),
            _ => (0, &[] as &[Mat3]),
        };
        // solved keyframes: solved covariance + odometry tip->reference + tip heading swing (odometry upper bound)
        let since_solve = odometry_covariance(&sums, solved_tip, reference, &newest);
        let tip_lever = skew(&mat3::sub(&newest, &self.key_poses.position(solved_tip)));
        Some(OverlapModel {
            key_poses: self.key_poses,
            sums,
            solved,
            solved_tip,
            since_solve,
            tip_lever,
            reference,
            newest,
            sensor_range,
            search_radius: self.config.closure_search_radius,
        })
    }

    /// See `LoopOverlap`; None until a keyframe's scan has given a sensor range.
    pub(crate) fn loop_overlap(&self) -> Option<LoopOverlap> {
        let model = self.overlap_model(self.key_poses.len().checked_sub(1)?)?;
        let mut overlap = LoopOverlap::default();
        let mut none_overlap = 1.0;
        let mut last_counted: Option<Vec3> = None;
        let mut ln_hazards = Vec::new();
        for keyframe in 0..self.newest_closure_target().min(self.key_poses.len()) {
            let position = self.key_poses.position(keyframe);
            // keyframes closer than a sensor range along the path see the same place: count one of them
            if last_counted.is_some_and(|last_position| {
                mat3::norm(&mat3::sub(&last_position, &position)) < model.sensor_range
            }) {
                continue;
            }
            last_counted = Some(position);
            let (probability, unresolved, ln_chance) = model.overlap(keyframe);
            let chance = (probability * unresolved).clamp(0.0, 1.0);
            // ln hazard as ln(chance) + ln(-ln(1 - chance) / chance), which stays finite where chance underflows
            let ratio = if chance > 0.0 {
                -(-chance).ln_1p() / chance
            } else {
                1.0
            };
            let ln_hazard = ln_chance.min(0.0) + ratio.ln();
            ln_hazards.push(ln_hazard);
            overlap.expected_overlaps += probability;
            none_overlap *= 1.0 - chance;
            if chance > overlap.most_likely_probability {
                overlap.most_likely_probability = chance;
                overlap.most_likely_keyframe = keyframe;
            }
        }
        overlap.unresolved_loop_probability = 1.0 - none_overlap;
        let top = ln_hazards.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        overlap.log10_hazard = if top.is_finite() {
            (top + ln_hazards
                .iter()
                .map(|ln_hazard| (ln_hazard - top).exp())
                .sum::<f64>()
                .ln())
                / std::f64::consts::LN_10
        } else {
            f64::NEG_INFINITY
        };
        overlap.soft_pressure = soft_pressure(
            overlap.unresolved_loop_probability,
            overlap.log10_hazard,
            self.config.soft_pressure_half_log10_hazard,
            self.config.soft_pressure_decades,
        );
        Some(overlap)
    }
}

/// Below `half_log10`: 0.5 (1 - ln(1 + d) / ln(1 + decades)), d = decades under; above: linear in probability to 1.
pub fn soft_pressure(probability: f64, log10_hazard: f64, half_log10: f64, decades: f64) -> f64 {
    if !log10_hazard.is_finite() {
        return 0.0;
    }
    let below = half_log10 - log10_hazard;
    if below > 0.0 {
        return (0.5 * (1.0 - below.ln_1p() / decades.ln_1p())).max(0.0);
    }
    let half = -(-(10f64.powf(half_log10))).exp_m1();
    0.5 + 0.5 * ((probability - half) / (1.0 - half)).clamp(0.0, 1.0)
}

/// Each earlier keyframe's position uncertainty as seen from a reference keyframe (see `GscPgo::overlap_model`).
pub(crate) struct OverlapModel<'a> {
    key_poses: &'a KeyFrames,
    sums: Vec<Sums>,
    solved: &'a [Mat3],
    solved_tip: usize,
    since_solve: Mat3,
    tip_lever: Mat3,
    reference: usize,
    pub(crate) newest: Vec3,
    pub(crate) sensor_range: f64,
    search_radius: f64,
}

impl OverlapModel<'_> {
    /// Keyframe `keyframe`'s position covariance as seen from the reference keyframe.
    pub(crate) fn relative(&self, keyframe: usize) -> Mat3 {
        match self.solved.get(keyframe) {
            Some(covariance) if keyframe <= self.solved_tip => {
                let heading = sub_mat(&self.sums[self.solved_tip][1], &self.sums[keyframe][1]);
                let swing = mat3::mat_mul(
                    &mat3::mat_mul(&self.tip_lever, &heading),
                    &mat3::transpose(&self.tip_lever),
                );
                add_mat(&add_mat(covariance, &self.since_solve), &swing)
            }
            _ => odometry_covariance(&self.sums, keyframe, self.reference, &self.newest),
        }
    }
    /// (P(overlap keyframe) by PPK with a sensor-range Gaussian, P(keyframe off by > search radius), finite ln of their product).
    pub(crate) fn overlap(&self, keyframe: usize) -> (f64, f64, f64) {
        let covariance = self.relative(keyframe);
        let sensor = self.sensor_range * self.sensor_range;
        let blurred = add_mat(
            &covariance,
            &[[sensor, 0.0, 0.0], [0.0, sensor, 0.0], [0.0, 0.0, sensor]],
        );
        let offset = mat3::sub(&self.key_poses.position(keyframe), &self.newest);
        let ln_probability = 0.5 * (sensor.powi(3) / det(&blurred)).ln()
            - 0.5 * quadratic_inverse(&blurred, &offset);
        let probability = ((sensor.powi(3) / det(&blurred)).sqrt()
            * (-0.5 * quadratic_inverse(&blurred, &offset)).exp())
        .clamp(0.0, 1.0);
        let spread = ((covariance[0][0] + covariance[1][1] + covariance[2][2]) / 3.0)
            .max(0.0)
            .sqrt();
        let (unresolved, ln_unresolved) = if spread > 0.0 {
            // P(a 3-D Gaussian of this spread lands past the search radius) = Q(3/2, x² / 2), in logs so its far tail stays finite
            let scaled_radius = self.search_radius / spread;
            let ln_tail = crate::solve::landmarks::ln_regularized_gamma(
                1.5,
                0.5 * scaled_radius * scaled_radius,
            )
            .1;
            let tail = ln_tail.exp();
            (tail, ln_tail)
        } else {
            (0.0, f64::NEG_INFINITY)
        };
        (
            probability,
            unresolved,
            ln_probability.min(0.0) + ln_unresolved,
        )
    }
}

#[cfg(test)]
mod odometry_relative_covariance_tests {
    use super::*;

    /// The prefix-sum form equals the direct sum over steps of J_k Cov_k J_kᵀ.
    #[test]
    fn the_prefix_sums_give_the_stepwise_covariance() {
        let steps: [(Vec3, [f64; 3], [f64; 3]); 3] = [
            ([1.0, 0.0, 0.0], [1e-4, 2e-4, 3e-4], [1e-3, 2e-3, 1e-3]),
            ([2.0, 1.0, 0.5], [2e-4, 1e-4, 5e-4], [3e-3, 1e-3, 2e-3]),
            ([4.0, 3.0, 0.0], [3e-4, 3e-4, 1e-4], [2e-3, 2e-3, 4e-3]),
        ];
        let diagonal = |diagonal_values: [f64; 3]| -> Mat3 {
            std::array::from_fn(|row| {
                std::array::from_fn(|column| {
                    if row == column {
                        diagonal_values[row]
                    } else {
                        0.0
                    }
                })
            })
        };
        let mut sums = vec![[[[0.0; 3]; 3]; 4]];
        for (lever_point, turn, shift) in steps {
            let (rotation_diagonal, lever_skew) = (diagonal(turn), skew(&lever_point));
            let last = *sums.last().unwrap();
            let a_st = mat3::mat_mul(&rotation_diagonal, &mat3::transpose(&lever_skew));
            sums.push([
                add_mat(&last[0], &diagonal(shift)),
                add_mat(&last[1], &rotation_diagonal),
                add_mat(&last[2], &a_st),
                add_mat(&last[3], &mat3::mat_mul(&lever_skew, &a_st)),
            ]);
        }
        let at = [6.0, -2.0, 1.0];
        let got = odometry_relative_covariance(&sums, 0, 3, &at);
        let mut want = [[0.0; 6]; 6];
        for (lever_point, turn, shift) in steps {
            // (θ, τ_at) = J (δθ, t), J = [[I, 0], [S_k - [at]x, I]]
            let lever = sub_mat(&skew(&lever_point), &skew(&at));
            let jacobian =
                crate::solve::blocks6(&mat3::identity(), &[[0.0; 3]; 3], &lever, &mat3::identity());
            let step = crate::solve::blocks6(
                &diagonal(turn),
                &[[0.0; 3]; 3],
                &[[0.0; 3]; 3],
                &diagonal(shift),
            );
            let moved = crate::solve::mat6_mul(
                &crate::solve::mat6_mul(&jacobian, &step),
                &crate::solve::transpose6(&jacobian),
            );
            for row in 0..6 {
                for column in 0..6 {
                    want[row][column] += moved[row][column];
                }
            }
        }
        for row in 0..6 {
            for column in 0..6 {
                assert!(
                    (got[row][column] - want[row][column]).abs() < 1e-12,
                    "({row}, {column}): {} vs {}",
                    got[row][column],
                    want[row][column]
                );
            }
        }
    }
}
