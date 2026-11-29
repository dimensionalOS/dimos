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

//! Stage 6, extension: a match inside the uncertainty range fits more source clouds on a growing target, round by round,
//! until its median ratio plus agreement evidence over the bar leaves the range.

use crate::candidates::similarity_discovery;
use crate::closure_check::connection_fit::{closure_noise, dump_icp, icp, quantization_floor, IcpParams, IcpResult};
use crate::closure_check::{rejected, ClosureSearch, ClosureSearchResult};
use crate::diagnostics::ClosureCandidateDiag;
use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{transform_cloud, KdForest, PointCloud};
use crate::solve::{blocks6, mat6_mul, transpose6, Mat6};
use crate::state::TimingStats;
use crate::uncertainty_range::UncertaintyRange;

/// A match inside the uncertainty range and what its extension needs (snapshot, single fit, ratio = verification promise, bar base).
pub struct PendingExtension {
    pub(crate) search: ClosureSearch,
    pub(crate) diag: ClosureCandidateDiag,
    pub(crate) timing: TimingStats,
    pub(crate) icp: crate::closure_check::connection_fit::IcpResult,
    pub(crate) ratio: f64,
    pub(crate) look_alikes: similarity_discovery::LookAlikes,
    pub(crate) error_estimate_sums: Option<Vec<crate::loop_overlap::Sums>>,
    pub(crate) base: f64,
    pub(crate) fast_s: f64,
}

impl PendingExtension {
    /// Verification stage: extension rounds and the yank verdict; the result's seconds include the fast match's.
    pub(crate) fn run(self) -> ClosureSearchResult {
        let fast_s = self.fast_s;
        let dumps = self.search.dump_s.clone();
        let dumped_before = *dumps.lock().expect("dump seconds");
        let started = std::time::Instant::now();
        let mut result = self.extend();
        let dumped = *dumps.lock().expect("dump seconds") - dumped_before;
        result.timing.search_s = fast_s + started.elapsed().as_secs_f64() - dumped;
        result.finalize_costs();
        result
    }
    fn extend(self) -> ClosureSearchResult {
        let PendingExtension {
            search,
            mut diag,
            mut timing,
            icp,
            ratio,
            mut look_alikes,
            mut error_estimate_sums,
            base,
            ..
        } = self;
        let (cur_idx, target_idx) = (diag.source_id, search.target_idx);
        let key_suffix = search.icp_key_suffix();
        let memo_alignment =
            |tag: &str, at: usize, compute: &mut dyn FnMut() -> Vec<f64>| -> Vec<f64> {
                search.memo_alignment(&key_suffix, tag, at, compute)
            };
        let mut required = |evidence: f64, diag: &mut ClosureCandidateDiag| -> f64 {
            search.bar_with_places(evidence, diag, &mut look_alikes, &mut error_estimate_sums, base)
        };
        let t0 = std::time::Instant::now();
        let extended = search.extended_icp(
            cur_idx,
            target_idx,
            &icp,
            ratio,
            &mut diag,
            &mut required,
            &memo_alignment,
        );
        timing.extended_icp_s += t0.elapsed().as_secs_f64() - search.debug_io_s.take();
        let Some(extended) = extended else {
            return rejected(diag, "yank_confidence_reject", timing);
        };
        // the closure measurement comes from the extended alignment, which saw more of both places
        let (rotation_offset, translation_offset) =
            search.measured(&extended.rotation, &extended.translation);
        let score = extended.inlier_mean_square();
        let Some(noise) = search.measured_noise(&extended) else {
            return rejected(diag, "icp_reject", timing);
        };
        if search.degenerate(&noise, &mut diag) {
            return rejected(diag, "degeneracy_reject", timing);
        }
        diag.outcome = "accepted";
        ClosureSearchResult {
            diag,
            accepted: Some((rotation_offset, translation_offset, score, noise)),
            timing,
        }
    }
}

/// A target stack of keyframes grown in place: voxelized points deduplicated per world voxel in a growing `KdForest`.
#[derive(Default)]
struct Stack {
    keyframes: std::collections::BTreeSet<usize>,
    voxels: std::collections::HashSet<(i64, i64, i64)>,
    index: KdForest,
}

impl Stack {
    /// Add the keyframes not yet in the stack (each voxel's first point only).
    fn add(&mut self, search: &ClosureSearch, ids: &[usize]) {
        let resolution = search.config.submap_resolution;
        let inverse = (1.0 / resolution) as f32;
        let mut fresh = PointCloud::new();
        for &k in ids {
            if !self.keyframes.insert(k) {
                continue;
            }
            let key_pose = &search.key_poses.get(k);
            let Some(body) = &key_pose.body_cloud else {
                continue;
            };
            let cloud = search.keyframe_clouds.get(k, body);
            for p in transform_cloud(cloud.voxelized(resolution), &key_pose.rotation_global, &key_pose.translation_global) {
                let key = ((p[0] * inverse).floor() as i64, (p[1] * inverse).floor() as i64, (p[2] * inverse).floor() as i64);
                if p.iter().all(|v| v.is_finite()) && self.voxels.insert(key) {
                    fresh.push(p);
                }
            }
        }
        self.index.push(&fresh);
    }
}

impl ClosureSearch {
    /// Fit one more source cloud per round on a growing target; `extension_score` vs `UncertaintyRange` decides.
    #[allow(clippy::too_many_arguments, clippy::type_complexity)]
    pub(crate) fn extended_icp(
        &self,
        cur_idx: usize,
        target_idx: usize,
        first: &IcpResult,
        first_ratio: f64,
        diag: &mut ClosureCandidateDiag,
        required: &mut dyn FnMut(f64, &mut ClosureCandidateDiag) -> f64,
        // runs a cloud's computation through the ICP cache; the encoded alignment starts at the given index
        memo: &dyn Fn(&str, usize, &mut dyn FnMut() -> Vec<f64>) -> Vec<f64>,
    ) -> Option<IcpResult> {
        let max_clouds = diag
            .extension_budget
            .min(self.config.closure_extended_icp_max_keyframes);
        if !first.converged {
            return None;
        }
        let accept = |ratio: f64| (ratio >= 1.0).then(|| first.clone());
        let half_range = self.config.target_half_range(1);
        let radius = self.config.closure_search_radius;
        let positions: Vec<Vec3> = self.key_poses.iter().map(|k| k.translation_global).collect();
        let odometry: Vec<Vec3> = self.key_poses.iter().map(|k| k.translation_local).collect();
        let clouds = extension_clouds(
            &odometry,
            target_idx,
            cur_idx,
            half_range,
            max_clouds,
            self.mean_reach * self.config.extension_cloud_spacing,
        );
        // the target side stays > half_range older than every source cloud, so no scan is on both sides
        let target_end = clouds
            .iter()
            .copied()
            .chain([cur_idx])
            .min()
            .unwrap_or(cur_idx)
            .saturating_sub(half_range);
        let mut target_ids: Vec<usize> = (target_idx.saturating_sub(half_range)
            ..=target_idx + half_range)
            .filter(|&k| k < target_end && k < self.key_poses.len())
            .collect();
        if max_clouds < 2 || target_ids.is_empty() || clouds.is_empty() {
            return accept(first_ratio);
        }
        // refine only (inlier distance, not the single fit's max correspondence), so a half-overlapping cloud can't drift
        let inliers = self.inlier_squared_distance(self.config.submap_resolution);
        let params = IcpParams {
            max_iterations: self.config.closure_icp_max_iterations as usize,
            max_correspondence_distance: inliers.sqrt(),
            inlier_squared_distance: inliers,
            point_to_plane: self.config.closure_icp_point_to_plane,
            settled_motion: self.grid_resolution(self.config.submap_resolution),
        };
        let record_all = self
            .icp_cache
            .as_ref()
            .is_some_and(|c| c.records());
        let submap_size = target_ids.len();
        let mut target = Stack::default();
        target.add(self, &target_ids);
        let range = UncertaintyRange::new(&self.config, clouds.len() + 1, diag.pressure);
        let mut ratios = vec![first_ratio];
        // consecutive alignments' agreement at the source adds up into `agreement` (nats; -inf once a cloud did not fit)
        let source_position = positions[cur_idx];
        let support = self.agreement_support(inliers);
        let sums = crate::loop_overlap::odometry_error_estimate_sums(&self.key_poses, &self.config, self.error_estimate);
        let single_floor = quantization_floor(self.single_fit_target_grid(), self.config.submap_resolution, self.mean_reach);
        let round_floor = quantization_floor(self.config.submap_resolution, self.config.submap_resolution, self.mean_reach);
        let mut previous = Placement {
            rotation: first.rotation,
            translation: first.translation,
            information: first.information,
            floor: single_floor,
            keyframe: cur_idx,
            target_keyframe: target_idx,
        };
        let mut agreement = 0.0f64;
        let mut score = first_ratio;
        let mut found: Option<Option<IcpResult>> = None;
        diag.extension_clouds_planned = clouds.len();
        for (step, &j) in clouds.iter().enumerate() {
            // round seconds, minus debug dumps
            let round_started = std::time::Instant::now();
            let dumped_before = *self.dump_s.lock().expect("dump seconds");
            let step = step + 1;
            // widen the target submap for this many clouds, then add keyframes near where this cloud lands
            let range_half = self.config.target_half_range(step + 1);
            let widened: Vec<usize> = (target_idx.saturating_sub(range_half)..=target_idx + range_half)
                .filter(|&k| k < target_end && !target_ids.contains(&k))
                .collect();
            target.add(self, &widened);
            target_ids.extend(widened);
            let placed = mat3::add(&mat3::mat_vec(&first.rotation, &positions[j]), &first.translation);
            let mut near: Vec<(f64, usize)> = (0..target_end)
                .filter(|k| !target_ids.contains(k))
                .map(|k| (mat3::norm(&mat3::sub(&positions[k], &placed)), k))
                .filter(|&(d, _)| d < self.mean_reach)
                .collect();
            near.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            let added: Vec<usize> = near.into_iter().map(|(_, k)| k).take(submap_size).collect();
            target.add(self, &added);
            target_ids.extend(added);
            // report this round's estimated cost to the deterministic schedule before its ICP starts
            if let Some(progress) = &self.progress {
                let source_points = self.key_poses.body_cloud(j).as_ref().map_or(0, |body| {
                    self.keyframe_clouds
                        .get(j, body)
                        .voxelized(self.config.submap_resolution)
                        .len()
                });
                let config = &self.config.deterministic_config;
                progress.round_started(
                    config.verification_scans_per_round
                        + config.verification_scans_per_round_point
                            * (source_points + target.index.points().len()) as f64,
                );
            }
            // "xi": the round's fit information is stored (`encode_icp_logged`); older "xc" entries lack it
            let round = memo(&format!("xi{j}"), 1, &mut || {
                let key_pose = &self.key_poses.get(j);
                let Some(body) = &key_pose.body_cloud else {
                    return vec![f64::NAN; ROUND_LIKELIHOOD_AT + 1];
                };
                let source = transform_cloud(
                    self.keyframe_clouds
                        .get(j, body)
                        .voxelized(self.config.submap_resolution),
                    &key_pose.rotation_global,
                    &key_pose.translation_global,
                );
                let target_points = target.index.points();
                let icp = icp(
                    &source,
                    target_points,
                    &target.index,
                    &first.rotation,
                    &first.translation,
                    &params,
                );
                if !self.config.closure_icp_dump_dir.is_empty() {
                    let t0 = std::time::Instant::now();
                    dump_icp(
                        &self.config.closure_icp_dump_dir,
                        cur_idx,
                        target_idx,
                        &source,
                        target_points,
                        (&first.rotation, &first.translation),
                        &icp,
                        &format!("_c{j}"),
                    );
                    self.debug_io_s
                        .set(self.debug_io_s.get() + t0.elapsed().as_secs_f64());
                    *self.dump_s.lock().expect("dump seconds") += t0.elapsed().as_secs_f64();
                }
                let mut v = vec![source.len() as f64];
                v.extend(crate::closure_check::alignment_memo::encode_icp_logged(&icp));
                v.push(if icp.converged {
                    self.likelihood_ratio(&source, target_points, &target.index, &icp, &target_ids, inliers)
                        .0
                } else {
                    f64::NAN
                });
                v
            });
            let icp = crate::closure_check::alignment_memo::decode_icp(&round[1..ROUND_LIKELIHOOD_AT]);
            let likelihood = round[ROUND_LIKELIHOOD_AT];
            // a cloud that did not fit, or fit > closure_search_radius from the single fit's placement, adds no evidence
            let moved = mat3::norm(&mat3::sub(
                &mat3::add(&mat3::mat_vec(&icp.rotation, &positions[j]), &icp.translation),
                &placed,
            )) > radius;
            let evidence = if icp.converged && !moved && likelihood.is_finite() {
                likelihood.max(0.0)
            } else {
                0.0
            };
            let bar = required(evidence, diag);
            ratios.push(if bar > 0.0 { evidence / bar } else { f64::INFINITY });
            let median = median_ratio(&ratios);
            // the target-pass keyframe nearest where this cloud landed: the target side this round fit
            let landing = mat3::add(&mat3::mat_vec(&icp.rotation, &positions[j]), &icp.translation);
            let target_keyframe = (target_idx.saturating_sub(range_half)..=target_idx + range_half)
                .filter(|&k| k < target_end && k < positions.len())
                .min_by(|&a, &b| {
                    let from = |k: usize| mat3::norm(&mat3::sub(&positions[k], &landing));
                    from(a).total_cmp(&from(b)).then(a.cmp(&b))
                })
                .unwrap_or(target_idx);
            let current = Placement {
                rotation: icp.rotation,
                translation: icp.translation,
                information: icp.information,
                floor: round_floor,
                keyframe: j,
                target_keyframe,
            };
            let (round_agreement, distance2) = match previous.agreement(&current, &source_position, &sums, &support) {
                Some(measured) => measured,
                None => (0.0, f64::NAN),
            };
            agreement += round_agreement;
            // a fit with no covariance measures nothing: the next cloud is compared with the last one that did
            if current.information.is_some() {
                previous = current;
            }
            diag.cloud_agreement.push(round_agreement);
            diag.cloud_agreement_distance2.push(distance2);
            diag.agreement_evidence = agreement;
            diag.extension_clouds_used = step;
            diag.cost_extension_rounds_s.push(
                round_started.elapsed().as_secs_f64()
                    - (*self.dump_s.lock().expect("dump seconds") - dumped_before),
            );
            score = extension_score(median, agreement, bar);
            diag.cloud_ratios = ratios.clone();
            diag.extended_keyframes = ratios.len();
            diag.extended_source_points = round[0] as usize;
            diag.extended_target_points = target.index.points().len();
            diag.extension_rounds_source_points.push(round[0] as usize);
            diag.extension_rounds_target_points.push(target.index.points().len());
            diag.extended_fitness = icp.fitness;
            diag.extended_likelihood_ratio = likelihood;
            diag.extended_confidence = 1.0 - (-median * bar.max(0.0)).exp();
            let (low, high) = range.at(step);
            let verdict = if score >= high {
                Some(Some(first.clone()))
            } else if score <= low {
                Some(None)
            } else {
                None
            };
            if let Some(verdict) = verdict {
                if !record_all {
                    return verdict;
                }
                found.get_or_insert(verdict);
            }
        }
        match found {
            Some(verdict) => verdict,
            None if agreement > f64::NEG_INFINITY => accept(score),
            None => None,
        }
    }
}

/// Where an extension round's likelihood ratio sits in its memo entry: after the source size and `encode_icp_logged`.
const ROUND_LIKELIHOOD_AT: usize = 1 + crate::closure_check::alignment_memo::ICP_LOGGED_LEN;

/// The extension's score: the median cloud ratio plus the agreement evidence (<= 0) over this round's bar. Both are
/// evidence in yank units (nats) over the bar, so disagreement takes from the evidence numerator; a cloud that did not
/// fit (agreement -inf) scores 0, which no later round undoes. A bar <= 0 needs no evidence (the median is then
/// infinite), so agreement is moot.
pub(crate) fn extension_score(median: f64, agreement: f64, bar: f64) -> f64 {
    if agreement == f64::NEG_INFINITY {
        0.0
    } else if bar > 0.0 {
        median + agreement / bar
    } else {
        median
    }
}

/// The different-place alternative for consecutive alignments: uniform over where a round's refinement can land,
/// translation within `radius` of the seed (a disc when `planar`) and yaw within `yaw_width`.
pub struct AgreementSupport {
    pub radius: f64,
    pub yaw_width: f64,
    pub planar: bool,
}

impl AgreementSupport {
    /// Where a refinement that pairs only within `inlier_distance` lands from its seed: a shift within that distance, and
    /// a turn under the one whose chord at the mean scan reach R is that distance (2 asin(d / 2R) either way, a full turn
    /// once d >= 2R). Every round starts from the same seed, so under a different place each lands uniformly in this
    /// region and their difference's density at 0 is 1 / its volume (and lower elsewhere): taking 1 / volume never
    /// over-credits agreement.
    pub fn landing(inlier_distance: f64, mean_reach: f64, planar: bool) -> Self {
        let half_turn = if inlier_distance < 2.0 * mean_reach {
            2.0 * (inlier_distance / (2.0 * mean_reach)).asin()
        } else {
            std::f64::consts::PI
        };
        AgreementSupport { radius: inlier_distance, yaw_width: 2.0 * half_turn, planar }
    }
    /// The difference's components the alternative spreads (`Edge` order): yaw and the translation, z dropped when planar.
    /// Roll and pitch are gravity-bound under either hypothesis (the search does not search them), so their densities
    /// cancel in the ratio; leaving them out is that cancellation.
    fn components(&self) -> &'static [usize] {
        if self.planar {
            &[2, 3, 4]
        } else {
            &[2, 3, 4, 5]
        }
    }
    /// ln of the support's volume (yaw width x disc or ball), so ln p(d | different place) = -this.
    fn ln_volume(&self) -> f64 {
        let ball = if self.planar {
            std::f64::consts::PI * self.radius.powi(2)
        } else {
            4.0 / 3.0 * std::f64::consts::PI * self.radius.powi(3)
        };
        (ball * self.yaw_width).ln()
    }
}

/// An extension cloud's alignment (a world correction), its fit information (`IcpResult::information`, world frame),
/// the grid floor of the clouds it fit, the source-side keyframe it placed and the target-pass keyframe it landed on.
struct Placement {
    rotation: Mat3,
    translation: Vec3,
    information: Option<Mat6>,
    floor: [f64; 6],
    keyframe: usize,
    target_keyframe: usize,
}

impl Placement {
    /// (agreement evidence, squared Mahalanobis distance of d) for d = `current`'s alignment of the source keyframe (at
    /// `source`) minus this one's: yaw and shift (`agreement_evidence`). Under the same place d is N(0, Σ), Σ = both fits'
    /// closure covariances at the placed source (independent errors, so they add) + the odometry drift between the two
    /// clouds on each side: the source keyframes' (it moves a cloud before its correction, so it is taken at the unplaced
    /// source and turned by the correction) and the target-pass keyframes' each cloud landed on (it moves the target under
    /// the cloud, at the placed source). -inf for an alignment that is not finite; None without either fit's covariance.
    fn agreement(
        &self,
        current: &Placement,
        source: &Vec3,
        sums: &[crate::loop_overlap::Sums],
        support: &AgreementSupport,
    ) -> Option<(f64, f64)> {
        let at = |p: &Placement| mat3::add(&mat3::mat_vec(&p.rotation, source), &p.translation);
        let (placed, before) = (at(current), at(self));
        let finite = placed.iter().chain(&before).all(|v| v.is_finite())
            && current.rotation.iter().flatten().all(|v| v.is_finite());
        if !finite {
            return Some((f64::NEG_INFINITY, f64::INFINITY));
        }
        let fit = |p: &Placement| covariance_at(&p.information?, &p.floor, &placed);
        let between = |a: usize, b: usize, at: &Vec3| crate::loop_overlap::odometry_relative_covariance(sums, a.min(b), a.max(b), at);
        let turn_by = blocks6(&self.rotation, &[[0.0; 3]; 3], &[[0.0; 3]; 3], &self.rotation);
        let source_drift = mat6_mul(&mat6_mul(&turn_by, &between(self.keyframe, current.keyframe, source)), &transpose6(&turn_by));
        let target_drift = between(self.target_keyframe, current.target_keyframe, &placed);
        let (a, b) = (fit(self)?, fit(current)?);
        let covariance: Mat6 = std::array::from_fn(|i| {
            std::array::from_fn(|k| a[i][k] + b[i][k] + source_drift[i][k] + target_drift[i][k])
        });
        let turn = rotation_vector(&mat3::mat_mul(&current.rotation, &mat3::transpose(&self.rotation)));
        agreement_evidence(&turn, &mat3::sub(&placed, &before), &covariance, support)
    }
}

/// A world correction's covariance (`Edge` order, translation at the point `at`) from its information about
/// p -> p + ω x p + τ, plus the grid floor (`closure_noise`): at `at` the correction is (ω, τ - [at]x ω) = K (ω, τ), so the
/// information there is K⁻ᵀ I K⁻¹ with K⁻¹ = [[I, 0], [[at]x, I]].
fn covariance_at(information: &Mat6, floor: &[f64; 6], at: &Vec3) -> Option<Mat6> {
    let back = blocks6(&mat3::identity(), &[[0.0; 3]; 3], &mat3::skew(at), &mat3::identity());
    let moved = mat6_mul(&mat6_mul(&transpose6(&back), information), &back);
    Some(closure_noise(&moved, floor)?.covariance)
}

/// The rotation vector (axis x angle) of a rotation matrix.
fn rotation_vector(rotation: &Mat3) -> Vec3 {
    let q = mat3::quat_from_mat(rotation);
    let (w, v) = if q[0] < 0.0 { (-q[0], [-q[1], -q[2], -q[3]]) } else { (q[0], [q[1], q[2], q[3]]) };
    let half_sine = mat3::norm(&v);
    if half_sine == 0.0 {
        return [0.0; 3];
    }
    mat3::scale(&v, 2.0 * half_sine.atan2(w) / half_sine)
}

/// (agreement evidence, squared Mahalanobis distance) of an alignment difference d = (`turn`, `shift`) over the
/// `support`'s components: min(0, ln N(d; 0, Σ) - ln U(d)), U uniform over the support (flat at 1 / volume). Under a
/// different place the rounds still refine from one seed on one geometry, so they settle in the same minimum about as
/// often as at the same place: the different place's density of d is at least the same place's, max(N, U), so agreeing
/// rounds are no evidence for the place while disagreeing ones are evidence against it. None if Σ's block is not positive definite.
pub(crate) fn agreement_evidence(
    turn: &Vec3,
    shift: &Vec3,
    covariance: &Mat6,
    support: &AgreementSupport,
) -> Option<(f64, f64)> {
    let difference = [turn[0], turn[1], turn[2], shift[0], shift[1], shift[2]];
    let components = support.components();
    let d: Vec<f64> = components.iter().map(|&i| difference[i]).collect();
    let block: Vec<Vec<f64>> =
        components.iter().map(|&i| components.iter().map(|&k| covariance[i][k]).collect()).collect();
    let (distance2, ln_determinant) = mahalanobis(&block, &d)?;
    let ln_same = -0.5 * (d.len() as f64 * (2.0 * std::f64::consts::PI).ln() + ln_determinant + distance2);
    Some(((ln_same + support.ln_volume()).min(0.0), distance2))
}

/// (dᵀ Σ⁻¹ d, ln det Σ) by Cholesky; None unless Σ is positive definite.
fn mahalanobis(covariance: &[Vec<f64>], d: &[f64]) -> Option<(f64, f64)> {
    let n = d.len();
    let mut lower = vec![vec![0.0; n]; n];
    for i in 0..n {
        for k in 0..=i {
            let rest = covariance[i][k] - (0..k).map(|m| lower[i][m] * lower[k][m]).sum::<f64>();
            if i == k {
                if !(rest > 0.0) {
                    return None;
                }
                lower[i][i] = rest.sqrt();
            } else {
                lower[i][k] = rest / lower[k][k];
            }
        }
    }
    // forward substitution: L y = d, so dᵀ Σ⁻¹ d = |y|²
    let mut y = vec![0.0; n];
    for i in 0..n {
        y[i] = (d[i] - (0..i).map(|m| lower[i][m] * y[m]).sum::<f64>()) / lower[i][i];
    }
    let ln_determinant = 2.0 * (0..n).map(|i| lower[i][i].ln()).sum::<f64>();
    Some((y.iter().map(|v| v * v).sum(), ln_determinant))
}

/// Median of the per-cloud ratios, NaNs dropped (0 if none).
pub(crate) fn median_ratio(ratios: &[f64]) -> f64 {
    let mut sorted: Vec<f64> = ratios.iter().copied().filter(|r| !r.is_nan()).collect();
    if sorted.is_empty() {
        return 0.0;
    }
    sorted.sort_by(f64::total_cmp);
    let n = sorted.len();
    if n % 2 == 1 {
        sorted[n / 2]
    } else if sorted[n / 2 - 1].is_infinite() {
        sorted[n / 2 - 1]
    } else {
        (sorted[n / 2 - 1] + sorted[n / 2]) / 2.0
    }
}

/// Extension source clouds walking back from `cur_idx`, `spacing` odometry apart, > 2 half_range after target, <= max - 1.
pub(crate) fn extension_clouds(
    odometry: &[Vec3],
    target_idx: usize,
    cur_idx: usize,
    half_range: usize,
    max_clouds: usize,
    spacing: f64,
) -> Vec<usize> {
    let floor = target_idx + 2 * half_range + 1;
    let mut chosen = Vec::new();
    let mut since = 0.0;
    let mut k = cur_idx;
    while k > floor && chosen.len() + 1 < max_clouds {
        k -= 1;
        since += mat3::norm(&mat3::sub(&odometry[k + 1], &odometry[k]));
        if since >= spacing {
            chosen.push(k);
            since = 0.0;
        }
    }
    chosen
}

#[cfg(test)]
mod extension_tests {
    use super::{agreement_evidence, extension_clouds, extension_score, median_ratio, AgreementSupport, Placement};
    use crate::closure_check::connection_fit::quantization_floor;
    use crate::closure_check::connection_fit::{icp, IcpParams};
    use crate::mat3;
    use crate::pointcloud::{KdForest, KdTree, NearestIndex, PointCloud};

    /// Source clouds never share a keyframe with the target side, stay half_range apart, and are spaced along odometry.
    #[test]
    fn the_sides_never_share_a_keyframe() {
        let half_range = 5;
        // one metre of odometry per keyframe
        let odometry: Vec<[f64; 3]> = (0..60).map(|k| [k as f64, 0.0, 0.0]).collect();
        for (target_idx, cur_idx) in [(20, 22), (20, 32), (20, 59), (0, 5), (40, 59)] {
            let clouds = extension_clouds(&odometry, target_idx, cur_idx, half_range, 5, 3.0);
            let oldest_source = clouds.iter().copied().chain([cur_idx]).min().unwrap();
            let target_end = oldest_source.saturating_sub(half_range);
            let submap: Vec<usize> = (target_idx.saturating_sub(half_range)..=target_idx + half_range)
                .filter(|&k| k < target_end)
                .collect();
            for &s in clouds.iter().chain([&cur_idx]) {
                assert!(!submap.contains(&s), "{target_idx}->{cur_idx}: {s} on both sides");
                assert!(s >= target_end + half_range, "{target_idx}->{cur_idx}: {s} within the gap");
            }
            for pair in std::iter::once(cur_idx).chain(clouds.iter().copied()).collect::<Vec<_>>().windows(2) {
                assert!(pair[0] - pair[1] >= 3, "{target_idx}->{cur_idx}: clouds {pair:?} closer than the spacing");
            }
            assert!(clouds.len() <= 4);
        }
    }

    /// The median: one cloud alone cannot carry a candidate, and one bad cloud cannot sink it.
    #[test]
    fn the_median_of_the_cloud_ratios_scores_a_candidate() {
        assert_eq!(median_ratio(&[1.2]), 1.2);
        assert_eq!(median_ratio(&[0.2, 1.5]), 0.85);
        assert_eq!(median_ratio(&[0.2, 1.5, 1.1]), 1.1);
        assert_eq!(median_ratio(&[5.0, 0.1, 0.0, 0.2]), 0.15000000000000002);
        assert_eq!(median_ratio(&[f64::INFINITY, f64::INFINITY]), f64::INFINITY);
        assert_eq!(median_ratio(&[f64::NAN, 0.9]), 0.9);
        assert_eq!(median_ratio(&[]), 0.0);
    }

    /// A grown `KdForest` answers, and ICPs, exactly like one tree over the same points.
    #[test]
    fn a_grown_index_matches_a_rebuilt_one() {
        let mut points = PointCloud::new();
        let mut seed = 12345u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((seed >> 33) as f64 / (1u64 << 31) as f64 * 4.0 - 2.0) as f32
        };
        for _ in 0..3000 {
            points.push([next(), next(), next() * 0.5]);
        }
        let mut forest = KdForest::default();
        for chunk in points.chunks(173) {
            forest.push(chunk);
        }
        let tree = KdTree::build(&points);
        for q in points.iter().step_by(37) {
            let probe = [q[0] + 0.01, q[1] - 0.02, q[2]];
            assert_eq!(
                forest.nearest(&probe).unwrap().1,
                tree.nearest(&probe).unwrap().1
            );
            let a: Vec<f32> = forest.knn(&probe, 10).iter().map(|x| x.1).collect();
            let b: Vec<f32> = tree.knn(&probe, 10).iter().map(|x| x.1).collect();
            assert_eq!(a, b);
        }
        let source: PointCloud = points
            .iter()
            .step_by(3)
            .map(|p| [p[0] + 0.05, p[1] - 0.03, p[2]])
            .collect();
        let params = IcpParams {
            max_iterations: 30,
            max_correspondence_distance: 1.0,
            inlier_squared_distance: 0.04,
            point_to_plane: false,
            settled_motion: 0.0,
        };
        let a = icp(
            &source,
            forest.points(),
            &forest,
            &mat3::identity(),
            &[0.0; 3],
            &params,
        );
        let b = icp(
            &source,
            &points,
            &tree,
            &mat3::identity(),
            &[0.0; 3],
            &params,
        );
        assert!(mat3::norm(&mat3::sub(&a.translation, &b.translation)) < 1e-9);
        assert!(
            mat3::norm(&mat3::sub(&a.translation, &[-0.05, 0.03, 0.0])) < 0.01,
            "{:?}",
            a.translation
        );
    }

    /// A room corner (floor and two walls, 4 m) sampled every `step`, each point pushed off its surface by up to 1 cm.
    fn corner(step: f32) -> Vec<[f32; 3]> {
        let mut state = 99u64;
        let mut jitter = move || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((state >> 33) as f32 / (1u64 << 31) as f32 - 0.5) * 0.02
        };
        let n = (4.0 / step) as usize;
        let mut points = Vec::new();
        for i in 0..n {
            for j in 0..n {
                let (u, v) = (0.01 + i as f32 * step, 0.01 + j as f32 * step);
                points.push([u, v, jitter()]);
                points.push([jitter(), u, v * 0.5]);
                points.push([u, jitter(), v * 0.5]);
            }
        }
        points
    }

    /// The fit of a corner sampled every `step` onto the 5 cm corner, as an extension placement of keyframe `keyframe`.
    fn placement(step: f32, keyframe: usize) -> Placement {
        let target = corner(0.05);
        let tree = KdTree::build(&target);
        let params = IcpParams {
            max_iterations: 30,
            max_correspondence_distance: 0.3,
            inlier_squared_distance: 0.04,
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let fit = icp(&corner(step), &target, &tree, &mat3::identity(), &[0.0; 3], &params);
        Placement {
            rotation: fit.rotation,
            translation: fit.translation,
            information: fit.information,
            floor: quantization_floor(0.1, 0.1, 4.0),
            keyframe,
            target_keyframe: 0,
        }
    }

    fn support() -> AgreementSupport {
        AgreementSupport { radius: 3.0, yaw_width: 2.0 * std::f64::consts::PI / 60.0, planar: false }
    }

    /// The landing region's turn moves a point at the mean reach by exactly the inlier distance (its chord), and it is a
    /// full turn once that distance spans the reach's diameter.
    #[test]
    fn the_landing_region_turns_as_far_as_the_inlier_distance_reaches() {
        let (distance, reach) = (0.18, 12.0);
        let support = AgreementSupport::landing(distance, reach, false);
        assert_eq!(support.radius, distance);
        let half = support.yaw_width / 2.0;
        assert!((2.0 * reach * (half / 2.0).sin() - distance).abs() < 1e-12);
        // small turns: the lever rule, turn = distance / reach
        assert!((half - distance / reach).abs() < 1e-4 * half);
        assert_eq!(AgreementSupport::landing(3.0, 1.0, true).yaw_width, 2.0 * std::f64::consts::PI);
        assert_eq!(AgreementSupport::landing(0.2, 0.0, true).yaw_width, 2.0 * std::f64::consts::PI);
    }

    /// The same alignment from two clouds is evidence for the same place (it raises the score); one placing the source
    /// a few fit sds away is evidence against (it lowers it, by d²/2 per unit of Mahalanobis distance).
    #[test]
    fn agreeing_clouds_cost_nothing_and_disagreeing_ones_lower_the_score() {
        let sums = vec![[[[0.0; 3]; 3]; 4]; 4];
        let source = [2.0, 1.0, 0.5];
        let (previous, current) = (placement(0.1, 3), placement(0.1, 2));
        let (agree, near) = previous.agreement(&current, &source, &sums, &support()).expect("covariances");
        assert!(agree == 0.0 && near < 1.0, "agreement {agree} at d² {near}");
        let (median, bar) = (0.8, 4.0);
        assert_eq!(extension_score(median, agree, bar), median);
        let shifted = Placement { translation: mat3::add(&current.translation, &[0.3, 0.0, 0.0]), ..placement(0.1, 2) };
        let (disagree, far) = previous.agreement(&shifted, &source, &sums, &support()).expect("covariances");
        assert!(disagree < 0.0 && far > near, "disagreement {disagree} at d² {far}");
        assert!(extension_score(median, disagree, bar) < median);
        // a cloud that did not fit scores 0, whatever the median
        assert_eq!(extension_score(median, f64::NEG_INFINITY, bar), 0.0);
        let lost = Placement { translation: [f64::NAN; 3], ..placement(0.1, 2) };
        assert_eq!(previous.agreement(&lost, &source, &sums, &support()).unwrap().0, f64::NEG_INFINITY);
    }

    /// Twice the points on the same surfaces are not twice the agreement: the fits' covariances, so the evidence, stay put.
    #[test]
    fn agreement_does_not_grow_with_point_density() {
        let sums = vec![[[[0.0; 3]; 3]; 4]; 4];
        let source = [2.0, 1.0, 0.5];
        let evidence = |step: f32, shift: f64| {
            let current = placement(step, 2);
            let current = Placement { translation: mat3::add(&current.translation, &[shift, 0.0, 0.0]), ..current };
            placement(step, 3).agreement(&current, &source, &sums, &support()).expect("covariances").0
        };
        for shift in [0.0, 0.15] {
            let (sparse, dense) = (evidence(0.1, shift), evidence(0.05, shift));
            assert!((dense - sparse).abs() < 0.1 * sparse.abs().max(1.0), "shift {shift}: {dense} vs {sparse}");
        }
    }

    /// Drift between the two clouds' keyframes widens Σ: the same disagreement costs less when odometry could explain it.
    #[test]
    fn odometry_drift_between_the_clouds_softens_a_disagreement() {
        let source = [2.0, 1.0, 0.5];
        let still = vec![[[[0.0; 3]; 3]; 4]; 4];
        let variance = 0.01;
        let loose: Vec<crate::loop_overlap::Sums> = (0..4)
            .map(|k| {
                let t = variance * k as f64;
                [[[t, 0.0, 0.0], [0.0, t, 0.0], [0.0, 0.0, t]], [[0.0; 3]; 3], [[0.0; 3]; 3], [[0.0; 3]; 3]]
            })
            .collect();
        let previous = placement(0.1, 3);
        let moved = mat3::add(&placement(0.1, 2).translation, &[0.3, 0.0, 0.0]);
        let shifted = Placement { translation: moved, ..placement(0.1, 2) };
        let tight = previous.agreement(&shifted, &source, &still, &support()).unwrap();
        let wide = previous.agreement(&shifted, &source, &loose, &support()).unwrap();
        assert!(wide.1 < tight.1 && wide.0 > tight.0, "tight {tight:?} wide {wide:?}");
    }

    /// The evidence is the Gaussian's log density minus the uniform's over yaw and translation (roll and pitch cancel).
    #[test]
    fn agreement_evidence_is_the_log_likelihood_ratio() {
        let variances = [1e-4, 2e-4, 3e-5, 4e-3, 5e-3, 6e-3];
        let covariance: [[f64; 6]; 6] =
            std::array::from_fn(|i| std::array::from_fn(|k| if i == k { variances[i] } else { 0.0 }));
        let (turn, shift) = ([0.05, -0.02, 0.04], [0.03, -0.01, 0.02]);
        let support = support();
        let (evidence, distance2) = agreement_evidence(&turn, &shift, &covariance, &support).unwrap();
        let d = [turn[2], shift[0], shift[1], shift[2]];
        let v = [variances[2], variances[3], variances[4], variances[5]];
        let expected2: f64 = (0..4).map(|i| d[i] * d[i] / v[i]).sum();
        let ln_gaussian = -0.5 * (0..4).map(|i| (2.0 * std::f64::consts::PI * v[i]).ln()).sum::<f64>() - 0.5 * expected2;
        let ln_uniform = -(4.0 / 3.0 * std::f64::consts::PI * 27.0 * support.yaw_width).ln();
        assert!((distance2 - expected2).abs() < 1e-9 * expected2);
        assert!(ln_gaussian - ln_uniform < 0.0, "a disagreement: the evidence is not clipped");
        assert!((evidence - (ln_gaussian - ln_uniform)).abs() < 1e-9);
        // an agreement is clipped to 0
        let (agreeing, _) = agreement_evidence(&[0.0; 3], &[0.0; 3], &covariance, &support).unwrap();
        assert_eq!(agreeing, 0.0);
    }

    /// The source-side drift moves the source before its correction, so the agreement of two rounds does not depend on
    /// where the correction carries the source (its translation), only on how the rounds differ.
    #[test]
    fn the_source_drift_is_taken_before_the_correction() {
        let variance = 1e-2;
        // drift only in rotation, so a lever (the distance from the steps to the point it is taken at) matters
        let sums: Vec<crate::loop_overlap::Sums> = (0..4)
            .map(|k| {
                let t = variance * k as f64;
                [[[0.0; 3]; 3], [[t, 0.0, 0.0], [0.0, t, 0.0], [0.0, 0.0, t]], [[0.0; 3]; 3], [[0.0; 3]; 3]]
            })
            .collect();
        let source = [2.0, 1.0, 0.5];
        let still = vec![[[[0.0; 3]; 3]; 4]; 4];
        let evidence = |carried: f64, sums: &[crate::loop_overlap::Sums]| {
            let carry = |p: Placement| Placement { translation: mat3::add(&p.translation, &[carried, 0.0, 0.0]), ..p };
            let previous = carry(placement(0.1, 3));
            let shifted = carry(Placement { translation: mat3::add(&placement(0.1, 2).translation, &[0.2, 0.0, 0.0]), ..placement(0.1, 2) });
            previous.agreement(&shifted, &source, sums, &support()).unwrap().1
        };
        // the drift matters here, and carrying the source 50 m changes it by no more than the fits' own lever does
        let (near, far, none) = (evidence(0.0, &sums), evidence(50.0, &sums), evidence(0.0, &still));
        assert!(none > near, "drift {near} vs none {none}");
        assert!((near - far).abs() < 1e-2 * near, "{near} vs {far}");
    }
}
