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

//! Stage 6: an undecided match fits more clouds onto the target and each look-alike until its odds leave the range.

use rayon::prelude::*;

use crate::closure_check::connection_fit::{
    closure_noise, icp, quantization_floor, IcpParams, IcpResult,
};
use crate::closure_check::{rejected, ClosureSearch, ClosureSearchResult};
use crate::diagnostics::{ClosureCandidateDiag, RoundDifference};
use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{transform_cloud, KdForest, KdTree, PointCloud};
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
    pub(crate) look_alike_seeds: Vec<LookAlikeSeed>,
    pub(crate) base: f64,
    /// Log posterior odds after the single scan (nats), before look-alikes (which only lower it); the buffer ranks by it.
    pub(crate) odds: f64,
    pub(crate) fast_s: f64,
}

impl PendingExtension {
    /// Verification stage: extension rounds and the yank verdict; the result's seconds include the fast match's.
    pub(crate) fn run(self) -> ClosureSearchResult {
        let fast_s = self.fast_s;
        let structures = self.search.fit_structures.clone();
        let started = std::time::Instant::now();
        let mut result = self.extend();
        result.diag.fit_structures.extend(std::mem::take(
            &mut *structures.lock().expect("fit structures"),
        ));
        result.timing.search_s = fast_s + started.elapsed().as_secs_f64();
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
            look_alike_seeds: seeds,
            base,
            ..
        } = self;
        let (cur_idx, target_idx) = (diag.source_id, search.target_idx);
        let key_suffix = search.icp_key_suffix();
        let memo_alignment = |onto: usize,
                              tag: &str,
                              at: usize,
                              compute: &mut dyn FnMut() -> Vec<f64>|
         -> Vec<f64> {
            search.memo_alignment_onto(onto, &key_suffix, tag, at, compute)
        };
        let extended_icp_start = std::time::Instant::now();
        let extended = search.extended_icp(
            cur_idx,
            target_idx,
            &icp,
            ratio,
            &mut diag,
            base,
            &seeds,
            &memo_alignment,
        );
        timing.extended_icp_s += extended_icp_start.elapsed().as_secs_f64();
        let Some(extended) = extended else {
            return search.yank_rejected(diag, timing, &icp);
        };
        // the closure measurement comes from the extended alignment, which saw more of both places
        let (rotation_offset, translation_offset) =
            search.measured(&extended.rotation, &extended.translation);
        let score = extended.inlier_mean_square();
        let (Some(noise), Some(fit_noise)) = (
            search.measured_noise(&extended),
            search.fit_noise(&extended),
        ) else {
            return rejected(diag, "icp_reject", timing);
        };
        if search.degenerate(&fit_noise, &mut diag) {
            return rejected(diag, "degeneracy_reject", timing);
        }
        diag.outcome = "accepted";
        ClosureSearchResult {
            diag,
            accepted: Some((rotation_offset, translation_offset, score, noise)),
            rejected_measurement: None,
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
        for &keyframe_id in ids {
            if !self.keyframes.insert(keyframe_id) {
                continue;
            }
            let key_pose = &search.key_poses.get(keyframe_id);
            let Some(body) = &key_pose.body_cloud else {
                continue;
            };
            let cloud = search.keyframe_clouds.get(keyframe_id, body);
            for point in transform_cloud(
                cloud.voxelized(resolution),
                &key_pose.rotation_global,
                &key_pose.translation_global,
            ) {
                let key = (
                    (point[0] * inverse).floor() as i64,
                    (point[1] * inverse).floor() as i64,
                    (point[2] * inverse).floor() as i64,
                );
                if point.iter().all(|component| component.is_finite()) && self.voxels.insert(key) {
                    fresh.push(point);
                }
            }
        }
        self.index.push(&fresh, search.config.kd_tree_leaf_points);
    }
}

/// A look-alike place the extension weighs against the target: its keyframe and the seed there (`look_alike_seeds`).
pub(crate) struct LookAlikeSeed {
    pub(crate) keyframe: usize,
    pub(crate) rotation: Mat3,
    pub(crate) translation: Vec3,
}

/// A place the source may be at (target or look-alike): its single fit seeds each round on its own stack; evidence in nats.
struct Place {
    keyframe: usize,
    first: IcpResult,
    ids: Vec<usize>,
    stack: Stack,
    submap_size: usize,
    evidence: f64,
    /// Its prior cost from the graph (nats, `place_cost` at its own yank and keep rate); the target's is the base.
    cost: f64,
    /// Its single fit found the place, and its stack has keyframes older than every source cloud, so rounds fit onto it.
    extends: bool,
}

impl Place {
    /// The place at `keyframe` with its single fit and that fit's evidence (NaN: it did not fit, and adds 0 from here on).
    fn new(
        search: &ClosureSearch,
        keyframe: usize,
        first: IcpResult,
        evidence: f64,
        cost: f64,
        target_end: usize,
    ) -> Place {
        let half_range = search.config.target_half_range(1);
        let ids: Vec<usize> = (keyframe.saturating_sub(half_range)..=keyframe + half_range)
            .filter(|&keyframe_id| keyframe_id < target_end && keyframe_id < search.key_poses.len())
            .collect();
        let extends = evidence.is_finite() && !ids.is_empty();
        let mut stack = Stack::default();
        if extends {
            stack.add(search, &ids);
        }
        Place {
            keyframe,
            first,
            submap_size: ids.len(),
            extends,
            ids,
            stack,
            evidence: if evidence.is_finite() { evidence } else { 0.0 },
            cost,
        }
    }
    /// Widen the stack to `range_half` and add keyframes near where the single fit puts cloud `cloud_keyframe_id`; returns that spot.
    fn grow(
        &mut self,
        search: &ClosureSearch,
        positions: &[Vec3],
        cloud_keyframe_id: usize,
        range_half: usize,
        target_end: usize,
    ) -> Vec3 {
        let widened: Vec<usize> = (self.keyframe.saturating_sub(range_half)
            ..=self.keyframe + range_half)
            .filter(|&keyframe_id| keyframe_id < target_end && !self.ids.contains(&keyframe_id))
            .collect();
        self.stack.add(search, &widened);
        self.ids.extend(widened);
        let placed = mat3::add(
            &mat3::mat_vec(&self.first.rotation, &positions[cloud_keyframe_id]),
            &self.first.translation,
        );
        let mut near: Vec<(f64, usize)> = (0..target_end)
            .filter(|keyframe_id| !self.ids.contains(keyframe_id))
            .map(|keyframe_id| {
                (
                    mat3::norm(&mat3::sub(&positions[keyframe_id], &placed)),
                    keyframe_id,
                )
            })
            .filter(|&(distance, _)| distance < search.mean_reach)
            .collect();
        near.sort_by(|left, right| left.0.total_cmp(&right.0).then(left.1.cmp(&right.1)));
        let added: Vec<usize> = near
            .into_iter()
            .map(|(_, keyframe_id)| keyframe_id)
            .take(self.submap_size)
            .collect();
        self.stack.add(search, &added);
        self.ids.extend(added);
        placed
    }
}

/// The memo an extension's fits go through: (onto keyframe, tag, where the alignment starts, compute).
type PlaceMemo<'a> =
    dyn Fn(usize, &str, usize, &mut dyn FnMut() -> Vec<f64>) -> Vec<f64> + Sync + 'a;

impl ClosureSearch {
    /// A look-alike's single fit, same as the target's (`search_stage`); (fit, evidence), evidence NaN if it failed the gate.
    fn look_alike_fit(
        &self,
        seed: &LookAlikeSeed,
        source: &PointCloud,
        memo: &PlaceMemo,
    ) -> (IcpResult, f64) {
        let half_range = self.config.target_half_range(1);
        let window: Vec<usize> = (seed.keyframe.saturating_sub(half_range)
            ..=(seed.keyframe + half_range).min(self.key_poses.len() - 1))
            .collect();
        let inliers = self.inlier_squared_distance(self.single_fit_target_grid());
        let fitness_gate = self.fitness_gate(self.single_fit_target_grid());
        let encoded = memo(
            seed.keyframe,
            &format!(
                "la{}icpr{}",
                self.target_idx,
                crate::closure_check::seed_turn_tag(&seed.rotation)
            ),
            0,
            &mut || {
                let target = self.stacked_cloud(window.iter().copied());
                let tree = KdTree::build(&target, self.config.kd_tree_leaf_points);
                let icp = crate::closure_check::connection_fit::icp_thinned(
                    source,
                    &target,
                    &tree,
                    &seed.rotation,
                    &seed.translation,
                    &IcpParams {
                        max_iterations: self.config.closure_icp_max_iterations as usize,
                        max_correspondence_distance: self.seed_correspondence_distance(),
                        inlier_squared_distance: inliers,
                        point_to_plane: self.config.closure_icp_point_to_plane,
                        settled_motion: self.grid_resolution(self.single_fit_target_grid()),
                    },
                    self.config.closure_icp_early_stop.then_some(&fitness_gate),
                    self.config.closure_icp_target_resolution_m,
                    self.config.kd_tree_leaf_points,
                );
                let evidence = if icp.converged && fitness_gate.passes(&icp) {
                    self.likelihood_ratio(source, &target, &tree, &icp, &window, inliers)
                        .0
                        .max(0.0)
                } else {
                    f64::NAN
                };
                let mut entry = crate::closure_check::alignment_memo::encode_icp_logged(&icp);
                entry.push(evidence);
                entry
            },
        );
        let at = crate::closure_check::alignment_memo::ICP_LOGGED_LEN;
        (
            crate::closure_check::alignment_memo::decode_icp(&encoded[..at]),
            encoded[at],
        )
    }

    /// Refine cloud `keyframe_id` onto `place`'s stack via the memo: [source points, `encode_icp_logged`, likelihood ratio or NaN].
    #[allow(clippy::too_many_arguments)]
    fn round_fit(
        &self,
        place: &Place,
        keyframe_id: usize,
        params: &IcpParams,
        inliers: f64,
        tag: &str,
        memo: &PlaceMemo,
    ) -> Vec<f64> {
        memo(place.keyframe, tag, 1, &mut || {
            let key_pose = &self.key_poses.get(keyframe_id);
            let Some(body) = &key_pose.body_cloud else {
                return vec![f64::NAN; ROUND_LIKELIHOOD_AT + 1];
            };
            let source = transform_cloud(
                self.keyframe_clouds
                    .get(keyframe_id, body)
                    .voxelized(self.config.submap_resolution),
                &key_pose.rotation_global,
                &key_pose.translation_global,
            );
            let target_points = place.stack.index.points();
            let icp = icp(
                &source,
                target_points,
                &place.stack.index,
                &place.first.rotation,
                &place.first.translation,
                params,
            );
            // diagnostics: the target place's round fits only (look-alikes' tags start "la")
            if self.config.fit_structure_diagnostics && tag.starts_with("xi") {
                let moved = transform_cloud(&source, &icp.rotation, &icp.translation);
                if let Some(structure) = crate::closure_check::connection_fit::fit_structure(
                    &moved,
                    target_points,
                    &place.stack.index,
                    params,
                    self.config.fit_structure_correlogram_sample,
                    self.config.fit_structure_ladder_steps,
                ) {
                    self.fit_structures
                        .lock()
                        .expect("fit structures")
                        .push((tag.to_string(), structure));
                }
            }
            let mut entry = vec![source.len() as f64];
            entry.extend(crate::closure_check::alignment_memo::encode_icp_logged(
                &icp,
            ));
            entry.push(if icp.converged {
                self.likelihood_ratio(
                    &source,
                    target_points,
                    &place.stack.index,
                    &icp,
                    &place.ids,
                    inliers,
                )
                .0
            } else {
                f64::NAN
            });
            entry
        })
    }

    /// One more cloud per round onto the target and each look-alike, until `place_verdict` decides the `place_margin`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn extended_icp(
        &self,
        cur_idx: usize,
        target_idx: usize,
        first: &IcpResult,
        first_ratio: f64,
        diag: &mut ClosureCandidateDiag,
        base: f64,
        look_alikes: &[LookAlikeSeed],
        // runs a fit onto a place through the ICP cache; the encoded alignment starts at the given index
        memo: &PlaceMemo,
    ) -> Option<IcpResult> {
        let max_clouds = diag
            .extension_budget
            .min(self.config.closure_extended_icp_max_keyframes);
        if !first.converged {
            return None;
        }
        let accept = |margin: f64| (margin > 0.0).then(|| first.clone());
        let half_range = self.config.target_half_range(1);
        let radius = self.config.closure_search_radius;
        let positions: Vec<Vec3> = self
            .key_poses
            .iter()
            .map(|keyframe| keyframe.translation_global)
            .collect();
        let odometry: Vec<Vec3> = self
            .key_poses
            .iter()
            .map(|keyframe| keyframe.translation_local)
            .collect();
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
        // each cloud is a separate scan fit to the target, so their log likelihood ratios add (a sequential test)
        let mut target = Place::new(
            self,
            target_idx,
            first.clone(),
            -(1.0 - diag.confidence).ln(),
            base,
            target_end,
        );
        // refine only (inlier distance, not the single fit's max correspondence), so a half-overlapping cloud can't drift
        let inliers = self.inlier_squared_distance(self.config.submap_resolution);
        let params = IcpParams {
            max_iterations: self.config.closure_icp_max_iterations as usize,
            max_correspondence_distance: inliers.sqrt(),
            inlier_squared_distance: inliers,
            point_to_plane: self.config.closure_icp_point_to_plane,
            settled_motion: self.grid_resolution(self.config.submap_resolution),
        };
        let record_all = self.icp_cache.as_ref().is_some_and(|cache| cache.records());
        let config = &self.config.deterministic_config;
        let points = |keyframe_id: usize| {
            self.key_poses
                .body_cloud(keyframe_id)
                .as_ref()
                .map_or(0, |body| {
                    self.keyframe_clouds
                        .get(keyframe_id, body)
                        .voxelized(self.config.submap_resolution)
                        .len()
                })
        };
        // the look-alikes' single fits, each charged as a fast match's fit of the source onto that place's submap
        let source_cloud =
            (!look_alikes.is_empty()).then(|| self.stacked_cloud(std::iter::once(cur_idx)));
        if let (Some(progress), Some(source)) = (&self.progress, &source_cloud) {
            let source_points = source.len() as f64;
            let fits: Vec<f64> = look_alikes
                .iter()
                .map(|seed| {
                    let window = seed.keyframe.saturating_sub(half_range)
                        ..=(seed.keyframe + half_range).min(self.key_poses.len() - 1);
                    config.fast_match_scans_fixed_overhead
                        + config.fast_match_scans_per_point
                            * (source_points + window.map(points).sum::<usize>() as f64)
                        + config.fast_match_scans_per_source_point * source_points
                })
                .collect();
            // they run in parallel (`Config::fit_job_width`)
            progress.round_started(parallel_scans(&fits, self.config.fit_job_width()));
        }
        // H_l: each look-alike place, fit and scored by the same code as the target, its prior cost from its own yank
        let graph = self.graph_relative_covariances(
            &look_alikes
                .iter()
                .map(|seed| seed.keyframe)
                .collect::<Vec<usize>>(),
        );
        // each look-alike's single fit is independent of the others: in parallel, collected in seed order
        let mut places: Vec<Place> = look_alikes
            .par_iter()
            .zip(graph.par_iter())
            .map(|(seed, graph_covariance)| {
                let (fit, evidence) =
                    self.look_alike_fit(seed, source_cloud.as_ref().expect("look-alikes"), memo);
                // a fit without a covariance is no measurement: no such place there
                let yank = self.place_yank_stdevs(seed.keyframe, &fit, graph_covariance);
                let evidence = if yank.is_some() { evidence } else { f64::NAN };
                let yank = yank.unwrap_or(f64::INFINITY);
                Place::new(
                    self,
                    seed.keyframe,
                    fit,
                    evidence,
                    self.place_cost(yank, self.keep_rate(yank)),
                    target_end,
                )
            })
            .collect();
        diag.look_alike_keyframes = places.iter().map(|place| place.keyframe).collect();
        diag.look_alike_costs = places.iter().map(|place| place.cost).collect();
        diag.look_alike_fits = places.len();
        // a look-alike whose term is below f64 resolution of the target's cannot move the sum: skip its rounds
        for place in &mut places {
            if place.evidence - place.cost < target.evidence - base + f64::EPSILON.ln() {
                place.extends = false;
                diag.look_alike_skipped += 1;
            }
        }
        let range = UncertaintyRange::new(&self.config, clouds.len() + 1, diag.pressure);
        let terms = |places: &[Place]| {
            places
                .iter()
                .map(|place| place.evidence - place.cost)
                .collect::<Vec<f64>>()
        };
        // step 0, the single scans: with look-alikes the fast match left the decision here, to their fits and priors
        let single_margin = place_margin(target.evidence, 0.0, base, &terms(&places));
        if !places.is_empty() {
            let odds = log_posterior_odds(target.evidence - base, &terms(&places));
            diag.look_alike_evidence = target.evidence - base - odds;
            diag.look_alike_summed_evidence = places.iter().map(|place| place.evidence).collect();
            diag.extended_confidence = 1.0 - (-odds.max(0.0)).exp();
        }
        let mut found: Option<Option<IcpResult>> = None;
        if !places.is_empty() {
            if let Some(verdict) = place_verdict(single_margin, base, range.at(0)) {
                let verdict = verdict.then(|| first.clone());
                (diag.decision_margin, diag.decision_base, diag.decision_step) =
                    (single_margin, base, 0);
                if !record_all {
                    return verdict;
                }
                found = Some(verdict);
            }
        }
        if max_clouds < 2 || target.ids.is_empty() || clouds.is_empty() {
            return found.unwrap_or_else(|| accept(single_margin));
        }
        let mut ratios = vec![first_ratio];
        // consecutive alignments' agreement at the source adds up into `agreement` (nats; -inf once a cloud did not fit)
        let source_position = positions[cur_idx];
        let sums =
            crate::loop_overlap::odometry_error_estimate_sums(&self.key_poses, &self.config, None);
        let single_floor = quantization_floor(
            self.single_fit_target_grid(),
            self.config.submap_resolution,
            self.mean_reach,
        );
        let round_floor = quantization_floor(
            self.config.submap_resolution,
            self.config.submap_resolution,
            self.mean_reach,
        );
        let original = Placement {
            rotation: first.rotation,
            translation: first.translation,
            information: first.information,
            floor: single_floor,
            keyframe: cur_idx,
            target_keyframe: target_idx,
        };
        let mut previous = Placement {
            rotation: first.rotation,
            translation: first.translation,
            information: first.information,
            floor: single_floor,
            keyframe: cur_idx,
            target_keyframe: target_idx,
        };
        let mut agreement = 0.0f64;
        // the target's log posterior odds against the look-alikes and none of them, plus agreement (nats)
        let mut margin = single_margin;
        diag.extension_clouds_planned = clouds.len();
        // (alignment, likelihood ratio, evidence); no evidence if unfit or > closure_search_radius from the single fit
        let scored = |round: &[f64], keyframe_id: usize, placed: &Vec3| {
            let icp =
                crate::closure_check::alignment_memo::decode_icp(&round[1..ROUND_LIKELIHOOD_AT]);
            let likelihood = round[ROUND_LIKELIHOOD_AT];
            let moved = mat3::norm(&mat3::sub(
                &mat3::add(
                    &mat3::mat_vec(&icp.rotation, &positions[keyframe_id]),
                    &icp.translation,
                ),
                placed,
            )) > radius;
            let evidence = if icp.converged && !moved && likelihood.is_finite() {
                likelihood.max(0.0)
            } else {
                0.0
            };
            (icp, likelihood, evidence)
        };
        for (step, &keyframe_id) in clouds.iter().enumerate() {
            let round_started = std::time::Instant::now();
            let step = step + 1;
            // widen each place's stack for this many clouds, then add keyframes near where this cloud lands there
            let range_half = self.config.target_half_range(step + 1);
            let placed = target.grow(self, &positions, keyframe_id, range_half, target_end);
            let look_alike_placed: Vec<Option<Vec3>> = places
                .iter_mut()
                .map(|place| {
                    place
                        .extends
                        .then(|| place.grow(self, &positions, keyframe_id, range_half, target_end))
                })
                .collect();
            // report this round's estimated cost to the deterministic schedule before its fits start: one fit per place
            if let Some(progress) = &self.progress {
                let source_points = points(keyframe_id) as f64;
                let fit = |place: &Place| {
                    config.verification_scans_per_round
                        + config.verification_scans_per_round_point
                            * (source_points + place.stack.index.points().len() as f64)
                };
                // the target's fit, then the look-alikes' together (`Config::fit_job_width`)
                let look_alike_fits: Vec<f64> = places
                    .iter()
                    .filter(|place| place.extends)
                    .map(fit)
                    .collect();
                progress.round_started(
                    fit(&target) + parallel_scans(&look_alike_fits, self.config.fit_job_width()),
                );
            }
            // "xi": the round's fit information is stored (`encode_icp_logged`); older "xc" entries lack it
            let round = self.round_fit(
                &target,
                keyframe_id,
                &params,
                inliers,
                &format!("xi{keyframe_id}"),
                memo,
            );
            let (icp, likelihood, evidence) = scored(&round, keyframe_id, &placed);
            target.evidence += evidence;
            // the same cloud onto each look-alike in parallel; evidence added in place order so sums are deterministic
            let evidences: Vec<Option<f64>> = places
                .par_iter()
                .zip(look_alike_placed.par_iter())
                .zip(look_alikes.par_iter())
                .map(|((place, placed), seed)| {
                    placed.as_ref().map(|placed| {
                        // each look-alike's own seed turn: its rounds start from its single fit
                        let tag = format!(
                            "la{target_idx}xi{keyframe_id}{}",
                            crate::closure_check::seed_turn_tag(&seed.rotation)
                        );
                        let round =
                            self.round_fit(place, keyframe_id, &params, inliers, &tag, memo);
                        scored(&round, keyframe_id, placed).2
                    })
                })
                .collect();
            for (place, evidence) in places.iter_mut().zip(evidences) {
                if let Some(evidence) = evidence {
                    place.evidence += evidence;
                    diag.look_alike_fits += 1;
                }
            }
            ratios.push(if base > 0.0 {
                evidence / base
            } else {
                f64::INFINITY
            });
            // the target-pass keyframe nearest where this cloud landed: the target side this round fit
            let landing = mat3::add(
                &mat3::mat_vec(&icp.rotation, &positions[keyframe_id]),
                &icp.translation,
            );
            let target_keyframe = (target_idx.saturating_sub(range_half)..=target_idx + range_half)
                .filter(|&candidate_keyframe_id| {
                    candidate_keyframe_id < target_end && candidate_keyframe_id < positions.len()
                })
                .min_by(|&left, &right| {
                    let from = |candidate_keyframe_id: usize| {
                        mat3::norm(&mat3::sub(&positions[candidate_keyframe_id], &landing))
                    };
                    from(left).total_cmp(&from(right)).then(left.cmp(&right))
                })
                .unwrap_or(target_idx);
            let current = Placement {
                rotation: icp.rotation,
                translation: icp.translation,
                information: icp.information,
                floor: round_floor,
                keyframe: keyframe_id,
                target_keyframe,
            };
            // diagnostics: this round against the original single fit, at the fits' own covariances
            if let Some((difference, fits, source_drift, target_drift)) =
                original.difference(&current, &source_position, &sums)
            {
                diag.extension_round_differences.push(RoundDifference {
                    keyframe: keyframe_id,
                    target_keyframe,
                    original_target_keyframe: target_idx,
                    difference,
                    fits,
                    drift: std::array::from_fn(|row| {
                        std::array::from_fn(|col| source_drift[row][col] + target_drift[row][col])
                    }),
                });
            }
            // 0.0.6's agreement ruler: gap between consecutive placements (shift, turn at mean reach) over the ruler
            let at = |placement: &Placement| {
                mat3::add(
                    &mat3::mat_vec(&placement.rotation, &source_position),
                    &placement.translation,
                )
            };
            let shift = mat3::norm(&mat3::sub(&at(&current), &at(&previous)));
            let turn = mat3::angular_distance(&previous.rotation, &current.rotation);
            let apart = ((shift.powi(2) + (self.mean_reach * turn).powi(2)).sqrt()
                / self.config.closure_agreement_ruler_m)
                .min(self.config.extension_round_landing_gap_cap);
            let apart = if apart.is_finite() && icp.converged {
                apart
            } else {
                self.config.extension_round_landing_gap_cap
            };
            let (round_agreement, distance2) = (
                self.config.extension_round_same_landing_score * (1.0 - apart * apart),
                apart * apart,
            );
            agreement += round_agreement;
            previous = current;
            diag.cloud_agreement.push(round_agreement);
            diag.cloud_agreement_distance2.push(distance2);
            diag.agreement_evidence = agreement;
            diag.extension_clouds_used = step;
            diag.cost_extension_rounds_s
                .push(round_started.elapsed().as_secs_f64());
            margin = place_margin(target.evidence, agreement, base, &terms(&places));
            let odds = log_posterior_odds(target.evidence - base, &terms(&places));
            let look_alike = target.evidence - base - odds;
            diag.extension_evidence = target.evidence;
            diag.look_alike_evidence = look_alike;
            diag.look_alike_summed_evidence = places.iter().map(|place| place.evidence).collect();
            diag.cloud_ratios = ratios.clone();
            diag.extended_keyframes = ratios.len();
            diag.extended_source_points = round[0] as usize;
            diag.extended_target_points = target.stack.index.points().len();
            diag.extension_rounds_source_points.push(round[0] as usize);
            diag.extension_rounds_target_points
                .push(target.stack.index.points().len());
            diag.extended_fitness = icp.fitness;
            diag.extended_likelihood_ratio = likelihood;
            // the log posterior odds of the target against the look-alikes and none of them, with agreement
            diag.extended_confidence = 1.0 - (-(odds + agreement).max(0.0)).exp();
            if let Some(verdict) = place_verdict(margin, base, range.at(step)) {
                let verdict = verdict.then(|| first.clone());
                if found.is_none() {
                    (diag.decision_margin, diag.decision_base, diag.decision_step) =
                        (margin, base, step);
                }
                if !record_all {
                    return verdict;
                }
                found.get_or_insert(verdict);
            }
        }
        match found {
            Some(verdict) => verdict,
            None if agreement > f64::NEG_INFINITY => {
                (diag.decision_margin, diag.decision_base, diag.decision_step) =
                    (margin, base, diag.extension_clouds_used);
                accept(margin)
            }
            None => None,
        }
    }
}

/// Where an extension round's likelihood ratio sits in its memo entry: after the source size and `encode_icp_logged`.
const ROUND_LIKELIHOOD_AT: usize = 1 + crate::closure_check::alignment_memo::ICP_LOGGED_LEN;

/// Time of independent jobs on `width` threads: the larger of sum / width and the longest (makespan bounds, Graham 1969).
pub(crate) fn parallel_scans(scans: &[f64], width: f64) -> f64 {
    let sum: f64 = scans.iter().sum();
    let longest = scans.iter().copied().fold(0.0, f64::max);
    (sum / width.max(1.0)).max(longest)
}

/// Target's log odds (nats) vs each look-alike term and none (0): -ln(e^-target + Σ e^(term - target)), via ln_1p of the top.
pub(crate) fn log_posterior_odds(target: f64, look_alikes: &[f64]) -> f64 {
    let gaps: Vec<f64> = look_alikes
        .iter()
        .copied()
        .chain([0.0])
        .map(|term| term - target)
        .collect();
    let (top_at, top) =
        gaps.iter()
            .copied()
            .enumerate()
            .fold((0, f64::NEG_INFINITY), |best, (index, gap)| {
                if gap > best.1 {
                    (index, gap)
                } else {
                    best
                }
            });
    let rest: f64 = gaps
        .iter()
        .enumerate()
        .filter(|&(index, _)| index != top_at)
        .map(|(_, gap)| (gap - top).exp())
        .sum();
    -(top + rest.ln_1p())
}

/// Margin (nats): `log_posterior_odds` of evidence - `base` vs the look-alikes, plus agreement; -inf once a cloud failed.
pub(crate) fn place_margin(
    fit_evidence: f64,
    agreement: f64,
    base: f64,
    look_alikes: &[f64],
) -> f64 {
    if agreement == f64::NEG_INFINITY {
        return f64::NEG_INFINITY;
    }
    log_posterior_odds(fit_evidence - base, look_alikes) + agreement
}

/// Pass once margin >= (high - 1) x `base` and margin > 0; fail once margin <= (low - 1) x `base`; else undecided.
pub(crate) fn place_verdict(margin: f64, base: f64, (low, high): (f64, f64)) -> Option<bool> {
    if margin > 0.0 && margin >= (high - 1.0) * base {
        Some(true)
    } else if margin <= (low - 1.0) * base {
        Some(false)
    } else {
        None
    }
}

/// Where a round's refinement can land from its seed: shift within `radius` (a disc when `planar`), yaw within `yaw_width`.
pub struct AgreementSupport {
    pub radius: f64,
    pub yaw_width: f64,
    pub planar: bool,
}

impl AgreementSupport {
    /// Shift within `inlier_distance` d; turn under the chord d at mean reach R: 2 asin(d / 2R) either way, full once d >= 2R.
    pub fn landing(inlier_distance: f64, mean_reach: f64, planar: bool) -> Self {
        let half_turn = if inlier_distance < 2.0 * mean_reach {
            2.0 * (inlier_distance / (2.0 * mean_reach)).asin()
        } else {
            std::f64::consts::PI
        };
        AgreementSupport {
            radius: inlier_distance,
            yaw_width: 2.0 * half_turn,
            planar,
        }
    }
}

/// An extension cloud's world correction, fit information, grid floor, placed source keyframe and landed target keyframe.
struct Placement {
    rotation: Mat3,
    translation: Vec3,
    information: Option<Mat6>,
    floor: [f64; 6],
    keyframe: usize,
    target_keyframe: usize,
}

impl Placement {
    /// Whether both alignments are finite where they place the source keyframe.
    fn finite_with(&self, current: &Placement, source: &Vec3) -> bool {
        let at = |placement: &Placement| {
            mat3::add(
                &mat3::mat_vec(&placement.rotation, source),
                &placement.translation,
            )
        };
        let (placed, before) = (at(current), at(self));
        placed
            .iter()
            .chain(&before)
            .all(|component| component.is_finite())
            && current
                .rotation
                .iter()
                .flatten()
                .all(|component| component.is_finite())
    }
    /// (current - this alignment at `source`, summed fit covariances, source-side drift, target-side drift); None if unknown.
    fn difference(
        &self,
        current: &Placement,
        source: &Vec3,
        sums: &[crate::loop_overlap::Sums],
    ) -> Option<([f64; 6], Mat6, Mat6, Mat6)> {
        if !self.finite_with(current, source) {
            return None;
        }
        let at = |placement: &Placement| {
            mat3::add(
                &mat3::mat_vec(&placement.rotation, source),
                &placement.translation,
            )
        };
        let (placed, before) = (at(current), at(self));
        let fit = |placement: &Placement| {
            covariance_at(&placement.information?, &placement.floor, &placed)
        };
        let between = |first_keyframe_id: usize, second_keyframe_id: usize, at: &Vec3| {
            crate::loop_overlap::odometry_relative_covariance(
                sums,
                first_keyframe_id.min(second_keyframe_id),
                first_keyframe_id.max(second_keyframe_id),
                at,
            )
        };
        let turn_by = blocks6(
            &self.rotation,
            &[[0.0; 3]; 3],
            &[[0.0; 3]; 3],
            &self.rotation,
        );
        let source_drift = mat6_mul(
            &mat6_mul(&turn_by, &between(self.keyframe, current.keyframe, source)),
            &transpose6(&turn_by),
        );
        let target_drift = between(self.target_keyframe, current.target_keyframe, &placed);
        let (self_fit, current_fit) = (fit(self)?, fit(current)?);
        let fits: Mat6 = std::array::from_fn(|row| {
            std::array::from_fn(|col| self_fit[row][col] + current_fit[row][col])
        });
        let turn = rotation_vector(&mat3::mat_mul(
            &current.rotation,
            &mat3::transpose(&self.rotation),
        ));
        let shift = mat3::sub(&placed, &before);
        Some((
            [turn[0], turn[1], turn[2], shift[0], shift[1], shift[2]],
            fits,
            source_drift,
            target_drift,
        ))
    }
}

/// Correction covariance at point `at` plus the grid floor: information moved there is K⁻ᵀ I K⁻¹, K⁻¹ = [[I, 0], [[at]x, I]].
fn covariance_at(information: &Mat6, floor: &[f64; 6], at: &Vec3) -> Option<Mat6> {
    let back = blocks6(
        &mat3::identity(),
        &[[0.0; 3]; 3],
        &mat3::skew(at),
        &mat3::identity(),
    );
    let moved = mat6_mul(&mat6_mul(&transpose6(&back), information), &back);
    Some(closure_noise(&moved, floor)?.covariance)
}

/// The rotation vector (axis x angle) of a rotation matrix.
fn rotation_vector(rotation: &Mat3) -> Vec3 {
    let quaternion = mat3::quat_from_mat(rotation);
    let (cos_half_angle, sin_half_axis) = if quaternion[0] < 0.0 {
        (
            -quaternion[0],
            [-quaternion[1], -quaternion[2], -quaternion[3]],
        )
    } else {
        (quaternion[0], [quaternion[1], quaternion[2], quaternion[3]])
    };
    let half_sine = mat3::norm(&sin_half_axis);
    if half_sine == 0.0 {
        return [0.0; 3];
    }
    mat3::scale(
        &sin_half_axis,
        2.0 * half_sine.atan2(cos_half_angle) / half_sine,
    )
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
    let mut index = cur_idx;
    while index > floor && chosen.len() + 1 < max_clouds {
        index -= 1;
        since += mat3::norm(&mat3::sub(&odometry[index + 1], &odometry[index]));
        if since >= spacing {
            chosen.push(index);
            since = 0.0;
        }
    }
    chosen
}

#[cfg(test)]
mod extension_tests {
    use super::{
        extension_clouds, log_posterior_odds, place_margin, place_verdict, AgreementSupport,
    };
    use crate::closure_check::connection_fit::{icp, IcpParams};
    use crate::mat3;
    use crate::pointcloud::{KdForest, KdTree, NearestIndex, PointCloud};

    /// Source clouds avoid the target side, stay half_range apart, are spaced along odometry; parallel time is the makespan bound.
    #[test]
    fn parallel_fits_are_charged_by_their_makespan_bound() {
        use crate::extension::parallel_scans;
        let fits = [4.0, 1.0, 1.0, 2.0];
        assert_eq!(parallel_scans(&fits, 1.0), 8.0);
        assert_eq!(parallel_scans(&fits, 2.0), 4.0);
        assert_eq!(parallel_scans(&fits, 18.0), 4.0);
        assert_eq!(parallel_scans(&[1.0; 8], 4.0), 2.0);
        assert_eq!(parallel_scans(&[], 4.0), 0.0);
    }

    #[test]
    fn the_sides_never_share_a_keyframe() {
        let half_range = 5;
        // one metre of odometry per keyframe
        let odometry: Vec<[f64; 3]> = (0..60)
            .map(|keyframe_id| [keyframe_id as f64, 0.0, 0.0])
            .collect();
        for (target_idx, cur_idx) in [(20, 22), (20, 32), (20, 59), (0, 5), (40, 59)] {
            let clouds = extension_clouds(&odometry, target_idx, cur_idx, half_range, 5, 3.0);
            let oldest_source = clouds.iter().copied().chain([cur_idx]).min().unwrap();
            let target_end = oldest_source.saturating_sub(half_range);
            let submap: Vec<usize> = (target_idx.saturating_sub(half_range)
                ..=target_idx + half_range)
                .filter(|&keyframe_id| keyframe_id < target_end)
                .collect();
            for &keyframe_id in clouds.iter().chain([&cur_idx]) {
                assert!(
                    !submap.contains(&keyframe_id),
                    "{target_idx}->{cur_idx}: {keyframe_id} on both sides"
                );
                assert!(
                    keyframe_id >= target_end + half_range,
                    "{target_idx}->{cur_idx}: {keyframe_id} within the gap"
                );
            }
            for pair in std::iter::once(cur_idx)
                .chain(clouds.iter().copied())
                .collect::<Vec<_>>()
                .windows(2)
            {
                assert!(
                    pair[0] - pair[1] >= 3,
                    "{target_idx}->{cur_idx}: clouds {pair:?} closer than the spacing"
                );
            }
            assert!(clouds.len() <= 4);
        }
    }

    /// The clouds' evidence adds: several clouds each fitting below the bar pass together, which no one of them can.
    #[test]
    fn the_clouds_evidence_adds_up_against_the_bar() {
        let base = 4.0;
        // a single scan and three clouds at 1.3 nats each (a third of the cost apiece)
        let clouds = [1.3; 4];
        let mut fit_evidence = 0.0;
        let margins: Vec<f64> = clouds
            .iter()
            .map(|evidence| {
                fit_evidence += evidence;
                place_margin(fit_evidence, 0.0, base, &[])
            })
            .collect();
        assert!(
            margins.windows(2).all(|pair| pair[1] > pair[0]),
            "{margins:?} does not grow"
        );
        assert!(
            (margins[3] - 1.2).abs() < 1e-12 && margins[2] < 0.0,
            "{margins:?}"
        );
        assert_eq!(place_verdict(margins[3], base, (1.0, 1.0)), Some(true));
        // disagreement takes from the sum (the median of the four, 1.3, could never pass)
        assert!((place_margin(fit_evidence, -2.0, base, &[]) + 0.8).abs() < 1e-12);
        // a cloud that did not fit sinks it; no cost and no evidence is no pass
        assert_eq!(
            place_margin(fit_evidence, f64::NEG_INFINITY, base, &[]),
            f64::NEG_INFINITY
        );
        assert_eq!(
            place_verdict(place_margin(0.0, 0.0, 0.0, &[]), 0.0, (0.05, 3.0)),
            Some(false)
        );
    }

    /// Evidence (nats, clipped at 0) of one scan fit onto a place from `seed`, with the extension's own fit code.
    fn place_evidence(scan: &[[f32; 3]], place: &[[f32; 3]], seed: &[f64; 3]) -> f64 {
        let tree = KdTree::build(place, crate::gsc_pgo::Config::default().kd_tree_leaf_points);
        let params = IcpParams {
            max_iterations: 30,
            max_correspondence_distance: 0.3,
            inlier_squared_distance: 0.04,
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let fit = icp(scan, place, &tree, &mat3::identity(), seed, &params);
        let moved = crate::pointcloud::transform_cloud(scan, &fit.rotation, &fit.translation);
        let defaults = crate::gsc_pgo::Config::default();
        let scale = crate::closure_check::connection_fit::LikelihoodScale {
            reach: 10.0,
            inlier_squared_distance: 0.04,
            samples: defaults.closure_likelihood_width_samples,
            leaf_points: defaults.kd_tree_leaf_points,
        };
        let ratio = crate::closure_check::connection_fit::likelihood_ratio(
            &moved, place, &tree, &scale, None,
        )
        .0;
        if fit.converged && ratio.is_finite() {
            ratio.max(0.0)
        } else {
            0.0
        }
    }

    /// The scans an extension stacks up: the corner sampled at a different spacing each (separate scans of one place).
    fn scans() -> Vec<Vec<[f32; 3]>> {
        (0..16)
            .map(|scan_index| corner(0.06 + 0.01 * scan_index as f32))
            .collect()
    }

    fn shifted(points: &[[f32; 3]], x_shift: f32) -> Vec<[f32; 3]> {
        points
            .iter()
            .map(|point| [point[0] + x_shift, point[1], point[2]])
            .collect()
    }

    /// An identical second place: clouds never move the odds, so it never passes, though the plain sequential test would.
    #[test]
    fn a_candidate_with_an_identical_look_alike_never_passes() {
        let (target, look_alike) = (corner(0.05), shifted(&corner(0.05), 50.0));
        let base = 0.5;
        let (mut at_target, mut at_look_alike) = (0.0, 0.0);
        for scan in scans() {
            at_target += place_evidence(&scan, &target, &[0.04, -0.03, 0.0]);
            at_look_alike += place_evidence(&scan, &look_alike, &[50.04, -0.03, 0.0]);
            let high = crate::gsc_pgo::Config::default().barely_pass_uncertainty_range;
            // the same prior cost at both places: even odds, less none-of-these' share, to f64 rounding of the two fits
            let even = place_margin(at_target, 0.0, base, &[at_look_alike - base]);
            let none_share = (-(at_target - base)).exp().ln_1p();
            assert!(
                (even + none_share).abs() < 1e-4,
                "{at_target} nats vs a look-alike's {at_look_alike}: {even}"
            );
            assert_ne!(place_verdict(even, base, (0.05, high)), Some(true));
            // the graph favours the look-alike (the target's yank costs 2 nats more)
            let against = place_margin(at_target, 0.0, base + 2.0, &[at_look_alike - base]);
            assert!(
                against < -1.9,
                "passed at {at_target} nats vs a look-alike's {at_look_alike}: {against}"
            );
        }
        assert!(
            at_target > 16.0 && (at_target - at_look_alike).abs() < 1e-3 * at_target,
            "{at_target} vs {at_look_alike}"
        );
        // against "a random place" alone (the plain sequential test) it would pass
        let high = crate::gsc_pgo::Config::default().barely_pass_uncertainty_range;
        assert_eq!(
            place_verdict(place_margin(at_target, 0.0, base, &[]), base, (0.05, high)),
            Some(true)
        );
    }

    /// A look-alike missing one wall fits worse, so evidence builds cloud by cloud: one scan cannot pass, enough of them do.
    #[test]
    fn a_distinct_place_passes_with_enough_clouds() {
        let target = corner(0.05);
        let look_alike: Vec<[f32; 3]> = shifted(&corner(0.05), 50.0)
            .into_iter()
            .filter(|point| point[1] > 0.05 || point[2] < 0.05)
            .collect();
        let scans = scans();
        let first = place_evidence(&scans[0], &target, &[0.04, -0.03, 0.0]);
        let base = 3.0 * first;
        let (mut at_target, mut at_look_alike, mut margins) = (0.0, 0.0, Vec::new());
        for scan in &scans {
            at_target += place_evidence(scan, &target, &[0.04, -0.03, 0.0]);
            at_look_alike += place_evidence(scan, &look_alike, &[50.04, -0.03, 0.0]);
            margins.push(place_margin(at_target, 0.0, base, &[at_look_alike - base]));
        }
        let high = crate::gsc_pgo::Config::default().barely_pass_uncertainty_range;
        assert!(
            at_look_alike < at_target / 2.0,
            "{at_look_alike} vs {at_target}"
        );
        assert!(margins[0] < 0.0, "{margins:?}");
        assert_eq!(
            place_verdict(margins[15], base, (0.05, high)),
            Some(true),
            "{margins:?}"
        );
    }

    /// No look-alikes = plain sequential test; L that fit nothing cost ln(1 + L); one fitting as well costs more than its evidence.
    #[test]
    fn without_look_alikes_the_test_is_the_sequential_one() {
        for (evidence, agreement, base) in [(3.2, 0.0, 4.0), (7.5, -1.25, 2.0), (0.4, 0.0, 6.0)] {
            assert_eq!(
                place_margin(evidence, agreement, base, &[]),
                evidence - base + agreement
            );
        }
        // look-alikes that fit nothing at no cost: ln(1 + L) off the odds, the old ln(places)
        assert!((log_posterior_odds(5.0, &[0.0, 0.0, 0.0]) - (5.0 - 4f64.ln())).abs() < 1e-12);
        // a tie with a look-alike is even odds (none of these far behind); a tie with it and with none of these, 1 in 3
        assert!(
            log_posterior_odds(40.0, &[40.0]) <= 0.0 && log_posterior_odds(40.0, &[40.0]) > -1e-12
        );
        assert!((log_posterior_odds(0.0, &[0.0]) + 2f64.ln()).abs() < 1e-12);
        // no overflow where e^S would
        assert!(log_posterior_odds(800.0, &[800.0, 1.0]) <= 0.0);
    }

    /// The graph prior decides look-alikes scans can't: 40 nats costlier is no rival; 0.1 nats keeps odds at 0.1 forever.
    #[test]
    fn the_graph_prior_rules_out_a_far_identical_look_alike_but_not_a_near_one() {
        let (target, look_alike) = (corner(0.05), shifted(&corner(0.05), 50.0));
        let base = 0.5;
        let range = crate::uncertainty_range::UncertaintyRange::new(
            &crate::gsc_pgo::Config::default(),
            16,
            0.0,
        );
        let (mut at_target, mut at_look_alike) = (0.0, 0.0);
        let (mut far_scores, mut near_scores) = (Vec::new(), Vec::new());
        for scan in scans() {
            at_target += place_evidence(&scan, &target, &[0.04, -0.03, 0.0]);
            at_look_alike += place_evidence(&scan, &look_alike, &[50.04, -0.03, 0.0]);
            let margin = |cost: f64| place_margin(at_target, 0.0, base, &[at_look_alike - cost]);
            far_scores.push(margin(base + 40.0));
            near_scores.push(margin(base + 0.1));
        }
        // decided from the single scan on: the far one at once, the near one never
        assert!(
            far_scores
                .iter()
                .all(|&margin| place_verdict(margin, base, range.at(0)) == Some(true)),
            "{far_scores:?}"
        );
        assert!(
            near_scores
                .iter()
                .all(|&margin| (margin - 0.1).abs() < 1e-2),
            "{near_scores:?}"
        );
        for (step, &margin) in near_scores.iter().enumerate() {
            let (low, high) = range.at(step);
            let passes = place_verdict(margin, base, (low, high)) == Some(true);
            assert_eq!(
                passes,
                (high - 1.0) * base <= margin,
                "step {step}: {near_scores:?}"
            );
        }
        assert!(place_verdict(near_scores[0], base, range.at(0)).is_none());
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
            forest.push(chunk, crate::gsc_pgo::Config::default().kd_tree_leaf_points);
        }
        let tree = KdTree::build(
            &points,
            crate::gsc_pgo::Config::default().kd_tree_leaf_points,
        );
        for point in points.iter().step_by(37) {
            let probe = [point[0] + 0.01, point[1] - 0.02, point[2]];
            assert_eq!(
                forest.nearest(&probe).unwrap().1,
                tree.nearest(&probe).unwrap().1
            );
            let forest_distances: Vec<f32> = forest
                .knn(&probe, 10)
                .iter()
                .map(|result| result.1)
                .collect();
            let tree_distances: Vec<f32> =
                tree.knn(&probe, 10).iter().map(|result| result.1).collect();
            assert_eq!(forest_distances, tree_distances);
        }
        let source: PointCloud = points
            .iter()
            .step_by(3)
            .map(|point| [point[0] + 0.05, point[1] - 0.03, point[2]])
            .collect();
        let params = IcpParams {
            max_iterations: 30,
            max_correspondence_distance: 1.0,
            inlier_squared_distance: 0.04,
            point_to_plane: false,
            settled_motion: 0.0,
        };
        let forest_fit = icp(
            &source,
            forest.points(),
            &forest,
            &mat3::identity(),
            &[0.0; 3],
            &params,
        );
        let tree_fit = icp(
            &source,
            &points,
            &tree,
            &mat3::identity(),
            &[0.0; 3],
            &params,
        );
        assert!(mat3::norm(&mat3::sub(&forest_fit.translation, &tree_fit.translation)) < 1e-9);
        assert!(
            mat3::norm(&mat3::sub(&forest_fit.translation, &[-0.05, 0.03, 0.0])) < 0.01,
            "{:?}",
            forest_fit.translation
        );
    }

    /// A room corner (floor and two walls, 4 m) sampled every `step`, each point pushed off its surface by up to 1 cm.
    fn corner(step: f32) -> Vec<[f32; 3]> {
        let mut state = 99u64;
        let mut jitter = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((state >> 33) as f32 / (1u64 << 31) as f32 - 0.5) * 0.02
        };
        let samples_per_side = (4.0 / step) as usize;
        let mut points = Vec::new();
        for row in 0..samples_per_side {
            for col in 0..samples_per_side {
                let (row_position, col_position) =
                    (0.01 + row as f32 * step, 0.01 + col as f32 * step);
                points.push([row_position, col_position, jitter()]);
                points.push([jitter(), row_position, col_position * 0.5]);
                points.push([row_position, jitter(), col_position * 0.5]);
            }
        }
        points
    }

    /// The landing turn's chord at the mean reach is the inlier distance, and it is a full turn once that spans the diameter.
    #[test]
    fn the_landing_region_turns_as_far_as_the_inlier_distance_reaches() {
        let (distance, reach) = (0.18, 12.0);
        let support = AgreementSupport::landing(distance, reach, false);
        assert_eq!(support.radius, distance);
        let half = support.yaw_width / 2.0;
        assert!((2.0 * reach * (half / 2.0).sin() - distance).abs() < 1e-12);
        // small turns: the lever rule, turn = distance / reach
        assert!((half - distance / reach).abs() < 1e-4 * half);
        assert_eq!(
            AgreementSupport::landing(3.0, 1.0, true).yaw_width,
            2.0 * std::f64::consts::PI
        );
        assert_eq!(
            AgreementSupport::landing(0.2, 0.0, true).yaw_width,
            2.0 * std::f64::consts::PI
        );
    }
}
