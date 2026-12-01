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
//! and each cloud onto every look-alike place as well, until the target's log posterior odds against the look-alikes
//! (each weighted by its fits and its own prior from the graph) and none of them, plus agreement, leave the range.

use rayon::prelude::*;

use crate::closure_check::connection_fit::{closure_noise, dump_icp, icp, quantization_floor, IcpParams, IcpResult};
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
    /// Its log posterior odds after the single scan (nats): the single scan's evidence minus its prior cost, the target
    /// against none of these (the look-alikes, not fitted yet, can only lower it); the verification buffer ranks by it.
    pub(crate) odds: f64,
    pub(crate) fast_s: f64,
}

impl PendingExtension {
    /// Verification stage: extension rounds and the yank verdict; the result's seconds include the fast match's.
    pub(crate) fn run(self) -> ClosureSearchResult {
        let fast_s = self.fast_s;
        let dumps = self.search.dump_s.clone();
        let structures = self.search.fit_structures.clone();
        let dumped_before = *dumps.lock().expect("dump seconds");
        let started = std::time::Instant::now();
        let mut result = self.extend();
        result.diag.fit_structures.extend(std::mem::take(&mut *structures.lock().expect("fit structures")));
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
            look_alike_seeds: seeds,
            base,
            ..
        } = self;
        let (cur_idx, target_idx) = (diag.source_id, search.target_idx);
        let key_suffix = search.icp_key_suffix();
        let memo_alignment =
            |onto: usize, tag: &str, at: usize, compute: &mut dyn FnMut() -> Vec<f64>| -> Vec<f64> {
                search.memo_alignment_onto(onto, &key_suffix, tag, at, compute)
            };
        let t0 = std::time::Instant::now();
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

/// A look-alike place the extension weighs against the target: its keyframe and the seed there (`look_alike_seeds`).
pub(crate) struct LookAlikeSeed {
    pub(crate) keyframe: usize,
    pub(crate) rotation: Mat3,
    pub(crate) translation: Vec3,
}

/// A place the source may be at in the extension's test (the target or a look-alike): its single fit seeds each round
/// onto its own growing stack, and its clouds' fit evidence adds up (nats).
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
    fn new(search: &ClosureSearch, keyframe: usize, first: IcpResult, evidence: f64, cost: f64, target_end: usize) -> Place {
        let half_range = search.config.target_half_range(1);
        let ids: Vec<usize> = (keyframe.saturating_sub(half_range)..=keyframe + half_range)
            .filter(|&k| k < target_end && k < search.key_poses.len())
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
    /// Widen the stack to this round's `range_half`, then add keyframes near where the single fit puts cloud `j`'s
    /// keyframe (`positions[j]`); returns that spot.
    fn grow(&mut self, search: &ClosureSearch, positions: &[Vec3], j: usize, range_half: usize, target_end: usize) -> Vec3 {
        let widened: Vec<usize> = (self.keyframe.saturating_sub(range_half)..=self.keyframe + range_half)
            .filter(|&k| k < target_end && !self.ids.contains(&k))
            .collect();
        self.stack.add(search, &widened);
        self.ids.extend(widened);
        let placed = mat3::add(&mat3::mat_vec(&self.first.rotation, &positions[j]), &self.first.translation);
        let mut near: Vec<(f64, usize)> = (0..target_end)
            .filter(|k| !self.ids.contains(k))
            .map(|k| (mat3::norm(&mat3::sub(&positions[k], &placed)), k))
            .filter(|&(d, _)| d < search.mean_reach)
            .collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let added: Vec<usize> = near.into_iter().map(|(_, k)| k).take(self.submap_size).collect();
        self.stack.add(search, &added);
        self.ids.extend(added);
        placed
    }
}

/// The memo an extension's fits go through: (onto keyframe, tag, where the alignment starts, compute).
type PlaceMemo<'a> = dyn Fn(usize, &str, usize, &mut dyn FnMut() -> Vec<f64>) -> Vec<f64> + Sync + 'a;

impl ClosureSearch {
    /// A look-alike's single fit, as the fast match fits the target (`search_stage`): from its seed, against its submap,
    /// with the same pairing and fitness gate; (fit, evidence), evidence NaN when it did not converge or pass the gate.
    fn look_alike_fit(&self, seed: &LookAlikeSeed, source: &PointCloud, memo: &PlaceMemo) -> (IcpResult, f64) {
        let half_range = self.config.target_half_range(1);
        let window: Vec<usize> = (seed.keyframe.saturating_sub(half_range)
            ..=(seed.keyframe + half_range).min(self.key_poses.len() - 1))
            .collect();
        let inliers = self.inlier_squared_distance(self.single_fit_target_grid());
        let fitness_gate = self.fitness_gate(self.single_fit_target_grid());
        let encoded = memo(seed.keyframe, &format!("la{}icpr", self.target_idx), 0, &mut || {
            let target = self.stacked_cloud(window.iter().copied());
            let tree = KdTree::build(&target);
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
            );
            let evidence = if icp.converged && fitness_gate.passes(&icp) {
                self.likelihood_ratio(source, &target, &tree, &icp, &window, inliers).0.max(0.0)
            } else {
                f64::NAN
            };
            let mut v = crate::closure_check::alignment_memo::encode_icp_logged(&icp);
            v.push(evidence);
            v
        });
        let at = crate::closure_check::alignment_memo::ICP_LOGGED_LEN;
        (crate::closure_check::alignment_memo::decode_icp(&encoded[..at]), encoded[at])
    }

    /// Fit cloud `j` onto `place`'s stack from its single fit (refinement only), through the memo under `tag`:
    /// [source points, `encode_icp_logged`, likelihood ratio (NaN unconverged)].
    #[allow(clippy::too_many_arguments)]
    fn round_fit(
        &self,
        place: &Place,
        j: usize,
        params: &IcpParams,
        inliers: f64,
        tag: &str,
        dump_suffix: &str,
        memo: &PlaceMemo,
    ) -> Vec<f64> {
        memo(place.keyframe, tag, 1, &mut || {
            let key_pose = &self.key_poses.get(j);
            let Some(body) = &key_pose.body_cloud else {
                return vec![f64::NAN; ROUND_LIKELIHOOD_AT + 1];
            };
            let source = transform_cloud(
                self.keyframe_clouds.get(j, body).voxelized(self.config.submap_resolution),
                &key_pose.rotation_global,
                &key_pose.translation_global,
            );
            let target_points = place.stack.index.points();
            let icp = icp(&source, target_points, &place.stack.index, &place.first.rotation, &place.first.translation, params);
            // diagnostics: the target place's round fits only (look-alikes' tags start "la")
            if crate::closure_check::connection_fit::fit_structure_on() && tag.starts_with("xi") {
                let moved = transform_cloud(&source, &icp.rotation, &icp.translation);
                if let Some(structure) = crate::closure_check::connection_fit::fit_structure(&moved, target_points, &place.stack.index, params) {
                    self.fit_structures.lock().expect("fit structures").push((tag.to_string(), structure));
                }
            }
            if !self.config.closure_icp_dump_dir.is_empty() {
                let t0 = std::time::Instant::now();
                dump_icp(
                    &self.config.closure_icp_dump_dir,
                    self.diag.source_id,
                    place.keyframe,
                    &source,
                    target_points,
                    (&place.first.rotation, &place.first.translation),
                    &icp,
                    dump_suffix,
                );
                self.debug_io_s.add(t0.elapsed().as_secs_f64());
                *self.dump_s.lock().expect("dump seconds") += t0.elapsed().as_secs_f64();
            }
            let mut v = vec![source.len() as f64];
            v.extend(crate::closure_check::alignment_memo::encode_icp_logged(&icp));
            v.push(if icp.converged {
                self.likelihood_ratio(&source, target_points, &place.stack.index, &icp, &place.ids, inliers).0
            } else {
                f64::NAN
            });
            v
        })
    }

    /// Fit one more source cloud per round on a growing target, and onto each look-alike place; the target's margin
    /// (`place_margin`: log posterior odds against the look-alikes, each weighted by its fit evidence and its prior cost
    /// from the graph, and none of them) vs `UncertaintyRange` on the prior cost `base` decides (`place_verdict`).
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
        // each cloud is a separate scan fit to the target, so their log likelihood ratios add (a sequential test)
        let mut target = Place::new(self, target_idx, first.clone(), -(1.0 - diag.confidence).ln(), base, target_end);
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
        let config = &self.config.deterministic_config;
        let points = |k: usize| {
            self.key_poses.body_cloud(k).as_ref().map_or(0, |body| {
                self.keyframe_clouds.get(k, body).voxelized(self.config.submap_resolution).len()
            })
        };
        // the look-alikes' single fits, each charged as a fast match's fit of the source onto that place's submap
        let source_cloud = (!look_alikes.is_empty()).then(|| self.stacked_cloud(std::iter::once(cur_idx)));
        if let (Some(progress), Some(source)) = (&self.progress, &source_cloud) {
            let source_points = source.len() as f64;
            let fits: Vec<f64> = look_alikes
                .iter()
                .map(|seed| {
                    let window = seed.keyframe.saturating_sub(half_range)..=(seed.keyframe + half_range).min(self.key_poses.len() - 1);
                    config.fast_match_scans_fixed_overhead
                        + config.fast_match_scans_per_point * (source_points + window.map(points).sum::<usize>() as f64)
                        + config.fast_match_scans_per_source_point * source_points
                })
                .collect();
            // they run in parallel (`Config::fit_job_width`)
            progress.round_started(parallel_scans(&fits, self.config.fit_job_width()));
        }
        // H_l: each look-alike place, fit and scored by the same code as the target, its prior cost from its own yank
        let graph = self.graph_relative_covariances(&look_alikes.iter().map(|seed| seed.keyframe).collect::<Vec<usize>>());
        // each look-alike's single fit is independent of the others: in parallel, collected in seed order
        let mut places: Vec<Place> = look_alikes
            .par_iter()
            .zip(graph.par_iter())
            .map(|(seed, graph_covariance)| {
                let (fit, evidence) = self.look_alike_fit(seed, source_cloud.as_ref().expect("look-alikes"), memo);
                // a fit without a covariance is no measurement: no such place there
                let yank = self.place_yank_stdevs(seed.keyframe, &fit, graph_covariance);
                let evidence = if yank.is_some() { evidence } else { f64::NAN };
                let yank = yank.unwrap_or(f64::INFINITY);
                Place::new(self, seed.keyframe, fit, evidence, self.place_cost(yank, self.keep_rate(yank)), target_end)
            })
            .collect();
        diag.look_alike_keyframes = places.iter().map(|p| p.keyframe).collect();
        diag.look_alike_costs = places.iter().map(|p| p.cost).collect();
        diag.look_alike_fits = places.len();
        // a look-alike whose term is under f64's resolution of the target's (e^(S_l - c_l) < ε e^(S_t - c_t)) cannot move
        // the sum at like evidence per cloud from here on: its rounds are skipped and its term stays as it is
        for place in &mut places {
            if place.evidence - place.cost < target.evidence - base + f64::EPSILON.ln() {
                place.extends = false;
                diag.look_alike_skipped += 1;
            }
        }
        let range = UncertaintyRange::new(&self.config, clouds.len() + 1, diag.pressure);
        let terms = |places: &[Place]| places.iter().map(|place| place.evidence - place.cost).collect::<Vec<f64>>();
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
                (diag.decision_margin, diag.decision_base, diag.decision_step) = (single_margin, base, 0);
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
        let support = self.agreement_support(inliers);
        let sums = crate::loop_overlap::odometry_error_estimate_sums(&self.key_poses, &self.config, self.error_estimate);
        let single_floor = quantization_floor(self.single_fit_target_grid(), self.config.submap_resolution, self.mean_reach);
        let round_floor = quantization_floor(self.config.submap_resolution, self.config.submap_resolution, self.mean_reach);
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
        // a round's fit: (its alignment, likelihood ratio, evidence); a cloud that did not fit, or fit >
        // closure_search_radius from the place's single fit's placement, adds no evidence
        let scored = |round: &[f64], j: usize, placed: &Vec3| {
            let icp = crate::closure_check::alignment_memo::decode_icp(&round[1..ROUND_LIKELIHOOD_AT]);
            let likelihood = round[ROUND_LIKELIHOOD_AT];
            let moved = mat3::norm(&mat3::sub(
                &mat3::add(&mat3::mat_vec(&icp.rotation, &positions[j]), &icp.translation),
                placed,
            )) > radius;
            let evidence = if icp.converged && !moved && likelihood.is_finite() {
                likelihood.max(0.0)
            } else {
                0.0
            };
            (icp, likelihood, evidence)
        };
        for (step, &j) in clouds.iter().enumerate() {
            // round seconds, minus debug dumps
            let round_started = std::time::Instant::now();
            let dumped_before = *self.dump_s.lock().expect("dump seconds");
            let step = step + 1;
            // widen each place's stack for this many clouds, then add keyframes near where this cloud lands there
            let range_half = self.config.target_half_range(step + 1);
            let placed = target.grow(self, &positions, j, range_half, target_end);
            let look_alike_placed: Vec<Option<Vec3>> = places
                .iter_mut()
                .map(|place| place.extends.then(|| place.grow(self, &positions, j, range_half, target_end)))
                .collect();
            // report this round's estimated cost to the deterministic schedule before its fits start: one fit per place
            if let Some(progress) = &self.progress {
                let source_points = points(j) as f64;
                let fit = |place: &Place| {
                    config.verification_scans_per_round
                        + config.verification_scans_per_round_point * (source_points + place.stack.index.points().len() as f64)
                };
                // the target's fit, then the look-alikes' together (`Config::fit_job_width`)
                let look_alike_fits: Vec<f64> = places.iter().filter(|place| place.extends).map(fit).collect();
                progress.round_started(fit(&target) + parallel_scans(&look_alike_fits, self.config.fit_job_width()));
            }
            // "xi": the round's fit information is stored (`encode_icp_logged`); older "xc" entries lack it
            let round = self.round_fit(&target, j, &params, inliers, &format!("xi{j}"), &format!("_c{j}"), memo);
            let (icp, likelihood, evidence) = scored(&round, j, &placed);
            target.evidence += evidence;
            // the same cloud onto each look-alike, from its own single fit
            // the places' fits are independent: run in parallel, each place's evidence added in place order (same sums)
            let tag = format!("la{target_idx}xi{j}");
            let suffix = format!("_l{target_idx}_c{j}");
            let evidences: Vec<Option<f64>> = places
                .par_iter()
                .zip(look_alike_placed.par_iter())
                .map(|(place, placed)| {
                    placed.as_ref().map(|placed| {
                        let round = self.round_fit(place, j, &params, inliers, &tag, &suffix, memo);
                        scored(&round, j, placed).2
                    })
                })
                .collect();
            for (place, evidence) in places.iter_mut().zip(evidences) {
                if let Some(evidence) = evidence {
                    place.evidence += evidence;
                    diag.look_alike_fits += 1;
                }
            }
            ratios.push(if base > 0.0 { evidence / base } else { f64::INFINITY });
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
            // diagnostics: this round against the original single fit, raw fit covariances (`icp_distrust` not applied)
            if let Some((d, fits, source_drift, target_drift)) = original.difference(&current, &source_position, &sums, [1.0, 1.0]) {
                diag.extension_round_differences.push(RoundDifference {
                    keyframe: j,
                    target_keyframe,
                    original_target_keyframe: target_idx,
                    difference: d,
                    fits,
                    drift: std::array::from_fn(|i| std::array::from_fn(|k| source_drift[i][k] + target_drift[i][k])),
                });
            }
            // EXPERIMENT (Jeff 2026-11-30): 0.0.6's agreement ruler: the gap between consecutive fits' placements of the
            // source (shift, and turn at the mean reach) over 0.0.6's closure_icp_inlier_distance_m (0.387 m), capped at 5
            // (a cloud that did not fit counts as 5), scored 1.5 (1 - apart²) nats (ln of 0.0.6's multiplier)
            let _ = (&sums, &support);
            let at = |p: &Placement| mat3::add(&mat3::mat_vec(&p.rotation, &source_position), &p.translation);
            let shift = mat3::norm(&mat3::sub(&at(&current), &at(&previous)));
            let turn = mat3::angular_distance(&previous.rotation, &current.rotation);
            let apart = ((shift.powi(2) + (self.mean_reach * turn).powi(2)).sqrt() / self.config.closure_agreement_ruler_m).min(5.0);
            let apart = if apart.is_finite() && icp.converged { apart } else { 5.0 };
            let (round_agreement, distance2) = (1.5 * (1.0 - apart * apart), apart * apart);
            agreement += round_agreement;
            previous = current;
            diag.cloud_agreement.push(round_agreement);
            diag.cloud_agreement_distance2.push(distance2);
            diag.agreement_evidence = agreement;
            diag.extension_clouds_used = step;
            diag.cost_extension_rounds_s.push(
                round_started.elapsed().as_secs_f64()
                    - (*self.dump_s.lock().expect("dump seconds") - dumped_before),
            );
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
            diag.extension_rounds_target_points.push(target.stack.index.points().len());
            diag.extended_fitness = icp.fitness;
            diag.extended_likelihood_ratio = likelihood;
            // the log posterior odds of the target against the look-alikes and none of them, with agreement
            diag.extended_confidence = 1.0 - (-(odds + agreement).max(0.0)).exp();
            if let Some(verdict) = place_verdict(margin, base, range.at(step)) {
                let verdict = verdict.then(|| first.clone());
                if found.is_none() {
                    (diag.decision_margin, diag.decision_base, diag.decision_step) = (margin, base, step);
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
                (diag.decision_margin, diag.decision_base, diag.decision_step) = (margin, base, diag.extension_clouds_used);
                accept(margin)
            }
            None => None,
        }
    }
}

/// Where an extension round's likelihood ratio sits in its memo entry: after the source size and `encode_icp_logged`.
const ROUND_LIKELIHOOD_AT: usize = 1 + crate::closure_check::alignment_memo::ICP_LOGGED_LEN;

/// The target's log posterior odds (nats) against the look-alikes and none of them: its term `target` (S_t - c_t) against
/// each look-alike's term and 0 (none of these), equal priors over the hypotheses: -ln(e^-target + Σ_l e^(term_l - target)),
/// taken so a tie stays below 0 (the largest summand is factored out and the rest added through ln_1p).
/// Scans that independent jobs of `scans` take on `width` threads: at least their sum over the width and their longest
/// (a schedule's makespan lower bounds, Graham 1969); 1 thread = their sum.
pub(crate) fn parallel_scans(scans: &[f64], width: f64) -> f64 {
    let sum: f64 = scans.iter().sum();
    let longest = scans.iter().copied().fold(0.0, f64::max);
    (sum / width.max(1.0)).max(longest)
}

pub(crate) fn log_posterior_odds(target: f64, look_alikes: &[f64]) -> f64 {
    let gaps: Vec<f64> = look_alikes.iter().copied().chain([0.0]).map(|term| term - target).collect();
    let (top_at, top) = gaps.iter().copied().enumerate().fold((0, f64::NEG_INFINITY), |best, (i, g)| if g > best.1 { (i, g) } else { best });
    let rest: f64 = gaps.iter().enumerate().filter(|&(i, _)| i != top_at).map(|(_, g)| (g - top).exp()).sum();
    -(top + rest.ln_1p())
}

/// The extension's margin (nats): the target's log posterior odds (`log_posterior_odds` of its fit evidence minus its
/// prior cost `base`, against the look-alikes' terms) plus agreement; -inf once a cloud did not fit. With no look-alikes
/// it is the summed evidence + agreement - base, the sequential test's.
pub(crate) fn place_margin(fit_evidence: f64, agreement: f64, base: f64, look_alikes: &[f64]) -> f64 {
    if agreement == f64::NEG_INFINITY {
        return f64::NEG_INFINITY;
    }
    log_posterior_odds(fit_evidence - base, look_alikes) + agreement
}

/// The verdict at an uncertainty range (low, high) on evidence over the prior cost: pass once the margin is at least
/// (high - 1) x `base` and the place is likelier than not (margin > 0), fail once it is at most (low - 1) x `base`.
pub(crate) fn place_verdict(margin: f64, base: f64, (low, high): (f64, f64)) -> Option<bool> {
    if margin > 0.0 && margin >= (high - 1.0) * base {
        Some(true)
    } else if margin <= (low - 1.0) * base {
        Some(false)
    } else {
        None
    }
}

/// The different-place alternative for consecutive alignments: uniform over where a round's refinement can land,
/// translation within `radius` of the seed (a disc when `planar`) and yaw within `yaw_width`.
pub struct AgreementSupport {
    pub radius: f64,
    pub yaw_width: f64,
    pub planar: bool,
    /// The fits' variance components (`connection_fit::calibrated`); [1, 1] = the fit covariance as it is.
    pub components: [f64; 2],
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
        AgreementSupport { radius: inlier_distance, yaw_width: 2.0 * half_turn, planar, components: [1.0, 1.0] }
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
        if !self.finite_with(current, source) {
            return Some((f64::NEG_INFINITY, f64::INFINITY));
        }
        let (difference, fits, source_drift, target_drift) = self.difference(current, source, sums, support.components)?;
        // summed in the order the agreement always has: fits, then source drift, then target drift
        let covariance: Mat6 =
            std::array::from_fn(|i| std::array::from_fn(|k| fits[i][k] + source_drift[i][k] + target_drift[i][k]));
        agreement_evidence(&[difference[0], difference[1], difference[2]], &[difference[3], difference[4], difference[5]], &covariance, support)
    }
    /// Whether both alignments are finite where they place the source keyframe.
    fn finite_with(&self, current: &Placement, source: &Vec3) -> bool {
        let at = |p: &Placement| mat3::add(&mat3::mat_vec(&p.rotation, source), &p.translation);
        let (placed, before) = (at(current), at(self));
        placed.iter().chain(&before).all(|v| v.is_finite()) && current.rotation.iter().flatten().all(|v| v.is_finite())
    }
    /// d = `current`'s alignment of the source (at `source`) minus this one's (turn, shift; `Edge` order), the two fits'
    /// covariances at the placed source summed (each with `components`, `connection_fit::calibrated`), and the odometry
    /// drift between the two clouds on the source side and on the target side; None when not finite or without either
    /// fit's covariance.
    fn difference(
        &self,
        current: &Placement,
        source: &Vec3,
        sums: &[crate::loop_overlap::Sums],
        components: [f64; 2],
    ) -> Option<([f64; 6], Mat6, Mat6, Mat6)> {
        if !self.finite_with(current, source) {
            return None;
        }
        let at = |p: &Placement| mat3::add(&mat3::mat_vec(&p.rotation, source), &p.translation);
        let (placed, before) = (at(current), at(self));
        let fit = |p: &Placement| covariance_at(&p.information?, &p.floor, &placed, components);
        let between = |a: usize, b: usize, at: &Vec3| crate::loop_overlap::odometry_relative_covariance(sums, a.min(b), a.max(b), at);
        let turn_by = blocks6(&self.rotation, &[[0.0; 3]; 3], &[[0.0; 3]; 3], &self.rotation);
        let source_drift = mat6_mul(&mat6_mul(&turn_by, &between(self.keyframe, current.keyframe, source)), &transpose6(&turn_by));
        let target_drift = between(self.target_keyframe, current.target_keyframe, &placed);
        let (a, b) = (fit(self)?, fit(current)?);
        let fits: Mat6 = std::array::from_fn(|i| std::array::from_fn(|k| a[i][k] + b[i][k]));
        let turn = rotation_vector(&mat3::mat_mul(&current.rotation, &mat3::transpose(&self.rotation)));
        let shift = mat3::sub(&placed, &before);
        Some(([turn[0], turn[1], turn[2], shift[0], shift[1], shift[2]], fits, source_drift, target_drift))
    }
}

/// A world correction's covariance (`Edge` order, translation at the point `at`) from its information about
/// p -> p + ω x p + τ, plus the grid floor (`closure_noise`): at `at` the correction is (ω, τ - [at]x ω) = K (ω, τ), so the
/// information there is K⁻ᵀ I K⁻¹ with K⁻¹ = [[I, 0], [[at]x, I]].
fn covariance_at(information: &Mat6, floor: &[f64; 6], at: &Vec3, components: [f64; 2]) -> Option<Mat6> {
    let back = blocks6(&mat3::identity(), &[[0.0; 3]; 3], &mat3::skew(at), &mat3::identity());
    let moved = mat6_mul(&mat6_mul(&transpose6(&back), information), &back);
    Some(crate::closure_check::connection_fit::calibrated(closure_noise(&moved, floor)?, components)?.covariance)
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
    use super::{
        agreement_evidence, extension_clouds, log_posterior_odds, place_margin, place_verdict, AgreementSupport, Placement,
    };
    use crate::closure_check::connection_fit::quantization_floor;
    use crate::closure_check::connection_fit::{icp, IcpParams};
    use crate::mat3;
    use crate::pointcloud::{KdForest, KdTree, NearestIndex, PointCloud};

    /// Source clouds never share a keyframe with the target side, stay half_range apart, and are spaced along odometry.
    /// Parallel fits take their sum over the width or their longest, whichever is more; one thread is their sum.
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

    /// The clouds' evidence adds: several clouds each fitting below the bar pass together, which no one of them can.
    #[test]
    fn the_clouds_evidence_adds_up_against_the_bar() {
        let base = 4.0;
        // a single scan and three clouds at 1.3 nats each (a third of the cost apiece)
        let clouds = [1.3; 4];
        let mut fit_evidence = 0.0;
        let margins: Vec<f64> = clouds
            .iter()
            .map(|e| {
                fit_evidence += e;
                place_margin(fit_evidence, 0.0, base, &[])
            })
            .collect();
        assert!(margins.windows(2).all(|pair| pair[1] > pair[0]), "{margins:?} does not grow");
        assert!((margins[3] - 1.2).abs() < 1e-12 && margins[2] < 0.0, "{margins:?}");
        assert_eq!(place_verdict(margins[3], base, (1.0, 1.0)), Some(true));
        // the median of the four (1.3, under the cost) could never pass
        // disagreement takes from the sum
        assert!((place_margin(fit_evidence, -2.0, base, &[]) + 0.8).abs() < 1e-12);
        // a cloud that did not fit sinks it; no cost and no evidence is no pass
        assert_eq!(place_margin(fit_evidence, f64::NEG_INFINITY, base, &[]), f64::NEG_INFINITY);
        assert_eq!(place_verdict(place_margin(0.0, 0.0, 0.0, &[]), 0.0, (0.05, 3.0)), Some(false));
    }

    /// Evidence (nats, clipped at 0 as the extension's rounds are) of one scan fit onto a place from `seed`: the fit and
    /// likelihood code the extension runs for the target and for each look-alike.
    fn place_evidence(scan: &[[f32; 3]], place: &[[f32; 3]], seed: &[f64; 3]) -> f64 {
        let tree = KdTree::build(place);
        let params = IcpParams {
            max_iterations: 30,
            max_correspondence_distance: 0.3,
            inlier_squared_distance: 0.04,
            point_to_plane: true,
            settled_motion: 0.0,
        };
        let fit = icp(scan, place, &tree, &mat3::identity(), seed, &params);
        let moved = crate::pointcloud::transform_cloud(scan, &fit.rotation, &fit.translation);
        let samples = crate::gsc_pgo::Config::default().closure_likelihood_width_samples;
        let ratio = crate::closure_check::connection_fit::likelihood_ratio(&moved, place, &tree, 10.0, 0.04, samples, None).0;
        if fit.converged && ratio.is_finite() {
            ratio.max(0.0)
        } else {
            0.0
        }
    }

    /// The scans an extension stacks up: the corner sampled at a different spacing each (separate scans of one place).
    fn scans() -> Vec<Vec<[f32; 3]>> {
        (0..16).map(|k| corner(0.06 + 0.01 * k as f32)).collect()
    }

    fn shifted(points: &[[f32; 3]], x: f32) -> Vec<[f32; 3]> {
        points.iter().map(|p| [p[0] + x, p[1], p[2]]).collect()
    }

    /// A repeated corridor: a second, identical place. Every scan fits it exactly as well as the target, so the clouds
    /// never move the odds between the two: at the same prior cost they stay even (never at the pass level while the range
    /// is open), and where the graph favours the look-alike they stay against the target, however many clouds; summed
    /// against "a random place" alone (the plain sequential test) it would pass.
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
            assert!((even + none_share).abs() < 1e-4, "{at_target} nats vs a look-alike's {at_look_alike}: {even}");
            assert_ne!(place_verdict(even, base, (0.05, high)), Some(true));
            // the graph favours the look-alike (the target's yank costs 2 nats more)
            let against = place_margin(at_target, 0.0, base + 2.0, &[at_look_alike - base]);
            assert!(against < -1.9, "passed at {at_target} nats vs a look-alike's {at_look_alike}: {against}");
        }
        assert!(at_target > 16.0 && (at_target - at_look_alike).abs() < 1e-3 * at_target, "{at_target} vs {at_look_alike}");
        // against "a random place" alone (the plain sequential test) it would pass
        let high = crate::gsc_pgo::Config::default().barely_pass_uncertainty_range;
        assert_eq!(place_verdict(place_margin(at_target, 0.0, base, &[]), base, (0.05, high)), Some(true));
    }

    /// A distinct place: its look-alike shares the floor and one wall but not the other wall, so scans fit it worse and the
    /// candidate earns evidence against it cloud by cloud; one scan cannot pass the bar, enough of them do.
    #[test]
    fn a_distinct_place_passes_with_enough_clouds() {
        let target = corner(0.05);
        let look_alike: Vec<[f32; 3]> =
            shifted(&corner(0.05), 50.0).into_iter().filter(|p| p[1] > 0.05 || p[2] < 0.05).collect();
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
        assert!(at_look_alike < at_target / 2.0, "{at_look_alike} vs {at_target}");
        assert!(margins[0] < 0.0, "{margins:?}");
        assert_eq!(place_verdict(margins[15], base, (0.05, high)), Some(true), "{margins:?}");
    }

    /// No look-alikes: the bar is the base alone, so the test is the plain sequential one; look-alikes that fit nothing
    /// cost ln(1 + L), the old ln(places) count; a look-alike fitting as well as the target costs more than its evidence.
    #[test]
    fn without_look_alikes_the_test_is_the_sequential_one() {
        for (evidence, agreement, base) in [(3.2, 0.0, 4.0), (7.5, -1.25, 2.0), (0.4, 0.0, 6.0)] {
            assert_eq!(place_margin(evidence, agreement, base, &[]), evidence - base + agreement);
        }
        // look-alikes that fit nothing at no cost: ln(1 + L) off the odds, the old ln(places)
        assert!((log_posterior_odds(5.0, &[0.0, 0.0, 0.0]) - (5.0 - 4f64.ln())).abs() < 1e-12);
        // a tie with a look-alike is even odds (none of these far behind); a tie with it and with none of these, 1 in 3
        assert!(log_posterior_odds(40.0, &[40.0]) <= 0.0 && log_posterior_odds(40.0, &[40.0]) > -1e-12);
        assert!((log_posterior_odds(0.0, &[0.0]) + 2f64.ln()).abs() < 1e-12);
        // no overflow where e^S would
        assert!(log_posterior_odds(800.0, &[800.0, 1.0]) <= 0.0);
    }

    /// The graph's prior decides between places the scans cannot tell apart: an identical look-alike that would need a
    /// far larger yank (cost 40 nats over the target's) is no rival, so the candidate passes from the single scan on;
    /// one about as likely by the graph (0.1 nats over) still competes: the target's odds stay at that 0.1 nats however
    /// many clouds, so it passes only where the range has closed to under 0.1 nats over even odds.
    #[test]
    fn the_graph_prior_rules_out_a_far_identical_look_alike_but_not_a_near_one() {
        let (target, look_alike) = (corner(0.05), shifted(&corner(0.05), 50.0));
        let base = 0.5;
        let range = crate::uncertainty_range::UncertaintyRange::new(&crate::gsc_pgo::Config::default(), 16, 0.0);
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
        assert!(far_scores.iter().all(|&m| place_verdict(m, base, range.at(0)) == Some(true)), "{far_scores:?}");
        assert!(near_scores.iter().all(|&m| (m - 0.1).abs() < 1e-2), "{near_scores:?}");
        for (step, &margin) in near_scores.iter().enumerate() {
            let (low, high) = range.at(step);
            let passes = place_verdict(margin, base, (low, high)) == Some(true);
            assert_eq!(passes, (high - 1.0) * base <= margin, "step {step}: {near_scores:?}");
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
        AgreementSupport { radius: 3.0, yaw_width: 2.0 * std::f64::consts::PI / 60.0, planar: false, components: [1.0, 1.0] }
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
        let (fit_evidence, base) = (3.2, 4.0);
        assert_eq!(place_margin(fit_evidence, agree, base, &[]), fit_evidence - base);
        let shifted = Placement { translation: mat3::add(&current.translation, &[0.3, 0.0, 0.0]), ..placement(0.1, 2) };
        let (disagree, far) = previous.agreement(&shifted, &source, &sums, &support()).expect("covariances");
        assert!(disagree < 0.0 && far > near, "disagreement {disagree} at d² {far}");
        assert!(place_margin(fit_evidence, disagree, base, &[]) < fit_evidence - base);
        // a cloud that did not fit sinks it, whatever the evidence
        assert_eq!(place_margin(fit_evidence, f64::NEG_INFINITY, base, &[]), f64::NEG_INFINITY);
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
