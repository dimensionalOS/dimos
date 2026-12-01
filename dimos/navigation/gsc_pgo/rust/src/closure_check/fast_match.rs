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

//! Stage 3's fast match (`ClosureSearch::search_stage`): single-scan ICP, degeneracy, the uninformative bound, evidence, then the
//! yank gate on the single scan: a clear pass or fail is decided here, a match inside the uncertainty range goes to the extension.

use crate::candidates::similarity_discovery;
use crate::closure_check::connection_fit::{dump_icp, noise_and_spacing, IcpParams};
use crate::closure_check::{rejected, ClosureSearch, ClosureSearchResult, SearchStage};
use crate::extension::PendingExtension;
use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{KdTree, PointCloud};
use crate::state::TimingStats;

impl ClosureSearch {
    pub(crate) fn search_stage(self) -> SearchStage {
        let mut diag = self.diag.clone();
        let (cur_idx, target_idx) = (diag.source_id, self.target_idx);
        let (init_rotation, init_translation) = (self.init_rotation, self.init_translation);
        let mut timing = TimingStats::default();
        let half_range = self.config.target_half_range(1);
        // source scan and target submap + tree, built lazily (never on full cache hits); build seconds kept apart
        let built_s = std::cell::Cell::new(0.0);
        let source_cell = std::cell::OnceCell::new();
        let source_cloud = || -> &PointCloud {
            source_cell.get_or_init(|| {
                let started = std::time::Instant::now();
                let cloud = self.stacked_cloud(std::iter::once(cur_idx));
                built_s.set(built_s.get() + started.elapsed().as_secs_f64());
                cloud
            })
        };
        let clouds_cell = std::cell::OnceCell::new();
        let clouds = || -> &(PointCloud, PointCloud, KdTree) {
            let source = source_cloud();
            clouds_cell.get_or_init(|| {
                let started = std::time::Instant::now();
                let target_cloud = self.stacked_cloud(
                    target_idx.saturating_sub(half_range)
                        ..=(target_idx + half_range).min(self.key_poses.len() - 1),
                );
                let target_tree = KdTree::build(&target_cloud);
                built_s.set(built_s.get() + started.elapsed().as_secs_f64());
                (source.clone(), target_cloud, target_tree)
            })
        };
        // a cloud computation, through the ICP cache when there is one
        let cache = self.icp_cache.clone();
        // point-to-plane, the thinned target and the early stop change ICP's result, so they are part of the key
        let key_suffix = self.icp_key_suffix();
        let memo = |tag: &str, compute: &mut dyn FnMut() -> Vec<f64>| -> Vec<f64> {
            match &cache {
                Some(cache) => {
                    cache.get_or(format!("{cur_idx}:{target_idx}:{tag}{key_suffix}"), compute)
                }
                None => compute(),
            }
        };
        // an alignment through the cache (`memo_alignment`)
        let memo_alignment = |tag: &str, at: usize, compute: &mut dyn FnMut() -> Vec<f64>| -> Vec<f64> {
            self.memo_alignment(&key_suffix, tag, at, compute)
        };

        // uninformative gate: when the graph is already surer of the two ends' relative position than ICP's fitness, the closure adds nothing
        let gate_error_estimate = diag.odometry_error_estimate_gate;
        let odometry_step = self.mean_step_xy_variance * gate_error_estimate[0];
        let step = |a: usize, b: usize| a.abs_diff(b) as f64 * odometry_step;
        let by_graph = diag
            .innovation_covariance
            .iter()
            .flatten()
            .all(|v| v.is_finite());
        let known: Mat3 = if by_graph {
            // the graph's covariance of the two ends' offset (heading swing and solved closures included)
            diag.innovation_covariance
        } else {
            // isotropic along the odometry and the kept closures, each closure at its weakest direction's variance
            let isotropic = self
                .kept_closures
                .iter()
                .fold(step(cur_idx, target_idx), |known, l| {
                    let weakest = mat3::jacobi_eigen(l.covariance_block(3, 3)).0[2];
                    let via = |a: usize, b: usize| step(target_idx, a) + weakest + step(cur_idx, b);
                    known.min(via(l.from, l.to)).min(via(l.to, l.from))
                });
            std::array::from_fn(|i| std::array::from_fn(|j| if i == j { isotropic } else { 0.0 }))
        };
        let (t0, built_before) = (std::time::Instant::now(), built_s.get());
        // the clouds' surface thickness (the sd off a point's surface patch, as the likelihood's width), which sets the gates
        let thickness = memo("pn", &mut || {
            let (source_cloud, target_cloud, target_tree) = clouds();
            let samples = self.config.closure_likelihood_width_samples;
            let source_tree = KdTree::build(source_cloud);
            vec![
                noise_and_spacing(source_cloud, &source_tree, samples).0,
                noise_and_spacing(target_cloud, target_tree, samples).0,
            ]
        });
        self.surface_variance.set(thickness[0].powi(2) + thickness[1].powi(2));
        let inliers = self.inlier_squared_distance(self.single_fit_target_grid());
        let fitness_gate = self.fitness_gate(self.single_fit_target_grid());
        diag.inlier_distance_m = inliers.sqrt();
        let mut icp = crate::closure_check::alignment_memo::decode_icp(&memo_alignment("icpr", 0, &mut || {
            let (source_cloud, target_cloud, target_tree) = clouds();
            crate::closure_check::alignment_memo::encode_icp_logged(&crate::closure_check::connection_fit::icp_thinned(
                source_cloud,
                target_cloud,
                target_tree,
                &init_rotation,
                &init_translation,
                &IcpParams {
                    max_iterations: self.config.closure_icp_max_iterations as usize,
                    max_correspondence_distance: self.seed_correspondence_distance(),
                    inlier_squared_distance: inliers,
                    point_to_plane: self.config.closure_icp_point_to_plane,
                    settled_motion: self.grid_resolution(self.single_fit_target_grid()),
                },
                self.config.closure_icp_early_stop.then_some(&fitness_gate),
                self.config.closure_icp_target_resolution_m,
            ))
        }));
        // diagnostics: the single fit's structure (`connection_fit::fit_structure`), full target, the fit's own gates
        if crate::closure_check::connection_fit::fit_structure_on() {
            let (source_cloud, target_cloud, target_tree) = clouds();
            let moved = crate::pointcloud::transform_cloud(source_cloud, &icp.rotation, &icp.translation);
            let params = IcpParams {
                max_iterations: 0,
                max_correspondence_distance: 0.0,
                inlier_squared_distance: inliers,
                point_to_plane: self.config.closure_icp_point_to_plane,
                settled_motion: 0.0,
            };
            if let Some(structure) = crate::closure_check::connection_fit::fit_structure(&moved, target_cloud, target_tree, &params) {
                self.fit_structures.lock().expect("fit structures").push(("icpr".to_string(), structure));
            }
        }
        timing.icp_s += t0.elapsed().as_secs_f64() - (built_s.get() - built_before);
        timing.submap_s = built_s.get();
        if let Some((source, target, _)) = clouds_cell.get() {
            diag.single_source_points = source.len();
            diag.single_target_points = target.len();
        }
        diag.single_target_points_thinned = icp.target_points;
        if !self.config.closure_icp_dump_dir.is_empty() && cache.is_none() {
            let dump_started = std::time::Instant::now();
            let (source_cloud, target_cloud, _) = clouds();
            dump_icp(
                &self.config.closure_icp_dump_dir,
                cur_idx,
                target_idx,
                source_cloud,
                target_cloud,
                (&init_rotation, &init_translation),
                &icp,
                "",
            );
            // diagnostics: both keyframes' graph poses at this fit, beside the dump
            let pose = |k: usize| (self.key_poses.rotation(k), self.key_poses.position(k));
            let _ = std::fs::write(
                std::path::Path::new(&self.config.closure_icp_dump_dir).join(format!("{cur_idx}_{target_idx}.poses.json")),
                format!("{{\"source\":{:?},\"target\":{:?}}}", pose(cur_idx), pose(target_idx)).replace('(', "[").replace(')', "]"),
            );
            *self.dump_s.lock().expect("dump seconds") += dump_started.elapsed().as_secs_f64();
        }
        diag.icp_converged = icp.converged;
        diag.icp_iterations = icp.iterations;
        diag.icp_stop = icp.stop.name();
        // where each puts the source keyframe
        let source_position = &self.key_poses.position(cur_idx);
        diag.icp_init_offset_m = mat3::norm(&mat3::sub(
            &mat3::add(
                &mat3::mat_vec(&icp.rotation, source_position),
                &icp.translation,
            ),
            &mat3::add(
                &mat3::mat_vec(&init_rotation, source_position),
                &init_translation,
            ),
        ));
        diag.icp_init_offset_deg =
            mat3::angular_distance(&icp.rotation, &init_rotation).to_degrees();
        diag.icp_fitness = icp.fitness;
        diag.icp_overlap = icp.overlap;
        diag.icp_inlier_mean_square = icp.inlier_mean_square();
        diag.icp_fitness_bound = fitness_gate.bound(icp.independent);
        diag.icp_independent = icp.independent;
        diag.icp_translation_norm = mat3::norm(&icp.translation);

        // the overlapping points' mean square is within a correct fit's bound; how much overlaps is the likelihood's to judge
        if !icp.converged || !fitness_gate.passes(&icp) {
            return SearchStage::Done(rejected(diag, "icp_reject", timing));
        }
        if self.config.closure_noise_init_spread {
            let (source_cloud, target_cloud, target_tree) = clouds();
            let landed = |rotation: &Mat3, translation: &Vec3| {
                crate::closure_check::connection_fit::icp_thinned(
                    source_cloud,
                    target_cloud,
                    target_tree,
                    rotation,
                    translation,
                    &IcpParams {
                        max_iterations: self.config.closure_icp_max_iterations as usize,
                        max_correspondence_distance: self.seed_correspondence_distance(),
                        inlier_squared_distance: inliers,
                        point_to_plane: self.config.closure_icp_point_to_plane,
                        settled_motion: self.grid_resolution(self.single_fit_target_grid()),
                    },
                    self.config.closure_icp_early_stop.then_some(&fitness_gate),
                    self.config.closure_icp_target_resolution_m,
                )
            };
            let pivot = self.key_poses.position(target_idx);
            let sector = std::f64::consts::TAU / self.config.scan_context_num_sectors.max(1) as f64;
            let before = icp.information;
            icp.information = crate::closure_check::connection_fit::with_init_spread(
                before,
                (&icp.rotation, &icp.translation),
                &pivot,
                [self.config.closure_search_radius.powi(2) / 4.0; 2],
                sector * sector / 12.0,
                landed,
            );
            // diagnostics: per-axis translation sd (m) of the fit alone and with its landings' spread
            let sd = |information: Option<[[f64; 6]; 6]>| {
                information.and_then(|i| crate::solve::Noise::from_information(&i)).map(|n| [3, 4, 5].map(|k| n.covariance[k][k].sqrt()))
            };
            eprintln!("init_spread {cur_idx} {target_idx} fit_sd {:?} with_spread_sd {:?}", sd(before), sd(icp.information));
        }
        // a fit without a covariance (under 7 residuals) is no measurement
        let Some(noise) = self.measured_noise(&icp) else {
            return SearchStage::Done(rejected(diag, "icp_reject", timing));
        };
        if self.degenerate(&noise, &mut diag) {
            return SearchStage::Done(rejected(diag, "degeneracy_reject", timing));
        }
        // the closure's translation covariance in world axes, as the graph takes it (`measured_noise`)
        let target_rotation = self.key_poses.rotation(target_idx);
        let translation_block: Mat3 = std::array::from_fn(|i| std::array::from_fn(|j| noise.covariance[3 + i][3 + j]));
        let closure_covariance = mat3::mat_mul(
            &mat3::mat_mul(&target_rotation, &translation_block),
            &mat3::transpose(&target_rotation),
        );
        diag.closure_translation_covariance = closure_covariance;
        // uninformative: the closure is no surer than the graph in any direction (its covariance minus the graph's is
        // positive semidefinite; for an isotropic closure this is its variance >= the graph's largest eigenvalue)
        let excess = mat3::sub_mat(&closure_covariance, &known);
        if self.config.closure_uninformative_gate && mat3::jacobi_eigen(excess).0[0] >= 0.0 {
            return SearchStage::Done(rejected(diag, "uninformative", timing));
        }
        let window: Vec<usize> = (target_idx.saturating_sub(half_range)
            ..=(target_idx + half_range).min(self.key_poses.len() - 1))
            .collect();
        let lr = memo("lr", &mut || {
            let (source_cloud, target_cloud, target_tree) = clouds();
            let (ratio, count, width) =
                self.likelihood_ratio(source_cloud, target_cloud, target_tree, &icp, &window, inliers);
            vec![ratio, count as f64, width]
        });
        let (ratio, width) = (lr[0], lr[2]);
        diag.likelihood_ratio = ratio;
        diag.likelihood_width = width;

        // recorded with the closure: its inliers' mean squared distance
        let score = icp.inlier_mean_square();
        // the closure measurement an alignment gives: the source keyframe moved by it, in the target's frame
        let measured = |rotation: &Mat3, translation: &Vec3| self.measured(rotation, translation);
        let (rotation_offset, translation_offset) =
            measured(&icp.rotation, &icp.translation);

        // graph yank: how far this constraint pulls the source from the current graph's relative pose (large = likely false closure);
        // a landmark-seeded search measures it from the pose the landmark implies, at that seed's covariance
        let (current_relative_rotation, current_relative_translation) =
            match self.landmark_seed_covariance {
                Some(covariance) => {
                    diag.innovation_covariance = covariance;
                    measured(&init_rotation, &init_translation)
                }
                None => measured(&mat3::identity(), &[0.0; 3]),
            };
        diag.yank_translation = mat3::norm(&mat3::sub(
            &translation_offset,
            &current_relative_translation,
        ));
        diag.yank_rotation_deg =
            mat3::angular_distance(&rotation_offset, &current_relative_rotation).to_degrees();
        diag.innovation = mat3::mat_vec(
            &self.key_poses.rotation(target_idx),
            &mat3::sub(&translation_offset, &current_relative_translation),
        );

        self.score_candidate(&mut diag);
        diag.keep_rate = self.keep_rate(diag.yank_stdevs);
        // stage 4b, look-alike places: the candidates checked grow with pressure (top_k / (1 - pressure): the candidates it
        // takes to meet top_k that are not the unclosed place, each candidate being that place with chance pressure; all
        // of them at pressure 1)
        let cap = (self.scan_context_config.candidate_top_k as f64 / (1.0 - diag.pressure))
            .ceil()
            .min(usize::MAX as f64) as usize;
        let mut look_alikes = similarity_discovery::LookAlikes::new(self.ranked.clone(), cap);
        let base = self.required_evidence(&diag);
        let mut error_estimate_sums: Option<Vec<crate::loop_overlap::Sums>> = None;
        let evidence = -(1.0 - diag.confidence).ln();
        // the look-alikes only lower the target's log odds (ln(Σ e^(S_l - c_l) + 1) >= 0), so its own cost is the least
        // bar: a single scan short of it is decided now, one past it with look-alikes is not yet
        let single_required = base;
        diag.look_alike_places = 1;
        // evidence over its bar, both in yank units (an unmet bar of 0 counts as passed)
        let ratio = if single_required > 0.0 {
            evidence / single_required
        } else {
            f64::INFINITY
        };
        let (low, high) = (
            self.config.barely_fail_uncertainty_range,
            self.config.barely_pass_uncertainty_range,
        );
        // extend as far as the clouds' summed evidence takes to reach the range's top at this scan's evidence per cloud
        // (the single scan and at least one more; no evidence: as far as allowed)
        let clouds = if evidence > 0.0 {
            (single_required * high / evidence).ceil()
        } else {
            f64::INFINITY
        };
        diag.extension_budget = (clouds.max(2.0) as usize).min(self.config.closure_extended_icp_max_keyframes);
        diag.required_confidence = 1.0 - (-single_required).exp();
        // each cloud adds about the single scan's evidence: one that can't reach its bar at full stack is decided now
        let reachable = !self.config.closure_extension_skip_unreachable
            || evidence * self.config.closure_extended_icp_max_keyframes as f64 >= single_required;
        // outside the uncertainty range the single scan decides; inside it the match is extended until it does
        if ratio <= low || (ratio < 1.0 && !reachable) {
            return SearchStage::Done(rejected(diag, "yank_confidence_reject", timing));
        }
        // a pass stands only with no look-alike place; else the extension weighs each look-alike's own fit and prior from
        // the single scans on (`extended_icp`, step 0), where their fits are charged to the verification estimate
        let look_alike_seeds = self.look_alike_seeds(&mut diag, &mut look_alikes, &mut error_estimate_sums);
        // inside the uncertainty range the extension decides (`PendingExtension::extend`, the verification stage)
        if ratio < high || !look_alike_seeds.is_empty() {
            diag.promise = ratio;
            return SearchStage::Extend(Box::new(PendingExtension {
                search: self,
                diag,
                timing,
                icp,
                ratio,
                look_alike_seeds,
                base,
                odds: evidence - single_required,
                fast_s: 0.0,
            }));
        }

        diag.outcome = "accepted";
        SearchStage::Done(ClosureSearchResult {
            diag,
            accepted: Some((rotation_offset, translation_offset, score, noise)),
            timing,
        })
    }
}
