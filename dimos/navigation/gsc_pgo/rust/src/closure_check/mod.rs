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

//! Stage 3, checking one candidate: a `ClosureSearch` snapshot runs off the scan thread (`fast_match`: degeneracy, ICP,
//! uninformative and evidence gates, then the yank gate), and its result is applied back (`finish_closure_search`).

use std::sync::Arc;

use crate::candidates::landmark_proposal::PlacedSighting;
use crate::candidates::proposal::ClosureProposal;
use crate::candidates::similarity_discovery;
use crate::closure_check::connection_fit::IcpResult;
use crate::config::Config;
use crate::diagnostics::ClosureCandidateDiag;
use crate::extension::PendingExtension;
use crate::keyframes::{planar, KeyPoseWithCloud};
use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{transform_cloud, KdTree, NearestIndex};
use crate::solve::edges::closure_edges;
use crate::solve::{Edge, Noise};
use crate::state::{GscPgo, TimingStats};
use crate::store::KeyFrames;

pub mod alignment_memo;
pub mod clouds;
pub mod connection_fit;
pub mod fast_match;
pub mod neighbour_fit;

/// The ICP half of a closure search, on its own keyframe copy so it runs off the scan thread (`begin_closure_search` -> `finish_closure_search`).
pub struct ClosureSearch {
    pub(crate) key_poses: KeyFrames,
    pub(crate) config: Config,
    /// The odometry's mean xy variance per keyframe step at the reported noise (`solve::mean_step_variances`).
    pub(crate) mean_step_xy_variance: f64,
    /// The closures the newest solve kept.
    pub(crate) kept_closures: Vec<Edge>,
    pub(crate) diag: ClosureCandidateDiag,
    pub(crate) target_idx: usize,
    pub(crate) init_rotation: Mat3,
    pub(crate) init_translation: Vec3,
    pub(crate) scan_context_config: similarity_discovery::Config,
    pub(crate) ranked: Vec<(f32, usize)>,
    /// Every closure the solve has judged: its yank_stdevs when committed, and whether the solve kept it.
    pub(crate) judged_yanks: Vec<(f64, bool)>,
    /// Snapshots the search's setup (`prepare`) reads: committed closures, keyframe reach, odometry error estimate, solved relative covariances.
    pub(crate) closures: crate::store::Closures,
    pub(crate) keyframe_reach: (f64, usize),
    pub(crate) error_estimate: [f64; 4],
    pub(crate) solved_relative_covariance: Option<(usize, Arc<Vec<Mat3>>)>,
    /// The ICP cache the search's cloud computations go through (`icp_cache`), if any.
    pub(crate) icp_cache: Option<Arc<dyn crate::closure_check::alignment_memo::AlignmentCache>>,
    /// Each keyframe's voxelized scan and range image, built once and shared by every closure search.
    pub(crate) keyframe_clouds: Arc<crate::closure_check::clouds::KeyframeClouds>,
    /// Seconds spent writing debug dumps (`closure_icp_dump_dir`), taken out of the stage timings.
    pub(crate) debug_io_s: SharedF64,
    /// The source scan's and target submap's squared surface thicknesses, summed (m²; `inlier_squared_distance`), measured
    /// once at the fast match; NaN before.
    pub(crate) surface_variance: SharedF64,
    /// Every debug dump's seconds in this search (`closure_icp_dump_dir`), left out of `TimingStats::search_s`.
    pub(crate) dump_s: Arc<std::sync::Mutex<f64>>,
    /// Diagnostics (`connection_fit::fit_structure_on`): each fit's structure, by memo tag ("icpr" single, "xi<j>" round).
    pub(crate) fit_structures:
        Arc<std::sync::Mutex<Vec<(String, crate::closure_check::connection_fit::FitStructure)>>>,
    /// The keyframes' mean scan reach (m), which spaces an extension's separate source clouds.
    pub(crate) mean_reach: f64,
    /// Where the search reports each extension round's start and end.
    pub(crate) progress: Option<Arc<crate::schedule::closure_search::SearchProgress>>,
    /// A landmark-seeded search (`inputs_only`): the covariance (m², map frame) of the seed the two sightings imply, which the yank
    /// is then measured from instead of the current graph.
    pub(crate) landmark_seed_covariance: Option<Mat3>,
}

/// An f64 a search's threads share (its bits in an atomic), so the look-alike fits of a round can run in parallel.
pub(crate) struct SharedF64(std::sync::atomic::AtomicU64);

impl SharedF64 {
    pub(crate) fn new(value: f64) -> SharedF64 {
        SharedF64(std::sync::atomic::AtomicU64::new(value.to_bits()))
    }
    pub(crate) fn get(&self) -> f64 {
        f64::from_bits(self.0.load(std::sync::atomic::Ordering::Relaxed))
    }
    pub(crate) fn set(&self, value: f64) {
        self.0
            .store(value.to_bits(), std::sync::atomic::Ordering::Relaxed);
    }
    pub(crate) fn take(&self) -> f64 {
        f64::from_bits(
            self.0
                .swap(0.0f64.to_bits(), std::sync::atomic::Ordering::Relaxed),
        )
    }
    pub(crate) fn add(&self, value: f64) {
        let _ = self.0.fetch_update(
            std::sync::atomic::Ordering::Relaxed,
            std::sync::atomic::Ordering::Relaxed,
            |bits| Some((f64::from_bits(bits) + value).to_bits()),
        );
    }
}

/// What a `ClosureSearch` found: diagnostics, the accepted closure (relative rotation, translation, fitness, noise), stage timings.
pub struct ClosureSearchResult {
    pub(crate) diag: ClosureCandidateDiag,
    pub(crate) accepted: Option<(Mat3, Vec3, f64, Noise)>,
    /// A yank-rejected loop's measurement for commonality (`closure_commonality`).
    pub(crate) rejected_measurement: Option<(Mat3, Vec3, f64, Noise)>,
    pub(crate) timing: TimingStats,
}

impl ClosureSearchResult {
    /// The cost fields of its diagnostics, from its timing (seconds, NaN where a step did not run).
    pub(crate) fn finalize_costs(&mut self) {
        let (t, diag) = (&self.timing, &mut self.diag);
        let ran = |seconds: f64, ran: bool| if ran { seconds } else { f64::NAN };
        diag.cost_submap_s = t.submap_s;
        diag.cost_icp_s = ran(t.icp_s, !diag.icp_fitness.is_nan());
        diag.cost_extension_s = ran(t.extended_icp_s, !diag.cost_extension_rounds_s.is_empty());
        diag.cost_search_s = t.search_s;
        diag.cost_gates_s = t.search_s - t.submap_s - t.icp_s - t.extended_icp_s;
    }
    /// A match the verification buffer dropped (`verification_buffer_slots`): a rejection.
    pub(crate) fn dropped(pending: PendingExtension) -> ClosureSearchResult {
        let mut result = rejected(pending.diag, "verification_dropped", pending.timing);
        result.timing.search_s = pending.fast_s;
        result.finalize_costs();
        result
    }
}

/// Where a search stands after its fast match: decided, or inside the uncertainty range and handed to the extension.
#[allow(clippy::large_enum_variant)]
pub enum SearchStage {
    Done(ClosureSearchResult),
    Extend(Box<PendingExtension>),
}

/// A search that ended at the gate `outcome`.
pub(crate) fn rejected(
    mut diag: ClosureCandidateDiag,
    outcome: &'static str,
    timing: TimingStats,
) -> ClosureSearchResult {
    diag.outcome = outcome;
    ClosureSearchResult {
        diag,
        accepted: None,
        rejected_measurement: None,
        timing,
    }
}

impl ClosureSearch {
    /// Fast match (`schedule::closure_search`): up to the extension; a clear pass/fail is decided here, else `SearchStage::Extend`.
    pub(crate) fn run_stage(mut self) -> SearchStage {
        let (started, dumps) = (std::time::Instant::now(), self.dump_s.clone());
        let structures = self.fit_structures.clone();
        self.prepare();
        let stage = self.search_stage();
        let seconds = started.elapsed().as_secs_f64() - *dumps.lock().expect("dump seconds");
        let taken = std::mem::take(&mut *structures.lock().expect("fit structures"));
        match stage {
            SearchStage::Done(mut result) => {
                result.timing.search_s = seconds;
                result.finalize_costs();
                result.diag.fit_structures.extend(taken);
                SearchStage::Done(result)
            }
            SearchStage::Extend(mut pending) => {
                pending.fast_s = seconds;
                pending.diag.fit_structures.extend(taken);
                SearchStage::Extend(pending)
            }
        }
    }
    /// Search setup from its snapshots on its own thread: kept closures, judged yanks, mean step variance, target overlap and covariance.
    /// `prepare`, for a diagnostic fit outside the search's stages.
    pub(crate) fn prepare_for_diagnostics(&mut self) {
        self.prepare();
    }
    fn prepare(&mut self) {
        self.mean_step_xy_variance =
            crate::solve::mean_step_variances(&self.key_poses, &self.config)[0];
        // kept, or not judged yet
        self.kept_closures = closure_edges(
            self.closures
                .iter()
                .filter(|l| l.gnc_weight.is_nan() || l.gnc_weight > 0.5),
        );
        self.judged_yanks = (0..self.closures.len())
            .map(|i| (self.closures.fixed(i).yank_stdevs, self.closures.weight(i)))
            .filter(|(z, weight)| !weight.is_nan() && z.is_finite())
            .map(|(z, weight)| (z, weight > 0.5))
            .collect();
        let (source_id, target_idx) = (self.diag.source_id, self.target_idx);
        let inputs = crate::loop_overlap::OverlapInputs {
            key_poses: &self.key_poses,
            config: &self.config,
            keyframe_reach: self.keyframe_reach,
            error_estimate: self.error_estimate,
            solved_relative_covariance: self
                .solved_relative_covariance
                .as_ref()
                .map(|(tip, covariance)| (*tip, covariance.as_slice())),
        };
        let model = inputs.overlap_model(source_id);
        let diag = &mut self.diag;
        diag.target_overlap = model
            .as_ref()
            .map_or(0.0, |model| model.overlap(target_idx).0);
        // the covariance of the source's offset from this target along the odometry chain alone, at the odometry error
        // estimate in use: the solved graph already trusts closures no later closure has confirmed, so a first wrong one
        // would veto the right ones after it (huge_l1: a wrong 77 m closure kept, the real 59 m start closure then at 250 sd)
        let odometry_only = crate::loop_overlap::OverlapInputs {
            solved_relative_covariance: None,
            ..inputs
        };
        if let Some(model) = odometry_only.overlap_model(source_id) {
            diag.innovation_covariance = model.relative(target_idx);
        }
    }
    /// The graph's covariance of the source's offset from each keyframe in `places` (`OverlapModel::relative`, as
    /// `prepare` takes the target's); NaN without a model.
    pub(crate) fn graph_relative_covariances(&self, places: &[usize]) -> Vec<Mat3> {
        let inputs = crate::loop_overlap::OverlapInputs {
            key_poses: &self.key_poses,
            config: &self.config,
            keyframe_reach: self.keyframe_reach,
            error_estimate: self.error_estimate,
            solved_relative_covariance: self
                .solved_relative_covariance
                .as_ref()
                .map(|(tip, covariance)| (*tip, covariance.as_slice())),
        };
        let model = inputs.overlap_model(self.diag.source_id);
        places
            .iter()
            .map(|&k| {
                model
                    .as_ref()
                    .map_or([[f64::NAN; 3]; 3], |model| model.relative(k))
            })
            .collect()
    }
    /// A cloud alignment through the ICP cache, stored relative to the target (`relative_icp`).
    pub(crate) fn memo_alignment(
        &self,
        key_suffix: &str,
        tag: &str,
        at: usize,
        compute: &mut dyn FnMut() -> Vec<f64>,
    ) -> Vec<f64> {
        self.memo_alignment_onto(self.target_idx, key_suffix, tag, at, compute)
    }
    /// `memo_alignment` of an alignment onto keyframe `target_idx` (the target or a look-alike place).
    pub(crate) fn memo_alignment_onto(
        &self,
        target_idx: usize,
        key_suffix: &str,
        tag: &str,
        at: usize,
        compute: &mut dyn FnMut() -> Vec<f64>,
    ) -> Vec<f64> {
        let cur_idx = self.diag.source_id;
        let Some(cache) = &self.icp_cache else {
            return compute();
        };
        let (source_pose, target_pose) = (
            (
                &self.key_poses.rotation(cur_idx),
                &self.key_poses.position(cur_idx),
            ),
            (
                &self.key_poses.rotation(target_idx),
                &self.key_poses.position(target_idx),
            ),
        );
        let mut computed = None;
        let stored = cache.get_or(
            format!("{cur_idx}:{target_idx}:{tag}{key_suffix}"),
            &mut || {
                let value = compute();
                let mut relative = value.clone();
                crate::closure_check::alignment_memo::relative_icp(
                    &mut relative[at..],
                    source_pose,
                    target_pose,
                    true,
                );
                computed = Some(value);
                relative
            },
        );
        computed.unwrap_or_else(|| {
            let mut value = stored;
            crate::closure_check::alignment_memo::relative_icp(
                &mut value[at..],
                source_pose,
                target_pose,
                false,
            );
            value
        })
    }
    /// The closure measurement's noise (`Edge` order), LIO-SAM's: its fit's inliers' mean squared distance
    /// (`IcpResult::inlier_mean_square`, PCL's fitness score) as the variance of all 6 dims, m² on translation and the same
    /// number as rad² on rotation; None for a fit without a covariance (under 7 independent residuals: no measurement).
    pub(crate) fn measured_noise(
        &self,
        icp: &crate::closure_check::connection_fit::IcpResult,
    ) -> Option<Noise> {
        icp.information?;
        Noise::isotropic(icp.inlier_mean_square())
    }
    /// The fit's own covariance (`Edge` order) from its information (`IcpResult::information`,
    /// `alignment_memo::closure_information`) plus its clouds' grid floor (`connection_fit::quantization_floor`): which
    /// directions the fit constrains, for the degeneracy gate (`degenerate`).
    pub(crate) fn fit_noise(
        &self,
        icp: &crate::closure_check::connection_fit::IcpResult,
    ) -> Option<Noise> {
        let target = (
            self.key_poses.rotation(self.target_idx),
            self.key_poses.position(self.target_idx),
        );
        let measurement = self.measured(&icp.rotation, &icp.translation);
        let information = crate::closure_check::alignment_memo::closure_information(
            &icp.information?,
            (&target.0, &target.1),
            (&measurement.0, &measurement.1),
        );
        let floor = crate::closure_check::connection_fit::quantization_floor(
            self.single_fit_target_grid(),
            self.config.submap_resolution,
            self.mean_reach,
        );
        crate::closure_check::connection_fit::closure_noise(&information, &floor)
    }
    /// Whether a closure of this noise is degenerate: along its least-constrained translation direction its sd exceeds
    /// `closure_search_radius`, so the fit places the scan no better than the area searched (a plane or corridor it
    /// slides along). Its weakest sd goes in the diagnostics.
    pub(crate) fn degenerate(&self, noise: &Noise, diag: &mut ClosureCandidateDiag) -> bool {
        diag.weakest_translation_sd_m =
            crate::closure_check::connection_fit::weakest_translation_sd(noise);
        !(diag.weakest_translation_sd_m <= self.config.closure_search_radius)
    }
    /// The variance (m²) of each axis of the gap a correct fit against a target on `target_grid` leaves between a source
    /// point and its nearest target point: at most σ² = the grids' floor ((target_grid² + submap_resolution²) / 12,
    /// `quantization_floor`) + both clouds' surface thickness² (`surface_variance`).
    pub(crate) fn point_variance(&self, target_grid: f64) -> f64 {
        let floor = crate::closure_check::connection_fit::quantization_floor(
            target_grid,
            self.config.submap_resolution,
            0.0,
        )[3];
        floor + self.surface_variance.get()
    }
    /// The squared gap (m²) a correct fit against a target on `target_grid` leaves between a source point and its nearest
    /// target point with probability `closure_gnc_inlier_probability`: the inlier gate (refinement pairing, overlap, the
    /// fit's independent cells, the likelihood's seen-through test). The 3-D gap² is σ² χ²₃ (`point_variance`), so it stays
    /// under σ² χ²₃⁻¹(p) with at least that probability.
    pub(crate) fn inlier_squared_distance(&self, target_grid: f64) -> f64 {
        crate::solve::landmarks::chi2_inverse(self.config.closure_gnc_inlier_probability, 3)
            * self.point_variance(target_grid)
    }
    /// The fitness gate for a fit against a target on `target_grid` (`connection_fit::FitnessGate`), at
    /// `closure_gnc_inlier_probability`.
    pub(crate) fn fitness_gate(
        &self,
        target_grid: f64,
    ) -> crate::closure_check::connection_fit::FitnessGate {
        crate::closure_check::connection_fit::FitnessGate {
            variance: self.point_variance(target_grid),
            probability: self.config.closure_gnc_inlier_probability,
        }
    }
    /// The single fit's target grid (m): the target stack is on the submap grid, then thinned to the ICP target grid.
    pub(crate) fn single_fit_target_grid(&self) -> f64 {
        self.config
            .closure_icp_target_resolution_m
            .max(self.config.submap_resolution)
    }
    /// The finest a fit against a target on `target_grid` resolves (m): the grid floor's translation sd per axis
    /// (`quantization_floor`; the source is on the submap grid).
    pub(crate) fn grid_resolution(&self, target_grid: f64) -> f64 {
        crate::closure_check::connection_fit::quantization_floor(
            target_grid,
            self.config.submap_resolution,
            0.0,
        )[3]
        .sqrt()
    }
    /// How far the single fit pairs a source point (m): as far as its seed can be off. The seed sits at the target's
    /// position (a same place is within `closure_search_radius` of it) turned by the scan-context yaw (off by up to a
    /// sector, which moves a point at the mean scan reach R by its chord 2 R sin(min(π / sectors, π / 2))).
    pub(crate) fn seed_correspondence_distance(&self) -> f64 {
        self.config.closure_search_radius + 2.0 * self.mean_reach * self.seed_half_sector().sin()
    }
    /// Half the yaw a scan-context seed can be off by: half a sector, at most a quarter turn.
    fn seed_half_sector(&self) -> f64 {
        (std::f64::consts::PI / self.scan_context_config.n_sectors as f64)
            .min(std::f64::consts::FRAC_PI_2)
    }
    /// Where an extension round's refinement can land from the shared seed, the extension's different-place alternative
    /// (`extension::AgreementSupport::landing`): it pairs only within the inlier distance `inliers.sqrt()`, so it moves no
    /// point further than that from the seed's placement.
    pub(crate) fn agreement_support(&self, inliers: f64) -> crate::extension::AgreementSupport {
        crate::extension::AgreementSupport::landing(
            inliers.sqrt(),
            self.mean_reach,
            self.config.planar_pose_graph,
        )
    }
    /// A yank-gate rejection; with `closure_commonality` on it keeps its single fit's measurement, so commonality can
    /// still send it to GNC.
    pub(crate) fn yank_rejected(
        &self,
        diag: ClosureCandidateDiag,
        timing: TimingStats,
        icp: &IcpResult,
    ) -> ClosureSearchResult {
        let mut result = rejected(diag, "yank_confidence_reject", timing);
        if self.config.closure_commonality {
            let (rotation, translation) = self.measured(&icp.rotation, &icp.translation);
            result.rejected_measurement = self
                .measured_noise(icp)
                .map(|noise| (rotation, translation, icp.inlier_mean_square(), noise));
        }
        result
    }
    /// The closure measurement an alignment gives: the source keyframe moved by it, in the target's frame.
    pub(crate) fn measured(&self, rotation: &Mat3, translation: &Vec3) -> (Mat3, Vec3) {
        self.measured_onto(self.target_idx, rotation, translation)
    }
    /// `measured` in keyframe `target_idx`'s frame (the target or a look-alike place).
    pub(crate) fn measured_onto(
        &self,
        target_idx: usize,
        rotation: &Mat3,
        translation: &Vec3,
    ) -> (Mat3, Vec3) {
        let (source, target) = (
            &self.key_poses.get(self.diag.source_id),
            &self.key_poses.get(target_idx),
        );
        let closure_rotation_transpose = mat3::transpose(&target.rotation_global);
        let moved = mat3::add(
            &mat3::mat_vec(rotation, &source.translation_global),
            translation,
        );
        let measured = (
            mat3::mat_mul(
                &closure_rotation_transpose,
                &mat3::mat_mul(rotation, &source.rotation_global),
            ),
            mat3::mat_vec(
                &closure_rotation_transpose,
                &mat3::sub(&moved, &target.translation_global),
            ),
        );
        // planar_pose_graph: ICP's z, roll and pitch are projected out of the measurement
        if self.config.planar_pose_graph {
            planar(&measured.0, &measured.1)
        } else {
            measured
        }
    }

    /// `connection_fit::likelihood_ratio` of `source` moved by `icp` against `target`. A wrong placement puts a point
    /// anywhere within the scan's extent of the nearest structure, so the alternative is uniform out to the mean scan reach.
    pub(crate) fn likelihood_ratio(
        &self,
        source: &[[f32; 3]],
        target: &[[f32; 3]],
        tree: &impl NearestIndex,
        icp: &IcpResult,
        target_ids: &[usize],
        inliers: f64,
    ) -> (f64, usize, f64) {
        let moved = transform_cloud(source, &icp.rotation, &icp.translation);
        let samples = self.config.closure_likelihood_width_samples;
        if !self.config.closure_likelihood_visibility {
            let tree_points = KdTree::build(target);
            return connection_fit::likelihood_ratio(
                &moved,
                target,
                &tree_points,
                self.mean_reach,
                inliers,
                samples,
                None,
            );
        }
        let views: Vec<connection_fit::RangeImage> = target_ids
            .iter()
            .filter_map(|&k| {
                let key_pose = &self.key_poses.get(k);
                let cloud = self.keyframe_clouds.get(k, key_pose.body_cloud.as_ref()?);
                Some(connection_fit::RangeImage::at(
                    cloud.bins(),
                    &key_pose.rotation_global,
                    &key_pose.translation_global,
                ))
            })
            .collect();
        connection_fit::likelihood_ratio(
            &moved,
            target,
            tree,
            self.mean_reach,
            inliers,
            samples,
            Some(&views),
        )
    }

    /// The ICP cache key suffix: what besides the pair changes a cloud computation's result.
    pub(crate) fn icp_key_suffix(&self) -> String {
        // ":ne": the stored information counts independent residuals (`fit_information`); ":fp": fixed-point stop,
        // settled cap, radius normals, derived pairing distance and reach-wide likelihood; ":pn": the inlier gate from the
        // point noise at this inlier probability; ":fg": the early stop on the fitness gate (`FitnessGate`) and the stored
        // independent overlapping points; ":cf": coarse-to-fine pairing (`icp_with_early_stop`); older entries miss
        format!(
            ":ne:fp:fg:cf:pn{}{}{}{}",
            self.config.closure_gnc_inlier_probability,
            if self.config.closure_icp_point_to_plane {
                ":pl"
            } else {
                ""
            },
            if self.config.closure_icp_target_resolution_m > 0.0 {
                format!(":t{}", self.config.closure_icp_target_resolution_m)
            } else {
                String::new()
            },
            if self.config.closure_icp_early_stop {
                ":es"
            } else {
                ""
            },
        ) + if self.landmark_seed_covariance.is_some() {
            ":lm"
        } else {
            ""
        }
    }
}

impl GscPgo {
    /// Send every closure search's cloud computations through `cache` (recording, or answering from a recording).
    pub fn set_icp_cache(
        &mut self,
        cache: Arc<dyn crate::closure_check::alignment_memo::AlignmentCache>,
    ) {
        self.icp_cache = Some(cache);
    }

    /// Take the waiting proposal as a `ClosureSearch` (stages 3 and 4) to run on any thread and hand to `finish_closure_search`.
    pub fn begin_closure_search(&mut self) -> Option<ClosureSearch> {
        let started = std::time::Instant::now();
        let mut search = self.begin();
        let seconds = started.elapsed().as_secs_f64();
        self.timing.propose_s += seconds;
        if let Some(search) = &mut search {
            let diag = &mut search.diag;
            diag.cost_begin_s = seconds;
            diag.map_keyframes = search.key_poses.len();
            diag.scan_context_candidates = search.ranked.len();
        }
        search
    }
    fn begin(&mut self) -> Option<ClosureSearch> {
        let ClosureProposal {
            diag,
            target_idx,
            sector_shift,
            ranked,
            landmark_pair,
            ..
        } = self.waiting_proposal.take()?;
        let mut diag = diag;
        diag.pressure = self
            .pressure
            .map_or(0.0, |(_, overlap)| overlap.unresolved_loop_probability);
        diag.learned_odometry_error_estimate = self.learned_odometry_error_estimate();
        diag.odometry_error_estimate_gate = self.odometry_error_estimate();
        let source_position = self.key_poses.position(diag.source_id);
        let target_position = self.key_poses.position(target_idx);
        // ICP seeds the source at the target's position turned by the scan-context yaw (after long drift its own position wouldn't overlap)
        let yaw = if sector_shift != 0 {
            similarity_discovery::yaw_from_shift(sector_shift, self.scan_context_config.n_sectors)
        } else {
            0.0
        };
        let mut init_rotation = mat3::rot_z(yaw);
        let mut init_translation = mat3::sub(
            &target_position,
            &mat3::mat_vec(&init_rotation, &source_position),
        );
        // a landmark seen from both: shift the source so its sighting lands where the target's puts the landmark (rotation kept)
        let mut landmark_seed_covariance = None;
        if let Some(pair) = landmark_pair {
            let (source, target) = (
                self.key_poses.get(diag.source_id),
                self.key_poses.get(target_idx),
            );
            let placed = |key_pose: &KeyPoseWithCloud, sighting: &PlacedSighting| {
                (
                    mat3::add(
                        &mat3::mat_vec(&key_pose.rotation_global, &sighting.position),
                        &key_pose.translation_global,
                    ),
                    mat3::mat_mul(
                        &mat3::mat_mul(&key_pose.rotation_global, &sighting.covariance),
                        &mat3::transpose(&key_pose.rotation_global),
                    ),
                )
            };
            let ((from_target, target_covariance), (from_source, source_covariance)) =
                (placed(&target, &pair.target), placed(&source, &pair.source));
            init_rotation = mat3::identity();
            init_translation = mat3::sub(&from_target, &from_source);
            landmark_seed_covariance = Some(mat3::add_mat(&target_covariance, &source_covariance));
        }
        Some(ClosureSearch {
            key_poses: self.key_poses.clone(),
            config: self.config.clone(),
            // set where the search starts (`prepare`), from the snapshots
            mean_step_xy_variance: f64::NAN,
            kept_closures: Vec::new(),
            closures: self.committed_closures.clone(),
            keyframe_reach: self.keyframe_reach,
            error_estimate: self.odometry_error_estimate(),
            solved_relative_covariance: self.solved_relative_covariance.clone(),
            diag,
            target_idx,
            init_rotation,
            init_translation,
            scan_context_config: self.scan_context_config,
            ranked,
            judged_yanks: Vec::new(),
            icp_cache: self.icp_cache.clone(),
            keyframe_clouds: self.keyframe_clouds.clone(),
            debug_io_s: SharedF64::new(0.0),
            surface_variance: SharedF64::new(f64::NAN),
            dump_s: Arc::new(std::sync::Mutex::new(0.0)),
            fit_structures: Arc::new(std::sync::Mutex::new(Vec::new())),
            progress: None,
            mean_reach: self.mean_reach(),
            landmark_seed_covariance,
        })
    }

    /// Apply a `ClosureSearch`'s result: record its diagnostics and commit the closure it accepted.
    pub fn finish_closure_search(&mut self, result: ClosureSearchResult) {
        let ClosureSearchResult {
            mut diag,
            accepted,
            rejected_measurement,
            timing,
        } = result;
        diag.scan_index_finished = self.scans_seen;
        self.timing.submap_s += timing.submap_s;
        self.timing.icp_s += timing.icp_s;
        self.timing.extended_icp_s += timing.extended_icp_s;
        self.timing.search_s += timing.search_s;
        // the loops commonality now sends to GNC (none off)
        let common = if self.config.closure_commonality {
            self.commonality_admit(&diag, rejected_measurement)
        } else {
            Vec::new()
        };
        let Some((rotation_offset, translation_offset, score, noise)) = accepted else {
            self.record_search(diag);
            for member in common {
                self.commit_common(member);
            }
            return;
        };
        let (source, target) = (diag.source_id, diag.target_id as usize);
        self.record_search(diag);
        self.commit_closure_with_noise(
            source,
            target,
            rotation_offset,
            translation_offset,
            score,
            noise,
        );
        for member in common {
            self.commit_common(member);
        }
    }
}
