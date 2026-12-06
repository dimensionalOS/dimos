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

//! `GscPgo`'s state kept between scans (keyframes, closures, running jobs, newest solve), and its read-only accessors.

use std::sync::Arc;

use crate::candidates::landmark_proposal::{LandmarkSightingRecord, LandmarkVisits};
use crate::candidates::proposal::ClosureProposal;
use crate::config::Config;
use crate::diagnostics::{ClosureCandidateDiag, ClosureEdgeEvent, ClosureLatency};
use crate::extension::PendingExtension;
use crate::mat3::{Mat3, Vec3};
use crate::pointcloud::PointCloud;
use crate::schedule::OvershootTally;
use crate::solve::dispatch::Solving;
use crate::store::KeyFrames;

#[derive(Default)]
pub struct GscPgo {
    pub(crate) config: Config,
    pub(crate) key_poses: KeyFrames,
    pub(crate) committed_closures: crate::store::Closures,
    /// The newest accepted search's fit confidence and yank, for the closure `commit_closure` commits next.
    pub(crate) committed_stats: Option<(f64, f64)>,
    /// ln of each odometry variance's ratio to the reported one (0 = reported), set from kept closures after each solve.
    pub(crate) learned_odometry_error_estimate_ln: [f64; 4],
    /// Each `learned_odometry_error_estimate_ln`'s posterior standard deviation once the residuals have measured it (the prior's before).
    pub(crate) learned_odometry_error_estimate_ln_sd: [Option<f64>; 4],
    /// A solve is due only to measure the learned estimate's evidence (at `finish`).
    pub(crate) evidence_solve_due: bool,
    /// Next solve also measures the learned estimate's evidence: on a longer kept loop than ever (`learned_evidence_gap`), and at `finish`.
    pub(crate) learned_evidence_requested: bool,
    pub(crate) learned_evidence_gap: usize,
    pub(crate) learned_evidence_measured: bool,
    /// A closure was committed since the last `update`.
    pub(crate) new_closure: bool,
    /// Committed closures a solve has been started for.
    pub(crate) closures_dispatched: usize,
    /// World-frame position fixes (`add_coordinate_factor`): time, frame id, body sensor offset, position, covariance; dispatched; alignments.
    pub(crate) world_positions: Vec<(f64, u32, Vec3, Vec3, Mat3)>,
    pub(crate) world_positions_dispatched: usize,
    pub(crate) world_alignment: Vec<(u32, f64, Vec3)>,
    /// Landmark sightings (`add_landmark_factor`), how many were dispatched, and the newest solve's landmarks (id, map rotation, position).
    pub(crate) landmark_sightings: Vec<LandmarkSightingRecord>,
    pub(crate) landmark_sightings_dispatched: usize,
    /// The fixes' and sightings' indices the newest solve left out as newer than every scan (`note_waiting_measurements`).
    pub(crate) world_positions_waiting: Vec<usize>,
    pub(crate) landmark_sightings_waiting: Vec<usize>,
    /// Each superseding sighting id's index in `landmark_sightings`; the bool below: one was replaced since the newest solve.
    pub(crate) landmark_sighting_index: std::collections::HashMap<u64, usize>,
    pub(crate) landmark_sighting_replaced: bool,
    pub(crate) landmarks: Vec<(u64, Mat3, Vec3)>,
    /// Landmark ids left out of solves as their own sightings disagree (`consistent_sightings`), each logged once.
    pub(crate) inconsistent_landmark_ids: std::collections::BTreeSet<u64>,
    /// The newest adopted solve's landmark sightings: how many were in it, and how many GNC kept.
    pub(crate) sightings_solved: (usize, usize),
    /// `inputs_only`: how many sightings were placed on their nearest keyframes, and each landmark's visits (`LandmarkVisits`).
    pub(crate) sightings_placed: usize,
    pub(crate) landmark_visits: std::collections::BTreeMap<u64, LandmarkVisits>,
    /// Per keyframe, its scan's raw odometry pose (time, rotation, translation) then every later scan's until the next keyframe.
    pub(crate) scan_odometry: Vec<Vec<(f64, Mat3, Vec3)>>,
    /// The same for the scans before the first keyframe, so a sighting then reaches keyframe 0 through them.
    pub(crate) scan_odometry_before_first: Vec<(f64, Mat3, Vec3)>,
    /// `planar_pose_graph`: per keyframe, the tilt (body -> level frame) dropped from its odometry; empty when off.
    pub(crate) keyframe_tilts: Vec<Mat3>,
    pub(crate) solving: Option<Solving>,
    pub(crate) graph_error: f64,
    /// Per finished solve: dispatched keyframes, newest keyframe time, seconds on its thread.
    pub(crate) solve_records: Vec<(usize, f64, f64)>,
    /// The merge (`schedule::adoption`): job out, solve waiting, worker, and whether it runs inline (end of data).
    pub(crate) merge_job:
        Option<crate::schedule::adoption::AdoptionJob<crate::schedule::adoption::Merged>>,
    pub(crate) merge_waiting: Option<crate::solve::adoption::FinishedSolve>,
    pub(crate) merge_pool: Option<crate::schedule::closure_search::SearchPool>,
    pub(crate) adoption_inline: bool,
    /// Heat (m): published-pose jumps let through, decayed per scan since `heat_scan`, plus the solve it holds (`schedule::heat`).
    pub(crate) heat: f64,
    pub(crate) heat_scan: usize,
    pub(crate) heat_held: Option<crate::solve::adoption::FinishedSolve>,
    pub(crate) heat_holds: usize,
    /// A merge landed (keyframes moved) since the last `update`.
    pub(crate) adopted_since_update: bool,
    /// Newest `solve_speed_window_poses` + 1 distinct odometry poses (time, odometry-frame position), for `recent_speed`.
    pub(crate) recent_motion: std::collections::VecDeque<(f64, Vec3)>,
    /// Solves that overshot their estimate, and the newest scan's recorded time.
    pub(crate) solve_overshoots: usize,
    /// The newest adopted solve's GNC rounds (0 before any), the next solve estimate's rounds input.
    pub(crate) last_gnc_rounds: usize,
    /// The newest scan's data time, keyframe or not.
    pub(crate) scan_time: f64,
    /// Newest advancing scan time and count of scans whose stamp advanced (LET holds count these; repeated stamps span no time).
    pub(crate) newest_advancing_time: Option<f64>,
    pub(crate) advancing_scans: usize,
    pub(crate) first_advancing_time: Option<f64>,
    /// Each landed job's kind and measured / estimated scans, for `runtime_profile`; never read by a decision.
    pub(crate) job_ratios: Vec<(&'static str, f64)>,
    /// Each landed job's timing record (`TimingRecord`), in landing order: what a timing refit reads (debug_log "timing").
    pub(crate) timing_records: Vec<crate::schedule::TimingRecord>,
    /// Per LET kind, its jobs and overshoots (over the run and since the last warning), and the data time of that warning.
    pub(crate) overshoot_tally: std::collections::BTreeMap<&'static str, OvershootTally>,
    /// Every overshoot, where it happened and what it was sized by (`OvershootRecord`; a report only).
    pub(crate) overshoot_records: Vec<crate::schedule::OvershootRecord>,
    pub(crate) last_overshoot_warning: Option<f64>,
    /// Dispatched, unlanded closure searches in order, the next order number, advancing-scan times since the oldest's dispatch, the pool.
    pub(crate) closure_searches:
        std::collections::VecDeque<crate::schedule::closure_search::SearchJob>,
    pub(crate) search_order: u64,
    pub(crate) search_scan_times: std::collections::VecDeque<f64>,
    pub(crate) search_scan_base: usize,
    pub(crate) search_pool: Option<crate::schedule::closure_search::SearchPool>,
    /// Two-stage search: candidates awaiting fast match (with arrival numbers), matches awaiting verification, its pool, drop/overshoot counts.
    pub(crate) sc_buffer: Vec<(ClosureProposal, u64)>,
    pub(crate) sc_arrivals: u64,
    pub(crate) verification_buffer: Vec<(Box<PendingExtension>, u64)>,
    pub(crate) verification_pool: Option<crate::schedule::closure_search::SearchPool>,
    pub(crate) sc_dropped: usize,
    pub(crate) verification_dropped: usize,
    pub(crate) verification_overshoots: usize,
    /// Commonality's rolling buffer (`closure_commonality`).
    pub(crate) commonality: crate::commonality::Commonality,
    /// Zipping (`solve_zip`): the running zip solve, the closures already handed to one, what zipping did, and how many
    /// closures the newest adopted full solve judged.
    pub(crate) zipping: Option<crate::solve::zip::Zipping>,
    pub(crate) zip_through: usize,
    pub(crate) zip_stats: crate::solve::zip::ZipStats,
    pub(crate) adopted_closures: usize,
    /// Keyframes the newest adopted full solve covered: the fast path frees only the ones after it.
    pub(crate) full_solved_keyframes: usize,
    pub(crate) closure_search_overshoots: usize,
    pub(crate) closure_search_wait_s: f64,
    /// Scans offered to `add_key_pose`.
    pub(crate) scans_seen: usize,
    /// The running lidar range estimate (`odometry_error_estimate_from_lidar_range`).
    pub(crate) lidar_range: crate::odometry_error_estimate::lidar_range::LidarRange,
    pub(crate) pressure: Option<(usize, crate::loop_overlap::LoopOverlap)>,
    /// Bumped on each keyframe or adopted solve; pressure recomputes only when it differs from `pressure_version`.
    pub(crate) graph_version: u64,
    /// Solves adopted so far (the solve log's `adopted` / `seed_adopted`, which tell an offline re-solve its seed).
    pub(crate) adopted_solves: usize,
    pub(crate) pressure_version: Option<u64>,
    /// The pressure job running or held (`schedule::pressure`).
    pub(crate) pressure_job: Option<crate::schedule::pressure::PressureJob>,
    /// Seconds the scan thread blocked joining finished-or-waited-for solves (a lockstep replay's wait, not work).
    pub(crate) solve_join_wait_s: f64,
    pub(crate) pressure_requested: bool,
    pub(crate) pressure_pool: Option<crate::schedule::closure_search::SearchPool>,
    pub(crate) pressure_calls: Vec<(usize, usize, f64)>,
    pub(crate) pressure_overshoots: usize,
    pub(crate) pressure_late: bool,
    pub(crate) wait_for_due_jobs: bool,
    /// Sum and count of the keyframes' scan reaches (`scan_reach_share` planar range), the sensor range loop_overlap uses.
    pub(crate) keyframe_reach: (f64, usize),
    /// `drop_reseen_points`: the previous scan's points (odometry frame) and their f32 rounding.
    pub(crate) reseen_previous: Vec<crate::keyframes::ReseenPoint>,
    /// `auto_aggregate_cloud_size`: the scans since the last keyframe, in the odometry frame, voxelized.
    pub(crate) gathered: PointCloud,
    /// The corners of each scan's box since the last keyframe, in the odometry frame (the next keyframe's `scan_box`).
    pub(crate) scan_box_corners: Vec<Vec3>,
    /// The newest applied solve's tip keyframe and every solved keyframe's position covariance relative to it.
    pub(crate) solved_relative_covariance: Option<(usize, Arc<Vec<Mat3>>)>,
    /// The reduced pose graph (`graph_simplify`).
    pub(crate) simplify: crate::solve::graph_simplify::GraphSimplify,
    /// `closure_candidates = internal`: the in-process scan context index each keyframe joins (None: candidates come in).
    pub(crate) scan_context_index: Option<dimos_scan_context::index::ScanContextIndex>,
    /// `closure_candidates = external`: candidates received whose query is not yet complete or not yet proposed from.
    pub(crate) closure_candidate_inbox: Vec<crate::closure_candidate::ClosureCandidate>,
    /// Incomplete queries a newer one superseded (their missing candidates were lost).
    pub(crate) closure_candidates_superseded: usize,
    /// The newest keyframe's cloud as it arrived (body frame, before the store's voxelizing): what a place-recognition source indexes.
    pub(crate) newest_keyframe_cloud: Option<Arc<PointCloud>>,
    pub(crate) rotation_offset: Mat3,
    pub(crate) translation_offset: Vec3,
    pub(crate) timing: TimingStats,
    pub(crate) closure_diagnostics: Vec<ClosureCandidateDiag>,
    pub(crate) closure_edge_events: Vec<ClosureEdgeEvent>,
    /// The newest proposal waiting for the search thread (`offer_proposal`).
    pub(crate) waiting_proposal: Option<ClosureProposal>,
    /// The ICP cache every closure search's cloud computations go through (`set_icp_cache`), if any.
    pub(crate) icp_cache: Option<Arc<dyn crate::closure_check::alignment_memo::AlignmentCache>>,
    /// Each keyframe's voxelized scan and range image, built once and shared by every closure search.
    pub(crate) keyframe_clouds: Arc<crate::closure_check::clouds::KeyframeClouds>,
    /// Called when a background solve finishes, and in fast mode a closure-search job or zip (`notify_when_solved`).
    pub(crate) solved: Option<Arc<dyn Fn() + Send + Sync>>,
    /// Relocalization against a prior map (`load_premap`), if one is loaded.
    pub(crate) relocalization: Option<crate::relocalization::Relocalization>,
    /// Per committed closure, when it was committed and judged by an adopted GNC solve.
    pub(crate) closure_latency: Vec<ClosureLatency>,
}

/// Cumulative per-stage wall time (`GscPgo::stage_seconds`), purely observational (never read back into the pipeline).
#[derive(Default)]
pub(crate) struct TimingStats {
    pub(crate) scan_context_s: f64,
    pub(crate) submap_s: f64,
    pub(crate) icp_s: f64,
    pub(crate) extended_icp_s: f64,
    pub(crate) solve_s: f64,
    /// `add_key_pose` without the pressure check (drop-reseen, aggregation, voxelizing, keyframe, descriptor).
    pub(crate) scan_s: f64,
    /// The loop-overlap pressure checks (`pressure_check_frequency`).
    pub(crate) pressure_s: f64,
    /// `propose_closure` and `begin_closure_search`, the scan-context lookup (`scan_context_s`) included.
    pub(crate) propose_s: f64,
    /// `ClosureSearch::run` (its ICP, gates and extension), debug dumps left out.
    pub(crate) search_s: f64,
}

impl GscPgo {
    /// Whether a scan moved the keyframes (a merge) since the last `update`.
    pub fn adopted_since_update(&self) -> bool {
        self.adopted_since_update
    }
    /// The newest loop-overlap pressure and the scan count it was computed at (see `pressure_check_frequency`).
    pub fn pressure(&self) -> Option<(usize, crate::loop_overlap::LoopOverlap)> {
        self.pressure
    }
    pub fn key_poses(&self) -> &KeyFrames {
        &self.key_poses
    }
    pub fn rotation_offset(&self) -> Mat3 {
        self.rotation_offset
    }
    pub fn translation_offset(&self) -> Vec3 {
        self.translation_offset
    }
    /// The pressure a look-alike count reads now: the newest unresolved-loop probability (0 before any).
    pub fn look_alike_pressure(&self) -> f64 {
        self.pressure
            .map_or(0.0, |(_, overlap)| overlap.unresolved_loop_probability)
    }
    /// The newest keyframe's cloud as it arrived (body frame), for `keyframe_cloud` and offline candidate runs.
    pub fn newest_keyframe_cloud(&self) -> Option<&Arc<PointCloud>> {
        self.newest_keyframe_cloud.as_ref()
    }
    /// Incomplete closure-candidate queries dropped once a newer query came in.
    pub fn closure_candidates_superseded(&self) -> usize {
        self.closure_candidates_superseded
    }
    /// Whether a closure was committed since the last `update`.
    pub fn has_closure(&self) -> bool {
        self.new_closure
    }
}
