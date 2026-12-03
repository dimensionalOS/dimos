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

//! Observational records (never read back into the pipeline): per-search diagnostics, closure latencies, closure-edge
//! lifecycle events and per-stage wall time.

use crate::mat3::{Mat3, Vec3};
use crate::state::GscPgo;
use crate::store::KeyFrames;

/// A committed closure's latency (`GscPgo::closure_latency`): scan and data time committed, and GNC judged.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "native", derive(serde::Serialize))]
pub struct ClosureLatency {
    pub commit: (usize, f64),
    pub gnc: Option<(usize, f64)>,
    pub gnc_kept: Option<bool>,
}

/// Per-search loop-closure diagnostics: each gate's metric and the outcome, so an offline eval sees where/why closures pass.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "native", derive(serde::Serialize))]
pub struct ClosureCandidateDiag {
    /// "accepted", "outranked", "stale", "verification_dropped", or the rejecting gate's name (e.g. "icp_reject", "uninformative").
    pub outcome: &'static str,
    pub source_id: usize,
    pub source_time: f64,
    pub source_xyz: Vec3,
    /// Candidate target keyframe, or -1 if no candidate was found.
    pub target_id: i64,
    pub target_time: f64,
    pub target_xyz: Vec3,
    pub from_scan_context: bool,
    /// Occupied scan-context cells of the source keyframe (the occupancy gate input).
    pub descriptor_occupancy: i32,
    /// Best / second-best scan-context distances and their Lowe ratio (best/second); NaN for a position-fallback candidate.
    pub scan_context_best: f32,
    pub scan_context_second: f32,
    pub lowe_ratio: f32,
    /// Pressure at search start (0 before any); keep_rate = similar-yank judged closures' (kept+1)/(judged+2); look_alike_places 0 = not counted.
    pub pressure: f64,
    /// Odometry error estimate at search start, as ratios to the reported variances (xy, z, yaw, roll/pitch).
    pub learned_odometry_error_estimate: [f64; 4],
    /// The same as the uninformative gate measures the graph with (`GscPgo::odometry_error_estimate`, the stated odometry error estimate).
    pub odometry_error_estimate_gate: [f64; 4],
    /// Source keyframe's offset from where the graph put it, vs the target, world axes (m), and its graph covariance (m²); NaN before ICP.
    pub innovation: Vec3,
    pub innovation_covariance: Mat3,
    /// The closure's translation covariance in world axes (m², `measured_noise`); NaN before ICP.
    pub closure_translation_covariance: Mat3,
    /// Chance the source scan overlaps the target keyframe's (`OverlapModel::overlap`).
    pub target_overlap: f64,
    pub keep_rate: f64,
    pub extension_budget: usize,
    pub look_alike_places: usize,
    /// Global distance between source and candidate keyframe.
    pub candidate_distance: f64,
    /// The single fit's closure sd (m) along its least-constrained translation direction; NaN if not computed.
    pub weakest_translation_sd_m: f64,
    /// The single fit's inlier gate (m, `ClosureSearch::inlier_squared_distance`); NaN if not computed.
    pub inlier_distance_m: f64,
    pub icp_converged: bool,
    /// Single ICP's iterations and stop reason (`IcpStop::name`; "" if ICP did not run).
    pub icp_iterations: u32,
    pub icp_stop: &'static str,
    /// How far ICP moved the source keyframe from the scan-context seed: distance (m) and rotation (deg); NaN if ICP did not run.
    pub icp_init_offset_m: f64,
    pub icp_init_offset_deg: f64,
    /// ICP fitness (`IcpResult::fitness`, inlier mean square / overlap; a record, not a gate); NaN if ICP did not run.
    pub icp_fitness: f64,
    /// Fraction of the source scan that overlaps the target after ICP (see `IcpResult`); NaN if ICP did not run.
    pub icp_overlap: f64,
    /// The fitness gate (`FitnessGate`): the overlapping points' mean squared distance (m²), the bound it must be within
    /// (m²) and the independent overlapping points the bound counts; NaN / 0 if ICP did not run.
    pub icp_inlier_mean_square: f64,
    pub icp_fitness_bound: f64,
    pub icp_independent: usize,
    /// Magnitude of the ICP translation correction, NaN if ICP did not run.
    pub icp_translation_norm: f64,
    /// Translation (m) / rotation (deg) between the ICP relative pose and the current graph's; a large yank flags a bad closure. NaN before ICP.
    pub yank_translation: f64,
    pub yank_rotation_deg: f64,
    /// The same rotation with its direction: world-frame rotation vector (rad) of the measured vs graph relative rotation. NaN before ICP.
    pub yank_rotation_vector: Vec3,
    /// Yank gate (NaN before ICP): yank_stdevs = sqrt(v^T (P + cI)^-1 v); confidence = 1 - exp(-likelihood_ratio); required = 1 - exp(-z²/2k²).
    pub yank_stdevs: f64,
    pub confidence: f64,
    pub required_confidence: f64,
    /// Extended ICP (`closure_extended_icp_max_keyframes`) stats (0 / NaN if not run): keyframes, cloud sizes, inliers, fitness, confidence.
    pub extended_keyframes: usize,
    pub extended_source_points: usize,
    pub extended_target_points: usize,
    pub single_inliers: usize,
    pub extended_inliers: usize,
    pub extended_fitness: f64,
    pub extended_confidence: f64,
    /// The extension's margin (nats), its prior cost and its round (0 = single scans) where the verdict was made. NaN / 0 if none.
    pub decision_margin: f64,
    pub decision_base: f64,
    pub decision_step: usize,
    /// Extension confidence ratio per cloud (its own evidence / its round's bar, yank units), single scan first.
    pub cloud_ratios: Vec<f64>,
    /// The single scan's and every extension cloud's fit evidence summed (nats); the score is this plus agreement over the bar.
    pub extension_evidence: f64,
    /// The look-alike places the extension fit (keyframes), each one's summed fit evidence (nats, same clouds as the
    /// target's), the bar's share from them (`extension::look_alike_evidence`, nats; NaN before a round) and the fits made.
    pub look_alike_keyframes: Vec<usize>,
    pub look_alike_summed_evidence: Vec<f64>,
    pub look_alike_evidence: f64,
    pub look_alike_fits: usize,
    /// Each look-alike's prior cost from the graph (nats, `place_cost` at its own yank), and the look-alikes whose
    /// rounds were skipped as negligible.
    pub look_alike_costs: Vec<f64>,
    pub look_alike_skipped: usize,
    /// The fast match's look-alike count: candidates scored, same-place checks, seconds, and its deterministic estimate
    /// (scans, `look_alike_count_scans_*`).
    pub look_alike_scored: usize,
    pub look_alike_place_checks: usize,
    pub look_alike_count_s: f64,
    pub look_alike_count_estimate_scans: f64,
    /// Each extension step's agreement evidence (nats, `extension::agreement_evidence`, <= 0): how far its alignment of the
    /// source disagrees with the previous fit's beyond both fits' covariance and the drift between them; -inf for a cloud
    /// that did not fit.
    pub cloud_agreement: Vec<f64>,
    /// Each step's squared Mahalanobis distance between the two alignments (NaN without a fit covariance).
    pub cloud_agreement_distance2: Vec<f64>,
    /// Each extension round against the original single fit (diagnostics: fit covariances against same-pass clouds).
    pub extension_round_differences: Vec<RoundDifference>,
    /// Each fit's structure by memo tag (GSC_FIT_STRUCTURE set; `connection_fit::fit_structure`).
    pub fit_structures: Vec<(String, crate::closure_check::connection_fit::FitStructure)>,
    /// Search cost in seconds per step (NaN where it did not run), for fitting pre-search cost estimates.
    pub cost_lookup_s: f64,
    pub cost_begin_s: f64,
    pub cost_submap_s: f64,
    pub cost_icp_s: f64,
    pub cost_extension_s: f64,
    pub cost_extension_rounds_s: Vec<f64>,
    pub cost_gates_s: f64,
    pub cost_search_s: f64,
    /// Known before the search: map size, scan-context candidates, clouds, ICP points, speed (m/s), scan indices.
    pub map_keyframes: usize,
    pub scan_context_candidates: usize,
    pub extension_clouds_planned: usize,
    pub extension_clouds_used: usize,
    pub single_source_points: usize,
    pub single_target_points: usize,
    pub single_target_points_thinned: usize,
    pub speed_mps: f64,
    pub scan_index_proposed: usize,
    pub scan_index_finished: usize,
    /// Deterministic schedule: scan count at dispatch, its estimate (raw, and in scans after dispatch), and whether it overshot.
    pub scan_index_dispatched: usize,
    pub estimate_raw_scans: f64,
    pub estimate_scans: usize,
    pub search_overshoot: bool,
    /// Points the dispatch estimate counted: the voxelized source keyframe, and the target submap's keyframes summed before merging.
    pub dispatch_source_points: usize,
    pub dispatch_target_points: usize,
    /// Two-stage search (`schedule::closure_search`): single-scan confidence ratio (verification rank), verification schedule, per-round points.
    pub promise: f64,
    pub verification_scan_index_dispatched: usize,
    pub verification_estimate_raw_scans: f64,
    pub verification_estimate_scans: usize,
    pub verification_overshoot: bool,
    pub extension_rounds_source_points: Vec<usize>,
    pub extension_rounds_target_points: Vec<usize>,
    /// The steps' agreement evidence summed (nats), added to the margin (`extension::place_margin`).
    pub agreement_evidence: f64,
    /// `connection_fit::likelihood_ratio` (mean log ratio, yank units) of the single and last extended alignment, and its width; NaN unscored.
    pub likelihood_ratio: f64,
    pub extended_likelihood_ratio: f64,
    pub likelihood_width: f64,
    /// Medium-loop buffer (`medium_buffer`): held instead of dropped, released to GNC later, and the yank (stdevs) it
    /// was released at; NaN unless released.
    pub medium_held: bool,
    pub medium_released: bool,
    pub medium_release_yank_stdevs: f64,
    /// Commonality (`commonality`): committed to GNC because the loops around it ask for the same move.
    pub commonality_committed: bool,
    /// The pass that committed it: its buffer's size, own evidence, bonus and bar (yank units), this loop's share, and
    /// the allowed miss (m, per axis); NaN unless committed by commonality.
    pub commonality_pass: [f64; 6],
}
/// An extension round's alignment of the source minus the original single fit's (turn, shift; `Edge` order), both fits'
/// raw covariances there summed, and the odometry drift between their clouds; the round's keyframe and the target-pass
/// keyframes each landed on (equal ones share the target cloud).
#[derive(Clone, Debug)]
#[cfg_attr(feature = "native", derive(serde::Serialize))]
pub struct RoundDifference {
    pub keyframe: usize,
    pub target_keyframe: usize,
    pub original_target_keyframe: usize,
    pub difference: [f64; 6],
    pub fits: [[f64; 6]; 6],
    pub drift: [[f64; 6]; 6],
}

impl ClosureCandidateDiag {
    pub(crate) fn new(source_id: usize, source_time: f64, source_xyz: Vec3) -> ClosureCandidateDiag {
        ClosureCandidateDiag {
            outcome: "no_candidate",
            source_id,
            source_time,
            source_xyz,
            target_id: -1,
            target_time: f64::NAN,
            target_xyz: [f64::NAN; 3],
            from_scan_context: false,
            descriptor_occupancy: -1,
            scan_context_best: f32::NAN,
            scan_context_second: f32::NAN,
            lowe_ratio: f32::NAN,
            pressure: 0.0,
            learned_odometry_error_estimate: [1.0; 4],
            odometry_error_estimate_gate: [1.0; 4],
            innovation: [f64::NAN; 3],
            innovation_covariance: [[f64::NAN; 3]; 3],
            closure_translation_covariance: [[f64::NAN; 3]; 3],
            target_overlap: 0.0,
            keep_rate: f64::NAN,
            extension_budget: 0,
            look_alike_places: 0,
            candidate_distance: f64::NAN,
            weakest_translation_sd_m: f64::NAN,
            inlier_distance_m: f64::NAN,
            icp_converged: false,
            icp_iterations: 0,
            icp_stop: "",
            icp_init_offset_m: f64::NAN,
            icp_init_offset_deg: f64::NAN,
            icp_fitness: f64::NAN,
            icp_overlap: f64::NAN,
            icp_inlier_mean_square: f64::NAN,
            icp_fitness_bound: f64::NAN,
            icp_independent: 0,
            icp_translation_norm: f64::NAN,
            yank_translation: f64::NAN,
            yank_rotation_deg: f64::NAN,
            yank_rotation_vector: [f64::NAN; 3],
            yank_stdevs: f64::NAN,
            confidence: f64::NAN,
            required_confidence: f64::NAN,
            extended_keyframes: 0,
            extended_source_points: 0,
            extended_target_points: 0,
            single_inliers: 0,
            extended_inliers: 0,
            extended_fitness: f64::NAN,
            extended_confidence: f64::NAN,
            decision_margin: f64::NAN,
            decision_base: f64::NAN,
            decision_step: 0,
            cloud_ratios: Vec::new(),
            extension_evidence: f64::NAN,
            look_alike_keyframes: Vec::new(),
            look_alike_summed_evidence: Vec::new(),
            look_alike_evidence: f64::NAN,
            look_alike_fits: 0,
            look_alike_costs: Vec::new(),
            look_alike_skipped: 0,
            look_alike_scored: 0,
            look_alike_place_checks: 0,
            look_alike_count_s: 0.0,
            look_alike_count_estimate_scans: 0.0,
            cloud_agreement: Vec::new(),
            cloud_agreement_distance2: Vec::new(),
            extension_round_differences: Vec::new(),
            fit_structures: Vec::new(),
            cost_lookup_s: f64::NAN,
            cost_begin_s: f64::NAN,
            cost_submap_s: f64::NAN,
            cost_icp_s: f64::NAN,
            cost_extension_s: f64::NAN,
            cost_extension_rounds_s: Vec::new(),
            cost_gates_s: f64::NAN,
            cost_search_s: f64::NAN,
            map_keyframes: 0,
            scan_context_candidates: 0,
            extension_clouds_planned: 0,
            extension_clouds_used: 0,
            single_source_points: 0,
            single_target_points: 0,
            single_target_points_thinned: 0,
            speed_mps: f64::NAN,
            scan_index_proposed: 0,
            scan_index_finished: 0,
            scan_index_dispatched: 0,
            estimate_raw_scans: f64::NAN,
            estimate_scans: 0,
            search_overshoot: false,
            dispatch_source_points: 0,
            dispatch_target_points: 0,
            promise: f64::NAN,
            verification_scan_index_dispatched: 0,
            verification_estimate_raw_scans: f64::NAN,
            verification_estimate_scans: 0,
            verification_overshoot: false,
            extension_rounds_source_points: Vec::new(),
            extension_rounds_target_points: Vec::new(),
            agreement_evidence: 0.0,
            likelihood_ratio: f64::NAN,
            extended_likelihood_ratio: f64::NAN,
            medium_held: false,
            medium_released: false,
            medium_release_yank_stdevs: f64::NAN,
            commonality_committed: false,
            commonality_pass: [f64::NAN; 6],
            likelihood_width: f64::NAN,
        }
    }
}

/// A closure candidate's lifecycle: proposed, gated, GNC's votes, and applied to the map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ClosureEdgeState {
    /// The search found a candidate keyframe for this one.
    Proposed = 0,
    /// A gate (distance, ICP, degeneracy, yank, ...) turned it down; it never reaches GNC.
    GateRejected = 1,
    /// Passed every gate; waits for GNC to vote it into the graph.
    Committed = 2,
    // 3 was a single GNC solve's weight, no longer sent
    /// GNC voted it into the graph.
    Accepted = 4,
    /// GNC voted it out of the graph (never in, or taken back out).
    Rejected = 5,
    /// The graph update that moved the map with it in force.
    Applied = 6,
}

/// One step in a closure candidate's life, for visualizing edges as they happen; observational only.
#[derive(Debug, Clone, Copy)]
pub struct ClosureEdgeEvent {
    /// Keyframe time of the newest keyframe when it happened.
    pub time: f64,
    pub source_id: usize,
    pub target_id: usize,
    pub state: ClosureEdgeState,
    /// How likely the edge is right in [0, 1]: scan-context similarity, then ICP confidence, then times GNC's weight.
    pub confidence: f64,
    /// How hard the edge pulls the accepted graph (`ClosureCandidateDiag::yank_stdevs`); NaN before ICP.
    pub yank_stdevs: f64,
}

/// Bytes per packed closure-edge record (`ClosureEdgeEvent::put_record`).
pub const CLOSURE_EDGE_RECORD_BYTES: usize = 52;

impl ClosureEdgeEvent {
    /// Append one packed record: source then target xyz (f32, current pose), ids u32, state u32, confidence f32, yank_stdevs f32, time f64.
    pub fn put_record(&self, data: &mut Vec<u8>, key_poses: &KeyFrames) {
        let at = |id: usize| {
            if id < key_poses.len() {
                key_poses.position(id)
            } else {
                [f64::NAN; 3]
            }
        };
        for v in at(self.source_id).into_iter().chain(at(self.target_id)) {
            data.extend_from_slice(&(v as f32).to_le_bytes());
        }
        data.extend_from_slice(&(self.source_id as u32).to_le_bytes());
        data.extend_from_slice(&(self.target_id as u32).to_le_bytes());
        data.extend_from_slice(&(self.state as u32).to_le_bytes());
        data.extend_from_slice(&(self.confidence as f32).to_le_bytes());
        data.extend_from_slice(&(self.yank_stdevs as f32).to_le_bytes());
        data.extend_from_slice(&self.time.to_le_bytes());
    }
}

impl GscPgo {
    /// Cumulative wall seconds per stage: scan context, submaps, ICP, extended ICP, pose-graph solves.
    pub fn stage_seconds(&self) -> [(&'static str, f64); 9] {
        let t = &self.timing;
        [
            ("scan", t.scan_s),
            ("pressure", t.pressure_s),
            ("propose", t.propose_s),
            ("search", t.search_s),
            ("scan_context", t.scan_context_s),
            ("submap", t.submap_s),
            ("icp", t.icp_s),
            ("extended_icp", t.extended_icp_s),
            ("solve", t.solve_s),
        ]
    }
    /// Per finished solve: the keyframes it was dispatched over, its newest keyframe's time, and its seconds.
    pub fn solve_records(&self) -> &[(usize, f64, f64)] {
        &self.solve_records
    }
    pub fn closure_diagnostics(&self) -> &[ClosureCandidateDiag] {
        &self.closure_diagnostics
    }
    pub fn closure_latency(&self) -> &[ClosureLatency] {
        &self.closure_latency
    }
    /// Every closure-edge lifecycle event so far, oldest first.
    pub fn closure_edge_events(&self) -> &[ClosureEdgeEvent] {
        &self.closure_edge_events
    }
    fn newest_keyframe_time(&self) -> f64 {
        self.key_poses.last().map_or(f64::NAN, |k| k.time)
    }
    pub(crate) fn push_edge(
        &mut self,
        source_id: usize,
        target_id: usize,
        state: ClosureEdgeState,
        confidence: f64,
        yank_stdevs: f64,
    ) {
        self.closure_edge_events.push(ClosureEdgeEvent {
            time: self.newest_keyframe_time(),
            source_id,
            target_id,
            state,
            confidence: confidence.clamp(0.0, 1.0),
            yank_stdevs,
        });
    }
    /// Keep a search's diagnostics and, if it found a candidate, its proposal and gate outcome as closure-edge events.
    pub(crate) fn record_search(&mut self, mut diag: ClosureCandidateDiag) {
        // a search that ended before its proposal was built never saw the noise scales
        if diag.target_id < 0 {
            diag.learned_odometry_error_estimate = self.learned_odometry_error_estimate();
            diag.odometry_error_estimate_gate = self.odometry_error_estimate();
        } else {
            let (source, target) = (diag.source_id, diag.target_id as usize);
            let proposed = if diag.scan_context_best.is_finite() {
                1.0 - diag.scan_context_best as f64
            } else {
                1.0 - diag.candidate_distance / self.config.closure_search_radius.max(f64::EPSILON)
            };
            self.push_edge(
                source,
                target,
                ClosureEdgeState::Proposed,
                proposed,
                f64::NAN,
            );
            let checked = if diag.confidence.is_finite() {
                diag.confidence
            } else {
                proposed
            };
            let outcome = if diag.outcome == "accepted" {
                ClosureEdgeState::Committed
            } else {
                ClosureEdgeState::GateRejected
            };
            if outcome == ClosureEdgeState::Committed {
                self.committed_stats = Some((checked.clamp(0.0, 1.0), diag.yank_stdevs));
            }
            self.push_edge(source, target, outcome, checked, diag.yank_stdevs);
        }
        self.closure_diagnostics.push(diag);
    }
}
