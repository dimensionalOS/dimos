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

//! pgo-eval's output JSON (`--output`) and its pace and speed summaries.

use std::collections::BTreeMap;

use dimos_gsc_pgo::gsc_pgo::{ClosureCandidateDiag, CommittedClosure, GscPgo};
use dimos_gsc_pgo::loop_overlap::LoopOverlap;
use serde::Serialize;

/// A committed closure's ICP-refined relative pose (target frame -> source, row-major rotation) for an offline PCM pass.
#[derive(Serialize)]
pub(crate) struct CommittedClosureEdge {
    pub(crate) source_id: usize,
    pub(crate) target_id: usize,
    pub(crate) rotation: [[f64; 3]; 3],
    pub(crate) translation: [f64; 3],
    pub(crate) score: f64,
    /// The measurement's covariance as the solve weighs it (`Edge` order: rotation, then translation).
    pub(crate) covariance: [[f64; 6]; 6],
    /// Its whitening (`Noise::whitening`), so an offline re-solve (`final_cost_check`) rebuilds the edge exactly.
    pub(crate) whitening: [[f64; 6]; 6],
    /// 1 kept, 0 rejected by the newest applied solve; NaN until a solve has judged it.
    pub(crate) gnc_weight: f64,
}

impl From<&CommittedClosure> for CommittedClosureEdge {
    fn from(edge: &CommittedClosure) -> CommittedClosureEdge {
        CommittedClosureEdge {
            source_id: edge.source_id,
            target_id: edge.target_id,
            rotation: edge.rotation_offset,
            translation: edge.translation_offset,
            score: edge.score,
            covariance: edge.noise.covariance,
            whitening: edge.noise.whitening,
            gnc_weight: edge.gnc_weight,
        }
    }
}

#[derive(Serialize)]
pub(crate) struct EvalOutput {
    pub(crate) db: String,
    pub(crate) odom_stream: String,
    pub(crate) lidar_stream: String,
    pub(crate) odom_frame: String,
    pub(crate) lidar_frame: String,
    pub(crate) config: serde_json::Value,
    /// Raw odom trajectory: [ts, x, y, z, qx, qy, qz, qw] per row.
    pub(crate) odom_rows: Vec<[f64; 8]>,
    /// Optimized keyframe graph: [ts, x, y, z, qx, qy, qz, qw] per node.
    pub(crate) graph: Vec<[f64; 8]>,
    pub(crate) closures: usize,
    pub(crate) keyframes: usize,
    pub(crate) scans_processed: usize,
    pub(crate) odoms_used: usize,
    pub(crate) data_duration_s: f64,
    pub(crate) runtime_s: f64,
    /// Seconds `finish` took after the last scan (the run's closing solves; a live module has no such step).
    pub(crate) finish_s: f64,
    /// Data seconds per replay second up to the last scan, `finish` left out.
    pub(crate) realtime_factor: f64,
    /// `--live` replay (else lockstep), scans dropped from a full queue, and each processed scan's arrival-to-done ms.
    pub(crate) live: bool,
    pub(crate) scans_dropped: usize,
    pub(crate) scan_latency_ms: Vec<f32>,
    /// Per keyframe, ms the scan thread spends on it (add_key_pose + closure search), in order.
    pub(crate) keyframe_scan_thread_ms: Vec<f32>,
    /// Per keyframe, ms in `update` (adopting a finished solve, waiting for it when due, and starting the next).
    pub(crate) keyframe_gnc_ms: Vec<f32>,
    /// Per scan, ms of the scan thread's own work (add_key_pose, closure search, solve steps), lockstep waits left out.
    pub(crate) scan_thread_ms: Vec<f32>,
    /// Per pressure computation: keyframes, committed closures, seconds.
    pub(crate) pressure_calls: Vec<(usize, usize, f64)>,
    /// Per LET (`GscPgo::runtime_profile`): largest measured/estimated scans, its jobs, its coefficients scaled by it (diagnostics).
    pub(crate) runtime_profile: Vec<RuntimeProfileRow>,
    /// Every landed job's (kind, measured / estimated scans), in landing order (`GscPgo::job_ratios`; diagnostics).
    pub(crate) job_ratios: Vec<(String, f64)>,
    /// Every landed job's timing record (`TimingRecord::to_json`), as the live module logs them on debug_log "timing".
    pub(crate) timing_records: Vec<serde_json::Value>,
    /// Cumulative wall seconds per GSC stage (GscPgo::stage_seconds).
    pub(crate) stage_seconds: BTreeMap<String, f64>,
    /// How much faster than real each part of the module runs (`Speed`).
    pub(crate) speed: Speed,
    /// Each loop-overlap pressure recompute: (scan time, pressure, scan count).
    pub(crate) loop_overlap: Vec<(f64, LoopOverlap, usize)>,
    /// Count of closure-search outcomes by gate name (accepted + each reject gate).
    pub(crate) gate_counts: BTreeMap<String, usize>,
    /// The medium-loop buffer (`closure_medium_buffer`): loops held, released to GNC, still held at the end, wall seconds.
    pub(crate) medium_buffer: MediumBufferStats,
    /// Commonality (`closure_commonality`): passes, loops committed, wall seconds, and each judged loop's wall seconds.
    pub(crate) commonality: CommonalityStats,
    /// One record per closure-search evaluation (accepted + rejected): each gate's metric and the source/target locations.
    pub(crate) closure_diagnostics: Vec<ClosureCandidateDiag>,
    /// Total nonlinear error of the final factor graph (½·Σ whitened residual², robust kernels applied).
    pub(crate) graph_error: f64,
    /// Every committed closure's refined relative pose (target->source), in commit order.
    pub(crate) committed_closure_edges: Vec<CommittedClosureEdge>,
    /// Per keyframe, its odometry pose as the solve reads it (row-major rotation, then translation; `KeyFixed`).
    pub(crate) keyframe_odometry: Vec<[f64; 12]>,
    /// Per committed closure: (scan, data time) committed and judged by an adopted GNC solve.
    pub(crate) closure_latency: Vec<dimos_gsc_pgo::gsc_pgo::ClosureLatency>,
    /// With an ICP cache replay: the cloud computations answered from it, and those it lacked (computed live).
    pub(crate) icp_cache_hits: usize,
    pub(crate) icp_cache_misses: usize,
    /// Measured odometry error estimate for next run ([per sqrt m, per sqrt rad] x xy, z, yaw, tilt); was each measured.
    pub(crate) odometry_drift: [[f64; 2]; 4],
    pub(crate) odometry_drift_measured: [bool; 4],
    /// The reduced pose graph at the end (`graph_simplify`; all keyframes nodes when off).
    pub(crate) simplify: dimos_gsc_pgo::solve::graph_simplify::SimplifyStats,
}

/// A `runtime_profile` row: job kind, largest measured/estimated scans, job count, coefficients scaled by it.
pub(crate) type RuntimeProfileRow = (String, f64, usize, Vec<(String, f64)>);

/// `GscPgo::commonality_stats` by name.
#[derive(Serialize)]
pub(crate) struct CommonalityStats {
    pub(crate) passes: usize,
    pub(crate) committed: usize,
    pub(crate) seconds: f64,
    pub(crate) call_seconds: Vec<f32>,
}

/// `GscPgo::medium_buffer_stats` by name.
#[derive(Serialize)]
pub(crate) struct MediumBufferStats {
    pub(crate) held: usize,
    pub(crate) released: usize,
    pub(crate) still_held: usize,
    pub(crate) seconds: f64,
}

/// Seconds and how many times faster than real (data seconds / seconds) one part of the work runs.
#[derive(Serialize)]
pub(crate) struct Pace {
    pub(crate) seconds: f64,
    pub(crate) x_real: f64,
}

impl Pace {
    pub(crate) fn of(seconds: f64, data_s: f64) -> Pace {
        Pace {
            seconds,
            x_real: if seconds > 0.0 {
                data_s / seconds
            } else {
                f64::INFINITY
            },
        }
    }
}

/// Speed per thread: keyframe thread (no waits/solves), search jobs summed over pools, solves and lag (dispatch -> next keyframe).
#[derive(Serialize)]
pub(crate) struct Speed {
    pub(crate) scan: Pace,
    pub(crate) search_workers: Pace,
    pub(crate) keyframe_thread: Pace,
    /// Seconds per search part; "other" = submaps, gates, likelihoods.
    pub(crate) search_parts: BTreeMap<String, f64>,
    pub(crate) solves: usize,
    pub(crate) solve_median_s: f64,
    pub(crate) solve_max_s: f64,
    pub(crate) lag_median_keyframes: f64,
    pub(crate) lag_max_keyframes: usize,
    pub(crate) lag_median_s: f64,
    pub(crate) lag_max_s: f64,
    /// Solves slower than the data their estimate spanned (`GscPgo::solve_overshoots`).
    pub(crate) solve_overshoots: usize,
    pub(crate) replay_solve_wait_s: f64,
    pub(crate) replay_wall: Pace,
}

/// The median of `values` (NaN when empty).
pub(crate) fn median(mut values: Vec<f64>) -> f64 {
    values.sort_by(f64::total_cmp);
    match values.len() {
        0 => f64::NAN,
        n if n % 2 == 1 => values[n / 2],
        n => (values[n / 2 - 1] + values[n / 2]) / 2.0,
    }
}

impl Speed {
    pub(crate) fn new(
        pgo: &GscPgo,
        data_s: f64,
        keyframe_thread_s: f64,
        replay_wall_s: f64,
        replay_solve_wait_s: f64,
    ) -> Speed {
        let stage: BTreeMap<&str, f64> = pgo.stage_seconds().into_iter().collect();
        let at = |name: &str| stage.get(name).copied().unwrap_or(0.0);
        let scan = at("scan");
        let search = at("propose") + at("pressure") + at("search");
        let search_parts = BTreeMap::from([
            ("lookup".to_string(), at("scan_context")),
            ("proposals".to_string(), at("propose") - at("scan_context")),
            ("pressure".to_string(), at("pressure")),
            ("icp".to_string(), at("icp")),
            ("extension".to_string(), at("extended_icp")),
            (
                "other".to_string(),
                at("search") - at("icp") - at("extended_icp"),
            ),
        ]);
        let times: Vec<f64> = pgo.key_poses().iter().map(|k| k.time).collect();
        let (mut lag_keyframes, mut lag_s) = (Vec::new(), Vec::new());
        for &(keyframes, dispatched_at, seconds) in pgo.solve_records() {
            let done = dispatched_at + seconds;
            let first = times.partition_point(|&t| t < done);
            lag_keyframes.push(first.saturating_sub(keyframes - 1));
            lag_s.push(times.get(first).map_or(seconds, |&t| t - dispatched_at));
        }
        let solve_s: Vec<f64> = pgo.solve_records().iter().map(|r| r.2).collect();
        Speed {
            scan: Pace::of(scan, data_s),
            search_workers: Pace::of(search, data_s),
            keyframe_thread: Pace::of(keyframe_thread_s, data_s),
            search_parts,
            solves: solve_s.len(),
            solve_median_s: median(solve_s.clone()),
            solve_max_s: solve_s.iter().copied().fold(f64::NAN, f64::max),
            lag_median_keyframes: median(lag_keyframes.iter().map(|&k| k as f64).collect()),
            lag_max_keyframes: lag_keyframes.iter().copied().max().unwrap_or(0),
            lag_median_s: median(lag_s.clone()),
            lag_max_s: lag_s.iter().copied().fold(f64::NAN, f64::max),
            solve_overshoots: pgo.solve_overshoots(),
            replay_solve_wait_s,
            replay_wall: Pace::of(replay_wall_s, data_s),
        }
    }
}
