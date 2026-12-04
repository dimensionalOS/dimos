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

//! `GSC_SOLVE_LOG`: one JSON line per finished solve (adopted, rejected or superseded).

use crate::gsc_pgo::GscPgo;
use crate::solve::adoption::FinishedSolve;
use crate::solve::dispatch::{SolveDispatch, SolveSchedule};
use crate::solve::gnc::Solution;

pub(crate) fn wall_time() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(f64::NAN, |d| d.as_secs_f64())
}

/// The 64-bit FNV-1a hash's published parameters.
const FNV_OFFSET_BASIS: u64 = 0xcbf29ce484222325;
const FNV_PRIME: u64 = 0x100000001b3;

/// FNV-1a over the first `count` closures' indices and ends, to diff a live solve's input against an offline one.
fn closures_hash(count: usize, closures: &crate::store::Closures) -> u64 {
    let mut hash = FNV_OFFSET_BASIS;
    for (index, closure) in closures.iter().enumerate().take(count) {
        for value in [
            index as u64,
            closure.source_id as u64,
            closure.target_id as u64,
        ] {
            for byte in value.to_le_bytes() {
                hash = (hash ^ byte as u64).wrapping_mul(FNV_PRIME);
            }
        }
    }
    hash
}

/// A float as JSON (NaN and infinities as null).
fn json_number(value: f64) -> String {
    if value.is_finite() {
        format!("{value}")
    } else {
        "null".into()
    }
}

impl GscPgo {
    /// One `GSC_SOLVE_LOG` line for an adopted solve (`solve_log_path`).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn log_solve(
        &self,
        n: usize,
        dispatched: &SolveDispatch,
        schedule: &SolveSchedule,
        solution: &Solution,
        previous_kept: &[bool],
        largest_move_keyframe: usize,
        largest_move: f64,
        seconds: f64,
        arrived_keyframes: usize,
    ) {
        let Some(trace) = &solution.trace else {
            return;
        };
        let weights = &trace.gnc_weights;
        // final GNC weights: exactly 0, quarters of (0, 1), exactly 1 (TLS weights are exactly 0 or 1 once settled)
        let mut histogram = [0usize; 6];
        for &w in weights {
            let bin = if w <= 0.0 {
                0
            } else if w >= 1.0 {
                5
            } else {
                1 + (w * 4.0) as usize
            };
            histogram[bin.min(5)] += 1;
        }
        // closures new to this solve, or kept before and rejected now (or the reverse)
        let mut changed = String::new();
        for (index, &weight) in weights.iter().enumerate() {
            let was = previous_kept.get(index).copied();
            let kept = solution.closure_weights[index] > 0.5;
            let new = index >= dispatched.closures_before;
            if new || was != Some(kept) {
                let closure = self.committed_closures.get(index);
                let entry = format!(
                    "{}{{\"index\":{index},\"source\":{},\"target\":{},\"weight\":{},\"kept\":{kept},\"was\":\"{}\"}}",
                    if changed.is_empty() { "" } else { "," },
                    closure.source_id,
                    closure.target_id,
                    json_number(weight),
                    if new { "new" } else if was == Some(true) { "kept" } else { "rejected" },
                );
                changed.push_str(&entry);
            }
        }
        let line = format!(
            "{{{},\"adopted\":{},\"arrived_keyframes\":{arrived_keyframes},\"weight_histogram\":{:?},\"largest_move_m\":{},\"largest_move_keyframe\":{largest_move_keyframe},\"changed\":[{changed}]}}\n",
            self.solve_fields(n, dispatched, schedule, solution, seconds),
            self.adopted_solves,
            histogram,
            json_number(largest_move),
        );
        append_solve_log(&line);
    }
    /// A `GSC_SOLVE_LOG` line for a solve not adopted (LM did not converge), with why and the previous final cost.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn log_rejected_solve(
        &self,
        n: usize,
        dispatched: &SolveDispatch,
        schedule: &SolveSchedule,
        solution: &Solution,
        reason: &str,
        previous_error: f64,
        seconds: f64,
    ) {
        let line = format!(
            "{{\"rejected_solve\":\"{reason}\",{},\"error\":{},\"previous_error\":{}}}\n",
            self.solve_fields(n, dispatched, schedule, solution, seconds),
            json_number(solution.error),
            json_number(previous_error),
        );
        append_solve_log(&line);
    }
    /// The fields every solve log line has: dispatch/finish times, schedule in scans, closures and the GNC's path.
    fn solve_fields(
        &self,
        n: usize,
        dispatched: &SolveDispatch,
        schedule: &SolveSchedule,
        solution: &Solution,
        seconds: f64,
    ) -> String {
        let kept = solution
            .closure_weights
            .iter()
            .filter(|&&w| w > 0.5)
            .count();
        let trace = solution.trace.as_ref();
        format!(
            "\"dispatch_keyframes\":{},\"dispatch_time\":{},\"dispatch_wall\":{},\"adopt_keyframes\":{},\"adopt_time\":{},\"adopt_wall\":{},\"solve_s\":{},\"estimate_scans\":{},\"estimate_data_s\":{},\"dispatch_scan\":{},\"finished_scan\":{},\"adopted_scan\":{},\"overshoot\":{},\"closures\":{},\"closures_new\":{},\"closures_hash\":\"{:016x}\",\"kept\":{kept},\"converged\":{},\"gnc_iterations\":{},\"gnc_mu\":{},\"gnc_stop\":\"{}\",\"initial_cost\":[{}],\"final_cost\":[{}],\"seed_adopted\":{},\"learned_evidence\":{},\"priors\":{},\"sightings\":{},\"odometry_error_estimate\":[{}]",
            n,
            json_number(dispatched.keyframe_time),
            json_number(dispatched.wall_time),
            self.key_poses.len(),
            json_number(self.key_poses.last().map_or(f64::NAN, |k| k.time)),
            json_number(wall_time()),
            json_number(seconds),
            schedule.estimate_scans,
            json_number(schedule.due_time.map_or(f64::NAN, |due| due - schedule.dispatch_time)),
            schedule.dispatch_scan,
            schedule.finished_scan.map_or("null".into(), |scan| scan.to_string()),
            self.scans_seen,
            schedule.overshoot,
            dispatched.closures,
            dispatched.closures - dispatched.closures_before.min(dispatched.closures),
            closures_hash(dispatched.closures, &self.committed_closures),
            solution.converged,
            trace.map_or(0, |t| t.gnc_iterations),
            json_number(trace.map_or(f64::NAN, |t| t.gnc_mu)),
            trace.map_or("", |t| t.gnc_stop),
            trace.map_or([f64::NAN; 3], |t| t.initial_cost).map(json_number).join(","),
            trace.map_or([f64::NAN; 3], |t| t.final_cost).map(json_number).join(","),
            dispatched.seed_adopted,
            dispatched.learned_evidence,
            dispatched.priors,
            dispatched.sightings,
            dispatched.odometry_error_estimate.map(|pair| format!("[{},{}]", json_number(pair[0]), json_number(pair[1]))).join(","),
        )
    }
}

impl GscPgo {
    /// A `GSC_SOLVE_LOG` line for a finished solve a newer one replaced before the merge took it.
    pub(crate) fn log_superseded_solve(&self, finished: &FinishedSolve) {
        let Some(dispatched) = &finished.dispatched else {
            return;
        };
        let line = format!(
            "{{\"superseded_solve\":true,{},\"arrived_keyframes\":{}}}\n",
            self.solve_fields(
                finished.keyframes,
                dispatched,
                &finished.schedule,
                &finished.solution,
                finished.seconds
            ),
            finished.arrived_keyframes,
        );
        append_solve_log(&line);
    }
}

/// Append one line to the `GSC_SOLVE_LOG` file.
fn append_solve_log(line: &str) {
    let Some(path) = solve_log_path() else {
        return;
    };
    use std::io::Write;
    let written = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)
        .and_then(|mut file| file.write_all(line.as_bytes()));
    if let Err(error) = written {
        eprintln!(
            "gsc_pgo: could not append to GSC_SOLVE_LOG {}: {error}",
            path.display()
        );
    }
}

/// `GSC_SOLVE_LOG=<path>`: one JSON line per adopted solve (`GscPgo::apply_solve`); read once, unset costs nothing.
pub fn solve_log_path() -> Option<&'static std::path::Path> {
    static PATH: std::sync::OnceLock<Option<std::path::PathBuf>> = std::sync::OnceLock::new();
    PATH.get_or_init(|| std::env::var_os("GSC_SOLVE_LOG").map(std::path::PathBuf::from))
        .as_deref()
}
