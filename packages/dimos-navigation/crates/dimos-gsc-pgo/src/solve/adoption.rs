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

//! Adopting a finished solve: its poses, ride correction, closure verdicts, covariances and landmarks become the map.

use crate::gsc_pgo::{ClosureEdgeState, GscPgo};
use crate::mat3;
use crate::solve::dispatch::{SolveDispatch, SolveSchedule};
use crate::solve::gnc::Solution;

impl GscPgo {
    /// Wait for the running solve and adopt it (poses, ride correction, closure verdicts). Returns whether there was one.
    pub(crate) fn apply_solve(&mut self) -> bool {
        let Some(solving) = self.solving.take() else {
            return false;
        };
        let joined = std::time::Instant::now();
        let (solution, seconds, landmark_ids) =
            solving.handle.join().expect("pose graph solve panicked");
        let join_wait_s = joined.elapsed().as_secs_f64();
        self.solve_join_wait_s += join_wait_s;
        // a waited-for solve finished at the waiting scan; one slower than its estimate's data span overshot
        let schedule = SolveSchedule {
            finished_scan: Some(solving.schedule.finished_scan.unwrap_or(self.scans_seen)),
            overshoot: solving
                .schedule
                .due_time
                .is_some_and(|due| seconds > due - solving.schedule.dispatch_time),
            ..solving.schedule
        };
        self.note_overshoot("solve", schedule.overshoot);
        if schedule.overshoot {
            self.overshoot_records
                .push(crate::schedule::OvershootRecord {
                    stage: "solve",
                    keyframe: solving.keyframes.saturating_sub(1),
                    data_time: schedule.dispatch_time,
                    inputs: vec![
                        ("keyframes", solving.keyframes as f64),
                        ("closures", solving.closures as f64),
                        ("rejected", solving.rejected as f64),
                        ("previous_gnc_rounds", solving.previous_gnc_rounds as f64),
                    ],
                    estimate_raw_scans: schedule.estimate_raw_scans,
                    hold_scans: schedule.estimate_scans,
                    measured_s: seconds,
                    spanned_s: schedule.due_time.unwrap_or(f64::NAN) - schedule.dispatch_time,
                    wait_s: join_wait_s,
                });
            self.solve_overshoots += 1;
            eprintln!(
                "gsc_pgo: SOLVE OVERSHOOT #{}: the solve over {} keyframes took {seconds:.2}s, past the {:.2}s of data its estimate of {} scans spanned",
                self.solve_overshoots,
                solving.keyframes,
                schedule.due_time.unwrap_or(f64::NAN) - schedule.dispatch_time,
                schedule.estimate_scans
            );
        }
        self.timing.solve_s += seconds;
        self.record_job_ratio(
            "solve",
            seconds,
            solving.schedule.estimate_raw_scans,
            vec![
                ("keyframes", solving.keyframes as f64),
                ("closures", solving.closures as f64),
                ("rejected", solving.rejected as f64),
                ("rounds", solving.previous_gnc_rounds as f64),
            ],
        );
        let dispatched_over = solving.keyframes;
        self.solve_records.push((
            dispatched_over,
            self.key_poses.fixed(dispatched_over - 1).time,
            seconds,
        ));
        // an unconverged solve keeps the previous map (cost is no test: a real loop can raise it a hundredfold)
        let previous = self.graph_error;
        if !solution.converged {
            let reason = "lm_not_converged";
            if let Some(dispatched) = &solving.dispatched {
                self.log_rejected_solve(
                    solving.keyframes,
                    dispatched,
                    &schedule,
                    &solution,
                    reason,
                    previous,
                    seconds,
                );
            }
            return false;
        }
        let finished = FinishedSolve {
            solution,
            seconds,
            landmark_ids,
            keyframes: solving.keyframes,
            schedule,
            dispatched: solving.dispatched,
            arrived_keyframes: self.key_poses.len(),
        };
        self.offer_heat(finished)
    }
    /// Hand a finished solve to the merge job (`schedule::adoption`), or adopt it now at the end of data; true if keyframes moved.
    pub(crate) fn let_through(&mut self, finished: FinishedSolve) -> bool {
        if !self.adoption_inline {
            self.offer_merge(finished);
            return false;
        }
        self.adopt_solution(finished, None)
    }
    /// Adopt a finished solve. Returns true.
    pub(crate) fn adopt_solution(
        &mut self,
        finished: FinishedSolve,
        prepared: Option<crate::schedule::adoption::MergePrepared>,
    ) -> bool {
        let FinishedSolve {
            mut solution,
            seconds,
            landmark_ids,
            keyframes,
            schedule,
            dispatched,
            arrived_keyframes,
            ..
        } = finished;
        self.graph_version += 1;
        self.adopted_solves += 1;
        self.full_solved_keyframes = keyframes;
        self.sightings_solved = (
            solution.sighting_weights.len(),
            solution
                .sighting_weights
                .iter()
                .filter(|&&weight| weight > crate::solve::gnc::KEPT_WEIGHT)
                .count(),
        );
        if !landmark_ids.is_empty() {
            self.landmarks = landmark_ids
                .into_iter()
                .zip(solution.landmark_rotations.iter().zip(&solution.landmarks))
                .map(|(id, (&rotation, &position))| (id, rotation, position))
                .collect();
        }
        if !solution.world_alignment.is_empty() {
            self.world_alignment = solution.world_alignment.clone();
        }
        if let Some(premap) = solution.premap.take() {
            self.adopt_premap_solution(premap);
        }
        let keyframe_count = keyframes;
        // the largest move any keyframe makes from the previous map to this solve's (only when logging)
        let largest_move = dispatched.as_ref().map(|_| {
            (0..keyframe_count)
                .zip(&solution.positions)
                .map(|(keyframe, position)| {
                    mat3::norm(&mat3::sub(position, &self.key_poses.position(keyframe)))
                })
                .enumerate()
                .fold((0, 0.0), |best, (keyframe, movement)| {
                    if movement > best.1 {
                        (keyframe, movement)
                    } else {
                        best
                    }
                })
        });
        let previous_kept: Vec<bool> = if dispatched.is_some() {
            self.committed_closures
                .iter()
                .map(|closure| closure.gnc_weight > crate::solve::gnc::KEPT_WEIGHT)
                .collect()
        } else {
            Vec::new()
        };
        // moved, not copied: the solve's covariances are not read after this
        self.solved_relative_covariance = Some((
            keyframe_count - 1,
            std::sync::Arc::new(std::mem::take(&mut solution.relative_position_covariance)),
        ))
        .filter(|(_, covariance)| covariance.len() == keyframe_count);
        // the solve's poses swapped in; newer keyframes ride its newest keyframe's correction (`KeyFrames::global`)
        let newest = self.key_poses.fixed(keyframe_count - 1);
        let (newest_rotation, newest_translation) = (
            solution.rotations[keyframe_count - 1],
            solution.positions[keyframe_count - 1],
        );
        self.rotation_offset =
            mat3::mat_mul(&newest_rotation, &mat3::transpose(&newest.rotation_local));
        self.translation_offset = mat3::sub(
            &newest_translation,
            &mat3::mat_vec(&self.rotation_offset, &newest.translation_local),
        );
        let solved = std::sync::Arc::new(crate::store::SolvedPoses {
            rotations: std::mem::take(&mut solution.rotations),
            positions: std::mem::take(&mut solution.positions),
        });
        self.key_poses
            .adopt(solved, self.rotation_offset, self.translation_offset);
        // the solve judged every closure dispatched to it; one committed while it ran was not in it, so it stays unjudged
        let changed: Vec<(usize, f64)> = match &prepared {
            Some(prepared) => prepared.changed.clone(),
            None => solution
                .closure_weights
                .iter()
                .copied()
                .enumerate()
                .filter(|&(index, weight)| self.committed_closures.weight(index) != weight)
                .collect(),
        };
        for (index, weight) in changed {
            // a closure committed directly (`commit_closure`, no search) has no search confidence or yank recorded
            let fixed = *self.committed_closures.fixed(index);
            let (source, target) = (fixed.source_id, fixed.target_id);
            let (confidence, yank_stdevs) = (fixed.fit_confidence, fixed.yank_stdevs);
            if weight > crate::solve::gnc::KEPT_WEIGHT {
                self.push_edge(
                    source,
                    target,
                    ClosureEdgeState::Accepted,
                    confidence,
                    yank_stdevs,
                );
                self.push_edge(
                    source,
                    target,
                    ClosureEdgeState::Applied,
                    confidence,
                    yank_stdevs,
                );
            } else {
                self.push_edge(source, target, ClosureEdgeState::Rejected, 0.0, yank_stdevs);
            }
        }
        self.graph_error = solution.error;
        self.last_gnc_rounds = solution.gnc_rounds;
        if let (Some(dispatched), Some((largest_move_keyframe, largest_move))) =
            (&dispatched, largest_move)
        {
            self.log_solve(
                keyframe_count,
                dispatched,
                &schedule,
                &solution,
                &previous_kept,
                largest_move_keyframe,
                largest_move,
                seconds,
                arrived_keyframes,
            );
        }
        // the solve's closure weights swapped in (its thread built them): a closure committed while it ran stays unjudged
        let evidence = solution.odometry_error_estimate_evidence;
        let now = (self.scans_seen, self.newest_scan_time());
        for (latency, &weight) in self
            .closure_latency
            .iter_mut()
            .zip(&solution.closure_weights)
        {
            if latency.gnc.is_none() {
                latency.gnc = Some(now);
                latency.gnc_kept = Some(weight > crate::solve::gnc::KEPT_WEIGHT);
            }
        }
        self.adopted_closures = solution.closure_weights.len();
        self.committed_closures
            .adopt(std::sync::Arc::new(std::mem::take(
                &mut solution.closure_weights,
            )));
        self.simplify_note_adoption();
        self.update_learned_odometry_error_estimate(evidence);
        self.learned_evidence_measured = solution.odometry_error_estimate_evidence.is_some();
        if self.learned_evidence_measured {
            self.learned_evidence_requested = false;
        }
        // a loop longer than any kept before: measure the learned estimate with the next solve (logged only)
        let longest = match &prepared {
            Some(prepared) => prepared.longest_kept,
            None => self
                .committed_closures
                .iter()
                .filter(|closure| closure.gnc_weight > crate::solve::gnc::KEPT_WEIGHT)
                .map(|closure| closure.source_id.abs_diff(closure.target_id))
                .max()
                .unwrap_or(0),
        };
        if longest > self.learned_evidence_gap {
            self.learned_evidence_gap = longest;
            self.learned_evidence_requested = true;
        }
        true
    }
}

/// A finished solve's result and what it was dispatched over, waiting for the merge.
pub(crate) struct FinishedSolve {
    pub(crate) solution: Solution,
    pub(crate) seconds: f64,
    landmark_ids: Vec<u64>,
    pub(crate) keyframes: usize,
    pub(crate) schedule: SolveSchedule,
    pub(crate) dispatched: Option<SolveDispatch>,
    /// The keyframe count when it finished.
    pub(crate) arrived_keyframes: usize,
}
