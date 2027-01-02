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

//! Fast path (`solve_zip`): on a new loop, re-solve only the keyframes since the newest full solve against the held map.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;

use crate::gsc_pgo::{ClosureEdgeState, GscPgo};
use crate::mat3;
use crate::schedule::hold_scans;
use crate::solve::edges::{closure_edges, odometry_edges, pass_grouped, Edge};
use crate::solve::gnc::{solve, Solution, SolveConfig};

/// A zip solve on its thread.
pub(crate) struct Zipping {
    handle: JoinHandle<(Solution, f64)>,
    /// Set by its thread before it wakes the caller, so a woken caller sees it finished.
    finished: Arc<AtomicBool>,
    /// Its window: keyframes `start..keyframes`, the first held.
    start: usize,
    keyframes: usize,
    /// Keyframes in its solve: the window and the held ends of closures outside it.
    nodes: usize,
    /// The committed closures it was handed, and how many closures were committed when it started.
    closures: Vec<usize>,
    committed: usize,
    /// The adopted full solves when it started: one adopted since covers the closures it had, so it is dropped.
    adopted_solves: usize,
    dispatch_scan: usize,
    estimate_raw_scans: f64,
}

/// What zipping did over a run (diagnostics).
#[derive(Default, Clone, Copy)]
pub struct ZipStats {
    pub dispatched: usize,
    pub adopted: usize,
    pub superseded: usize,
    pub seconds: f64,
    pub slowest_seconds: f64,
}

impl GscPgo {
    /// Zipping's dispatched, adopted and superseded solves and wall seconds (`solve_zip`).
    pub fn zip_stats(&self) -> ZipStats {
        self.zip_stats
    }

    /// Land a due zip solve, then start one for closures no solve has taken yet; returns whether keyframes moved.
    pub(crate) fn zip_step(&mut self) -> bool {
        if !self.config.solve_zip {
            return false;
        }
        let moved = self.land_zip(false);
        if self.zipping.is_none() {
            self.dispatch_zip();
        }
        moved
    }

    /// Adopt the running zip solve if it is due (`now`: whenever it is done, waiting for it).
    pub(crate) fn land_zip(&mut self, now: bool) -> bool {
        let Some(zipping) = &self.zipping else {
            return false;
        };
        let deterministic = self.config.deterministic();
        let due =
            self.advancing_scans >= zipping.dispatch_scan + hold_scans(zipping.estimate_raw_scans);
        if deterministic && !due && !now {
            return false;
        }
        if !zipping.finished.load(Ordering::Acquire)
            && !(now || (deterministic && self.wait_for_due_jobs))
        {
            return false;
        }
        let zipping = self.zipping.take().expect("checked above");
        let (solution, seconds) = zipping.handle.join().expect("zip solve panicked");
        self.zip_stats.seconds += seconds;
        self.zip_stats.slowest_seconds = self.zip_stats.slowest_seconds.max(seconds);
        self.record_job_ratio(
            "zip",
            seconds,
            zipping.estimate_raw_scans,
            vec![
                ("keyframes", zipping.nodes as f64),
                ("closures", zipping.closures.len() as f64),
            ],
        );
        // a full solve adopted since it started already holds every closure it had (and judged them over the whole map)
        if self.adopted_solves != zipping.adopted_solves
            && self.adopted_closures >= zipping.committed
        {
            self.zip_stats.superseded += 1;
            return false;
        }
        // an unconverged zip leaves the map as it is, as an unconverged full solve does; the next full solve holds its closures
        if !solution.converged {
            return false;
        }
        self.adopt_zip(
            zipping.start,
            zipping.keyframes,
            &zipping.closures,
            solution,
        );
        true
    }

    /// Start a zip solve over the stretch with the not-yet-solved closures, when it costs less than a full solve.
    fn dispatch_zip(&mut self) {
        let committed = self.committed_closures.len();
        let fresh_from = self.closures_dispatched.max(self.zip_through);
        if fresh_from >= committed || self.key_poses.len() < 2 {
            return;
        }
        self.zip_through = committed;
        let keyframe_count = self.key_poses.len();
        // the stretch starts at the newest full solve or the fresh loops' newer ends, whichever is older
        let newest_end = (fresh_from..committed)
            .map(|closure_index| {
                let fixed = self.committed_closures.fixed(closure_index);
                fixed.source_id.max(fixed.target_id)
            })
            .min()
            .unwrap_or(keyframe_count);
        let start = self.full_solved_keyframes.min(newest_end).saturating_sub(1);
        if start + 1 >= keyframe_count {
            return;
        }
        // every closure with an end in the window, none a solve rejected; an end before it is held where the map has it
        let inside: Vec<usize> = (0..committed)
            .filter(|&closure_index| {
                let fixed = self.committed_closures.fixed(closure_index);
                fixed.target_id.max(fixed.source_id) >= start
                    && fixed.source_id < keyframe_count
                    && fixed.target_id < keyframe_count
                    && self
                        .committed_closures
                        .weight(closure_index)
                        .partial_cmp(&crate::solve::gnc::KEPT_WEIGHT)
                        .is_none_or(std::cmp::Ordering::is_gt)
            })
            .collect();
        let mut outside: Vec<usize> = inside
            .iter()
            .flat_map(|&closure_index| {
                let fixed = self.committed_closures.fixed(closure_index);
                [fixed.target_id, fixed.source_id]
            })
            .filter(|&keyframe| keyframe < start)
            .collect();
        outside.sort_unstable();
        outside.dedup();
        let all: Vec<usize> = (0..committed).collect();
        let nodes = keyframe_count - start + outside.len();
        let costs = &self.config.deterministic_config;
        let zip_raw = costs.zip_scans_fixed_overhead
            + costs.zip_scans_per_keyframe * nodes as f64
            + costs.zip_scans_per_closure * inside.len() as f64;
        let (full_raw, _) = self.solve_estimate_scans(keyframe_count, &all);
        // only once a full solve would hold the map back longer than the zip
        if hold_scans(zip_raw) >= hold_scans(full_raw) {
            return;
        }
        let config = &self.config;
        let node = |keyframe: usize| match keyframe.checked_sub(start) {
            Some(index) => index,
            None => {
                keyframe_count - start + outside.binary_search(&keyframe).expect("an outside end")
            }
        };
        let shift = |edge: Edge| Edge {
            from: node(edge.from),
            to: node(edge.to),
            ..edge
        };
        let odometry: Vec<Edge> = odometry_edges(&self.key_poses, config)
            .into_iter()
            .filter(|edge| edge.from >= start)
            .map(shift)
            .collect();
        let closures: Vec<Edge> = closure_edges(
            inside
                .iter()
                .map(|&closure_index| self.committed_closures.get(closure_index)),
        )
        .into_iter()
        .map(shift)
        .collect();
        let ends: Vec<(usize, usize)> = inside
            .iter()
            .map(|&closure_index| {
                (
                    self.committed_closures.fixed(closure_index).target_id,
                    self.committed_closures.fixed(closure_index).source_id,
                )
            })
            .collect();
        let closures = pass_grouped(&closures, &ends, config);
        // the window starts where the map has it: the held keyframe and the rest, newer ones riding its correction
        let (rotations, positions): (Vec<_>, Vec<_>) = (start..keyframe_count)
            .chain(outside.iter().copied())
            .map(|keyframe| self.key_poses.global(keyframe))
            .unzip();
        let free: Vec<bool> = (0..nodes)
            .map(|node_index| node_index > 0 && node_index < keyframe_count - start)
            .collect();
        let solve_config = SolveConfig {
            covariance_tip: None,
            gnc_inlier_probability: config.closure_gnc_inlier_probability,
            gnc_mu_growth: config.closure_gnc_mu_growth,
            gnc_max_rounds: config.closure_gnc_max_rounds,
            gnc_relative_cost_tolerance: config.closure_gnc_relative_cost_tolerance,
            gnc_least_start_mu: config.closure_gnc_least_start_mu,
            gnc_least_previous_cost: config.closure_gnc_least_previous_cost,
            gnc_bent_state: config.gnc_bent_state_handling,
            evidence_core: config.odometry_error_estimate_evidence_core,
            learned_evidence: false,
            seed_start: Vec::new(),
            factorization_threads: config.solve_factorization_threads,
            lm_relative_error_tolerance: config.solve_lm_relative_error_tolerance,
            lm_max_iterations: config.solve_lm_max_iterations,
            planar: config.planar_pose_graph,
            trace_probes: config.odometry_error_estimate_trace_probes,
            yaw_min_spread_over_noise: config.world_position_yaw_min_spread_over_noise,
            trace: !config.solve_log_path.is_empty(),
        };
        let finished = Arc::new(AtomicBool::new(false));
        let finished_flag = finished.clone();
        let wake = self.fast_mode_wake();
        let handle = std::thread::Builder::new()
            .name("gsc-zip".into())
            .spawn(move || {
                let started = std::time::Instant::now();
                let solution = solve(
                    &rotations,
                    &positions,
                    &free,
                    &odometry,
                    &closures,
                    &solve_config,
                );
                let seconds = started.elapsed().as_secs_f64();
                finished_flag.store(true, Ordering::Release);
                if let Some(wake) = wake {
                    wake();
                }
                (solution, seconds)
            })
            .expect("spawn zip thread");
        self.zip_stats.dispatched += 1;
        self.zipping = Some(Zipping {
            handle,
            finished,
            start,
            keyframes: keyframe_count,
            nodes,
            closures: inside,
            committed,
            adopted_solves: self.adopted_solves,
            dispatch_scan: self.advancing_scans,
            estimate_raw_scans: zip_raw,
        });
    }

    /// Adopt a zip solve: the window takes its poses and newer keyframes ride its newest keyframe's correction.
    fn adopt_zip(
        &mut self,
        start: usize,
        keyframe_count: usize,
        closures: &[usize],
        solution: Solution,
    ) {
        let (mut rotations, mut positions): (Vec<_>, Vec<_>) = (0..start)
            .map(|keyframe| self.key_poses.global(keyframe))
            .unzip();
        rotations.extend_from_slice(&solution.rotations[..keyframe_count - start]);
        positions.extend_from_slice(&solution.positions[..keyframe_count - start]);
        let newest = self.key_poses.fixed(keyframe_count - 1);
        self.rotation_offset = mat3::mat_mul(
            &rotations[keyframe_count - 1],
            &mat3::transpose(&newest.rotation_local),
        );
        self.translation_offset = mat3::sub(
            &positions[keyframe_count - 1],
            &mat3::mat_vec(&self.rotation_offset, &newest.translation_local),
        );
        self.key_poses.adopt(
            Arc::new(crate::store::SolvedPoses {
                rotations,
                positions,
            }),
            self.rotation_offset,
            self.translation_offset,
        );
        let mut weights: Vec<f64> = (0..self.committed_closures.len())
            .map(|closure_index| self.committed_closures.weight(closure_index))
            .collect();
        for (&closure_index, &weight) in closures.iter().zip(&solution.closure_weights) {
            if !weights[closure_index].is_nan() {
                continue;
            }
            // only a loop the stretch takes counts; one it can't absorb (a big loop) is left to GNC, never rejected here
            if weight <= crate::solve::gnc::KEPT_WEIGHT {
                continue;
            }
            weights[closure_index] = weight;
            let fixed = *self.committed_closures.fixed(closure_index);
            self.push_edge(
                fixed.source_id,
                fixed.target_id,
                ClosureEdgeState::Accepted,
                fixed.fit_confidence,
                fixed.yank_stdevs,
            );
            self.push_edge(
                fixed.source_id,
                fixed.target_id,
                ClosureEdgeState::Applied,
                fixed.fit_confidence,
                fixed.yank_stdevs,
            );
        }
        self.committed_closures.adopt(Arc::new(weights));
        self.graph_version += 1;
        self.zip_stats.adopted += 1;
    }
}
