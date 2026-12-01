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

//! When a solve starts (`update`), what it is handed (`dispatch_solve`), and the end-of-data settle (`finish`); each
//! solve runs on its own thread.

use crate::schedule::hold_scans;

use std::thread::JoinHandle;

use crate::gsc_pgo::GscPgo;
use crate::mat3;
use crate::solve::edges::{closure_edges, odometry_edges, pass_grouped};
use crate::solve::gnc::{solve, Solution, SolveConfig};
use crate::solve::landmarks::LandmarkSighting;
use crate::solve::solve_log::{solve_log_path, wall_time};
use crate::solve::world_positions::{solve_with_priors, PositionPrior};

// ---- the pose graph GSC keeps, re-solved on a background thread whenever closures arrive ----

/// A background pose-graph solve over the first `keyframes` keyframes (all but 0 free) and `closures_dispatched` closures.
pub(crate) struct Solving {
    pub(crate) handle: JoinHandle<(Solution, f64, Vec<u64>)>,
    pub(crate) keyframes: usize,
    /// Closures it was handed, and how many of them the newest adopted solve had rejected (its estimate's inputs).
    pub(crate) closures: usize,
    pub(crate) rejected: usize,
    pub(crate) previous_gnc_rounds: usize,
    pub(crate) schedule: SolveSchedule,
    /// What the solve was handed, only when `GSC_SOLVE_LOG` is set.
    pub(crate) dispatched: Option<SolveDispatch>,
}

/// A solve's inputs for the solve log.
pub(crate) struct SolveDispatch {
    pub(crate) keyframe_time: f64,
    pub(crate) wall_time: f64,
    /// Closures in this solve, and in the solve before it (the rest are new to this one).
    pub(crate) closures: usize,
    pub(crate) closures_before: usize,
    /// The adopted solve (`adopted_solves`) whose map seeded this one, whether it measured the learned evidence, and
    /// its position priors and landmark sightings: what an offline re-solve (`final_cost_check`) cannot rebuild itself.
    pub(crate) seed_adopted: usize,
    pub(crate) learned_evidence: bool,
    pub(crate) priors: usize,
    pub(crate) sightings: usize,
    /// The stated odometry error estimate its odometry edges were weighed with (it follows the lidar range).
    pub(crate) odometry_error_estimate: crate::odometry_error_estimate::lidar_range::OdometryErrorEstimate,
}

/// When a solve was dispatched, its estimated cost and when it was seen finished (scans).
#[derive(Clone, Copy)]
pub(crate) struct SolveSchedule {
    pub(crate) dispatch_scan: usize,
    pub(crate) estimate_scans: usize,
    /// The estimate before rounding up (scans).
    pub(crate) estimate_raw_scans: f64,
    pub(crate) finished_scan: Option<usize>,
    pub(crate) dispatch_time: f64,
    pub(crate) due_time: Option<f64>,
    /// It took longer than the data time its estimate spanned (live, it would have been adopted late).
    pub(crate) overshoot: bool,
}

impl SolveSchedule {
    pub(crate) fn due_scan(&self) -> usize {
        self.dispatch_scan + self.estimate_scans
    }
}

impl GscPgo {
    /// Half the sum of squared whitened residuals of the newest applied solve (how much its constraints conflict).
    pub fn graph_error(&self) -> f64 {
        self.graph_error
    }
    pub fn committed_closures(&self) -> &crate::store::Closures {
        &self.committed_closures
    }
    /// `update`, but waiting for the running solve once its hold passes, so a replay gives the same graph on any machine.
    pub fn wait_for_due_solve(&mut self) -> bool {
        self.track_solve();
        let due = self.config.deterministic()
            && self
                .solving
                .as_ref()
                .is_some_and(|solving| self.scans_seen >= solving.schedule.due_scan());
        if due {
            self.adopt(true)
        } else {
            self.update()
        }
    }
    /// `update`, but waiting for the running solve to finish first, whatever its hold.
    pub fn wait_for_solve(&mut self) -> bool {
        self.adopt(true)
    }
    /// Solves that took longer than the data time their estimate spanned (`SolveSchedule::overshoot`).
    pub fn solve_overshoots(&self) -> usize {
        self.solve_overshoots
    }
    /// Note the scan the running solve was first seen finished at.
    pub(crate) fn track_solve(&mut self) {
        let scans = self.scans_seen;
        if let Some(solving) = self.solving.as_mut() {
            if solving.schedule.finished_scan.is_none() && solving.handle.is_finished() {
                solving.schedule.finished_scan = Some(scans);
            }
        }
    }
    /// A solve's cost in scans (raw, held) from its node count, closures (committed indices), rejected count and GNC rounds.
    /// Rounds: each GNC round is one more weighted Levenberg-Marquardt solve of the same graph, so the cost is
    /// (1 + rounds) solves; the rounds it will take are not known at dispatch, so it takes the newest adopted solve's
    /// (the same closures but the new ones, decided by the same rule). Before any adopted solve: 0, the solve without GNC
    /// (a first solve's closures are rarely past the cutoff); an underestimate there is an overshoot the fit rule counts.
    fn solve_estimate_scans(&self, keyframes: usize, closure_index: &[usize]) -> (f64, usize) {
        let config = &self.config;
        let closures = closure_index.len() as f64;
        // a closure no solve has judged yet has a NaN weight, so it is not counted
        let rejected = closure_index
            .iter()
            .filter(|&&i| self.committed_closures.weight(i) <= 0.5)
            .count() as f64;
        let d = &config.deterministic_config;
        let estimate_raw_scans = if closure_index.is_empty() {
            d.solve_closure_free_scans_scale * (keyframes as f64).powf(d.solve_closure_free_keyframe_power)
        } else {
            d.solve_scans_scale
                * (keyframes as f64).powf(d.solve_keyframe_power)
                * (1.0 + closures).powf(d.solve_closure_power)
                * (1.0 + rejected).powf(d.solve_rejected_power)
                * (1.0 + self.last_gnc_rounds as f64)
        };
        (estimate_raw_scans, hold_scans(estimate_raw_scans))
    }
    /// The running solve's keyframe count and free keyframe count when it started, if one is running.
    pub fn solve_started(&self) -> Option<(usize, usize)> {
        self.solving
            .as_ref()
            .map(|s| (s.keyframes, s.keyframes - 1))
    }
    /// Call `solved` (from the solve's thread) whenever a solve finishes, so a caller can sleep until then.
    pub fn notify_when_solved(&mut self, solved: impl Fn() + Send + Sync + 'static) {
        self.solved = Some(std::sync::Arc::new(solved));
    }
    pub(crate) fn adopt(&mut self, ready: bool) -> bool {
        self.new_closure = false;
        let mut moved = std::mem::take(&mut self.adopted_since_update) | self.step_adoption(false);
        moved |= ready && self.apply_solve();
        if self.solving.is_none() && self.unsolved() {
            self.dispatch_solve();
        }
        moved
    }
    /// Whether the solve has nothing left to do: none running, no merge out, nothing arrived since the newest solve.
    pub fn solve_idle(&self) -> bool {
        self.solving.is_none() && !self.adoption_busy() && !self.unsolved()
    }
    /// Whether a closure or a world position arrived after the newest solve started.
    pub(crate) fn unsolved(&self) -> bool {
        // nothing to solve before the first keyframe (a fix or sighting can arrive before it)
        !self.key_poses.is_empty()
            && (self.committed_closures.len() > self.closures_dispatched
                || self.world_positions.len() > self.world_positions_dispatched
                || self.landmark_sightings.len() > self.landmark_sightings_dispatched
                || self.landmark_sighting_replaced
                || self.evidence_solve_due)
    }

    /// Adopt solves until every closure, position and sighting has been through one.
    pub(crate) fn settle(&mut self) -> bool {
        let mut moved = false;
        loop {
            moved |= self.apply_solve();
            if !self.unsolved() {
                return moved;
            }
            self.dispatch_solve();
        }
    }
    /// Start one solve of every committed closure from the odometry, so GNC judges each afresh from the dead-reckoned chain.
    fn dispatch_solve(&mut self) {
        let n = self.key_poses.len();
        let config = &self.config;
        let closure_count = self.committed_closures.len();
        // simplified (`graph_simplify`): the solve's nodes are the kept keyframes then the frontier; else every keyframe
        let simplified = self.simplifying();
        let node_keyframes: Vec<usize> = if simplified {
            let simplify = &self.simplify;
            (0..simplify.kept.len())
                .map(|i| simplify.kept[i])
                .chain(simplify.decided()..n)
                .collect()
        } else {
            (0..n).collect()
        };
        let m = node_keyframes.len();
        let (closure_index, closures): (Vec<usize>, Vec<_>) = if simplified {
            self.simplify
                .closures(&self.committed_closures, closure_count, config)
                .into_iter()
                .unzip()
        } else {
            ((0..closure_count).collect(), closure_edges(self.committed_closures.iter()))
        };
        // pass groups by keyframe (a simplified solve's node ids are not keyframes)
        let ends: Vec<(usize, usize)> = closure_index
            .iter()
            .map(|&i| (self.committed_closures.fixed(i).target_id, self.committed_closures.fixed(i).source_id))
            .collect();
        let closures = pass_grouped(&closures, &ends, config);
        // `closure_noise_from_pass_mates`: the committed closures measure the variance their fits' covariances miss
        let closures = if config.closure_noise_from_pass_mates {
            let list: Vec<_> = (0..closure_count)
                .map(|i| {
                    let c = self.committed_closures.fixed(i);
                    (c.target_id, c.source_id, c.rotation_offset, c.translation_offset, c.noise.covariance)
                })
                .collect();
            let (scale, pairs) = crate::solve::loop_error::loop_error_variance_scale(
                &list,
                |k| {
                    let key = self.key_poses.fixed(k);
                    (key.rotation_local, key.translation_local)
                },
                2 * config.target_half_range(1),
            );
            eprintln!(
                "gsc_pgo: closure noise rotation x{:.1} translation x{:.1} from {pairs} pass-mate pairs ({closure_count} closures)",
                scale[0], scale[1]
            );
            closures.iter().map(|e| crate::solve::loop_error::scaled_components(e, scale)).collect()
        } else {
            closures
        };
        // keyframe 0 pins the map; the rest start from the odometry, riding its correction
        let free: Vec<bool> = (0..m).map(|k| k > 0).collect();
        let pinned = &self.key_poses.get(0);
        let offset_rotation = mat3::mat_mul(
            &pinned.rotation_global,
            &mat3::transpose(&pinned.rotation_local),
        );
        let offset_translation = mat3::sub(
            &pinned.translation_global,
            &mat3::mat_vec(&offset_rotation, &pinned.translation_local),
        );
        let (mut rotations, mut positions) = (Vec::with_capacity(m), Vec::with_capacity(m));
        rotations.push(pinned.rotation_global);
        positions.push(pinned.translation_global);
        for &k in &node_keyframes[1..] {
            let key_pose = self.key_poses.fixed(k);
            rotations.push(mat3::mat_mul(&offset_rotation, &key_pose.rotation_local));
            positions.push(mat3::add(
                &mat3::mat_vec(&offset_rotation, &key_pose.translation_local),
                &offset_translation,
            ));
        }
        // every odometry edge and closure has an end past keyframe 0, so all of them are in
        let solve_error_estimate = self.odometry_error_estimate();
        let (odometry, priors, sightings, landmark_ids) = if simplified {
            let odometry = self
                .simplify
                .odometry(&self.key_poses, n)
                .iter()
                .map(|e| e.edge(config, solve_error_estimate))
                .collect();
            // a prior on a removed keyframe moves to its node, its lever carried through the offset
            let priors = self
                .position_priors()
                .into_iter()
                .map(|prior| {
                    let (node, offset) = self.simplify.place(prior.keyframe);
                    PositionPrior {
                        keyframe: node,
                        lever: mat3::add(&mat3::mat_vec(&offset.0, &prior.lever), &offset.1),
                        ..prior
                    }
                })
                .collect();
            // a sighting moves to its keyframe's node only when that keyframe is the node (its information is body-frame)
            let (sightings, landmark_ids) = self.sightings();
            let sightings = sightings
                .into_iter()
                .filter_map(|sighting| {
                    let (node, offset) = self.simplify.place(sighting.keyframe);
                    (offset.1 == [0.0; 3] && offset.0 == mat3::identity())
                        .then_some(LandmarkSighting { keyframe: node, ..sighting })
                })
                .collect();
            (odometry, priors, sightings, landmark_ids)
        } else {
            let (sightings, landmark_ids) = self.sightings();
            (
                odometry_edges(&self.key_poses, config, solve_error_estimate),
                self.position_priors(),
                sightings,
                landmark_ids,
            )
        };
        let solve_config = SolveConfig {
            gnc_inlier_probability: config.closure_gnc_inlier_probability,
            gnc_bent_state: config.gnc_bent_state_handling,
            gnc_geman_mcclure: config.closure_gnc_geman_mcclure,
            evidence_core: config.odometry_error_estimate_evidence_core,
            // the learned estimate's evidence only in `finish`'s last solve
            learned_evidence: config.learned_odometry_error_estimate_from_closures
                && self.learned_evidence_requested,
            // or from the accepted graph (newer keyframes riding its correction), where it already fits
            seed_start: if config.solve_seed_from_accepted {
                node_keyframes.iter().map(|&k| self.key_poses.global(k)).collect()
            } else {
                Vec::new()
            },
            seed_closure_weights: if config.solve_seed_gnc_verdicts {
                closure_index.iter().map(|&i| self.committed_closures.weight(i)).collect()
            } else {
                Vec::new()
            },
            factorization_threads: config.solve_factorization_threads,
            lm_relative_error_tolerance: config.solve_lm_relative_error_tolerance,
            lm_max_iterations: config.solve_lm_max_iterations,
            planar: config.planar_pose_graph,
            landmark_warm_start_xy_variance_scale: config.landmark_warm_start_xy_variance_scale,
            landmark_warm_start_xy_variance_ladder: config.landmark_warm_start_xy_variance_ladder,
        };
        let (solve_config_learned_evidence, prior_count, sighting_count) =
            (solve_config.learned_evidence, priors.len(), sightings.len());
        let (estimate_raw_scans, estimate_scans) = self.solve_estimate_scans(m, &closure_index);
        let handed = (
            closure_index.len(),
            closure_index.iter().filter(|&&i| self.committed_closures.weight(i) <= 0.5).count(),
        );
        // a simplified solve's nodes expand back to every keyframe (and its closures to every committed one) on its thread
        let expansion = simplified.then(|| crate::solve::graph_simplify::Expansion {
            placements: self.simplify.placements.clone(),
            key_poses: self.key_poses.clone(),
            kept: self.simplify.kept.len(),
            keyframes: n,
            closure_index,
            closures: self.committed_closures.clone(),
            closure_count,
        });
        self.simplify.last_solve = (m, closures.len());
        let solved = self.solved.clone();
        let closures_before = self.closures_dispatched;
        let handle = std::thread::Builder::new()
            .name("gsc-pose-graph".into())
            .spawn(move || {
                let started = std::time::Instant::now();
                let solution = if priors.is_empty() && sightings.is_empty() {
                    solve(
                        &rotations,
                        &positions,
                        &free,
                        &odometry,
                        &closures,
                        &solve_config,
                    )
                } else {
                    solve_with_priors(
                        &rotations,
                        &positions,
                        &free,
                        &odometry,
                        &closures,
                        &priors,
                        &sightings,
                        &solve_config,
                    )
                };
                let solution = match &expansion {
                    Some(expansion) => expansion.expand(solution),
                    None => solution,
                };
                let seconds = started.elapsed().as_secs_f64();
                if let Some(solved) = solved {
                    solved();
                }
                (solution, seconds, landmark_ids)
            })
            .expect("spawn pose graph thread");
        self.closures_dispatched = self.committed_closures.len();
        self.world_positions_dispatched = self.world_positions.len();
        self.landmark_sightings_dispatched = self.landmark_sightings.len();
        self.landmark_sighting_replaced = false;
        self.evidence_solve_due = false;
        let dispatched = solve_log_path().map(|_| SolveDispatch {
            keyframe_time: self.key_poses.fixed(n - 1).time,
            wall_time: wall_time(),
            closures: self.closures_dispatched,
            closures_before,
            seed_adopted: self.adopted_solves,
            learned_evidence: solve_config_learned_evidence,
            priors: prior_count,
            sightings: sighting_count,
            odometry_error_estimate: self.config_odometry_error_estimate(),
        });
        self.solving = Some(Solving {
            handle,
            keyframes: n,
            closures: handed.0,
            rejected: handed.1,
            previous_gnc_rounds: self.last_gnc_rounds,
            schedule: SolveSchedule {
                dispatch_scan: self.scans_seen,
                estimate_scans,
                estimate_raw_scans,
                finished_scan: None,
                dispatch_time: self.scan_time,
                due_time: None,
                overshoot: false,
            },
            dispatched,
        });
    }
}
