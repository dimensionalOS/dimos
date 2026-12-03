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

//! The medium-loop buffer (`closure_medium_buffer`): GNC only hears of the loops the yank gate passes, so a right loop
//! the gate prices against a graph that has not been corrected yet is lost. A yank-rejected loop whose single scan
//! reached `closure_medium_fraction` of its bar is held instead; when a loop passes the gate in its group, the held
//! loop's yank is priced again against the graph as that loop corrects it, and one now past its bar goes to GNC.
//! Held loops are kept for the run (a measurement and a few 3x3s each; a group can be revisited at any time).

use crate::config::Config;
use crate::diagnostics::{ClosureCandidateDiag, ClosureEdgeState};
use crate::mat3::{self, Mat3, Vec3};
use crate::solve::Noise;
use crate::state::GscPgo;
use crate::store::KeyFrames;

/// A held medium loop: what committing it needs, and what its yank gate priced it with.
#[derive(Clone, Debug)]
pub(crate) struct HeldLoop {
    /// Its record in `closure_diagnostics`.
    pub(crate) diagnostic: usize,
    /// Its index among the loops the gate judged (`MediumBuffer::join`).
    pub(crate) judged: usize,
    pub(crate) source_id: usize,
    pub(crate) target_id: usize,
    /// The single fit's measurement (rotation, translation, score, noise), as `ClosureSearchResult::accepted`.
    pub(crate) measurement: (Mat3, Vec3, f64, Noise),
    /// Its innovation (m, world axes) and the yank's covariance (graph's plus the closure's translation, m²).
    pub(crate) innovation: Vec3,
    pub(crate) covariance: Mat3,
    /// Its single scan's evidence (nats), keep rate and confidence.
    pub(crate) evidence: f64,
    pub(crate) keep_rate: f64,
    pub(crate) confidence: f64,
}

/// The loops the yank gate judged, grouped by where they are along the odometry, and the medium loops held among them.
#[derive(Default)]
pub struct MediumBuffer {
    /// Each keyframe's odometry path length from the first (m), grown as loops reach new keyframes.
    arc: Vec<f64>,
    /// Every judged loop's source and target path length (m), and its group (union-find parent).
    ends: Vec<(f64, f64)>,
    parent: Vec<usize>,
    held: Vec<HeldLoop>,
    pub(crate) held_total: usize,
    pub(crate) released_total: usize,
    /// Wall seconds in the buffer (diagnostics only; no decision reads it).
    pub(crate) seconds: f64,
}

impl MediumBuffer {
    /// Keyframe `k`'s odometry path length from the first keyframe (m).
    fn arc_of(&mut self, key_poses: &KeyFrames, k: usize) -> f64 {
        while self.arc.len() <= k {
            let next = self.arc.len();
            let step = match next {
                0 => 0.0,
                _ => mat3::norm(&mat3::sub(&key_poses.fixed(next).translation_local, &key_poses.fixed(next - 1).translation_local)),
            };
            self.arc.push(self.arc.last().copied().unwrap_or(0.0) + step);
        }
        self.arc[k]
    }
    fn root(&mut self, mut i: usize) -> usize {
        while self.parent[i] != i {
            self.parent[i] = self.parent[self.parent[i]];
            i = self.parent[i];
        }
        i
    }
    /// Add a judged loop by its source's and target's path lengths (m), in the group of every loop whose sources and
    /// targets are each within `reach` (m, the mean scan reach: the span over which two keyframes see the same place);
    /// its index.
    pub(crate) fn join(&mut self, source_arc: f64, target_arc: f64, reach: f64) -> usize {
        let index = self.ends.len();
        self.ends.push((source_arc, target_arc));
        self.parent.push(index);
        for other in 0..index {
            let (source, target) = self.ends[other];
            if (source - source_arc).abs() < reach && (target - target_arc).abs() < reach {
                let (a, b) = (self.root(other), self.root(index));
                self.parent[a] = b;
            }
        }
        index
    }
    pub(crate) fn hold(&mut self, held: HeldLoop) {
        self.held_total += 1;
        self.held.push(held);
    }
    /// The held loops in judged loop `passing`'s group that its `innovation` (m) puts past their bar, each with its yank
    /// (stdevs) against the graph as `passing` corrects it: the held loop's innovation minus the passing one's, in the
    /// held loop's own yank covariance, priced as the gate prices a yank (`yank_gate::place_cost`) at its keep rate.
    pub(crate) fn release(&mut self, passing: usize, innovation: &Vec3, config: &Config) -> Vec<(HeldLoop, f64)> {
        let group = self.root(passing);
        let mut released = Vec::new();
        for held in std::mem::take(&mut self.held) {
            let z = crate::yank_gate::yank_stdevs(&mat3::sub(&held.innovation, innovation), &held.covariance);
            let bar = crate::yank_gate::place_cost(config, z, held.keep_rate);
            if self.root(held.judged) == group && (bar <= 0.0 || held.evidence >= bar) {
                released.push((held, z));
            } else {
                self.held.push(held);
            }
        }
        self.released_total += released.len();
        released
    }
}

impl GscPgo {
    /// The medium-loop buffer's held loops, released loops, loops still held, and wall seconds (`closure_medium_buffer`).
    pub fn medium_buffer_stats(&self) -> (usize, usize, usize, f64) {
        let buffer = &self.medium_buffer;
        (buffer.held_total, buffer.released_total, buffer.held.len(), buffer.seconds)
    }
    /// A finished search's loop through the medium-loop buffer, before `record_search` keeps `diag`: a loop the yank
    /// gate judged joins its group; a medium one (`medium`, its measurement) is held; a passing one returns the held
    /// loops it releases, each with its new yank.
    pub(crate) fn medium_buffer_admit(
        &mut self,
        diag: &mut ClosureCandidateDiag,
        medium: Option<(Mat3, Vec3, f64, Noise)>,
    ) -> Vec<(HeldLoop, f64)> {
        let passed = diag.outcome == "accepted";
        if !(passed || diag.outcome == "yank_confidence_reject") || !diag.innovation.iter().all(|x| x.is_finite()) {
            return Vec::new();
        }
        let started = std::time::Instant::now();
        let reach = self.mean_reach();
        let target_id = diag.target_id as usize;
        let buffer = &mut self.medium_buffer;
        let source_arc = buffer.arc_of(&self.key_poses, diag.source_id);
        let target_arc = buffer.arc_of(&self.key_poses, target_id);
        let judged = buffer.join(source_arc, target_arc, reach);
        let released = if passed {
            buffer.release(judged, &diag.innovation, &self.config)
        } else {
            if let Some(measurement) = medium {
                buffer.hold(HeldLoop {
                    diagnostic: self.closure_diagnostics.len(),
                    judged,
                    source_id: diag.source_id,
                    target_id,
                    measurement,
                    innovation: diag.innovation,
                    covariance: mat3::add_mat(&diag.innovation_covariance, &diag.closure_translation_covariance),
                    evidence: diag.likelihood_ratio.max(0.0),
                    keep_rate: diag.keep_rate,
                    confidence: diag.confidence,
                });
                diag.medium_held = true;
            }
            Vec::new()
        };
        buffer.seconds += started.elapsed().as_secs_f64();
        released
    }
    /// Commit a released medium loop like any closure that passed the gate, at the yank it was released at.
    pub(crate) fn commit_released(&mut self, (held, yank_stdevs): (HeldLoop, f64)) {
        let record = &mut self.closure_diagnostics[held.diagnostic];
        record.medium_released = true;
        record.medium_release_yank_stdevs = yank_stdevs;
        let confidence = held.confidence.clamp(0.0, 1.0);
        self.push_edge(held.source_id, held.target_id, ClosureEdgeState::Committed, confidence, yank_stdevs);
        self.committed_stats = Some((confidence, yank_stdevs));
        let (rotation, translation, score, noise) = held.measurement;
        self.commit_closure_with_noise(held.source_id, held.target_id, rotation, translation, score, noise);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::closure_check::ClosureSearchResult;
    use crate::state::TimingStats;
    use crate::store::KeyFixed;
    use std::sync::Arc;

    fn held(judged: usize, innovation: Vec3, evidence: f64) -> HeldLoop {
        HeldLoop {
            diagnostic: judged,
            judged,
            source_id: 0,
            target_id: 0,
            measurement: (mat3::identity(), [0.0; 3], 0.01, Noise::isotropic(0.01).unwrap()),
            innovation,
            covariance: mat3::identity(),
            evidence,
            keep_rate: 0.5,
            confidence: 0.9,
        }
    }

    /// Loops join a group when their sources and their targets are each within reach, and groups chain through loops.
    #[test]
    fn loops_group_by_sources_and_targets_within_reach() {
        let mut buffer = MediumBuffer::default();
        let a = buffer.join(10.0, 100.0, 2.0);
        let far_target = buffer.join(11.0, 105.0, 2.0);
        let b = buffer.join(11.5, 101.5, 2.0);
        let chained = buffer.join(13.0, 103.0, 2.0);
        assert_eq!(buffer.root(a), buffer.root(b));
        assert_eq!(buffer.root(a), buffer.root(chained));
        assert_ne!(buffer.root(a), buffer.root(far_target));
    }

    /// A passing loop releases the held loops of its group whose yank it explains (z²/2 at keep rate 1/2 under their
    /// evidence), and keeps the rest held: one it does not explain, and one in another group.
    #[test]
    fn a_passing_loop_releases_only_held_loops_of_its_group_it_explains() {
        let config = Config::default();
        let mut buffer = MediumBuffer::default();
        let explained = buffer.join(10.0, 100.0, 2.0);
        let unexplained = buffer.join(10.5, 100.5, 2.0);
        let elsewhere = buffer.join(50.0, 300.0, 2.0);
        // each held at a 5 sd yank (bar 12.5 nats) with 3 nats of evidence: rejected, ratio 0.24
        buffer.hold(held(explained, [5.0, 0.0, 0.0], 3.0));
        buffer.hold(held(unexplained, [-5.0, 0.0, 0.0], 3.0));
        buffer.hold(held(elsewhere, [5.0, 0.0, 0.0], 3.0));
        let passing = buffer.join(11.0, 101.0, 2.0);
        // the passing loop asks for 4.5 m of the same correction: the explained loop is 0.5 sd off it (bar 0.125)
        let released = buffer.release(passing, &[4.5, 0.0, 0.0], &config);
        assert_eq!(released.len(), 1);
        assert_eq!(released[0].0.judged, explained);
        assert!((released[0].1 - 0.5).abs() < 1e-12);
        assert_eq!((buffer.held_total, buffer.released_total, buffer.held.len()), (3, 1, 2));
        // a loop that passes elsewhere releases the loop held there
        let there = buffer.join(50.5, 300.5, 2.0);
        assert_eq!(buffer.release(there, &[5.0, 0.0, 0.0], &config)[0].0.judged, elsewhere);
        assert_eq!(buffer.held.len(), 1);
    }

    /// Through `finish_closure_search`: a medium yank reject is held (not committed), and the passing loop that lands in
    /// its group commits it after itself, marking its diagnostics; with the buffer off the same loop is dropped.
    #[test]
    fn a_held_loop_is_committed_after_the_passing_loop_that_releases_it() {
        let run = |on: bool| {
            let mut pgo = GscPgo::new(Config { closure_medium_buffer: on, ..Config::default() });
            for k in 0..40 {
                pgo.key_poses.push(KeyFixed::new(
                    mat3::identity(),
                    [k as f64, 0.0, 0.0],
                    k as f64,
                    None,
                    Arc::new(crate::candidates::similarity_discovery::Descriptor::empty()),
                ));
            }
            let measurement = (mat3::identity(), [0.0; 3], 0.01, Noise::isotropic(0.01).unwrap());
            let result = |outcome: &'static str, source: usize, innovation: Vec3| {
                let mut diag = ClosureCandidateDiag::new(source, source as f64, [source as f64, 0.0, 0.0]);
                diag.outcome = outcome;
                diag.target_id = 2;
                diag.innovation = innovation;
                diag.innovation_covariance = mat3::identity();
                diag.closure_translation_covariance = [[0.0; 3]; 3];
                diag.likelihood_ratio = 3.0;
                diag.keep_rate = 0.5;
                diag.confidence = 1.0 - (-3.0f64).exp();
                let passed = outcome == "accepted";
                ClosureSearchResult {
                    diag,
                    accepted: passed.then_some(measurement),
                    medium: (!passed).then_some(measurement),
                    rejected_measurement: None,
                    timing: TimingStats::default(),
                }
            };
            pgo.finish_closure_search(result("yank_confidence_reject", 30, [5.0, 0.0, 0.0]));
            assert_eq!(pgo.committed_closures.len(), 0);
            pgo.finish_closure_search(result("accepted", 31, [4.5, 0.0, 0.0]));
            pgo
        };
        let pgo = run(true);
        assert_eq!(pgo.committed_closures.len(), 2);
        assert_eq!(pgo.committed_closures.fixed(1).source_id, 30);
        assert!((pgo.committed_closures.fixed(1).yank_stdevs - 0.5).abs() < 1e-12);
        let held = &pgo.closure_diagnostics[0];
        assert!(held.medium_held && held.medium_released && held.outcome == "yank_confidence_reject");
        let (held_total, released_total, still_held, _) = pgo.medium_buffer_stats();
        assert_eq!((held_total, released_total, still_held), (1, 1, 0));
        let off = run(false);
        assert_eq!(off.committed_closures.len(), 1);
        assert!(!off.closure_diagnostics[0].medium_held);
    }
}
