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

//! Stage 2, finding candidates: the newest keyframe's place match (scan context, else the nearest keyframe by position)
//! becomes the waiting proposal; a rejected match's next alternative is offered again.

use crate::candidates::landmark_proposal::LandmarkPair;
use crate::candidates::similarity_discovery;
use crate::config::ClosureSources;
use crate::diagnostics::ClosureCandidateDiag;
use crate::mat3;
use crate::state::GscPgo;

/// A keyframe through stages 1 and 2 awaiting the search thread: target, scan-context column shift, cosine distance (lower = better).
pub struct ClosureProposal {
    pub(crate) diag: ClosureCandidateDiag,
    pub(crate) target_idx: usize,
    pub(crate) sector_shift: i32,
    pub(crate) similarity: f32,
    /// Every earlier keyframe's ring-key distance (the top k in order), for the search's look-alike count.
    pub(crate) ranked: Vec<(f32, usize)>,
    /// The keyframe's other scan-context matches still untried (distance, index, shift), and the tries so far.
    pub(crate) alternatives: Vec<(f32, usize, i32)>,
    pub(crate) tries: usize,
    /// A landmark seen from both keyframes (`inputs_only`), which seeds the ICP instead of a place match.
    pub(crate) landmark_pair: Option<LandmarkPair>,
}

impl GscPgo {
    /// Stages 1 and 2 for the newest keyframe: it becomes the waiting proposal if its match beats the waiting one (loser: "outranked").
    pub fn propose_closure(&mut self) {
        let started = std::time::Instant::now();
        self.propose();
        self.timing.propose_s += started.elapsed().as_secs_f64();
    }
    fn propose(&mut self) {
        if self.config.closure_sources == ClosureSources::InputsOnly {
            self.propose_from_landmarks();
            return;
        }
        // nothing to close onto until a keyframe exists whose submap leaves out this one's scan
        if self.key_poses.is_empty() || self.newest_closure_target() == 0 {
            return;
        }
        let cur_idx = self.key_poses.len() - 1;
        // an older keyframe's waiting proposal is dropped (recorded "stale"), not queued
        if let Some(stale) = self
            .waiting_proposal
            .take_if(|waiting| waiting.diag.source_id < cur_idx)
        {
            let mut diag = stale.diag;
            diag.outcome = "stale";
            self.record_search(diag);
        }
        let current = &self.key_poses.get(cur_idx);
        let mut diag = ClosureCandidateDiag::new(cur_idx, current.time, current.translation_global);

        // stage 1, universal uniqueness: a scan whose structure barely fills the descriptor can't place itself
        let descriptor = self.key_poses.descriptor(cur_idx);
        if !descriptor.is_empty() {
            diag.descriptor_occupancy =
                similarity_discovery::descriptor_occupancy(&descriptor) as i32;
            if diag.descriptor_occupancy < self.config.closure_min_occupancy {
                diag.outcome = "low_occupancy";
                self.record_search(diag);
                return;
            }
        }

        // stage 2, similarity discovery: scan context, else the nearest past keyframe by position
        let t0 = std::time::Instant::now();
        let (scan_context_target, sector_shift, sc_best, sc_second, ranked, alternatives) =
            self.search_by_scan_context();
        let lookup_s = t0.elapsed().as_secs_f64();
        self.timing.scan_context_s += lookup_s;
        diag.cost_lookup_s = lookup_s;
        diag.speed_mps = self.recent_speed();
        diag.scan_index_proposed = self.scans_seen;
        diag.from_scan_context = scan_context_target.is_some();
        let Some(target_idx) = scan_context_target.or_else(|| self.search_by_position()) else {
            diag.outcome = "no_candidate";
            self.record_search(diag);
            return;
        };
        diag.target_id = target_idx as i64;
        diag.target_time = self.key_poses.fixed(target_idx).time;
        diag.target_xyz = self.key_poses.position(target_idx);
        diag.candidate_distance = mat3::norm(&mat3::sub(&diag.source_xyz, &diag.target_xyz));
        if diag.from_scan_context && sc_second > 1e-6 {
            diag.scan_context_best = sc_best;
            diag.scan_context_second = sc_second;
            diag.lowe_ratio = sc_best / sc_second;
        }
        // a position-only candidate ranks below any scan-context match (cosine distance is at most 2)
        let similarity = if diag.from_scan_context { sc_best } else { 2.0 };
        let proposal = ClosureProposal {
            diag,
            target_idx,
            sector_shift,
            similarity,
            ranked,
            alternatives,
            tries: 0,
            landmark_pair: None,
        };
        self.offer_proposal(proposal);
    }

    /// Make `proposal` the waiting one if its match beats the one already waiting; the loser is recorded as "outranked".
    pub(crate) fn offer_proposal(&mut self, proposal: ClosureProposal) {
        let (winner, loser) = match self.waiting_proposal.take() {
            None => (proposal, None),
            Some(waiting) if waiting.similarity <= proposal.similarity => (waiting, Some(proposal)),
            Some(waiting) => (proposal, Some(waiting)),
        };
        self.waiting_proposal = Some(winner);
        let Some(loser) = loser else {
            return;
        };
        let mut diag = loser.diag;
        diag.outcome = "outranked";
        self.record_search(diag);
    }

    /// Offer the rejected keyframe again at its next scan-context match while tries remain (`closure_alternative_places`).
    pub(crate) fn retry_alternative(
        &mut self,
        rejected: &ClosureCandidateDiag,
        ranked: Vec<(f32, usize)>,
        mut alternatives: Vec<(f32, usize, i32)>,
        tries: usize,
    ) {
        if !self.config.closure_alternative_places
            || rejected.pressure < self.config.closure_alternative_places_min_pressure
            || alternatives.is_empty()
            || rejected.source_id >= self.key_poses.len()
        {
            return;
        }
        // extra tries grow with pressure under a square root: retries far down the match list rarely close
        let extra = (1.0 / (1.0 - rejected.pressure).max(f64::EPSILON))
            .ceil()
            .min(self.scan_context_config.candidate_top_k.saturating_sub(1) as f64);
        let allowed = 1 + extra.sqrt().floor() as usize;
        if tries >= allowed {
            return;
        }
        let (distance, target_idx, sector_shift) = alternatives.remove(0);
        let mut diag = ClosureCandidateDiag::new(
            rejected.source_id,
            rejected.source_time,
            rejected.source_xyz,
        );
        diag.descriptor_occupancy = rejected.descriptor_occupancy;
        diag.from_scan_context = true;
        diag.target_id = target_idx as i64;
        diag.target_time = self.key_poses.fixed(target_idx).time;
        diag.target_xyz = self.key_poses.position(target_idx);
        diag.candidate_distance = mat3::norm(&mat3::sub(&diag.source_xyz, &diag.target_xyz));
        diag.scan_context_best = distance;
        diag.scan_context_second = rejected.scan_context_second;
        diag.cost_lookup_s = 0.0;
        diag.speed_mps = self.recent_speed();
        diag.scan_index_proposed = self.scans_seen;
        self.offer_proposal(ClosureProposal {
            diag,
            target_idx,
            sector_shift,
            similarity: distance,
            ranked,
            alternatives,
            tries,
            landmark_pair: None,
        });
    }
}
