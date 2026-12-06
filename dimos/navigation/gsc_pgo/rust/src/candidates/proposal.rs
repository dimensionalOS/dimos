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

//! Stage 2: a keyframe's place match (the source's proposal, else the nearest keyframe) becomes the waiting proposal.

use crate::candidates::landmark_proposal::LandmarkPair;
use crate::candidates::place_matches::{LookAlikeMatches, PlaceQuery};
use crate::config::ClosureSources;
use crate::diagnostics::ClosureCandidateDiag;
use crate::mat3;
use crate::state::GscPgo;

/// A keyframe through stages 1 and 2 awaiting the search thread: target, ICP yaw seed, cosine distance (lower = better).
pub struct ClosureProposal {
    pub(crate) diag: ClosureCandidateDiag,
    pub(crate) target_idx: usize,
    /// The yaw the ICP seed turns the source by (0 = none).
    pub(crate) seed_yaw: f64,
    pub(crate) similarity: f32,
    /// The source's matches for the search's look-alike count.
    pub(crate) look_alikes: LookAlikeMatches,
    /// A landmark seen from both keyframes (`inputs_only`), which seeds the ICP instead of a place match.
    pub(crate) landmark_pair: Option<LandmarkPair>,
}

impl GscPgo {
    /// Stages 1 and 2 for each answered keyframe: it becomes the waiting proposal if its match beats the waiting one (loser: "outranked").
    pub fn propose_closure(&mut self) {
        let started = std::time::Instant::now();
        if self.config.closure_sources == ClosureSources::InputsOnly {
            self.propose_from_landmarks();
        } else {
            for query in self.place_queries() {
                self.propose(query);
                self.buffer_waiting_proposal();
            }
            // cross-map candidates the queries brought (`relocalization`)
            self.step_relocalization();
        }
        self.timing.propose_s += started.elapsed().as_secs_f64();
    }
    fn propose(&mut self, query: PlaceQuery) {
        let cur_idx = query.query;
        // nothing to close onto until a keyframe exists whose submap leaves out this one's scan
        if self.newest_closure_target(cur_idx) == 0 {
            return;
        }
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
        if query.distinctiveness.is_finite() {
            let cells = self.config.scan_context_num_rings.max(0) as f64
                * self.config.scan_context_num_sectors.max(0) as f64;
            diag.descriptor_occupancy = (query.distinctiveness * cells).round() as i32;
            if query.distinctiveness < self.config.closure_min_occupancy as f64 / cells {
                diag.outcome = "low_occupancy";
                self.record_search(diag);
                return;
            }
        }

        // stage 2, similarity discovery: the source's proposal, else the nearest past keyframe by position
        self.timing.scan_context_s += query.lookup_s;
        diag.cost_lookup_s = query.lookup_s;
        diag.speed_mps = self.recent_speed();
        diag.scan_index_proposed = self.scans_seen;
        diag.from_scan_context = query.proposal.is_some();
        let Some(target_idx) = query
            .proposal
            .map(|found| found.keyframe)
            .or_else(|| self.search_by_position(cur_idx))
        else {
            diag.outcome = "no_candidate";
            self.record_search(diag);
            return;
        };
        diag.target_id = target_idx as i64;
        diag.target_time = self.key_poses.fixed(target_idx).time;
        diag.target_xyz = self.key_poses.position(target_idx);
        diag.candidate_distance = mat3::norm(&mat3::sub(&diag.source_xyz, &diag.target_xyz));
        // a position-only candidate ranks below any match (cosine distance is at most 2)
        let similarity = Self::similarity_of(query.proposal.as_ref());
        // the second best is known only in process (and an exact tie for best, a second of 0, records neither)
        if diag.from_scan_context
            && query
                .second_distance
                .partial_cmp(&0.0)
                .is_none_or(std::cmp::Ordering::is_gt)
        {
            diag.scan_context_best = similarity;
            if query.second_distance.is_finite() {
                diag.scan_context_second = query.second_distance;
                diag.lowe_ratio = similarity / query.second_distance;
            }
        }
        // a zero (or no) yaw seeds as +0.0, as a position-only candidate does
        let seed_yaw = query.proposal.map_or(0.0, |found| {
            if found.yaw == 0.0 || found.yaw.is_nan() {
                0.0
            } else {
                found.yaw
            }
        });
        let proposal = ClosureProposal {
            diag,
            target_idx,
            seed_yaw,
            similarity,
            look_alikes: query.look_alikes,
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
}
