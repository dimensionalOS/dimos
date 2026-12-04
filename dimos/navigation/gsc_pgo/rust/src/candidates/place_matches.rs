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

//! Stage 2, similarity discovery: the closure candidates a place-recognition source sent for a keyframe (Scan Context in
//! process with `closure_candidates = internal`, else the `closure_candidate` input), resolved to keyframes; and the
//! nearest earlier keyframe by position, which GSC proposes itself when the source matched nothing.

use std::sync::Arc;

use crate::closure_candidate::{candidates_of, distance_of_score, ClosureCandidate};
use crate::config::ClosureCandidates;
use crate::mat3;
use crate::state::GscPgo;

/// An older keyframe a source matched to the query: its look-alike walk rank (None: not walked), score and yaw seed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct PlaceMatch {
    pub(crate) keyframe: usize,
    pub(crate) rank: Option<usize>,
    pub(crate) score: f64,
    /// The candidate's `guess_yaw` (NaN = none).
    pub(crate) yaw: f64,
}

/// The matches a look-alike count walks, and how many keyframes the source ranked in process (0 from the input: none charged).
#[derive(Debug, Clone, Default)]
pub(crate) struct LookAlikeMatches {
    /// Walked matches, by rank.
    pub(crate) matches: Arc<Vec<PlaceMatch>>,
    pub(crate) ranked: usize,
}

/// A source's answer for one query keyframe.
pub(crate) struct PlaceQuery {
    pub(crate) query: usize,
    /// 0..1 (NaN = unknown): the occupancy gate's input.
    pub(crate) distinctiveness: f64,
    pub(crate) proposal: Option<PlaceMatch>,
    pub(crate) look_alikes: LookAlikeMatches,
    /// In process only (diagnostics): best and second cosine distance over the top k, and the lookup's seconds.
    pub(crate) second_distance: f32,
    pub(crate) lookup_s: f64,
}

impl GscPgo {
    /// The newest keyframe a closure from `query` may close onto: its submap must leave out the query's own scan.
    pub(crate) fn newest_closure_target(&self, query: usize) -> usize {
        query.saturating_sub(self.config.target_half_range(1) + 1)
    }
    /// The nearest keyframe to `query` within `closure_search_radius` it may close onto.
    pub(crate) fn search_by_position(&self, query: usize) -> Option<usize> {
        let here = self.key_poses.position(query);
        (0..self.newest_closure_target(query))
            .map(|k| mat3::norm(&mat3::sub(&self.key_poses.position(k), &here)))
            .enumerate()
            .filter(|&(k, d)| {
                d <= self.config.closure_search_radius && !self.key_poses.is_removed(k)
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| i)
    }
    /// The keyframe at data time `time`: the exact one, else the nearest.
    pub(crate) fn keyframe_at(&self, time: f64) -> Option<usize> {
        let len = self.key_poses.len();
        // the first keyframe at or after `time` (keyframe times only grow)
        let (mut after, mut end) = (0, len);
        while after < end {
            let middle = (after + end) / 2;
            if self.key_poses.fixed(middle).time < time {
                after = middle + 1;
            } else {
                end = middle;
            }
        }
        [after.checked_sub(1), (after < len).then_some(after)]
            .into_iter()
            .flatten()
            .min_by(|&a, &b| {
                let gap = |k: usize| (self.key_poses.fixed(k).time - time).abs();
                gap(a).total_cmp(&gap(b))
            })
    }
    /// One query's candidates (all sent for it) as keyframes; matches onto the query or later are ignored.
    fn resolve(&self, candidates: &[ClosureCandidate]) -> Option<PlaceQuery> {
        let first = candidates.first()?;
        let query = self.keyframe_at(first.query_time)?;
        let mut proposal = None;
        let mut walked = Vec::new();
        for candidate in candidates.iter().filter(|c| c.match_time.is_finite()) {
            let Some(keyframe) = self
                .keyframe_at(candidate.match_time)
                .filter(|&k| k < query)
            else {
                continue;
            };
            let found = PlaceMatch {
                keyframe,
                rank: usize::try_from(candidate.rank).ok(),
                score: candidate.score,
                yaw: candidate.guess_yaw,
            };
            if candidate.proposed {
                proposal = Some(found);
            }
            if found.rank.is_some() {
                walked.push(found);
            }
        }
        walked.sort_by_key(|m| m.rank);
        Some(PlaceQuery {
            query,
            distinctiveness: first.distinctiveness,
            proposal,
            look_alikes: LookAlikeMatches {
                matches: Arc::new(walked),
                ranked: 0,
            },
            second_distance: f32::NAN,
            lookup_s: 0.0,
        })
    }
    /// The newest keyframe's answer from the in-process index (`closure_candidates = internal`), through the same candidates the module sends.
    fn query_in_process(&mut self) -> Option<PlaceQuery> {
        let started = std::time::Instant::now();
        let answer = self.scan_context_index.as_ref()?.query_newest()?;
        let n_sectors = self.config.scan_context_num_sectors.max(0) as usize;
        let times = |k: usize| self.key_poses.fixed(k).time;
        let candidates = candidates_of(
            &answer,
            times,
            n_sectors,
            "scan_context",
            times(answer.query),
        );
        let mut query = self.resolve(&candidates)?;
        query.look_alikes.ranked = answer.ranked;
        query.second_distance = answer.second_distance;
        query.lookup_s = started.elapsed().as_secs_f64();
        Some(query)
    }
    /// Take a candidate from the `closure_candidate` input; it is proposed from once its query has all its candidates.
    pub fn add_closure_candidate(&mut self, candidate: ClosureCandidate) {
        self.closure_candidate_inbox.push(candidate);
    }
    /// Every query whose candidates have all arrived (`look_alikes` + 1 of them), oldest first, out of the inbox.
    fn complete_queries(&mut self) -> Vec<PlaceQuery> {
        let mut inbox = std::mem::take(&mut self.closure_candidate_inbox);
        let newest = self
            .key_poses
            .len()
            .checked_sub(1)
            .map(|k| self.key_poses.fixed(k).time);
        let mut groups: Vec<Vec<ClosureCandidate>> = Vec::new();
        for candidate in inbox.drain(..) {
            match groups.iter_mut().find(|group| {
                group[0].query_time == candidate.query_time && group[0].source == candidate.source
            }) {
                Some(group) => group.push(candidate),
                None => groups.push(vec![candidate]),
            }
        }
        let mut complete = Vec::new();
        for group in groups {
            let expected = group[0].look_alikes.max(0) as usize + 1;
            // a query ahead of the newest keyframe waits for it
            let arrived = newest.is_some_and(|newest| group[0].query_time <= newest);
            if group.len() >= expected && arrived {
                complete.push(group);
            } else {
                self.closure_candidate_inbox.extend(group);
            }
        }
        complete.sort_by(|a, b| a[0].query_time.total_cmp(&b[0].query_time));
        complete
            .iter()
            .filter_map(|group| self.resolve(group))
            .collect()
    }
    /// The answers to propose from this step: the newest keyframe's in process, else every completed query that came in.
    pub(crate) fn place_queries(&mut self) -> Vec<PlaceQuery> {
        match self.config.closure_candidates {
            ClosureCandidates::Internal => self.query_in_process().into_iter().collect(),
            ClosureCandidates::External => self.complete_queries(),
        }
    }
    /// The cosine distance a proposal's score stands for (2 = none: a position-only candidate ranks below every match).
    pub(crate) fn similarity_of(proposal: Option<&PlaceMatch>) -> f32 {
        proposal.map_or(2.0, |found| distance_of_score(found.score))
    }
}
