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

//! Stage 2: a keyframe's place-recognition candidates, else the nearest earlier keyframe by position.

use std::sync::Arc;

use crate::closure_candidate::{distance_of_score, ClosureCandidate};
use crate::mat3;
use crate::state::GscPgo;

/// An older keyframe a source matched to the query: its look-alike walk rank (None: not walked), score and yaw seed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct PlaceMatch {
    pub(crate) keyframe: usize,
    pub(crate) rank: Option<usize>,
    pub(crate) score: f64,
    /// The heading from the source's body to the target's (`yaw_from_shift`; the message's `guess_yaw` negated; NaN = none).
    pub(crate) yaw: f64,
}

/// The matches a look-alike count walks, as a source sent them.
#[derive(Debug, Clone, Default)]
pub(crate) enum LookAlikeMatches {
    /// No look-alikes (a position-only, landmark or neighbour proposal).
    #[default]
    None,
    /// From a source: its walked matches by rank, and how deep it walked (None = every ranked keyframe).
    Sent {
        matches: Arc<Vec<PlaceMatch>>,
        walked: Option<usize>,
    },
}

impl LookAlikeMatches {
    /// The matches ranked under `cap`, by rank (a source's only as deep as it walked).
    pub(crate) fn under(&self, cap: usize) -> Vec<PlaceMatch> {
        match self {
            LookAlikeMatches::None => Vec::new(),
            LookAlikeMatches::Sent { matches, .. } => matches
                .iter()
                .filter(|found| found.rank.is_some_and(|rank| rank < cap))
                .copied()
                .collect(),
        }
    }
    /// Whether a source's walk stopped short of `cap` (the count saw fewer ranks than it asked for).
    pub(crate) fn short_of(&self, cap: usize) -> bool {
        matches!(self, LookAlikeMatches::Sent { walked: Some(walked), .. } if *walked < cap)
    }
}

/// A source's answer for one query keyframe.
pub(crate) struct PlaceQuery {
    pub(crate) query: usize,
    /// 0..1 (NaN = unknown): the occupancy gate's input.
    pub(crate) distinctiveness: f64,
    pub(crate) proposal: Option<PlaceMatch>,
    pub(crate) look_alikes: LookAlikeMatches,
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
            .map(|keyframe| mat3::norm(&mat3::sub(&self.key_poses.position(keyframe), &here)))
            .enumerate()
            .filter(|&(keyframe, distance)| {
                distance <= self.config.closure_search_radius
                    && !self.key_poses.is_removed(keyframe)
            })
            .min_by(|candidate_a, candidate_b| candidate_a.1.total_cmp(&candidate_b.1))
            .map(|(keyframe, _)| keyframe)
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
            .min_by(|&candidate_a, &candidate_b| {
                let gap = |keyframe: usize| (self.key_poses.fixed(keyframe).time - time).abs();
                gap(candidate_a).total_cmp(&gap(candidate_b))
            })
    }
    /// One query's candidates (all sent for it) as keyframes; matches inside the query's own target submap or later are ignored.
    fn resolve(&self, candidates: &[ClosureCandidate]) -> Option<PlaceQuery> {
        let first = candidates.first()?;
        let query = self.keyframe_at(first.query_time)?;
        let mut proposal = None;
        let mut walked = Vec::new();
        for candidate in candidates
            .iter()
            .filter(|candidate| candidate.match_time.is_finite())
        {
            let Some(keyframe) = self
                .keyframe_at(candidate.match_time)
                .filter(|&keyframe| keyframe <= self.newest_closure_target(query))
            else {
                continue;
            };
            let found = PlaceMatch {
                keyframe,
                rank: usize::try_from(candidate.rank).ok(),
                score: candidate.score,
                // the message's yaw turns query points into the match's frame; inside GSC a match's yaw is yaw_from_shift's, its negation
                yaw: -candidate.guess_yaw,
            };
            if candidate.proposed {
                proposal = Some(found);
            }
            if found.rank.is_some() {
                walked.push(found);
            }
        }
        walked.sort_by_key(|found| found.rank);
        Some(PlaceQuery {
            query,
            distinctiveness: first.distinctiveness,
            proposal,
            look_alikes: LookAlikeMatches::Sent {
                matches: Arc::new(walked),
                walked: usize::try_from(first.walked).ok(),
            },
        })
    }
    /// Candidates came in between keyframes: propose from every query they completed and start free workers on it now.
    pub fn step_closure_candidates(&mut self) {
        self.propose_closure();
        self.fill_workers();
    }
    /// Take a candidate from the `closure_candidate` input; it is proposed from once its query has all its candidates.
    pub fn add_closure_candidate(&mut self, candidate: ClosureCandidate) {
        self.closure_candidate_inbox.push(candidate);
    }
    /// Every query whose candidates have all arrived (`look_alikes` + 1 of them), oldest first, out of the inbox.
    pub(crate) fn complete_queries(&mut self) -> Vec<PlaceQuery> {
        let mut inbox = std::mem::take(&mut self.closure_candidate_inbox);
        let newest = self
            .key_poses
            .len()
            .checked_sub(1)
            .map(|keyframe| self.key_poses.fixed(keyframe).time);
        let mut groups: Vec<Vec<ClosureCandidate>> = Vec::new();
        for candidate in inbox.drain(..) {
            // a prior map's candidates are their own query (`match_map`), answered apart from the live run's
            match groups.iter_mut().find(|group| {
                group[0].query_time == candidate.query_time
                    && group[0].source == candidate.source
                    && group[0].match_map == candidate.match_map
            }) {
                Some(group) => group.push(candidate),
                None => groups.push(vec![candidate]),
            }
        }
        // a newer query from the same source supersedes an older one still missing candidates (they were lost)
        let newest_query = |source: &str| {
            groups
                .iter()
                .filter(|group| group[0].source == source)
                .map(|group| group[0].query_time)
                .fold(f64::NEG_INFINITY, f64::max)
        };
        let newest_queries: Vec<f64> = groups
            .iter()
            .map(|group| newest_query(&group[0].source))
            .collect();
        let mut complete = Vec::new();
        for (group, newest_query) in groups.into_iter().zip(newest_queries) {
            let expected = group[0].look_alikes.max(0) as usize + 1;
            // a query ahead of the newest keyframe waits for it
            let arrived = newest.is_some_and(|newest| group[0].query_time <= newest);
            if group.len() >= expected && arrived {
                complete.push(group);
            } else if group[0].query_time < newest_query {
                self.closure_candidates_superseded += 1;
            } else {
                self.closure_candidate_inbox.extend(group);
            }
        }
        complete
            .sort_by(|group_a, group_b| group_a[0].query_time.total_cmp(&group_b[0].query_time));
        let (cross_map, live): (Vec<_>, Vec<_>) = complete
            .into_iter()
            .partition(|group| !group[0].match_map.is_empty());
        for group in &cross_map {
            self.take_cross_map_group(group);
        }
        live.iter()
            .filter_map(|group| self.resolve(group))
            .collect()
    }
    /// A cross-map query (any `match_map`: the premap): its proposal and walked look-alikes, for `step_relocalization`.
    fn take_cross_map_group(&mut self, group: &[ClosureCandidate]) {
        // GSC relocalizes against one premap: any named prior map is it
        let premap_loaded = self.relocalization.is_some();
        let Some(proposal) = group
            .iter()
            .find(|candidate| candidate.proposed && candidate.match_time.is_finite())
            .filter(|_| premap_loaded)
        else {
            return;
        };
        let mut walked: Vec<&ClosureCandidate> = group
            .iter()
            .filter(|candidate| candidate.rank >= 0 && candidate.match_time.is_finite())
            .collect();
        walked.sort_by_key(|candidate| candidate.rank);
        let look_alikes: Vec<(f64, f64)> = walked
            .iter()
            .map(|candidate| (candidate.match_time, -candidate.guess_yaw))
            .collect();
        if let Some(query) = self.keyframe_at(proposal.query_time) {
            self.take_cross_map(
                query,
                proposal.match_time,
                -proposal.guess_yaw,
                proposal.score,
                &look_alikes,
            );
        }
    }
    /// The cosine distance a proposal's score stands for (none: score 0, the largest distance, so it ranks below every match).
    pub(crate) fn similarity_of(proposal: Option<&PlaceMatch>) -> f32 {
        distance_of_score(proposal.map_or(0.0, |found| found.score))
    }
}

#[cfg(test)]
mod tests {
    use crate::closure_candidate::ClosureCandidate;
    use crate::config::Config;
    use crate::mat3;
    use crate::state::GscPgo;
    use crate::store::KeyFixed;

    /// A "no match" record for the keyframe at `query_time`, announcing `look_alikes` more for it.
    fn candidate(query_time: f64, look_alikes: i32) -> ClosureCandidate {
        ClosureCandidate {
            ts: query_time,
            source: "test".into(),
            query_time,
            match_time: f64::NAN,
            guess_position: [0.0; 3],
            guess_orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            guess_covariance: [0.0; 36],
            score: 0.0,
            look_alikes,
            distinctiveness: f64::NAN,
            rank: -1,
            proposed: false,
            guess_yaw: f64::NAN,
            walked: -1,
            inlier_probability: f64::NAN,
            match_map: String::new(),
        }
    }

    /// A query missing candidates waits, until a newer query from its source supersedes it (no timer).
    #[test]
    fn a_newer_query_supersedes_an_incomplete_older_one() {
        let mut pgo = GscPgo::new(Config::default());
        for keyframe in 0..20 {
            let position = [keyframe as f64, 0.0, 0.0];
            pgo.key_poses.push(KeyFixed::new(
                mat3::identity(),
                position,
                keyframe as f64,
                None,
            ));
        }
        // one of its three candidates arrived: it waits
        pgo.add_closure_candidate(candidate(15.0, 2));
        assert!(pgo.complete_queries().is_empty());
        assert_eq!(pgo.closure_candidate_inbox.len(), 1);
        // the next query's lone record completes it, and the older one is given up
        pgo.add_closure_candidate(candidate(16.0, 0));
        let answered: Vec<usize> = pgo
            .complete_queries()
            .iter()
            .map(|place_query| place_query.query)
            .collect();
        assert_eq!(answered, vec![16]);
        assert_eq!(pgo.closure_candidates_superseded(), 1);
        assert!(pgo.closure_candidate_inbox.is_empty());
    }
}
