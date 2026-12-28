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

//! Stage 2 with `closure_sources = inputs_only`: a landmark seen again on a later visit proposes a closure onto its first visit.

use crate::candidates::proposal::ClosureProposal;
use crate::diagnostics::ClosureCandidateDiag;
use crate::mat3::{self, Mat3, Vec3};
use crate::state::GscPgo;

/// A landmark sighting on its nearest keyframe (`inputs_only`): keyframe, position in that keyframe's frame, covariance (m²).
#[derive(Clone, Copy, Debug)]
pub(crate) struct PlacedSighting {
    pub(crate) keyframe: usize,
    pub(crate) position: Vec3,
    pub(crate) covariance: Mat3,
}

/// One landmark's sightings so far: its first visit's nearest sighting and newest keyframe, and its newest proposal.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LandmarkVisits {
    pub(crate) first_visit_best: PlacedSighting,
    pub(crate) first_visit_newest: usize,
    pub(crate) first_visit_over: bool,
    pub(crate) newest_proposed: Option<usize>,
}

/// The two sightings of one landmark a closure candidate joins: the source keyframe's and the (earlier) target keyframe's.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LandmarkPair {
    pub(crate) source: PlacedSighting,
    pub(crate) target: PlacedSighting,
}

/// A landmark sighting (`add_landmark_factor`): time, landmark id, body-frame rotation, position, 6x6 information, inlier probability.
pub type LandmarkSightingRecord = (f64, u64, Mat3, Vec3, [[f64; 6]; 6], f64);

impl GscPgo {
    /// `inputs_only`: a landmark re-seen on a later visit proposes a closure onto its first visit (one per submap span).
    pub(crate) fn propose_from_landmarks(&mut self) {
        let Some(newest_time) = self.key_poses.last().map(|pose| pose.time) else {
            return;
        };
        let half_range = self.config.target_half_range(1);
        let mut candidate: Option<LandmarkPair> = None;
        // a sighting after the newest keyframe waits: a later keyframe may be nearer
        while let Some(&(time, landmark, rotation, position, information, _)) =
            self.landmark_sightings.get(self.sightings_placed)
        {
            if time > newest_time {
                break;
            }
            self.sightings_placed += 1;
            let Some((keyframe, _, position, information)) =
                self.sighting_from_keyframe(time, &rotation, &position, &information)
            else {
                continue;
            };
            let full = crate::solve::landmarks::known_inverse(&information);
            // the position block only (a rotation-only sighting places nothing)
            let covariance: Mat3 =
                std::array::from_fn(|row| std::array::from_fn(|column| full[3 + row][3 + column]));
            if (0..3).any(|axis| covariance[axis][axis] <= 0.0) {
                continue;
            }
            let sighting = PlacedSighting {
                keyframe,
                position,
                covariance,
            };
            let visits = self
                .landmark_visits
                .entry(landmark)
                .or_insert(LandmarkVisits {
                    first_visit_best: sighting,
                    first_visit_newest: keyframe,
                    first_visit_over: false,
                    newest_proposed: None,
                });
            // the first visit lasts while sightings keep coming within the target submap's half range of each other
            if !visits.first_visit_over {
                if keyframe <= visits.first_visit_newest + half_range {
                    visits.first_visit_newest = visits.first_visit_newest.max(keyframe);
                    if mat3::norm(&position) < mat3::norm(&visits.first_visit_best.position) {
                        visits.first_visit_best = sighting;
                    }
                    continue;
                }
                visits.first_visit_over = true;
            }
            // the two keyframes' submaps must not share a scan, and one proposal per half range of source keyframes
            let target = visits.first_visit_best;
            if !self.config.landmark_closure_icp
                || keyframe <= target.keyframe + 2 * half_range + 1
                || visits
                    .newest_proposed
                    .is_some_and(|proposed| keyframe < proposed + half_range)
            {
                continue;
            }
            visits.newest_proposed = Some(keyframe);
            candidate = Some(LandmarkPair {
                source: sighting,
                target,
            });
        }
        let Some(pair) = candidate else {
            return;
        };
        let (source_id, target_idx) = (pair.source.keyframe, pair.target.keyframe);
        let source = self.key_poses.get(source_id);
        let mut diag = ClosureCandidateDiag::new(source_id, source.time, source.translation_global);
        diag.speed_mps = self.recent_speed();
        diag.scan_index_proposed = self.scans_seen;
        diag.target_id = target_idx as i64;
        diag.target_time = self.key_poses.fixed(target_idx).time;
        diag.target_xyz = self.key_poses.position(target_idx);
        diag.candidate_distance = mat3::norm(&mat3::sub(&diag.source_xyz, &diag.target_xyz));
        // the landmark already names the place, so it ranks above any place match
        self.offer_proposal(ClosureProposal {
            diag,
            target_idx,
            seed_yaw: None,
            similarity: 0.0,
            look_alikes: Default::default(),
            landmark_pair: Some(pair),
        });
    }
}
