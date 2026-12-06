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

//! GSC: lidar keyframe loop closure and pose graph optimization. Keyframe ids are indices; `mat3` is row-major f64.
//!
//! A driver (the live module's worker, pgo-eval) feeds every scan to `add_key_pose`; on a keyframe it then calls
//! `step_closure_search` and `update`, and publishes the corrected odometry (`rotation_offset` / `translation_offset`
//! times the scan's odometry pose) and the graph (`publish`). Woken by `notify_when_solved` with no scan, it calls
//! `step_finished_work`. At the end of data, `finish`. The stages, in order:
//!
//! 1. `keyframes`: speed sample, scan box, dedup of re-sent points, keyframe trigger, aggregation, the keyframe.
//! 2. `candidates`: the newest keyframe's place match (scan context, else position) becomes a proposal.
//! 3. `closure_check`: a `ClosureSearch` checks one candidate off the scan thread (degeneracy, ICP, uninformative,
//!    evidence; `fast_match`).
//! 4. `yank_gate`: the evidence the match needs grows with its yank and its look-alike places.
//! 5. `uncertainty_range`: the evidence/bar band between a clear reject and a clear accept.
//! 6. `extension`: a match inside the band fits more source clouds round by round until it leaves it.
//! 7. `closures` (commit), then `solve`: GNC + Huber over odometry and closures on a background thread, adopted as
//!    the map.
//! 8. `publish`: the messages and dump files the drivers send/write.
//! 9. `loop_overlap` (pressure) and `odometry_error_estimate` (stated, from the lidar range, and learned).
//! 10. `schedule`: every job holds for its estimated scans in deterministic mode.
//!
//! `state` holds `GscPgo`'s fields, `config` its tunables, `diagnostics` what it records.

use crate::mat3;

pub use crate::candidates::proposal::ClosureProposal;
pub use crate::closure_check::{ClosureSearch, ClosureSearchResult, SearchStage};
pub use crate::closures::CommittedClosure;
pub use crate::config::{
    ClosureCandidates, ClosureSources, Config, DeterministicConfig, Mode,
    OdometryErrorEstimateTable, PremapTfMode, RobotCalibration,
};
pub use crate::diagnostics::{
    ClosureCandidateDiag, ClosureEdgeEvent, ClosureEdgeState, ClosureLatency,
    CLOSURE_EDGE_RECORD_BYTES,
};
pub use crate::extension::PendingExtension;
pub use crate::keyframes::{planar, CloudWithPose, KeyPoseWithCloud, PoseWithTime};
pub use crate::state::GscPgo;

impl GscPgo {
    pub fn new(config: Config) -> GscPgo {
        if let Err(e) = config.validate() {
            panic!("gsc_pgo config: {e}");
        }
        // in process, every keyframe joins the scan context index; external candidates need none
        let in_process = config.closure_candidates == ClosureCandidates::Internal
            && config.closure_sources == ClosureSources::ScanContext;
        let scan_context_index = in_process
            .then(|| dimos_scan_context::index::ScanContextIndex::new(config.scan_context()));
        GscPgo {
            config,
            scan_context_index,
            rotation_offset: mat3::identity(),
            ..Default::default()
        }
    }

    /// Per scan: adds it as a keyframe if it moved far enough (returns whether); also checks pressure and lands a finished merge.
    pub fn add_key_pose(&mut self, cloud_with_pose: &CloudWithPose) -> bool {
        let started = std::time::Instant::now();
        // 10. the scan's range feeds the lidar-range odometry error estimate
        if self.config.odometry_error_estimate_from_lidar_range {
            if let Some(cloud) = &cloud_with_pose.cloud {
                self.follow_lidar_range(cloud);
            }
        }
        // 1. the pose (on the floor plane with planar_pose_graph), its speed sample, and the scan's box
        let leveled = self.leveled(&cloud_with_pose.pose);
        let (pose, tilt) = match &leveled {
            Some((level, tilt)) => (level, Some(*tilt)),
            None => (&cloud_with_pose.pose, None),
        };
        self.note_motion(pose);
        if let Some(cloud) = &cloud_with_pose.cloud {
            self.note_scan_box(cloud, &cloud_with_pose.pose);
        }
        // 1. keyframe trigger, dedup of re-sent points, aggregation; a keyframe stores its cloud (and joins the scan context index)
        let due = self.is_key_pose(pose);
        let cloud = self.fresh_cloud(cloud_with_pose, tilt.as_ref());
        let (keyframe, cloud) = self.gather(pose, cloud, due);
        if keyframe {
            self.insert_keyframe(pose, cloud);
            self.keyframe_tilts.extend(tilt);
        }
        // landmark sightings move to their keyframe through the raw odometry between them (`odometry_at`)
        let raw = &cloud_with_pose.pose;
        let scan = (raw.second, raw.rotation, raw.translation);
        if keyframe {
            self.scan_odometry.push(vec![scan]);
        } else if let Some(segment) = self.scan_odometry.last_mut() {
            segment.push(scan);
        } else {
            self.scan_odometry_before_first.push(scan);
        }
        // 11. jobs hold for scans
        self.count_scan(pose);
        let checked = std::time::Instant::now();
        self.timing.scan_s += (checked - started).as_secs_f64();
        // 10. pressure is its own job (`schedule::pressure`); 7. the merge also lands every scan, not only at keyframes
        let frequency = self.config.pressure_check_frequency;
        let check_due = frequency > 0 && self.scans_seen.is_multiple_of(frequency);
        self.step_pressure(check_due);
        if !self.adoption_inline && self.step_adoption(false) {
            self.adopted_since_update = true;
        }
        self.timing.pressure_s += checked.elapsed().as_secs_f64();
        keyframe
    }

    /// Per keyframe, the closure search: land due jobs (`wait`: lockstep), buffer this keyframe's proposal, fill free workers.
    pub fn step_closure_search(&mut self, wait: bool) {
        // 3-6. searches whose hold passed land: an accepted one is committed (`closures`)
        self.land_due_closure_searches(wait, false);
        // 2. this keyframe's place match becomes the waiting proposal if it beats the one waiting
        self.propose_closure();
        // 2. the waiting proposal joins the scan-context buffer
        self.buffer_waiting_proposal();
        // 3. free workers take the best buffered match (fast match); 6. uncertain ones wait for a verification worker
        self.fill_workers();
    }

    /// Search at the newest keyframe as a lockstep replay does: deterministic waits for a job only once its hold passed; fast waits for none.
    pub fn search_for_closure_pairs(&mut self) {
        self.step_closure_search(self.config.deterministic());
    }

    /// Per keyframe, the solve (non-blocking): adopt a finished solve past its hold, start one if due; true if moved.
    pub fn update(&mut self) -> bool {
        // 11. note the scan the running solve was first seen finished at
        self.track_solve();
        let hold = self.config.deterministic();
        let scans = self.scans_seen;
        let ready = self.solving.as_ref().is_some_and(|solving| {
            solving.schedule.finished_scan.is_some()
                && (!hold || scans >= solving.schedule.due_scan())
        });
        // 7. adopt it (through the merge job), then dispatch the next solve if anything arrived
        self.adopt(ready)
    }

    /// Fast mode, woken with no new keyframe: land finished closure-search jobs and start buffered ones (no new place match), then `update`; true if moved.
    pub fn step_finished_work(&mut self) -> bool {
        // deterministic jobs land by their holds, on scans: only the solve steps
        if self.config.deterministic() {
            return self.update();
        }
        // 3-6. finished jobs land (an accepted one is committed); 3, 6. free workers take buffered matches and verifications
        self.land_due_closure_searches(false, false);
        self.fill_workers();
        // 7. a commit's zip starts and a finished zip or solve lands; the next keyframe still sees a commit made here
        let committed = self.new_closure;
        let moved = self.update();
        self.new_closure |= committed;
        moved
    }

    /// End of data: solve until every closure is in, then measure the learned estimate if configured.
    pub fn finish(&mut self) -> bool {
        // 3-6. a closure search still running lands now; 7. from here on the merge runs inline
        self.land_remaining_closure_search();
        let mut moved = false;
        while self.adoption_busy() {
            moved |= self.step_adoption(true);
        }
        self.adoption_inline = true;
        moved |= self.release_heat_held();
        eprintln!("gsc_pgo: graph change heat held {} solves", self.heat_holds);
        moved |= self.settle();
        // 10. the learned estimate for the next run's config: one more solve of the final graph (a planar solve measures none)
        if self.config.learned_odometry_error_estimate_from_closures
            && !self.config.planar_pose_graph
            && self
                .committed_closures
                .iter()
                .any(|c| c.gnc_weight > crate::solve::gnc::KEPT_WEIGHT)
        {
            self.learned_evidence_requested = true;
            self.evidence_solve_due = true;
            moved |= self.settle();
        }
        moved
    }
}
