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

//! The solve's other inputs: world-position fixes (`add_coordinate_factor`) and landmark sightings.

use crate::gsc_pgo::GscPgo;
use crate::mat3::{self, Mat3, Vec3};
use crate::solve::landmarks::LandmarkSighting;
use crate::solve::world_positions::PositionPrior;

impl GscPgo {
    /// A sensor's position in world frame `frame` at `time` (mount `lever`, covariance m²): a prior on the nearest keyframe.
    pub fn add_coordinate_factor(
        &mut self,
        time: f64,
        frame: u32,
        lever: Vec3,
        position: Vec3,
        covariance: Mat3,
    ) {
        self.world_positions
            .push((time, frame, lever, position, covariance));
    }
    /// Landmark `landmark` (any caller id) seen at `time`: body-frame pose and 6x6 `information` (0 = unknown dimension).
    pub fn add_landmark_factor(
        &mut self,
        time: f64,
        landmark: u64,
        rotation: Mat3,
        position: Vec3,
        information: [[f64; 6]; 6],
    ) {
        self.landmark_sightings
            .push((time, landmark, rotation, position, information));
    }
    /// Sighting `sighting` (any caller id) of landmark `landmark`, as `add_landmark_factor`; a later call with the same
    /// `sighting` replaces its factor in the pose graph rather than adding another.
    pub fn replace_landmark_factor(
        &mut self,
        sighting: u64,
        time: f64,
        landmark: u64,
        rotation: Mat3,
        position: Vec3,
        information: [[f64; 6]; 6],
    ) {
        let record = (time, landmark, rotation, position, information);
        match self.landmark_sighting_index.get(&sighting) {
            // in place, so the sightings already placed (`sightings_placed`) keep their indices
            Some(&index) => {
                self.landmark_sightings[index] = record;
                self.landmark_sighting_replaced = true;
            }
            None => {
                self.landmark_sighting_index
                    .insert(sighting, self.landmark_sightings.len());
                self.landmark_sightings.push(record);
            }
        }
    }
    /// The newest solve's landmarks: id, map rotation (identity for a point) and map position.
    pub fn landmarks(&self) -> &[(u64, Mat3, Vec3)] {
        &self.landmarks
    }
    /// The newest solve's map -> frame alignments (frame id, yaw about z, translation), one per observable world frame.
    pub fn world_alignment(&self) -> &[(u32, f64, Vec3)] {
        &self.world_alignment
    }
    /// World positions as priors on their nearest keyframes, covariance grown by the gap's motion; out-of-range ones wait.
    pub(crate) fn position_priors(&self) -> Vec<PositionPrior> {
        self.world_positions
            .iter()
            .filter_map(|&(time, frame, lever, world, covariance)| {
                let (keyframe, moved) = self.nearest_keyframe(time)?;
                let mut grown = covariance;
                for (axis, row) in grown.iter_mut().enumerate() {
                    row[axis] += moved;
                }
                // planar_pose_graph: the mount in the keyframe's level frame
                let lever = match self.keyframe_tilts.get(keyframe) {
                    Some(tilt) => mat3::mat_vec(tilt, &lever),
                    None => lever,
                };
                Some(PositionPrior {
                    keyframe,
                    frame,
                    lever,
                    world,
                    covariance: grown,
                })
            })
            .collect()
    }
    /// The keyframe nearest `time` and the body's squared motion (m²) over that gap; None outside the keyframes' time span.
    pub(crate) fn nearest_keyframe(&self, time: f64) -> Option<(usize, f64)> {
        let n = self.key_poses.len();
        let time_of = |k: usize| self.key_poses.fixed(k).time;
        if n < 2 || time < time_of(0) || time > time_of(n - 1) {
            return None;
        }
        // the first keyframe at or after `time` (keyframe times rise), a binary search
        let (mut lo, mut hi) = (0, n);
        while lo < hi {
            let mid = (lo + hi) / 2;
            if time_of(mid) < time {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        let after = lo.clamp(1, n - 1);
        let keyframe = if time - time_of(after - 1) <= time_of(after) - time {
            after - 1
        } else {
            after
        };
        let gap = (time_of(after) - time_of(after - 1)).max(f64::EPSILON);
        let speed = mat3::norm(&mat3::sub(
            &self.key_poses.fixed(after).translation_local,
            &self.key_poses.fixed(after - 1).translation_local,
        )) / gap;
        Some((keyframe, (speed * (time - time_of(keyframe)).abs()).powi(2)))
    }
    /// Sightings from their nearest keyframes (variance grown by the gap's motion), landmarks numbered densely, with ids.
    pub(crate) fn sightings(&self) -> (Vec<LandmarkSighting>, Vec<u64>) {
        let mut ids: Vec<u64> = Vec::new();
        let sightings = self
            .landmark_sightings
            .iter()
            .filter_map(|&(time, id, rotation, position, information)| {
                let (keyframe, moved) = self.nearest_keyframe(time)?;
                // planar_pose_graph: seen from the keyframe's level frame
                let (rotation, position, information) = match self.keyframe_tilts.get(keyframe) {
                    Some(tilt) => {
                        crate::solve::landmarks::leveled(tilt, &rotation, &position, &information)
                    }
                    None => (rotation, position, information),
                };
                let landmark = ids.iter().position(|&i| i == id).unwrap_or_else(|| {
                    ids.push(id);
                    ids.len() - 1
                });
                let mut grown = crate::solve::landmarks::known_inverse(&information);
                for (axis, row) in grown.iter_mut().enumerate().skip(3) {
                    if row[axis] > 0.0 {
                        row[axis] += moved;
                    }
                }
                Some(LandmarkSighting {
                    keyframe,
                    landmark,
                    rotation,
                    position,
                    information: crate::solve::landmarks::known_inverse(&grown),
                })
            })
            .collect();
        (sightings, ids)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use crate::gsc_pgo::{CloudWithPose, Config, GscPgo, Mode, PoseWithTime};
    use crate::mat3;
    use crate::solve::landmarks::LandmarkSighting;

    /// Republishing sighting 3 replaces its factor: one sighting of the landmark in the solve, at the newer position.
    #[test]
    fn a_republished_sighting_replaces_its_factor() {
        let mut pgo = GscPgo::new(Config {
            mode: Mode::Deterministic,
            odometry_error_estimate_from_lidar_range: false,
            // keyframes without clouds
            auto_aggregate_cloud_size: 0,
            drop_reseen_points: false,
            ..Config::default()
        });
        pgo.set_wait_for_due_jobs(true);
        for k in 0..20 {
            let mut pose = PoseWithTime::new(mat3::identity(), [k as f64, 0.0, 0.0]);
            pose.set_time(k, 0);
            pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            });
            pgo.update();
        }
        let covariance = [[0.0025, 0.0, 0.0], [0.0, 0.0025, 0.0], [0.0, 0.0, 0.0025]];
        let (older, newer) = (
            LandmarkSighting::point(0, 0, [1.0, 0.0, 0.0], covariance),
            LandmarkSighting::point(0, 0, [1.0, 2.0, 0.0], covariance),
        );
        pgo.replace_landmark_factor(
            3,
            10.0,
            7,
            older.rotation,
            older.position,
            older.information,
        );
        pgo.finish();
        assert!(!pgo.unsolved());
        pgo.replace_landmark_factor(
            3,
            10.0,
            7,
            newer.rotation,
            newer.position,
            newer.information,
        );
        assert!(pgo.unsolved(), "a replacement needs a solve");
        pgo.finish();
        let (sightings, ids) = pgo.sightings();
        assert_eq!((sightings.len(), ids), (1, vec![7]));
        assert_eq!(sightings[0].position, newer.position);
        let &(landmark, _, at) = pgo.landmarks().first().expect("landmark solved");
        assert_eq!(landmark, 7);
        let world = mat3::add(
            &pgo.key_poses().position(sightings[0].keyframe),
            &newer.position,
        );
        assert!(
            mat3::norm(&mat3::sub(&at, &world)) < 1e-6,
            "landmark at {at:?}, newer sighting puts it at {world:?}"
        );
    }
}
