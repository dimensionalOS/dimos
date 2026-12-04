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
    /// As `add_landmark_factor`, but a later call with the same `sighting` replaces its factor instead of adding another.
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
    /// The raw odometry pose (rotation, translation) at `time`, interpolated between the scans around it; None outside them.
    pub(crate) fn odometry_at(&self, time: f64) -> Option<(Mat3, Vec3)> {
        // the keyframe at or before `time`, its scans, and the next keyframe's scan
        let segment = self
            .scan_odometry
            .partition_point(|scans| scans[0].0 <= time)
            .checked_sub(1)?;
        let next = self.scan_odometry.get(segment + 1).map(|scans| &scans[0]);
        let scans: Vec<_> = self.scan_odometry[segment].iter().chain(next).collect();
        let after = scans.partition_point(|scan| scan.0 < time);
        let &&(after_time, after_rotation, after_translation) = scans.get(after)?;
        if after == 0 || after_time == time {
            return Some((after_rotation, after_translation));
        }
        let &(before_time, before_rotation, before_translation) = scans[after - 1];
        let share = (time - before_time) / (after_time - before_time);
        Some((
            mat3::slerp(&before_rotation, &after_rotation, share),
            std::array::from_fn(|axis| {
                before_translation[axis]
                    + share * (after_translation[axis] - before_translation[axis])
            }),
        ))
    }
    /// A body-frame sighting at `time` carried to its nearest keyframe through the odometry between them, plus that odometry's error estimate.
    pub(crate) fn sighting_from_keyframe(
        &self,
        time: f64,
        rotation: &Mat3,
        position: &Vec3,
        information: &[[f64; 6]; 6],
    ) -> Option<(usize, Mat3, Vec3, [[f64; 6]; 6])> {
        let (keyframe, _) = self.nearest_keyframe(time)?;
        // every scan from the first keyframe on is in `scan_odometry`, so inside the keyframes this always finds both
        let &(_, keyframe_rotation, keyframe_translation) =
            self.scan_odometry.get(keyframe)?.first()?;
        let (seen_rotation, seen_translation) = self.odometry_at(time)?;
        let back = mat3::transpose(&keyframe_rotation);
        let gap_rotation = mat3::mat_mul(&back, &seen_rotation);
        let gap_translation =
            mat3::mat_vec(&back, &mat3::sub(&seen_translation, &keyframe_translation));
        // keyframe -> sighting pose -> landmark, in the keyframe's raw body frame
        let (rotation, offset, information) =
            crate::solve::landmarks::leveled(&gap_rotation, rotation, position, information);
        // planar_pose_graph: then in the keyframe's level frame, as its pose is
        let tilt = self
            .keyframe_tilts
            .get(keyframe)
            .copied()
            .unwrap_or(mat3::identity());
        let (rotation, offset, information) =
            crate::solve::landmarks::leveled(&tilt, &rotation, &offset, &information);
        let gap_translation = mat3::mat_vec(&tilt, &gap_translation);
        // the gap's odometry error estimate (as an edge's): its turn rotates the landmark and swings its offset, its shift moves it
        let stated = crate::solve::edges::motion_variances(
            &self.config,
            mat3::norm(&gap_translation),
            mat3::angular_distance(&keyframe_rotation, &seen_rotation),
        );
        let factor = self.odometry_error_estimate();
        let [xy, z, yaw, tilt_variance]: [f64; 4] = std::array::from_fn(|c| stated[c] * factor[c]);
        let turn_variances = [tilt_variance, tilt_variance, yaw];
        let shift_variances = [xy, xy, z];
        let measured_back = mat3::transpose(&rotation);
        let swing = mat3::skew(&offset);
        let turn_jacobian: [[f64; 3]; 6] = std::array::from_fn(|row| {
            std::array::from_fn(|c| {
                if row < 3 {
                    measured_back[row][c]
                } else {
                    -swing[row - 3][c]
                }
            })
        });
        let mut covariance = crate::solve::landmarks::known_inverse(&information);
        let known: [bool; 6] = std::array::from_fn(|i| covariance[i][i] > 0.0);
        for i in (0..6).filter(|&i| known[i]) {
            for j in (0..6).filter(|&j| known[j]) {
                covariance[i][j] += (0..3)
                    .map(|c| turn_jacobian[i][c] * turn_variances[c] * turn_jacobian[j][c])
                    .sum::<f64>();
            }
            if i >= 3 {
                covariance[i][i] += shift_variances[i - 3];
            }
        }
        Some((
            keyframe,
            rotation,
            mat3::add(&offset, &gap_translation),
            crate::solve::landmarks::known_inverse(&covariance),
        ))
    }
    /// Sightings from their nearest keyframes (`sighting_from_keyframe`), landmarks numbered densely, with ids.
    pub(crate) fn sightings(&self) -> (Vec<LandmarkSighting>, Vec<u64>) {
        let mut ids: Vec<u64> = Vec::new();
        let sightings = self
            .landmark_sightings
            .iter()
            .filter_map(|&(time, id, rotation, position, information)| {
                let (keyframe, rotation, position, information) =
                    self.sighting_from_keyframe(time, &rotation, &position, &information)?;
                let landmark = ids.iter().position(|&i| i == id).unwrap_or_else(|| {
                    ids.push(id);
                    ids.len() - 1
                });
                Some(LandmarkSighting {
                    keyframe,
                    landmark,
                    rotation,
                    position,
                    information,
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

    /// A robot driving at 1 m/s while turning sees a tag between two keyframes: the solved tag is where it is, not where its nearest keyframe would see it.
    #[test]
    fn a_sighting_between_keyframes_moves_through_the_odometry() {
        let mut pgo = GscPgo::new(Config {
            mode: Mode::Deterministic,
            odometry_error_estimate_from_lidar_range: false,
            auto_aggregate_cloud_size: 0,
            drop_reseen_points: false,
            ..Config::default()
        });
        pgo.set_wait_for_due_jobs(true);
        let (speed, turn_rate, scan_period) = (1.0, 0.1, 0.1);
        let pose_at = |time: f64| (mat3::rot_z(turn_rate * time), [speed * time, 0.0, 0.0]);
        for scan in 0..200 {
            let time = scan as f64 * scan_period;
            let (rotation, translation) = pose_at(time);
            let mut pose = PoseWithTime::new(rotation, translation);
            pose.set_time(scan / 10, (scan % 10) as u32 * 100_000_000);
            if pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            }) {
                pgo.update();
            }
        }
        // halfway between two keyframes, and between two scans
        let keyframe_times: Vec<f64> = pgo.key_poses().iter().map(|k| k.time).collect();
        assert!(keyframe_times.len() > 4, "{keyframe_times:?}");
        let seen_at = (keyframe_times[2] + keyframe_times[3]) / 2.0 + 0.03;
        let tag = [6.0, 2.0, 0.5];
        let (rotation, translation) = pose_at(seen_at);
        let body = mat3::mat_vec(&mat3::transpose(&rotation), &mat3::sub(&tag, &translation));
        let tag_variance = 0.0025;
        let covariance = [
            [tag_variance, 0.0, 0.0],
            [0.0, tag_variance, 0.0],
            [0.0, 0.0, tag_variance],
        ];
        let sighting = LandmarkSighting::point(0, 0, body, covariance);
        pgo.add_landmark_factor(
            seen_at,
            7,
            sighting.rotation,
            sighting.position,
            sighting.information,
        );
        pgo.finish();
        let (sightings, _) = pgo.sightings();
        let keyframe = sightings[0].keyframe;
        let &(_, _, solved) = pgo.landmarks().first().expect("landmark solved");
        let error = mat3::norm(&mat3::sub(&solved, &tag));
        // the old way: the body-frame sighting as if seen from the keyframe
        let as_if_from_keyframe = mat3::add(
            &pgo.key_poses().position(keyframe),
            &mat3::mat_vec(&pgo.key_poses().get(keyframe).rotation_global, &body),
        );
        let old_error = mat3::norm(&mat3::sub(&as_if_from_keyframe, &tag));
        assert!(
            error < tag_variance.sqrt(),
            "solved {solved:?}, truth {tag:?}"
        );
        assert!(
            old_error > 4.0 * error && old_error > tag_variance.sqrt(),
            "old {old_error}, new {error}"
        );
    }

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
