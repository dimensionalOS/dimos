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

/// The odometry from a keyframe to a later or earlier time: raw rotation, translation (level frame), tilt, error estimate variances.
pub(crate) struct KeyframeGap {
    pub(crate) keyframe: usize,
    pub(crate) rotation: Mat3,
    pub(crate) translation: Vec3,
    pub(crate) tilt: Mat3,
    pub(crate) turn_variances: [f64; 3],
    pub(crate) shift_variances: [f64; 3],
}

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
    /// World positions as priors on their nearest keyframes, the mount carried through the odometry between them; ones newer than every scan wait.
    pub(crate) fn position_priors(&self) -> Vec<PositionPrior> {
        self.world_positions
            .iter()
            .filter_map(|&(time, frame, lever, world, covariance)| {
                let gap = self.keyframe_gap(time)?;
                // keyframe -> pose at the fix -> sensor, in the keyframe's (level, planar_pose_graph) frame
                let mount = mat3::mat_vec(&gap.tilt, &mat3::mat_vec(&gap.rotation, &lever));
                let lever = mat3::add(&mount, &gap.translation);
                // the gap's odometry error estimate in the map frame: its shift moves the sensor, its turn swings the mount
                let swing = mat3::skew(&mount);
                let gap_covariance: Mat3 = std::array::from_fn(|i| {
                    std::array::from_fn(|j| {
                        (0..3)
                            .map(|c| swing[i][c] * gap.turn_variances[c] * swing[j][c])
                            .sum::<f64>()
                            + if i == j { gap.shift_variances[i] } else { 0.0 }
                    })
                });
                let to_map = self.key_poses.get(gap.keyframe).rotation_global;
                let gap_covariance = mat3::mat_mul(
                    &mat3::mat_mul(&to_map, &gap_covariance),
                    &mat3::transpose(&to_map),
                );
                Some(PositionPrior {
                    keyframe: gap.keyframe,
                    frame,
                    lever,
                    world,
                    covariance: mat3::add_mat(&covariance, &gap_covariance),
                })
            })
            .collect()
    }
    /// The keyframe nearest `time` (the newest for a time after it); None before the first keyframe.
    pub(crate) fn nearest_keyframe(&self, time: f64) -> Option<usize> {
        let n = self.key_poses.len();
        let time_of = |k: usize| self.key_poses.fixed(k).time;
        if n == 0 || time < time_of(0) {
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
        if lo == n {
            return Some(n - 1);
        }
        let after = lo.max(1);
        Some(
            if after == n || time - time_of(after - 1) <= time_of(after) - time {
                after - 1
            } else {
                after
            },
        )
    }
    /// The newest scan's time, if any scan since the first keyframe.
    pub(crate) fn newest_odometry_time(&self) -> Option<f64> {
        self.scan_odometry.last()?.last().map(|scan| scan.0)
    }
    /// Whether a fix or sighting the newest solve left out (newer than every scan then) now has a scan at or after it.
    pub fn waiting_measurement_ready(&self) -> bool {
        let Some(newest) = self.newest_odometry_time() else {
            return false;
        };
        self.world_positions_waiting
            .iter()
            .any(|&i| self.world_positions[i].0 <= newest)
            || self
                .landmark_sightings_waiting
                .iter()
                .any(|&i| self.landmark_sightings[i].0 <= newest)
    }
    /// The fixes and sightings newer than the newest scan, which a solve now leaves out (`waiting_measurement_ready`).
    pub(crate) fn note_waiting_measurements(&mut self) {
        let newest = self.newest_odometry_time().unwrap_or(f64::NEG_INFINITY);
        self.world_positions_waiting = (0..self.world_positions.len())
            .filter(|&i| self.world_positions[i].0 > newest)
            .collect();
        self.landmark_sightings_waiting = (0..self.landmark_sightings.len())
            .filter(|&i| self.landmark_sightings[i].0 > newest)
            .collect();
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
    /// The raw odometry from `time`'s nearest keyframe to `time` (`KeyframeGap`); None before the first keyframe or after the newest scan.
    pub(crate) fn keyframe_gap(&self, time: f64) -> Option<KeyframeGap> {
        let keyframe = self.nearest_keyframe(time)?;
        // every scan from the first keyframe on is in `scan_odometry`: only a time newer than the newest scan finds none
        let &(_, keyframe_rotation, keyframe_translation) =
            self.scan_odometry.get(keyframe)?.first()?;
        let (rotation_at, translation_at) = self.odometry_at(time)?;
        let back = mat3::transpose(&keyframe_rotation);
        let translation = mat3::mat_vec(&back, &mat3::sub(&translation_at, &keyframe_translation));
        // planar_pose_graph: the keyframe's level frame, as its pose is
        let tilt = self
            .keyframe_tilts
            .get(keyframe)
            .copied()
            .unwrap_or(mat3::identity());
        // its error estimate as an odometry edge's
        let stated = crate::solve::edges::motion_variances(
            &self.config,
            mat3::norm(&translation),
            mat3::angular_distance(&keyframe_rotation, &rotation_at),
        );
        let factor = self.odometry_error_estimate();
        let [xy, z, yaw, tilt_variance]: [f64; 4] = std::array::from_fn(|c| stated[c] * factor[c]);
        Some(KeyframeGap {
            keyframe,
            rotation: mat3::mat_mul(&back, &rotation_at),
            translation: mat3::mat_vec(&tilt, &translation),
            tilt,
            turn_variances: [tilt_variance, tilt_variance, yaw],
            shift_variances: [xy, xy, z],
        })
    }
    /// A body-frame sighting at `time` carried to its nearest keyframe through the odometry between them, plus that odometry's error estimate.
    pub(crate) fn sighting_from_keyframe(
        &self,
        time: f64,
        rotation: &Mat3,
        position: &Vec3,
        information: &[[f64; 6]; 6],
    ) -> Option<(usize, Mat3, Vec3, [[f64; 6]; 6])> {
        let gap = self.keyframe_gap(time)?;
        // keyframe -> sighting pose -> landmark, in the keyframe's raw body frame, then its level frame
        let (rotation, offset, information) =
            crate::solve::landmarks::leveled(&gap.rotation, rotation, position, information);
        let (rotation, offset, information) =
            crate::solve::landmarks::leveled(&gap.tilt, &rotation, &offset, &information);
        // the gap's odometry error estimate: its turn rotates the landmark and swings its offset, its shift moves it
        let (keyframe, gap_translation) = (gap.keyframe, gap.translation);
        let (turn_variances, shift_variances) = (gap.turn_variances, gap.shift_variances);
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

    /// A world fix between two keyframes, its antenna off the body: the prior puts the keyframe where the fix says, the old lever would not.
    #[test]
    fn a_world_fix_between_keyframes_moves_through_the_odometry() {
        let mut pgo = GscPgo::new(Config {
            mode: Mode::Deterministic,
            odometry_error_estimate_from_lidar_range: false,
            auto_aggregate_cloud_size: 0,
            drop_reseen_points: false,
            ..Config::default()
        });
        pgo.set_wait_for_due_jobs(true);
        let (speed, turn_rate) = (1.0, 0.1);
        let pose_at = |time: f64| (mat3::rot_z(turn_rate * time), [speed * time, 0.0, 0.0]);
        for scan in 0..100 {
            let (rotation, translation) = pose_at(scan as f64 / 10.0);
            let mut pose = PoseWithTime::new(rotation, translation);
            pose.set_time(scan / 10, (scan % 10) as u32 * 100_000_000);
            pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            });
        }
        let keyframe_times: Vec<f64> = pgo.key_poses().iter().map(|k| k.time).collect();
        let fixed_at = (keyframe_times[2] + keyframe_times[3]) / 2.0 + 0.03;
        let antenna = [-0.3, 0.2, 0.4];
        let (rotation, translation) = pose_at(fixed_at);
        let world = mat3::add(&translation, &mat3::mat_vec(&rotation, &antenna));
        let fix_variance = 0.0025;
        let covariance = [
            [fix_variance, 0.0, 0.0],
            [0.0, fix_variance, 0.0],
            [0.0, 0.0, fix_variance],
        ];
        pgo.add_coordinate_factor(fixed_at, 0, antenna, world, covariance);
        let priors = pgo.position_priors();
        let prior = &priors[0];
        let keyframe = pgo.key_poses().get(prior.keyframe);
        let placed = |lever: &mat3::Vec3| {
            mat3::add(
                &keyframe.translation_global,
                &mat3::mat_vec(&keyframe.rotation_global, lever),
            )
        };
        let error = mat3::norm(&mat3::sub(&placed(&prior.lever), &world));
        let old_error = mat3::norm(&mat3::sub(&placed(&antenna), &world));
        assert!(error < 1e-9, "prior places the antenna {error} m off");
        assert!(old_error > fix_variance.sqrt(), "old {old_error}");
        // only the gap's odometry error estimate on top of the fix's own
        assert!((0..3).all(|i| prior.covariance[i][i] >= fix_variance));
        assert!((0..3).all(|i| prior.covariance[i][i] < fix_variance * 1.5));
    }

    /// The robot stops after its newest keyframe and sees a tag: a solve places it from that keyframe at once, and a later keyframe keeps it there.
    #[test]
    fn a_sighting_after_the_newest_keyframe_is_solved() {
        let mut pgo = GscPgo::new(Config {
            mode: Mode::Deterministic,
            odometry_error_estimate_from_lidar_range: false,
            auto_aggregate_cloud_size: 0,
            drop_reseen_points: false,
            ..Config::default()
        });
        pgo.set_wait_for_due_jobs(true);
        // 1 m/s for 5 s, then standing still at x = 5.0 (between keyframe distances)
        let position_at = |time: f64| [time.min(5.0), 0.0, 0.0];
        let mut add_scan = |pgo: &mut GscPgo, scan: i32| {
            let mut pose = PoseWithTime::new(mat3::identity(), position_at(scan as f64 / 10.0));
            pose.set_time(scan / 10, (scan % 10) as u32 * 100_000_000);
            pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            });
            // as the module: a solve step on a keyframe or when a waiting fix or sighting became placeable
            pgo.update();
        };
        for scan in 0..60 {
            add_scan(&mut pgo, scan);
        }
        let newest_keyframe_time = pgo.key_poses().last().expect("keyframes").time;
        let seen_at = 6.5;
        assert!(seen_at > newest_keyframe_time + 1.0);
        let tag = [7.0, 1.0, 0.3];
        let body = mat3::sub(&tag, &position_at(seen_at));
        let tag_variance = 0.0025;
        let covariance = [
            [tag_variance, 0.0, 0.0],
            [0.0, tag_variance, 0.0],
            [0.0, 0.0, tag_variance],
        ];
        let sighting = LandmarkSighting::point(0, 0, body, covariance);
        // seen before the scan at its time arrived: it waits, then the scans standing still bring it in
        pgo.add_landmark_factor(
            seen_at,
            7,
            sighting.rotation,
            sighting.position,
            sighting.information,
        );
        // standing still: the scan at its time places it on the newest keyframe, no new keyframe needed
        for scan in 60..90 {
            add_scan(&mut pgo, scan);
        }
        let keyframes = pgo.key_poses().len();
        assert_eq!(pgo.key_poses().last().unwrap().time, newest_keyframe_time);
        let (sightings, _) = pgo.sightings();
        assert_eq!(sightings.len(), 1);
        assert_eq!(sightings[0].keyframe, keyframes - 1);
        // a deterministic solve lands on advancing scans, which standing still has none of: settle it here
        pgo.finish();
        assert_eq!(pgo.key_poses().len(), keyframes);
        let &(_, _, solved) = pgo
            .landmarks()
            .first()
            .expect("landmark solved without a new keyframe");
        assert!(
            mat3::norm(&mat3::sub(&solved, &tag)) < tag_variance.sqrt(),
            "{solved:?}"
        );
        let scan = 90;
        // driving on: the sighting may move to a nearer keyframe, through the same odometry, so the tag stays put
        let moves_at = scan as f64 / 10.0;
        let later = |pgo: &mut GscPgo, scan: i32| {
            let time = scan as f64 / 10.0;
            let mut pose = PoseWithTime::new(mat3::identity(), [5.0 + (time - moves_at), 0.0, 0.0]);
            pose.set_time(scan / 10, (scan % 10) as u32 * 100_000_000);
            pgo.add_key_pose(&CloudWithPose {
                cloud: None::<Arc<Vec<[f32; 3]>>>,
                pose,
            });
            pgo.update();
        };
        for scan in scan..scan + 40 {
            later(&mut pgo, scan);
        }
        pgo.finish();
        let &(_, _, solved) = pgo.landmarks().first().expect("landmark solved");
        assert!(
            mat3::norm(&mat3::sub(&solved, &tag)) < tag_variance.sqrt(),
            "{solved:?}"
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
