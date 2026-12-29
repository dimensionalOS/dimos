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

//! Stage 1: per scan, speed sample, scan box, re-sent point dedup, keyframe trigger and aggregation, then the keyframe itself.

use std::sync::Arc;

use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{transform_cloud, voxel_downsample, PointCloud};
use crate::state::GscPgo;

/// A pose paired with a timestamp.
#[derive(Debug, Clone)]
pub struct PoseWithTime {
    pub translation: Vec3,
    pub rotation: Mat3,
    pub sec: i32,
    pub nsec: u32,
    pub second: f64,
}
impl PoseWithTime {
    pub fn new(rotation: Mat3, translation: Vec3) -> PoseWithTime {
        PoseWithTime {
            translation,
            rotation,
            sec: 0,
            nsec: 0,
            second: 0.0,
        }
    }

    /// Set the timestamp from sec/nsec, deriving the fractional `second`.
    pub fn set_time(&mut self, sec: i32, nsec: u32) {
        self.sec = sec;
        self.nsec = nsec;
        self.second = sec as f64 + nsec as f64 / 1e9;
    }
}

/// A point cloud paired with the pose it was captured at.
#[derive(Debug, Clone)]
pub struct CloudWithPose {
    pub cloud: Option<Arc<PointCloud>>,
    pub pose: PoseWithTime,
}

/// `planar_pose_graph`: a pose on the floor plane (x, y, yaw; z, roll and pitch dropped).
pub fn planar(rotation: &Mat3, translation: &Vec3) -> (Mat3, Vec3) {
    (
        mat3::yaw_and_tilt(rotation).0,
        [translation[0], translation[1], 0.0],
    )
}
/// A keyframe: its local and global poses, time, and body-frame cloud.
#[derive(Debug, Clone)]
pub struct KeyPoseWithCloud {
    pub rotation_local: Mat3,
    pub translation_local: Vec3,
    pub rotation_global: Mat3,
    pub translation_global: Vec3,
    pub time: f64,
    pub body_cloud: Option<Arc<PointCloud>>,
}

impl GscPgo {
    /// `planar_pose_graph`: the pose on the floor plane, and the tilt that levels its body-frame cloud (None when off).
    pub(crate) fn leveled(&self, pose: &PoseWithTime) -> Option<(PoseWithTime, Mat3)> {
        if !self.config.planar_pose_graph {
            return None;
        }
        let (turn, tilt) = mat3::yaw_and_tilt(&pose.rotation);
        let translation = &pose.translation;
        let level = PoseWithTime {
            rotation: turn,
            translation: [translation[0], translation[1], 0.0],
            ..pose.clone()
        };
        Some((level, tilt))
    }
    /// The speed sample (`recent_speed`); a pose repeated with a fresh stamp (some odometries do, ~2.7x) counts once.
    pub(crate) fn note_motion(&mut self, pose: &PoseWithTime) {
        if self
            .recent_motion
            .back()
            .is_none_or(|last| last.1 != pose.translation)
        {
            if self.recent_motion.len() > self.config.solve_speed_window_poses {
                self.recent_motion.pop_front();
            }
            self.recent_motion
                .push_back((pose.second, pose.translation));
        }
    }
    /// Keyframe gating by translation / rotation delta against the last keyframe's local pose.
    pub fn is_key_pose(&self, pose: &PoseWithTime) -> bool {
        if self.key_poses.is_empty() {
            return true;
        }
        let last_item = self.key_poses.last().unwrap();
        let delta_trans = mat3::norm(&mat3::sub(&pose.translation, &last_item.translation_local));
        let delta_deg =
            mat3::angular_distance(&pose.rotation, &last_item.rotation_local).to_degrees();
        delta_trans > self.config.keyframe_min_distance_meters
            || delta_deg > self.config.keyframe_min_rotation_degrees
    }

    /// Add the corners of the scan's body-frame box, placed where the scan was taken, to the next keyframe's box.
    pub(crate) fn note_scan_box(&mut self, cloud: &PointCloud, pose: &PoseWithTime) {
        let Some(first) = cloud.first() else {
            return;
        };
        let (mut low, mut high) = (*first, *first);
        for point in cloud {
            for axis in 0..3 {
                low[axis] = low[axis].min(point[axis]);
                high[axis] = high[axis].max(point[axis]);
            }
        }
        for corner in 0..8 {
            let pick = |axis: usize| if corner >> axis & 1 == 0 { low[axis] } else { high[axis] } as f64;
            let body = [pick(0), pick(1), pick(2)];
            self.scan_box_corners.push(mat3::add(
                &mat3::mat_vec(&pose.rotation, &body),
                &pose.translation,
            ));
        }
    }
    /// The box, in the keyframe frame `pose`, around the scan corners noted since the last keyframe (taken).
    fn take_scan_box(&mut self, pose: &PoseWithTime) -> [f32; 6] {
        let to_keyframe = mat3::transpose(&pose.rotation);
        let mut scan_box = crate::store::EMPTY_BOX;
        for corner in std::mem::take(&mut self.scan_box_corners) {
            let local = mat3::mat_vec(&to_keyframe, &mat3::sub(&corner, &pose.translation));
            for axis in 0..3 {
                scan_box[axis] = scan_box[axis].min(local[axis] as f32);
                scan_box[axis + 3] = scan_box[axis + 3].max(local[axis] as f32);
            }
        }
        scan_box
    }
    /// The scan's cloud minus points the previous scan already sent (`drop_reseen_points`), levelled by `tilt`.
    pub(crate) fn fresh_cloud(
        &mut self,
        cloud_with_pose: &CloudWithPose,
        tilt: Option<&Mat3>,
    ) -> Option<Arc<PointCloud>> {
        // re-sent points are matched where the odometry as given places them
        let cloud = if self.config.drop_reseen_points {
            self.drop_reseen(cloud_with_pose)
        } else {
            cloud_with_pose.cloud.clone()
        };
        match (tilt, cloud) {
            (Some(tilt), Some(cloud)) => Some(Arc::new(transform_cloud(&cloud, tilt, &[0.0; 3]))),
            (_, cloud) => cloud,
        }
    }
    /// Gather the scan; a due keyframe waits until `auto_aggregate_cloud_size` points are gathered (0: no waiting).
    pub(crate) fn gather(
        &mut self,
        pose: &PoseWithTime,
        cloud: Option<Arc<PointCloud>>,
        due: bool,
    ) -> (bool, Option<Arc<PointCloud>>) {
        if self.config.auto_aggregate_cloud_size == 0 {
            return (due, cloud);
        }
        if let Some(cloud) = &cloud {
            self.gathered
                .extend(transform_cloud(cloud, &pose.rotation, &pose.translation));
            if self.config.submap_resolution > 0.0 {
                self.gathered = voxel_downsample(&self.gathered, self.config.submap_resolution);
            }
        }
        if !due || self.gathered.len() < self.config.auto_aggregate_cloud_size {
            return (false, None);
        }
        // odometry frame -> body: p_body = R^T (p - t)
        let to_body = mat3::transpose(&pose.rotation);
        let offset = mat3::mat_vec(&to_body, &pose.translation).map(|component| -component);
        let body = transform_cloud(&std::mem::take(&mut self.gathered), &to_body, &offset);
        (true, Some(Arc::new(body)))
    }
    /// The scan's cloud without the points the scan before already sent (`drop_reseen_points`).
    fn drop_reseen(&mut self, cloud_with_pose: &CloudWithPose) -> Option<Arc<PointCloud>> {
        let cloud = cloud_with_pose.cloud.as_ref()?;
        let pose = &cloud_with_pose.pose;
        let placed: Vec<ReseenPoint> = transform_cloud(cloud, &pose.rotation, &pose.translation)
            .into_iter()
            .zip(cloud.iter())
            .map(|(odom, body)| ReseenPoint::new(odom, body))
            .collect();
        let previous = std::mem::take(&mut self.reseen_previous);
        let seen = reseen(&previous, &placed);
        let fresh: PointCloud = cloud
            .iter()
            .zip(&seen)
            .filter(|(_, &seen)| !seen)
            .map(|(point, _)| *point)
            .collect();
        self.reseen_previous = placed;
        Some(Arc::new(fresh))
    }
    /// Body speed (m/s): median over the newest `solve_speed_window_poses` steps between distinct odometry poses; NaN before two.
    pub(crate) fn recent_speed(&self) -> f64 {
        let mut speeds: Vec<f64> = self
            .recent_motion
            .iter()
            .zip(self.recent_motion.iter().skip(1))
            .filter(|(earlier, later)| later.0 > earlier.0)
            .map(|(earlier, later)| {
                mat3::norm(&mat3::sub(&later.1, &earlier.1)) / (later.0 - earlier.0)
            })
            .collect();
        if speeds.is_empty() {
            return f64::NAN;
        }
        speeds.sort_by(f64::total_cmp);
        speeds[speeds.len() / 2]
    }

    /// The keyframes' mean scan reach (m; `closure_search_radius` before any).
    pub(crate) fn mean_reach(&self) -> f64 {
        if self.keyframe_reach.1 > 0 {
            self.keyframe_reach.0 / self.keyframe_reach.1 as f64
        } else {
            self.config.closure_search_radius
        }
    }

    /// Add a keyframe at `pose`, placed by the current correction.
    pub(crate) fn insert_keyframe(&mut self, pose: &PoseWithTime, cloud: Option<Arc<PointCloud>>) {
        self.graph_version += 1;
        // stored voxelized at submap_resolution, as every use voxelizes it (a dense scan would otherwise be kept whole)
        let stored = match &cloud {
            Some(cloud) if self.config.submap_resolution > 0.0 => Some(Arc::new(voxel_downsample(
                cloud,
                self.config.submap_resolution,
            ))),
            _ => cloud.clone(),
        };
        // how far this keyframe's scan reaches, for loop_overlap's sensor range
        if let Some(stored) = &stored {
            let reach = crate::pointcloud::reach(stored, self.config.scan_reach_share);
            if reach > 0.0 {
                self.keyframe_reach.0 += reach;
                self.keyframe_reach.1 += 1;
            }
        }
        // with a premap: its own and the keyframes before it, as the premap's are aggregated (`Premap::place_recognition_clouds`)
        let cloud = if self.relocalization.is_some() {
            let half_range = self.config.target_half_range(1);
            let first = self.key_poses.len().saturating_sub(half_range);
            let before = (first..self.key_poses.len()).map(|keyframe_id| {
                let fixed = self.key_poses.fixed(keyframe_id);
                (
                    fixed.rotation_local,
                    fixed.translation_local,
                    self.key_poses.body_cloud(keyframe_id),
                )
            });
            let own = std::iter::once((pose.rotation, pose.translation, cloud.clone()));
            crate::relocalization::premap::aggregate_cloud(
                (&pose.rotation, &pose.translation),
                before.chain(own),
                self.config.submap_resolution,
            )
        } else {
            cloud
        };
        // the cloud as it arrived is what place recognition (the scan_context module, from `keyframe_cloud`) indexes
        self.newest_keyframe_cloud = cloud;
        // placed by the current correction (`KeyFrames::global` rides it on the odometry pose when read)
        let scan_box = self.take_scan_box(pose);
        self.key_poses.push(
            crate::store::KeyFixed::new(pose.rotation, pose.translation, pose.second, stored)
                .with_scan_box(scan_box),
        );
        self.simplify_step();
    }
}

/// A scan point in the odometry frame and how far f32 rounding can have moved it there (per axis, m).
#[derive(Debug, Clone, Copy)]
pub(crate) struct ReseenPoint {
    odom: [f32; 3],
    rounding: f64,
}

impl ReseenPoint {
    /// Rounding bound: half an f32 ulp (EPSILON / 2) of the odometry frame's largest coordinate plus the body point's length.
    fn new(odom: [f32; 3], body: &[f32; 3]) -> ReseenPoint {
        let largest = |point: &[f32; 3]| {
            point.iter().fold(0.0f64, |max_abs, component| {
                max_abs.max((*component as f64).abs())
            })
        };
        let length = |point: &[f32; 3]| {
            point
                .iter()
                .map(|component| (*component as f64).powi(2))
                .sum::<f64>()
                .sqrt()
        };
        ReseenPoint {
            odom,
            rounding: f32::EPSILON as f64 / 2.0 * (largest(&odom) + length(body)),
        }
    }
}

/// Which `scan` points re-send a `previous` point (within both roundings per axis); cell = 2x max tolerance, so 2x2x2 cells suffice.
pub(crate) fn reseen(previous: &[ReseenPoint], scan: &[ReseenPoint]) -> Vec<bool> {
    let largest = |points: &[ReseenPoint]| {
        points.iter().fold(0.0f64, |max_rounding, point| {
            max_rounding.max(point.rounding)
        })
    };
    let cell = 2.0 * (largest(previous) + largest(scan));
    if previous.is_empty() || cell == 0.0 {
        return scan
            .iter()
            .map(|point| {
                previous
                    .iter()
                    .any(|candidate| candidate.odom == point.odom)
            })
            .collect();
    }
    let index = |coordinate: f32| (coordinate as f64 / cell).floor() as i64;
    let mut grid: std::collections::HashMap<[i64; 3], Vec<usize>> =
        std::collections::HashMap::new();
    for (point_index, point) in previous.iter().enumerate() {
        grid.entry(point.odom.map(index))
            .or_default()
            .push(point_index);
    }
    scan.iter()
        .map(|point| {
            let home = point.odom.map(index);
            let side = |axis: usize| {
                let within = point.odom[axis] as f64 / cell - home[axis] as f64;
                if within < 0.5 {
                    -1
                } else {
                    1
                }
            };
            let sides = [side(0), side(1), side(2)];
            (0..8).any(|corner: usize| {
                let key: [i64; 3] = std::array::from_fn(|axis| {
                    home[axis] + ((corner >> axis) & 1) as i64 * sides[axis]
                });
                grid.get(&key).is_some_and(|near| {
                    near.iter().any(|&candidate_index| {
                        let earlier = &previous[candidate_index];
                        let tolerance = point.rounding + earlier.rounding;
                        (0..3).all(|axis| {
                            ((point.odom[axis] - earlier.odom[axis]) as f64).abs() <= tolerance
                        })
                    })
                })
            })
        })
        .collect()
}

#[cfg(test)]
mod reseen_tests {
    use super::*;

    /// A scan's body-frame cloud of odometry-frame `points` seen from (rotation, translation), stored as f32.
    fn seen_from(points: &[[f32; 3]], rotation: &Mat3, translation: &Vec3) -> PointCloud {
        let to_body = mat3::transpose(rotation);
        let offset = mat3::mat_vec(&to_body, translation).map(|component| -component);
        transform_cloud(points, &to_body, &offset)
    }

    fn placed(body: &[[f32; 3]], rotation: &Mat3, translation: &Vec3) -> Vec<ReseenPoint> {
        transform_cloud(body, rotation, translation)
            .into_iter()
            .zip(body)
            .map(|(odom, body)| ReseenPoint::new(odom, body))
            .collect()
    }

    /// Half the points re-sent from a new pose, near and 500 m from the origin: every copy found, a point 1 mm away is not.
    #[test]
    fn re_sent_points_are_found_at_any_distance_from_the_origin() {
        for origin in [[0.0, 0.0, 0.0], [512.3, -487.9, 3.1]] {
            let mut state = 7u64;
            let mut uniform = move || {
                state = state
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                (state >> 11) as f64 / (1u64 << 53) as f64
            };
            let points: Vec<[f32; 3]> = (0..4000)
                .map(|_| {
                    std::array::from_fn(|axis| (origin[axis] + 30.0 * (uniform() - 0.5)) as f32)
                })
                .collect();
            let (first, second) = (
                (
                    mat3::rot_z(0.3),
                    [origin[0] + 0.5, origin[1] - 1.0, origin[2] + 0.2],
                ),
                (
                    mat3::rot_z(1.9),
                    [origin[0] - 2.0, origin[1] + 0.7, origin[2] + 0.3],
                ),
            );
            let previous = placed(&seen_from(&points, &first.0, &first.1), &first.0, &first.1);
            // re-sent: the even points; new: a point 1 mm off each odd one
            let next: Vec<[f32; 3]> = points
                .iter()
                .enumerate()
                .map(|(index, point)| {
                    if index % 2 == 0 {
                        *point
                    } else {
                        [point[0] + 1e-3, point[1], point[2]]
                    }
                })
                .collect();
            let scan = placed(
                &seen_from(&next, &second.0, &second.1),
                &second.0,
                &second.1,
            );
            let seen = reseen(&previous, &scan);
            let missed = (0..next.len())
                .filter(|index| index % 2 == 0 && !seen[*index])
                .count();
            let false_copies = (0..next.len())
                .filter(|index| index % 2 == 1 && seen[*index])
                .count();
            assert_eq!((missed, false_copies), (0, 0), "origin {origin:?}");
            // the copies are not bit-identical, so the tolerance is doing the work
            let differ = (0..next.len())
                .filter(|index| index % 2 == 0 && scan[*index].odom != previous[*index].odom)
                .count();
            assert!(
                differ > next.len() / 10,
                "origin {origin:?}: {differ} copies differ"
            );
        }
    }
}
