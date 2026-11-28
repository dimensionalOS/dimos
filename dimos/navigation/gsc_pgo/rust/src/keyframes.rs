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

//! Stage 1, inputs and keyframes: per scan, the speed sample, the scan box, dedup of re-sent points, the keyframe trigger and
//! aggregation; then the keyframe itself (voxelized cloud, reach, scan context descriptor).

use std::sync::Arc;

use crate::candidates::similarity_discovery;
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
    (mat3::yaw_and_tilt(rotation).0, [translation[0], translation[1], 0.0])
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
        let t = &pose.translation;
        let level = PoseWithTime {
            rotation: turn,
            translation: [t[0], t[1], 0.0],
            ..pose.clone()
        };
        Some((level, tilt))
    }
    /// The speed sample (`recent_speed`): an odometry that repeats each pose with a fresh stamp (huge's
    /// fastlio_odometry, ~2.7x) counts each pose once.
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
        for p in cloud {
            for axis in 0..3 {
                low[axis] = low[axis].min(p[axis]);
                high[axis] = high[axis].max(p[axis]);
            }
        }
        for corner in 0..8 {
            let pick = |axis: usize| if corner >> axis & 1 == 0 { low[axis] } else { high[axis] } as f64;
            let body = [pick(0), pick(1), pick(2)];
            self.scan_box_corners
                .push(mat3::add(&mat3::mat_vec(&pose.rotation, &body), &pose.translation));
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
    /// The scan's cloud as a keyframe gathers it: without the points the scan before already sent (`drop_reseen_points`),
    /// levelled by `tilt` (`planar_pose_graph`).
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
    /// Gather the scan; a due keyframe is made once gathered points reach `auto_aggregate_cloud_size` (cloud in its body
    /// frame), else it waits; with 0, every due scan is a keyframe of its own cloud.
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
        let offset = mat3::mat_vec(&to_body, &pose.translation).map(|v| -v);
        let body = transform_cloud(&std::mem::take(&mut self.gathered), &to_body, &offset);
        (true, Some(Arc::new(body)))
    }
    /// The scan's cloud without the points the scan before already sent (`drop_reseen_points`).
    fn drop_reseen(&mut self, cloud_with_pose: &CloudWithPose) -> Option<Arc<PointCloud>> {
        let cloud = cloud_with_pose.cloud.as_ref()?;
        let pose = &cloud_with_pose.pose;
        let key = |p: &[f32; 3]| p.map(|v| (v as f64 * 1e4).round() as i64);
        let placed: Vec<[i64; 3]> = transform_cloud(cloud, &pose.rotation, &pose.translation)
            .iter()
            .map(key)
            .collect();
        let fresh: PointCloud = cloud
            .iter()
            .zip(&placed)
            .filter(|(_, k)| !self.reseen_previous.contains(*k))
            .map(|(p, _)| *p)
            .collect();
        self.reseen_previous = placed.into_iter().collect();
        Some(Arc::new(fresh))
    }
    /// Body speed (m/s): median over the newest `solve_speed_window_poses` steps between distinct odometry poses; NaN before two.
    pub(crate) fn recent_speed(&self) -> f64 {
        let mut speeds: Vec<f64> = self
            .recent_motion
            .iter()
            .zip(self.recent_motion.iter().skip(1))
            .filter(|(a, b)| b.0 > a.0)
            .map(|(a, b)| mat3::norm(&mat3::sub(&b.1, &a.1)) / (b.0 - a.0))
            .collect();
        if speeds.is_empty() {
            return f64::NAN;
        }
        speeds.sort_by(f64::total_cmp);
        speeds[speeds.len() / 2]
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
            let reach = similarity_discovery::auto_max_range(stored, self.config.scan_reach_share);
            if reach > 0.0 {
                self.keyframe_reach.0 += reach;
                self.keyframe_reach.1 += 1;
            }
        }
        // scan context descriptor and ring key (empty without a cloud); a non-positive max range is set once from the first cloud
        if let Some(cloud) = &cloud {
            if self.scan_context_config.max_range_m <= 0.0 {
                let auto_range = similarity_discovery::auto_max_range(cloud, self.config.scan_reach_share);
                if auto_range > 0.0 {
                    self.scan_context_config.max_range_m = auto_range;
                    eprintln!(
                        "scan-context: auto ring range = {auto_range:.2} m (from cloud extent)"
                    );
                }
            }
        }
        let descriptor = match &cloud {
            Some(cloud) if self.scan_context_config.max_range_m > 0.0 => {
                similarity_discovery::make_descriptor(cloud, &self.scan_context_config)
            }
            _ => similarity_discovery::Descriptor::empty(),
        };
        // an empty descriptor's ring key is empty too
        self.scan_context_ring_keys
            .push(similarity_discovery::make_ring_key(&descriptor));
        // placed by the current correction (`KeyFrames::global` rides it on the odometry pose when read)
        let scan_box = self.take_scan_box(pose);
        self.key_poses.push(
            crate::store::KeyFixed::new(pose.rotation, pose.translation, pose.second, stored, Arc::new(descriptor))
                .with_scan_box(scan_box),
        );
        self.simplify_step();
    }
}
