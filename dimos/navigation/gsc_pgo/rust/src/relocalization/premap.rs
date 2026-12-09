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

//! A prior map (premap): its keyframes in its own frame, its saved pose graph edges, landmarks and scan context settings.

use std::sync::Arc;

use rayon::prelude::*;

use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::PointCloud;
use crate::solve::Edge;

/// One premap keyframe: its data time (in the premap's recording), solved pose in the premap frame, body-frame cloud.
#[derive(Clone, Debug)]
pub struct PremapKeyframe {
    pub time: f64,
    pub rotation: Mat3,
    pub position: Vec3,
    pub cloud: Option<Arc<PointCloud>>,
    /// Its odometry pose (rotation, position) when the premap stores one: what place recognition aggregates with.
    pub odometry: Option<(Mat3, Vec3)>,
}

/// A landmark the premap placed: its id (as live sightings name it), position in the premap frame, covariance (m²).
#[derive(Clone, Debug)]
pub struct PremapLandmark {
    pub id: u64,
    /// When it was seen (NaN for a named location: it hangs on its nearest keyframe instead).
    pub time: f64,
    pub position: Vec3,
    pub covariance: Mat3,
    /// A named location's name and heading (the Map Editor's named locations; tags have none).
    pub named: Option<(String, Mat3)>,
}

/// The scan context settings the premap's descriptors were made with; a live run must use them for its own to compare.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PremapScanContext {
    pub num_rings: i32,
    pub num_sectors: i32,
    pub max_range_m: f64,
    pub lidar_height_m: f64,
    pub top_k: i32,
    pub match_threshold: f64,
}

/// A prior map: keyframes in its own frame, odometry and loop edges between them (`Edge` with keyframe indices).
#[derive(Clone, Debug, Default)]
pub struct Premap {
    pub name: String,
    pub keyframes: Vec<PremapKeyframe>,
    pub odometry_edges: Vec<Edge>,
    pub loop_edges: Vec<Edge>,
    pub landmarks: Vec<PremapLandmark>,
    pub scan_context: Option<PremapScanContext>,
    /// Its own fits' ranked costs (`calibration`), which relocalization's confidence needs.
    pub calibration: Option<crate::relocalization::calibration::Calibration>,
}

impl Premap {
    /// The keyframe nearest premap point `position`.
    pub fn keyframe_nearest(&self, position: &Vec3) -> Option<usize> {
        (0..self.keyframes.len()).min_by(|&a, &b| {
            let gap = |k: usize| mat3::norm(&mat3::sub(&self.keyframes[k].position, position));
            gap(a).total_cmp(&gap(b))
        })
    }
    /// The named location `name`'s position in the premap frame.
    pub fn named_location(&self, name: &str) -> Option<Vec3> {
        self.landmarks
            .iter()
            .find(|l| l.named.as_ref().is_some_and(|(n, _)| n == name))
            .map(|l| l.position)
    }
    /// The keyframe nearest data time `time`.
    pub fn keyframe_at(&self, time: f64) -> Option<usize> {
        let after = self.keyframes.partition_point(|k| k.time < time);
        [
            after.checked_sub(1),
            (after < self.keyframes.len()).then_some(after),
        ]
        .into_iter()
        .flatten()
        .min_by(|&a, &b| {
            let gap = |k: usize| (self.keyframes[k].time - time).abs();
            gap(a).total_cmp(&gap(b))
        })
    }
    /// Landmark `landmark` as seen from its time-nearest keyframe (a named location: its nearest keyframe):
    /// (keyframe, body-frame position, body-frame covariance).
    pub fn landmark_in_keyframe(&self, landmark: &PremapLandmark) -> Option<(usize, Vec3, Mat3)> {
        let k = if landmark.named.is_some() {
            self.keyframe_nearest(&landmark.position)?
        } else {
            self.keyframe_at(landmark.time)?
        };
        let keyframe = &self.keyframes[k];
        let back = mat3::transpose(&keyframe.rotation);
        Some((
            k,
            mat3::mat_vec(&back, &mat3::sub(&landmark.position, &keyframe.position)),
            mat3::mat_mul(
                &mat3::mat_mul(&back, &landmark.covariance),
                &keyframe.rotation,
            ),
        ))
    }
    /// Each keyframe's place-recognition cloud: it and the `half_range` before it, in its body frame, on a `resolution` grid.
    pub fn place_recognition_clouds(
        &self,
        half_range: usize,
        resolution: f64,
    ) -> Vec<Option<Arc<PointCloud>>> {
        let by_odometry = self.keyframes.iter().all(|k| k.odometry.is_some());
        let pose = |keyframe: &PremapKeyframe| match keyframe.odometry {
            Some(odometry) if by_odometry => odometry,
            _ => (keyframe.rotation, keyframe.position),
        };
        (0..self.keyframes.len())
            .into_par_iter()
            .map(|k| {
                let window = k.saturating_sub(half_range)..=k;
                let poses = window.clone().map(|j| {
                    let (rotation, position) = pose(&self.keyframes[j]);
                    (rotation, position, self.keyframes[j].cloud.clone())
                });
                let (rotation, position) = pose(&self.keyframes[k]);
                aggregate_cloud((&rotation, &position), poses, resolution)
            })
            .collect()
    }
    /// The mean xy variance (m²) of its odometry edges' translations: how loosely the saved map holds its keyframes.
    pub fn mean_step_xy_variance(&self) -> f64 {
        if self.odometry_edges.is_empty() {
            return f64::NAN;
        }
        self.odometry_edges
            .iter()
            .map(|e| (e.variances[3] + e.variances[4]) / 2.0)
            .sum::<f64>()
            / self.odometry_edges.len() as f64
    }
}

/// Clouds posed in one frame (rotation, position, body cloud) moved into the body frame at `here` and voxelized; None if none has a cloud.
pub fn aggregate_cloud(
    here: (&Mat3, &Vec3),
    clouds: impl Iterator<Item = (Mat3, Vec3, Option<Arc<PointCloud>>)>,
    resolution: f64,
) -> Option<Arc<PointCloud>> {
    let back = mat3::transpose(here.0);
    let mut stacked = PointCloud::new();
    let mut any = false;
    for (rotation, position, cloud) in clouds {
        let Some(cloud) = cloud else {
            continue;
        };
        any = true;
        let rotation_here = mat3::mat_mul(&back, &rotation);
        let position_here = mat3::mat_vec(&back, &mat3::sub(&position, here.1));
        let thinned = if resolution > 0.0 {
            crate::pointcloud::voxel_downsample(&cloud, resolution)
        } else {
            cloud.to_vec()
        };
        stacked.extend(crate::pointcloud::transform_cloud(
            &thinned,
            &rotation_here,
            &position_here,
        ));
    }
    if !any {
        return None;
    }
    Some(Arc::new(if resolution > 0.0 {
        crate::pointcloud::voxel_downsample(&stacked, resolution)
    } else {
        stacked
    }))
}
