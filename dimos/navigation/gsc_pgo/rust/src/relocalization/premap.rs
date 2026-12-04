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
}

/// A landmark the premap placed: its id (as live sightings name it), position in the premap frame, covariance (m²).
#[derive(Clone, Debug)]
pub struct PremapLandmark {
    pub id: u64,
    pub time: f64,
    pub position: Vec3,
    pub covariance: Mat3,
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
}

impl Premap {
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
    /// Landmark `landmark` as seen from its time-nearest keyframe: (keyframe, body-frame position, body-frame covariance).
    pub fn landmark_in_keyframe(&self, landmark: &PremapLandmark) -> Option<(usize, Vec3, Mat3)> {
        let k = self.keyframe_at(landmark.time)?;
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
