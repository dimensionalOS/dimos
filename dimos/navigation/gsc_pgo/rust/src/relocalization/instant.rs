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

//! The instant path's parts of relocalization: the start location (its check, its candidates, the named locations bent
//! with the map) and the two maps' own between-cloud gap scales the correlative score weighs fits at.

use rayon::prelude::*;

use crate::config::Config;
use crate::mat3::Mat3;
use crate::mat3::Vec3;
use crate::pointcloud::{transform_cloud, voxel_downsample, KdTree, PointCloud};
use crate::relocalization::{compose, correlative, invert, yaw_of, CrossMapCandidate};
use crate::state::GscPgo;

impl GscPgo {
    /// Whether the loaded premap has the configured start location (none configured passes).
    pub fn check_start_location(&self) -> Result<(), String> {
        let name = &self.config.relocalization_start_location;
        match self.premap() {
            Some(premap) if !name.is_empty() && premap.named_location(name).is_none() => Err(format!(
                "relocalization_start_location {name:?} is not a named location of premap {:?} (it has {:?}); add it with the Map Editor's named locations",
                premap.name,
                premap
                    .landmarks
                    .iter()
                    .filter_map(|l| l.named.as_ref().map(|(n, _)| n.clone()))
                    .collect::<Vec<_>>()
            )),
            _ => Ok(()),
        }
    }
    /// Each premap named location's pose in the premap frame, bent with the map: its nearest keyframe's map pose now
    /// times its offset from that keyframe, through the placement back into the premap frame (a free point with one
    /// sighting solves to exactly this, so it is computed rather than added to the solve). Unplaced: as loaded.
    pub fn premap_named_locations(&self) -> Vec<(String, Mat3, Vec3)> {
        let Some(relocalization) = &self.relocalization else {
            return Vec::new();
        };
        let premap = &relocalization.premap;
        premap
            .landmarks
            .iter()
            .filter_map(|landmark| {
                let (name, heading) = landmark.named.as_ref()?;
                let Some(placement) = relocalization.placement else {
                    return Some((name.clone(), *heading, landmark.position));
                };
                let k = premap.keyframe_nearest(&landmark.position)?;
                let keyframe = &premap.keyframes[k];
                let to_keyframe = invert((&keyframe.rotation, &keyframe.position));
                let from_keyframe = compose(
                    (&to_keyframe.0, &to_keyframe.1),
                    (heading, &landmark.position),
                );
                let map_pose = relocalization.map_pose(k)?;
                let in_map = compose(
                    (&map_pose.0, &map_pose.1),
                    (&from_keyframe.0, &from_keyframe.1),
                );
                let back = invert((&placement.rotation, &placement.translation));
                let (rotation, position) = compose((&back.0, &back.1), (&in_map.0, &in_map.1));
                Some((name.clone(), rotation, position))
            })
            .collect()
    }

    /// The premap's between-cloud scale: 1.4826 · the median over its keyframes of each one's median gap to its
    /// neighbours' submap (the target a cross fit uses, less itself) at their saved poses. Measured once.
    pub(crate) fn premap_sigma(&self) -> Option<f64> {
        let relocalization = self.relocalization.as_ref()?;
        let config = &self.config;
        *relocalization.premap_sigma.get_or_init(|| {
            let premap = &relocalization.premap;
            let resolution = self.config.submap_resolution;
            let half_range = self.config.target_half_range(1);
            let medians: Vec<f32> = (0..premap.keyframes.len())
                .into_par_iter()
                .filter_map(|k| {
                    let keyframe = &premap.keyframes[k];
                    let cloud = relocalization.clouds.get(k, keyframe.cloud.as_ref()?);
                    let to_k = invert((&keyframe.rotation, &keyframe.position));
                    let handles: Vec<_> = (k.saturating_sub(half_range)
                        ..=(k + half_range).min(premap.keyframes.len() - 1))
                        .filter(|&n| n != k)
                        .filter_map(|n| {
                            let other = &premap.keyframes[n];
                            let (rotation, translation) =
                                compose((&to_k.0, &to_k.1), (&other.rotation, &other.position));
                            Some((
                                relocalization.clouds.get(n, other.cloud.as_ref()?),
                                rotation,
                                translation,
                            ))
                        })
                        .collect();
                    let neighbours: Vec<(&PointCloud, Mat3, Vec3)> = handles
                        .iter()
                        .map(|(points, r, t)| (points.voxelized(resolution), *r, *t))
                        .collect();
                    median_gap(config, cloud.voxelized(resolution), &neighbours).map(|g| g as f32)
                })
                .collect();
            correlative::mad_scale(&medians)
        })
    }

    /// Each new live keyframe's median gap to the recent live keyframes before it, at their live poses.
    pub(crate) fn measure_live_gaps(&mut self) {
        let Some(relocalization) = self.relocalization.as_ref() else {
            return;
        };
        let resolution = self.config.submap_resolution;
        let half_range = self.config.target_half_range(1);
        let mut found = Vec::new();
        for k in (relocalization.live_gaps.len() + 1)..self.key_poses.len() {
            let Some(body) = self.key_poses.body_cloud(k) else {
                found.push(f64::NAN);
                continue;
            };
            let to_k = invert((&self.key_poses.rotation(k), &self.key_poses.position(k)));
            let clouds: Vec<(PointCloud, Mat3, Vec3)> = (k.saturating_sub(half_range)..k)
                .filter_map(|n| {
                    let points = self.key_poses.body_cloud(n)?;
                    let (rotation, translation) = compose(
                        (&to_k.0, &to_k.1),
                        (&self.key_poses.rotation(n), &self.key_poses.position(n)),
                    );
                    Some((voxel_downsample(&points, resolution), rotation, translation))
                })
                .collect();
            let neighbours: Vec<(&PointCloud, Mat3, Vec3)> =
                clouds.iter().map(|(c, r, t)| (c, *r, *t)).collect();
            found.push(
                median_gap(
                    &self.config,
                    &voxel_downsample(&body, resolution),
                    &neighbours,
                )
                .unwrap_or(f64::NAN),
            );
        }
        let relocalization = self.relocalization.as_mut().expect("checked above");
        if relocalization.live_gaps.is_empty() && self.key_poses.len() > 1 {
            // keyframe 0 has nothing before it
            relocalization.live_gaps.push(f64::NAN);
        }
        relocalization.live_gaps.extend(found);
    }

    /// The live side's between-cloud scale: 1.4826 · the median of its keyframes' median gaps so far; None before one.
    pub(crate) fn live_sigma(&self) -> Option<f64> {
        let gaps: Vec<f32> = self
            .relocalization
            .as_ref()?
            .live_gaps
            .iter()
            .filter(|g| g.is_finite())
            .map(|&g| g as f32)
            .collect();
        correlative::mad_scale(&gaps)
    }

    /// Unplaced, with a start location: each new live keyframe is proposed as standing at that named location (its
    /// pose seeds the fit), wherever the robot really is; the fit's posterior then accepts or refuses it like any other.
    pub(crate) fn propose_start_location(&mut self) {
        let keyframes = self.key_poses.len();
        let name = self.config.relocalization_start_location.clone();
        let Some(relocalization) = self.relocalization.as_mut() else {
            return;
        };
        if name.is_empty() || relocalization.placement.is_some() {
            relocalization.start_proposed = keyframes;
            return;
        }
        let premap = &relocalization.premap;
        let Some((heading, at)) = premap.landmarks.iter().find_map(|l| match &l.named {
            Some((n, heading)) if *n == name => Some((*heading, l.position)),
            _ => None,
        }) else {
            return;
        };
        let Some(target) = premap.keyframe_nearest(&at) else {
            return;
        };
        let keyframe = &premap.keyframes[target];
        // the robot at the location, in the target keyframe's frame (its height the keyframe's own)
        let back = invert((&keyframe.rotation, &keyframe.position));
        let (rotation, offset) = compose((&back.0, &back.1), (&heading, &at));
        let yaw = yaw_of(&rotation);
        for query in relocalization.start_proposed..keyframes {
            relocalization.inbox.push(CrossMapCandidate {
                query,
                target,
                yaw,
                offset: [offset[0], offset[1], 0.0],
                score: f64::NAN,
                look_alikes: Vec::new(),
            });
        }
        relocalization.start_proposed = keyframes;
    }
}

/// Median gap (m) of `cloud`'s sampled points to `neighbours` (clouds with their pose in `cloud`'s frame), on the
/// submap grid; None without neighbours.
fn median_gap(
    config: &Config,
    cloud: &PointCloud,
    neighbours: &[(&PointCloud, Mat3, Vec3)],
) -> Option<f64> {
    let mut submap = PointCloud::new();
    for (points, rotation, translation) in neighbours {
        submap.extend(transform_cloud(points, rotation, translation));
    }
    let submap = voxel_downsample(&submap, config.submap_resolution);
    if submap.len() < 3 {
        return None;
    }
    let tree = KdTree::build(&submap, config.kd_tree_leaf_points);
    let points = correlative::samples(cloud, config.closure_likelihood_width_samples);
    let mut gaps = correlative::gaps(&points, &tree);
    gaps.retain(|g| g.is_finite());
    gaps.sort_by(f32::total_cmp);
    gaps.get(gaps.len() / 2).map(|&g| g as f64)
}
