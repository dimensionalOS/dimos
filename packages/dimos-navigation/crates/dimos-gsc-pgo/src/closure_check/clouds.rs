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

//! Keyframe clouds as closure searches use them: each keyframe's scan voxelized and range-binned once, and stacked target submaps.

use std::sync::{Arc, Mutex, OnceLock};

use crate::closure_check::{connection_fit, ClosureSearch};
use crate::pointcloud::{transform_cloud, voxel_downsample, PointCloud};

/// One keyframe's body-frame scan, lazily voxelized and range-binned; pose-independent, so solves never stale it.
pub struct KeyframeCloud {
    body: Arc<PointCloud>,
    voxelized: OnceLock<PointCloud>,
    bins: OnceLock<Arc<connection_fit::RangeBins>>,
}

impl KeyframeCloud {
    pub(crate) fn voxelized(&self, resolution: f64) -> &PointCloud {
        self.voxelized
            .get_or_init(|| voxel_downsample(&self.body, resolution))
    }
    pub(crate) fn bins(&self) -> Arc<connection_fit::RangeBins> {
        self.bins
            .get_or_init(|| Arc::new(connection_fit::RangeBins::build(&self.body)))
            .clone()
    }
}

/// The keyframes' `KeyframeCloud`s, shared by the searches.
#[derive(Default)]
pub struct KeyframeClouds {
    entries: Mutex<std::collections::HashMap<usize, Arc<KeyframeCloud>>>,
}

impl KeyframeClouds {
    pub(crate) fn get(&self, keyframe_id: usize, body: &Arc<PointCloud>) -> Arc<KeyframeCloud> {
        self.entries
            .lock()
            .unwrap()
            .entry(keyframe_id)
            .or_insert_with(|| {
                Arc::new(KeyframeCloud {
                    body: body.clone(),
                    voxelized: OnceLock::new(),
                    bins: OnceLock::new(),
                })
            })
            .clone()
    }
    /// Drop keyframe `keyframe_id`'s entry (it was simplified away and no search can ask for it again).
    pub(crate) fn forget(&self, keyframe_id: usize) {
        self.entries.lock().unwrap().remove(&keyframe_id);
    }
}

impl ClosureSearch {
    /// Global-frame cloud of keyframes `ids`, voxel-downsampled at `submap_resolution`.
    pub(crate) fn stacked_cloud(&self, ids: impl Iterator<Item = usize>) -> PointCloud {
        let resolution = self.config.submap_resolution;
        let mut cloud = PointCloud::new();
        for keyframe_id in ids {
            let key_pose = &self.key_poses.get(keyframe_id);
            if let Some(body_cloud) = &key_pose.body_cloud {
                cloud.extend(transform_cloud(
                    self.keyframe_clouds
                        .get(keyframe_id, body_cloud)
                        .voxelized(resolution),
                    &key_pose.rotation_global,
                    &key_pose.translation_global,
                ));
            }
        }
        voxel_downsample(&cloud, resolution)
    }
}
