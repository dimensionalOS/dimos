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

//! GSC: lidar keyframe loop closure (Scan Context + ICP) and pose graph optimization. `gsc_pgo` is the entrypoint: its
//! `GscPgo` methods run the stages below in order, one call per step.

pub mod gsc_pgo;

// the stages, in pipeline order
pub mod keyframes;
pub mod candidates;
pub mod closure_check;
pub mod yank_gate;
pub mod medium_buffer;
pub mod commonality;
pub mod uncertainty_range;
pub mod extension;
pub mod closures;
pub mod solve;
#[cfg(feature = "native")]
pub mod publish;
pub mod loop_overlap;
pub mod odometry_error_estimate;
pub mod schedule;

// what the stages share
pub mod config;
pub mod diagnostics;
pub mod location_constraint;
pub mod mat3;
pub mod pointcloud;
pub mod state;
pub mod store;

#[cfg(feature = "native")]
pub mod offline;
