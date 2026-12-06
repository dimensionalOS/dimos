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

//! GSC: lidar keyframe loop closure (closure candidates + ICP) and pose graph optimization; `gsc_pgo::GscPgo` is the entrypoint.

pub mod gsc_pgo;

// the stages, in pipeline order
pub mod candidates;
pub mod closure_check;
pub mod closures;
pub mod commonality;
pub mod extension;
pub mod keyframes;
pub mod loop_overlap;
pub mod odometry_error_estimate;
#[cfg(feature = "native")]
pub mod publish;
pub mod relocalization;
pub mod schedule;
pub mod solve;
pub mod uncertainty_range;
pub mod yank_gate;

// what the stages share
pub use dimos_scan_context::closure_candidate;
pub mod config;
pub mod diagnostics;
pub mod location_constraint;
pub mod mat3;
pub mod pointcloud;
pub mod state;
pub mod store;

#[cfg(feature = "native")]
pub mod offline;
