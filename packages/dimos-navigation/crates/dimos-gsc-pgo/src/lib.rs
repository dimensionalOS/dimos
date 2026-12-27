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

// the stages (numbered in pipeline order)

/// 2. the newest keyframe's place match (scan context, else position) becomes a proposal
pub mod candidates;
/// 3. a `ClosureSearch` checks one candidate off the scan thread (degeneracy, ICP, uninformative, evidence; `fast_match`)
pub mod closure_check;
/// 7. commits a passing closure into the graph
pub mod closures;
pub mod commonality;
/// 6. a match inside the uncertainty range fits more source clouds round by round until it leaves it
pub mod extension;
/// 1. speed sample, scan box, dedup of re-sent points, keyframe trigger, aggregation, the keyframe
pub mod keyframes;
/// 9. the loop-overlap pressure
pub mod loop_overlap;
/// 9. the odometry error estimate (stated, from the lidar range, and learned)
pub mod odometry_error_estimate;
/// 8. the messages and dump files the drivers send / write
#[cfg(feature = "native")]
pub mod publish;
pub mod relocalization;
/// 10. every job holds for its estimated scans in deterministic mode
pub mod schedule;
/// 7. GNC + Huber over odometry and closures on a background thread, adopted as the map
pub mod solve;
/// 5. the evidence / bar band between a clear reject and a clear accept
pub mod uncertainty_range;
/// 4. the evidence a match needs grows with its yank and its look-alike places
pub mod yank_gate;

// what the stages share
pub mod closure_candidate;
pub mod config;
pub mod diagnostics;
pub mod location_constraint;
pub mod mat3;
pub mod pointcloud;
pub mod state;
pub mod store;

#[cfg(feature = "native")]
pub mod offline;
