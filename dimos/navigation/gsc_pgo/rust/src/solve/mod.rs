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

//! Stage 7, the solve: the pose graph over keyframe poses, solved on a background thread, then adopted as the map.

pub mod adoption;
pub mod covariance;
pub mod dispatch;
pub mod edges;
pub mod factors;
pub mod gnc;
pub mod graph_simplify;
pub mod landmarks;
pub mod levenberg_marquardt;
pub mod noise;
pub mod odometry_evidence;
pub mod residuals;
pub mod solve_log;
pub mod world_positions;

pub use edges::*;
pub use gnc::*;
pub use odometry_evidence::consistent_closures;
pub use solve_log::solve_log_path;

pub use landmarks::LandmarkSighting;
pub use noise::{blocks6, mat6_mul, transpose6, Mat6, Noise};
pub use world_positions::{solve_with_priors, PositionPrior};
