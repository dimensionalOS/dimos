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

//! sim2's ray casts in Rust: a scene of Embree BVHs and MuJoCo's analytic geoms, and a simulated lidar's whole sweep against it.

pub mod embree;
pub mod lidar;
pub mod pattern;
pub mod scene;
pub mod shapes;

#[cfg(feature = "python")]
mod python;
