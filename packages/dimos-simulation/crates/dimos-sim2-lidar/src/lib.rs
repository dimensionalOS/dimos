// Copyright 2026-2027 Dimensional Inc.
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

//! sim2's lidar library: scan patterns, sampling, sweep scheduling/casting and PointCloud2 encoding, shared by the sim2_lidar NativeModule binary and its tests.

pub mod constants;
pub mod pattern;
pub mod pointcloud;
pub mod response;
pub mod sampling;
pub mod scene_cache;
pub mod sweep;
