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

//! sim2's ray casts on the GPU through wgpu's ray queries (Vulkan on Linux, Metal on macOS): the Embree scene's (sim2_ray_scene) drop-in, and a lidar's whole sweep cast, noised and packed as PointCloud2 data in one submission.

pub mod scene;

#[cfg(feature = "python")]
mod python;
