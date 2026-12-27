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

//! Scan Context place recognition (Kim & Kim 2018) over lidar keyframes: each new keyframe's matches become `ClosureCandidate`s.

pub mod closure_candidate;
pub mod descriptor;
pub mod index;
#[cfg(feature = "native")]
pub mod keyframe_clouds;
