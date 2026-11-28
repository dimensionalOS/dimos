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

//! Stage 2, finding candidates: per keyframe, its place match (`similarity_discovery`: scan context, else the nearest
//! keyframe by position) becomes the waiting proposal (`proposal`), or a re-seen landmark proposes one
//! (`landmark_proposal`, `inputs_only`); `schedule::closure_search` then runs proposals as search jobs.

pub mod landmark_proposal;
pub mod proposal;
pub mod similarity_discovery;
