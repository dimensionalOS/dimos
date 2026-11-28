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

//! Clears the points of a cloud that fall inside the geometry of a USD (robot self-filtering).

pub mod file_info;
pub mod filter;
pub mod hardware_files;
pub mod module;
pub mod shapes;
pub mod side;
pub mod tf_buffer;
pub mod usd;
