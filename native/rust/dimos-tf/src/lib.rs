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

//! Transforms for native modules: the [`Tf`] handle a module looks up and publishes with, and the [`TfModule`] trait that holds it to the frames and edges its Python wrapper declares.

mod module;
mod tf;

pub use module::TfModule;
pub use tf::{to_stamped, Frames, Lookup, Tf, Transform};

// Re-exported so a module builds isometries with the version `Transform` takes.
pub use nalgebra;
