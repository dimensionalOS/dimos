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

//! The world's shapes file, as the world names it, and a sensor's loops started once it has.

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};

use ciborium::Value;
use sim2_world_mirror::{WorldMirror, WORLD};

/// The key the world announces its shapes file's path under, on its world entity (world_shapes.py's SHAPES).
pub const SHAPES: &str = "shapes";

/// The shapes file the world names, once it has.
pub fn world_shapes(world: &WorldMirror) -> Option<PathBuf> {
    match world.entity_by_id(WORLD)?.cbor.get(SHAPES)? {
        Value::Text(path) => Some(PathBuf::from(path)),
        _ => None,
    }
}

/// Whether a sensor's loops have been started; started once.
#[derive(Default)]
pub struct Started(AtomicBool);

impl Started {
    /// True the first time only.
    pub fn begin(&self) -> bool {
        !self.0.swap(true, Ordering::Relaxed)
    }
}
