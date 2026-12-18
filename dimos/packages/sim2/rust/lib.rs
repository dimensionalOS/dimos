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

//! sim2's own Rust, shared by its native modules: the sim2 world as a native twin reads it, a mirror of its frames and the motion of a frame fixed on one of its bodies, with the world_msgs types made from sim2/messages' .lcm files.

#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented,
        clippy::indexing_slicing
    )
)]

dimos_module::messages!(
    "messages/world_msgs/BodyState.lcm",
    "messages/world_msgs/CborKeyValue.lcm",
    "messages/world_msgs/JointState.lcm",
    "messages/world_msgs/WorldObservations.lcm"
);

pub mod mirror;
pub mod motion;

pub use mirror::{Entity, WorldMirror, GRAVITY, WORLD};
pub use motion::{ImuReading, Motion};
