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

//! Fixed values the lidar library shares.

/// Nanoseconds in a second, a unit.
pub const NS_PER_SECOND: i64 = 1_000_000_000;

/// A direction's coordinates: x, y and z.
pub const AXES: usize = 3;

/// 2^64 over the golden ratio, the Fibonacci-hashing multiplier: it spreads a noise seed's bits before the stamp is mixed in.
pub const SEED_MIXER: u64 = 0x9E37_79B9_7F4A_7C15;

/// Sweeps of body poses kept: deskewing a sweep reaches back across it, and the next one is being gathered.
pub const POSE_HISTORY_SWEEPS: f64 = 2.0;
