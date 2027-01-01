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

//! Facts of the libraries this crate matches: Embree 4's C ABI and MuJoCo's ray casts.

/// Rays in one rtcIntersect16 packet (Embree's RTCRay16).
pub const PACKET: usize = 16;
/// rtcore_geometry.h's RTC_GEOMETRY_TYPE_TRIANGLE.
pub const GEOMETRY_TYPE_TRIANGLE: i32 = 0;
/// rtcore_buffer.h's RTC_BUFFER_TYPE_INDEX.
pub const BUFFER_TYPE_INDEX: i32 = 0;
/// rtcore_buffer.h's RTC_BUFFER_TYPE_VERTEX.
pub const BUFFER_TYPE_VERTEX: i32 = 1;
/// rtcore_common.h's RTC_FORMAT_UINT3.
pub const FORMAT_UINT3: i32 = 0x5003;
/// rtcore_common.h's RTC_FORMAT_FLOAT3.
pub const FORMAT_FLOAT3: i32 = 0x9003;
/// rtcore_scene.h's RTC_SCENE_FLAG_ROBUST.
pub const SCENE_FLAG_ROBUST: i32 = 1 << 2;
/// rtcore_common.h's RTC_BUILD_QUALITY_HIGH.
pub const BUILD_QUALITY_HIGH: i32 = 2;
/// rtcore_common.h's RTC_INVALID_GEOMETRY_ID.
pub const INVALID_GEOMETRY_ID: u32 = u32::MAX;
/// MuJoCo's mjMINVAL: below it a quantity counts as zero.
pub const MIN_VALUE: f64 = 1e-15;
