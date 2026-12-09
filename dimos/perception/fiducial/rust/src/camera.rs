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

//! Camera intrinsics from a `CameraInfo`.

use crate::lcm_msgs::sensor_msgs::CameraInfo;
use locus_core::CameraIntrinsics;

/// The intrinsics `info` describes, in locus-core's pixel convention (pixel centers at `i + 0.5`).
pub fn intrinsics(info: &CameraInfo) -> Result<CameraIntrinsics, String> {
    let (fx, fy) = (info.K[0], info.K[4]);
    if !(fx > 0.0 && fy > 0.0 && fx.is_finite() && fy.is_finite()) {
        return Err(format!("CameraInfo K has no focal length: {:?}", info.K));
    }
    // CameraInfo puts pixel centers at integers, locus-core at i + 0.5
    let (cx, cy) = (info.K[2] + 0.5, info.K[5] + 0.5);
    if info.D.iter().all(|d| *d == 0.0) {
        return Ok(CameraIntrinsics::new(fx, fy, cx, cy));
    }
    let d = &info.D;
    match info.distortion_model.trim().to_ascii_lowercase().as_str() {
        "plumb_bob" if d.len() == 5 => Ok(CameraIntrinsics::with_brown_conrady(
            fx, fy, cx, cy, d[0], d[1], d[2], d[3], d[4],
        )),
        "equidistant" | "fisheye" | "kannala_brandt" if d.len() == 4 => Ok(
            CameraIntrinsics::with_kannala_brandt(fx, fy, cx, cy, d[0], d[1], d[2], d[3]),
        ),
        model => Err(format!(
            "unsupported distortion model {model:?} with {} coefficients",
            d.len()
        )),
    }
}
