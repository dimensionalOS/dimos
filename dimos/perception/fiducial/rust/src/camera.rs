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

/// CameraInfo puts pixel centers at integers, locus-core at i + 0.5.
pub(crate) const LOCUS_PIXEL_OFFSET: f64 = 0.5;

/// The intrinsics `info` describes, in locus-core's pixel convention.
pub fn intrinsics(info: &CameraInfo) -> Result<CameraIntrinsics, String> {
    let (fx, fy) = (info.K[0], info.K[4]);
    if !(fx > 0.0 && fy > 0.0 && fx.is_finite() && fy.is_finite()) {
        return Err(format!("CameraInfo K has no focal length: {:?}", info.K));
    }
    let (cx, cy) = (
        info.K[2] + LOCUS_PIXEL_OFFSET,
        info.K[5] + LOCUS_PIXEL_OFFSET,
    );
    let d = &info.D;
    let model = info.distortion_model.trim().to_ascii_lowercase();
    let fisheye = matches!(model.as_str(), "equidistant" | "fisheye" | "kannala_brandt");
    // A fisheye without coefficients still projects by angle, any other lens is then a pinhole
    if !fisheye && d.iter().all(|d| *d == 0.0) {
        return Ok(CameraIntrinsics::new(fx, fy, cx, cy));
    }
    match model.as_str() {
        "plumb_bob" if d.len() == 5 => Ok(CameraIntrinsics::with_brown_conrady(
            fx, fy, cx, cy, d[0], d[1], d[2], d[3], d[4],
        )),
        _ if fisheye && d.len() == 4 => Ok(CameraIntrinsics::with_kannala_brandt(
            fx, fy, cx, cy, d[0], d[1], d[2], d[3],
        )),
        model => Err(format!(
            "unsupported distortion model {model:?} with {} coefficients",
            d.len()
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use locus_core::DistortionCoeffs;

    #[test]
    fn zero_coefficients_leave_a_pinhole_but_a_fisheye_stays_a_fisheye() {
        let lens = |model: &str, coefficients: usize| {
            let info = CameraInfo {
                distortion_model: model.into(),
                D: vec![0.0; coefficients],
                K: [600.0, 0.0, 640.0, 0.0, 600.0, 360.0, 0.0, 0.0, 1.0],
                ..Default::default()
            };
            intrinsics(&info).unwrap().distortion
        };
        assert!(matches!(lens("plumb_bob", 5), DistortionCoeffs::None));
        assert!(matches!(
            lens("equidistant", 4),
            DistortionCoeffs::KannalaBrandt { .. }
        ));
    }

    #[test]
    fn a_lens_model_it_cannot_project_is_refused() {
        let info = CameraInfo {
            distortion_model: "rational_polynomial".into(),
            D: vec![0.1; 8],
            K: [600.0, 0.0, 640.0, 0.0, 600.0, 360.0, 0.0, 0.0, 1.0],
            ..Default::default()
        };
        assert!(intrinsics(&info).is_err());
    }
}
