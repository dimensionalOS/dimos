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

//! tag36h11 detections in one grayscale frame, each with its pose in the camera optical frame.

use locus_core::config::TagFamily;
use locus_core::pose::estimate_tag_pose;
use locus_core::{CameraIntrinsics, Detector, ImageView};
use nalgebra::{Isometry3, Matrix3, Matrix6, Translation3, UnitQuaternion, Vector3};

use crate::frames::Gray;
use dimos_module::lcm_msgs::sensor_msgs::CameraInfo;

/// Detector settings. Every value comes from the module config.
#[derive(Clone, Debug)]
pub struct Settings {
    /// The quad search runs on the frame shrunk by this factor, 1 keeps full resolution.
    pub decimation: usize,
    /// Threads per frame, 0 uses one per core.
    pub threads: usize,
    pub max_hamming: u32,
    pub min_side_px: f64,
    pub max_reprojection_px: f64,
}

/// One tag that passed the gates.
#[derive(Clone, Debug)]
pub struct Observation {
    pub id: u32,
    /// Side of the tag's black square, meters: what its pose was worked out with.
    pub size_m: f64,
    /// Corners in pixels with centers at integers: top-left, top-right, bottom-right, bottom-left of the tag.
    pub corners_px: [[f64; 2]; 4],
    /// The tag's pose in the camera optical frame. Its axes are x right, y up and z out of its face, seen from the front.
    pub camera_from_tag: Isometry3<f64>,
    /// Pose covariance in the camera frame, ROS order (x, y, z, rotation about x, y, z).
    pub covariance: Option<[[f64; 6]; 6]>,
    /// Mean side length in pixels.
    pub side_px: f64,
}

/// Candidates dropped by each gate in one frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rejected {
    pub hamming: usize,
    pub small: usize,
    /// Tags nothing gives a size for.
    pub no_size: usize,
    pub no_pose: usize,
    pub reprojection: usize,
}

impl std::ops::AddAssign for Rejected {
    fn add_assign(&mut self, other: Self) {
        self.hamming += other.hamming;
        self.small += other.small;
        self.no_size += other.no_size;
        self.no_pose += other.no_pose;
        self.reprojection += other.reprojection;
    }
}

/// A rectangle of a frame, pixels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Window {
    pub x: usize,
    pub y: usize,
    pub width: usize,
    pub height: usize,
}

/// CameraInfo puts pixel centers at integers, locus-core at i + 0.5.
const LOCUS_PIXEL_OFFSET: f64 = 0.5;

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

pub struct TagDetector {
    detector: Detector,
    settings: Settings,
}

impl TagDetector {
    pub fn new(settings: Settings) -> Self {
        let detector = Detector::builder()
            .with_family(TagFamily::AprilTag36h11)
            .with_decimation(settings.decimation)
            .with_threads(settings.threads)
            .build();
        Self { detector, settings }
    }

    /// Tags in `frame` seen through `intrinsics` (see [`intrinsics`]), each posed as a tag of the size `size_of` gives its id.
    ///
    /// A tag `size_of` gives no size for is left out.
    pub fn detect(
        &mut self,
        frame: &Gray,
        intrinsics: &CameraIntrinsics,
        size_of: &dyn Fn(u32) -> Option<f64>,
    ) -> Result<(Vec<Observation>, Rejected), String> {
        self.detect_view(
            &frame.pixels,
            frame.width,
            frame.height,
            frame.width,
            intrinsics,
            size_of,
        )
    }

    /// Tags inside `window` of `frame`, corners in frame pixels.
    pub fn detect_window(
        &mut self,
        frame: &Gray,
        window: Window,
        intrinsics: &CameraIntrinsics,
        size_of: &dyn Fn(u32) -> Option<f64>,
    ) -> Result<(Vec<Observation>, Rejected), String> {
        if window.x + window.width > frame.width || window.y + window.height > frame.height {
            return Err(format!(
                "{window:?} is outside a {}x{} frame",
                frame.width, frame.height
            ));
        }
        let shifted = CameraIntrinsics {
            cx: intrinsics.cx - window.x as f64,
            cy: intrinsics.cy - window.y as f64,
            ..*intrinsics
        };
        let start = window.y * frame.width + window.x;
        let (mut observations, rejected) = self.detect_view(
            &frame.pixels[start..],
            window.width,
            window.height,
            frame.width,
            &shifted,
            size_of,
        )?;
        for tag in &mut observations {
            for corner in &mut tag.corners_px {
                corner[0] += window.x as f64;
                corner[1] += window.y as f64;
            }
        }
        Ok((observations, rejected))
    }

    /// Tags in `height` rows of `width` 8-bit pixels, each row `stride` after the last.
    fn detect_view(
        &mut self,
        pixels: &[u8],
        width: usize,
        height: usize,
        stride: usize,
        intrinsics: &CameraIntrinsics,
        size_of: &dyn Fn(u32) -> Option<f64>,
    ) -> Result<(Vec<Observation>, Rejected), String> {
        let image = ImageView::new(pixels, width, height, stride)?;
        let candidates = self
            .detector
            .detect(&image, None, None, false)
            .map_err(|e| e.to_string())?
            .reassemble_owned();
        let settings = &self.settings;
        let mut rejected = Rejected::default();
        let mut observations = Vec::new();
        for candidate in candidates {
            if candidate.hamming > settings.max_hamming {
                rejected.hamming += 1;
                continue;
            }
            let corners = candidate.corners;
            let side_px = (0..4)
                .map(|i| distance(corners[i], corners[(i + 1) % 4]))
                .sum::<f64>()
                / 4.0;
            if side_px < settings.min_side_px {
                rejected.small += 1;
                continue;
            }
            let Some(size_m) = size_of(candidate.id) else {
                rejected.no_size += 1;
                continue;
            };
            let (Some(pose), covariance) =
                estimate_tag_pose(intrinsics, &corners, size_m, Some(&image))
            else {
                rejected.no_pose += 1;
                continue;
            };
            let reprojection_px = (locus_tag_corners(size_m)
                .iter()
                .zip(&corners)
                .map(|(point, seen)| distance(pose.project(point, intrinsics), *seen).powi(2))
                .sum::<f64>()
                / 4.0)
                .sqrt();
            if reprojection_px > settings.max_reprojection_px {
                rejected.reprojection += 1;
                continue;
            }
            let rotation = pose.quaternion() * flip_y_and_z();
            observations.push(Observation {
                id: candidate.id,
                size_m,
                corners_px: corners.map(|[x, y]| [x - LOCUS_PIXEL_OFFSET, y - LOCUS_PIXEL_OFFSET]),
                camera_from_tag: Isometry3::from_parts(
                    Translation3::from(pose.translation()),
                    rotation,
                ),
                covariance: covariance
                    .map(|body| camera_covariance(&pose.rotation_matrix(), &body)),
                side_px,
            });
        }
        Ok((observations, rejected))
    }
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Corners in locus-core's tag frame (x right, y down, z into the tag), in its corner order.
fn locus_tag_corners(tag_size_m: f64) -> [Vector3<f64>; 4] {
    let h = tag_size_m / 2.0;
    [
        Vector3::new(-h, -h, 0.0),
        Vector3::new(h, -h, 0.0),
        Vector3::new(h, h, 0.0),
        Vector3::new(-h, h, 0.0),
    ]
}

/// Turns locus-core's tag frame into ours: half a turn about x.
fn flip_y_and_z() -> UnitQuaternion<f64> {
    UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI)
}

/// locus-core's body-tangent covariance (rotation first) as position and rotation in the camera frame.
fn camera_covariance(rotation: &Matrix3<f64>, body: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
    let body = Matrix6::from_fn(|r, c| body[r][c]);
    let mut jacobian = Matrix6::zeros();
    jacobian.fixed_view_mut::<3, 3>(0, 3).copy_from(rotation);
    jacobian.fixed_view_mut::<3, 3>(3, 0).copy_from(rotation);
    let camera = jacobian * body * jacobian.transpose();
    std::array::from_fn(|r| std::array::from_fn(|c| camera[(r, c)]))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use dimos_module::lcm_msgs::std_msgs::Time;
    use locus_core::DistortionCoeffs;

    /// tag36h11 id 7: its black square, 1 is white, row 0 at the top.
    const TAG_7: [[u8; 8]; 8] = [
        [0, 0, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 1, 0, 1, 0, 0],
        [0, 1, 1, 1, 0, 0, 0, 0],
        [0, 0, 1, 1, 1, 0, 1, 0],
        [0, 0, 0, 1, 0, 1, 0, 0],
        [0, 0, 1, 1, 0, 0, 0, 0],
        [0, 0, 0, 1, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0, 0, 0],
    ];
    pub(crate) const WIDTH: usize = 1280;
    pub(crate) const HEIGHT: usize = 720;
    pub(crate) const TAG_SIZE_M: f64 = 0.16;

    /// Where a camera-frame point lands, by the CameraInfo's own model.
    fn project(info: &CameraInfo, point: &Vector3<f64>) -> [f64; 2] {
        let (x, y) = (point.x / point.z, point.y / point.z);
        let scale = if info.distortion_model == "equidistant" {
            let r = x.hypot(y);
            let theta = r.atan();
            let t2 = theta * theta;
            let k = &info.D;
            theta * (1.0 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3])))) / r
        } else {
            1.0
        };
        [
            info.K[0] * x * scale + info.K[2],
            info.K[4] * y * scale + info.K[5],
        ]
    }

    /// `pixels` as a frame of the test camera.
    pub(crate) fn gray(pixels: Vec<u8>, sec: i32, nsec: i32) -> Gray {
        Gray {
            pixels,
            width: WIDTH,
            height: HEIGHT,
            stamp: Time { sec, nsec },
            frame_id: "image".into(),
        }
    }

    /// The tag with a one-cell white margin on a gray background, splatted from dense samples of its plane.
    pub(crate) fn render(info: &CameraInfo, camera_from_tag: &Isometry3<f64>) -> Vec<u8> {
        let cell = TAG_SIZE_M / 8.0;
        let samples_per_cell = 60;
        let mut sum = vec![0u32; WIDTH * HEIGHT];
        let mut count = vec![0u32; WIDTH * HEIGHT];
        let n = 10 * samples_per_cell;
        for row in 0..n {
            for col in 0..n {
                let (cell_row, cell_col) = (row / samples_per_cell, col / samples_per_cell);
                let white = cell_row == 0
                    || cell_col == 0
                    || cell_row == 9
                    || cell_col == 9
                    || TAG_7[cell_row - 1][cell_col - 1] == 1;
                let x = ((col as f64 + 0.5) / samples_per_cell as f64 - 5.0) * cell;
                let y = (5.0 - (row as f64 + 0.5) / samples_per_cell as f64) * cell;
                let [u, v] = project(
                    info,
                    &(camera_from_tag * nalgebra::Point3::new(x, y, 0.0)).coords,
                );
                let (u, v) = (u.round(), v.round());
                if u < 0.0 || v < 0.0 || u >= WIDTH as f64 || v >= HEIGHT as f64 {
                    continue;
                }
                let i = v as usize * WIDTH + u as usize;
                sum[i] += if white { 230 } else { 30 };
                count[i] += 1;
            }
        }
        sum.iter()
            .zip(&count)
            .map(|(s, c)| if *c == 0 { 128 } else { (s / c) as u8 })
            .collect()
    }

    pub(crate) fn pinhole() -> CameraInfo {
        CameraInfo {
            width: WIDTH as i32,
            height: HEIGHT as i32,
            distortion_model: "plumb_bob".into(),
            D: vec![0.0; 5],
            K: [607.0, 0.0, 640.0, 0.0, 607.0, 360.0, 0.0, 0.0, 1.0],
            ..Default::default()
        }
    }

    /// Facing the camera (z toward it, y up), turned 30 degrees about the camera's y axis.
    pub(crate) fn tilted_tag() -> Isometry3<f64> {
        Isometry3::from_parts(
            Translation3::new(0.25, -0.1, 1.2),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 30f64.to_radians())
                * flip_y_and_z(),
        )
    }

    pub(crate) fn test_size(_: u32) -> Option<f64> {
        Some(TAG_SIZE_M)
    }

    pub(crate) fn settings() -> Settings {
        Settings {
            decimation: 1,
            threads: 1,
            max_hamming: 0,
            min_side_px: 10.0,
            max_reprojection_px: 1.0,
        }
    }

    #[test]
    fn finds_a_tilted_tag_and_its_pose_through_pinhole_and_fisheye_lenses() {
        let pinhole = pinhole();
        let fisheye = CameraInfo {
            distortion_model: "equidistant".into(),
            D: vec![0.03, -0.005, 0.001, 0.0],
            K: [486.0, 0.0, 641.0, 0.0, 486.0, 358.0, 0.0, 0.0, 1.0],
            ..pinhole.clone()
        };
        let truth = tilted_tag();
        let mut detector = TagDetector::new(settings());
        for info in [pinhole, fisheye] {
            let image = gray(render(&info, &truth), 0, 0);
            let (observations, rejected) = detector
                .detect(&image, &intrinsics(&info).unwrap(), &test_size)
                .unwrap();
            assert_eq!(rejected, Rejected::default(), "{}", info.distortion_model);
            assert_eq!(observations.len(), 1, "{}", info.distortion_model);
            let tag = &observations[0];
            assert_eq!(tag.id, 7);
            let position_error =
                (tag.camera_from_tag.translation.vector - truth.translation.vector).norm();
            let angle_error = tag
                .camera_from_tag
                .rotation
                .angle_to(&truth.rotation)
                .to_degrees();
            assert!(
                position_error < 0.01,
                "{}: {position_error} m",
                info.distortion_model
            );
            assert!(
                angle_error < 1.0,
                "{}: {angle_error} deg",
                info.distortion_model
            );
            let top_left = project(
                &info,
                &(truth * nalgebra::Point3::new(-0.08, 0.08, 0.0)).coords,
            );
            assert!(
                distance(tag.corners_px[0], top_left) < 0.25,
                "{:?} {top_left:?}",
                tag.corners_px
            );

            // the same tag and pose from a window around it
            let (xs, ys) = (tag.corners_px.map(|c| c[0]), tag.corners_px.map(|c| c[1]));
            let x = xs.iter().copied().fold(f64::MAX, f64::min) as usize - 64;
            let y = ys.iter().copied().fold(f64::MAX, f64::min) as usize - 64;
            let window = Window {
                x,
                y,
                width: xs.iter().copied().fold(0.0, f64::max) as usize + 64 - x,
                height: ys.iter().copied().fold(0.0, f64::max) as usize + 64 - y,
            };
            let (windowed, _) = detector
                .detect_window(&image, window, &intrinsics(&info).unwrap(), &test_size)
                .unwrap();
            assert_eq!(windowed.len(), 1, "{}", info.distortion_model);
            assert_eq!(windowed[0].id, 7);
            for (a, b) in windowed[0].corners_px.iter().zip(&tag.corners_px) {
                assert!(
                    distance(*a, *b) < 0.05,
                    "{:?} {:?}",
                    windowed[0].corners_px,
                    tag.corners_px
                );
            }
            let shift = (windowed[0].camera_from_tag.translation.vector
                - tag.camera_from_tag.translation.vector)
                .norm();
            assert!(shift < 0.001, "{}: {shift} m", info.distortion_model);
        }
    }

    #[test]
    fn a_tag_is_posed_as_a_tag_of_its_own_size_and_left_out_without_one() {
        let info = pinhole();
        let truth = tilted_tag();
        let image = gray(render(&info, &truth), 0, 0);
        let intrinsics = intrinsics(&info).unwrap();
        let mut detector = TagDetector::new(settings());

        // the same corners from a tag half the size put it at half the distance
        let half = |_| Some(TAG_SIZE_M / 2.0);
        let (observations, _) = detector.detect(&image, &intrinsics, &half).unwrap();
        assert_eq!(observations[0].size_m, TAG_SIZE_M / 2.0);
        let error = (observations[0].camera_from_tag.translation.vector
            - truth.translation.vector / 2.0)
            .norm();
        assert!(error < 0.005, "{error} m");

        let (observations, rejected) = detector.detect(&image, &intrinsics, &|_| None).unwrap();
        assert!(observations.is_empty());
        assert_eq!(rejected.no_size, 1);
    }

    #[test]
    fn a_window_past_the_frame_edge_is_refused() {
        let frame = gray(vec![0; WIDTH * HEIGHT], 0, 0);
        let window = Window {
            x: WIDTH - 10,
            y: 0,
            width: 20,
            height: 20,
        };
        let mut detector = TagDetector::new(settings());
        let found =
            detector.detect_window(&frame, window, &intrinsics(&pinhole()).unwrap(), &test_size);
        assert!(found.is_err());
    }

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
