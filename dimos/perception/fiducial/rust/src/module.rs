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

//! `fiducial_detector`: tag36h11 detections with poses in the camera optical frame.
//!
//! Frames come from `image` (raw) or `video` (H.264, every packet decoded in order on its own
//! thread). A detect thread takes the newest frame, so one that falls behind drops stale frames
//! instead of queueing them. Frames pass at `search_rate_hz` by their capture stamps until a tag is
//! seen, then at `track_rate_hz` with a window around the tags searched (see [`crate::tracking`]).

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{sync_channel, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use dimos_module::{native_config, warn_throttled, Input, Module, Output};
use lcm_msgs::foxglove_msgs::CompressedVideo;
use lcm_msgs::geometry_msgs::{Point, Pose, PoseWithCovariance, Quaternion, Vector3};
use lcm_msgs::sensor_msgs::{CameraInfo, Image};
use lcm_msgs::std_msgs::{Header, Time};
use lcm_msgs::vision_msgs::{
    BoundingBox3D, Detection3D, Detection3DArray, ObjectHypothesis, ObjectHypothesisWithPose,
};
use locus_core::CameraIntrinsics;
use tokio::sync::watch;
use tracing::{info, warn};

use crate::camera::intrinsics;
use crate::detect::{Observation, Rejected, Settings, TagDetector};
use crate::frames::{from_image, Gray, VideoDecoder};
use crate::tracking::{Region, Tracker};

const STATS_EVERY: Duration = Duration::from_secs(10);
const THROTTLE: Duration = Duration::from_secs(5);
/// Video packets waiting for the decoder; past this they are dropped.
const VIDEO_QUEUE: usize = 120;

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// Side of the tags' black square, meters.
    #[validate(range(exclusive_min = 0.0))]
    tag_size_m: f64,
    /// Frames searched whole per second while no tag is in view, by capture time.
    #[validate(range(exclusive_min = 0.0, max = 1000.0))]
    search_rate_hz: f64,
    /// Frames detected per second while tags are tracked, by capture time.
    #[validate(range(exclusive_min = 0.0, max = 1000.0))]
    track_rate_hz: f64,
    /// The quad search runs on the frame shrunk by this factor.
    #[validate(range(min = 1, max = 8))]
    decimation: i64,
    /// Threads per frame, 0 uses one per core.
    #[validate(range(min = 0, max = 64))]
    threads: i64,
    /// Corrected bit errors a tag may have.
    #[validate(range(min = 0, max = 3))]
    max_hamming: i64,
    /// Tags with a shorter mean side, pixels, are dropped.
    #[validate(range(min = 0.0, max = 10000.0))]
    min_side_px: f64,
    /// Tags whose pose reprojects their corners worse than this RMS, pixels, are dropped.
    #[validate(range(exclusive_min = 0.0, max = 100.0))]
    max_reprojection_px: f64,
}

#[derive(Module)]
#[module(name = "fiducial_detector", setup = start, teardown = stop)]
pub struct FiducialDetector {
    #[input(decode = Image::decode, handler = on_image)]
    image: Input<Image>,

    #[input(decode = CompressedVideo::decode, handler = on_video)]
    video: Input<CompressedVideo>,

    #[input(decode = CameraInfo::decode, handler = on_camera_info)]
    camera_info: Input<CameraInfo>,

    #[output(encode = Detection3DArray::encode)]
    detections: Output<Detection3DArray>,

    #[config]
    config: Config,

    pipeline: Option<Pipeline>,
}

impl FiducialDetector {
    async fn start(&mut self) {
        self.pipeline = Some(Pipeline::start(
            &self.config,
            self.detections.clone(),
            tokio::runtime::Handle::current(),
        ));
    }

    async fn stop(&mut self) {
        if let Some(pipeline) = self.pipeline.take() {
            pipeline.stop();
        }
    }

    async fn on_image(&mut self, msg: Image) {
        if let Some(pipeline) = &self.pipeline {
            pipeline.on_image(&msg);
        }
    }

    async fn on_video(&mut self, msg: CompressedVideo) {
        if let Some(pipeline) = &self.pipeline {
            pipeline.on_video(msg);
        }
    }

    async fn on_camera_info(&mut self, msg: CameraInfo) {
        if let Some(pipeline) = &self.pipeline {
            pipeline.on_camera_info(msg);
        }
    }
}

/// The module's work without its ports.
pub struct Pipeline {
    shared: Arc<Shared>,
    frames: watch::Sender<Option<Arc<Gray>>>,
    video: SyncSender<CompressedVideo>,
    threads: Vec<JoinHandle<()>>,
}

struct Shared {
    frames_received: AtomicUsize,
    tracker: Mutex<Tracker>,
    camera: Mutex<Option<Camera>>,
    dropped_packets: AtomicUsize,
}

/// The latest CameraInfo and the intrinsics it gives.
#[derive(Clone)]
struct Camera {
    info: CameraInfo,
    intrinsics: Result<CameraIntrinsics, String>,
}

impl Pipeline {
    pub fn start(
        config: &Config,
        output: Output<Detection3DArray>,
        runtime: tokio::runtime::Handle,
    ) -> Self {
        let shared = Arc::new(Shared {
            frames_received: AtomicUsize::new(0),
            tracker: Mutex::new(Tracker::new(config.search_rate_hz, config.track_rate_hz)),
            camera: Mutex::new(None),
            dropped_packets: AtomicUsize::new(0),
        });
        let settings = Settings {
            tag_size_m: config.tag_size_m,
            decimation: config.decimation as usize,
            threads: config.threads as usize,
            max_hamming: config.max_hamming as u32,
            min_side_px: config.min_side_px,
            max_reprojection_px: config.max_reprojection_px,
        };
        let (frames, latest) = watch::channel(None);
        let (video, packets) = sync_channel::<CompressedVideo>(VIDEO_QUEUE);
        let decode_frames = frames.clone();
        let decode_shared = Arc::clone(&shared);
        let detect_shared = Arc::clone(&shared);
        let threads = vec![
            std::thread::Builder::new()
                .name("fiducial-decode".into())
                .spawn(move || {
                    let mut decoder = VideoDecoder::new();
                    for packet in packets {
                        match decoder.decode(&packet) {
                            Ok(Some(frame))
                                if decode_shared.tracker.lock().unwrap().pass(frame.stamp) =>
                            {
                                decode_frames.send_replace(Some(Arc::new(frame)));
                                decode_shared
                                    .frames_received
                                    .fetch_add(1, Ordering::Relaxed);
                            }
                            Ok(_) => {}
                            Err(error) => {
                                warn_throttled!(THROTTLE, %error, "video packet not decoded")
                            }
                        }
                    }
                })
                .expect("spawn the decode thread"),
            std::thread::Builder::new()
                .name("fiducial-detect".into())
                .spawn(move || run_detector(&detect_shared, latest, settings, &output, &runtime))
                .expect("spawn the detect thread"),
        ];
        Self {
            shared,
            frames,
            video,
            threads,
        }
    }

    pub fn on_image(&self, msg: &Image) {
        let stamp = msg.header.stamp.sec as f64 + msg.header.stamp.nsec as f64 * 1e-9;
        if !self.shared.tracker.lock().unwrap().pass(stamp) {
            return;
        }
        match from_image(msg) {
            Ok(frame) => {
                self.frames.send_replace(Some(Arc::new(frame)));
                self.shared.frames_received.fetch_add(1, Ordering::Relaxed);
            }
            Err(error) => warn_throttled!(THROTTLE, %error, "image not used"),
        }
    }

    pub fn on_video(&self, msg: CompressedVideo) {
        if let Err(TrySendError::Full(_)) = self.video.try_send(msg) {
            self.shared.dropped_packets.fetch_add(1, Ordering::Relaxed);
        }
    }

    pub fn on_camera_info(&self, info: CameraInfo) {
        let mut camera = self.shared.camera.lock().unwrap();
        if camera
            .as_ref()
            .is_some_and(|c| same_calibration(&c.info, &info))
        {
            return;
        }
        let intrinsics = intrinsics(&info);
        match &intrinsics {
            Ok(_) => {
                info!(frame_id = %info.header.frame_id, width = info.width, height = info.height, model = %info.distortion_model, "camera calibration")
            }
            Err(error) => warn!(%error, "camera calibration not usable, no detections until it is"),
        }
        *camera = Some(Camera { info, intrinsics });
    }

    pub fn stop(self) {
        let Self {
            frames,
            video,
            threads,
            ..
        } = self;
        drop((frames, video));
        for thread in threads {
            let _ = thread.join();
        }
    }
}

fn same_calibration(a: &CameraInfo, b: &CameraInfo) -> bool {
    (
        a.width,
        a.height,
        &a.K,
        &a.D,
        &a.distortion_model,
        &a.header.frame_id,
    ) == (
        b.width,
        b.height,
        &b.K,
        &b.D,
        &b.distortion_model,
        &b.header.frame_id,
    )
}

#[derive(Default)]
struct Stats {
    frames: usize,
    whole_frames: usize,
    tags: usize,
    rejected: Rejected,
    detect_s: f64,
}

fn run_detector(
    shared: &Shared,
    mut frames: watch::Receiver<Option<Arc<Gray>>>,
    settings: Settings,
    output: &Output<Detection3DArray>,
    runtime: &tokio::runtime::Handle,
) {
    let tag_size_m = settings.tag_size_m;
    let mut detector = TagDetector::new(settings);
    let mut stats = Stats::default();
    let mut window = Instant::now();
    while runtime.block_on(frames.changed()).is_ok() {
        let Some(frame) = frames.borrow_and_update().clone() else {
            continue;
        };
        let Some(camera) = shared.camera.lock().unwrap().clone() else {
            warn_throttled!(THROTTLE, "no CameraInfo yet, frames skipped");
            continue;
        };
        let Ok(intrinsics) = &camera.intrinsics else {
            continue;
        };
        if (camera.info.width as usize, camera.info.height as usize) != (frame.width, frame.height)
        {
            warn_throttled!(
                THROTTLE,
                frame = %format!("{}x{}", frame.width, frame.height),
                camera_info = %format!("{}x{}", camera.info.width, camera.info.height),
                "frame size differs from CameraInfo, frames skipped"
            );
            continue;
        }
        let region = shared
            .tracker
            .lock()
            .unwrap()
            .region(frame.stamp, frame.width, frame.height);
        let started = Instant::now();
        let found = match region {
            Region::Full => detector.detect(
                &frame.pixels,
                frame.width,
                frame.height,
                frame.width,
                intrinsics,
            ),
            Region::Window(window) => {
                detector.detect_window(&frame.pixels, frame.width, window, intrinsics)
            }
        };
        let (observations, rejected) = match found {
            Ok(found) => found,
            Err(error) => {
                warn_throttled!(THROTTLE, %error, "detection failed");
                continue;
            }
        };
        stats.detect_s += started.elapsed().as_secs_f64();
        shared
            .tracker
            .lock()
            .unwrap()
            .record(frame.stamp, region, &observations);
        stats.frames += 1;
        stats.whole_frames += usize::from(region == Region::Full);
        stats.tags += observations.len();
        stats.rejected.hamming += rejected.hamming;
        stats.rejected.small += rejected.small;
        stats.rejected.no_pose += rejected.no_pose;
        stats.rejected.reprojection += rejected.reprojection;
        let frame_id = if camera.info.header.frame_id.is_empty() {
            frame.frame_id.clone()
        } else {
            camera.info.header.frame_id.clone()
        };
        let msg = detections_message(&observations, &frame_id, frame.stamp, tag_size_m);
        if runtime.block_on(output.publish(&msg)).is_err() {
            return;
        }
        if window.elapsed() >= STATS_EVERY {
            info!(
                frames_received = shared.frames_received.swap(0, Ordering::Relaxed),
                frames = stats.frames,
                whole_frames = stats.whole_frames,
                tags = stats.tags,
                rejected = ?stats.rejected,
                packets_dropped = shared.dropped_packets.swap(0, Ordering::Relaxed),
                detect_ms = stats.detect_s * 1000.0 / stats.frames.max(1) as f64,
                "fiducial detection"
            );
            stats = Stats::default();
            window = Instant::now();
        }
    }
}

/// One message per processed frame, empty when it held no tags.
pub fn detections_message(
    observations: &[Observation],
    frame_id: &str,
    stamp: f64,
    tag_size_m: f64,
) -> Detection3DArray {
    let header = Header {
        seq: 0,
        stamp: Time {
            sec: stamp.floor() as i32,
            nsec: ((stamp - stamp.floor()) * 1e9) as i32,
        },
        frame_id: frame_id.to_string(),
    };
    let detections = observations
        .iter()
        .map(|tag| {
            let t = tag.camera_from_tag.translation.vector;
            let q = tag.camera_from_tag.rotation;
            let pose = Pose {
                position: Point {
                    x: t.x,
                    y: t.y,
                    z: t.z,
                },
                orientation: Quaternion {
                    x: q.i,
                    y: q.j,
                    z: q.k,
                    w: q.w,
                },
            };
            let mut covariance = [0.0; 36];
            if let Some(c) = &tag.covariance {
                for (i, value) in c.iter().flatten().enumerate() {
                    covariance[i] = *value;
                }
            }
            Detection3D {
                header: header.clone(),
                results: vec![ObjectHypothesisWithPose {
                    hypothesis: ObjectHypothesis {
                        class_id: "tag36h11".into(),
                        score: 1.0,
                    },
                    pose: PoseWithCovariance {
                        pose: pose.clone(),
                        covariance,
                    },
                }],
                bbox: BoundingBox3D {
                    center: pose,
                    size: Vector3 {
                        x: tag_size_m,
                        y: tag_size_m,
                        z: 0.0,
                    },
                },
                id: tag.id.to_string(),
            }
        })
        .collect();
    Detection3DArray { header, detections }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detect::tests::{pinhole, render, settings, tilted_tag, HEIGHT, TAG_SIZE_M, WIDTH};
    use lcm_msgs::builtin_interfaces::Time as VideoTime;
    use rusty_h264_common::YuvFrame;
    use rusty_h264_encoder::{Encoder, EncoderConfig};

    #[test]
    fn h264_packets_and_raw_images_both_come_out_as_tag_detections() {
        let info = pinhole();
        let truth = tilted_tag();
        let luma = render(&info, &truth);
        // no lookahead, so each frame comes out of the encoder as it goes in, as from a camera
        let mut config = EncoderConfig::new(WIDTH, HEIGHT);
        config.lookahead = 0;
        let mut encoder = Encoder::new(config).unwrap();
        let picture = YuvFrame {
            width: WIDTH,
            height: HEIGHT,
            y: luma.clone(),
            u: vec![128; WIDTH * HEIGHT / 4],
            v: vec![128; WIDTH * HEIGHT / 4],
        };
        let mut decoder = VideoDecoder::new();
        let mut frames = Vec::new();
        for i in 0..3 {
            let packet = CompressedVideo {
                timestamp: VideoTime {
                    sec: 100,
                    nanosec: i * 33_000_000,
                },
                frame_id: "front_camera_optical".into(),
                data: encoder.encode(&picture),
                format: "h264".into(),
            };
            frames.push(
                decoder
                    .decode(&packet)
                    .unwrap()
                    .expect("one picture per packet"),
            );
        }
        let image = Image {
            header: Header {
                seq: 0,
                stamp: Time { sec: 100, nsec: 0 },
                frame_id: "front_camera_optical".into(),
            },
            height: HEIGHT as i32,
            width: WIDTH as i32,
            encoding: "rgb8".into(),
            is_bigendian: 0,
            step: (WIDTH * 3) as i32,
            data: luma.iter().flat_map(|v| [*v, *v, *v]).collect(),
        };
        frames.push(from_image(&image).unwrap());

        let intrinsics = intrinsics(&info).unwrap();
        let mut detector = TagDetector::new(settings());
        for frame in frames {
            let (observations, _) = detector
                .detect(
                    &frame.pixels,
                    frame.width,
                    frame.height,
                    frame.width,
                    &intrinsics,
                )
                .unwrap();
            let msg = detections_message(&observations, &frame.frame_id, frame.stamp, TAG_SIZE_M);
            assert_eq!(msg.header.frame_id, "front_camera_optical");
            assert_eq!(msg.header.stamp.sec, 100);
            assert_eq!(msg.detections.len(), 1);
            let tag = &msg.detections[0];
            assert_eq!(tag.id, "7");
            let p = &tag.bbox.center.position;
            let error = (nalgebra::Vector3::new(p.x, p.y, p.z) - truth.translation.vector).norm();
            assert!(error < 0.01, "{error} m");
            assert_eq!(tag.results[0].pose.pose, tag.bbox.center);
        }
    }
}
