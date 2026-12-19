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

//! `fiducial_detector`: tag36h11 detections, each a camera -> tag measurement named by the tag's frame.

use std::collections::{BTreeMap, HashMap};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{sync_channel, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use dimos_module::lcm_msgs::foxglove_msgs::CompressedVideo;
use dimos_module::lcm_msgs::geometry_msgs::{Point, Pose, PoseWithCovariance, Quaternion, Vector3};
use dimos_module::lcm_msgs::sensor_msgs::{CameraInfo, Image};
use dimos_module::lcm_msgs::std_msgs::{self, Header, Time};
use dimos_module::lcm_msgs::vision_msgs::{
    BoundingBox3D, Detection3D, Detection3DArray, ObjectHypothesis, ObjectHypothesisWithPose,
};
use dimos_module::tf::{Frames, Tf};
use dimos_module::{native_config, warn_throttled, Input, Module, Output};
use locus_core::CameraIntrinsics;
use tokio::sync::watch;
use tracing::{info, warn};

use crate::detect::{intrinsics, Observation, Rejected, Settings, TagDetector};
use crate::frames::{from_image, seconds, Gray, VideoDecoder};
use crate::premap;
use crate::tracking::{Region, Tracker};

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// Side of the black square of each tag the premap does not hold, meters, by tag id.
    #[validate(custom(function = "positive_sizes"))]
    tag_sizes_m: BTreeMap<u32, f64>,
    /// Seconds between asks for the map source until it arrives.
    #[validate(range(exclusive_min = 0.0))]
    map_source_ask_s: f64,
    /// Frames searched whole per second while no tag is in view, by capture time.
    #[validate(range(exclusive_min = 0.0, max = 1000.0))]
    search_rate_hz: f64,
    /// Frames detected per second while tags are tracked, by capture time.
    #[validate(range(exclusive_min = 0.0, max = 1000.0))]
    track_rate_hz: f64,
    /// The quad search runs on the frame shrunk by this factor.
    #[validate(range(min = 1, max = 8))]
    decimation: usize,
    /// Threads per frame, 0 uses one per core.
    #[validate(range(min = 0, max = 64))]
    threads: usize,
    /// Corrected bit errors a tag may have.
    #[validate(range(min = 0, max = 3))]
    max_hamming: u32,
    /// Tags with a shorter mean side, pixels, are dropped.
    #[validate(range(min = 0.0, max = 10000.0))]
    min_side_px: f64,
    /// Tags whose pose reprojects their corners worse than this RMS, pixels, are dropped.
    #[validate(range(exclusive_min = 0.0, max = 100.0))]
    max_reprojection_px: f64,
    /// How long frames stay at the track rate after the last tag seen, seconds.
    #[validate(range(exclusive_min = 0.0))]
    track_grace_s: f64,
    /// A tracking window reaches at least this far past each tag, pixels.
    #[validate(range(min = 0.0))]
    window_min_margin_px: f64,
    /// Video packets waiting for the decoder, more are dropped.
    #[validate(range(min = 1))]
    video_queue: usize,
    /// Seconds between stats lines.
    #[validate(range(exclusive_min = 0.0))]
    stats_interval_s: f64,
    /// Seconds between repeats of the same warning.
    #[validate(range(exclusive_min = 0.0))]
    warn_interval_s: f64,
}

fn positive_sizes(sizes: &BTreeMap<u32, f64>) -> Result<(), validator::ValidationError> {
    if sizes.values().all(|size| *size > 0.0 && size.is_finite()) {
        Ok(())
    } else {
        Err(validator::ValidationError::new(
            "every size in tag_sizes_m must be above 0",
        ))
    }
}

#[derive(Module)]
#[module(setup = start, teardown = stop, traits(dimos_module::tf::TF_MODULE))]
pub struct FiducialDetector {
    #[input(decode = Image::decode, handler = on_image)]
    image: Input<Image>,

    #[input(decode = CompressedVideo::decode, handler = on_video)]
    video: Input<CompressedVideo>,

    #[input(decode = CameraInfo::decode, handler = on_camera_info)]
    camera_info: Input<CameraInfo>,

    /// The path of the premap in use, which holds the size of each of its tags. Empty when there is none.
    #[input(decode = std_msgs::String::decode, handler = on_map_source)]
    map_source: Input<std_msgs::String>,

    #[output(encode = Detection3DArray::encode)]
    detections: Output<Detection3DArray>,

    /// Asks `PremapModule` for the map source until it arrives.
    #[output(encode = std_msgs::String::encode)]
    map_source_request: Output<std_msgs::String>,

    /// Never published on: the Python `TfModule` always sends a `tf` topic, and a port nothing claims makes the process exit at startup.
    #[tf]
    _tf: Tf,

    #[frames]
    frames: Frames,

    #[config]
    config: Config,

    pipeline: Option<Pipeline>,
}

impl FiducialDetector {
    async fn start(&mut self) {
        self.pipeline = Some(Pipeline::start(
            &self.config,
            self.detections.clone(),
            self.map_source_request.clone(),
            self.frames.clone(),
            tokio::runtime::Handle::current(),
        ));
    }

    async fn stop(&mut self) {
        if let Some(pipeline) = self.pipeline.take() {
            pipeline.stop();
        }
    }

    async fn on_map_source(&mut self, path: std_msgs::String) {
        if let Some(pipeline) = &self.pipeline {
            pipeline.on_map_source(&path.data);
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

/// Runs `ask` every `every` until `answered`, or until `ask` says no one can be asked any more.
async fn ask_until<Ask, Asked>(answered: impl Fn() -> bool, mut ask: Ask, every: Duration)
where
    Ask: FnMut() -> Asked,
    Asked: std::future::Future<Output = bool>,
{
    let mut ticks = tokio::time::interval(every);
    loop {
        ticks.tick().await;
        if answered() || !ask().await {
            return;
        }
    }
}

/// Each tag's size in meters: the premap's for a tag it holds, the configured one for any other.
struct TagSizes {
    /// By tag id, from `tag_sizes_m`.
    configured: BTreeMap<u32, f64>,
    /// By the id a tag's detections carry, from the premap of the first map source.
    premap: Mutex<HashMap<String, f64>>,
    has_map_source: AtomicBool,
}

impl TagSizes {
    fn new(configured: BTreeMap<u32, f64>) -> Self {
        Self {
            configured,
            premap: Mutex::new(HashMap::new()),
            has_map_source: AtomicBool::new(false),
        }
    }

    fn has_map_source(&self) -> bool {
        self.has_map_source.load(Ordering::Relaxed)
    }

    /// Takes the sizes of the premap's tags from the first map source, the one in use for the run.
    fn take_map_source(&self, path: &str) {
        if self.has_map_source.swap(true, Ordering::Relaxed) {
            return;
        }
        if path.is_empty() {
            info!("no premap in use, only the tags in tag_sizes_m have a size");
            return;
        }
        match premap::tag_sizes(path) {
            Ok(sizes) => {
                let mut tags: Vec<_> = sizes.iter().collect();
                tags.sort_by(|a, b| a.0.cmp(b.0));
                info!(premap = %path, ?tags, "tag sizes from the premap");
                *self.premap.lock().unwrap() = sizes;
            }
            Err(error) => {
                warn!(%error, "the premap's tags were not read, only the tags in tag_sizes_m have a size")
            }
        }
    }

    /// The size of tag `id`, whose detections carry `name`, None when nothing gives it one.
    fn of(&self, id: u32, name: &str) -> Option<f64> {
        let premap = self.premap.lock().unwrap();
        premap
            .get(name)
            .or_else(|| self.configured.get(&id))
            .copied()
    }
}

/// The module's work without its ports.
pub struct Pipeline {
    intake: Intake,
    video: SyncSender<CompressedVideo>,
    threads: Vec<JoinHandle<()>>,
    asking: tokio::task::JoinHandle<()>,
}

struct Shared {
    /// Frames the rate gate let through since the last stats line.
    frames_passed: AtomicUsize,
    tracker: Mutex<Tracker>,
    camera: Mutex<Option<Camera>>,
    sizes: TagSizes,
    dropped_packets: AtomicUsize,
    warn_interval: Duration,
    stats_interval: Duration,
}

/// The latest CameraInfo and the intrinsics it gives.
#[derive(Clone)]
struct Camera {
    info: CameraInfo,
    intrinsics: Result<CameraIntrinsics, String>,
}

/// Where frames enter: the rate gate, then the slot the detect thread takes the newest frame from.
#[derive(Clone)]
struct Intake {
    shared: Arc<Shared>,
    frames: watch::Sender<Option<Arc<Gray>>>,
}

impl Intake {
    /// Makes the frame captured at `stamp` and hands it on, if the rate gate lets it through.
    fn offer(&self, stamp: f64, frame: impl FnOnce() -> Result<Gray, String>) {
        if !self.shared.tracker.lock().unwrap().pass(stamp) {
            return;
        }
        match frame() {
            Ok(frame) => {
                self.frames.send_replace(Some(Arc::new(frame)));
                self.shared.frames_passed.fetch_add(1, Ordering::Relaxed);
            }
            Err(error) => warn_throttled!(self.shared.warn_interval, %error, "frame not used"),
        }
    }
}

impl Pipeline {
    pub fn start(
        config: &Config,
        output: Output<Detection3DArray>,
        map_source_request: Output<std_msgs::String>,
        tf_frames: Frames,
        runtime: tokio::runtime::Handle,
    ) -> Self {
        let shared = Arc::new(Shared {
            frames_passed: AtomicUsize::new(0),
            tracker: Mutex::new(Tracker::new(
                config.search_rate_hz,
                config.track_rate_hz,
                config.track_grace_s,
                config.window_min_margin_px,
            )),
            camera: Mutex::new(None),
            sizes: TagSizes::new(config.tag_sizes_m.clone()),
            dropped_packets: AtomicUsize::new(0),
            warn_interval: Duration::from_secs_f64(config.warn_interval_s),
            stats_interval: Duration::from_secs_f64(config.stats_interval_s),
        });
        // Asks PremapModule for the map source until it arrives
        let asking = runtime.spawn(ask_until(
            {
                let shared = Arc::clone(&shared);
                move || shared.sizes.has_map_source()
            },
            move || {
                let request = map_source_request.clone();
                async move { request.publish(&std_msgs::String::default()).await.is_ok() }
            },
            Duration::from_secs_f64(config.map_source_ask_s),
        ));
        let settings = Settings {
            decimation: config.decimation,
            threads: config.threads,
            max_hamming: config.max_hamming,
            min_side_px: config.min_side_px,
            max_reprojection_px: config.max_reprojection_px,
        };
        let (frames, latest) = watch::channel(None);
        let (video, packets) = sync_channel::<CompressedVideo>(config.video_queue);
        let intake = Intake { shared, frames };
        let decode_intake = intake.clone();
        let detect_shared = Arc::clone(&intake.shared);
        let threads = vec![
            std::thread::Builder::new()
                .name("fiducial-decode".into())
                .spawn(move || {
                    let mut decoder = VideoDecoder::new();
                    for packet in packets {
                        match decoder.decode(&packet) {
                            Ok(Some(decoded)) => {
                                decode_intake.offer(seconds(&decoded.stamp()), || decoded.luma())
                            }
                            Ok(None) => {}
                            Err(error) => {
                                warn_throttled!(decode_intake.shared.warn_interval, %error, "video packet not decoded")
                            }
                        }
                    }
                })
                .expect("spawn the decode thread"),
            std::thread::Builder::new()
                .name("fiducial-detect".into())
                .spawn(move || {
                    run_detector(&detect_shared, latest, settings, &output, &tf_frames, &runtime)
                })
                .expect("spawn the detect thread"),
        ];
        Self {
            intake,
            video,
            threads,
            asking,
        }
    }

    pub fn on_image(&self, msg: &Image) {
        self.intake
            .offer(seconds(&msg.header.stamp), || from_image(msg));
    }

    pub fn on_video(&self, msg: CompressedVideo) {
        if let Err(TrySendError::Full(_)) = self.video.try_send(msg) {
            self.intake
                .shared
                .dropped_packets
                .fetch_add(1, Ordering::Relaxed);
        }
    }

    pub fn on_camera_info(&self, info: CameraInfo) {
        let mut camera = self.intake.shared.camera.lock().unwrap();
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

    pub fn on_map_source(&self, path: &str) {
        self.intake.shared.sizes.take_map_source(path);
    }

    pub fn stop(self) {
        let Self {
            intake,
            video,
            threads,
            asking,
        } = self;
        asking.abort();
        drop((intake, video));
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

/// Counts since the last stats line.
struct Stats {
    since: Instant,
    frames: usize,
    whole_frames: usize,
    tags: usize,
    rejected: Rejected,
    detect: Duration,
}

impl Stats {
    fn new() -> Self {
        Self {
            since: Instant::now(),
            frames: 0,
            whole_frames: 0,
            tags: 0,
            rejected: Rejected::default(),
            detect: Duration::ZERO,
        }
    }

    fn record(&mut self, region: Region, tags: usize, rejected: Rejected, detect: Duration) {
        self.frames += 1;
        self.whole_frames += usize::from(region == Region::Full);
        self.tags += tags;
        self.rejected += rejected;
        self.detect += detect;
    }

    /// One stats line every `stats_interval`, then the counts start over.
    fn log_if_due(&mut self, shared: &Shared) {
        if self.since.elapsed() < shared.stats_interval {
            return;
        }
        info!(
            frames_passed = shared.frames_passed.swap(0, Ordering::Relaxed),
            frames = self.frames,
            whole_frames = self.whole_frames,
            tags = self.tags,
            rejected = ?self.rejected,
            packets_dropped = shared.dropped_packets.swap(0, Ordering::Relaxed),
            detect_ms = self.detect.as_secs_f64() * 1000.0 / self.frames.max(1) as f64,
            "fiducial detection"
        );
        *self = Self::new();
    }
}

fn run_detector(
    shared: &Shared,
    mut frames: watch::Receiver<Option<Arc<Gray>>>,
    settings: Settings,
    output: &Output<Detection3DArray>,
    tf_frames: &Frames,
    runtime: &tokio::runtime::Handle,
) {
    let camera_frame = &tf_frames["camera"];
    let tag_frame = |id: u32| tf_frames.get(&format!("tag_{id}"));
    let mut detector = TagDetector::new(settings);
    let mut stats = Stats::new();
    while runtime.block_on(frames.changed()).is_ok() {
        let Some(frame) = frames.borrow_and_update().clone() else {
            continue;
        };
        let camera = shared.camera.lock().unwrap().clone();
        let size_of = |id: u32| shared.sizes.of(id, &tag_name(id, tag_frame));
        let Some(observations) = detect_frame(
            &frame,
            camera.as_ref(),
            &size_of,
            &shared.tracker,
            &mut detector,
            &mut stats,
            shared.warn_interval,
        ) else {
            continue;
        };
        let msg = detections_message(&observations, camera_frame, &frame.stamp, tag_frame);
        if runtime.block_on(output.publish(&msg)).is_err() {
            return;
        }
        stats.log_if_due(shared);
    }
}

/// The frame's tags, None when the frame cannot be searched or detection fails.
fn detect_frame(
    frame: &Gray,
    camera: Option<&Camera>,
    size_of: &dyn Fn(u32) -> Option<f64>,
    tracker: &Mutex<Tracker>,
    detector: &mut TagDetector,
    stats: &mut Stats,
    warn_interval: Duration,
) -> Option<Vec<Observation>> {
    let Some(camera) = camera else {
        warn_throttled!(warn_interval, "no CameraInfo yet, frames skipped");
        return None;
    };
    let intrinsics = camera.intrinsics.as_ref().ok()?;
    if (camera.info.width as usize, camera.info.height as usize) != (frame.width, frame.height) {
        warn_throttled!(
            warn_interval,
            frame = %format!("{}x{}", frame.width, frame.height),
            camera_info = %format!("{}x{}", camera.info.width, camera.info.height),
            "frame size differs from CameraInfo, frames skipped"
        );
        return None;
    }
    let region = tracker
        .lock()
        .unwrap()
        .region(frame.seconds(), frame.width, frame.height);
    let started = Instant::now();
    let found = match region {
        Region::Full => detector.detect(frame, intrinsics, size_of),
        Region::Window(window) => detector.detect_window(frame, window, intrinsics, size_of),
    };
    let detect = started.elapsed();
    let (observations, rejected) = match found {
        Ok(found) => found,
        Err(error) => {
            warn_throttled!(warn_interval, %error, "detection failed");
            return None;
        }
    };
    if rejected.no_size > 0 {
        warn_throttled!(
            warn_interval,
            tags = rejected.no_size,
            "tags seen that neither the premap nor tag_sizes_m gives a size, not reported"
        );
    }
    tracker
        .lock()
        .unwrap()
        .record(frame.seconds(), region, &observations);
    stats.record(region, observations.len(), rejected, detect);
    Some(observations)
}

/// The id a tag's detections carry: its frame, `tag_<id>` when `tag_frame` gives none.
fn tag_name<'a>(id: u32, tag_frame: impl Fn(u32) -> Option<&'a str>) -> String {
    tag_frame(id).map_or_else(|| format!("tag_{id}"), str::to_string)
}

/// One message per processed frame, empty when it held no tags. Each detection is named by [`tag_name`] and carries its tag's size.
pub fn detections_message<'a>(
    observations: &[Observation],
    frame_id: &str,
    stamp: &Time,
    tag_frame: impl Fn(u32) -> Option<&'a str>,
) -> Detection3DArray {
    let header = Header {
        seq: 0,
        stamp: stamp.clone(),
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
                        x: tag.size_m,
                        y: tag.size_m,
                        z: 0.0,
                    },
                },
                id: tag_name(tag.id, &tag_frame),
            }
        })
        .collect();
    Detection3DArray { header, detections }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detect::tests::{
        gray, pinhole, render, settings, test_size, tilted_tag, HEIGHT, TAG_SIZE_M, WIDTH,
    };
    use crate::frames::tests::{h264, FRAME_NSEC, SEC};
    use crate::premap::tests::premap_with;

    #[test]
    fn h264_packets_and_raw_images_both_come_out_as_tag_detections() {
        let info = pinhole();
        let truth = tilted_tag();
        let luma = render(&info, &truth);
        let mut decoder = VideoDecoder::new();
        let mut frames = Vec::new();
        for packet in h264(WIDTH, HEIGHT, &vec![luma.clone(); 3], 0) {
            let decoded = decoder.decode(&packet).unwrap();
            frames.push(decoded.expect("one picture per packet").luma().unwrap());
        }
        let image = Image {
            header: Header {
                seq: 0,
                stamp: Time {
                    sec: SEC,
                    nsec: 3 * FRAME_NSEC,
                },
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
        for (i, frame) in frames.iter().enumerate() {
            let (observations, _) = detector.detect(frame, &intrinsics, &test_size).unwrap();
            let msg = detections_message(&observations, &frame.frame_id, &frame.stamp, |_| None);
            assert_eq!(msg.header.frame_id, "front_camera_optical");
            let nsec = i as i32 * FRAME_NSEC;
            assert_eq!(msg.header.stamp, Time { sec: SEC, nsec });
            assert_eq!(msg.detections.len(), 1);
            let tag = &msg.detections[0];
            assert_eq!(tag.id, "tag_7");
            assert_eq!(tag.bbox.size.x, TAG_SIZE_M);
            let p = &tag.bbox.center.position;
            let error = (nalgebra::Vector3::new(p.x, p.y, p.z) - truth.translation.vector).norm();
            assert!(error < 0.01, "{error} m");
            let q = &tag.bbox.center.orientation;
            let rotation = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
                q.w, q.x, q.y, q.z,
            ));
            let angle = rotation.angle_to(&truth.rotation).to_degrees();
            assert!(angle < 1.0, "{angle} deg");
            assert_eq!(tag.results[0].pose.pose, tag.bbox.center);
            let covariance = &tag.results[0].pose.covariance;
            for (row, column) in [
                (0, 0),
                (1, 1),
                (2, 2),
                (3, 3),
                (4, 4),
                (5, 5),
                (0, 4),
                (2, 3),
            ] {
                let (a, b) = (covariance[row * 6 + column], covariance[column * 6 + row]);
                assert!((a - b).abs() <= 1e-9 * a.abs(), "{row},{column}: {a} {b}");
                assert!(row != column || a > 0.0, "{row}: {a}");
            }
            // depth is the least certain of the three positions
            assert!(covariance[14] > covariance[0] && covariance[14] > covariance[7]);
        }
    }

    #[test]
    fn a_frame_is_searched_under_its_calibration_then_tracked_in_a_window() {
        let info = pinhole();
        let luma = render(&info, &tilted_tag());
        let camera = Camera {
            intrinsics: intrinsics(&info),
            info,
        };
        let tracker = Mutex::new(Tracker::new(2.0, 30.0, 0.5, 64.0));
        let mut detector = TagDetector::new(settings());
        let mut stats = Stats::new();
        let mut detect = |frame: &Gray, camera: Option<&Camera>| {
            detect_frame(
                frame,
                camera,
                &test_size,
                &tracker,
                &mut detector,
                &mut stats,
                Duration::from_secs(5),
            )
        };

        let first = gray(luma.clone(), 100, 0);
        assert!(detect(&first, None).is_none());
        let other_size = Gray {
            width: WIDTH / 2,
            ..gray(Vec::new(), 100, 0)
        };
        assert!(detect(&other_size, Some(&camera)).is_none());

        let found = detect(&first, Some(&camera)).unwrap();
        let tracked = detect(&gray(luma, 100, FRAME_NSEC), Some(&camera)).unwrap();
        assert_eq!((found.len(), tracked.len()), (1, 1));
        assert_eq!((stats.frames, stats.whole_frames), (2, 1));
    }

    #[test]
    fn a_detection_is_named_by_its_tags_frame() {
        let tag = |id| Observation {
            id,
            size_m: TAG_SIZE_M,
            corners_px: [[0.0; 2]; 4],
            camera_from_tag: tilted_tag(),
            covariance: None,
            side_px: 20.0,
        };
        let stamp = Time { sec: SEC, nsec: 0 };
        let msg = detections_message(&[tag(7), tag(8)], "front/optical", &stamp, |id| {
            (id == 7).then_some("door")
        });
        let ids: Vec<_> = msg.detections.iter().map(|d| d.id.as_str()).collect();
        assert_eq!(ids, ["door", "tag_8"]);
        assert_eq!(msg.header.frame_id, "front/optical");
    }

    #[test]
    fn a_tag_takes_its_size_from_the_premap_before_the_configured_one() {
        let (_dir, path) = premap_with(&[("door", 0.16), ("tag_8", 0.1)]);
        let sizes = TagSizes::new(BTreeMap::from([(7, 0.3), (9, 0.2)]));
        assert_eq!(sizes.of(9, "tag_9"), Some(0.2));

        sizes.take_map_source(&path);
        // the premap by the id a tag's detections carry, here tag 7's frame
        assert_eq!(sizes.of(7, "door"), Some(0.16));
        assert_eq!(sizes.of(8, "tag_8"), Some(0.1));
        assert_eq!(sizes.of(9, "tag_9"), Some(0.2));
        assert_eq!(sizes.of(5, "tag_5"), None);
    }

    #[test]
    fn only_the_first_map_source_is_taken() {
        let (_dir, path) = premap_with(&[("tag_7", 0.16)]);
        let sizes = TagSizes::new(BTreeMap::new());
        assert!(!sizes.has_map_source());
        sizes.take_map_source("");
        sizes.take_map_source(&path);
        assert!(sizes.has_map_source());
        assert_eq!(sizes.of(7, "tag_7"), None);
    }

    #[test]
    fn a_premap_that_cannot_be_read_leaves_the_configured_sizes() {
        let sizes = TagSizes::new(BTreeMap::from([(7, 0.3)]));
        sizes.take_map_source("/no/such/premap.db");
        assert!(sizes.has_map_source());
        assert_eq!(sizes.of(7, "tag_7"), Some(0.3));
    }

    #[tokio::test(start_paused = true)]
    async fn the_map_source_is_asked_for_until_it_arrives() {
        let sizes = Arc::new(TagSizes::new(BTreeMap::new()));
        let asked = Arc::new(AtomicUsize::new(0));
        let asking = tokio::spawn(ask_until(
            {
                let sizes = Arc::clone(&sizes);
                move || sizes.has_map_source()
            },
            {
                let asked = Arc::clone(&asked);
                move || {
                    asked.fetch_add(1, Ordering::Relaxed);
                    async { true }
                }
            },
            Duration::from_secs(1),
        ));
        tokio::time::sleep(Duration::from_millis(2500)).await;
        assert_eq!(asked.load(Ordering::Relaxed), 3);

        sizes.take_map_source("");
        tokio::time::sleep(Duration::from_secs(5)).await;
        assert_eq!(asked.load(Ordering::Relaxed), 3);
        assert!(asking.is_finished());
    }
}
