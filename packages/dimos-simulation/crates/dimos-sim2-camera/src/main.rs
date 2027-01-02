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

//! `sim2_camera`: one camera's sim2 twin as a native module, WorldState in and H.264 out, drawn with `usdcam` directly in-process (no PyO3, one camera per process).

use std::sync::{Arc, Mutex};

use dimos_module::lcm_msgs::foxglove_msgs::CompressedVideo;
use dimos_module::lcm_msgs::sensor_msgs::CameraInfo;
use dimos_module::lcm_msgs::std_msgs::{Bool, Header};
use dimos_module::lcm_msgs::world_msgs::WorldState;
use dimos_module::{native_config, run_with_transport, Input, Module, Output};
use dimos_sim2_camera::acquisition::Acquisition;
use dimos_sim2_camera::encoder::{Frame as EncFrame, H264Settings, H264Stream, Pixels};
use dimos_sim2_camera::pose::Mount;
use dimos_sim2_camera::render::{self, CameraSetup};
use dimos_sim2_world::WorldMirror;
use usdcam::{DistortionModel, Lens, Pinhole};

// Nanoseconds per second: the unit every WorldState and message stamp here uses.
const NS_PER_SECOND: i64 = 1_000_000_000;

#[native_config]
struct Config {
    /// The scene's one materialized USD file: change it to point this camera at a different composed scene.
    usd: String,
    /// Every moving body's WorldState path, in the order usdcam poses them.
    bodies: Vec<String>,
    /// Each of `bodies`' prim path in `usd` (without the leading '/'), in the same order: a namespaced body (traffic under its spawn point) sits elsewhere in the USD than its WorldState path says.
    body_prims: Vec<String>,
    /// Indices into `bodies` usdcam never draws: this camera's own housing.
    hidden: Vec<i64>,
    /// The optical tf frame this camera's images and CameraInfo are stamped with.
    frame_id: String,
    width: i64,
    height: i64,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    /// Frames per second: how often WorldState is sampled for a new render.
    hz: f64,
    /// -1 for a world-mounted camera, else an index into `bodies`.
    mount_body: i64,
    /// This camera's fixed offset from its mount (or the world), row-major 4x4, flattened.
    mount_offset: [f64; 16],
    /// usdcam's cache cap, GB; 0 keeps usdcam's own default: raise it for a cache that keeps getting evicted and rebuilt.
    cache_max_gb: f64,
    /// ROS's CameraInfo name for this lens's distortion ("plumb_bob" or "equidistant"/fisheye); unknown names draw a plain pinhole.
    #[validate(length(min = 1))]
    distortion_model: String,
    /// This lens's distortion coefficients, in `distortion_model`'s order; empty draws a plain pinhole.
    distortion: Vec<f64>,
    /// Forces one H.264 encoder by name; empty tries NVENC, then VideoToolbox, then libx264, whichever opens first.
    h264_encoder: String,
    /// 0 leaves the bitrate to the encoder's own rate control; a robot's blueprint sets its real encoder's.
    h264_bitrate_bps: i64,
    /// 0 means one keyframe a second.
    h264_gop: i64,
    /// 0 lets the codec pick its own thread count.
    h264_threads: i64,
    h264_preset: String,
    h264_nvenc_preset: String,
    /// Each frame's packet sent as it is encoded; turn it off to let the encoder hold frames back for smaller packets, at more latency.
    h264_low_latency: bool,
    h264_peak_bitrate_ratio: f64,
    /// Frames that may wait between drawing and encoding; raise it if the encoder stalls.
    #[validate(range(min = 1))]
    queued_frames: i64,
    /// Seconds of frames (at `hz`) one "camera frames" log line sums.
    timing_log_s: f64,
}

/// What the render worker hands back to the async side to publish.
enum Produced {
    Video(CompressedVideo),
    Info(Box<CameraInfo>),
    // Once, when the worker has tried to load the scene: whether it can draw.
    Loaded(bool),
}

/// The latest mirrored WorldState, written by the async handler and read by the render worker thread.
struct Shared {
    latest: Mutex<Option<WorldState>>,
}

#[derive(Module)]
#[module(setup = spawn_worker, teardown = stop_worker)]
struct Sim2Camera {
    #[input(decode = WorldState::decode, handler = on_world_state)]
    observations: Input<WorldState>,
    #[output(encode = CompressedVideo::encode)]
    color_image: Output<CompressedVideo>,
    #[output(encode = CameraInfo::encode)]
    camera_info: Output<CameraInfo>,
    /// Sent once: whether the scene loaded, so the world can start once every sensor can publish.
    #[output(encode = Bool::encode)]
    camera_loaded: Output<Bool>,
    #[config]
    config: Config,
    mirror: WorldMirror,
    sampling: Option<Acquisition>,
    shared: Option<Arc<Shared>>,
    // Wakes the worker thread when a sample is due; capacity 1, so a busy worker drops extra wakes rather than queuing them.
    wake: Option<std::sync::mpsc::SyncSender<()>>,
    worker: Option<std::thread::JoinHandle<()>>,
}

fn mount_offset_matrix(flat: &[f64; 16]) -> [[f64; 4]; 4] {
    std::array::from_fn(|row| std::array::from_fn(|col| flat[row * 4 + col]))
}

fn mount_of(config: &Config) -> Mount {
    Mount {
        body: (config.mount_body >= 0).then_some(config.mount_body as usize),
        offset: mount_offset_matrix(&config.mount_offset),
    }
}

impl Sim2Camera {
    async fn spawn_worker(&mut self) {
        let hz = self.config.hz;
        self.sampling = Some(Acquisition::new(hz).expect("config validated hz > 0"));
        let shared = Arc::new(Shared {
            latest: Mutex::new(None),
        });
        self.shared = Some(shared.clone());
        let (wake_tx, wake_rx) = std::sync::mpsc::sync_channel::<()>(1);
        self.wake = Some(wake_tx);
        let queued =
            usize::try_from(self.config.queued_frames).expect("config validated queued_frames > 0");
        let (results_tx, mut results_rx) = tokio::sync::mpsc::channel::<Produced>(queued);
        let config = clone_config(&self.config);
        self.worker = Some(std::thread::spawn(move || {
            if let Err(error) = render_worker(config, shared, wake_rx, results_tx.clone()) {
                tracing::error!("camera render worker failed: {error}");
            }
        }));
        let color_image = self.color_image.clone();
        let camera_info = self.camera_info.clone();
        let camera_loaded = self.camera_loaded.clone();
        tokio::spawn(async move {
            while let Some(produced) = results_rx.recv().await {
                let result = match produced {
                    Produced::Video(packet) => color_image.publish(&packet).await,
                    Produced::Info(info) => camera_info.publish(&*info).await,
                    Produced::Loaded(data) => camera_loaded.publish_once_heard(&Bool { data }),
                };
                if let Err(error) = result {
                    tracing::warn!("camera frame not sent: {error}");
                }
            }
        });
    }

    async fn on_world_state(&mut self, msg: WorldState) {
        let result = match self.mirror.apply(msg) {
            Ok(result) => result,
            Err(error) => {
                tracing::warn!("world state rejected: {error}");
                return;
            }
        };
        let Some(state) = result else { return };
        let measured = dimos_sim2_world::measured_ns(&state);
        let due = match self
            .sampling
            .as_mut()
            .expect("spawn_worker runs first")
            .due(measured)
        {
            Ok(due) => due,
            Err(error) => {
                tracing::warn!("camera acquisition schedule rejected a sample: {error}");
                return;
            }
        };
        if let Some(shared) = &self.shared {
            *shared
                .latest
                .lock()
                .expect("render worker never panics while holding this") = Some(state);
        }
        if due {
            if let Some(wake) = &self.wake {
                let _ = wake.try_send(());
            }
        }
    }

    async fn stop_worker(&mut self) {
        // Dropping the sender ends the worker's blocking recv loop.
        self.wake = None;
        if let Some(handle) = self.worker.take() {
            if handle.join().is_err() {
                tracing::error!("camera render worker panicked");
            }
        }
    }
}

/// `#[native_config]` does not derive `Clone`, so the worker thread gets its own copy by hand.
fn clone_config(config: &Config) -> Config {
    Config {
        usd: config.usd.clone(),
        bodies: config.bodies.clone(),
        body_prims: config.body_prims.clone(),
        hidden: config.hidden.clone(),
        frame_id: config.frame_id.clone(),
        width: config.width,
        height: config.height,
        fx: config.fx,
        fy: config.fy,
        cx: config.cx,
        cy: config.cy,
        hz: config.hz,
        mount_body: config.mount_body,
        mount_offset: config.mount_offset,
        cache_max_gb: config.cache_max_gb,
        distortion_model: config.distortion_model.clone(),
        distortion: config.distortion.clone(),
        h264_encoder: config.h264_encoder.clone(),
        h264_bitrate_bps: config.h264_bitrate_bps,
        h264_gop: config.h264_gop,
        h264_threads: config.h264_threads,
        h264_preset: config.h264_preset.clone(),
        h264_nvenc_preset: config.h264_nvenc_preset.clone(),
        h264_low_latency: config.h264_low_latency,
        h264_peak_bitrate_ratio: config.h264_peak_bitrate_ratio,
        queued_frames: config.queued_frames,
        timing_log_s: config.timing_log_s,
    }
}

/// Loads the scene once, then renders+encodes+publishes the latest shared pose each time `wake` fires, until it closes.
fn render_worker(
    config: Config,
    shared: Arc<Shared>,
    wake: std::sync::mpsc::Receiver<()>,
    results: tokio::sync::mpsc::Sender<Produced>,
) -> Result<(), String> {
    let setup = CameraSetup {
        usd: config.usd.clone(),
        body_prims: config.body_prims.clone(),
        hidden: config.hidden.iter().map(|&i| i as usize).collect(),
        cache_max_gb: config.cache_max_gb,
    };
    let lens = Lens {
        pinhole: Pinhole {
            width: config.width as u32,
            height: config.height as u32,
            fx: config.fx as f32,
            fy: config.fy as f32,
            cx: config.cx as f32,
            cy: config.cy as f32,
        },
        distortion: config.distortion.clone(),
        model: DistortionModel::from_ros(&config.distortion_model),
    };
    // I420 from the GPU: the encoder takes it as is, with no RGB to convert on the CPU.
    let loaded = ffmpeg_next::init()
        .map_err(|e| e.to_string())
        .and_then(|()| render::load(&setup, &lens, usdcam::render::Format::I420));
    if results
        .blocking_send(Produced::Loaded(loaded.is_ok()))
        .is_err()
    {
        return Ok(()); // the module stopped: the publish task is gone too.
    }
    let mut renderer = loaded?;
    let mount = mount_of(&config);
    let settings = H264Settings {
        encoder: config.h264_encoder.clone(),
        bitrate_bps: config.h264_bitrate_bps.max(0) as u32,
        peak_bitrate_ratio: config.h264_peak_bitrate_ratio,
        gop: config.h264_gop.max(0) as u32,
        threads: config.h264_threads.max(0) as u32,
        preset: config.h264_preset.clone(),
        nvenc_preset: config.h264_nvenc_preset.clone(),
        low_latency: config.h264_low_latency,
    };
    let mut stream = H264Stream::new(settings, config.hz);
    let mut image = Vec::new();
    // The measured time of each frame started and not yet handed back, oldest first: usdcam hands a frame back on a later call.
    let mut started: std::collections::VecDeque<i64> = std::collections::VecDeque::new();
    let mut timing = FrameTiming::new(config.hz * config.timing_log_s);
    while wake.recv().is_ok() {
        let Some(state) = shared
            .latest
            .lock()
            .expect("the async side never panics while holding this")
            .clone()
        else {
            continue;
        };
        let Some(poses) = render::body_poses(&state, &config.bodies) else {
            continue; // a body WorldState does not yet name: wait for a complete sample.
        };
        let drawing = std::time::Instant::now();
        let Some(handed_back) =
            render::render_streaming(&mut renderer, &mount, &poses, &mut image)?
        else {
            continue; // the mount names a body body_poses does not have.
        };
        let draw_ms = drawing.elapsed().as_secs_f64() * 1e3;
        started.push_back(dimos_sim2_world::measured_ns(&state));
        if !handed_back {
            continue;
        }
        let stamp_ns = started
            .pop_front()
            .expect("a handed-back frame was started");
        let encoding = std::time::Instant::now();
        let frame = EncFrame {
            pixels: &image,
            layout: Pixels::I420,
            width: config.width as u32,
            height: config.height as u32,
            stamp_ns,
            frame_id: config.frame_id.clone(),
        };
        match stream.encode(&frame) {
            Ok(packets) => {
                for packet in packets {
                    let video = CompressedVideo {
                        timestamp: nanos_to_builtin_time(packet.stamp_ns),
                        frame_id: packet.frame_id,
                        data: packet.data,
                        format: "h264".into(),
                    };
                    if results.blocking_send(Produced::Video(video)).is_err() {
                        return Ok(()); // the module stopped: the publish task is gone too.
                    }
                }
            }
            Err(error) => tracing::warn!("camera frame not encoded: {error}"),
        }
        timing.record(draw_ms, encoding.elapsed().as_secs_f64() * 1e3);
        let info = CameraInfo {
            header: Header {
                seq: 0,
                stamp: nanos_to_time(stamp_ns),
                frame_id: config.frame_id.clone(),
            },
            height: config.height as i32,
            width: config.width as i32,
            distortion_model: config.distortion_model.clone(),
            D: config.distortion.clone(),
            K: [
                config.fx, 0.0, config.cx, 0.0, config.fy, config.cy, 0.0, 0.0, 1.0,
            ],
            R: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            P: [
                config.fx, 0.0, config.cx, 0.0, 0.0, config.fy, config.cy, 0.0, 0.0, 0.0, 1.0, 0.0,
            ],
            binning_x: 0,
            binning_y: 0,
            roi: Default::default(),
        };
        if results
            .blocking_send(Produced::Info(Box::new(info)))
            .is_err()
        {
            return Ok(());
        }
    }
    Ok(())
}

fn nanos_to_time(ns: i64) -> dimos_module::lcm_msgs::std_msgs::Time {
    dimos_module::lcm_msgs::std_msgs::Time {
        sec: ns.div_euclid(NS_PER_SECOND) as i32,
        nsec: ns.rem_euclid(NS_PER_SECOND) as i32,
    }
}

fn nanos_to_builtin_time(ns: i64) -> dimos_module::lcm_msgs::builtin_interfaces::Time {
    dimos_module::lcm_msgs::builtin_interfaces::Time {
        sec: ns.div_euclid(NS_PER_SECOND) as i32,
        nanosec: ns.rem_euclid(NS_PER_SECOND) as i32,
    }
}

#[tokio::main]
async fn main() {
    run_with_transport::<Sim2Camera>().await;
}

/// Each camera frame's draw and encode times, logged once per the config's timing_log_s of frames at the camera's rate.
struct FrameTiming {
    every: usize,
    frames: usize,
    draw_ms: f64,
    encode_ms: f64,
    since: std::time::Instant,
}

impl FrameTiming {
    fn new(frames: f64) -> FrameTiming {
        FrameTiming {
            every: frames.round().max(1.0) as usize,
            frames: 0,
            draw_ms: 0.0,
            encode_ms: 0.0,
            since: std::time::Instant::now(),
        }
    }

    fn record(&mut self, draw_ms: f64, encode_ms: f64) {
        self.frames += 1;
        self.draw_ms += draw_ms;
        self.encode_ms += encode_ms;
        if self.frames < self.every {
            return;
        }
        let frames = self.frames as f64;
        tracing::info!(
            fps = frames / self.since.elapsed().as_secs_f64(),
            draw_ms = self.draw_ms / frames,
            encode_ms = self.encode_ms / frames,
            "camera frames"
        );
        *self = FrameTiming {
            every: self.every,
            ..FrameTiming::new(1.0)
        };
    }
}
