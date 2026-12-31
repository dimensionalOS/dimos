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

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use dimos_module::lcm_msgs::foxglove_msgs::CompressedVideo;
use dimos_module::lcm_msgs::sensor_msgs::CameraInfo;
use dimos_module::lcm_msgs::std_msgs::Header;
use dimos_module::lcm_msgs::world_msgs::WorldState;
use dimos_module::{native_config, run_with_transport, Input, Module, Output};
use dimos_sim2_camera::acquisition::Acquisition;
use dimos_sim2_camera::encoder::{Frame as EncFrame, H264Settings, H264Stream};
use dimos_sim2_camera::pose::{
    eye_and_optical_axes, homogeneous, quaternion_to_matrix, view_pose, Mount,
};
use dimos_sim2_world::WorldMirror;
use usdcam::glam::{Mat3, Vec3};
use usdcam::render::Renderer;
use usdcam::{Agx, DistortionModel, Lens, Look, Pinhole, Style};

// Nanoseconds per second: the unit every WorldState and message stamp here uses.
const NS_PER_SECOND: i64 = 1_000_000_000;

#[native_config]
struct Config {
    /// The scene's one materialized USD file: change it to point this camera at a different composed scene.
    usd: String,
    /// Every moving body's USD prim path, in the order usdcam poses them (WorldState's own per-entity paths).
    bodies: Vec<String>,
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
    /// Forces one H.264 encoder by name; empty tries NVENC, then VideoToolbox, then libx264, whichever opens first.
    h264_encoder: String,
    /// 0 scales the real Rockchip encoder's bitrate to this stream's size and rate.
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
}

/// What the render worker hands back to the async side to publish.
enum Produced {
    Video(CompressedVideo),
    Info(CameraInfo),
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
    #[config]
    config: Config,
    mirror: WorldMirror,
    sampling: Option<Acquisition>,
    shared: Option<Arc<Shared>>,
    // Wakes the worker thread when a sample is due; capacity 1, so a busy worker drops extra wakes rather than queuing them.
    wake: Option<std::sync::mpsc::SyncSender<()>>,
    worker: Option<std::thread::JoinHandle<()>>,
}

impl Default for Sim2Camera {
    fn default() -> Self {
        unreachable!("dimos_module::Module construction fills every #[input]/#[output]/#[config] field; this default is for the plain fields only, never called on its own")
    }
}

fn mount_offset_matrix(flat: &[f64; 16]) -> [[f64; 4]; 4] {
    let mut m = [[0.0; 4]; 4];
    for row in 0..4 {
        for col in 0..4 {
            m[row][col] = flat[row * 4 + col];
        }
    }
    m
}

fn mount_of(config: &Config) -> Mount {
    Mount {
        body: (config.mount_body >= 0).then_some(config.mount_body as usize),
        offset: mount_offset_matrix(&config.mount_offset),
    }
}

/// Every moving body's world pose in `bodies`' order; `None` if WorldState does not yet name one of them.
fn body_poses(state: &WorldState, bodies: &[String]) -> Option<Vec<[[f64; 4]; 4]>> {
    bodies
        .iter()
        .map(|path| {
            dimos_sim2_world::body_pose(state, path)
                .ok()
                .flatten()
                .map(|row| {
                    homogeneous(
                        quaternion_to_matrix([row[3], row[4], row[5], row[6]]),
                        [row[0], row[1], row[2]],
                    )
                })
        })
        .collect()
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
        let (results_tx, mut results_rx) = tokio::sync::mpsc::channel::<Produced>(8);
        let config = clone_config(&self.config);
        self.worker = Some(std::thread::spawn(move || {
            if let Err(error) = render_worker(config, shared, wake_rx, results_tx.clone()) {
                tracing::error!("camera render worker failed: {error}");
            }
        }));
        let color_image = self.color_image.clone();
        let camera_info = self.camera_info.clone();
        tokio::spawn(async move {
            while let Some(produced) = results_rx.recv().await {
                let result = match produced {
                    Produced::Video(packet) => color_image.publish(&packet).await,
                    Produced::Info(info) => camera_info.publish(&info).await,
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
            let _ = handle.join();
        }
    }
}

/// `#[native_config]` does not derive `Clone`, so the worker thread gets its own copy by hand.
fn clone_config(config: &Config) -> Config {
    Config {
        usd: config.usd.clone(),
        bodies: config.bodies.clone(),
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
        h264_encoder: config.h264_encoder.clone(),
        h264_bitrate_bps: config.h264_bitrate_bps,
        h264_gop: config.h264_gop,
        h264_threads: config.h264_threads,
        h264_preset: config.h264_preset.clone(),
        h264_nvenc_preset: config.h264_nvenc_preset.clone(),
        h264_low_latency: config.h264_low_latency,
        h264_peak_bitrate_ratio: config.h264_peak_bitrate_ratio,
    }
}

/// Loads the scene once, then renders+encodes+publishes the latest shared pose each time `wake` fires, until it closes.
fn render_worker(
    config: Config,
    shared: Arc<Shared>,
    wake: std::sync::mpsc::Receiver<()>,
    results: tokio::sync::mpsc::Sender<Produced>,
) -> Result<(), String> {
    ffmpeg_next::init().map_err(|e| e.to_string())?;
    let hidden: std::collections::BTreeSet<usize> =
        config.hidden.iter().map(|&i| i as usize).collect();
    let moving: std::collections::BTreeSet<usize> = (0..config.bodies.len()).collect();
    let body_of = |path: &str| {
        config
            .bodies
            .iter()
            .position(|known| known == path)
            .map(|index| (index, true))
    };
    if config.cache_max_gb > 0.0 {
        std::env::set_var("USDCAM_CACHE_MAX_GB", config.cache_max_gb.to_string());
    }
    let look = Look::default();
    let style = Style::default();
    let scene = usdcam::cache::load(
        &config.usd,
        &body_of,
        &config.bodies.join("\n"),
        look.textures,
        look.sun_strength,
        &style,
    )
    .map_err(|e| format!("usdcam scene load: {e}"))?;
    let lens = Lens {
        pinhole: Pinhole {
            width: config.width as u32,
            height: config.height as u32,
            fx: config.fx as f32,
            fy: config.fy as f32,
            cx: config.cx as f32,
            cy: config.cy as f32,
        },
        // Plain zeros: draws the pinhole of the camera's intrinsics, matching Python's draws_distortion=False default.
        distortion: vec![0.0; 5],
        model: DistortionModel::Standard,
    };
    let agx = Agx::builtin();
    let options = look.options(&scene, lens.pinhole, &style);
    let mut renderer = Renderer::new(&scene, &moving, &hidden, &agx, options)
        .map_err(|e| format!("usdcam renderer: {e}"))?;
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
    while wake.recv().is_ok() {
        let Some(state) = shared
            .latest
            .lock()
            .expect("the async side never panics while holding this")
            .clone()
        else {
            continue;
        };
        let Some(poses) = body_poses(&state, &config.bodies) else {
            continue; // a body WorldState does not yet name: wait for a complete sample.
        };
        let Some(view) = view_pose(&mount, &poses) else {
            continue;
        };
        let (eye, axes) = eye_and_optical_axes(&view);
        let optical = Mat3::from_cols(
            Vec3::from(axes[0]),
            Vec3::from(axes[1]),
            Vec3::from(axes[2]),
        );
        let body_transforms: HashMap<usize, usdcam::glam::Mat4> = poses
            .iter()
            .enumerate()
            .map(|(index, pose)| {
                let rotation = usdcam::glam::Quat::from_mat3(&row_major_to_mat3(pose));
                let position = Vec3::new(pose[0][3] as f32, pose[1][3] as f32, pose[2][3] as f32);
                (
                    index,
                    usdcam::glam::Mat4::from_rotation_translation(rotation, position),
                )
            })
            .collect();
        Renderer::render_all_into(
            &mut [&mut renderer],
            &[(Vec3::from(eye), optical)],
            &body_transforms,
            std::slice::from_mut(&mut image),
        )
        .map_err(|e| format!("usdcam draw: {e}"))?;
        renderer
            .flush_into(&mut image)
            .map_err(|e| format!("usdcam flush: {e}"))?;
        let stamp_ns = dimos_sim2_world::measured_ns(&state);
        let frame = EncFrame {
            rgb: &image,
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
        let info = CameraInfo {
            header: Header {
                seq: 0,
                stamp: nanos_to_time(stamp_ns),
                frame_id: config.frame_id.clone(),
            },
            height: config.height as i32,
            width: config.width as i32,
            distortion_model: "plumb_bob".into(),
            D: vec![0.0; 5],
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
        if results.blocking_send(Produced::Info(info)).is_err() {
            return Ok(());
        }
    }
    Ok(())
}

fn row_major_to_mat3(pose: &[[f64; 4]; 4]) -> usdcam::glam::Mat3 {
    usdcam::glam::Mat3::from_cols(
        Vec3::new(pose[0][0] as f32, pose[1][0] as f32, pose[2][0] as f32),
        Vec3::new(pose[0][1] as f32, pose[1][1] as f32, pose[2][1] as f32),
        Vec3::new(pose[0][2] as f32, pose[1][2] as f32, pose[2][2] as f32),
    )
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
