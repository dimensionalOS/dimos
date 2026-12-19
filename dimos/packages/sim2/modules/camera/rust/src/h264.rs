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

//! H264CameraSim's native twin: the camera on its mount, each frame encoded to H.264 (Annex-B, no B-frames, each packet the frame just drawn) and sent with its camera_info, as the real camera sends them.

use dimos_module::lcm_msgs::builtin_interfaces::Time;
use dimos_module::lcm_msgs::foxglove_msgs::CompressedVideo;
use dimos_module::lcm_msgs::sensor_msgs::CameraInfo;
use dimos_module::{native_config, rpc_methods, Frames, Input, Module, Output, RpcInbox};
use dimos_sim2::lcm_msgs::world_msgs::WorldObservations;
use openh264::encoder::{
    BitRate, Encoder, EncoderConfig, FrameRate, IntraFramePeriod, RateControlMode,
};
use openh264::formats::YUVBuffer;
use openh264::OpenH264API;
use tokio::runtime::Handle;

use crate::camera::{film, header, lens, locked, Camera, Shared};

#[native_config]
#[derive(Clone)]
pub struct Config {
    camera: Camera,
    #[validate(range(min = 1))]
    bitrate_bps: u32,
    /// Frames from one keyframe to the next.
    #[validate(range(min = 1))]
    gop: u32,
}

#[derive(Module)]
#[module(traits(dimos_module::tf::TF_MODULE, dimos_hardware_loader::HARDWARE_MODULE), teardown = stop)]
pub struct H264CameraSim {
    #[input(decode = WorldObservations::decode, handler = on_world)]
    world_observations: Input<WorldObservations>,
    #[output(encode = CompressedVideo::encode)]
    video: Output<CompressedVideo>,
    #[output(encode = CameraInfo::encode)]
    camera_info: Output<CameraInfo>,
    #[frames]
    frames: Frames,
    #[config]
    config: Config,
    #[rpc]
    rpc: RpcInbox,
    shared: Shared,
}

#[rpc_methods]
impl H264CameraSim {
    /// The world's snapshot() (what it said before this listened) and its composed USD layer's path.
    async fn load_world(
        &mut self,
        snapshot: ciborium::Value,
        world_usd: String,
    ) -> Result<(), String> {
        locked(&self.shared.world).load_snapshot(&snapshot)?;
        *self
            .shared
            .world_usd
            .lock()
            .unwrap_or_else(|p| p.into_inner()) = Some(world_usd);
        self.start_once_ready();
        Ok(())
    }
}

/// The H.264 encoder a camera streams through: the platform's hardware encoder (VideoToolbox on macOS), else openh264 in software. Both give Annex-B access units, SPS and PPS before each keyframe, no B-frames.
enum Video {
    #[cfg(target_os = "macos")]
    Hardware(crate::videotoolbox::Encoder),
    Software(Encoder),
}

impl Video {
    fn open(config: &Config) -> Result<Video, String> {
        #[cfg(target_os = "macos")]
        match crate::videotoolbox::Encoder::new(
            config.camera.width,
            config.camera.height,
            config.bitrate_bps,
            config.gop,
            config.camera.rate_hz,
        ) {
            Ok(hardware) => return Ok(Video::Hardware(hardware)),
            Err(error) => tracing::warn!(%error, "no hardware H.264 encoder; encoding in software"),
        }
        encoder(config).map(Video::Software)
    }

    /// The image format it takes from the renderer, converted on the GPU.
    fn format(&self) -> usdcam::Format {
        match self {
            #[cfg(target_os = "macos")]
            Video::Hardware(_) => usdcam::Format::Nv12,
            Video::Software(_) => usdcam::Format::I420,
        }
    }

    fn encode(&mut self, frame: Vec<u8>, size: (usize, usize)) -> Result<Vec<u8>, String> {
        match self {
            #[cfg(target_os = "macos")]
            Video::Hardware(encoder) => encoder.encode(&frame),
            Video::Software(encoder) => {
                let yuv = YUVBuffer::from_vec(frame, size.0, size.1);
                encoder
                    .encode(&yuv)
                    .map(|bits| bits.to_vec())
                    .map_err(|e| e.to_string())
            }
        }
    }
}

/// An encoder as a hardware encoder streams: a frame's bits at the stream's bitrate, a keyframe every gop frames, never a frame skipped.
fn encoder(config: &Config) -> Result<Encoder, String> {
    let settings = EncoderConfig::new()
        .bitrate(BitRate::from_bps(config.bitrate_bps))
        .max_frame_rate(FrameRate::from_hz(config.camera.rate_hz as f32))
        .rate_control_mode(RateControlMode::Bitrate)
        .intra_frame_period(IntraFramePeriod::from_num_frames(config.gop))
        .skip_frames(false);
    Encoder::with_api_config(OpenH264API::from_source(), settings).map_err(|e| e.to_string())
}

impl H264CameraSim {
    async fn on_world(&mut self, message: WorldObservations) {
        if locked(&self.shared.world).apply(&message) {
            self.start_once_ready();
        }
    }

    async fn stop(&mut self) {
        self.shared
            .stopping
            .store(true, std::sync::atomic::Ordering::Relaxed);
    }

    fn start_once_ready(&mut self) {
        let Some((shapes, usd)) = self.shared.ready_to_start() else {
            return;
        };
        let config = self.config.clone();
        let camera = config.camera.clone();
        let Some(optical) = self.frames.get(&camera.optical_role).map(str::to_string) else {
            tracing::error!(
                role = camera.optical_role,
                "no tf role for the optical frame"
            );
            std::process::exit(1)
        };
        let (shared, handle) = (self.shared.clone(), Handle::current());
        let (videos, infos) = (self.video.clone(), self.camera_info.clone());
        let optical_sent = optical.clone();
        std::thread::spawn(move || {
            let mut video = match Video::open(&config) {
                Ok(video) => video,
                Err(error) => {
                    tracing::error!(%error, "cannot open the H.264 encoder");
                    std::process::exit(1)
                }
            };
            let info = lens(&camera, &optical);
            let size = (camera.width as usize, camera.height as usize);
            let format = video.format();
            // Encoded and sent on their own thread, so a frame encodes while the next draws; a frame waits for at most one before it.
            let (frames, drawn) = std::sync::mpsc::sync_channel::<(Vec<u8>, f64)>(1);
            let sender = std::thread::spawn(move || {
                for (frame, stamp) in drawn {
                    let data = match video.encode(frame, size) {
                        Ok(data) => data,
                        Err(error) => {
                            tracing::warn!(%error, "cannot encode the frame");
                            continue;
                        }
                    };
                    let mut stamped = info.clone();
                    stamped.header = header(&optical_sent, stamp);
                    let video_message = CompressedVideo {
                        timestamp: Time {
                            sec: stamped.header.stamp.sec,
                            nanosec: stamped.header.stamp.nsec,
                        },
                        frame_id: optical_sent.clone(),
                        data,
                        format: "h264".into(),
                    };
                    handle.block_on(async {
                        if let Err(error) = videos.publish(&video_message).await {
                            tracing::warn!(%error, "cannot publish the video");
                        }
                        if let Err(error) = infos.publish(&stamped).await {
                            tracing::warn!(%error, "cannot publish the camera_info");
                        }
                    });
                }
            });
            let published = film(
                &camera,
                format,
                &shared,
                &optical,
                &shapes,
                &usd,
                |frame, stamp| {
                    if frames.send((frame, stamp)).is_err() {
                        tracing::warn!("the encoder thread stopped");
                    }
                },
            );
            drop(frames);
            let _ = sender.join();
            if let Err(error) = published {
                tracing::error!(%error, "the camera stopped");
                std::process::exit(1)
            }
        });
    }
}
