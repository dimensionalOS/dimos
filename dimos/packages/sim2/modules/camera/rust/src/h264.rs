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

//! RockchipH264CameraSim's native twin: the camera on its mount, each frame encoded to H.264 (Annex-B, no B-frames, each packet the frame just drawn) and sent with its camera_info, as the real camera sends them.

use dimos_module::lcm_msgs::builtin_interfaces::Time;
use dimos_module::lcm_msgs::foxglove_msgs::CompressedVideo;
use dimos_module::lcm_msgs::sensor_msgs::CameraInfo;
use dimos_module::{native_config, rpc_methods, Frames, Input, Module, Output, RpcInbox};
use openh264::encoder::{
    BitRate, Encoder, EncoderConfig, FrameRate, IntraFramePeriod, RateControlMode,
};
use openh264::formats::{RgbSliceU8, YUVBuffer};
use openh264::OpenH264API;
use sim2_world_mirror::lcm_msgs::world_msgs::WorldObservations;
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
        std::thread::spawn(move || {
            let mut encoder = match encoder(&config) {
                Ok(encoder) => encoder,
                Err(error) => {
                    tracing::error!(%error, "cannot open the H.264 encoder");
                    std::process::exit(1)
                }
            };
            let info = lens(&camera, &optical);
            let size = (camera.width as usize, camera.height as usize);
            let published = film(&camera, &shared, &optical, &shapes, &usd, |rgb, stamp| {
                let yuv = YUVBuffer::from_rgb_source(RgbSliceU8::new(&rgb, size));
                let data = match encoder.encode(&yuv) {
                    Ok(bits) => bits.to_vec(),
                    Err(error) => {
                        tracing::warn!(%error, "cannot encode the frame");
                        return;
                    }
                };
                let mut stamped = info.clone();
                stamped.header = header(&optical, stamp);
                let video = CompressedVideo {
                    timestamp: Time {
                        sec: stamped.header.stamp.sec,
                        nanosec: stamped.header.stamp.nsec,
                    },
                    frame_id: optical.clone(),
                    data,
                    format: "h264".into(),
                };
                handle.block_on(async {
                    if let Err(error) = videos.publish(&video).await {
                        tracing::warn!(%error, "cannot publish the video");
                    }
                    if let Err(error) = infos.publish(&stamped).await {
                        tracing::warn!(%error, "cannot publish the camera_info");
                    }
                });
            });
            if let Err(error) = published {
                tracing::error!(%error, "the camera stopped");
                std::process::exit(1)
            }
        });
    }
}
