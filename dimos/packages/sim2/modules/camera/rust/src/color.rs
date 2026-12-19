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

//! SimCamera's native twin: a camera on its mount sending what a real camera module sends, RGB images and their camera_info in its optical frame.

use dimos_module::lcm_msgs::sensor_msgs::{CameraInfo, Image};
use dimos_module::{native_config, rpc_methods, Frames, Input, Module, Output, RpcInbox};
use dimos_sim2::lcm_msgs::world_msgs::WorldObservations;
use tokio::runtime::Handle;

use crate::camera::{film, header, lens, locked, Camera, Shared};

#[native_config]
#[derive(Clone)]
pub struct Config {
    camera: Camera,
}

#[derive(Module)]
#[module(traits(dimos_module::tf::TF_MODULE, dimos_hardware_loader::HARDWARE_MODULE), teardown = stop)]
pub struct SimCamera {
    #[input(decode = WorldObservations::decode, handler = on_world)]
    world_observations: Input<WorldObservations>,
    #[output(encode = Image::encode)]
    color_image: Output<Image>,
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
impl SimCamera {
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

impl SimCamera {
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
        let camera = self.config.camera.clone();
        let Some(optical) = self.frames.get(&camera.optical_role).map(str::to_string) else {
            tracing::error!(
                role = camera.optical_role,
                "no tf role for the optical frame"
            );
            std::process::exit(1)
        };
        let (shared, handle) = (self.shared.clone(), Handle::current());
        let (images, infos) = (self.color_image.clone(), self.camera_info.clone());
        std::thread::spawn(move || {
            let info = lens(&camera, &optical);
            let step = camera.width * 3;
            let published = film(
                &camera,
                usdcam::Format::Rgb,
                &shared,
                &optical,
                &shapes,
                &usd,
                |rgb, stamp| {
                    let image = Image {
                        header: header(&optical, stamp),
                        height: camera.height as i32,
                        width: camera.width as i32,
                        encoding: "rgb8".into(),
                        is_bigendian: 0,
                        step: step as i32,
                        data: rgb,
                    };
                    let mut stamped = info.clone();
                    stamped.header = header(&optical, stamp);
                    handle.block_on(async {
                        if let Err(error) = images.publish(&image).await {
                            tracing::warn!(%error, "cannot publish the image");
                        }
                        if let Err(error) = infos.publish(&stamped).await {
                            tracing::warn!(%error, "cannot publish the camera_info");
                        }
                    });
                },
            );
            if let Err(error) = published {
                tracing::error!(%error, "the camera stopped");
                std::process::exit(1)
            }
        });
    }
}
