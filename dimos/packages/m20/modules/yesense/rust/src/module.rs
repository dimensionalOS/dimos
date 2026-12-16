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
//! A Yesense IMU read straight off its serial port as `sensor_msgs/Imu`,
//! every frame, stamped with its USD's imu_link.

use std::time::{Duration, SystemTime, UNIX_EPOCH};

use dimos_module::lcm_msgs::geometry_msgs::Vector3;
use dimos_module::lcm_msgs::sensor_msgs::Imu;
use dimos_module::{native_config, Frames, Module, Output};
use tokio::runtime::Handle;
use tracing::{info, warn};
use yesense_imu::{DecoderConfig, Imu as YesenseDevice};

use crate::mount::{imu_message, mount_rotation, vendor_rpy_deg};

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// Serial device and rate the Yesense streams on.
    device: String,
    #[validate(range(min = 1, max = 4_294_967_295_i64))]
    baud: i64,
    /// The sensor's roll, pitch, yaw in the frame it mounts on, which body_axes rotates the samples by.
    mount_rpy_rad: [f64; 3],
    /// Rotate samples into the mount's axes (as the vendor driver does), so imu_link must sit unturned on its mount.
    body_axes: bool,
    /// Bytes asked for per read.
    #[validate(range(min = 1))]
    read_chunk_bytes: i64,
    /// Read with this syscall number instead of read(2), for a kernel that only delivers the UART that way (0 = read(2)).
    #[validate(range(min = 0))]
    read_syscall: i64,
    /// Read one frame of this many bytes at a time (sync 'Y' 'S', then the rest) as the M20's yesense_node; 0 = chunks.
    #[validate(range(min = 0))]
    frame_sync_bytes: i64,
    /// Bytes the decoder holds waiting for a frame before dropping the oldest.
    #[validate(range(min = 7))]
    max_buffered_bytes: i64,
    /// Seconds between attempts to (re)open the device.
    #[validate(range(min = 0.1, max = 60.0))]
    retry_s: f64,
}

#[derive(Module)]
#[module(traits(dimos_module::tf::TF_MODULE, dimos_hardware_loader::HARDWARE_MODULE), setup = start)]
pub struct YesenseImu {
    #[output(encode = Imu::encode)]
    imu: Output<Imu>,
    /// rt/IMU_DATA's roll, pitch, yaw (deg) as the vendor yesense_node writes them for rl_deploy
    #[output(encode = Vector3::encode)]
    imu_rpy: Output<Vector3>,
    // Its USD's frame ids by role: imu_link.
    #[frames]
    frames: Frames,

    #[config]
    config: Config,
}

impl YesenseImu {
    async fn start(&mut self) {
        let config = self.config.clone();
        let output = self.imu.clone();
        let rpy = self.imu_rpy.clone();
        let handle = Handle::current();
        let frame_id = frame(&self.frames, "imu_link");
        std::thread::spawn(move || read_forever(config, frame_id, output, rpy, handle));
    }
}

/// The frame id of `role`, which the Python module always declares; exits if it did not.
fn frame(frames: &Frames, role: &str) -> String {
    let Some(id) = frames.get(role) else {
        tracing::error!("no tf role {role:?}");
        std::process::exit(1)
    };
    id.to_string()
}

fn wall_s(time: SystemTime) -> f64 {
    time.duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64()
}

/// Open the device, publish every frame stamped with its host receive time, reopen after an error.
fn read_forever(
    config: Config,
    frame_id: String,
    output: Output<Imu>,
    rpy: Output<Vector3>,
    handle: Handle,
) {
    let mount = mount_rotation(config.mount_rpy_rad);
    // the validator bounds these; a value that still does not fit falls back to the smallest legal one
    let serial = yesense_imu::Config {
        path: config.device.clone(),
        baud: u32::try_from(config.baud).unwrap_or(1),
        read_chunk_bytes: usize::try_from(config.read_chunk_bytes).unwrap_or(1),
        read_syscall: (config.read_syscall > 0).then_some(config.read_syscall),
        frame_sync: usize::try_from(config.frame_sync_bytes)
            .ok()
            .filter(|&n| n > 0),
        decoder: DecoderConfig {
            max_buffered_bytes: usize::try_from(config.max_buffered_bytes).unwrap_or(0),
        },
    };
    loop {
        match YesenseDevice::open(&serial) {
            Ok(mut imu) => {
                info!(device = %config.device, baud = config.baud, "reading the IMU");
                let error = loop {
                    match imu.next_sample() {
                        Ok(sample) => {
                            let msg = imu_message(
                                &sample.frame,
                                &mount,
                                config.body_axes,
                                &frame_id,
                                wall_s(sample.host_time),
                            );
                            if let Err(error) = handle.block_on(output.publish(&msg)) {
                                warn!(%error, "cannot publish the IMU sample");
                            }
                            if let Some([x, y, z]) = vendor_rpy_deg(&sample.frame) {
                                let v = Vector3 {
                                    x: x as f64,
                                    y: y as f64,
                                    z: z as f64,
                                };
                                if let Err(error) = handle.block_on(rpy.publish(&v)) {
                                    warn!(%error, "cannot publish the IMU angles");
                                }
                            }
                        }
                        Err(error) => break error,
                    }
                };
                warn!(%error, stats = ?imu.stats(), "IMU read failed, reopening");
            }
            Err(error) if error.kind() == std::io::ErrorKind::PermissionDenied => warn!(
                %error,
                device = %config.device,
                fix = "on AOS run `m20tool setup-step aos/dimos-host-realtime` (dialout group), then restart dimos-host",
                "cannot open the IMU"
            ),
            Err(error) => warn!(%error, device = %config.device, "cannot open the IMU"),
        }
        // retry backoff, not load-bearing: the UART node is fixed, so there is no appearance to watch for
        std::thread::sleep(Duration::from_secs_f64(config.retry_s));
    }
}
