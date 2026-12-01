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

//! A V4L2 camera encoded to H.264 on the Orin's NVENC by jetson-h264 and published as foxglove `CompressedVideo`
//! (Annex-B access units, SPS/PPS before each IDR), stamped with the driver's capture time on the wall clock. With
//! `zero_copy` the camera DMAs into NvBufSurfaces the VIC converts straight for NVENC; otherwise each frame is copied
//! from mapped memory. Any failure closes both and reopens after `retry_s`, so a camera held by another process
//! logs once and waits.

use std::time::Duration;

use anyhow::{Context, Result};
use dimos_module::{native_config, Module, Output};
use jetson_h264::v4l2::{Capture, Image, Memory};
use jetson_h264::Encoder;
use lcm_msgs::builtin_interfaces::Time;
use lcm_msgs::foxglove_msgs::CompressedVideo;
use tracing::{info, warn};

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// /dev/videoN, or better a /dev/v4l/by-path link that survives the nodes being renumbered.
    device: String,
    #[validate(range(min = 160, max = 4096))]
    width: i64,
    #[validate(range(min = 64, max = 4096))]
    height: i64,
    /// A packed 4:2:2 V4L2 pixel format: UYVY, YUYV, YVYU or VYUY.
    #[validate(length(equal = 4))]
    fourcc: String,
    #[validate(range(min = 1, max = 240))]
    fps: i64,
    frame_id: String,
    #[validate(range(min = 100000))]
    bitrate_bps: i64,
    /// Seconds between IDRs: how long a viewer that joins mid-stream waits for its first picture.
    #[validate(range(exclusive_min = 0.0))]
    keyframe_interval_s: f64,
    /// Camera DMAs into NvBufSurfaces (no CPU copy); off maps the driver's buffers and copies each frame.
    zero_copy: bool,
    #[validate(range(min = 2, max = 32))]
    capture_buffers: i64,
    /// Seconds without a frame before the camera is treated as gone and reopened.
    #[validate(range(exclusive_min = 0.0))]
    frame_timeout_s: f64,
    /// Seconds between attempts to open a camera or encoder that is absent or busy.
    #[validate(range(min = 0.1, max = 60.0))]
    retry_s: f64,
    /// A frame stamp further than this from its dequeue time is on another clock and is re-dated at dequeue.
    #[validate(range(exclusive_min = 0.0))]
    max_stamp_offset_s: f64,
    /// Frames between stats log lines.
    #[validate(range(min = 1))]
    stats_every_frames: i64,
}

#[derive(Module)]
#[module(name = "r1pro_h264_camera", setup = start)]
pub struct R1ProH264Camera {
    #[output(encode = CompressedVideo::encode)]
    video: Output<CompressedVideo>,

    #[config]
    config: Config,
}

impl R1ProH264Camera {
    async fn start(&mut self) {
        let config = self.config.clone();
        let output = self.video.clone();
        let runtime = tokio::runtime::Handle::current();
        std::thread::Builder::new()
            .name(format!("h264:{}", config.device))
            .spawn(move || run(&config, &output, &runtime))
            .expect("spawn the capture thread");
    }
}

fn run(config: &Config, output: &Output<CompressedVideo>, runtime: &tokio::runtime::Handle) {
    let mut warned = false;
    loop {
        if let Err(error) = stream(config, output, runtime, &mut warned) {
            if !warned {
                warn!(device = %config.device, error = %format!("{error:#}"), "camera or encoder unavailable; retrying");
                warned = true;
            }
        }
        std::thread::sleep(Duration::from_secs_f64(config.retry_s));
    }
}

/// `clock`'s now, in seconds.
fn clock_s(clock: libc::clockid_t) -> f64 {
    let mut now = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: one timespec
    unsafe { libc::clock_gettime(clock, &mut now) };
    now.tv_sec as f64 + now.tv_nsec as f64 * 1e-9
}

/// A CLOCK_MONOTONIC capture time on the wall clock.
fn wall_time(monotonic: Duration) -> Time {
    let wall =
        clock_s(libc::CLOCK_REALTIME) - (clock_s(libc::CLOCK_MONOTONIC) - monotonic.as_secs_f64());
    Time {
        sec: wall.trunc() as i32,
        nanosec: (wall.fract() * 1e9) as i32,
    }
}

/// Opens the encoder and camera, then encodes and publishes until either fails.
fn stream(
    config: &Config,
    output: &Output<CompressedVideo>,
    runtime: &tokio::runtime::Handle,
    warned: &mut bool,
) -> Result<()> {
    let fourcc = u32::from_le_bytes(
        config
            .fourcc
            .as_bytes()
            .try_into()
            .context("fourcc is 4 characters")?,
    );
    let (width, height, fps) = (config.width as u32, config.height as u32, config.fps as u32);
    let mut encoder = Encoder::new(jetson_h264::Config {
        width,
        height,
        fps,
        bitrate_bps: config.bitrate_bps as u32,
        gop: ((config.fps as f64 * config.keyframe_interval_s).round() as u32).max(1),
        ..jetson_h264::Config::default()
    })?;
    let memory = if config.zero_copy {
        Memory::NvBufSurface
    } else {
        Memory::Mmap
    };
    let mut capture = Capture::open(
        &config.device,
        width,
        height,
        fourcc,
        fps,
        config.capture_buffers as u32,
        memory,
    )?;
    info!(device = %config.device, platform = encoder.platform().name, zero_copy = config.zero_copy, "streaming");
    *warned = false;
    let timeout = Duration::from_secs_f64(config.frame_timeout_s);
    let mut access_unit = Vec::new();
    let (mut frames, mut idrs, mut dropped, mut bytes) = (0u64, 0u64, 0u64, 0u64);
    // per stats window: the encode call, and capture -> published, in ms
    let (mut encode_ms, mut latency_ms) = (Vec::new(), Vec::new());
    let mut off_clock_warned = false;
    loop {
        let (encoded, stamped, dequeued) = capture.next(timeout, |frame| {
            let dequeued = Duration::from_secs_f64(clock_s(libc::CLOCK_MONOTONIC));
            let started = std::time::Instant::now();
            let encoded = match frame.image {
                Image::Dmabuf(fd) => encoder.encode_dmabuf(fd, &mut access_unit),
                Image::Bytes(data) => encoder.encode_packed_422(
                    data,
                    frame.stride,
                    frame.width,
                    frame.height,
                    frame.format,
                    &mut access_unit,
                ),
            };
            encode_ms.push(started.elapsed().as_secs_f64() * 1e3);
            (encoded, frame.timestamp, dequeued)
        })?;
        let encoded = encoded?;
        // The wrist UVC driver stamps CLOCK_MONOTONIC; the Tegra VI head nodes stamp a clock ~14.5 s off it (seen on
        // R36.3), which would date every frame in the future. A stamp over max_stamp_offset_s from now is taken as that:
        // the frame is dated when it was dequeued instead.
        let captured =
            if (dequeued.as_secs_f64() - stamped.as_secs_f64()).abs() > config.max_stamp_offset_s {
                if !off_clock_warned {
                    warn!(
                        device = %config.device,
                        offset_s = stamped.as_secs_f64() - dequeued.as_secs_f64(),
                        "frame timestamps are not on CLOCK_MONOTONIC; stamping frames when dequeued"
                    );
                    off_clock_warned = true;
                }
                dequeued
            } else {
                stamped
            };
        frames += 1;
        if access_unit.is_empty() {
            dropped += 1;
        } else {
            idrs += encoded.idr as u64;
            bytes += access_unit.len() as u64;
            let message = CompressedVideo {
                timestamp: wall_time(captured),
                frame_id: config.frame_id.clone(),
                data: access_unit.clone(),
                format: "h264".into(),
            };
            runtime.block_on(output.publish(&message)).ok();
            latency_ms.push((clock_s(libc::CLOCK_MONOTONIC) - captured.as_secs_f64()) * 1e3);
        }
        if frames % config.stats_every_frames as u64 == 0 {
            info!(
                frame_id = %config.frame_id,
                frames,
                idrs,
                dropped,
                kbit_per_frame = bytes as f64 * 8e-3 / (frames - dropped).max(1) as f64,
                encode_ms_p50 = percentile(&mut encode_ms, 0.5),
                encode_ms_p99 = percentile(&mut encode_ms, 0.99),
                encode_ms_max = percentile(&mut encode_ms, 1.0),
                capture_to_publish_ms_p50 = percentile(&mut latency_ms, 0.5),
                capture_to_publish_ms_max = percentile(&mut latency_ms, 1.0),
                "h264 stats",
            );
            encode_ms.clear();
            latency_ms.clear();
        }
    }
}

/// The `q` quantile (nearest rank) of `values`, which it sorts; 0 when empty.
fn percentile(values: &mut [f64], q: f64) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(f64::total_cmp);
    values[((values.len() - 1) as f64 * q).round() as usize]
}
