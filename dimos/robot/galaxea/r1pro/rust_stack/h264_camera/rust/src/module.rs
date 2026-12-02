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

//! A V4L2 camera encoded to H.264 on the Orin's NVENC (jetson-h264), published as `CompressedVideo`.

use std::time::Duration;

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
    /// Seconds between attempts to open a camera that is present but busy (a missing one is waited for).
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
                warn!(device = %config.device, %error, "camera or encoder unavailable; retrying");
                warned = true;
            }
        }
        let device = std::path::Path::new(&config.device);
        let retry = Duration::from_secs_f64(config.retry_s);
        if device.exists() {
            // Present but failed, e.g. busy: woken when a program closes it, retry_s at the latest.
            wait_inotify(device, IN_CLOSE, retry);
        } else {
            wait_for_path(device, retry);
        }
    }
}

#[cfg(target_os = "linux")]
const IN_CLOSE: u32 = libc::IN_CLOSE_WRITE | libc::IN_CLOSE_NOWRITE;
#[cfg(not(target_os = "linux"))]
const IN_CLOSE: u32 = 0;

/// Blocks until `path` exists: woken by each creation in the nearest existing directory above it.
fn wait_for_path(path: &std::path::Path, retry: Duration) {
    while !path.exists() {
        let Some(dir) = path.ancestors().skip(1).find(|dir| dir.is_dir()) else {
            return;
        };
        #[cfg(target_os = "linux")]
        let created = libc::IN_CREATE | libc::IN_MOVED_TO;
        #[cfg(not(target_os = "linux"))]
        let created = 0;
        // Watched before re-checking, so a creation in between isn't missed.
        if !wait_inotify(dir, created, retry) {
            return;
        }
    }
}

/// Waits for one inotify `mask` event on `path`, at most `timeout`; false if it can't watch (the caller then stops).
#[cfg(target_os = "linux")]
fn wait_inotify(path: &std::path::Path, mask: u32, timeout: Duration) -> bool {
    use std::os::unix::ffi::OsStrExt;
    let Ok(path_c) = std::ffi::CString::new(path.as_os_str().as_bytes()) else {
        return false;
    };
    // SAFETY: a fresh inotify fd, watched, polled and read here only, then closed.
    unsafe {
        let fd = libc::inotify_init1(libc::IN_CLOEXEC | libc::IN_NONBLOCK);
        if fd < 0 {
            return false;
        }
        let watched = libc::inotify_add_watch(fd, path_c.as_ptr(), mask) >= 0;
        if watched {
            let mut poll = libc::pollfd {
                fd,
                events: libc::POLLIN,
                revents: 0,
            };
            libc::poll(
                &mut poll,
                1,
                timeout.as_millis().min(i32::MAX as u128) as i32,
            );
            let mut events = [0u8; 4096];
            libc::read(fd, events.as_mut_ptr().cast(), events.len());
        }
        libc::close(fd);
        watched
    }
}

/// No inotify off Linux (the crate only builds there for checks): sleep `timeout` instead.
#[cfg(not(target_os = "linux"))]
fn wait_inotify(_path: &std::path::Path, _mask: u32, timeout: Duration) -> bool {
    std::thread::sleep(timeout);
    true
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

/// An error with its causes (`{:#}` prints jetson-h264's whole chain).
fn text(error: impl std::fmt::Display) -> String {
    format!("{error:#}")
}

/// Opens the encoder and camera, then encodes and publishes until either fails.
fn stream(
    config: &Config,
    output: &Output<CompressedVideo>,
    runtime: &tokio::runtime::Handle,
    warned: &mut bool,
) -> Result<(), String> {
    let fourcc = u32::from_le_bytes(
        config
            .fourcc
            .as_bytes()
            .try_into()
            .map_err(|_| "fourcc is 4 characters".to_string())?,
    );
    let (width, height, fps) = (config.width as u32, config.height as u32, config.fps as u32);
    let mut encoder = Encoder::new(jetson_h264::Config {
        width,
        height,
        fps,
        bitrate_bps: config.bitrate_bps as u32,
        gop: ((config.fps as f64 * config.keyframe_interval_s).round() as u32).max(1),
        ..jetson_h264::Config::default()
    })
    .map_err(text)?;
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
    )
    .map_err(text)?;
    info!(device = %config.device, platform = encoder.platform().name, zero_copy = config.zero_copy, "streaming");
    *warned = false;
    let timeout = Duration::from_secs_f64(config.frame_timeout_s);
    let mut access_unit = Vec::new();
    let (mut frames, mut idrs, mut dropped, mut bytes) = (0u64, 0u64, 0u64, 0u64);
    // per stats window: the encode call, and capture -> published, in ms
    let (mut encode_ms, mut latency_ms) = (Vec::new(), Vec::new());
    let mut off_clock_warned = false;
    let mut publish_warned = false;
    loop {
        let (encoded, stamped, dequeued) = capture
            .next(timeout, |frame| {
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
            })
            .map_err(text)?;
        let encoded = encoded.map_err(text)?;
        // Head cams stamp a clock ~14.5 s off CLOCK_MONOTONIC, so a far-off stamp is replaced by the dequeue time.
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
            if let Err(error) = runtime.block_on(output.publish(&message)) {
                if !publish_warned {
                    warn!(device = %config.device, %error, "publish failed (reported once)");
                    publish_warned = true;
                }
            }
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
