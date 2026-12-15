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

use crate::lcm_msgs::foxglove_msgs::CompressedVideo;
use dimos_module::{native_config, Module, Output};
use tracing::{error, warn};
#[cfg(target_os = "linux")]
use {
    crate::lcm_msgs::builtin_interfaces::Time,
    jetson_h264::v4l2::{Capture, Image, Memory},
    jetson_h264::Encoder,
    std::time::Duration,
    tracing::info,
};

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
#[module(setup = start)]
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

#[cfg(target_os = "linux")]
fn run(config: &Config, output: &Output<CompressedVideo>, runtime: &tokio::runtime::Handle) {
    let device = std::path::Path::new(&config.device);
    let mut warned = false;
    loop {
        // Armed before the open, so a close by a program holding the camera after our failed try still wakes us.
        let closed = device
            .exists()
            .then(|| Watch::new(device, libc::IN_CLOSE_WRITE | libc::IN_CLOSE_NOWRITE));
        let failure = stream(config, output, runtime, &mut warned);
        // Nothing signals an encoder's recovery, so stop and let the native-module host report the exit.
        if let Failure::Encoder(message) = &failure {
            error!(device = %config.device, error = %message, "encoder failed; stopping");
            std::process::exit(1);
        }
        if !warned {
            warn!(device = %config.device, error = %failure.message(), "camera unavailable; waiting");
            warned = true;
        }
        match closed.flatten() {
            _ if !device.exists() => wait_for_path(device),
            // Drop our own failed open's closes; retry_s bounds the wait in case the holder's close was dropped too.
            Some(closed) => {
                closed.drain();
                closed.wait(Some(Duration::from_secs_f64(config.retry_s)));
            }
            None => std::thread::sleep(Duration::from_secs_f64(config.retry_s)),
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn run(config: &Config, _output: &Output<CompressedVideo>, _runtime: &tokio::runtime::Handle) {
    warn!(device = %config.device, "V4L2 capture and NVENC need Linux; not streaming");
}

/// Why streaming stopped: the encoder, or the camera (absent, busy, or stopped delivering frames).
#[cfg(target_os = "linux")]
enum Failure {
    Encoder(String),
    Camera(String),
}

#[cfg(target_os = "linux")]
impl Failure {
    fn message(&self) -> &str {
        match self {
            Failure::Encoder(message) | Failure::Camera(message) => message,
        }
    }
}

/// Blocks until `path` exists: woken by each creation in the nearest existing directory above it.
#[cfg(target_os = "linux")]
fn wait_for_path(path: &std::path::Path) {
    while !path.exists() {
        let Some(dir) = path.ancestors().skip(1).find(|dir| dir.is_dir()) else {
            return;
        };
        // Watched before re-checking, so a creation in between isn't missed.
        let Some(created) = Watch::new(dir, libc::IN_CREATE | libc::IN_MOVED_TO) else {
            return;
        };
        if !path.exists() {
            created.wait(None);
        }
    }
}

/// One inotify watch on a path, removed on drop.
#[cfg(target_os = "linux")]
struct Watch(libc::c_int);

#[cfg(target_os = "linux")]
impl Watch {
    fn new(path: &std::path::Path, mask: u32) -> Option<Watch> {
        use std::os::unix::ffi::OsStrExt;
        let path = std::ffi::CString::new(path.as_os_str().as_bytes()).ok()?;
        // SAFETY: a fresh fd, owned by the Watch from here on.
        let watch = Watch(unsafe { libc::inotify_init1(libc::IN_CLOEXEC | libc::IN_NONBLOCK) });
        // SAFETY: a valid fd and a NUL-terminated path.
        (watch.0 >= 0 && unsafe { libc::inotify_add_watch(watch.0, path.as_ptr(), mask) } >= 0)
            .then_some(watch)
    }

    /// Until an event arrives (true), or `timeout` passes (false); the event stays queued.
    fn wait(&self, timeout: Option<Duration>) -> bool {
        let mut poll = libc::pollfd {
            fd: self.0,
            events: libc::POLLIN,
            revents: 0,
        };
        let millis = timeout.map_or(-1, |timeout| {
            timeout.as_millis().min(i32::MAX as u128) as i32
        });
        // SAFETY: one pollfd on our own fd.
        unsafe { libc::poll(&mut poll, 1, millis) > 0 }
    }

    /// Drops every queued event.
    fn drain(&self) {
        let mut events = [0u8; 4096];
        // SAFETY: our own non-blocking fd into our own buffer; stops at EAGAIN.
        while unsafe { libc::read(self.0, events.as_mut_ptr().cast(), events.len()) } > 0 {}
    }
}

#[cfg(target_os = "linux")]
impl Drop for Watch {
    fn drop(&mut self) {
        // SAFETY: our own fd, closed once.
        unsafe { libc::close(self.0) };
    }
}

/// `clock`'s now, in seconds.
#[cfg(target_os = "linux")]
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
#[cfg(target_os = "linux")]
fn wall_time(monotonic: Duration) -> Time {
    let wall =
        clock_s(libc::CLOCK_REALTIME) - (clock_s(libc::CLOCK_MONOTONIC) - monotonic.as_secs_f64());
    Time {
        sec: wall.trunc() as i32,
        nanosec: (wall.fract() * 1e9) as i32,
    }
}

/// An error with its causes (`{:#}` prints jetson-h264's whole chain).
#[cfg(target_os = "linux")]
fn text(error: impl std::fmt::Display) -> String {
    format!("{error:#}")
}

/// Opens the encoder and camera, then encodes and publishes until either fails.
#[cfg(target_os = "linux")]
fn stream(
    config: &Config,
    output: &Output<CompressedVideo>,
    runtime: &tokio::runtime::Handle,
    warned: &mut bool,
) -> Failure {
    // The value, or return the error as `kind`.
    macro_rules! or_fail {
        ($result:expr, $kind:path) => {
            match $result {
                Ok(value) => value,
                Err(error) => return $kind(text(error)),
            }
        };
    }
    let fourcc = u32::from_le_bytes(or_fail!(
        <[u8; 4]>::try_from(config.fourcc.as_bytes()).map_err(|_| "fourcc is 4 characters"),
        Failure::Camera
    ));
    let (width, height, fps) = (config.width as u32, config.height as u32, config.fps as u32);
    let mut encoder = or_fail!(
        Encoder::new(jetson_h264::Config {
            width,
            height,
            fps,
            bitrate_bps: config.bitrate_bps as u32,
            gop: ((config.fps as f64 * config.keyframe_interval_s).round() as u32).max(1),
            ..jetson_h264::Config::default()
        }),
        Failure::Encoder
    );
    let memory = if config.zero_copy {
        Memory::NvBufSurface
    } else {
        Memory::Mmap
    };
    let mut capture = or_fail!(
        Capture::open(
            &config.device,
            width,
            height,
            fourcc,
            fps,
            config.capture_buffers as u32,
            memory,
        ),
        Failure::Camera
    );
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
        let (encoded, stamped, dequeued) = or_fail!(
            capture.next(timeout, |frame| {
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
            }),
            Failure::Camera
        );
        let encoded = or_fail!(encoded, Failure::Encoder);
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
#[cfg(target_os = "linux")]
fn percentile(values: &mut [f64], q: f64) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(f64::total_cmp);
    values[((values.len() - 1) as f64 * q).round() as usize]
}

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;

    #[test]
    fn a_busy_wait_skips_our_own_closes_and_wakes_on_the_holders() {
        let path = std::env::temp_dir().join(format!("r1pro_h264_watch_{}", std::process::id()));
        std::fs::write(&path, b"").unwrap();
        let closed = Watch::new(&path, libc::IN_CLOSE_WRITE | libc::IN_CLOSE_NOWRITE).unwrap();
        // our own failed try: opened and closed twice
        drop(std::fs::File::open(&path).unwrap());
        drop(std::fs::File::open(&path).unwrap());
        assert!(closed.wait(Some(Duration::ZERO)));
        closed.drain();
        assert!(
            !closed.wait(Some(Duration::ZERO)),
            "our own closes still queued"
        );
        // the holder lets go
        let holder = std::fs::File::open(&path).unwrap();
        std::thread::spawn(move || drop(holder)).join().unwrap();
        assert!(closed.wait(None));
        std::fs::remove_file(&path).unwrap();
    }
}
