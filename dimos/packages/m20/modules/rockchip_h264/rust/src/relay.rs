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
//! Each camera captured straight off its V4L2 device as MJPEG and hardware-encoded to H.264, published as
//! `CompressedVideo` (`h264`) — the direct path that replaces the vendor's RTSP server (a `gst-launch` pipeline into
//! `mediamtx`). Encoding H.264 at the source means the Desktop gateway passes it through to every browser instead of
//! decoding the vendor's H.265 and re-encoding H.264, which freed the robot's big cores for navigation.
//!
//! Two ways to do the Rockchip hardware work (JPEG decode → H.264 encode), picked by `Encode::encoder`:
//! - `Encoder::Rust` (the default): in this process, through the `rockchip-h264` crate (the RK3588's JPEG decoder and VEPU580 driven
//!   straight through `/dev/mpp_service`), one blocking thread per camera capturing V4L2 MJPEG and producing one
//!   access unit per frame.
//! - `Encoder::Gstreamer` (opt-in fallback): a `gst-launch-1.0` pipeline per camera (`mppjpegdec` → `mpph264enc`) writing an Annex-B
//!   byte stream to its stdout, split back into access units here. The vendor plugin on AOS leaks a dmabuf fd per
//!   frame (~510k fds and 2.6 fps after a day), which is why the Rust path exists.
//!
//! Either way the SPS/PPS go in front of every keyframe so a subscriber that joins mid-stream starts at the next one,
//! and each access unit (one video slice) is published as one message, every frame.

use std::process::Stdio;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use anyhow::{bail, Context, Result};
use dimos_module::lcm_msgs::builtin_interfaces::Time;
use dimos_module::lcm_msgs::foxglove_msgs::CompressedVideo;
use dimos_module::lcm_msgs::sensor_msgs::CameraInfo;
use dimos_module::Output;
use tokio::io::AsyncReadExt;
use tokio::process::Command;
use tokio::sync::mpsc;
use tracing::{info, warn};

/// One camera: the V4L2 device it captures, its optical frame, and where its messages go.
pub struct Camera {
    pub name: String,
    /// the V4L2 device node, e.g. `/dev/video0`
    pub device: String,
    pub frame_id: String,
    pub video: Output<CompressedVideo>,
    pub info: Output<CameraInfo>,
    /// Its CameraInfo (the size is fixed by the pipeline caps), sent with each frame under that frame's stamp.
    pub camera_info: CameraInfo,
}

/// How the pipeline captures and encodes each camera.
#[derive(Clone)]
pub struct Encode {
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub bitrate_bps: u32,
    /// keyframe interval in frames (the pipeline's `gop`)
    pub gop: u32,
    /// seconds of frames waiting to be published before new ones are dropped
    pub queued_s: f64,
    /// a stats window under this share of `fps` is sick
    pub sick_fps_fraction: f64,
    /// sick windows in a row before the pipeline restarts
    pub sick_windows: u32,
    /// V4L2 capture buffers (rust encoder)
    pub capture_buffers: u32,
    /// encoder peak bitrate as a multiple of `bitrate_bps`
    pub peak_bitrate_ratio: f64,
    /// seconds of frames in a row failing to transcode before the stream reopens
    pub failed_frames_s: f64,
    /// bytes per read of the gstreamer pipeline's output
    pub read_chunk_bytes: usize,
    pub encoder: Encoder,
    /// Undistort each frame before encoding (rust encoder only): the raw camera at `width` x `height`, and how
    pub deskew: Option<(
        rockchip_h264::deskew::Intrinsics,
        rockchip_h264::deskew::Options,
    )>,
}

/// Which implementation of the hardware JPEG decode → H.264 encode a camera runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Encoder {
    /// in-process, the `rockchip-h264` crate
    Rust,
    /// a `gst-launch-1.0` child (the vendor's leaking mpp plugin)
    Gstreamer,
}

impl std::str::FromStr for Encoder {
    type Err = anyhow::Error;

    fn from_str(s: &str) -> Result<Self> {
        match s {
            "rust" => Ok(Self::Rust),
            "gstreamer" => Ok(Self::Gstreamer),
            other => bail!("unknown encoder {other:?} (rust or gstreamer)"),
        }
    }
}

/// Relay forever: start the pipeline, publish until it fails or stalls, wait `retry`, repeat; log rates every `stats`.
pub async fn relay(
    camera: Arc<Camera>,
    encode: Encode,
    retry: Duration,
    stall: Duration,
    stats: Duration,
) {
    loop {
        match stream(&camera, &encode, stall, stats).await {
            Ok(()) => warn!(camera = %camera.name, "camera pipeline ended"),
            Err(error) => {
                warn!(camera = %camera.name, error = format!("{error:#}"), fix = setup_fix(&format!("{error:#}")), "camera pipeline failed")
            }
        }
        tokio::time::sleep(retry).await;
    }
}

/// `gst-launch-1.0` args for one camera: V4L2 MJPEG, Rockchip hardware decode + H.264 encode, SPS/PPS before every keyframe, Annex-B to stdout.
fn pipeline_args(camera: &Camera, encode: &Encode) -> Vec<String> {
    let caps = format!(
        "image/jpeg,width={},height={},framerate={}/1",
        encode.width, encode.height, encode.fps
    );
    [
        "-q",
        "v4l2src",
        &format!("device={}", camera.device),
        "io-mode=4",
        "!",
        &caps,
        "!",
        "mppjpegdec",
        "!",
        "mpph264enc",
        "rc-mode=cbr",
        &format!("bps={}", encode.bitrate_bps),
        &format!(
            "bps-max={}",
            (f64::from(encode.bitrate_bps) * encode.peak_bitrate_ratio).round() as u64
        ),
        &format!("gop={}", encode.gop),
        "!",
        "h264parse",
        "config-interval=-1",
        "!",
        "video/x-h264,stream-format=byte-stream,alignment=au",
        "!",
        "fdsink",
        "fd=1",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect()
}

/// Access units held for a slow publish (reading never waits on it); past it, frames are dropped (see `stream`).
fn queued_frames(encode: &Encode) -> usize {
    ((f64::from(encode.fps) * encode.queued_s).ceil() as usize).max(1)
}

/// Whether a measured rate is too far under the rate the pipeline was told to capture at.
fn sick(measured_fps: f64, encode: &Encode) -> bool {
    measured_fps < f64::from(encode.fps) * encode.sick_fps_fraction
}

async fn stream(camera: &Camera, encode: &Encode, stall: Duration, stats: Duration) -> Result<()> {
    match encode.encoder {
        Encoder::Rust => stream_rust(camera, encode, stall, stats).await,
        Encoder::Gstreamer => stream_gstreamer(camera, encode, stall, stats).await,
    }
}

/// Consecutive failed transcodes before the stream is reopened: one bad JPEG is skipped, failed_frames_s of them means it is stuck.
fn failed_frames_limit(encode: &Encode) -> u32 {
    ((f64::from(encode.fps) * encode.failed_frames_s).ceil() as u32).max(1)
}

async fn stream_rust(
    camera: &Camera,
    encode: &Encode,
    stall: Duration,
    stats: Duration,
) -> Result<()> {
    let dropped = Arc::new(AtomicU32::new(0));
    let stop = Arc::new(AtomicBool::new(false));
    let (units, queued) = mpsc::channel::<Vec<u8>>(queued_frames(encode));
    // Capture + hardware loop blocks on polls, so it gets its own thread; it drops a frame rather than wait on publishing.
    let worker = tokio::task::spawn_blocking({
        let (device, name, encode) = (camera.device.clone(), camera.name.clone(), encode.clone());
        let (dropped, stop) = (Arc::clone(&dropped), Arc::clone(&stop));
        move || -> Result<()> {
            let config = rockchip_h264::Config {
                width: encode.width,
                height: encode.height,
                fps: encode.fps,
                bitrate_bps: encode.bitrate_bps,
                gop: encode.gop,
                ..rockchip_h264::Config::default()
            };
            let mut transcoder = rockchip_h264::Transcoder::new(config)
                .with_context(|| format!("opening the Rockchip hardware for {name}"))?;
            if let Some((camera, options)) = &encode.deskew {
                // the remap tables are built on the first frame (and on a size change), never per frame
                transcoder.set_deskew(Some(rockchip_h264::deskew::Deskew::new(
                    camera.clone(),
                    *options,
                )?));
            }
            let mut capture = rockchip_h264::v4l2::Capture::open(
                &device,
                encode.width,
                encode.height,
                encode.fps,
                encode.capture_buffers,
            )?;
            let mut failed = 0;
            while !stop.load(Ordering::Relaxed) && !units.is_closed() {
                let mut unit = Vec::new();
                let result = capture.next(stall, |jpeg| transcoder.transcode(jpeg, &mut unit))?;
                match result {
                    Ok(_) => {
                        failed = 0;
                        if units.try_send(unit).is_err() {
                            dropped.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                    Err(error) => {
                        failed += 1;
                        warn!(camera = %name, error = format!("{error:#}"), "camera frame dropped");
                        if failed >= failed_frames_limit(&encode) {
                            bail!("{failed} frames in a row failed to transcode: {error:#}");
                        }
                    }
                }
            }
            Ok(())
        }
    });
    info!(camera = %camera.name, device = %camera.device, "camera encoder started (in-process)");
    let published = publish(camera, encode, stats, queued, &dropped).await;
    // publishing ended: stop and join the worker so the camera and hardware sessions close before a retry reopens them
    stop.store(true, Ordering::Relaxed);
    let worked = worker.await.context("the encoder thread")?;
    published?;
    worked
}

async fn stream_gstreamer(
    camera: &Camera,
    encode: &Encode,
    stall: Duration,
    stats: Duration,
) -> Result<()> {
    let args = pipeline_args(camera, encode);
    let mut child = Command::new("gst-launch-1.0")
        .args(&args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .kill_on_drop(true)
        .spawn()
        .with_context(|| format!("spawning gst-launch-1.0 for {}", camera.name))?;
    let mut stdout = child.stdout.take().context("the pipeline has no stdout")?;
    info!(camera = %camera.name, device = %camera.device, "camera pipeline started");

    // Separate read task so a slow publish never stops draining the pipe: a full pipe wedges the Rockchip encoder for good (seen: ~5 fps, no keyframes, for hours), a dropped frame costs one GOP.
    let dropped = Arc::new(AtomicU32::new(0));
    let (units, queued) = mpsc::channel::<Vec<u8>>(queued_frames(encode));
    let read_chunk_bytes = encode.read_chunk_bytes;
    let reader = tokio::spawn({
        let dropped = Arc::clone(&dropped);
        async move {
            let mut splitter = AccessUnits::default();
            let mut buffer = vec![0u8; read_chunk_bytes];
            loop {
                let read = match tokio::time::timeout(stall, stdout.read(&mut buffer)).await {
                    Err(_) => bail!("no frame for {stall:?}"),
                    Ok(result) => result.context("reading the pipeline's output")?,
                };
                if read == 0 {
                    // the pipeline closed its stdout: it exited
                    return Ok(());
                }
                let chunk = buffer
                    .get(..read)
                    .context("the pipeline read past its buffer")?;
                for unit in splitter.push(chunk) {
                    if units.try_send(unit).is_err() {
                        dropped.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
        }
    });
    publish(camera, encode, stats, queued, &dropped).await?;
    // the reader owns the only sender, so the channel closing means it has finished: its result is the stream's
    reader.await.context("the pipeline reader")?
}

/// Publishes access units until the sender finishes, logging rates every `stats`; fails on a publish error or a sick stream.
async fn publish(
    camera: &Camera,
    encode: &Encode,
    stats: Duration,
    mut queued: mpsc::Receiver<Vec<u8>>,
    dropped: &AtomicU32,
) -> Result<()> {
    let (mut frames, mut keyframes, mut bytes, mut window) = (0u32, 0u32, 0usize, Instant::now());
    let mut sick_windows = 0u32;
    while let Some(unit) = queued.recv().await {
        let keyframe = has_keyframe(&unit);
        frames += 1;
        keyframes += keyframe as u32;
        bytes += unit.len();
        let ts = wall_s();
        let (sec, nanosec) = (ts.trunc() as i32, (ts.fract() * 1e9) as i32);
        let message = CompressedVideo {
            timestamp: Time { sec, nanosec },
            frame_id: camera.frame_id.clone(),
            data: unit,
            format: "h264".into(),
        };
        camera.video.publish(&message).await?;
        let mut info = camera.camera_info.clone();
        (info.header.stamp.sec, info.header.stamp.nsec) = (sec, nanosec);
        camera.info.publish(&info).await?;
        if window.elapsed() >= stats {
            let seconds = window.elapsed().as_secs_f64();
            let fps = f64::from(frames) / seconds;
            info!(
                camera = %camera.name,
                fps,
                keyframes_per_s = f64::from(keyframes) / seconds,
                mbit_per_s = bytes as f64 * 8e-6 / seconds,
                dropped = dropped.swap(0, Ordering::Relaxed),
                "camera stats",
            );
            // a stuck encoder dribbles frames past the stall timeout, so a low rate restarts it too
            sick_windows = if sick(fps, encode) {
                sick_windows + 1
            } else {
                0
            };
            if sick_windows >= encode.sick_windows {
                bail!(
                    "{fps:.1} fps of the {} asked for, {sick_windows} windows running",
                    encode.fps
                );
            }
            (frames, keyframes, bytes, window) = (0, 0, 0, Instant::now());
        }
    }
    Ok(())
}

/// H.264 Annex-B start code (ITU-T H.264 B.1).
const START_CODE: [u8; 3] = [0, 0, 1];
/// nal_unit_type is the low five bits of a NAL unit's first byte (H.264 7.3.1).
const NAL_TYPE_MASK: u8 = 0x1f;
/// nal_unit_type of an IDR slice (H.264 table 7-1).
const NAL_IDR_SLICE: u8 = 5;
/// nal_unit_types 1..=5 are coded slices (H.264 table 7-1).
const NAL_SLICES: std::ops::RangeInclusive<u8> = 1..=NAL_IDR_SLICE;

/// Whether an Annex-B access unit holds an IDR slice: a decoder can start here.
fn has_keyframe(access_unit: &[u8]) -> bool {
    nal_types(access_unit)
        .into_iter()
        .any(|kind| kind == NAL_IDR_SLICE)
}

/// The NAL unit types in an Annex-B buffer, in order.
fn nal_types(data: &[u8]) -> Vec<u8> {
    start_codes(data)
        .into_iter()
        .filter_map(|at| data.get(at).map(|first| first & NAL_TYPE_MASK))
        .collect()
}

/// Splits Annex-B into access units: a slice ends one, so the SPS/PPS/SEI before a keyframe ship with it (one slice per frame here).
#[derive(Default)]
struct AccessUnits {
    /// bytes not yet split into whole NAL units (ends mid-unit, since the next start code marks the end of this one)
    buffer: Vec<u8>,
    /// the NAL units of the access unit being built, each with its leading start code, not yet a video slice
    pending: Vec<u8>,
}

impl AccessUnits {
    /// Appends `chunk` and returns every access unit now complete.
    fn push(&mut self, chunk: &[u8]) -> Vec<Vec<u8>> {
        self.buffer.extend_from_slice(chunk);
        let mut units = Vec::new();
        // start-code offsets (the byte after each `00 00 01`); a NAL unit runs from one to the next
        let starts: Vec<usize> = start_codes(&self.buffer);
        // keep the last (possibly incomplete) NAL in the buffer; process the ones before it
        if starts.len() < 2 {
            return units;
        }
        let Some(&last) = starts.last() else {
            return units;
        };
        for (&start, &next) in starts.iter().zip(starts.iter().skip(1)) {
            // the NAL unit with its own start code, minus the next code's leading zeros (start codes end 3+ bytes in)
            let Some(nal) = self
                .buffer
                .get(start - START_CODE.len()..next - START_CODE.len())
            else {
                continue;
            };
            let kind = self.buffer.get(start).map(|first| first & NAL_TYPE_MASK);
            self.pending.extend_from_slice(nal);
            // a coded slice is the last unit of its access unit
            if kind.is_some_and(|kind| NAL_SLICES.contains(&kind)) {
                units.push(std::mem::take(&mut self.pending));
            }
        }
        // drop everything consumed; keep the final, still-open NAL unit (from its start code's leading zeros)
        let consumed = (last - START_CODE.len()).min(self.buffer.len());
        self.buffer.drain(..consumed);
        units
    }
}

/// The offset just after each Annex-B start code (`00 00 01`, three or four bytes) in `data`.
fn start_codes(data: &[u8]) -> Vec<usize> {
    let mut offsets = Vec::new();
    let mut at = 0;
    while let Some(found) = data
        .get(at..)
        .and_then(|rest| rest.windows(START_CODE.len()).position(|w| w == START_CODE))
    {
        at += found + START_CODE.len();
        offsets.push(at);
    }
    offsets
}

/// The wall clock in seconds.
pub fn wall_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// What to run when the cameras or the hardware encoder (/dev/mpp_service) are refused for want of a permission; "" otherwise.
fn setup_fix(error: &str) -> &'static str {
    if error.contains("Permission denied") || error.contains("Operation not permitted") {
        "on AOS run `m20tool setup-step aos/rockchip-media` and `m20tool setup-step aos/dimos-host-realtime` (video group), then restart dimos-host"
    } else {
        ""
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 30 fps, sick under a quarter of it.
    fn encode() -> Encode {
        Encode {
            width: 1280,
            height: 720,
            fps: 30,
            bitrate_bps: 4_000_000,
            gop: 30,
            encoder: Encoder::Rust,
            deskew: None,
            queued_s: 0.0,
            sick_fps_fraction: 0.25,
            sick_windows: 2,
            capture_buffers: 4,
            peak_bitrate_ratio: 1.25,
            failed_frames_s: 1.0,
            read_chunk_bytes: 65536,
        }
    }

    #[test]
    fn a_stream_at_its_asked_for_rate_is_well() {
        assert!(!sick(29.4, &encode()));
        assert!(!sick(30.0, &encode()));
    }

    #[test]
    fn low_light_halving_is_not_sick() {
        // a UVC camera drops to 15 fps of 30 on its own in low light: real, and no reason to restart
        assert!(!sick(15.0, &encode()));
        assert!(!sick(14.0, &encode()));
    }

    #[test]
    fn encoder_names() {
        assert_eq!("rust".parse::<Encoder>().unwrap(), Encoder::Rust);
        assert_eq!("gstreamer".parse::<Encoder>().unwrap(), Encoder::Gstreamer);
        assert!("gst".parse::<Encoder>().is_err());
    }

    #[test]
    fn access_units_end_at_each_slice_and_keep_the_open_unit() {
        let mut splitter = AccessUnits::default();
        // AUD, SPS, IDR slice, then a P slice whose end hasn't arrived
        let stream = [
            0, 0, 0, 1, 9, 0xf0, 0, 0, 0, 1, 0x67, 1, 2, 0, 0, 1, 0x65, 3, 0, 0, 0, 1, 0x41, 4,
        ];
        let units = splitter.push(&stream);
        assert_eq!(
            units,
            vec![vec![
                0, 0, 1, 9, 0xf0, 0, 0, 0, 1, 0x67, 1, 2, 0, 0, 1, 0x65, 3, 0
            ]]
        );
        assert_eq!(splitter.buffer, vec![0, 0, 1, 0x41, 4]);
        assert!(splitter.push(&[]).is_empty());
    }

    #[test]
    fn the_stuck_encoder_is_sick() {
        // what the Rockchip encoder actually did once fdsink blocked: ~5 fps of the 30 asked for
        assert!(sick(4.7, &encode()));
        assert!(sick(0.0, &encode()));
    }
}
