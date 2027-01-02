// Copyright 2026-2027 Dimensional Inc.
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

//! The native camera's first H.264 frame of a static pushers.usda world vs the retired Python renderer's frame (PSNR).

use std::path::PathBuf;

use dimos_module::lcm_msgs::world_msgs::WorldState;
use dimos_sim2_camera::encoder::{Frame, H264Settings, H264Stream};
use dimos_sim2_camera::pose::Mount;
use dimos_sim2_camera::render::{self, CameraSetup};
use ffmpeg_next::codec::{self, Id};
use ffmpeg_next::format::Pixel;
use ffmpeg_next::software::scaling;
use ffmpeg_next::{decoder, frame, Packet};
use serde::Deserialize;
use usdcam::{DistortionModel, Lens, Pinhole};

#[derive(Deserialize)]
struct Case {
    frame_id: String,
    width: u32,
    height: u32,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    bodies: Vec<String>,
    hidden: Vec<usize>,
    mount_body: i64,
    mount_offset: Vec<f64>,
}

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures")
        .join(name)
}

/// Every `width` x `height` RGB24 frame decoded from `packets`, in order: the parity test's check of what a viewer sees.
fn decode_to_rgb(packets: &[Vec<u8>], width: u32, height: u32) -> Result<Vec<Vec<u8>>, String> {
    let codec = decoder::find(Id::H264).ok_or("no H.264 decoder in this FFmpeg build")?;
    let context = codec::Context::new_with_codec(codec);
    let mut video = context.decoder().video().map_err(|e| e.to_string())?;
    let mut scaler: Option<scaling::Context> = None;
    let mut frames = Vec::new();
    let mut decoded = frame::Video::empty();
    let mut drain = |video: &mut decoder::Video, frames: &mut Vec<Vec<u8>>| -> Result<(), String> {
        while video.receive_frame(&mut decoded).is_ok() {
            if scaler.is_none() {
                scaler = Some(
                    scaling::Context::get(
                        decoded.format(),
                        decoded.width(),
                        decoded.height(),
                        Pixel::RGB24,
                        width,
                        height,
                        scaling::Flags::BILINEAR,
                    )
                    .map_err(|e| e.to_string())?,
                );
            }
            let mut rgb = frame::Video::new(Pixel::RGB24, width, height);
            scaler
                .as_mut()
                .expect("set just above")
                .run(&decoded, &mut rgb)
                .map_err(|e| e.to_string())?;
            let stride = rgb.stride(0);
            let row_bytes = width as usize * 3;
            let mut packed = Vec::with_capacity(row_bytes * height as usize);
            for row in rgb.data(0).chunks(stride).take(height as usize) {
                packed.extend_from_slice(&row[..row_bytes]);
            }
            frames.push(packed);
        }
        Ok(())
    };
    for data in packets {
        video
            .send_packet(&Packet::copy(data))
            .map_err(|e| e.to_string())?;
        drain(&mut video, &mut frames)?;
    }
    video.send_eof().map_err(|e| e.to_string())?;
    drain(&mut video, &mut frames)?;
    Ok(frames)
}

fn mean_abs_diff(a: &[u8], b: &[u8]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(&x, &y)| (x as f64 - y as f64).abs())
        .sum::<f64>()
        / a.len() as f64
}

fn psnr(a: &[u8], b: &[u8]) -> f64 {
    let mse = a
        .iter()
        .zip(b)
        .map(|(&x, &y)| (x as f64 - y as f64).powi(2))
        .sum::<f64>()
        / a.len() as f64;
    if mse == 0.0 {
        f64::INFINITY
    } else {
        10.0 * (255.0f64.powi(2) / mse).log10()
    }
}

#[test]
fn the_native_frame_matches_the_python_renderers_frame_for_a_static_world_state() {
    let case: Case =
        serde_json::from_str(&std::fs::read_to_string(fixture("parity_case.json")).unwrap())
            .unwrap();
    let state = WorldState::decode(&std::fs::read(fixture("parity_state.lcm")).unwrap()).unwrap();
    let python = std::fs::read(fixture("parity_python_frame.rgb")).unwrap();
    assert_eq!(
        python.len(),
        case.width as usize * case.height as usize * 3,
        "the fixture's own frame size"
    );

    let setup = CameraSetup {
        usd: fixture("parity_scene.usda").to_str().unwrap().to_string(),
        bodies: case.bodies.clone(),
        hidden: case.hidden.clone(),
        cache_max_gb: 0.0,
    };
    let lens = Lens {
        pinhole: Pinhole {
            width: case.width,
            height: case.height,
            fx: case.fx,
            fy: case.fy,
            cx: case.cx,
            cy: case.cy,
        },
        distortion: vec![0.0; 5],
        model: DistortionModel::Standard,
    };
    let mut renderer =
        render::load(&setup, &lens, usdcam::render::Format::Rgb).expect("the staged scene loads");
    let mount = Mount {
        body: (case.mount_body >= 0).then_some(case.mount_body as usize),
        offset: std::array::from_fn(|row| {
            std::array::from_fn(|col| case.mount_offset[row * 4 + col])
        }),
    };
    let poses = render::body_poses(&state, &case.bodies).expect("the fixture names every body");
    let mut native = Vec::new();
    assert!(
        render::render_rgb(&mut renderer, &mount, &poses, &mut native).unwrap(),
        "the fixture's mount names a body the fixture's poses have"
    );
    assert_eq!(native.len(), python.len(), "raw frame size");

    // libx264 (not NVENC/VideoToolbox, unavailable in CI) so the test is the same on every machine.
    ffmpeg_next::init().unwrap();
    let mut stream = H264Stream::new(
        H264Settings {
            encoder: "libx264".into(),
            bitrate_bps: 0,
            peak_bitrate_ratio: 1.25,
            gop: 0,
            threads: 0,
            preset: "veryfast".into(),
            nvenc_preset: "p1".into(),
            low_latency: true,
        },
        30.0,
    );
    let frame = Frame {
        pixels: &native,
        layout: dimos_sim2_camera::encoder::Pixels::Rgb24,
        width: case.width,
        height: case.height,
        stamp_ns: 0,
        frame_id: case.frame_id.clone(),
    };
    let mut packets: Vec<Vec<u8>> = stream
        .encode(&frame)
        .unwrap()
        .into_iter()
        .map(|p| p.data)
        .collect();
    packets.extend(stream.flush().into_iter().map(|p| p.data));
    let decoded = decode_to_rgb(&packets, case.width, case.height).unwrap();
    let (first, _) = decoded
        .split_first()
        .expect("one encoded frame decodes to one frame");

    let diff = mean_abs_diff(first, &python);
    let ratio = psnr(first, &python);
    println!("camera parity: mean abs diff {diff:.3}, PSNR {ratio:.1} dB");
    // H.264 is lossy and usdcam's tone mapping need not bit-match; 30 dB is the M20 H.264 twin test's libx264 threshold.
    assert!(
        ratio > 30.0,
        "PSNR {ratio:.1} dB is too far from the reference frame"
    );
}
