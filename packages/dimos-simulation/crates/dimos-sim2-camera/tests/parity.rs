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

//! The native camera's H.264 frame against the Python `UsdcamRenderer`'s own frame for the same static WorldState
//! on pushers.usda (fixtures from tests/fixtures/make_parity.py): decodes the native module's first published frame
//! and compares it with the Python renderer's pixels (PSNR), the check `native_camera.py` asked for before its
//! Python renderer could be deleted.

use std::path::PathBuf;

use dimos_module::lcm_msgs::world_msgs::WorldState;
use dimos_sim2_camera::encoder::{decode_to_rgb, Frame, H264Settings, H264Stream};
use dimos_sim2_camera::pose::Mount;
use dimos_sim2_camera::render::{self, CameraSetup};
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
    let mut renderer = render::load(&setup, &lens).expect("the staged scene loads");
    let mount = Mount {
        body: (case.mount_body >= 0).then_some(case.mount_body as usize),
        offset: {
            let mut m = [[0.0; 4]; 4];
            for row in 0..4 {
                for col in 0..4 {
                    m[row][col] = case.mount_offset[row * 4 + col];
                }
            }
            m
        },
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
            ..Default::default()
        },
        30.0,
    );
    let frame = Frame {
        rgb: &native,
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
    // H.264 is lossy and usdcam's own pixel math (tone mapping, antialiasing) need not bit-match Python's worker
    // process exactly; this threshold is the same one the M20 H.264 twin test uses for libx264 at its bitrate.
    assert!(
        ratio > 30.0,
        "PSNR {ratio:.1} dB is too far from the Python renderer's frame"
    );
}
