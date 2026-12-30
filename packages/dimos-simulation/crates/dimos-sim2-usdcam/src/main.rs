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

//! `sim2_usdcam <pixels fd> <answers fd>`, the usdcam renderer's worker: stdin's first JSON line loads a scene, each later one draws cameras into the pixel file, and each is answered by one JSON line on the answers descriptor (stdout carries the libraries' prints).

use std::collections::{BTreeSet, HashMap};
use std::fs::File;
use std::io::{BufRead, Write};
use std::os::fd::FromRawFd;
use std::os::unix::fs::FileExt;

use serde::Deserialize;
use usdcam::glam::{Mat3, Mat4, Quat, Vec3};
use usdcam::lens::Remap;
use usdcam::render::Renderer;
use usdcam::{Agx, DistortionModel, Lens, Look, Pinhole, Style};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Camera {
    width: u32,
    height: u32,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    /// Its lens's distortion, as CameraInfo names the model (`plumb_bob`, `equidistant`) and orders the coefficients.
    distortion_model: DistortionModel,
    distortion: Vec<f64>,
    /// Where its RGB starts in the pixel file, bytes.
    offset: usize,
    /// Its RGB's length in the pixel file, bytes.
    size: usize,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Load {
    /// The stage file usdcam composes.
    usd: String,
    /// The prim path of each moving body, in the order `Draw.bodies` poses them.
    bodies: Vec<String>,
    /// Bodies (indices into `bodies`) never drawn.
    hidden: Vec<usize>,
    cameras: Vec<Camera>,
    look: Look,
    /// usdcam's cache cap, GB; None: usdcam's.
    cache_max_gb: Option<f64>,
    /// A draw starts its frame and answers with the draw before's images, so the GPU draws while the caller sends.
    #[serde(default)]
    pipelined: bool,
}

/// Where a camera looks from, in the world.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct View {
    eye: [f64; 3],
    /// Its optical axes (x right, y down, z forward), each a column of its rotation.
    axes: [[f64; 3]; 3],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Draw {
    /// Cameras (indices into `Load.cameras`) to draw.
    cameras: Vec<usize>,
    /// Per drawn camera, its view.
    views: Vec<View>,
    /// Per body of `Load.bodies`: its world position (x, y, z) and orientation (qx, qy, qz, qw).
    bodies: Vec<([f64; 3], [f64; 4])>,
}

struct Worker {
    /// What the load found, handed back in its answer.
    loaded: serde_json::Value,
    renderers: Vec<Renderer>,
    cameras: Vec<Camera>,
    bodies: usize,
    pixels: File,
    /// Each camera's last image, reused frame to frame.
    images: Vec<Vec<u8>>,
    pipelined: bool,
    /// Pipelined, the cameras of the draw whose frames are started and not yet handed back.
    pending: Vec<usize>,
}

fn open(load: Load, pixels: File) -> Result<Worker, String> {
    let index: HashMap<&str, usize> = load
        .bodies
        .iter()
        .enumerate()
        .map(|(body, path)| (path.as_str(), body))
        .collect();
    let body_of = |path: &str| index.get(path).map(|&body| (body, true));
    // What body_of answers is the body list, so a cached load is kept per that list.
    let bodies_key = load.bodies.join("\n");
    if let Some(cache_max_gb) = load.cache_max_gb {
        // usdcam reads its cache cap only from its environment, before its first load.
        std::env::set_var("USDCAM_CACHE_MAX_GB", cache_max_gb.to_string());
    }
    let look = &load.look;
    let style = Style::default();
    let scene = usdcam::cache::load(
        &load.usd,
        &body_of,
        &bodies_key,
        look.textures,
        look.sun_strength,
        &style,
    )?;
    let agx = Agx::builtin();
    let moving: BTreeSet<usize> = (0..load.bodies.len()).collect();
    let hidden: BTreeSet<usize> = load.hidden.iter().copied().collect();
    let mut renderers: Vec<Renderer> = Vec::new();
    for camera in &load.cameras {
        let lens = Lens {
            pinhole: Pinhole {
                width: camera.width,
                height: camera.height,
                fx: camera.fx,
                fy: camera.fy,
                cx: camera.cx,
                cy: camera.cy,
            },
            distortion: camera.distortion.clone(),
            model: camera.distortion_model,
        };
        // A distorted lens draws a wider pinhole that the GPU resamples into the lens's pixels, as usdcam's own Camera does.
        let remap = lens
            .distorted()
            .then(|| std::sync::Arc::new(Remap::new(&lens)));
        let drawn = remap.as_ref().map_or(lens.pinhole, |remap| remap.source);
        let mut options = look.options(&scene, drawn, &style);
        options.remap = remap;
        // Every camera after the first shares the first one's Bevy app: one copy of the scene's meshes and textures.
        let renderer = match renderers.first() {
            Some(first) => first.view(&scene, &agx, options)?,
            None => Renderer::new(&scene, &moving, &hidden, &agx, options)?,
        };
        renderers.push(renderer);
    }
    let length = pixels
        .metadata()
        .map_err(|error| format!("pixel file: {error}"))?
        .len();
    for camera in &load.cameras {
        let end = (camera.offset + camera.size) as u64;
        if end > length {
            return Err(format!(
                "a camera's pixels end at {end}, past the pixel file's {length} bytes"
            ));
        }
    }
    let loaded = serde_json::json!({
        "parts": scene.parts.len(),
        "placements": scene.placements.len(),
        "materials": scene.materials.len(),
        "lamps": scene.lamps.len(),
        "sun": scene.sun.is_some(),
        "dome": scene.dome.is_some(),
        "adapter": renderers.first().map(|renderer| renderer.adapter.name.clone()),
    });
    Ok(Worker {
        loaded,
        renderers,
        bodies: load.bodies.len(),
        images: vec![Vec::new(); load.cameras.len()],
        cameras: load.cameras,
        pixels,
        pipelined: load.pipelined,
        pending: Vec::new(),
    })
}

/// Draw `draw`'s cameras and write images into the pixel file: these draw's, or pipelined the draw before's (none on the first); the cameras written.
fn draw(worker: &mut Worker, draw: Draw) -> Result<Vec<usize>, String> {
    if draw.bodies.len() != worker.bodies || draw.views.len() != draw.cameras.len() {
        return Err("a draw must pose every body and view every camera it names".into());
    }
    let poses: HashMap<usize, Mat4> = draw
        .bodies
        .iter()
        .enumerate()
        .map(|(body, (position, orientation))| {
            let rotation = Quat::from_xyzw(
                orientation[0] as f32,
                orientation[1] as f32,
                orientation[2] as f32,
                orientation[3] as f32,
            )
            .normalize();
            let position = Vec3::new(position[0] as f32, position[1] as f32, position[2] as f32);
            (body, Mat4::from_rotation_translation(rotation, position))
        })
        .collect();
    let vector =
        |values: &[f64; 3]| Vec3::new(values[0] as f32, values[1] as f32, values[2] as f32);
    let mut views: Vec<(usize, (Vec3, Mat3))> = Vec::with_capacity(draw.cameras.len());
    for (&camera, view) in draw.cameras.iter().zip(&draw.views) {
        if camera >= worker.renderers.len() || views.iter().any(|(named, _)| *named == camera) {
            return Err(format!("no camera {camera}, or it is named twice"));
        }
        let axes = &view.axes;
        let optical = Mat3::from_cols(vector(&axes[0]), vector(&axes[1]), vector(&axes[2]));
        views.push((camera, (vector(&view.eye), optical)));
    }
    // Drawn in the renderers' order, every camera named in one Bevy update and one GPU submit.
    views.sort_by_key(|(camera, _)| *camera);
    let cameras: Vec<usize> = views.iter().map(|(camera, _)| *camera).collect();
    if worker.pipelined {
        // A camera of the draw before that this one leaves out hands back its frame now; the others' come from render_all_into.
        for &camera in worker
            .pending
            .iter()
            .filter(|camera| !cameras.contains(camera))
        {
            worker.renderers[camera].flush_into(&mut worker.images[camera])?;
        }
    }
    let mut images: Vec<Vec<u8>> = cameras
        .iter()
        .map(|&camera| std::mem::take(&mut worker.images[camera]))
        .collect();
    let mut drawn: Vec<&mut Renderer> = worker
        .renderers
        .iter_mut()
        .enumerate()
        .filter(|(index, _)| cameras.contains(index))
        .map(|(_, renderer)| renderer)
        .collect();
    let poses_of: Vec<(Vec3, Mat3)> = views.iter().map(|(_, pose)| *pose).collect();
    Renderer::render_all_into(&mut drawn, &poses_of, &poses, &mut images)?;
    if !worker.pipelined {
        for (renderer, image) in drawn.iter_mut().zip(images.iter_mut()) {
            // The frame just started, waited for: a draw answers with the poses it was given, not the last ones.
            renderer.flush_into(image)?;
        }
    }
    for (&camera, image) in cameras.iter().zip(images) {
        worker.images[camera] = image;
    }
    let written = if worker.pipelined {
        std::mem::replace(&mut worker.pending, cameras)
    } else {
        cameras
    };
    for &camera in &written {
        let rgb = &worker.images[camera];
        let drawn_camera = &worker.cameras[camera];
        let size = drawn_camera.size;
        if rgb.len() != size {
            return Err(format!(
                "camera {camera} drew {} bytes, not {size}",
                rgb.len()
            ));
        }
        worker
            .pixels
            .write_all_at(rgb, drawn_camera.offset as u64)
            .map_err(|error| format!("camera {camera}'s pixels: {error}"))?;
    }
    Ok(written)
}

/// Answer a request: `{"ok": true}` with `result`'s fields, or `{"ok": false, "error": ...}`; whether to go on.
fn answer(out: &mut impl Write, result: Result<serde_json::Value, String>) -> bool {
    let line = match &result {
        Ok(fields) => {
            let mut line = serde_json::json!({"ok": true});
            if let (Some(line), Some(fields)) = (line.as_object_mut(), fields.as_object()) {
                line.extend(fields.clone());
            }
            line
        }
        Err(error) => serde_json::json!({"ok": false, "error": error}),
    };
    writeln!(out, "{line}").and_then(|()| out.flush()).is_ok() && result.is_ok()
}

fn main() {
    // usdcam's logs (its warnings, and the frame and GPU timings USDCAM_FRAME_TIMING / USDCAM_GPU_TIMING turn on) to stderr; RUST_LOG overrides the warn default.
    let filter = tracing_subscriber::EnvFilter::try_from_default_env()
        .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("usdcam=warn"));
    let _ = tracing_subscriber::fmt()
        .with_env_filter(filter)
        .with_writer(std::io::stderr)
        .try_init();
    let fds: Vec<i32> = std::env::args()
        .skip(1)
        .filter_map(|argument| argument.parse().ok())
        .collect();
    let [pixels, answers] = fds[..] else {
        eprintln!("usage: sim2_usdcam <pixels fd> <answers fd>");
        std::process::exit(2);
    };
    // SAFETY: the parent passes these descriptors to this process alone (pixels read-write, answers write-only).
    let (pixels, answers) = unsafe { (File::from_raw_fd(pixels), File::from_raw_fd(answers)) };
    let mut out = std::io::LineWriter::new(answers);
    let stdin = std::io::stdin();
    let mut lines = stdin.lock().lines();
    let mut worker = None;
    let loaded = match lines.next() {
        Some(Ok(line)) => serde_json::from_str::<Load>(&line)
            .map_err(|error| format!("load request: {error}"))
            .and_then(|load| open(load, pixels))
            .map(|opened| {
                let loaded = serde_json::json!({"loaded": opened.loaded});
                worker = Some(opened);
                loaded
            }),
        _ => Err("no load request".into()),
    };
    if !answer(&mut out, loaded) {
        std::process::exit(1);
    }
    let Some(mut worker) = worker else { return };
    for line in lines {
        let Ok(line) = line else { break };
        let drawn = serde_json::from_str::<Draw>(&line)
            .map_err(|error| format!("draw request: {error}"))
            .and_then(|request| draw(&mut worker, request))
            .map(|written| serde_json::json!({"drawn": written}));
        if !answer(&mut out, drawn) {
            std::process::exit(1);
        }
    }
}
