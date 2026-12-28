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

//! `sim2_usdcam <pixels fd>`, the usdcam renderer's worker: stdin's first JSON line loads a scene, each later one draws cameras into the pixel file, and each is answered by one JSON line on stdout.

use std::collections::{BTreeSet, HashMap};
use std::fs::File;
use std::io::{BufRead, Write};
use std::os::fd::{AsRawFd, FromRawFd};
use std::os::unix::fs::FileExt;
use std::path::Path;

use serde::Deserialize;
use usdcam::glam::{Mat3, Mat4, Quat, Vec3};
use usdcam::render::Renderer;
use usdcam::{Agx, Look, Pinhole, Style};

/// A body's pose values in Python's POSE slice order (x, y, z, qx, qy, qz, qw); serde rejects a row of any other length.
const POSE_WIDTH: usize = 7;
/// Bytes per pixel of the RGB images written to the pixel file (8-bit red, green, blue).
const RGB_BYTES: u32 = 3;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Camera {
    width: u32,
    height: u32,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    /// Where its RGB starts in the pixel file, bytes.
    offset: usize,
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
    /// None: usdcam's (MuJoCo's defaults).
    style: Option<Style>,
    /// Blender's AgX tables (`Agx::read`); None: usdcam's built-in fit.
    agx_lut: Option<String>,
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
    /// Per body of `Load.bodies`: its world position and orientation (x, y, z, qx, qy, qz, qw).
    bodies: Vec<[f64; POSE_WIDTH]>,
}

struct Worker {
    /// What the load found, handed back in its answer.
    loaded: serde_json::Value,
    renderers: Vec<Renderer>,
    cameras: Vec<Camera>,
    bodies: usize,
    pixels: File,
    /// Each drawn camera's last image, reused frame to frame.
    images: Vec<Vec<u8>>,
}

fn open(load: Load, pixels: File) -> Result<Worker, String> {
    let index: HashMap<&str, usize> = load
        .bodies
        .iter()
        .enumerate()
        .map(|(i, path)| (path.as_str(), i))
        .collect();
    let body_of = |path: &str| index.get(path).map(|&body| (body, true));
    // What body_of answers is the body list, so a cached load is kept per that list.
    let bodies_key = load.bodies.join("\n");
    let look = &load.look;
    let style = load.style.clone().unwrap_or_default();
    let scene = usdcam::cache::load(
        &load.usd,
        &body_of,
        &bodies_key,
        look.textures,
        look.sun_strength,
        &style,
    )?;
    let agx = match &load.agx_lut {
        Some(path) => Agx::read(Path::new(path))?,
        None => Agx::builtin(),
    };
    let moving: BTreeSet<usize> = (0..load.bodies.len()).collect();
    let hidden: BTreeSet<usize> = load.hidden.iter().copied().collect();
    let mut renderers: Vec<Renderer> = Vec::new();
    for camera in &load.cameras {
        let lens = Pinhole {
            width: camera.width,
            height: camera.height,
            fx: camera.fx,
            fy: camera.fy,
            cx: camera.cx,
            cy: camera.cy,
        };
        let options = look.options(&scene, lens, &style);
        // Every camera after the first shares the first one's Bevy app: one copy of the scene's meshes and textures.
        let renderer = match renderers.first() {
            Some(first) => first.view(&scene, &agx, options)?,
            None => Renderer::new(&scene, &moving, &hidden, &agx, options)?,
        };
        renderers.push(renderer);
    }
    let length = pixels
        .metadata()
        .map_err(|e| format!("pixel file: {e}"))?
        .len();
    for camera in &load.cameras {
        let end = camera.offset as u64 + u64::from(camera.width * camera.height * RGB_BYTES);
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
        "adapter": renderers.first().map(|r| r.adapter.name.clone()),
    });
    Ok(Worker {
        loaded,
        renderers,
        cameras: load.cameras,
        bodies: load.bodies.len(),
        pixels,
        images: Vec::new(),
    })
}

fn draw(worker: &mut Worker, draw: Draw) -> Result<(), String> {
    if draw.bodies.len() != worker.bodies || draw.views.len() != draw.cameras.len() {
        return Err("a draw must pose every body and view every camera it names".into());
    }
    let poses: HashMap<usize, Mat4> = draw
        .bodies
        .iter()
        .enumerate()
        .map(|(body, p)| {
            let rotation =
                Quat::from_xyzw(p[3] as f32, p[4] as f32, p[5] as f32, p[6] as f32).normalize();
            let position = Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32);
            (body, Mat4::from_rotation_translation(rotation, position))
        })
        .collect();
    let vector = |v: &[f64; 3]| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32);
    let mut views: Vec<(usize, (Vec3, Mat3))> = Vec::with_capacity(draw.cameras.len());
    for (&camera, view) in draw.cameras.iter().zip(&draw.views) {
        if camera >= worker.renderers.len() || views.iter().any(|v| v.0 == camera) {
            return Err(format!("no camera {camera}, or it is named twice"));
        }
        let axes = &view.axes;
        let optical = Mat3::from_cols(vector(&axes[0]), vector(&axes[1]), vector(&axes[2]));
        views.push((camera, (vector(&view.eye), optical)));
    }
    // Drawn in the renderers' order, every camera named in one Bevy update and one GPU submit.
    views.sort_by_key(|v| v.0);
    let mut drawn: Vec<&mut Renderer> = worker
        .renderers
        .iter_mut()
        .enumerate()
        .filter(|(i, _)| views.iter().any(|v| v.0 == *i))
        .map(|(_, r)| r)
        .collect();
    let poses_of: Vec<(Vec3, Mat3)> = views.iter().map(|v| v.1).collect();
    let images = &mut worker.images;
    images.resize_with(drawn.len(), Vec::new);
    Renderer::render_all_into(&mut drawn, &poses_of, &poses, images)?;
    for (renderer, image) in drawn.iter_mut().zip(images.iter_mut()) {
        // The frame just started, waited for: a draw answers with the poses it was given, not the last ones.
        renderer.flush_into(image)?;
    }
    for ((camera, _), rgb) in views.iter().zip(worker.images.iter()) {
        let camera = *camera;
        let c = &worker.cameras[camera];
        let size = (c.width * c.height * RGB_BYTES) as usize;
        if rgb.len() != size {
            return Err(format!(
                "camera {camera} drew {} bytes, not {size}",
                rgb.len()
            ));
        }
        worker
            .pixels
            .write_all_at(rgb, c.offset as u64)
            .map_err(|e| format!("camera {camera}'s pixels: {e}"))?;
    }
    Ok(())
}

fn answer(out: &mut impl Write, result: Result<serde_json::Value, String>) -> bool {
    let line = match &result {
        Ok(serde_json::Value::Null) => serde_json::json!({"ok": true}),
        Ok(found) => serde_json::json!({"ok": true, "loaded": found}),
        Err(error) => serde_json::json!({"ok": false, "error": error}),
    };
    writeln!(out, "{line}").and_then(|()| out.flush()).is_ok() && result.is_ok()
}

fn main() {
    let fd: i32 = match std::env::args().nth(1).and_then(|a| a.parse().ok()) {
        Some(fd) => fd,
        None => {
            eprintln!("usage: sim2_usdcam <pixels fd>");
            std::process::exit(2);
        }
    };
    // SAFETY: the parent passes this descriptor to this process alone, open for reading and writing.
    let pixels = unsafe { File::from_raw_fd(fd) };
    // SAFETY: dup and dup2 on this process's own descriptors, so answers keep stdout and a library's prints go to stderr.
    let answers = unsafe {
        let answers = libc::dup(std::io::stdout().as_raw_fd());
        if answers < 0
            || libc::dup2(std::io::stderr().as_raw_fd(), std::io::stdout().as_raw_fd()) < 0
        {
            eprintln!("sim2_usdcam: could not set its answers apart from stdout");
            std::process::exit(2);
        }
        File::from_raw_fd(answers)
    };
    let mut out = std::io::LineWriter::new(answers);
    let stdin = std::io::stdin();
    let mut lines = stdin.lock().lines();
    let mut worker = None;
    let loaded = match lines.next() {
        Some(Ok(line)) => serde_json::from_str::<Load>(&line)
            .map_err(|e| format!("load request: {e}"))
            .and_then(|load| open(load, pixels))
            .map(|w| {
                let loaded = w.loaded.clone();
                worker = Some(w);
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
            .map_err(|e| format!("draw request: {e}"))
            .and_then(|d| draw(&mut worker, d))
            .map(|()| serde_json::Value::Null);
        if !answer(&mut out, drawn) {
            std::process::exit(1);
        }
    }
}
