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

//! The live camera's drawing offline: stdin `{"camera", "usd", "bodies", "probe", "moving"}` then one `{"eye", "optical", "poses"}` per still (with `moving`, `poses` places each of `bodies` by index); stdout per still RGB u8, then with probe depth f32 and body u32 (index in bodies + 1).

use std::collections::{BTreeSet, HashMap};
use std::io::{BufRead, Write};

use serde::Deserialize;
use sim2_camera::camera::{renderer, Camera};
use usdcam::glam::{Mat3, Mat4, Vec3};
use usdcam::probe::Probe;
use usdcam::Pinhole;

#[derive(Deserialize)]
struct Setup {
    camera: Camera,
    usd: String,
    #[serde(default)]
    bodies: Vec<String>,
    #[serde(default)]
    probe: bool,
    /// `bodies` move: each still may pose them (`Still::poses`), as the live camera poses the world's moving bodies.
    #[serde(default)]
    moving: bool,
}

#[derive(Deserialize)]
struct Still {
    eye: [f32; 3],
    optical: [[f32; 3]; 3],
    /// World-from-body of each of `bodies` (column-major 4x4), by index; a body not given stays where the USD has it.
    #[serde(default)]
    poses: HashMap<usize, [f32; 16]>,
}

fn run() -> Result<(), String> {
    let stdin = std::io::stdin();
    let mut lines = stdin.lock().lines();
    let first = lines
        .next()
        .ok_or("no setup line")?
        .map_err(|e| e.to_string())?;
    let setup: Setup = serde_json::from_str(&first).map_err(|e| e.to_string())?;
    let look = &setup.camera.look;
    let started = std::time::Instant::now();
    let index: HashMap<&str, usize> = setup
        .bodies
        .iter()
        .enumerate()
        .map(|(i, p)| (p.as_str(), i))
        .collect();
    let body_of = |path: &str| index.get(path).map(|&body| (body, setup.moving));
    let loaded = usdcam::cache::load(
        &setup.usd,
        &body_of,
        &format!("{:?}", setup.bodies),
        look.textures,
        look.sun_strength,
        &setup.camera.mujoco,
    )?;
    let textured = loaded
        .materials
        .iter()
        .filter(|m| m.texture.is_some())
        .count();
    let with_uv = loaded
        .parts
        .iter()
        .filter(|p| p.vertices.iter().any(|v| v.uv != [0.0, 0.0]))
        .count();
    eprintln!(
        "loaded {} in {:.1} s: {} parts ({} with uvs), {} materials ({} textured)",
        setup.usd,
        started.elapsed().as_secs_f64(),
        loaded.parts.len(),
        with_uv,
        loaded.materials.len(),
        textured
    );
    let mut drawer = renderer(
        &setup.camera,
        &loaded,
        &if setup.moving {
            (0..setup.bodies.len()).collect()
        } else {
            BTreeSet::new()
        },
        &BTreeSet::new(),
        usdcam::Format::Rgb,
    )?;
    let mut probe = if setup.probe {
        Some(Probe::new(
            &loaded,
            Pinhole::from_fovy(setup.camera.width, setup.camera.height, setup.camera.fovy),
            look.near,
        )?)
    } else {
        None
    };
    let none = HashMap::new();
    let mut out = std::io::stdout().lock();
    for line in lines {
        let line = line.map_err(|e| e.to_string())?;
        if line.trim().is_empty() {
            continue;
        }
        let still: Still = serde_json::from_str(&line).map_err(|e| e.to_string())?;
        let [x, y, z] = still.optical;
        let axes = Mat3::from_cols(Vec3::from(x), Vec3::from(y), Vec3::from(z));
        let poses: HashMap<usize, Mat4> = still
            .poses
            .iter()
            .map(|(&body, m)| (body, Mat4::from_cols_array(m)))
            .collect();
        let rgb = drawer.render(
            Vec3::from(still.eye),
            axes,
            if poses.is_empty() { &none } else { &poses },
        )?;
        out.write_all(&rgb).map_err(|e| e.to_string())?;
        if let Some(probe) = &mut probe {
            let (depth, body) = probe.render(Vec3::from(still.eye), axes)?;
            out.write_all(bytemuck::cast_slice(&depth))
                .map_err(|e| e.to_string())?;
            out.write_all(bytemuck::cast_slice(&body))
                .map_err(|e| e.to_string())?;
        }
        out.flush().map_err(|e| e.to_string())?;
    }
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("sim2_camera_stills: {error}");
        std::process::exit(1)
    }
}
