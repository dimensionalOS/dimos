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

//! A camera twin's loop: once the world has named its shapes file and its USD, the USD is loaded once and drawn each tick from the camera's frame, with the world's bodies where its observations put them.

use std::collections::{BTreeSet, HashMap};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

use dimos_module::lcm_msgs::sensor_msgs::CameraInfo;
use dimos_module::lcm_msgs::std_msgs::{Header, Time};
use dimos_sim2::{WorldMirror, WORLD};
use glam::{DQuat, Mat3, Mat4, Quat, Vec3};
use serde::{Deserialize, Serialize};
use sim2_livox::clock::{OnTime, Ticks};
use sim2_livox::scene::RayWorld;
use sim2_livox::shaped::{world_shapes, Started};
use sim2_livox::shapes::Shapes;
use sim2_livox::view::{View, ROBOT};

use crate::chase::{heading, Chase, ChaseCamera};

use usdcam::render::Renderer;
use usdcam::{Agx, Format, Pinhole};

pub use usdcam::look::{Headlight, Look, ToneMap};

/// What every camera twin is configured with.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Camera {
    /// The tf role of the optical frame (z forward, x right, y down) its images and camera_info are in.
    pub optical_role: String,
    pub width: u32,
    pub height: u32,
    /// Vertical field of view, degrees.
    pub fovy: f32,
    pub rate_hz: f64,
    /// Seconds a frame's stamp may be off wall time and still go out.
    pub stamp_tolerance: f64,
    /// look.py's agx_base_srgb.npz.
    pub agx_lut: String,
    pub look: Look,
    /// MuJoCo's own renderer's defaults, which the camera draws as.
    pub mujoco: usdcam::Style,
    /// Drawn from a chase camera following a robot instead of from its optical frame.
    #[serde(default)]
    pub chase: Option<Chase>,
}

pub fn locked(world: &Mutex<WorldMirror>) -> MutexGuard<'_, WorldMirror> {
    world
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// What a camera twin shares between its module and its drawing thread.
#[derive(Default, Clone)]
pub struct Shared {
    pub world: Arc<Mutex<WorldMirror>>,
    /// The composed world's USD layer, once the wrapper has handed it over.
    pub world_usd: Arc<Mutex<Option<String>>>,
    pub started: Arc<Started>,
    pub stopping: Arc<AtomicBool>,
}

impl Shared {
    /// The world's shapes file and USD once both are known and the camera has not started, so it starts once.
    pub fn ready_to_start(&self) -> Option<(std::path::PathBuf, String)> {
        let shapes = world_shapes(&locked(&self.world))?;
        let usd = self
            .world_usd
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .clone()?;
        self.started.begin().then_some((shapes, usd))
    }
}

/// sim.py's names._wanted: the name MuJoCo's world shortens a prim path under a robot's id to.
fn shortened(path: &str, robots: &[String]) -> Option<String> {
    let tail = path.rsplit('/').next()?;
    robots
        .iter()
        .find(|robot| {
            path.contains(&format!("/{robot}/")) || path.starts_with(&format!("{robot}/"))
        })
        .map(|robot| format!("{robot}/{tail}"))
}

fn robots(world: &WorldMirror) -> Vec<String> {
    world
        .entities()
        .filter(|(id, e)| *id != WORLD && e.cbor.contains_key(ROBOT))
        .filter_map(|(_, e)| e.path.clone())
        .collect()
}

/// CameraInfo of a centered pinhole lens `fovy` tall with square pixels and no distortion.
pub fn lens(camera: &Camera, frame_id: &str) -> CameraInfo {
    let focal = f64::from(camera.height) / 2.0 / (f64::from(camera.fovy).to_radians() / 2.0).tan();
    let (cx, cy) = (
        f64::from(camera.width) / 2.0,
        f64::from(camera.height) / 2.0,
    );
    CameraInfo {
        header: header(frame_id, 0.0),
        height: camera.height as i32,
        width: camera.width as i32,
        distortion_model: "plumb_bob".into(),
        D: vec![0.0; 5],
        K: [focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0],
        R: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        P: [focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
        ..Default::default()
    }
}

/// Timestamped.ros_timestamp: whole seconds, and the rest truncated to nanoseconds.
pub fn header(frame_id: &str, seconds: f64) -> Header {
    let sec = seconds.trunc();
    Header {
        seq: 0,
        stamp: Time {
            sec: sec as i32,
            nsec: ((seconds - sec) * 1e9) as i32,
        },
        frame_id: frame_id.to_string(),
    }
}

fn pose(position: [f64; 3], wxyz: [f64; 4]) -> (Vec3, Quat) {
    let [w, x, y, z] = wxyz;
    (
        Vec3::new(position[0] as f32, position[1] as f32, position[2] as f32),
        DQuat::from_xyzw(x, y, z, w).normalize().as_quat(),
    )
}

/// The renderer of the world at `usd` as `view` poses it, seen from `optical`: its own robot (and the hardware it is mounted in) left out, as the real camera never sees inside itself.
pub fn open(
    camera: &Camera,
    format: Format,
    usd: &str,
    view: &mut View,
    world: &WorldMirror,
    optical: &str,
) -> Result<Renderer, String> {
    let shapes = Arc::clone(&view.shapes);
    let robots = robots(world);
    let body_named = |name: &str| shapes.body_names.iter().position(|n| n == name);
    let body_of = |path: &str| {
        let body = body_named(path)
            .or_else(|| shortened(path, &robots).and_then(|name| body_named(&name)))?;
        Some((
            body,
            shapes.body_weld.get(body).is_some_and(|&weld| weld != 0),
        ))
    };
    let started = std::time::Instant::now();
    let look = &camera.look;
    // What body_of answers depends on the world's bodies and robots, so a cached load is kept per those.
    let bodies_key = format!("{:?} {:?} {robots:?}", shapes.body_names, shapes.body_weld);
    let scene = usdcam::cache::load(
        usd,
        &body_of,
        &bodies_key,
        look.textures,
        look.sun_strength,
        &camera.mujoco,
    )?;
    tracing::info!(
        seconds = started.elapsed().as_secs_f64(),
        parts = scene.parts.len(),
        materials = scene.materials.len(),
        lamps = scene.lamps.len(),
        usd,
        "loaded the world's USD"
    );
    let moving: BTreeSet<usize> = (0..shapes.nbody())
        .filter(|&b| shapes.body_weld.get(b).is_some_and(|&w| w != 0))
        .collect();
    // A chase camera draws its own robot: it only sits on that robot's spawn point.
    let owner: Vec<String> = match camera.chase {
        Some(_) => Vec::new(),
        None => view.owner(optical)?.into_iter().collect(),
    };
    let hidden = view.blind(Some(optical), &owner)?;
    renderer(camera, &scene, &moving, &hidden, format)
}

/// The renderer of a loaded `scene` as `camera` draws it, `moving` bodies posed each frame and `hidden` ones left out.
pub fn renderer(
    camera: &Camera,
    scene: &usdcam::Scene,
    moving: &BTreeSet<usize>,
    hidden: &BTreeSet<usize>,
    format: Format,
) -> Result<Renderer, String> {
    let agx = Agx::read(Path::new(&camera.agx_lut))?;
    let lens = Pinhole::from_fovy(camera.width, camera.height, camera.fovy);
    let mut options = camera.look.options(scene, lens, &camera.mujoco);
    options.format = format;
    Renderer::new(scene, moving, hidden, &agx, options)
}

/// The camera's eye and optical axes, and each moving body's world-from-body, as `view` poses them.
pub fn posed(view: &View, frame: sim2_livox::view::Frame) -> (Vec3, Mat3, HashMap<usize, Mat4>) {
    let (position, rotation) = {
        let (p, q) = view.pose(frame);
        pose(p, q)
    };
    let shapes = &view.shapes;
    let bodies = (0..shapes.nbody())
        .filter(|&b| shapes.body_weld.get(b).is_some_and(|&w| w != 0))
        .filter_map(|b| {
            let (p, q) = pose(*view.xpos.get(b)?, *view.xquat.get(b)?);
            Some((b, Mat4::from_rotation_translation(q, p)))
        })
        .collect();
    (position, Mat3::from_quat(rotation), bodies)
}

/// Draw `camera` from `optical` at its rate until stopped, handing each frame on time to `publish` with its world stamp.
pub fn film(
    camera: &Camera,
    format: Format,
    shared: &Shared,
    optical: &str,
    shapes: &Path,
    usd: &str,
    mut publish: impl FnMut(Vec<u8>, f64),
) -> Result<(), String> {
    let shapes = Arc::new(Shapes::read(shapes)?);
    let mut view = View::new(shapes);
    let mut renderer = {
        let world = locked(&shared.world);
        view.update(&world);
        open(camera, format, usd, &mut view, &world, optical)?
    };
    let frame = view.frame(optical)?;
    let mut chasing = match &camera.chase {
        Some(chase) => Some(Chasing::new(chase, &mut view)?),
        None => None,
    };
    let body = view.body_of(frame);
    tracing::info!(
        optical,
        body = view
            .shapes
            .body_names
            .get(body)
            .map(String::as_str)
            .unwrap_or(""),
        "drawing from the optical frame on its body"
    );
    let mut on_time = OnTime::new("color_image", optical);
    let mut ticks = Ticks::new(camera.rate_hz);
    // Streaming: each tick starts its frame and sends the one the tick before started, with that frame's stamp.
    let (mut rgb, mut pending) = (Vec::new(), None);
    let mut timing = FrameTimes::default();
    while !shared.stopping.load(Ordering::Relaxed) {
        ticks.wait();
        view.update(&locked(&shared.world));
        let stamp = view.time;
        // Checked when it is taken, not once drawn: the world being off wall time is what drops a frame.
        if !on_time.check(stamp, camera.stamp_tolerance) {
            continue;
        }
        let (mut eye, mut optical_axes, bodies) = posed(&view, frame);
        if let Some(chasing) = &mut chasing {
            (eye, optical_axes) = chasing.view(&view);
        }
        let started = std::time::Instant::now();
        let ready = renderer.render_into(eye, optical_axes, &bodies, &mut rgb)?;
        let drawn = started.elapsed().as_secs_f64();
        if let Some(last) = pending.replace(stamp).filter(|_| ready) {
            publish(std::mem::take(&mut rgb), last);
        }
        timing.add(drawn, started.elapsed().as_secs_f64(), optical);
    }
    if let Some(last) = pending {
        if renderer.flush_into(&mut rgb)? {
            publish(rgb, last);
        }
    }
    Ok(())
}

/// A chase camera's state, the robot it follows and the still world it keeps a line of sight through (what moves, the robot and traffic, it looks past).
struct Chasing {
    chase: Chase,
    camera: ChaseCamera,
    target: sim2_livox::view::Frame,
    rays: RayWorld,
    poses: sim2_livox::scene::OwnedPoses,
    last: Option<f64>,
}

impl Chasing {
    fn new(chase: &Chase, view: &mut View) -> Result<Chasing, String> {
        let target = view.frame(&chase.target)?;
        let shapes = Arc::clone(&view.shapes);
        let moving: BTreeSet<usize> = (0..shapes.nbody())
            .filter(|&b| shapes.body_weld.get(b).is_some_and(|&w| w != 0))
            .collect();
        let rays = RayWorld::new(view, &chase.geom_groups, &moving)?;
        let poses = rays.poses(view);
        let blocking = (0..shapes.geom_type.len())
            .filter(|&g| {
                chase.geom_groups.contains(&shapes.geom_group[g])
                    && !moving.contains(&shapes.geom_body[g])
            })
            .count();
        tracing::info!(target = chase.target, blocking, "chasing");
        Ok(Chasing {
            chase: chase.clone(),
            camera: ChaseCamera::default(),
            target,
            rays,
            poses,
            last: None,
        })
    }

    /// The eye and optical axes (z at the robot, x right, y down) for the world as `view` has it now.
    fn view(&mut self, view: &View) -> (Vec3, Mat3) {
        let (position, wxyz) = view.pose(self.target);
        let dt = self.last.map_or(0.0, |last| view.time - last);
        self.last = Some(view.time);
        let chase = &self.chase;
        // Past the farthest eye it ever tests, by the triangle inequality.
        let range = chase.distance + chase.height.abs() + chase.look_height.abs() + chase.clearance;
        let (rays, poses) = (&self.rays, self.poses.view());
        let reach = |origin: [f64; 3], directions: &[[f64; 3]]| -> Vec<f64> {
            rays.scene
                .cast(&poses, origin, directions, range)
                .into_iter()
                .map(|(hit, _)| if hit < 0.0 { f64::INFINITY } else { hit })
                .collect()
        };
        let before = self.camera.goal();
        let (eye, look) = self.camera.step(chase, position, heading(wxyz), dt, &reach);
        if self.camera.goal() != before {
            let to = [eye[0] - look[0], eye[1] - look[1], eye[2] - look[2]];
            let length = (to[0] * to[0] + to[1] * to[1] + to[2] * to[2]).sqrt();
            let ahead = reach(look, &[to.map(|x| x / length)]);
            tracing::info!(goal = ?self.camera.goal(), ?eye, ?look, length, reach = ?ahead, "chase camera swings");
        }
        let at = |p: [f64; 3]| Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32);
        let (eye, look) = (at(eye), at(look));
        let forward = (look - eye).normalize_or(Vec3::X);
        let right = forward.cross(Vec3::Z).normalize_or(Vec3::Y);
        (eye, Mat3::from_cols(right, forward.cross(right), forward))
    }
}

/// How long each tick takes to draw (start a frame, get the last back) and in all (with sending it), logged every 300 frames with the rate sent.
#[derive(Default)]
struct FrameTimes {
    drawn: Vec<f64>,
    total: Vec<f64>,
    since: Option<std::time::Instant>,
}

impl FrameTimes {
    fn add(&mut self, drawn: f64, total: f64, optical: &str) {
        let since = *self.since.get_or_insert_with(std::time::Instant::now);
        self.drawn.push(drawn);
        self.total.push(total);
        if self.drawn.len() < 300 {
            return;
        }
        let at = |values: &mut Vec<f64>, p: f64| {
            values.sort_by(f64::total_cmp);
            values[((values.len() - 1) as f64 * p).round() as usize] * 1e3
        };
        tracing::info!(
            optical,
            fps = self.drawn.len() as f64 / since.elapsed().as_secs_f64(),
            draw_p50_ms = at(&mut self.drawn, 0.5),
            draw_p99_ms = at(&mut self.drawn, 0.99),
            tick_p50_ms = at(&mut self.total, 0.5),
            tick_p99_ms = at(&mut self.total, 0.99),
            "frame times"
        );
        self.drawn.clear();
        self.total.clear();
        self.since = Some(std::time::Instant::now());
    }
}
