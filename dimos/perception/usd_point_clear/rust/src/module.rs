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

//! `usd_point_clear`: a cloud with every point inside the geometry of a USD cleared (a lidar's
//! own robot, say), each shape posed by tf at the cloud's own stamp.
//!
//! The USD is a local file (`usd_path`), or every HardwareModule's `hardware.usda` at or under
//! `namespace`, found from tf and fetched over the hardware file topics; each USD is read on its
//! own and every shape hangs off the tf frame of its nearest prim that tf has.
//!
//! One worker thread filters the newest cloud; a cloud arriving while it is busy replaces the one
//! waiting (counted as dropped), never queues. A cloud whose stamp is past the newest sample of a
//! moving tf edge it needs waits for that edge, up to `tf_wait_periods` of the edge's own sample
//! period after it arrived, and is dropped if the sample does not come: filtering at a guessed pose
//! would leave the body in the cloud.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use dimos_module::{native_config, warn_throttled, Input, Module, Output};
use lcm_msgs::sensor_msgs::PointCloud2;
use lcm_msgs::std_msgs::Time;
use lcm_msgs::tf2_msgs::TFMessage;
use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};
use tracing::info;

use crate::filter::{bound_of, Filter, Layout, Posed};
use crate::hardware_files::Fetcher;
use crate::shapes::MeshMode;
use crate::tf_buffer::{At, FrameId, TfBuffer};
use crate::usd::{read_shapes, Build, Geometry, Shape};

const TIMING_REPORT_EVERY: Duration = Duration::from_secs(5);

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// A local .usda/.usdc; empty fetches every HardwareModule's USD at or under `namespace` instead.
    usd_path: String,
    /// The namespace `usd_path`'s prims sit under on tf, as a HardwareModule there names its frames.
    usd_namespace: String,
    /// The root namespace whose HardwareModules' USDs are fetched ("" is every one).
    namespace: String,
    /// "auto" (collision when the USD has any, else render), "collision" or "render".
    geometry: String,
    /// Meters every shape is inflated by.
    #[validate(range(min = 0.0, max = 10.0))]
    padding: f64,
    /// Voxel edge the cloud is decimated to before filtering (one point per voxel); 0 keeps every point.
    #[validate(range(min = 0.0, max = 100.0))]
    voxel_size: f64,
    /// "exact" (voxelized at `mesh_resolution`) or "hull" (convex hull, larger than a non-convex mesh).
    mesh_mode: String,
    #[validate(range(min = 0.0001, max = 1.0))]
    mesh_resolution: f64,
    /// A cloud waits for tf at its stamp this many of the slowest needed tf edge's sample periods.
    #[validate(range(min = 0.0, max = 1000.0))]
    tf_wait_periods: f64,
    /// Where fetched hardware files are kept, by sha256.
    cache_dir: String,
    /// The hardware file channels with `{namespace}` where "<namespace>/" goes, and the session they are on.
    hardware_file_request: String,
    hardware_file_response: String,
    hardware_file_session: serde_json::Value,
}

#[derive(Module)]
#[module(name = "usd_point_clear", setup = start, teardown = stop)]
pub struct UsdPointClear {
    #[input(decode = PointCloud2::decode, handler = on_cloud)]
    raw_cloud: Input<PointCloud2>,

    #[input(decode = TFMessage::decode, handler = on_tf)]
    tf: Input<TFMessage>,

    #[input(decode = TFMessage::decode, handler = on_tf_static)]
    tf_static: Input<TFMessage>,

    #[output(encode = PointCloud2::encode)]
    filtered_cloud: Output<PointCloud2>,

    #[config]
    config: Config,

    shared: Option<Arc<Shared>>,
    fetcher: Option<Arc<Fetcher>>,
}

/// What the handlers hand the worker.
#[derive(Default)]
pub struct Shared {
    tf: Mutex<TfBuffer>,
    tf_arrived: Condvar,
    clouds: Latest<(PointCloud2, Instant)>,
    scene: Mutex<Scene>,
}

/// The shapes of every USD read, by where it came from ("" for `usd_path`, else its namespace).
#[derive(Default)]
struct Scene {
    sources: BTreeMap<String, Arc<Vec<Shape>>>,
    generation: u64,
}

/// One item handed to the worker: a newer one replaces one still waiting (and counts it as dropped).
pub struct Latest<T> {
    slot: Mutex<(Option<T>, bool)>,
    filled: Condvar,
    dropped: AtomicUsize,
}

impl<T> Default for Latest<T> {
    fn default() -> Self {
        Self {
            slot: Mutex::new((None, false)),
            filled: Condvar::new(),
            dropped: AtomicUsize::new(0),
        }
    }
}

impl<T> Latest<T> {
    fn put(&self, item: T) {
        if self.slot.lock().unwrap().0.replace(item).is_some() {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
        self.filled.notify_one();
    }

    /// The waiting item, blocking until there is one; None once closed.
    fn take(&self) -> Option<T> {
        let mut slot = self.slot.lock().unwrap();
        loop {
            if let Some(item) = slot.0.take() {
                return Some(item);
            }
            if slot.1 {
                return None;
            }
            slot = self.filled.wait(slot).unwrap();
        }
    }

    fn close(&self) {
        self.slot.lock().unwrap().1 = true;
        self.filled.notify_all();
    }
}

impl UsdPointClear {
    async fn start(&mut self) {
        let cfg = self.config.clone();
        let build = match build_of(&cfg) {
            Ok(build) => build,
            Err(error) => {
                tracing::error!(%error, "Bad config; no clouds will be published.");
                return;
            }
        };
        let shared = Arc::new(Shared::default());
        if !cfg.usd_path.is_empty() {
            let (shared, path, namespace) = (
                shared.clone(),
                PathBuf::from(&cfg.usd_path),
                cfg.usd_namespace.clone(),
            );
            tokio::task::spawn_blocking(move || load(&shared, "", &path, &namespace, build));
        } else {
            let transport = match crate::side::open(&cfg.hardware_file_session).await {
                Ok(transport) => transport,
                Err(error) => {
                    tracing::error!(%error, "Cannot open the hardware file topics; no clouds will be published.");
                    return;
                }
            };
            let loader = shared.clone();
            let on_usd = Arc::new(move |namespace: &str, usd: &Path| {
                let (shared, namespace, usd) =
                    (loader.clone(), namespace.to_string(), usd.to_path_buf());
                tokio::task::spawn_blocking(move || load(&shared, &namespace, &usd, "", build));
            });
            self.fetcher = Some(Fetcher::new(
                transport,
                cfg.hardware_file_request.clone(),
                cfg.hardware_file_response.clone(),
                PathBuf::from(&cfg.cache_dir),
                cfg.namespace.clone(),
                on_usd,
            ));
        }
        let worker = Worker {
            shared: shared.clone(),
            output: self.filtered_cloud.clone(),
            runtime: tokio::runtime::Handle::current(),
            voxel_size: cfg.voxel_size as f32,
            tf_wait_periods: cfg.tf_wait_periods,
        };
        std::thread::spawn(move || worker.run());
        self.shared = Some(shared);
    }

    async fn stop(&mut self) {
        if let Some(shared) = &self.shared {
            shared.clouds.close();
        }
    }

    async fn on_cloud(&mut self, msg: PointCloud2) {
        if let Some(shared) = &self.shared {
            shared.clouds.put((msg, Instant::now()));
        }
    }

    async fn on_tf(&mut self, msg: TFMessage) {
        self.add_tf(msg, false);
    }

    async fn on_tf_static(&mut self, msg: TFMessage) {
        self.add_tf(msg, true);
    }

    fn add_tf(&mut self, msg: TFMessage, from_static: bool) {
        let Some(shared) = &self.shared else { return };
        let mut tf = shared.tf.lock().unwrap();
        let topology = tf.topology;
        for t in &msg.transforms {
            let (r, p) = (&t.transform.rotation, &t.transform.translation);
            let pose = Isometry3::from_parts(
                Translation3::new(p.x, p.y, p.z),
                UnitQuaternion::from_quaternion(Quaternion::new(r.w, r.x, r.y, r.z)),
            );
            tf.insert(
                &t.header.frame_id,
                &t.child_frame_id,
                seconds(&t.header.stamp),
                pose,
                from_static,
            );
        }
        let new_frames = tf.topology != topology;
        let frames: Vec<String> = match (&self.fetcher, new_frames) {
            (Some(_), true) => msg
                .transforms
                .iter()
                .flat_map(|t| [t.header.frame_id.clone(), t.child_frame_id.clone()])
                .collect(),
            _ => Vec::new(),
        };
        drop(tf);
        shared.tf_arrived.notify_all();
        if let Some(fetcher) = &self.fetcher {
            for frame in frames {
                fetcher.on_frame(frame.trim_start_matches('/'));
            }
        }
    }
}

fn build_of(cfg: &Config) -> Result<Build, String> {
    Ok(Build {
        geometry: match cfg.geometry.as_str() {
            "auto" => Geometry::Auto,
            "collision" => Geometry::Collision,
            "render" => Geometry::Render,
            other => {
                return Err(format!(
                    "geometry {other:?} is not auto, collision or render"
                ))
            }
        },
        padding: cfg.padding as f32,
        mesh_mode: match cfg.mesh_mode.as_str() {
            "exact" => MeshMode::Exact,
            "hull" => MeshMode::Hull,
            other => return Err(format!("mesh_mode {other:?} is not exact or hull")),
        },
        mesh_resolution: cfg.mesh_resolution as f32,
    })
}

/// Read one USD's shapes into the scene, replacing what that source had.
fn load(shared: &Shared, source: &str, usd: &Path, namespace: &str, build: Build) {
    let started = Instant::now();
    match read_shapes(usd, namespace, build) {
        Ok(shapes) => {
            info!(usd = %usd.display(), shapes = shapes.len(), seconds = started.elapsed().as_secs_f64(), "Read the USD's shapes.");
            let mut scene = shared.scene.lock().unwrap();
            scene.sources.insert(source.to_string(), Arc::new(shapes));
            scene.generation += 1;
        }
        Err(error) => {
            tracing::error!(usd = %usd.display(), %error, "Could not read the USD; its shapes are left out.")
        }
    }
}

/// Where each shape hangs on tf, worked out again when the scene or tf's frames change.
#[derive(Default)]
pub struct Resolved {
    key: (u64, u64),
    pub shapes: Vec<Shape>,
    /// Per shape: (index into `targets`, frame -> shape).
    pub anchors: Vec<(usize, Isometry3<f64>)>,
    pub targets: Vec<FrameId>,
    pub unplaced: usize,
}

impl Resolved {
    /// Each shape on the nearest of its frames that tf knows.
    pub fn resolve(&mut self, sources: &BTreeMap<String, Arc<Vec<Shape>>>, tf: &mut TfBuffer) {
        self.shapes.clear();
        self.anchors.clear();
        self.targets.clear();
        self.unplaced = 0;
        for shape in sources.values().flat_map(|shapes| shapes.iter()) {
            let anchor = shape.anchors.iter().find_map(|(frame, pose)| {
                let id = tf.find(frame)?;
                tf.known(id).then_some((id, *pose))
            });
            let Some((frame, pose)) = anchor else {
                self.unplaced += 1;
                continue;
            };
            let target = match self.targets.iter().position(|&t| t == frame) {
                Some(index) => index,
                None => {
                    self.targets.push(frame);
                    self.targets.len() - 1
                }
            };
            self.shapes.push(shape.clone());
            self.anchors.push((target, pose));
        }
    }
}

struct Worker {
    shared: Arc<Shared>,
    output: Output<PointCloud2>,
    runtime: tokio::runtime::Handle,
    voxel_size: f32,
    tf_wait_periods: f64,
}

impl Worker {
    fn run(&self) {
        let mut filter = Filter::default();
        let mut resolved = Resolved::default();
        let mut poses: Vec<Option<Isometry3<f64>>> = Vec::new();
        let mut posed: Vec<Posed> = Vec::new();
        let mut timing = Timing::default();
        let mut newest = f64::NEG_INFINITY;
        while let Some((cloud, arrived)) = self.shared.clouds.take() {
            let stamp = seconds(&cloud.header.stamp);
            if stamp < newest {
                timing.stale += 1;
                continue;
            }
            newest = stamp;
            let layout = match Layout::of(&cloud) {
                Ok(layout) => layout,
                Err(error) => {
                    warn_throttled!(
                        Duration::from_secs(5),
                        error,
                        "Unreadable cloud, dropped it."
                    );
                    continue;
                }
            };
            // Passing a cloud on unfiltered would put the body in it.
            if self.shared.scene.lock().unwrap().sources.is_empty() {
                warn_throttled!(
                    Duration::from_secs(5),
                    "No USD read yet, dropping clouds until one is."
                );
                timing.no_usd += 1;
                continue;
            }
            let started = Instant::now();
            let Some(waited) = self.pose(&cloud, stamp, arrived, &mut resolved, &mut poses) else {
                timing.no_tf += 1;
                continue;
            };
            posed.clear();
            for (index, (shape, (target, frame_from_shape))) in
                resolved.shapes.iter().zip(&resolved.anchors).enumerate()
            {
                if let Some(cloud_from_frame) = poses[*target] {
                    posed.push(Posed::new(
                        index,
                        shape,
                        &(cloud_from_frame * frame_from_shape),
                    ));
                }
            }
            if posed.is_empty() {
                warn_throttled!(Duration::from_secs(5), frame = %cloud.header.frame_id, "tf places none of the USD's shapes in the cloud's frame yet, dropping clouds until it does.");
                timing.no_tf += 1;
                continue;
            }
            let posed_at = Instant::now();
            let filtered = filter.apply(
                &cloud,
                &layout,
                &resolved.shapes,
                &posed,
                bound_of(&posed),
                self.voxel_size,
            );
            let filtered_at = Instant::now();
            if let Err(error) = self.runtime.block_on(self.output.publish(&filtered)) {
                warn_throttled!(Duration::from_secs(5), %error, "Could not publish a cloud.");
            }
            timing.record(
                [waited, posed_at - started - waited, filtered_at - posed_at],
                (
                    layout.count,
                    filtered.width as usize,
                    posed.len(),
                    resolved.unplaced,
                ),
                self.shared.clouds.dropped.swap(0, Ordering::Relaxed),
            );
        }
    }

    /// Every placed shape's frame in the cloud's frame at its stamp, waiting for tf when it is
    /// behind; None when tf never gets there in time. Returns how long it waited.
    fn pose(
        &self,
        cloud: &PointCloud2,
        stamp: f64,
        arrived: Instant,
        resolved: &mut Resolved,
        poses: &mut Vec<Option<Isometry3<f64>>>,
    ) -> Option<Duration> {
        let started = Instant::now();
        let mut tf = self.shared.tf.lock().unwrap();
        let frame = tf.id(&cloud.header.frame_id);
        loop {
            let scene = self.shared.scene.lock().unwrap();
            if resolved.key != (scene.generation, tf.topology) {
                resolved.resolve(&scene.sources, &mut tf);
                resolved.key = (scene.generation, tf.topology);
            }
            drop(scene);
            match tf.poses(frame, &resolved.targets, stamp, poses) {
                Ok(()) => {
                    tf.keep_from(stamp);
                    return Some(started.elapsed());
                }
                Err(At::Later) => {
                    let period = tf.slowest_period(frame, &resolved.targets)?;
                    let deadline = arrived + Duration::from_secs_f64(period * self.tf_wait_periods);
                    let left = deadline.checked_duration_since(Instant::now())?;
                    tf = self.shared.tf_arrived.wait_timeout(tf, left).unwrap().0;
                }
                Err(_) => return None,
            }
        }
    }
}

fn seconds(stamp: &Time) -> f64 {
    stamp.sec as f64 + stamp.nsec as f64 * 1e-9
}

/// Rolling timing, logged every few seconds so the latency is visible live.
#[derive(Default)]
struct Timing {
    /// Per cloud: waiting for tf, posing, filtering.
    clouds: Vec<[Duration; 3]>,
    /// Points in, points out, shapes posed, shapes tf does not place.
    counts: (usize, usize, usize, usize),
    dropped_busy: usize,
    stale: usize,
    no_tf: usize,
    no_usd: usize,
    since: Option<Instant>,
}

impl Timing {
    fn record(
        &mut self,
        stages: [Duration; 3],
        counts: (usize, usize, usize, usize),
        dropped: usize,
    ) {
        let since = *self.since.get_or_insert_with(Instant::now);
        self.clouds.push(stages);
        self.counts = counts;
        self.dropped_busy += dropped;
        let elapsed = since.elapsed();
        if elapsed < TIMING_REPORT_EVERY {
            return;
        }
        let median_ms = |stage: usize| {
            let mut ms: Vec<f64> = self
                .clouds
                .iter()
                .map(|c| c[stage].as_secs_f64() * 1000.0)
                .collect();
            ms.sort_by(f64::total_cmp);
            ms[ms.len() / 2]
        };
        let (points_in, points_out, shapes, unplaced) = self.counts;
        info!(
            clouds_per_s = self.clouds.len() as f64 / elapsed.as_secs_f64(),
            tf_wait_ms = median_ms(0),
            pose_ms = median_ms(1),
            filter_ms = median_ms(2),
            points_in,
            points_out,
            shapes,
            unplaced,
            dropped_busy = self.dropped_busy,
            dropped_stale = self.stale,
            dropped_no_tf = self.no_tf,
            dropped_no_usd = self.no_usd,
            "usd_point_clear timing (median ms per cloud over the window)",
        );
        *self = Timing {
            since: Some(Instant::now()),
            ..Timing::default()
        };
    }
}
