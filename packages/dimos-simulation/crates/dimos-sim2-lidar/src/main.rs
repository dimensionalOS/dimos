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

//! sim2's lidar as a NativeModule: a WorldMirror kept from the changes stream, a sweep schedule and sampling per its scan pattern, cast on Embree with no PyO3.

use dimos_module::lcm_msgs::sensor_msgs::PointCloud2;
use dimos_module::lcm_msgs::std_msgs::Bool;
use dimos_module::lcm_msgs::world_msgs::WorldState;
use dimos_module::{native_config, run_with_transport, Input, Module, Output};
use dimos_sim2_lidar::pattern::{AiryScan, Mid360Scan, ScanPattern, UniformScan};
use dimos_sim2_lidar::response::ResponseModel;
use dimos_sim2_lidar::scene_cache::{self, LoadedScene};
use dimos_sim2_lidar::sweep::{LidarSweep, LidarSweepConfig};
use dimos_sim2_world::WorldMirror;
use validator::ValidationError;

/// incidence_deg and incidence_p_return must pair up as numpy.interp's knots: equal length, at least one, and sorted.
fn incidence_table_is_valid(cfg: &Config) -> Result<(), ValidationError> {
    let degrees = &cfg.incidence_deg;
    if degrees.is_empty() || degrees.len() != cfg.incidence_p_return.len() {
        return Err(ValidationError::new(
            "incidence_deg must pair 1:1 with incidence_p_return, both non-empty",
        ));
    }
    if degrees.windows(2).any(|w| w[0] > w[1]) {
        return Err(ValidationError::new(
            "incidence_deg must be sorted ascending",
        ));
    }
    Ok(())
}

#[native_config]
#[validate(schema(function = incidence_table_is_valid))]
struct Config {
    /// The Airy's own tf frame (not the robot root): what casts the sweep and what the raw cloud is stamped in.
    lidar_frame: String,
    /// The world-registered truth cloud's frame; rename for a stack whose world frame is called otherwise (e.g. map).
    world_frame_id: String,
    /// Sweeps a second; the Airy's native rate.
    #[validate(range(min = 0.0001))]
    scan_hz: f64,
    /// The rate the body's pose is held at within a sweep; raise it to match a faster controller step.
    #[validate(range(min = 0.0001))]
    motion_hz: f64,
    /// Nearer returns than this are dropped (the Airy's blind range).
    #[validate(range(min = 0.0))]
    min_range: f64,
    /// Farther returns than this are dropped outright; the reflectivity-scaled detection range below can only be nearer.
    #[validate(range(min = 0.0))]
    max_range: f64,
    /// The noise RNG's seed, for a reproducible sweep.
    seed: i64,
    /// Range noise (metres) at zero range; the Airy's datasheet noise floor (0 for an exact ray, e.g. a parity check).
    #[validate(range(min = 0.0))]
    noise_floor_m: f64,
    /// Range noise (metres) added per metre of range.
    #[validate(range(min = 0.0))]
    noise_per_m: f64,
    /// How steeply range noise grows as a ray grazes a surface; 1 for a plain 1/cos falloff.
    #[validate(range(min = 0.0))]
    incidence_exponent: f64,
    /// The grazing incidence cosine below which range noise stops growing; raise it to calm grazing returns.
    #[validate(range(exclusive_min = 0.0))]
    min_cos_incidence: f64,
    /// Incidence angles (degrees) a return's keep probability is interpolated over; must match incidence_p_return's length.
    incidence_deg: Vec<f64>,
    /// Each incidence_deg angle's probability a hit still returns (datasheet grazing dropout); 1.0 throughout disables it.
    incidence_p_return: Vec<f64>,
    /// The range (m) a target of reference_reflectivity returns at; raise with default_reflectivity for a brighter scene, or set to max_range with reference_reflectivity == default_reflectivity to disable reflectivity scaling.
    #[validate(range(min = 0.0))]
    reference_range_m: f64,
    /// The reflectivity reference_range_m was measured at (the datasheet's target, usually 0.1).
    #[validate(range(exclusive_min = 0.0))]
    reference_reflectivity: f64,
    /// The reflectivity of surfaces the scene gives none; raise for a brighter scene (concrete/asphalt/painted walls are 0.1-0.4 at 905 nm).
    #[validate(range(exclusive_min = 0.0))]
    default_reflectivity: f64,
    /// A sweep whose held pose is older than this (ns) is dropped rather than cast stale; raise it for a slower-posting simulator.
    #[validate(range(min = 0))]
    max_pose_gap_ns: i64,
    /// Whether to also publish the privileged world-frame truth cloud: never wire this to a lidar-inertial estimator.
    publish_truth: bool,
    /// Which scan pattern this lidar fires: "airy" (the RoboSense Airy's beam table), "mid360" (a Livox Mid-360's fitted Fourier pattern, the mid360_* fields) or "uniform" (a plain test pattern, the uniform_* fields).
    pattern: String,
    /// Every keep_every-th azimuth step (airy) or group of four firings (mid360) is cast; lower it for a denser sweep at more CPU, raise it to spare a slower machine.
    #[validate(range(min = 1))]
    keep_every: i64,
    /// The uniform pattern's rays a sweep.
    #[validate(range(min = 1))]
    uniform_rays_per_scan: i64,
    /// The elevations (radians) the uniform pattern's rays cycle through.
    uniform_elevations: Vec<f64>,
    /// The Airy's beam table: each beam's elevation and azimuth offset (radians), its azimuth steps a turn and turns a second.
    airy_elevation: Vec<f64>,
    airy_azimuth_offset: Vec<f64>,
    airy_azimuth_steps: i64,
    airy_frame_rate: f64,
    /// The Mid-360 pattern's firings a second, and its channels, fired round-robin.
    mid360_point_rate: f64,
    mid360_channels: i64,
    /// The Mid-360 pattern's fast (azimuth) and slow (elevation) rotor frequencies (Hz).
    mid360_freq_fast: f64,
    mid360_freq_slow: f64,
    /// Each Mid-360 harmonic's fast and slow rotor order.
    mid360_fast_orders: Vec<i64>,
    mid360_slow_orders: Vec<i64>,
    /// Each Mid-360 harmonic's complex coefficients for its four channels' x, y, z (12 a harmonic, row-major), real and imaginary parts.
    mid360_coefs_re: Vec<f64>,
    mid360_coefs_im: Vec<f64>,
    /// The simulator's step in nanoseconds: a sample's sequence counts its steps, so this must match the simulator's dt_ns.
    #[validate(range(min = 1))]
    sim_step_ns: i64,
    /// Where scene_export.export_scene_cache (Python) wrote this scene's cast geoms.
    scene_cache: String,
    /// The bodies the scene must leave out (the lidar's housing, its robot's links); a cache exported with others is refused.
    excluded_bodies: Vec<String>,
}

#[derive(Module)]
#[module(setup = setup)]
struct Sim2Lidar {
    #[input(decode = WorldState::decode, handler = on_world)]
    world: Input<WorldState>,
    #[output(encode = PointCloud2::encode)]
    lidar: Output<PointCloud2>,
    #[output(encode = PointCloud2::encode)]
    pointcloud: Output<PointCloud2>,
    /// Sent once, after setup: whether the scene cache loaded, so the world can start once every sensor can publish.
    #[output(encode = Bool::encode)]
    lidar_loaded: Output<Bool>,
    #[config]
    config: Config,
    mirror: WorldMirror,
    sweep: Option<LidarSweep>,
    scene: Option<LoadedScene>,
    /// Whether the first sweep has logged, so the startup trace stays to one line.
    logged_first_sweep: bool,
}

impl Sim2Lidar {
    async fn setup(&mut self) {
        self.load();
        let loaded = Bool {
            data: self.scene.is_some() && self.sweep.is_some(),
        };
        if let Err(e) = self.lidar_loaded.publish_once_heard(&loaded) {
            tracing::error!(error = %e, "could not say whether the lidar loaded its scene");
        }
    }

    /// Loads the scene cache and builds the sweep; either is left None (with an error logged) when it cannot be.
    fn load(&mut self) {
        let started = std::time::Instant::now();
        match scene_cache::load(&self.config.scene_cache) {
            Ok(scene) if scene.excluded_bodies != self.config.excluded_bodies => tracing::error!(
                scene_cache = %self.config.scene_cache,
                cached = ?scene.excluded_bodies,
                configured = ?self.config.excluded_bodies,
                "the scene cache leaves out other bodies than this lidar must, so it casts nothing"
            ),
            Ok(scene) => {
                tracing::info!(scene_cache = %self.config.scene_cache, seconds = started.elapsed().as_secs_f64(), "scene cache loaded");
                self.scene = Some(scene)
            }
            Err(e) => {
                tracing::error!(scene_cache = %self.config.scene_cache, error = %e, "failed to load the lidar's scene cache")
            }
        }
        let sweep_config = LidarSweepConfig {
            frame_id: self.config.lidar_frame.clone(),
            world_frame_id: self.config.world_frame_id.clone(),
            scan_hz: self.config.scan_hz,
            motion_hz: self.config.motion_hz,
            min_range: self.config.min_range,
            max_range: self.config.max_range,
            seed: self.config.seed,
            max_pose_gap_ns: self.config.max_pose_gap_ns,
            publish_truth: self.config.publish_truth,
            response: ResponseModel {
                noise_floor_m: self.config.noise_floor_m,
                noise_per_m: self.config.noise_per_m,
                incidence_exponent: self.config.incidence_exponent,
                min_cos_incidence: self.config.min_cos_incidence,
                incidence_deg: self.config.incidence_deg.clone(),
                incidence_p_return: self.config.incidence_p_return.clone(),
                reference_range_m: self.config.reference_range_m,
                reference_reflectivity: self.config.reference_reflectivity,
                default_reflectivity: self.config.default_reflectivity,
            },
        };
        let pattern = match self.scan_pattern() {
            Ok(pattern) => pattern,
            Err(e) => {
                tracing::error!(error = %e, "failed to set up the lidar's scan pattern");
                return;
            }
        };
        match LidarSweep::new(sweep_config, pattern, self.config.sim_step_ns) {
            Ok(sweep) => self.sweep = Some(sweep),
            Err(e) => tracing::error!(error = %e, "failed to set up the lidar sweep"),
        }
    }

    fn scan_pattern(&self) -> Result<Box<dyn ScanPattern + Send>, String> {
        let config = &self.config;
        match config.pattern.as_str() {
            "airy" => Ok(Box::new(
                AiryScan {
                    keep_every: config.keep_every,
                    elevation: config.airy_elevation.clone(),
                    azimuth_offset: config.airy_azimuth_offset.clone(),
                    azimuth_steps: config.airy_azimuth_steps,
                    frame_rate: config.airy_frame_rate,
                }
                .validated()?,
            )),
            "uniform" if config.uniform_elevations.is_empty() => {
                Err("the uniform pattern needs at least one elevation".into())
            }
            "uniform" => Ok(Box::new(UniformScan {
                rays_per_scan: config.uniform_rays_per_scan as usize,
                elevations: config.uniform_elevations.clone(),
            })),
            "mid360" if config.mid360_fast_orders.len() != config.mid360_slow_orders.len() => {
                Err("each Mid-360 harmonic needs a fast and a slow order".into())
            }
            "mid360" => Ok(Box::new(
                Mid360Scan {
                    point_rate: config.mid360_point_rate,
                    channels: config.mid360_channels,
                    freq_fast: config.mid360_freq_fast,
                    freq_slow: config.mid360_freq_slow,
                    harmonics: config
                        .mid360_fast_orders
                        .iter()
                        .copied()
                        .zip(config.mid360_slow_orders.iter().copied())
                        .collect(),
                    coefs_re: config.mid360_coefs_re.clone(),
                    coefs_im: config.mid360_coefs_im.clone(),
                    keep_every: config.keep_every,
                }
                .validated()?,
            )),
            other => Err(format!(
                "unknown scan pattern {other:?}: expected airy, mid360 or uniform"
            )),
        }
    }

    async fn on_world(&mut self, msg: WorldState) {
        let current = match self.mirror.apply(msg) {
            Ok(Some(state)) => state,
            Ok(None) => return,
            Err(e) => {
                tracing::warn!(error = %e, "dropped an invalid world state");
                return;
            }
        };
        let (Some(sweep), Some(scene)) = (self.sweep.as_mut(), self.scene.as_ref()) else {
            return;
        };
        let start = match sweep.due(&current) {
            Ok(Some(start)) => start,
            Ok(None) => return,
            Err(e) => {
                tracing::warn!(error = %e, "lidar sweep scheduling failed");
                return;
            }
        };
        match sweep.cast(start, scene) {
            Ok(Some((raw, world))) => {
                if !self.logged_first_sweep {
                    self.logged_first_sweep = true;
                    tracing::info!(points = raw.width, "first sweep cast");
                }
                if let Err(e) = self.lidar.publish(&raw).await {
                    tracing::warn!(error = %e, "publishing the lidar cloud failed");
                }
                if let Some(world) = world {
                    if let Err(e) = self.pointcloud.publish(&world).await {
                        tracing::warn!(error = %e, "publishing the truth cloud failed");
                    }
                }
            }
            Ok(None) => {}
            Err(e) => tracing::warn!(error = %e, "lidar sweep cast failed"),
        }
    }
}

#[tokio::main]
async fn main() {
    run_with_transport::<Sim2Lidar>().await;
}
