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

//! A simulated scanning lidar and its IMU on a mount (LivoxSim's Mid-360, M20AirySim's Airy): each sweep cast into the world's shapes as the world's observations pose them, and the IMU read from the body it rides, each stamped with the world time it read.

use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

use dimos_module::lcm_msgs::sensor_msgs::{Imu, PointCloud2};
use dimos_module::nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};
use dimos_module::{native_config, rpc_methods, Frames, Input, Module, Output, RpcInbox};
use serde::{Deserialize, Serialize};
use sim2_ray_scene::lidar::{Lidar, Returns};
use sim2_ray_scene::pattern::Pattern;
use sim2_world_mirror::lcm_msgs::world_msgs::WorldObservations;
use sim2_world_mirror::WorldMirror;
use tokio::runtime::Handle;

use crate::clock::{OnTime, Ticks};
use crate::math::{scipy_matrix, Vec3};
use crate::messages;
use crate::scene::RayWorld;
use crate::shaped::{world_shapes, Started};
use crate::shapes::Shapes;
use crate::view::View;

/// A lidar's pattern: a spinning fan (AiryPattern) or a harmonic rosette (Mid360Pattern), its tables as the Python pattern holds them.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum PatternConfig {
    Spinning {
        elevation: Vec<f64>,
        azimuth_offset: Vec<f64>,
        azimuth_steps: u64,
    },
    Harmonic {
        point_rate: f64,
        channels: usize,
        freq_fast: f64,
        order_fast: usize,
        freq_slow: f64,
        order_slow: usize,
        m_idx: Vec<usize>,
        q_idx: Vec<usize>,
        /// Each term's complex coefficients (re, im), channels x 3 of them.
        folded: Vec<Vec<[f64; 2]>>,
    },
}

impl PatternConfig {
    fn pattern(&self) -> Result<Pattern, String> {
        Ok(match self.clone() {
            PatternConfig::Spinning {
                elevation,
                azimuth_offset,
                azimuth_steps,
            } => {
                if elevation.len() != azimuth_offset.len() || elevation.is_empty() {
                    return Err("each beam needs an elevation and an azimuth offset".into());
                }
                Pattern::Spinning {
                    elevation,
                    azimuth_offset,
                    azimuth_steps,
                }
            }
            PatternConfig::Harmonic {
                point_rate,
                channels,
                freq_fast,
                order_fast,
                freq_slow,
                order_slow,
                m_idx,
                q_idx,
                folded,
            } => {
                if m_idx.len() != folded.len()
                    || q_idx.len() != folded.len()
                    || folded
                        .iter()
                        .any(|term| term.len() != channels * Vec3::default().len())
                    || m_idx.iter().any(|&m| m > order_fast)
                    || q_idx.iter().any(|&q| q > 2 * order_slow)
                {
                    return Err("the harmonic terms do not fit the channels and orders".into());
                }
                Pattern::Harmonic {
                    point_rate,
                    channels,
                    freq_fast,
                    freq_slow,
                    order_fast,
                    order_slow,
                    m_idx,
                    q_idx,
                    folded: folded
                        .into_iter()
                        .map(|term| term.into_iter().map(|[re, im]| (re, im)).collect())
                        .collect(),
                }
            }
        })
    }
}

/// SimLidar's ReturnModel.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReturnsConfig {
    blind_range: f64,
    max_range: f64,
    noise_floor_m: f64,
    noise_per_m: f64,
    incidence_exponent: f64,
    incidence_deg: Vec<f64>,
    incidence_p_return: Vec<f64>,
}

impl ReturnsConfig {
    fn returns(&self) -> Result<Returns, String> {
        if self.incidence_deg.is_empty()
            || self.incidence_deg.len() != self.incidence_p_return.len()
        {
            return Err("each incidence needs its chance of a return".into());
        }
        Ok(Returns {
            blind_range: self.blind_range,
            max_range: self.max_range,
            noise_floor_m: self.noise_floor_m,
            noise_per_m: self.noise_per_m,
            incidence_exponent: self.incidence_exponent,
            incidence_deg: self.incidence_deg.clone(),
            incidence_p_return: self.incidence_p_return.clone(),
        })
    }
}

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// The tf roles of its USD whose frames the sweeps and the IMU samples are in.
    lidar_role: String,
    imu_role: String,
    #[validate(range(exclusive_min = 0.0))]
    rate_hz: f64,
    /// Seconds a sweep's stamp may be off wall time and still go out.
    #[validate(range(min = 0.0))]
    stamp_tolerance: f64,
    #[validate(range(exclusive_min = 0.0))]
    imu_rate_hz: f64,
    #[validate(range(min = 0.0))]
    imu_stamp_tolerance: f64,
    /// The geom groups its rays hit.
    geom_groups: Vec<i32>,
    /// Every keep_every-th point of the pattern is cast.
    #[validate(range(min = 1))]
    keep_every: usize,
    /// False: no returns off the robot it rides.
    sees_own_robot: bool,
    /// The pattern's points a sweep.
    #[validate(range(min = 1))]
    points_per_scan: usize,
    pattern: PatternConfig,
    returns: ReturnsConfig,
    /// Seeds dropout and range noise.
    seed: u64,
    /// The global index of the first point the pattern fires (SimLidar draws it from the seed).
    first_point: u64,
    /// The lens's height above the sensor frame's origin, along its z.
    lens_height: f64,
}

#[derive(Module)]
#[module(traits(dimos_module::tf::TF_MODULE, dimos_hardware_loader::HARDWARE_MODULE), teardown = stop)]
pub struct LidarSim {
    #[input(decode = WorldObservations::decode, handler = on_world)]
    world_observations: Input<WorldObservations>,
    #[output(encode = PointCloud2::encode)]
    lidar: Output<PointCloud2>,
    #[output(encode = Imu::encode)]
    imu: Output<Imu>,
    #[frames]
    frames: Frames,
    #[config]
    config: Config,
    #[rpc]
    rpc: RpcInbox,
    world: Arc<Mutex<WorldMirror>>,
    /// The entity whose body the IMU rides, and the IMU's pose on it, as the world's frame_on_body answers.
    imu_mount: ImuMount,
    started: Started,
    stopping: Arc<AtomicBool>,
}

/// The entity whose body the IMU rides and the IMU's pose on it, once the world has said.
type ImuMount = Arc<Mutex<Option<(String, Isometry3<f64>)>>>;

fn locked(world: &Mutex<WorldMirror>) -> MutexGuard<'_, WorldMirror> {
    world
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[rpc_methods]
impl LidarSim {
    /// The world's snapshot() (what a frame it sent before this listened said), and the world's frame_on_body(imu frame): the entity whose body the IMU rides and its pose on it (x, y, z, qx, qy, qz, qw).
    async fn load_world(
        &mut self,
        snapshot: ciborium::Value,
        imu_entity: String,
        imu_on_body: [f64; 7],
    ) -> Result<(), String> {
        locked(&self.world).load_snapshot(&snapshot)?;
        let [x, y, z, qx, qy, qz, qw] = imu_on_body;
        let on_body = Isometry3::from_parts(
            Translation3::new(x, y, z),
            UnitQuaternion::from_quaternion(Quaternion::new(qw, qx, qy, qz)),
        );
        *self
            .imu_mount
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) = Some((imu_entity, on_body));
        self.start_once_shaped();
        Ok(())
    }
}

impl LidarSim {
    async fn on_world(&mut self, message: WorldObservations) {
        if locked(&self.world).apply(&message) {
            self.start_once_shaped();
        }
    }

    async fn stop(&mut self) {
        self.stopping.store(true, Ordering::Relaxed);
    }

    /// Once the world names its shapes file: read it, and sweep and read the IMU from then on.
    fn start_once_shaped(&mut self) {
        let Some(path) = world_shapes(&locked(&self.world)) else {
            return;
        };
        if !self.started.begin() {
            return;
        }
        let run = Run {
            config: self.config.clone(),
            lidar_frame: role(&self.frames, &self.config.lidar_role),
            imu_frame: role(&self.frames, &self.config.imu_role),
            world: Arc::clone(&self.world),
            imu_mount: Arc::clone(&self.imu_mount),
            stopping: Arc::clone(&self.stopping),
            handle: Handle::current(),
            lidar: self.lidar.clone(),
            imu: self.imu.clone(),
        };
        std::thread::spawn(move || run.start(&path));
    }
}

/// The frame id of `role`, which the Python wrapper always declares; exits if it did not.
fn role(frames: &Frames, role: &str) -> String {
    let Some(id) = frames.get(role) else {
        tracing::error!("no tf role {role:?}");
        std::process::exit(1)
    };
    id.to_string()
}

struct Run {
    config: Config,
    lidar_frame: String,
    imu_frame: String,
    world: Arc<Mutex<WorldMirror>>,
    imu_mount: ImuMount,
    stopping: Arc<AtomicBool>,
    handle: Handle,
    lidar: Output<PointCloud2>,
    imu: Output<Imu>,
}

impl Run {
    fn start(self, path: &Path) {
        let shapes = match Shapes::read(path) {
            Ok(shapes) => Arc::new(shapes),
            Err(error) => {
                tracing::error!(%error, "cannot read the world's shapes");
                std::process::exit(1)
            }
        };
        tracing::info!(path = %path.display(), "read the world's shapes");
        let run = Arc::new(self);
        let imu = Arc::clone(&run);
        std::thread::spawn(move || imu.read_imu());
        if let Err(error) = run.sweep(shapes) {
            tracing::error!(%error, "the lidar stopped");
            std::process::exit(1)
        }
    }

    fn sweep(&self, shapes: Arc<Shapes>) -> Result<(), String> {
        let config = &self.config;
        let mut view = View::new(shapes);
        view.update(&locked(&self.world));
        let site = view.frame(&self.lidar_frame)?;
        let blind_to: Vec<String> = if config.sees_own_robot {
            Vec::new()
        } else {
            view.owner(&self.lidar_frame)?.into_iter().collect()
        };
        let blind = view.blind(Some(&self.lidar_frame), &blind_to)?;
        let world = RayWorld::new(&view, &config.geom_groups, &blind)?;
        let mut lidar = Lidar::new(
            config.pattern.pattern()?,
            config.returns.returns()?,
            config.seed,
            config.first_point,
            config.lens_height,
        );
        let mut on_time = OnTime::new("lidar", &self.lidar_frame);
        let mut ticks = Ticks::new(config.rate_hz);
        while !self.stopping.load(Ordering::Relaxed) {
            ticks.wait();
            view.update(&locked(&self.world));
            let stamp = view.time;
            let (origin, orientation) = view.pose(site);
            let poses = world.poses(&view);
            let points = lidar.sweep(
                &world.scene,
                &poses.view(),
                origin,
                &scipy_matrix(orientation),
                config.points_per_scan,
                config.keep_every,
            );
            if !on_time.check(stamp, config.stamp_tolerance) {
                continue;
            }
            let cloud = messages::cloud(&self.lidar_frame, stamp, &points, &["offset_time"]);
            if let Err(error) = self.handle.block_on(self.lidar.publish(&cloud)) {
                tracing::warn!(%error, "cannot publish the sweep");
            }
        }
        Ok(())
    }

    fn read_imu(&self) {
        let config = &self.config;
        let mut on_time = OnTime::new("imu", &self.imu_frame);
        let mut ticks = Ticks::new(config.imu_rate_hz);
        while !self.stopping.load(Ordering::Relaxed) {
            ticks.wait();
            let mount = self
                .imu_mount
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner())
                .clone();
            // Until the wrapper has asked the world which body the IMU rides.
            let Some((entity, on_body)) = mount else {
                continue;
            };
            let (stamp, reading) = {
                let world = locked(&self.world);
                (world.time(), world.imu_reading(&entity, &on_body))
            };
            if !on_time.check(stamp, config.imu_stamp_tolerance) {
                continue;
            }
            let Some(reading) = reading else {
                continue;
            };
            let (g, a, q) = (
                reading.angular_velocity,
                reading.linear_acceleration,
                reading.orientation,
            );
            let message = messages::imu(
                &self.imu_frame,
                stamp,
                [g.x, g.y, g.z],
                [a.x, a.y, a.z],
                [q.w, q.i, q.j, q.k],
            );
            if let Err(error) = self.handle.block_on(self.imu.publish(&message)) {
                tracing::warn!(%error, "cannot publish the IMU sample");
            }
        }
    }
}
