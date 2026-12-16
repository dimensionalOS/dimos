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

//! A simulated Unitree L1 (SimL1): rays in random directions over its upper hemisphere each period, their hits kept as a voxel map in the odometry frame of the robot it rides, cropped around it, sent as the real one sends it.

use std::collections::BTreeSet;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

use ciborium::Value;
use dimos_module::lcm_msgs::sensor_msgs::PointCloud2;
use dimos_module::{native_config, rpc_methods, Frames, Input, Module, Output, RpcInbox};
use sim2_world::lcm_msgs::world_msgs::WorldObservations;
use sim2_world::WorldMirror;
use tokio::runtime::Handle;

use crate::numpy_random::NumpyRandom;
use sim2_livox::clock::{OnTime, Ticks};
use sim2_livox::math::{add, mul_mat_vec, scale, scipy_matrix, Mat3, Vec3};
use sim2_livox::messages;
use sim2_livox::scene::RayWorld;
use sim2_livox::shaped::{world_shapes, Started};
use sim2_livox::shapes::Shapes;
use sim2_livox::view::View;

/// dimos.mapping.voxels.keys: three 21-bit biased indices, x highest, so keys sort as (x, y, z).
const FIELD_BITS: u32 = 21;
const KEY_OFFSET: i64 = 1 << (FIELD_BITS - 1);
const FIELD_MASK: i64 = (1 << FIELD_BITS) - 1;

fn pack(index: [i64; 3]) -> i64 {
    let [x, y, z] = index.map(|i| i + KEY_OFFSET);
    (x << (2 * FIELD_BITS)) | (y << FIELD_BITS) | z
}

fn unpack(key: i64) -> [i64; 3] {
    [
        key >> (2 * FIELD_BITS),
        (key >> FIELD_BITS) & FIELD_MASK,
        key & FIELD_MASK,
    ]
    .map(|i| i - KEY_OFFSET)
}

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// The tf role of its USD whose frame it casts from.
    lidar_role: String,
    /// Seconds between voxel maps sent.
    #[validate(range(exclusive_min = 0.0))]
    period: f64,
    #[validate(range(min = 0.0))]
    stamp_tolerance: f64,
    /// Rays a period: the L1's point rate times the period.
    #[validate(range(min = 1))]
    rays: usize,
    #[validate(range(exclusive_min = 0.0))]
    max_range: f64,
    /// The map's voxel size, half width in cells each side of the robot, and the band of heights it keeps (relative to the robot's odometry frame).
    #[validate(range(exclusive_min = 0.0))]
    cell: f64,
    half_width_cells: i64,
    z_range: [f64; 2],
    geom_groups: Vec<i32>,
    /// Seeds the random ray directions as numpy's default_rng does.
    seed: u64,
}

#[derive(Module)]
#[module(traits(dimos_module::tf::TF_MODULE, dimos_hardware_loader::HARDWARE_MODULE), teardown = stop)]
pub struct L1Sim {
    #[input(decode = WorldObservations::decode, handler = on_world)]
    world_observations: Input<WorldObservations>,
    #[output(encode = PointCloud2::encode)]
    lidar: Output<PointCloud2>,
    #[frames]
    frames: Frames,
    #[config]
    config: Config,
    #[rpc]
    rpc: RpcInbox,
    world: Arc<Mutex<WorldMirror>>,
    /// Its rider's odometry frame and world -> odom, as the wrapper read them from the world's USD.
    odometry: Option<(String, Rigid)>,
    started: Started,
    stopping: Arc<AtomicBool>,
}

fn locked(world: &Mutex<WorldMirror>) -> MutexGuard<'_, WorldMirror> {
    world
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[rpc_methods]
impl L1Sim {
    /// The world's snapshot() (what a frame it sent before this listened said), its rider's odometry frame, and world -> odom (row-major 4x4).
    async fn load_world(
        &mut self,
        snapshot: Value,
        odom_frame: String,
        odom_from_world: [f64; 16],
    ) -> Result<(), String> {
        locked(&self.world).load_snapshot(&snapshot)?;
        let m = odom_from_world;
        let rotation = [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]];
        self.odometry = Some((odom_frame, (rotation, [m[3], m[7], m[11]])));
        self.start_once_shaped();
        Ok(())
    }
}

impl L1Sim {
    async fn on_world(&mut self, message: WorldObservations) {
        if locked(&self.world).apply(&message) {
            self.start_once_shaped();
        }
    }

    async fn stop(&mut self) {
        self.stopping.store(true, Ordering::Relaxed);
    }

    fn start_once_shaped(&mut self) {
        let (Some(path), Some(odometry)) =
            (world_shapes(&locked(&self.world)), self.odometry.clone())
        else {
            return;
        };
        if !self.started.begin() {
            return;
        }
        let Some(frame) = self.frames.get(&self.config.lidar_role).map(str::to_string) else {
            tracing::error!(role = %self.config.lidar_role, "no tf role for the lidar");
            std::process::exit(1)
        };
        let run = Run {
            config: self.config.clone(),
            frame,
            odometry,
            world: Arc::clone(&self.world),
            stopping: Arc::clone(&self.stopping),
            handle: Handle::current(),
            lidar: self.lidar.clone(),
        };
        std::thread::spawn(move || {
            if let Err(error) = run.map(&path) {
                tracing::error!(%error, "the L1 stopped");
                std::process::exit(1)
            }
        });
    }
}

struct Run {
    config: Config,
    frame: String,
    odometry: (String, Rigid),
    world: Arc<Mutex<WorldMirror>>,
    stopping: Arc<AtomicBool>,
    handle: Handle,
    lidar: Output<PointCloud2>,
}

/// The L1's map as it grows, in the odometry frame of the robot it rides.
struct Voxels {
    random: NumpyRandom,
    cells: BTreeSet<i64>,
}

/// A rigid transform: rotation then translation.
type Rigid = (Mat3, Vec3);

fn moved(transform: &Rigid, point: Vec3) -> Vec3 {
    add(mul_mat_vec(&transform.0, point), transform.1)
}

impl Run {
    fn map(&self, path: &Path) -> Result<(), String> {
        let config = &self.config;
        let shapes = Arc::new(Shapes::read(path)?);
        let mut view = View::new(shapes);
        view.update(&locked(&self.world));
        let site = view.frame(&self.frame)?;
        let rider = view.owner(&self.frame)?;
        // The real L1's voxel map has no returns off the robot it rides.
        let blind = view.blind(
            Some(&self.frame),
            &rider.iter().cloned().collect::<Vec<_>>(),
        )?;
        let world = RayWorld::new(&view, &config.geom_groups, &blind)?;
        let (odom_frame, from_world) = &self.odometry;
        let mut voxels = Voxels {
            random: NumpyRandom::new(config.seed),
            cells: BTreeSet::new(),
        };
        let mut on_time = OnTime::new("lidar", &self.frame);
        let mut ticks = Ticks::new(1.0 / config.period);
        while !self.stopping.load(Ordering::Relaxed) {
            ticks.wait();
            let center = {
                let mirror = locked(&self.world);
                view.update(&mirror);
                rider
                    .as_deref()
                    .and_then(|robot| mirror.entity(robot))
                    .and_then(|entity| entity.motion.as_ref())
                    .map(|motion| {
                        let t = motion.pose.translation.vector;
                        [t.x, t.y, t.z]
                    })
            };
            let stamp = view.time;
            let (origin, orientation) = view.pose(site);
            let points = self.scan(
                &mut voxels,
                &world,
                &view,
                (origin, scipy_matrix(orientation)),
                from_world,
                center.unwrap_or(origin),
            );
            if !on_time.check(stamp, config.stamp_tolerance) {
                continue;
            }
            let points: Vec<[f32; 3]> = points.iter().map(|p| p.map(|x| x as f32)).collect();
            let cloud = messages::cloud(odom_frame, stamp, &points, &[]);
            if let Err(error) = self.handle.block_on(self.lidar.publish(&cloud)) {
                tracing::warn!(%error, "cannot publish the map");
            }
        }
        Ok(())
    }

    /// Cast one period's rays from the sensor, add their hits, and return the map's points around `center` (world).
    fn scan(
        &self,
        voxels: &mut Voxels,
        world: &RayWorld,
        view: &View,
        sensor: (Vec3, Mat3),
        from_world: &Rigid,
        center: Vec3,
    ) -> Vec<Vec3> {
        let config = &self.config;
        let (origin, rotation) = sensor;
        let z = voxels.random.uniform(0.0, 1.0, config.rays);
        let azimuth = voxels
            .random
            .uniform(0.0, std::f64::consts::TAU, config.rays);
        let directions: Vec<Vec3> = z
            .iter()
            .zip(&azimuth)
            .map(|(&z, &azimuth)| {
                let ring = (1.0 - z * z).sqrt();
                mul_mat_vec(&rotation, [ring * azimuth.cos(), ring * azimuth.sin(), z])
            })
            .collect();
        let poses = world.poses(view);
        let hits = world
            .scene
            .cast(&poses.view(), origin, &directions, config.max_range);
        for (direction, (distance, _)) in directions.iter().zip(hits) {
            if distance <= 0.0 {
                continue;
            }
            let hit = moved(from_world, add(origin, scale(*direction, distance)));
            voxels
                .cells
                .insert(pack(hit.map(|x| (x / config.cell).floor() as i64)));
        }
        let center = moved(from_world, center);
        let low =
            [0, 1].map(|i| (center[i] / config.cell).floor() as i64 - config.half_width_cells);
        let high = low.map(|l| l + 2 * config.half_width_cells);
        let [z_low, z_high] = config.z_range;
        voxels.cells.retain(|&key| {
            let index = unpack(key);
            let height = (index[2] as f64 + 0.5) * config.cell;
            (0..2).all(|i| index[i] >= low[i] && index[i] < high[i])
                && height >= z_low
                && height <= z_high
        });
        voxels
            .cells
            .iter()
            .map(|&key| unpack(key).map(|i| (i as f64 + 0.5) * config.cell))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::{pack, unpack};

    #[test]
    fn a_voxel_key_unpacks_to_its_index() {
        for index in [[0, 0, 0], [-5, 7, -1_048_576], [1_048_575, -3, 12]] {
            assert_eq!(unpack(pack(index)), index);
        }
        // Sorted as (x, y, z).
        assert!(pack([0, 5, 5]) < pack([1, -5, -5]));
    }
}
