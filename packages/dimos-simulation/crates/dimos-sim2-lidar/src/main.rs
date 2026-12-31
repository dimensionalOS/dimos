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

//! sim2's lidar as a NativeModule: a WorldMirror kept from the changes stream, the same sweep schedule and sampling as the Python lidar, cast with no PyO3.

use dimos_module::lcm_msgs::sensor_msgs::PointCloud2;
use dimos_module::lcm_msgs::world_msgs::WorldState;
use dimos_module::{native_config, run_with_transport, Input, Module, Output};
use dimos_sim2_lidar::pattern::AiryScan;
use dimos_sim2_lidar::scene_cache::{self, LoadedScene};
use dimos_sim2_lidar::sweep::{LidarSweep, LidarSweepConfig};
use dimos_sim2_world::WorldMirror;

#[native_config]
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
    /// Farther returns than this are dropped (the Airy's detection range at its default reflectivity).
    #[validate(range(min = 0.0))]
    max_range: f64,
    /// Per-return range noise in metres; 0 casts an exact ray, for a test or a parity check.
    #[validate(range(min = 0.0))]
    range_std: f64,
    /// The noise RNG's seed, for a reproducible sweep.
    seed: i64,
    /// A sweep whose held pose is older than this (ns) is dropped rather than cast stale; raise it for a slower-posting simulator.
    #[validate(range(min = 0))]
    max_pose_gap_ns: i64,
    /// Whether to also publish the privileged world-frame truth cloud: never wire this to a lidar-inertial estimator.
    publish_truth: bool,
    /// Every keep_every-th azimuth step is cast; lower it for a denser sweep at more CPU, raise it to spare a slower machine.
    #[validate(range(min = 1))]
    keep_every: i64,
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
    #[config]
    config: Config,
    mirror: WorldMirror,
    sweep: Option<LidarSweep>,
    scene: Option<LoadedScene>,
}

impl Sim2Lidar {
    async fn setup(&mut self) {
        match scene_cache::load(&self.config.scene_cache) {
            Ok(scene) if scene.excluded_bodies != self.config.excluded_bodies => tracing::error!(
                scene_cache = %self.config.scene_cache,
                cached = ?scene.excluded_bodies,
                configured = ?self.config.excluded_bodies,
                "the scene cache leaves out other bodies than this lidar must, so it casts nothing"
            ),
            Ok(scene) => self.scene = Some(scene),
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
            range_std: self.config.range_std,
            seed: self.config.seed,
            max_pose_gap_ns: self.config.max_pose_gap_ns,
            publish_truth: self.config.publish_truth,
        };
        let pattern = Box::new(AiryScan {
            keep_every: self.config.keep_every,
        });
        match LidarSweep::new(sweep_config, pattern, self.config.sim_step_ns) {
            Ok(sweep) => self.sweep = Some(sweep),
            Err(e) => tracing::error!(error = %e, "failed to set up the lidar sweep"),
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
