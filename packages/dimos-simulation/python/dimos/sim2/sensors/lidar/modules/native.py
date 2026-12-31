# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""dimos-sim2-lidar as a NativeModule: a Rust WorldMirror kept from the changes stream, the same sweep schedule and sampling as SimLidarModule, cast with no PyO3. Behind a blueprint choice beside the Python lidar path (see m20_sim2.py's M20LidarBackend) until it is verified to match the production scene."""

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.world_msgs.WorldState import WorldState


class Sim2LidarNativeConfig(NativeModuleConfig):
    source_dir: str | None = "packages/dimos-simulation/crates/dimos-sim2-lidar"
    executable: str = "result/bin/sim2_lidar"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-sim2-lidar"
    stdin_config: bool = True

    # The Airy's own tf frame (not the robot root): what casts the sweep and what the raw cloud is stamped in.
    frame_id: str
    # The world-registered truth cloud's frame; rename for a stack whose world frame is called otherwise (e.g. map).
    world_frame_id: str = "world"
    # Sweeps a second; the Airy's native rate.
    scan_hz: float
    # The rate the body's pose is held at within a sweep; raise it to match a faster controller step.
    motion_hz: float
    # Nearer returns than this are dropped (the Airy's blind range).
    min_range: float
    # Farther returns than this are dropped; the native sweep has no reflectivity falloff model yet, so pass the sensor's raw max_range (not a reflectivity-derived detection_range).
    max_range: float
    # Per-return range noise in metres; 0 casts an exact ray, for a test or a parity check against the Python lidar.
    range_std: float = 0.0
    # The noise RNG's seed, for a reproducible sweep.
    seed: int = 0
    # A sweep whose held pose is older than this (ns) is dropped rather than cast stale; raise it for a slower-posting simulator.
    max_pose_gap_ns: int = 10_000_000
    # Whether to also publish the privileged world-frame truth cloud: never wire this to a lidar-inertial estimator.
    publish_truth: bool = False
    # Every keep_every-th azimuth step is cast; lower it for a denser sweep at more CPU, raise it to spare a slower machine.
    keep_every: int = 1
    # The simulator's step in nanoseconds: a sample's sequence counts its steps, so this must match the simulator's dt_ns.
    sim_step_ns: int
    # Where scene_export.export_scene_cache (Python) wrote this scene's cast geoms.
    scene_cache: str


class Sim2LidarNative(NativeModule):
    """Subscribes to the sim's changes stream (world) and publishes the same lidar and pointcloud streams SimLidarModule does."""

    config: Sim2LidarNativeConfig
    world: In[WorldState]
    lidar: Out[PointCloud2]
    pointcloud: Out[PointCloud2]
