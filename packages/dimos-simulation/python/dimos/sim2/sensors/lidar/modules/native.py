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

"""dimos-sim2-lidar as a NativeModule: a Rust WorldMirror kept from the changes stream, the same sweep schedule and sampling as SimLidarModule, cast with no PyO3."""

from typing import Any

from pydantic import Field

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import when_scene_modules_started
from dimos.sim2.devices import meeting
from dimos.sim2.protocols.devices import SimulatedWorldSpec
from dimos.sim2.sensors.lidar.raycasters.scene_export import export_scene_cache
from dimos.simulation.sim_world.body import COLLISION_GROUP, SCENE_VISUAL_GROUP
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class Sim2LidarNativeConfig(NativeModuleConfig):
    source_dir: str | None = "packages/dimos-simulation/crates/dimos-sim2-lidar"
    executable: str = "result/bin/sim2_lidar"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-sim2-lidar"
    stdin_config: bool = True

    # The Airy's own tf frame (not the robot root): what casts the sweep and what the raw cloud is stamped in.
    lidar_frame: str
    # The world-registered truth cloud's frame; rename for a stack whose world frame is called otherwise (e.g. map).
    world_frame_id: str = "world"
    # Sweeps a second; the Airy's native rate.
    scan_hz: float
    # The rate the body's pose is held at within a sweep; raise it to match a faster controller step.
    motion_hz: float
    # Nearer returns than this are dropped (the Airy's blind range).
    min_range: float
    # Farther returns than this are dropped outright; the reflectivity-scaled detection range below can only be nearer.
    max_range: float
    # The noise RNG's seed, for a reproducible sweep.
    seed: int = 0
    # Range noise (m) at zero range; 0 for an exact ray, e.g. a parity check against the Python lidar.
    noise_floor_m: float
    # Range noise (m) added per metre of range.
    noise_per_m: float
    # How steeply range noise grows as a ray grazes a surface; 1 for a plain 1/cos falloff.
    incidence_exponent: float
    # The grazing incidence cosine below which range noise stops growing; raise it to calm grazing returns.
    min_cos_incidence: float = 0.05
    # Incidence angles (degrees) a return's keep probability is interpolated over; must match incidence_p_return's length.
    incidence_deg: tuple[float, ...]
    # Each incidence_deg angle's probability a hit still returns (datasheet grazing dropout); all 1.0 disables it.
    incidence_p_return: tuple[float, ...]
    # The range (m) a target of reference_reflectivity returns at; pair with default_reflectivity for a brighter scene, or set equal to max_range with reference_reflectivity == default_reflectivity to disable reflectivity scaling (dimos.sim2.sensors.lidar.returns.response_fields does this for a ReturnModel whose own reference_range_m is None).
    reference_range_m: float
    # The reflectivity reference_range_m was measured at (the datasheet's target, usually 0.1).
    reference_reflectivity: float
    # The reflectivity of surfaces the scene gives none; raise for a brighter scene (concrete/asphalt/painted walls are 0.1-0.4 at 905 nm).
    default_reflectivity: float
    # A sweep whose held pose is older than this (ns) is dropped rather than cast stale; raise it for a slower-posting simulator.
    max_pose_gap_ns: int = 10_000_000
    # Whether to also publish the privileged world-frame truth cloud: never wire this to a lidar-inertial estimator.
    publish_truth: bool = False
    # Every keep_every-th azimuth step is cast; lower it for a denser sweep at more CPU, raise it to spare a slower machine.
    keep_every: int = 1
    # The simulator's step in nanoseconds: a sample's sequence counts its steps, so this must match the simulator's dt_ns.
    sim_step_ns: int
    # A scene_export.export_scene_cache file to cast on; empty: exported at start from the simulator's own world, as SimLidarModule reads it.
    scene_cache: str = ""
    # The bodies the scene leaves out: the lidar's housing and its robot's links (a real Airy's cloud has the body cut out).
    excluded_bodies: tuple[str, ...] = ()
    # Cast export_scene_cache's colliders instead of its optical surfaces, as RaycastConfig.collider_cast does; Python-only (excluded from the stdin JSON), since it only picks a cast_group before exporting.
    collider_cast: bool = Field(default=False, exclude=True)


class Sim2LidarNative(NativeModule):
    """Subscribes to the sim's changes stream (world) and publishes the same lidar and pointcloud streams SimLidarModule does."""

    config: Sim2LidarNativeConfig
    world: In[WorldState]
    lidar: Out[PointCloud2]
    pointcloud: Out[PointCloud2]

    @rpc
    def start(self) -> None:
        if self.config.scene_cache:
            super().start()
            return
        # The simulator's world exists only once it has started, so the process launches from there.
        Module.start(self)
        when_scene_modules_started(self, self._launch_on_world, self._fail)

    def _launch_on_world(self, modules: list[Any]) -> None:
        try:
            worlds = meeting(SimulatedWorldSpec, modules)
            if len(worlds) != 1:
                raise ValueError(f"a native lidar casts one simulator's world, found {len(worlds)}")
            scene = UsdModel.from_layer(worlds[0].get_world_usd())
            excluded = self.config.excluded_bodies
            if self.config.lidar_frame not in excluded:
                excluded = (*excluded, self.config.lidar_frame)
                self.config.excluded_bodies = excluded
            cast_group = COLLISION_GROUP if self.config.collider_cast else SCENE_VISUAL_GROUP
            self.config.scene_cache = str(
                export_scene_cache(scene, excluded, cast_group=cast_group)
            )
            # NativeModule.start would start Module again, so its launch steps run here.
            self._prepare_native()
            topics = self._collect_topics()
            self._launch(self._argv(topics), self._stdin_blob(topics))
        except Exception as error:
            self._fail(error)

    def _fail(self, error: BaseException) -> None:
        logger.error("Native lidar failed to start", error=repr(error), exc_info=True)
        self._events.publish("module_crashed", error=error)
