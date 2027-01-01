# Copyright 2026-2027 Dimensional Inc.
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

"""Scene hardware and its optional viewer transforms."""

from collections.abc import AsyncIterator
from functools import cached_property

from pydantic import Field, model_validator

from dimos.core.stream import Out
from dimos.hardware.hardware_module import HardwareModuleConfig
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.modules.sensor import SimSensor
from dimos.sim2.projection import ROBOT, DeviceState
from dimos.sim2.scene import LOGISTICS, SpawnMounts, scene_spawn_points, scene_usd
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import StateCacheConfig
from dimos.utils.usd_utils.frames import usd_frame_pose


class SimSceneConfig(HardwareModuleConfig):
    """A scene's mounts have no reading to ride on: they go out on tf at static_tf_rate_hz."""

    # Optional viewer ground truth, on its own topic, never on a robot's tf.
    object_pose_rate_hz: float = Field(default=0, ge=0, allow_inf_nan=False)
    # What its mirror of the world remembers between packets (see StateCacheConfig for when to raise each).
    state_caches: StateCacheConfig = StateCacheConfig()

    @model_validator(mode="after")
    def _check_spawn_points(self) -> "SimSceneConfig":
        # Refuses a scene with no spawn points, or one whose spawn point has no volume.
        scene_spawn_points(self.usd.usd, self.usd.asset_root)
        return self


class SimScene(SimSensor):
    """Static hardware: a room whose spawn points are where robots, sensors and objects start. Its tf goes out stamped with wall time."""

    config: SimSceneConfig
    scene_object_poses: Out[TFMessage]

    async def main(self) -> AsyncIterator[None]:
        enabled = self.config.object_pose_rate_hz and self.scene_object_poses.transport is not None
        # Resolve the cached USD frames before registering the observation callback.
        if enabled and self._object_frames[1]:
            self._world = self.mirror_world(self.config.state_caches)
            self._pose_timer = Acquisition(self.config.object_pose_rate_hz)
            self._world.on_frame(self._publish_scene_objects)
        yield

    def _publish_scene_objects(self, world: DeviceState) -> None:
        # A complete sample every time, so a viewer joining late also sees objects that have not moved.
        if not world.due(self._pose_timer):
            return
        sample = self._object_transforms(world)
        if sample:
            self.scene_object_poses.publish(TFMessage(*sample))

    @cached_property
    def _object_frames(self) -> tuple[Transform, dict[str, tuple[str, str]]]:
        """The inverse of the root's world pose (physics poses are in the world) and each object's (root, frame)."""
        # Resolved before the observation callback, which must never open the stage under the mirror lock.
        usd, root = self.config.usd, self.attach_frame
        root_pose = usd_frame_pose(usd.usd, usd.top_frame, usd.asset_root)
        edges = [
            (parent, child)
            for parent, child in self.tf_edge_ids
            if parent == root and child.rpartition("/")[0] == root
        ]
        # By the short name a hardware layout gives and by the full path a world without one gives.
        frames = {child.rsplit("/", 1)[-1]: (parent, child) for parent, child in edges}
        frames.update({child: (parent, child) for parent, child in edges})
        return Transform.from_matrix(root_pose).inverse(), frames

    def _object_transforms(self, world: DeviceState) -> list[Transform]:
        """Only direct children of the scene root, with an unambiguous declared USD edge."""
        result: list[Transform] = []
        root_from_world, frames = self._object_frames
        with world.lock:
            for entity in world.entities.values():
                if entity.pose is None or entity.cbor.get(ROBOT) or entity.path not in frames:
                    continue
                root, child = frames[entity.path]
                x, y, z, qx, qy, qz, qw = entity.pose
                in_root = root_from_world + Transform(
                    translation=Vector3(x, y, z), rotation=Quaternion(qx, qy, qz, qw)
                )
                result.append(
                    Transform(
                        frame_id=root,
                        child_frame_id=child,
                        ts=world.ts / NS_PER_SECOND,
                        translation=in_root.translation,
                        rotation=in_root.rotation,
                    )
                )
        return result

    @cached_property
    def _static_edges(self) -> list[Transform]:
        """The edges from the room's root to each mount: a real room publishes no furniture, and the world USD places it."""
        transforms = super()._static_edges
        parent_of = {t.child_frame_id: t.frame_id for t in transforms}
        needed: set[str] = set()
        for mount in self.mounts:
            frame = self.tf_frames[mount]
            while frame in parent_of and frame not in needed:
                needed.add(frame)
                frame = parent_of[frame]
        return [t for t in transforms if t.child_frame_id in needed]


class LogisticsConfig(SimSceneConfig):
    usd: UsdModel = Field(default_factory=lambda: scene_usd(LOGISTICS))


class Logistics(SimScene):
    """A logistics room with one spawn point, `go2`, its root body's height above the floor."""

    config: LogisticsConfig
    mounts = SpawnMounts(LOGISTICS)
