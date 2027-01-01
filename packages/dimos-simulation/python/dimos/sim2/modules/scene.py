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

"""Scene hardware and its optional viewer transforms."""

from collections.abc import AsyncIterator, Mapping
from functools import cached_property

from pydantic import Field, model_validator

from dimos.core.stream import Out
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.sim2.modules.sensor import SimSensor
from dimos.sim2.projection import ROBOT, DeviceState
from dimos.sim2.scene import scene_spawn_points
from dimos.sim2.sensors.sampling import Acquisition


class SimSceneConfig(HardwareModuleConfig):
    """A scene's mounts have no reading to ride on: they go out on tf at static_tf_rate_hz."""

    # Optional viewer ground truth, on its own topic, never on a robot's tf.
    object_pose_rate_hz: float = Field(default=0, ge=0, le=60, allow_inf_nan=False)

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
        self._world = self.mirror_world()
        # Resolve the cached USD frames before registering the observation callback.
        if enabled and self._object_frames:
            self._pose_timer = Acquisition(self.config.object_pose_rate_hz)
            self._world.on_frame(self._publish_scene_objects)
        yield

    def _publish_scene_objects(self, world: DeviceState) -> None:
        # A mirror caches still bodies between deltas. Send a complete sample
        # so a viewer joining late also sees objects which haven't moved.
        if not world.due(self._pose_timer):
            return
        sample = self._object_transforms(world)
        if sample:
            self.scene_object_poses.publish(TFMessage(*sample))

    @cached_property
    def _object_frames(self) -> dict[str, tuple[str, str]]:
        # attach_frame resolves the default USD prim. Never reopen the stage
        # on the observation callback or hold the mirror lock while doing so.
        root = self.attach_frame
        # Every USD edge, not only the published tf ones: the viewer poses the furniture tf leaves out.
        edges = HardwareModule.hardware_edge_ids.__func__(
            type(self), self.config, self.tf_frames, self.namespace
        )
        return {
            child.rsplit("/", 1)[-1]: (parent, child)
            for parent, child in edges
            if parent == root and child.rpartition("/")[0] == root
        }

    def _object_transforms(self, world: DeviceState) -> list[Transform]:
        """Only direct children of the scene root, with an unambiguous declared USD edge."""
        result: list[Transform] = []
        frames = self._object_frames
        with world.lock:
            for entity in world.entities.values():
                if entity.pose is None or entity.cbor.get(ROBOT) or entity.path not in frames:
                    continue
                root, child = frames[entity.path]
                x, y, z, qx, qy, qz, qw = entity.pose
                result.append(
                    Transform(
                        frame_id=root,
                        child_frame_id=child,
                        ts=world.ts / 1e9,
                        translation=Vector3(x, y, z),
                        rotation=Quaternion(qx, qy, qz, qw),
                    )
                )
        return result

    @classmethod
    def hardware_edge_ids(
        cls, config: HardwareModuleConfig, frames: Mapping[str, str], namespace: str
    ) -> set[tuple[str, str]]:
        """Only the edges from the room's root to each mount: a real room publishes no furniture, and the world USD places it."""
        edges = super().hardware_edge_ids(config, frames, namespace)
        parent_of = {child: parent for parent, child in edges}
        needed: set[str] = set()
        for mount in cls.mounts:
            frame = frames[mount]
            while frame in parent_of and frame not in needed:
                needed.add(frame)
                frame = parent_of[frame]
        return {edge for edge in edges if edge[1] in needed}

    @cached_property
    def _static_edges(self) -> list[Transform]:
        """The edges hardware_edge_ids declares, so tf carries exactly what the blueprint's tf check is told."""
        declared = self.tf_edge_ids
        return [t for t in super()._static_edges if (t.frame_id, t.child_frame_id) in declared]
