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

"""A simulated robot: its joints and floating base move in the world, so it reads them from each WorldState."""

import asyncio
from functools import cached_property
from typing import TYPE_CHECKING, Any

from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import HardwareModule, Mount
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.sim2.description import joint_paths
from dimos.sim2.protocols.devices import SimulatedWorldSpec
from dimos.sim2.state import EntityIds, wall_time_ns
from dimos.utils.usd_utils.frames import usd_frame_pose

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import Blueprint


class SimRobot(HardwareModule):
    """Publishes its joint angles as joint_state (HardwareModule turns them into tf) and its floating base's pose on tf."""

    world: SimulatedWorldSpec
    observations: In[WorldState]
    joint_state: Out[JointState]

    @classmethod
    def attach(cls, mount: Mount, **kwargs: Any) -> "Blueprint":
        return super().attach(mount, **kwargs).remappings([(cls, "observations", "observations")])

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._entities = EntityIds()
        self._parent_in_world: Transform | None = None

    @cached_property
    def _joint_paths(self) -> dict[str, str]:
        """Each USD joint name -> its path in the world."""
        return {
            name: f"{self.namespace}/{path}".lstrip("/")
            for name, path in joint_paths(self.config.usd).items()
        }

    @cached_property
    def _base_frame(self) -> str:
        return self.tf_frames[self.config.usd.root_link]

    @cached_property
    def _usd_static_edges(self) -> list[Transform]:
        # The parent's cached_property would cache under _static_edges, over this class's narrowed list.
        return HardwareModule._static_edges.func(self)

    @cached_property
    def _base_edge(self) -> Transform | None:
        """The USD's fixed edge into the floating base: physics moves it, so it is not static."""
        return next(
            (t for t in self._usd_static_edges if t.child_frame_id == self._base_frame), None
        )

    @cached_property
    def _static_edges(self) -> list[Transform]:
        base = self._base_frame
        return [t for t in self._usd_static_edges if t.child_frame_id != base]

    def _world_pose_of(self, frame: str) -> Transform:
        world = self.world.get_world_usd()
        # A Scope has no transform of its own: it sits where its nearest Xform ancestor does.
        prim = frame
        while prim:
            try:
                matrix = usd_frame_pose(world, prim)
                return Transform.from_matrix(matrix, frame_id="", child_frame_id=frame)
            except KeyError:
                prim = prim.rpartition("/")[0]
        return Transform(child_frame_id=frame)

    async def handle_observations(self, sample: WorldState) -> None:
        stamp = wall_time_ns(sample) / 1e9
        self._entities.learn(sample)
        path_of = self._entities.by_id
        angles = {path_of[j.entity_id]: j.position for j in sample.joints}
        named = [(name, angles[path]) for name, path in self._joint_paths.items() if path in angles]
        if named:
            self.joint_state.publish(
                JointState(
                    ts=stamp,
                    name=[f"{self.namespace}/{name}".lstrip("/") for name, _ in named],
                    position=[position for _, position in named],
                )
            )
        base = self._base_edge
        if base is None:
            return
        if self._parent_in_world is None:
            self._parent_in_world = await asyncio.to_thread(self._world_pose_of, base.frame_id)
        for body in sample.bodies:
            if path_of[body.entity_id] != self._base_frame:
                continue
            p, q = body.pose.position, body.pose.orientation
            base_in_world = Transform(
                translation=Vector3(p.x, p.y, p.z), rotation=Quaternion(q.x, q.y, q.z, q.w)
            )
            edge = self._parent_in_world.inverse() + base_in_world
            edge.frame_id, edge.child_frame_id, edge.ts = base.frame_id, base.child_frame_id, stamp
            self.tfbuffer.publish(edge)
