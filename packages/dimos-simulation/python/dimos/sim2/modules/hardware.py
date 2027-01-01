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

"""Simulated hardware owns its USD/files/mounts and publishes its own TF edges."""

from functools import cached_property
from typing import TYPE_CHECKING, Any

import numpy as np
from pydantic import Field

from dimos.core.stream import In
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, Mount
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.constants import NS_PER_SECOND, WORLD_PATH
from dimos.sim2.description import joint_paths
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import (
    ORIENTATION,
    POSITION,
    body_names,
    body_rows,
    joint_names,
    joint_rows,
    measured_ns,
)

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import Blueprint


class SimHardwareConfig(HardwareModuleConfig):
    # Transforms per second of sim time: raise it for consumers that need smoother joint frames, lower it to cut TF traffic.
    tf_hz: float = Field(default=50, gt=0)


class SimHardwareModule(HardwareModule):
    config: SimHardwareConfig
    observations: In[WorldState]

    @classmethod
    def attach(cls, mount: Mount, **kwargs: Any) -> "Blueprint":
        return super().attach(mount, **kwargs).remappings([(cls, "observations", "observations")])

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._tf_acquisition = Acquisition(self.config.tf_hz)

    def publish_static_tf(self) -> None:
        """All simulation transforms are stamped by observations, after physics starts."""

    @cached_property
    def _joint_paths(self) -> dict[str, str]:
        return {
            name: f"{self.namespace}/{path}".lstrip("/")
            for name, path in joint_paths(self.config.usd).items()
        }

    async def handle_observations(self, sample: WorldState) -> None:
        if not self._tf_acquisition.due(sample):
            return
        stamp = measured_ns(sample) / NS_PER_SECOND
        joint_positions = dict(zip(joint_names(sample), joint_rows(sample)[:, 0], strict=True))
        positions = {
            name: joint_positions[path]
            for name, path in self._joint_paths.items()
            if path in joint_positions
        }
        edges = self.static_transforms(stamp) + self.moving_transforms(positions, stamp)
        poses = {WORLD_PATH: Transform().to_matrix()}
        needed = {frame for edge in edges for frame in (edge.frame_id, edge.child_frame_id)}
        for name, row in zip(body_names(sample), body_rows(sample), strict=True):
            if name not in needed:
                continue
            poses[name] = Transform(
                translation=Vector3(row[POSITION]), rotation=Quaternion(row[ORIENTATION])
            ).to_matrix()
        # Frames that are not physics bodies (scopes, joint anchors) get their pose by forward kinematics.
        pending = list(edges)
        while pending:
            rest = []
            for edge in pending:
                if edge.child_frame_id in poses:
                    continue
                if edge.frame_id in poses:
                    poses[edge.child_frame_id] = poses[edge.frame_id] @ edge.to_matrix()
                else:
                    rest.append(edge)
            if len(rest) == len(pending):
                break
            pending = rest
        # Publish only the edges owned by this hardware, using physics truth.
        for index, edge in enumerate(edges):
            parent, child = poses.get(edge.frame_id), poses.get(edge.child_frame_id)
            if parent is not None and child is not None:
                edges[index] = Transform.from_matrix(
                    np.linalg.inv(parent) @ child,
                    frame_id=edge.frame_id,
                    child_frame_id=edge.child_frame_id,
                    ts=stamp,
                )
        if edges:
            # Straight onto the tf port (which checks and drops edges as tfbuffer does): a tfbuffer would subscribe to, and decode, every tf message of the system, which a device that only publishes never reads.
            self.tf.publish(TFMessage(*edges))
