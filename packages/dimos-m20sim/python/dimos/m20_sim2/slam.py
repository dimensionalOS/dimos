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

"""SimSlam: DimSlam's outputs from the simulated body's true pose, for a sim that saves dimSLAM's compute. It publishes what DimSlam publishes on the M20 (``odometry``, map -> body on tf, ``deskewed_cloud``) from the world's truth: the body's pose in the robot's map frame (the spawn point, where the M20 started), and each lidar cloud as it is (a cloud cast in one instant of a pose has no motion skew to undo). DimSlam's camera ``depth_cloud`` is never sent."""

from __future__ import annotations

from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.core.tf_module import TfModule, TfModuleConfig
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.deeprobotics.m20 import constants
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import ANGULAR_VELOCITY, BODY_WIDTH, LINEAR_VELOCITY, ORIENTATION, POSITION
from dimos.utils.usd_utils.frames import usd_frame_pose


class SimSlamConfig(TfModuleConfig):
    """DimSlam's tf roles: odom (the map frame) and body (the body it places), odom -> body published."""

    # The odometry frame is global, as dimSLAM's map is on the robot (relocalization moves world -> map); the body is the robot's own.
    tf_frames_global: dict[str, str] = {"odom": constants.MAP_FRAME}
    tf_frames_local: dict[str, str] = {"body": constants.BASE_FRAME}
    tf_edges: list[tuple[str, str]] = [("odom", "body")]
    # DimSlam's publish_freq_sec on the M20: odometry and tf at 60 Hz.
    rate_hz: float = 60.0
    # The prim where the map frame is in the world USD (the robot's top prim on its spawn point, where its odometry starts).
    map_prim: str


class SimSlam(TfModule):
    """Odometry and odom -> body from the world's truth, lidar clouds passed on as deskewed."""

    _simulation: SimModule
    config: SimSlamConfig
    observations: In[WorldState]
    lidar: In[PointCloud2]
    odometry: Out[Odometry]
    deskewed_cloud: Out[PointCloud2]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._sampling = Acquisition(self.config.rate_hz)
        self._map_from_world: np.ndarray | None = None

    @rpc
    def on_system_modules_ready(self, modules: list[Any]) -> None:
        """The map frame's place in the world, from the composed world USD (it never moves)."""
        world_from_map = usd_frame_pose(
            self._simulation.get_world_usd(), self.config.map_prim, None
        )
        self._map_from_world = np.linalg.inv(np.asarray(world_from_map, dtype=float))

    async def handle_observations(self, sample: WorldState) -> None:
        if self._map_from_world is None or not self._sampling.due(sample.header):
            return
        body = self.frame.body
        if body not in sample.body_ids:
            return
        start = sample.body_ids.index(body) * BODY_WIDTH
        row = np.asarray(sample.body_values[start : start + BODY_WIDTH])
        world_from_body = np.eye(4)
        world_from_body[:3, :3] = Rotation.from_quat(row[ORIENTATION]).as_matrix()
        world_from_body[:3, 3] = row[POSITION]
        pose = self._map_from_world @ world_from_body
        quat = Rotation.from_matrix(pose[:3, :3]).as_quat()
        # Twist in the body's own axes, as odometry reports it.
        linear = world_from_body[:3, :3].T @ row[LINEAR_VELOCITY]
        angular = world_from_body[:3, :3].T @ row[ANGULAR_VELOCITY]
        ts = sample.header.time_ns / 1e9
        self.odometry.publish(
            Odometry(
                ts=ts,
                frame_id=self.frame.odom,
                child_frame_id=body,
                pose=Pose(Vector3(*pose[:3, 3]), Quaternion(*quat)),
                twist=Twist(linear=Vector3(*linear), angular=Vector3(*angular)),
            )
        )
        self.tfbuffer.publish(
            Transform(
                translation=Vector3(*pose[:3, 3]),
                rotation=Quaternion(*quat),
                frame_id=self.frame.odom,
                child_frame_id=body,
                ts=ts,
            )
        )

    async def handle_lidar(self, cloud: PointCloud2) -> None:
        self.deskewed_cloud.publish(cloud)
