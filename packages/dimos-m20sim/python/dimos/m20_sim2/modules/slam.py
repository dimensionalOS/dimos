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

"""SimSlam: DimSlam's outputs from the simulated body's true pose, for a sim that saves dimSLAM's compute. It publishes what DimSlam publishes on the M20 (``odometry``, map -> body on tf, ``deskewed_cloud``) from the world's truth: the body's pose in the robot's map frame (the spawn point, where the M20 started), and each lidar sweep deskewed as dimSLAM deskews it: a simulated sweep is cast over its whole period, each point from the lidar's true pose at its own firing time (its offset_time), so each point is moved into the lidar's pose at the sweep's stamp before the cloud is sent. DimSlam's camera ``depth_cloud`` is never sent."""

from __future__ import annotations

import asyncio
from collections import deque
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import Field
from scipy.spatial.transform import Rotation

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
from dimos.sim2.state import (
    ANGULAR_VELOCITY,
    BODY_WIDTH,
    LINEAR_VELOCITY,
    ORIENTATION,
    POSITION,
    body_names,
    body_rows,
)
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.frames import usd_frame_pose

logger = setup_logger()


def deskew(
    points: NDArray[np.float32],
    offsets_ns: NDArray[np.uint32],
    stamp_ns: int,
    times_ns: NDArray[np.int64],
    positions: NDArray[np.float64],
    quats: NDArray[np.float64],
    stamp_slack_ns: int = 0,
) -> NDArray[np.float32]:
    """A sweep's points (the lidar's axes at each point's firing time, ``stamp_ns + offsets_ns``) in the lidar's axes at ``stamp_ns``, from the lidar's world poses sampled at ``times_ns`` (ascending), each held until the next as the sweep was cast."""
    # A pose up to stamp_slack_ns past the stamp (its rounding) still counts as at or before it.
    held = (
        np.searchsorted(
            times_ns, stamp_ns + stamp_slack_ns + offsets_ns.astype(np.int64), side="right"
        )
        - 1
    )
    first = int(np.searchsorted(times_ns, stamp_ns + stamp_slack_ns, side="right") - 1)
    if first < 0 or held.min() < 0:
        raise ValueError("the pose history does not reach back to the sweep's start")
    world = np.empty((len(points), 3))
    for index in np.unique(held):
        mask = held == index
        world[mask] = Rotation.from_quat(quats[index]).apply(points[mask]) + positions[index]
    at_stamp: NDArray[np.float64] = (
        Rotation.from_quat(quats[first]).inv().apply(world - positions[first])
    )
    return at_stamp.astype(np.float32)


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
    # How many Airy sweeps back the lidar pose history reaches; a slower machine, whose sweeps arrive later, needs more.
    history_sweeps: int = Field(default=2, ge=1)


class SimSlam(TfModule):
    """Odometry and odom -> body from the world's truth, and each lidar sweep deskewed by the lidar's true poses."""

    _simulation: SimModule
    config: SimSlamConfig
    observations: In[WorldState]
    lidar: In[PointCloud2]
    odometry: Out[Odometry]
    deskewed_cloud: Out[PointCloud2]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._sampling = Acquisition(self.config.rate_hz)
        self._history_ns = round(self.config.history_sweeps * constants.AIRY_SWEEP_S * 1e9)
        self._map_from_world: np.ndarray | None = None
        # Every sample's body poses (time ns, ids, rows), for deskewing the sweeps cast from them.
        self._poses: deque[tuple[int, list[str], NDArray[np.float64]]] = deque()
        self._epoch = -1
        # Sweeps waiting for the samples that cover them.
        self._pending: deque[PointCloud2] = deque()

    def _map_pose(self) -> np.ndarray:
        """The map frame's place in the world, from the composed world USD (it never moves)."""
        world_from_map = usd_frame_pose(
            self._simulation.get_world_usd(), self.config.map_prim, None
        )
        return np.linalg.inv(np.asarray(world_from_map, dtype=float))

    async def handle_observations(self, sample: WorldState) -> None:
        if self._map_from_world is None:
            # An observation means the world is composed, so its USD is ready.
            self._map_from_world = await asyncio.to_thread(self._map_pose)
        self._remember(sample)
        self._send_covered()
        if not self._sampling.due(sample.header):
            return
        body = self.frame.body
        if body not in body_names(sample):
            return
        start = body_names(sample).index(body) * BODY_WIDTH
        row = np.asarray(sample.body_values[start : start + BODY_WIDTH])
        world_from_body = np.eye(4)
        world_from_body[:3, :3] = Rotation.from_quat(row[ORIENTATION]).as_matrix()
        world_from_body[:3, 3] = row[POSITION]
        pose = self._map_from_world @ world_from_body
        quat = Rotation.from_matrix(pose[:3, :3]).as_quat()
        # Twist in the body's own axes, as odometry reports it.
        linear = world_from_body[:3, :3].T @ row[LINEAR_VELOCITY]
        angular = world_from_body[:3, :3].T @ row[ANGULAR_VELOCITY]
        ts = sample.acquired_at_wall_ns / 1e9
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
        self._pending.append(cloud)
        self._send_covered()

    def _remember(self, sample: WorldState) -> None:
        if sample.incremental:
            return
        # Keyed by acquisition stamp, the clock the lidar sweeps are stamped on.
        time_ns = sample.acquired_at_wall_ns
        if sample.header.epoch != self._epoch:
            # a new epoch (the sim reset) starts the history over
            self._epoch = sample.header.epoch
            self._poses.clear()
        if self._poses and time_ns <= self._poses[-1][0]:
            return
        self._poses.append((time_ns, body_names(sample), body_rows(sample)))
        while len(self._poses) > 2 and self._poses[1][0] < time_ns - self._history_ns:
            self._poses.popleft()

    def _send_covered(self) -> None:
        """Deskew and send each waiting sweep whose last point the pose history has reached; one older than the history is sent as cast, with a warning."""
        while self._pending and self._poses:
            cloud = self._pending[0]
            offsets = cloud.offset_times_u32()
            stamp_ns = round(cloud.ts * 1e9)
            if offsets is None or len(offsets) == 0:
                self._pending.popleft()
                self.deskewed_cloud.publish(cloud)
                continue
            if self._poses[-1][0] < stamp_ns + int(offsets.max()):
                return
            self._pending.popleft()
            frame = cloud.frame_id
            history = [(t, rows[ids.index(frame)]) for t, ids, rows in self._poses if frame in ids]
            times = np.array([t for t, _ in history], dtype=np.int64)
            if len(times) == 0 or times[0] > stamp_ns:
                logger.warning(
                    "A lidar sweep is older than the pose history; sent without deskewing",
                    frame=frame,
                )
                self.deskewed_cloud.publish(cloud)
                continue
            rows = np.array([row for _, row in history])
            points = deskew(
                cloud.points_f32(),
                offsets,
                stamp_ns,
                times,
                rows[:, POSITION],
                rows[:, ORIENTATION],
            )
            self.deskewed_cloud.publish(
                PointCloud2.from_numpy(points, frame_id=frame, timestamp=cloud.ts)
            )
