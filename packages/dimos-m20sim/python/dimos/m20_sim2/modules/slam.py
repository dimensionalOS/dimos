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

"""SimSlam: DimSlam's outputs from the simulated body's true pose, for a sim that saves dimSLAM's compute. It publishes what DimSlam publishes on the M20 (``odometry``, map -> body on tf, ``deskewed_cloud``) from the world's truth: the body's pose in the robot's map frame (the spawn point, where the M20 started), and each lidar sweep deskewed as dimSLAM deskews it: a simulated sweep is cast over its whole period, each point from the lidar's true pose held at the start of its motion_hz step, as the sweep was cast, so each point is moved into the lidar's pose at the sweep's stamp before the cloud is sent. DimSlam's camera ``depth_cloud`` is never sent."""

from __future__ import annotations

import asyncio
from collections import deque
import math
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
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.deeprobotics.m20 import constants
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import (
    ANGULAR_VELOCITY,
    LINEAR_VELOCITY,
    ORIENTATION,
    POSITION,
    body_names,
    body_rows,
    measured_ns,
)
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.frames import usd_frame_pose

logger = setup_logger()


def stamp_ns_of(ts: float, rounding_slack_ns: int) -> tuple[int, int]:
    """A sweep's float-seconds stamp in ns, and how far that can be off the ns it was cast at: a float's spacing at a Unix time is a few hundred ns, plus ``rounding_slack_ns``."""
    return round(ts * NS_PER_SECOND), rounding_slack_ns + math.ceil(np.spacing(ts) * NS_PER_SECOND)


def deskew(
    points: NDArray[np.float32],
    offsets_ns: NDArray[np.uint32],
    stamp_ns: int,
    times_ns: NDArray[np.int64],
    sim_times_ns: NDArray[np.int64],
    positions: NDArray[np.float64],
    quats: NDArray[np.float64],
    motion_period_ns: int,
    rounding_slack_ns: int = 0,
) -> NDArray[np.float32]:
    """A sweep's points (the lidar's axes at each point's firing time, ``stamp_ns + offsets_ns``) in the lidar's axes at ``stamp_ns``, from the lidar's poses sampled at wall ``times_ns`` and sim ``sim_times_ns`` (ascending): as LidarSweep casts a sweep, each point is cast from the latest pose at the first firing in its ``motion_period_ns`` of sim time since the sweep's start."""
    wall_origin, sim_origin = int(times_ns[0]), int(sim_times_ns[0])
    wall_elapsed, sim_elapsed = times_ns - wall_origin, sim_times_ns - sim_origin
    start_sim = float(np.interp(stamp_ns - wall_origin, wall_elapsed, sim_elapsed))
    fired_sim = np.interp(
        stamp_ns - wall_origin + offsets_ns.astype(np.int64), wall_elapsed, sim_elapsed
    )
    # The firing times were rounded to ns on the way to wall time: a point that fired on a bucket's start may sit just before it.
    bucket = np.floor((fired_sim - start_sim + rounding_slack_ns) / motion_period_ns)
    # A bucket's earliest point in the cloud stands for its first firing (a ray that missed is not in the cloud).
    _, in_bucket = np.unique(bucket, return_inverse=True)
    first_fired = np.full(in_bucket.max() + 1, np.inf)
    np.minimum.at(first_fired, in_bucket, fired_sim)
    held = (
        np.searchsorted(sim_elapsed, first_fired[in_bucket] + rounding_slack_ns, side="right") - 1
    )
    first = int(np.searchsorted(sim_elapsed, start_sim + rounding_slack_ns, side="right") - 1)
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
    # The Airys' motion_hz (each sweep holds the body's pose this often), so the deskew holds the same poses: set it to theirs.
    motion_hz: float = Field(gt=0)
    # How far (ns) a sweep's firing times may be off the sim's after rounding to wall ns; a sim far faster than real time stretches the rounding.
    rounding_slack_ns: int = Field(default=10, ge=0)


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
        self._history_ns = round(
            self.config.history_sweeps * constants.AIRY_SWEEP_S * NS_PER_SECOND
        )
        self._map_from_world: np.ndarray | None = None
        # Every sample's body poses (wall ns, sim ns, ids, rows), for deskewing the sweeps cast from them.
        self._poses: deque[tuple[int, int, list[str], NDArray[np.float64]]] = deque()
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
        row = body_rows(sample)[body_names(sample).index(body)]
        world_from_body = np.eye(4)
        world_from_body[:3, :3] = Rotation.from_quat(row[ORIENTATION]).as_matrix()
        world_from_body[:3, 3] = row[POSITION]
        pose = self._map_from_world @ world_from_body
        quat = Rotation.from_matrix(pose[:3, :3]).as_quat()
        # Twist in the body's own axes, as odometry reports it.
        linear = world_from_body[:3, :3].T @ row[LINEAR_VELOCITY]
        angular = world_from_body[:3, :3].T @ row[ANGULAR_VELOCITY]
        ts = measured_ns(sample) / NS_PER_SECOND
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
        time_ns = measured_ns(sample)
        if self._poses and sample.header.time_ns < self._poses[-1][1]:
            # sim time going back (the sim restarted) starts the history over
            self._poses.clear()
        if self._poses and time_ns <= self._poses[-1][0]:
            return
        self._poses.append((time_ns, sample.header.time_ns, body_names(sample), body_rows(sample)))
        while len(self._poses) > 2 and self._poses[1][0] < time_ns - self._history_ns:
            self._poses.popleft()

    def _send_covered(self) -> None:
        """Deskew and send each waiting sweep whose last point the pose history has reached; one older than the history is sent as cast, with a warning."""
        while self._pending and self._poses:
            cloud = self._pending[0]
            offsets = cloud.offset_times_u32()
            stamp_ns, slack_ns = stamp_ns_of(cloud.ts, self.config.rounding_slack_ns)
            if offsets is None or len(offsets) == 0:
                self._pending.popleft()
                self.deskewed_cloud.publish(cloud)
                continue
            if self._poses[-1][0] < stamp_ns + int(offsets.max()):
                return
            self._pending.popleft()
            frame = cloud.frame_id
            history = [
                (wall_ns, sim_ns, rows[ids.index(frame)])
                for wall_ns, sim_ns, ids, rows in self._poses
                if frame in ids
            ]
            times = np.array([wall_ns for wall_ns, _, _ in history], dtype=np.int64)
            if len(times) == 0 or times[0] > stamp_ns:
                logger.warning(
                    "A lidar sweep is older than the pose history; sent without deskewing",
                    frame=frame,
                )
                self.deskewed_cloud.publish(cloud)
                continue
            rows = np.array([row for _, _, row in history])
            points = deskew(
                cloud.points_f32(),
                offsets,
                stamp_ns,
                times,
                np.array([sim_ns for _, sim_ns, _ in history], dtype=np.int64),
                rows[:, POSITION],
                rows[:, ORIENTATION],
                round(NS_PER_SECOND / self.config.motion_hz),
                slack_ns,
            )
            self.deskewed_cloud.publish(
                PointCloud2.from_numpy(points, frame_id=frame, timestamp=cloud.ts)
            )
