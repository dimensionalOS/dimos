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

"""Rolling lidar acquisition from pose history and generic ray queries."""

from collections import deque
from collections.abc import Callable
from dataclasses import replace
from itertools import pairwise
import math
from typing import Any, ClassVar, cast

import numpy as np
from numpy.typing import NDArray
from pydantic import model_validator
from scipy.spatial.transform import Rotation

from dimos.core.core import rpc
from dimos.core.stream import Out
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import sensor_model
from dimos.sim2.geometry.poses import pose_array, poses_by_id
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.publication import PublicationRate
from dimos.sim2.sensors.lidar.config import LidarConfig, Raycaster
from dimos.sim2.sensors.poses import PoseSensorConfig, _PoseSensorModule
from dimos.sim2.sensors.sampling import Acquisition


def _scan_timing(
    history: deque[WorldState], start_ns: int, offsets: NDArray[np.int64]
) -> tuple[float, NDArray[np.uint32]] | None:
    """Map firing times through the recorded acquisitions bracketing this sweep."""
    window = []
    for state in reversed(history):
        window.append(state)
        if state.header.time_ns <= start_ns:
            break
    window.reverse()
    wall = [state.acquired_at_wall_ns for state in window]
    if any(b < a for a, b in pairwise(wall)):
        return None
    # Interpolate small differences. Epoch nanoseconds lose precision as floats.
    sim = [state.header.time_ns - start_ns for state in window]
    elapsed = [stamp - wall[0] for stamp in wall]
    first = round(float(np.interp(0, sim, elapsed)))
    origin = wall[0] + first
    relative = np.rint(np.interp(offsets, sim, elapsed)).astype(np.int64) - first
    # PointCloud2 encodes unsigned nanosecond offsets. Never wrap a long stall.
    if relative.size and (relative.min() < 0 or relative.max() > np.iinfo(np.uint32).max):
        return None
    return origin / 1e9, relative.astype(np.uint32)


def _describe_lidar(data: Any) -> Any:
    """A lidar's config with, when it has none, its USD: one rigid frame, the sensor's."""
    if isinstance(data, dict) and data.get("usd") is None:
        sensor = data["sensor"]
        if isinstance(sensor, dict):
            sensor = LidarConfig(**sensor)
        model = sensor_model("lidar", sensor.frame_id)
        return {**data, "usd": model, "sensor": replace(sensor, frame_id=model.root_link)}
    return data


class LidarModuleConfig(PoseSensorConfig, SimHardwareConfig):
    sensor: LidarConfig
    raycaster: Callable[[], Raycaster]

    @model_validator(mode="before")
    @classmethod
    def describe_lidar(cls, data: Any) -> Any:
        return _describe_lidar(data)


class LidarDeviceConfig(SimHardwareConfig):
    sensor: LidarConfig
    # The LidarRenderModule that casts its sweeps.
    renderer_name: str = "LidarRenderModule"

    @model_validator(mode="before")
    @classmethod
    def describe_lidar(cls, data: Any) -> Any:
        return _describe_lidar(data)


class SimLidarDevice(SimHardwareModule):
    """A lidar's description and outputs; the LidarRenderModule named ``renderer_name`` casts its sweeps (on the scene it shares with other lidars) and publishes them on these outputs."""

    config: LidarDeviceConfig
    lidar: Out[PointCloud2]
    # Privileged, truth-registered hits (when its sensor's publish_truth is set): never connect this stream to a lidar-inertial estimator.
    pointcloud: Out[PointCloud2]

    @rpc
    def lidar_config(self, renderer_name: str) -> LidarConfig:
        """The sensor, its frame its tf frame, for this device's renderer."""
        if renderer_name != self.config.renderer_name:
            raise ValueError(f"lidar belongs to renderer {self.config.renderer_name!r}")
        return replace(self.config.sensor, frame_id=self.tf_frames[self.config.sensor.frame_id])

    @rpc
    def on_system_modules(self, modules: list[Any]) -> None:
        matches = [m for m in modules if m.instance_name == self.config.renderer_name]
        if len(matches) != 1 or "lidar_statistics" not in matches[0].rpcs:
            raise ValueError(f"no lidar renderer named {self.config.renderer_name!r}")
        self._renderer = matches[0]

    @rpc
    def statistics(self) -> dict[str, Any]:
        return cast(
            "dict[str, Any]",
            self._renderer.lidar_statistics(self.lidar_config(self.config.renderer_name).frame_id),
        )


class LidarSweep:
    """One lidar's sweeps: its pose history, when a sweep is due, and the sweep cast from that history on a raycaster (its own, or one it shares with other lidars)."""

    def __init__(self, sensor: LidarConfig, count: Callable[[str], None]) -> None:
        c = sensor
        if (
            not all(
                map(math.isfinite, (c.scan_hz, c.motion_hz, c.min_range, c.max_range, c.range_std))
            )
            or not 0 < c.scan_hz <= c.motion_hz
            or not 0 <= c.min_range < c.max_range
            or c.range_std < 0
        ):
            raise ValueError("invalid lidar timing/range model")
        # Its frame_id is the lidar's tf frame.
        self.sensor = sensor
        self._count = count
        self._pattern = c.pattern()
        self._response = c.response() if c.response is not None else None
        self._history: deque[WorldState] = deque()
        self._sampling = Acquisition(c.scan_hz)
        self._epoch = -1

    def open(self, raycaster: Raycaster) -> None:
        """Cast on ``raycaster``, loaded with (at least) this lidar's excluded bodies."""
        self.raycaster = raycaster

    def due(self, sample: WorldState) -> int | None:
        """Keeps ``sample`` in the pose history; the start (ns) of the sweep it makes due, None when none is due or the history does not reach back to its start."""
        scan_hz = self.sensor.scan_hz
        # Check the clock even when a scan is not due.
        due = self._sampling.due(sample.header)
        if sample.header.epoch < self._epoch:
            return None
        if sample.header.epoch != self._epoch:
            self._history.clear()
            self._epoch = sample.header.epoch
        if self._history and sample.header.time_ns <= self._history[-1].header.time_ns:
            return None
        self._history.append(sample)
        cutoff = sample.header.time_ns - round(2e9 / scan_hz)
        while len(self._history) > 2 and self._history[1].header.time_ns < cutoff:
            self._history.popleft()
        if len(self._history) > 4096:
            raise ValueError("lidar history exceeds the bounded input budget")
        if not due:
            return None
        start: int = sample.header.time_ns - round(1e9 / scan_hz)
        if start < self._history[0].header.time_ns:
            self._count("gaps")
            return None
        return start

    def cast(self, start: int) -> tuple[PointCloud2, PointCloud2 | None] | None:
        """The sweep from ``start``: its points in the lidar's frame, and their world-frame truth; None on a pose gap."""
        c = self.sensor
        duration = round(1e9 / c.scan_hz)
        directions, offsets, lines = self._pattern.rays(start, duration)
        # Piecewise-held geometry at a bounded physical sample interval; each point keeps its actual acquisition time, never scan-publication time.
        interval = round(1e9 / c.motion_hz)
        buckets = offsets // interval
        raw_points, world_points, times, channels = [], [], [], []
        for bucket in np.unique(buckets):
            indices = np.flatnonzero(buckets == bucket)
            stamp = start + int(offsets[indices[0]])
            state = next((s for s in reversed(self._history) if s.header.time_ns <= stamp), None)
            if state is None or stamp - state.header.time_ns > c.max_pose_gap_ns:
                self._count("gaps")
                return None
            self.raycaster.set_poses(state)
            pose = pose_array(poses_by_id(state)[c.frame_id])
            rotation = Rotation.from_quat(pose[3:]).as_matrix()
            world_rays = directions[indices] @ rotation.T
            origins = np.broadcast_to(pose[:3], world_rays.shape).copy()
            distance, normals = self.raycaster.cast(origins, world_rays, c.frame_id)
            rng = np.random.default_rng([c.seed, state.header.epoch, stamp])
            hit = distance >= 0
            if self._response is not None:
                distance = self._response.measure(
                    distance, np.einsum("ij,ij->i", world_rays, normals), rng
                )
                hit &= distance >= 0
            distance = np.where(hit, distance + rng.normal(0, c.range_std, len(distance)), -1)
            keep = (distance >= c.min_range) & (distance <= c.max_range)
            raw_points.append(directions[indices[keep]] * distance[keep, None])
            world_points.append(origins[keep] + world_rays[keep] * distance[keep, None])
            times.append(offsets[indices[keep]])
            channels.append(lines[indices[keep]])
        # Each raw point is in the sensor axes at its own firing time. No
        # simulator pose is used to deskew these estimator inputs.
        timing = _scan_timing(self._history, start, np.concatenate(times))
        if timing is None:
            self._count("gaps")
            return None
        stamp, offsets_out = timing
        raw = PointCloud2.from_numpy(
            np.concatenate(raw_points).astype(np.float32),
            frame_id=c.frame_id,
            timestamp=stamp,
            offset_times=offsets_out,
            lines=np.concatenate(channels),
            tags=np.zeros(len(offsets_out), dtype=np.uint8),
        )
        world = PointCloud2.from_numpy(
            np.concatenate(world_points).astype(np.float32),
            frame_id="world",
            timestamp=stamp,
            offset_times=offsets_out,
        )
        return raw, world


class SimLidarModule(_PoseSensorModule, SimHardwareModule):
    """A lidar with its own raycaster (its own copy of the scene); LidarRenderModule casts many lidars' sweeps on one."""

    config: LidarModuleConfig
    # The sweep this module casts (a subclass may cast it another way).
    sweep_type: ClassVar[type[LidarSweep]] = LidarSweep
    lidar: Out[PointCloud2]
    # Privileged, truth-registered hits for inspection/mapping without SLAM: never connect this stream to a lidar-inertial estimator.
    pointcloud: Out[PointCloud2]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        sensor = replace(self.config.sensor, frame_id=self.tf_frames[self.config.sensor.frame_id])
        self._sweep = self.sweep_type(sensor, self.count)
        self._publication_rate = PublicationRate(self, "lidar", sensor.scan_hz)

    def open_sensor(self, scene: UsdModel) -> None:
        self.raycaster = self.config.raycaster()
        self.raycaster.load(scene, self.config.sensor.excluded_bodies)
        self._sweep.open(self.raycaster)

    def measure(self, sample: WorldState) -> tuple[PointCloud2, PointCloud2 | None] | None:
        start = self._sweep.due(sample)
        return None if start is None else self._sweep.cast(start)

    def acquire(self, sample: WorldState, *, latest: bool = True) -> None:
        self._publication_rate.begin()
        clouds = self.measure(sample)
        if clouds is not None:
            raw, world = clouds
            self.lidar.publish(raw)
            self._publication_rate.published()
            if self.config.sensor.publish_truth and world is not None:
                self.pointcloud.publish(world)
            self.count("acquisitions")

    def close_sensor(self) -> None:
        self.raycaster.close()
