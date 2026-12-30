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

"""Scan scheduling, pose history and firing times shared by all raycasters."""

from collections import deque
from collections.abc import Callable
from itertools import pairwise
import math

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.sim2.geometry.poses import pose_array
from dimos.sim2.sensors.lidar.config import LidarConfig, Raycaster
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import entity_id, wall_time_ns


def _scan_timing(
    history: deque[WorldState],
    start_ns: int,
    offsets: NDArray[np.int64],
    *,
    duration_ns: int | None = None,
    use_sim_time: bool = False,
) -> tuple[float, NDArray[np.uint32]] | None:
    """Map firing times through the recorded acquisitions bracketing this sweep."""
    if use_sim_time:
        if offsets.size and (offsets.min() < 0 or offsets.max() > np.iinfo(np.uint32).max):
            return None
        return start_ns / 1e9, offsets.astype(np.uint32)
    # Even an empty scan covers the entire scheduled period.
    if duration_ns is None:
        duration_ns = int(offsets.max()) if offsets.size else 0
    end_ns = start_ns + duration_ns
    window: list[WorldState] = []
    for state in history:
        if state.header.time_ns <= start_ns:
            window.clear()
        window.append(state)
        if state.header.time_ns >= end_ns:
            break
    if not window or window[0].header.time_ns > start_ns or window[-1].header.time_ns < end_ns:
        return None
    wall = [wall_time_ns(state) for state in window]
    if any(later < earlier for earlier, later in pairwise(wall)):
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


class LidarSweep:
    """One lidar's sweeps: its pose history, when a sweep is due, and the sweep cast from that history on a raycaster (its own, or one it shares with other lidars)."""

    def __init__(
        self, sensor: LidarConfig, count: Callable[[str], None], *, use_sim_time: bool = False
    ) -> None:
        self.use_sim_time = use_sim_time
        if (
            not all(
                map(
                    math.isfinite,
                    (
                        sensor.scan_hz,
                        sensor.motion_hz,
                        sensor.min_range,
                        sensor.max_range,
                        sensor.range_std,
                    ),
                )
            )
            or not 0 < sensor.scan_hz <= sensor.motion_hz
            or not 0 <= sensor.min_range < sensor.max_range
            or sensor.range_std < 0
        ):
            raise ValueError("invalid lidar timing/range model")
        # Its frame_id is the lidar's tf frame.
        self.sensor = sensor
        self._frame = entity_id(sensor.frame_id)
        self._count = count
        self._pattern = sensor.pattern()
        self._response = sensor.response() if sensor.response is not None else None
        self._history: deque[WorldState] = deque()
        self._sampling = Acquisition(sensor.scan_hz)

    def starts_new_history(self, sample: WorldState) -> bool:
        h = sample.header
        return h.source_id != self._sampling.source_id or self._sampling.is_rewind(h)

    def sensor_pose(self, sample: WorldState) -> NDArray[np.float64]:
        """Get the mounting body's pose without decoding names for every firing interval."""
        body = next(b for b in sample.bodies if b.entity_id == self._frame)
        return pose_array(body.pose)

    def open(self, raycaster: Raycaster) -> None:
        """Cast on ``raycaster``, loaded with (at least) this lidar's excluded bodies."""
        body_ids = getattr(raycaster, "body_ids", None)
        if isinstance(body_ids, tuple) and self.sensor.frame_id not in body_ids:
            raise ValueError(
                f"lidar frame {self.sensor.frame_id!r} must be a rigid body in WorldState"
            )
        self.raycaster = raycaster

    def close(self) -> None:
        """Release per-device state before the owner closes shared geometry."""
        self._history.clear()

    def due(self, sample: WorldState) -> int | None:
        """Keeps ``sample`` in the pose history; the start (ns) of the sweep it makes due, None when none is due or the history does not reach back to its start."""
        scan_hz = self.sensor.scan_hz
        if self.starts_new_history(sample):
            self._history.clear()
        due = self._sampling.due(sample.header)
        if sample.header.time_ns != self._sampling.last_ns:
            return None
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
        # Observations bracket a scan boundary. A late sample cannot move the
        # boundary, or consecutive sweeps overlap and leave gaps.
        start = self._sampling.next_ns - 2 * self._sampling.period_ns
        if start < self._history[0].header.time_ns:
            self._count("gaps")
            return None
        return start

    def timing(
        self, start: int, offsets: NDArray[np.int64]
    ) -> tuple[float, NDArray[np.uint32]] | None:
        timing = _scan_timing(
            self._history,
            start,
            offsets,
            duration_ns=self._sampling.period_ns,
            use_sim_time=self.use_sim_time,
        )
        if timing is None:
            self._count("gaps")
        return timing

    def cast(self, start: int) -> tuple[PointCloud2, PointCloud2 | None] | None:
        """The sweep from ``start``: its points in the lidar's frame, and their world-frame truth; None on a pose gap."""
        sensor = self.sensor
        duration = round(1e9 / sensor.scan_hz)
        directions, offsets, lines = self._pattern.rays(start, duration)
        if not offsets.size:
            return None
        # Piecewise-held geometry at a bounded physical sample interval; each point keeps its actual acquisition time, never scan-publication time.
        interval = round(1e9 / sensor.motion_hz)
        buckets = offsets // interval
        raw_points, world_points, times, channels = [], [], [], []
        for bucket in np.unique(buckets):
            indices = np.flatnonzero(buckets == bucket)
            stamp = start + int(offsets[indices[0]])
            state = next((s for s in reversed(self._history) if s.header.time_ns <= stamp), None)
            if state is None or stamp - state.header.time_ns > sensor.max_pose_gap_ns:
                self._count("gaps")
                return None
            self.raycaster.set_poses(state)
            pose = self.sensor_pose(state)
            rotation = Rotation.from_quat(pose[3:]).as_matrix()
            world_rays = directions[indices] @ rotation.T
            origins = np.broadcast_to(pose[:3], world_rays.shape).copy()
            distance, normals = self.raycaster.cast(origins, world_rays, sensor.frame_id)
            rng = np.random.default_rng([sensor.seed, state.header.sequence, stamp])
            hit = distance >= 0
            if self._response is not None:
                distance = self._response.measure(
                    distance, np.einsum("ij,ij->i", world_rays, normals), rng
                )
                hit &= distance >= 0
            distance = np.where(hit, distance + rng.normal(0, sensor.range_std, len(distance)), -1)
            keep = (distance >= sensor.min_range) & (distance <= sensor.max_range)
            raw_points.append(directions[indices[keep]] * distance[keep, None])
            world_points.append(origins[keep] + world_rays[keep] * distance[keep, None])
            times.append(offsets[indices[keep]])
            channels.append(lines[indices[keep]])
        # Each raw point is in the sensor axes at its own firing time. No
        # simulator pose is used to deskew these estimator inputs.
        timing = self.timing(start, np.concatenate(times))
        if timing is None:
            return None
        scan_stamp, offsets_out = timing
        raw = PointCloud2.from_numpy(
            np.concatenate(raw_points).astype(np.float32),
            frame_id=sensor.frame_id,
            timestamp=scan_stamp,
            offset_times=offsets_out,
            lines=np.concatenate(channels),
            tags=np.zeros(len(offsets_out), dtype=np.uint8),
        )
        world = PointCloud2.from_numpy(
            np.concatenate(world_points).astype(np.float32),
            frame_id="world",
            timestamp=scan_stamp,
            offset_times=offsets_out,
        )
        return raw, world
