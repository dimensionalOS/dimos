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

"""Scan scheduling, pose history and firing times shared by all raycasters: on simulation time (a sample's step, its sequence, times the simulator's step), so a sweep's schedule and poses follow physics; the wall clock only stamps what is published."""

from collections import deque
from collections.abc import Callable
from itertools import pairwise
import math

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.sensors.lidar.body_poses import pose_array, poses_by_id
from dimos.sim2.sensors.lidar.config import LidarConfig, NativeBackend, Raycaster
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import measured_ns

# A pose history entry: a sample and its simulation time (ns).
Held = tuple[int, WorldState]


def _scan_timing(
    history: deque[Held],
    start_ns: int,
    offsets: NDArray[np.int64],
    *,
    duration_ns: int,
) -> tuple[float, NDArray[np.uint32]] | None:
    """Map simulation firing times onto the wall clock through the recorded acquisitions bracketing this sweep, which lasts ``duration_ns`` (its whole scheduled period, even when it has no firings)."""
    end_ns = start_ns + duration_ns
    window: list[Held] = []
    for held in history:
        if held[0] <= start_ns:
            window.clear()
        window.append(held)
        if held[0] >= end_ns:
            break
    if not window or window[0][0] > start_ns or window[-1][0] < end_ns:
        return None
    wall = [measured_ns(state) for _, state in window]
    if any(later < earlier for earlier, later in pairwise(wall)):
        return None
    # Interpolate small differences. Epoch nanoseconds lose precision as floats.
    sim = [sim_ns - start_ns for sim_ns, _ in window]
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

    def __init__(self, sensor: LidarConfig, count: Callable[[str], None]) -> None:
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
        self._count = count
        self._pattern = sensor.pattern()
        self.auto_backend: NativeBackend = getattr(self._pattern, "auto_backend", "gpu")
        self._response = sensor.response() if sensor.response is not None else None
        self._history: deque[Held] = deque()
        self._sampling = Acquisition(sensor.scan_hz)

    def restarts_at(self, sample: WorldState) -> bool:
        """Whether ``sample`` is earlier than the pose history: a restarted simulator, whose run starts the history over."""
        return bool(self._history) and sample.header.sequence * self._step_ns < self._history[-1][0]

    def open(self, raycaster: Raycaster, step_ns: int) -> None:
        """Cast on ``raycaster``, loaded with (at least) this lidar's excluded bodies, for a simulator stepping every ``step_ns`` (a sample's sequence counts its steps)."""
        body_ids = getattr(raycaster, "body_ids", None)
        if isinstance(body_ids, tuple) and self.sensor.frame_id not in body_ids:
            raise ValueError(
                f"lidar frame {self.sensor.frame_id!r} must be a rigid body in WorldState"
            )
        if step_ns <= 0:
            raise ValueError("the simulator's step must be positive")
        self.raycaster = raycaster
        self._step_ns = step_ns

    def close(self) -> None:
        """Release per-device state before the owner closes shared geometry."""
        self._history.clear()

    def due(self, sample: WorldState) -> int | None:
        """Keeps ``sample`` in the pose history; the start (ns) of the sweep it makes due, None when none is due or the history does not reach back to its start."""
        scan_hz = self.sensor.scan_hz
        if self.restarts_at(sample):
            self._history.clear()
        sim_ns = sample.header.sequence * self._step_ns
        due = self._sampling.due(SampleHeader(time_ns=sim_ns))
        if self._history and sim_ns <= self._history[-1][0]:
            return None
        self._history.append((sim_ns, sample))
        # Two sweeps of poses bound the history, whatever the observation rate.
        cutoff = sim_ns - round(2e9 / scan_hz)
        while len(self._history) > 2 and self._history[1][0] < cutoff:
            self._history.popleft()
        if not due:
            return None
        # A late sample cannot move the scan boundary, or consecutive sweeps would overlap and leave gaps.
        start = self._sampling.next_ns - 2 * self._sampling.period_ns
        if start < self._history[0][0]:
            self._count("gaps")
            return None
        return start

    def timing(
        self, start: int, offsets: NDArray[np.int64]
    ) -> tuple[float, NDArray[np.uint32]] | None:
        timing = _scan_timing(self._history, start, offsets, duration_ns=self._sampling.period_ns)
        if timing is None:
            self._count("gaps")
        return timing

    def held(self, stamp: int) -> WorldState | None:
        """The latest sample at or before ``stamp`` (simulation ns); None, counted as a gap, when there is none recent enough."""
        entry = next((entry for entry in reversed(self._history) if entry[0] <= stamp), None)
        if entry is None or stamp - entry[0] > self.sensor.max_pose_gap_ns:
            self._count("gaps")
            return None
        return entry[1]

    def cast(self, start: int) -> tuple[PointCloud2, PointCloud2 | None] | None:
        """The sweep from ``start`` (simulation ns): its points in the lidar's frame, and their world-frame truth, stamped on the wall clock; None on a pose gap."""
        sensor = self.sensor
        directions, offsets, lines = self._pattern.rays(start, self._sampling.period_ns)
        if not offsets.size:
            return None
        # Piecewise-held geometry at a bounded physical sample interval; each point keeps its actual acquisition time, never scan-publication time.
        interval = round(1e9 / sensor.motion_hz)
        buckets = offsets // interval
        raw_points, world_points, times, channels = [], [], [], []
        # Each bucket's rays, in firing order.
        order = np.argsort(buckets, kind="stable")
        for indices in np.split(order, np.flatnonzero(np.diff(buckets[order])) + 1):
            stamp = start + int(offsets[indices[0]])
            state = self.held(stamp)
            if state is None:
                return None
            self.raycaster.set_poses(state)
            pose = pose_array(poses_by_id(state)[sensor.frame_id])
            rotation = Rotation.from_quat(pose[3:]).as_matrix()
            world_rays = directions[indices] @ rotation.T
            origins = np.broadcast_to(pose[:3], world_rays.shape).copy()
            distance, normals = self.raycaster.cast(origins, world_rays, sensor.frame_id)
            rng = np.random.default_rng([sensor.seed, stamp])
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
        # Each raw point is in the sensor axes at its own firing time, never deskewed by a simulator pose.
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
            frame_id=sensor.world_frame_id,
            timestamp=scan_stamp,
            offset_times=offsets_out,
        )
        return raw, world
