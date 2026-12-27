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

"""Freeze the inputs once. Neither planner gets the other side's map or the evidence."""

from __future__ import annotations

from contextlib import closing
from pathlib import Path
from typing import BinaryIO
from zlib import crc32

import numpy as np
from numpy.typing import NDArray
from scipy.spatial import cKDTree

from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

CELL = 0.05
HORIZONS = tuple(range(1, 17))
Float = NDArray[np.float64]
Keys = NDArray[np.int64]


def goals_at(ts: Float, xy: Float) -> Float:
    """One query per horizon at each fifth scan. Skip pauses, gaps and repeated goals."""
    goals = np.full((len(ts), len(HORIZONS), 2), np.nan)
    for k, seconds in enumerate(HORIZONS):
        later = np.searchsorted(ts, ts + seconds)
        for i in range(4, len(ts), 5):
            j = later[i]
            if j >= len(ts) or ts[j] - ts[i] > seconds + 0.3:
                continue
            if not 0.8 <= np.linalg.norm(xy[j] - xy[i]) <= 4:
                continue
            if np.any(np.linalg.norm(goals[i, :k] - xy[j], axis=1) < 0.4):
                continue
            goals[i, k] = xy[j]
    return goals


def columns(points: NDArray[np.float32], height: float) -> Keys:
    """Pack two signed cell indices in one word for fast counting, one vote per scan."""
    band = points[np.abs(points[:, 2] - height) <= 0.16]
    cells = np.floor(band[:, :2] / CELL).astype(np.int32)
    return np.unique(np.ascontiguousarray(cells).view(np.int64))


def evidence(ts: Float, xy: Float, hits: list[Keys], i: int) -> Float:
    """Return x, y, earlier and later scan counts for body-height stationary candidates."""
    start, early, now, future, late, stop = np.searchsorted(
        ts, ts[i] + [-3, -1, 0, 0.25, 1.75, 4], side="right"
    )
    if early == start or late == stop:
        return np.empty((0, 4))
    a, before = np.unique(np.concatenate(hits[start:now]), return_counts=True)
    b, after = np.unique(np.concatenate(hits[future:stop]), return_counts=True)
    common, left, right = np.intersect1d(a, b, assume_unique=True, return_indices=True)
    keep = (before[left] >= 5) & (after[right] >= 5)
    keep &= np.isin(common, np.concatenate(hits[start:early]))
    keep &= np.isin(common, np.concatenate(hits[late:stop]))
    points = (common[keep].view(np.int32).reshape(-1, 2) + 0.5) * CELL
    distance = np.linalg.norm(points - xy[i], axis=1)
    track = xy[start:stop]
    clearance = cKDTree(track[np.isfinite(track).all(axis=1)]).query(points)[0]
    rows = np.column_stack((points, before[left[keep]], after[right[keep]]))
    return rows[(distance >= 0.4) & (distance <= 5) & (clearance > 0.18)]


class NoDestinationsError(ValueError):
    """A recording has scans but no usable trip, e.g. the robot never moved."""


def prepare(path: Path, folder: Path) -> int:
    """Read a local Go2 store in acquisition order, matching the last available odometry."""
    folder.mkdir()
    hits = []
    stamps, poses, checksums = [], [], []
    repairs = 0
    store = SqliteStore(path=path, immutable=True)
    try:
        if not {"lidar", "odom"}.issubset(store.list_streams()):
            raise ValueError(f"{path.name} needs both lidar and odom streams.")
        lidar = store.stream("lidar", PointCloud2)
        odom = store.stream("odom")
        first, last = odom.get_time_range()
        missing = [np.nan] * 7
        pose = missing
        stamp = -np.inf
        consecutive = 0
        with closing(iter(odom)) as samples:
            sample = next(samples, None)
            for scan in lidar:
                # Old Go2 stores have isolated rounded timestamps, including at startup.
                t = scan.ts
                if not first - 0.2 <= t <= last + 0.2 or (stamps and t <= stamps[-1]):
                    t = stamps[-1] + 0.13 if stamps else first
                    repairs += 1
                    consecutive += 1
                    if consecutive > 10 or t > last + 0.2:
                        raise ValueError(f"{path}: lidar and odometry clocks do not match")
                else:
                    consecutive = 0
                while sample is not None and sample.ts <= t:
                    if sample.ts < stamp:
                        raise ValueError(f"{path}: out-of-order odometry")
                    stamp = sample.ts
                    p = sample.data
                    pose = [*p.position.to_tuple(), *p.orientation.to_tuple()]
                    sample = next(samples, None)
                if t - stamp > 0.3:
                    pose = missing
                points = scan.data.points_f32()
                checksums.append(crc32(np.ascontiguousarray(points)))
                stamps.append(t)
                poses.append(pose)
                hits.append(columns(points, pose[2]))
    finally:
        store.stop()
    if not stamps:
        raise ValueError(f"{path}: empty lidar stream")
    ts = np.asarray(stamps)
    xy = np.asarray(poses)[:, :2]
    goals = goals_at(ts, xy)
    frames = np.flatnonzero(np.isfinite(goals[:, :, 0]).any(axis=1))
    if not len(frames):
        raise NoDestinationsError(f"{path.name}: no later destinations with usable odometry")
    np.savez_compressed(
        folder / "frames", ts=ts, poses=poses, checksums=checksums, goals=goals, repairs=repairs
    )
    np.savez_compressed(folder / "evidence", **{str(i): evidence(ts, xy, hits, i) for i in frames})
    return repairs


def stream_scans(path: Path, pipe: BinaryIO) -> None:
    """Use the same read-only decoder on both sides."""
    store = SqliteStore(path=path, immutable=True)
    try:
        with closing(iter(store.stream("lidar", PointCloud2))) as lidar:
            for scan in lidar:
                points = np.ascontiguousarray(scan.data.points_f32())
                pipe.write(points.nbytes.to_bytes(4, "little"))
                pipe.write(points.tobytes())
    finally:
        store.stop()
