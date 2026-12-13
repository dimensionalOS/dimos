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

"""Compare two recorded odometry streams in a previously established frame."""

from bisect import bisect_left
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.imitation.dataprep.schema import Episode
from dimos.memory.store.base import Store
from dimos.msgs.nav_msgs.Odometry import Odometry


@dataclass(frozen=True)
class OdometryError:
    """One estimated capture. Missing error values indicate an unpaired observation."""

    time_s: float
    reception_age_s: float | None
    position_m: float | None = None
    orientation_rad: float | None = None
    velocity_m_s: float | None = None


def _pose(msg: Odometry) -> tuple[float, ...]:
    return (*msg.position, *msg.orientation, *msg.linear_velocity)


def compare_odometry(
    store: Store,
    episode: Episode,
    *,
    estimate: str,
    reference: str,
    max_reference_gap_s: float,
) -> tuple[OdometryError, ...]:
    """Pair captures without extrapolation, trajectory alignment or clock fitting.

    Positions and child-frame linear velocities are compared in the parent
    frame. Interpolate the reference using linear translation and shortest
    arc rotation. An exact match does not require either neighbor. Report
    every estimate, including observations in holes or outside overlap.
    """
    if estimate == reference:
        raise ValueError("Choose distinct estimate and reference streams")
    if not math.isfinite(max_reference_gap_s) or max_reference_gap_s <= 0:
        raise ValueError("Require a finite, positive reference gap limit")
    if not math.isfinite(episode.end_ts - episode.start_ts) or episode.end_ts <= episode.start_ts:
        raise ValueError("Require a finite, increasing episode interval")

    frames: tuple[str, str] | None = None
    stamps: list[float] = []
    poses: list[Odometry] = []
    errors: list[OdometryError] = []
    for stream in (reference, estimate):
        if stream not in store.list_streams():
            raise ValueError(f"Missing odometry stream {stream}")
        previous: Odometry | None = None
        for row in store.streams[stream].time_range(episode.start_ts, episode.end_ts):
            msg = row.data
            if not isinstance(msg, Odometry):
                raise ValueError(f"Expected Odometry on {stream}")
            pair = (msg.frame_id, msg.child_frame_id)
            if not all(pair) or pair[0] == pair[1] or (frames is not None and pair != frames):
                raise ValueError(f"Expected the same identified frame pair, got {pair}")
            frames = pair
            if (
                not math.isfinite(row.ts)
                or abs(row.ts - msg.ts) > 1e-6
                or not math.isfinite(msg.ts)
            ):
                raise ValueError(f"Expected the capture timestamp on {stream}")
            if (
                not all(map(math.isfinite, _pose(msg)))
                or abs(math.hypot(*msg.orientation) - 1) > 1e-3
            ):
                raise ValueError(f"Invalid pose or velocity on {stream}")
            if previous is not None and msg.ts <= previous.ts:
                if stream == reference and msg.ts == previous.ts and _pose(msg) == _pose(previous):
                    continue
                raise ValueError(f"Expected increasing capture timestamps on {stream}")
            previous = msg
            if stream == reference:
                stamps.append(msg.ts)
                poses.append(msg)
                continue
            receipt = row.tags.get("reception_ts")
            if "reception_ts" in row.tags and (
                isinstance(receipt, bool)
                or not isinstance(receipt, (int, float))
                or not math.isfinite(receipt)
            ):
                raise ValueError("Invalid reception time")
            age = None if receipt is None else receipt - msg.ts
            elapsed = msg.ts - episode.start_ts
            end = bisect_left(stamps, msg.ts)
            if end < len(stamps) and stamps[end] == msg.ts:
                errors.append(_error(msg, elapsed, age, poses[end], poses[end]))
            elif 0 < end < len(stamps) and stamps[end] - stamps[end - 1] <= max_reference_gap_s:
                errors.append(_error(msg, elapsed, age, poses[end - 1], poses[end]))
            else:
                errors.append(OdometryError(elapsed, age))
        if previous is None:
            raise ValueError(f"No odometry in the episode on {stream}")
    return tuple(errors)


def _error(
    estimate: Odometry, time_s: float, age: float | None, a: Odometry, b: Odometry
) -> OdometryError:
    weight = (estimate.ts - a.ts) / (b.ts - a.ts) if b.ts > a.ts else 0.0
    start, end, observed = (Rotation.from_quat(tuple(m.orientation)) for m in (a, b, estimate))
    rotation = start * Rotation.from_rotvec((start.inv() * end).as_rotvec() * weight)
    position = (1 - weight) * np.array(tuple(a.position)) + weight * np.array(tuple(b.position))
    velocity = (1 - weight) * start.apply(tuple(a.linear_velocity)) + weight * end.apply(
        tuple(b.linear_velocity)
    )
    return OdometryError(
        time_s,
        age,
        float(np.linalg.norm(position - tuple(estimate.position))),
        float((rotation.inv() * observed).magnitude()),
        float(np.linalg.norm(velocity - observed.apply(tuple(estimate.linear_velocity)))),
    )
