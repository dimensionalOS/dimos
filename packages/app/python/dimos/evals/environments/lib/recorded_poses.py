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

"""Ground-truth object poses that a simulator published on ``body_poses``, and odometry."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass
import math
import pickle
import sqlite3
import struct
from typing import TYPE_CHECKING, Any, cast

from dimos.evals.types import Lift

if TYPE_CHECKING:
    from dimos.evals.types import OperatorAnswer, Outcome
    from dimos.memory.store.base import Store
    from dimos.memory.stream import Stream
    from dimos.msgs.geometry_msgs.Quaternion import Quaternion
    from dimos.msgs.geometry_msgs.Transform import Transform
    from dimos.msgs.geometry_msgs.Vector3 import Vector3


# Every body a grader asks for, found or not. Scorers turn a missing one into a 0, the score of a
# miss, so the runner keeps the names to tell the two apart.
bodies_asked_for: ContextVar[list[str]] = ContextVar("bodies_asked_for")


@dataclass
class LiftReading:
    """Only the case's own scorer may report a lift, never part of a compound grade."""

    grade: Callable[[Outcome], float | OperatorAnswer]
    lift: Lift | None = None


lift_reading: ContextVar[LiftReading | None] = ContextVar("lift_reading", default=None)


def is_finite_pose(position: Vector3, rotation: Quaternion) -> bool:
    """False if any number in it is NaN or infinite, as after a simulation blew up."""
    return all(map(math.isfinite, position.to_tuple() + rotation.to_tuple()))


def last_pose(odometry: Stream[Any]) -> Any:
    """The pose that was saved last, even if the clock was set back before it.

    One without a place is skipped. The height or the heading may be missing.
    """
    for record in odometry.order_by("id", desc=True):
        if math.isfinite(record.data.position.x) and math.isfinite(record.data.position.y):
            return record.data
    raise LookupError("No odometry recorded")


def last_body_transform(recording: Store, body: str) -> Transform:
    """The newest ``world -> body`` transform in the recording."""
    return next(_body_transforms(recording, body, newest=True))[1]


def first_body_transform(recording: Store, body: str) -> Transform:
    """The oldest ``world -> body`` transform in the recording."""
    return next(_body_transforms(recording, body))[1]


def _body_transforms(
    recording: Store,
    body: str,
    *,
    newest: bool = False,
    check_stamp: Callable[[float], None] | None = None,
) -> Iterator[tuple[float, Transform]]:
    bodies_asked_for.get([]).append(body)
    if "body_poses" not in recording.streams:
        raise LookupError("No body_poses recorded")
    # In the order they were saved. If the clock is set back during a run, the timestamps are not.
    found = False
    for record in recording.streams.body_poses.order_by("id", desc=newest):
        if check_stamp is not None:
            check_stamp(record.ts)
        matched = False
        for transform in record.data.transforms:
            if transform.child_frame_id == body and is_finite_pose(
                transform.translation, transform.rotation
            ):
                if matched:
                    raise ValueError(f"Multiple poses for {body!r} in one message")
                found = matched = True
                yield record.ts, cast("Transform", transform)
    if not found:
        raise LookupError(f"No pose for body {body!r}; is it in tracked_bodies?")


@contextmanager
def check_recording_data() -> Iterator[None]:
    """Treat missing blobs and truncated LCM, pickle or LZ4 messages as unreadable data."""
    try:
        yield
    except (KeyError, struct.error, EOFError, pickle.UnpicklingError, RuntimeError) as error:
        # lz4.frame reports frame errors as plain RuntimeError.
        if isinstance(error, RuntimeError) and "LZ4F_" not in str(error):
            raise
        raise ValueError("missing or truncated recording data") from error


def lift_rise(recording: Store, body: str, by_m: float, grade: Callable[[Outcome], float]) -> float:
    """Final rise for scoring. Only a direct lift grade can describe the whole case."""
    reading = lift_reading.get()
    if reading is not None and reading.grade is grade:
        try:
            with check_recording_data():
                rise, reading.lift = _measure_lift(recording, body, by_m)
        except (sqlite3.DatabaseError, ImportError, AttributeError, ValueError):
            # An unreadable or ambiguous middle row need not affect the endpoints.
            # Fall back to the original lookups, preserving their errors too.
            reading.lift = None
        else:
            return rise
    start = first_body_transform(recording, body).translation.z
    return last_body_transform(recording, body).translation.z - start


def _measure_lift(recording: Store, body: str, by_m: float) -> tuple[float, Lift | None]:
    previous = -math.inf
    timed = True

    def check_stamp(stamp: float) -> None:
        nonlocal previous, timed
        # SQLite can return bytes for a timestamp written as a NumPy scalar.
        if isinstance(stamp, (int, float)) and previous < stamp < math.inf:
            previous = stamp
        else:
            timed = False

    poses = _body_transforms(recording, body, check_stamp=check_stamp)
    peak_ts, first = next(poses)
    start = peak = end = first.translation.z
    count = 1
    for stamp, pose in poses:
        count += 1
        if pose.frame_id != first.frame_id:
            raise ValueError(f"Frame changed for {body!r}")
        end = pose.translation.z
        if end > peak:
            peak, peak_ts = end, stamp
    rise = end - start
    if count < 2 or by_m <= 0 or not all(map(math.isfinite, (by_m, peak - start, rise))):
        return rise, None
    return rise, Lift(
        body=body,
        by_m=float(by_m),
        peak_m=peak - start,
        end_m=rise,
        peak_ts=peak_ts if timed else None,
    )
