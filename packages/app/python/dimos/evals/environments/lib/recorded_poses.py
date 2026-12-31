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
from contextvars import ContextVar
from dataclasses import dataclass
import math
from typing import TYPE_CHECKING, Any

from dimos.evals.types import Lift

if TYPE_CHECKING:
    from dimos.evals.types import OperatorAnswer, Outcome
    from dimos.memory.store.base import Store
    from dimos.memory.stream import Stream
    from dimos.memory.type.observation import Observation
    from dimos.msgs.geometry_msgs.Quaternion import Quaternion
    from dimos.msgs.geometry_msgs.Transform import Transform
    from dimos.msgs.geometry_msgs.Vector3 import Vector3


# Whether the grader found each requested body. A shared recording can grow after grading.
bodies_asked_for: ContextVar[dict[str, bool]] = ContextVar("bodies_asked_for")
REST_JITTER_M = 0.001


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
    return body_transforms(recording, body)[0]


def first_body_transform(recording: Store, body: str) -> Transform:
    """The oldest ``world -> body`` transform in the recording."""
    return body_transforms(recording, body, newest=False)[0]


def body_transforms(recording: Store, *bodies: str, newest: bool = True) -> tuple[Transform, ...]:
    """Return the requested transforms in order from one complete, finite observation."""
    asked = bodies_asked_for.get(None)
    if asked is not None:
        for body in bodies:
            if isinstance(body, str):
                asked.setdefault(body, False)
    if "body_poses" not in recording.streams:
        raise LookupError("No body_poses recorded")
    # In the order they were saved. If the clock is set back during a run, the timestamps are not.
    for record in recording.streams.body_poses.order_by("id", desc=newest):
        frame: dict[str, Transform] = {}
        for transform in record.data.transforms:
            name = transform.child_frame_id
            if name not in bodies or not is_finite_pose(transform.translation, transform.rotation):
                continue
            if asked is not None and name in asked:
                asked[name] = True
            frame.setdefault(name, transform)
            if all(body in frame for body in bodies):
                return tuple(frame[body] for body in bodies)
    if len(bodies) == 1:
        raise LookupError(f"No pose for body {bodies[0]!r}; is it in tracked_bodies?")
    raise LookupError(f"No joint observation of {bodies!r}")


def checked_records(stream: Stream[Any]) -> Iterator[Observation[Any]]:
    """Read every payload. An eager SQLite join can silently skip a missing blob."""
    # An attached recorder can append more rows while we read this many.
    expected = stream.count()
    count = 0
    for record in stream.limit(expected):
        if record.data is None:  # also forces a lazy decode
            raise ValueError("missing recording payload")
        count += 1
        yield record
    if count < expected:
        raise ValueError("incomplete recording stream")


def lift_rise(recording: Store, body: str, by_m: float, grade: Callable[[Outcome], float]) -> float:
    """Final rise for scoring. Only a direct lift grade can describe the whole case."""
    first = first_body_transform(recording, body)
    start = first.translation.z
    rise = last_body_transform(recording, body).translation.z - start
    reading = lift_reading.get()
    if reading is not None and reading.grade is grade:
        try:
            reading.lift = _measure_lift(recording, body, by_m, first, rise)
        except Exception:
            # A decoder or a malformed middle reading can fail independently of the grade.
            reading.lift = None
    return rise


def _measure_lift(
    recording: Store, body: str, by_m: float, first: Transform, rise: float
) -> Lift | None:
    by_m, end = float(by_m), float(rise)
    if not isinstance(body, str) or by_m <= 0 or not all(map(math.isfinite, (by_m, end))):
        return None
    start = peak = float(first.translation.z)
    peak_ts, previous = 0.0, -math.inf
    timed = complete = True
    count = 0
    for record in checked_records(recording.streams.body_poses.order_by("id")):
        stamp = record.ts
        # SQLite can return bytes for a timestamp written as a NumPy scalar.
        if isinstance(stamp, (int, float)) and previous < stamp < math.inf:
            previous = float(stamp)
        else:
            timed = False

        poses = [pose for pose in record.data.transforms if pose.child_frame_id == body]
        if len(poses) > 1:
            return None
        if not poses or not is_finite_pose(poses[0].translation, poses[0].rotation):
            complete = False
            continue
        pose = poses[0]
        if pose.frame_id != first.frame_id:
            return None
        height = float(pose.translation.z)
        if not count or height > peak:
            peak, peak_ts = height, previous
        count += 1

    if count < 2 or not math.isfinite(peak - start):
        return None
    # With gaps, only a rise beyond resting noise is evidence of a peak.
    if not complete and peak <= start + REST_JITTER_M:
        return None
    return Lift(
        body=body,
        by_m=by_m,
        peak_m=peak - start,
        end_m=end,
        peak_ts=peak_ts if timed else None,
    )
