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

from contextvars import ContextVar
import math
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from dimos.memory.store.base import Store
    from dimos.memory.stream import Stream
    from dimos.msgs.geometry_msgs.Quaternion import Quaternion
    from dimos.msgs.geometry_msgs.Transform import Transform
    from dimos.msgs.geometry_msgs.Vector3 import Vector3


# Whether the grader found each requested body. A shared recording can grow after grading.
bodies_asked_for: ContextVar[dict[str, bool]] = ContextVar("bodies_asked_for")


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
    asked = bodies_asked_for.get({})
    for body in bodies:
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
            asked[name] = True
            frame.setdefault(name, transform)
            if all(body in frame for body in bodies):
                return tuple(frame[body] for body in bodies)
    if len(bodies) == 1:
        raise LookupError(f"No pose for body {bodies[0]!r}; is it in tracked_bodies?")
    raise LookupError(f"No joint observation of {bodies!r}")
