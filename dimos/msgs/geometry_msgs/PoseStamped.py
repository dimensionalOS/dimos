# Copyright 2025-2026 Dimensional Inc.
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

from __future__ import annotations

import math
import time
from typing import TYPE_CHECKING, Any, BinaryIO, TypeAlias, TypedDict

if TYPE_CHECKING:
    from rerun._baseclasses import Archetype

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion, QuaternionConvertable
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3, VectorConvertable
from dimos.msgs.helpers import needs_rerun
from dimos.msgs.raw.geometry_msgs.PoseStamped import PoseStamped as LCMPoseStamped
from dimos.types.timestamped import Timestamped

# Types that can be converted to/from Pose
PoseConvertable: TypeAlias = (
    tuple[VectorConvertable, QuaternionConvertable]
    | LCMPoseStamped
    | dict[str, VectorConvertable | QuaternionConvertable]
)


def sec_nsec(ts):  # type: ignore[no-untyped-def]
    s = int(ts)
    return [s, int((ts - s) * 1_000_000_000)]


class XyzJson(TypedDict):
    x: float
    y: float
    z: float


class PoseJson(TypedDict):
    position: XyzJson
    yaw_deg: float
    heading: str


_HEADINGS = (
    "east",
    "north_east",
    "north",
    "north_west",
    "west",
    "south_west",
    "south",
    "south_east",
)


class PoseStamped(Pose, Timestamped):
    msg_name = "geometry_msgs.PoseStamped"
    ts: float
    frame_id: str

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        """Initialize a stamped pose.

        Takes ``(ts, frame_id)`` positionally, plus every Pose keyword. Any other
        positional form belongs to Pose, so ``PoseStamped(x, y, z)`` and
        ``PoseStamped(x, y, z, qx, qy, qz, qw)`` work as they do on the base class.
        """
        ts: Any
        # A leading number or string is a timestamp; anything else is a Pose argument.
        if args and len(args) < 3 and isinstance(args[0], int | float | str):
            ts = args[0]
            frame_id = args[1] if len(args) > 1 else kwargs.pop("frame_id", "")
            pose_args: tuple[Any, ...] = ()
        else:
            ts = kwargs.pop("ts", None)
            frame_id = kwargs.pop("frame_id", "")
            pose_args = args

        self.frame_id = frame_id
        self.ts = time.time() if ts is None else ts
        super().__init__(*pose_args, **kwargs)

    def lcm_encode(self) -> bytes:
        lcm_mgs = LCMPoseStamped()
        lcm_mgs.pose = self
        [lcm_mgs.header.stamp.sec, lcm_mgs.header.stamp.nsec] = sec_nsec(self.ts)  # type: ignore[no-untyped-call]
        lcm_mgs.header.frame_id = self.frame_id
        return lcm_mgs.lcm_encode()  # type: ignore[no-any-return]

    @classmethod
    def lcm_decode(cls, data: bytes | BinaryIO) -> PoseStamped:
        lcm_msg = LCMPoseStamped.lcm_decode(data)
        return cls(
            ts=lcm_msg.header.stamp.sec + (lcm_msg.header.stamp.nsec / 1_000_000_000),
            frame_id=lcm_msg.header.frame_id,
            position=[lcm_msg.pose.position.x, lcm_msg.pose.position.y, lcm_msg.pose.position.z],
            orientation=[
                lcm_msg.pose.orientation.x,
                lcm_msg.pose.orientation.y,
                lcm_msg.pose.orientation.z,
                lcm_msg.pose.orientation.w,
            ],
        )

    def __str__(self) -> str:
        pos = f"pos=[{self.x:.3f}, {self.y:.3f}, {self.z:.3f}]"
        if self.orientation.is_zero():
            return f"PoseStamped({pos}, orientation=zero)"
        return (
            f"PoseStamped({pos}, "
            f"euler=[{math.degrees(self.roll):.1f}, {math.degrees(self.pitch):.1f}, {math.degrees(self.yaw):.1f}])"
        )

    def to_json(self) -> PoseJson:
        """Position, yaw and an 8-way compass word (+x east, +y north)."""
        yaw_deg = math.degrees(self.yaw)
        return {
            "position": {"x": round(self.x, 2), "y": round(self.y, 2), "z": round(self.z, 2)},
            "yaw_deg": round(yaw_deg, 1),
            "heading": _HEADINGS[round(yaw_deg / 45.0) % 8],
        }

    @needs_rerun
    def to_rerun(self) -> Archetype:
        """Convert to rerun Transform3D format.

        Returns a Transform3D that can be logged to Rerun to position
        child entities in the transform hierarchy. A zero quaternion (no
        heading) is rendered with identity rotation without changing the pose.
        """
        # Lazy import keeps the optional viewer dependency out of message imports.
        import rerun as rr

        orientation = Quaternion() if self.orientation.is_zero() else self.orientation
        return rr.Transform3D(
            translation=[self.x, self.y, self.z],
            rotation=orientation.to_rerun(),
        )

    @needs_rerun
    def to_rerun_arrow(self, length: float = 0.5):  # type: ignore[no-untyped-def]
        """Convert to rerun Arrows3D format for visualization."""
        import rerun as rr

        origin = [[self.x, self.y, self.z]]
        forward = self.orientation.rotate_vector(Vector3(length, 0, 0))
        vector = [[forward.x, forward.y, forward.z]]
        return rr.Arrows3D(origins=origin, vectors=vector)

    def new_transform_to(self, name: str) -> Transform:
        return self.find_transform(
            PoseStamped(
                frame_id=name,
                position=Vector3(0, 0, 0),
                orientation=Quaternion(0, 0, 0, 1),  # Identity quaternion
            )
        )

    def new_transform_from(self, name: str) -> Transform:
        return self.new_transform_to(name).inverse()

    def find_transform(self, other: PoseStamped) -> Transform:
        inv_orientation = self.orientation.conjugate()

        pos_diff = other.position - self.position

        local_translation = inv_orientation.rotate_vector(pos_diff)

        relative_rotation = inv_orientation * other.orientation

        return Transform(
            child_frame_id=other.frame_id,
            frame_id=self.frame_id,
            translation=local_translation,
            rotation=relative_rotation,
        )
