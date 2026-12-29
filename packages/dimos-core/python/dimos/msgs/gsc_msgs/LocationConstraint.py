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

"""LocationConstraint: THE constraint message — factor injection AND map bridging.

The consolidation of the old ``MapConstraint`` (multi-map bridging) into the
GTSAM-shaped constraint (Jeff): one message serves both consumers.

- The PGO turns one into its own pose node (placed from interpolated odometry at
  ``ts``) and a ``BetweenFactor(node, location)`` whose noise model is
  ``covariance`` directly.
- MultiMap bridges maps through them: two maps observing the same ``to_id`` are
  bridgeable (the shared location IS the bridge anchor), with ``map_id`` naming
  which map's frame system each observation lives in.

Field meanings:
- ``to_id``: the location variable's identity — URL-like or a random UUID
  (e.g. ``apriltag://36h11/40cm/5``, ``reloc://map0/dim_city``, ``gps://fix``).
  The URL form encodes the exact source so identical tag numbers from different
  families/sizes can't false-bridge. Constraints sharing a ``to_id`` observe the
  same variable — which is what closes loops and bridges maps.
- ``map_id``: which map's frame system this observation is in (multi-map
  bridging). Single-graph consumers (the PGO) ignore it; ``""`` is fine there.
- ``frame_id``: the "from" — the OBSERVATION frame the ``pose`` is relative to
  (camera frame for a tag, odom frame for a reloc fix), NOT the map root, so the
  uncertainty stays honest. MultiMap resolves it to the map root via the map's
  recorded tf at ``ts``; the PGO currently enforces ``frame_id == body_frame``.
- ``pose``: the relative transform ``frame_id -> location``.
- ``covariance``: 6x6 measurement covariance in GTSAM Pose3 tangent order
  ``[rot(3), trans(3)]`` (row-major, 36 values). A DOF the source does not
  measure (e.g. a position-only fix's rotation) gets a variance of -1 (the ROS
  convention; 0 or inf also work): consumers give it no weight.
- ``constraint_instance_id``: identifies this specific external instance. A
  later constraint reusing the same instance id REPLACES the earlier one
  (rolling revision — e.g. a perceiver refining a tag lock); a fresh id per
  event means additive observations (e.g. successive reloc fixes, which
  averaging consumers want to keep). This subsumes the old ``replacement``
  time-window mechanism.
- ``kind``: optional coarse category ("apriltag"/"reloc"/"ui_click"/...). When
  left empty it defaults to the ``to_id`` URL scheme (``reloc://...`` ->
  ``"reloc"``), so URL-style producers get it for free.
- ``inlier_probability``: optional prior probability that the constraint is
  real rather than an outlier (a false detection, a moved marker), NOT its
  noise (that is ``covariance``). ``0`` (or NaN, or absent on older payloads)
  means unset: the consumer uses its own default. ``1`` means a known inlier
  that robust estimation must never reject.
"""

from __future__ import annotations

import struct
import time
from typing import BinaryIO

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.types.timestamped import Timestamped

# pose degrees of freedom: rotation(3) + translation(3)
_POSE_DOF = 6
# 6x6 covariance, row-major
_COVARIANCE_LENGTH = _POSE_DOF * _POSE_DOF
# leading length-prefixed strings: to_id, frame_id, constraint_instance_id
_HEAD_TEXT_COUNT = 3


def _identity_covariance() -> list[float]:
    """A neutral, non-degenerate default: unit variance on every DOF."""
    cov = [0.0] * _COVARIANCE_LENGTH
    for axis in range(_POSE_DOF):
        cov[axis * _POSE_DOF + axis] = 1.0
    return cov


class LocationConstraint(Timestamped):
    msg_name = "gsc_msgs.LocationConstraint"

    ts: float
    to_id: str  # location variable id — URL-like or UUID; the bridge/loop key
    map_id: str  # whose frame system (multi-map); "" for single-graph consumers
    frame_id: str  # the "from": the observation frame the pose is relative to
    kind: str  # optional category; defaults to the to_id URL scheme
    constraint_instance_id: str  # same id -> replaces the earlier instance
    pose: Pose  # relative transform frame_id -> location
    covariance: list[float]  # 6x6 row-major, tangent order [rot(3), trans(3)]
    inlier_probability: float  # prior chance it is real, not an outlier; 0 = unset

    def __init__(
        self,
        to_id: str = "",
        frame_id: str = "",
        pose: Pose | None = None,
        covariance: list[float] | None = None,
        constraint_instance_id: str = "",
        map_id: str = "",
        kind: str = "",
        ts: float = 0.0,
        inlier_probability: float = 0.0,
    ) -> None:
        self.ts = ts if ts != 0 else time.time()
        self.to_id = to_id
        self.map_id = map_id
        scheme, separator, _ = to_id.partition("://")
        self.kind = kind or (scheme if separator else "")
        self.frame_id = frame_id
        self.constraint_instance_id = constraint_instance_id
        self.inlier_probability = inlier_probability
        self.pose = pose if pose is not None else Pose()
        if covariance is None:
            self.covariance = _identity_covariance()
        else:
            if len(covariance) != _COVARIANCE_LENGTH:
                raise ValueError(
                    f"covariance must be {_COVARIANCE_LENGTH} values (6x6 row-major), "
                    f"got {len(covariance)}"
                )
            self.covariance = list(covariance)

    def lcm_encode(self) -> bytes:
        parts: list[bytes] = [struct.pack(">d", self.ts)]
        for text in (self.to_id, self.frame_id, self.constraint_instance_id):
            encoded = text.encode("utf-8")
            parts.append(struct.pack(">I", len(encoded)))
            parts.append(encoded)
        pose = self.pose
        parts.append(
            struct.pack(
                ">7d",
                pose.position.x,
                pose.position.y,
                pose.position.z,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            )
        )
        parts.append(struct.pack(">36d", *self.covariance))
        # map_id, kind, then inlier_probability ride at the tail so older payloads and decoders still read the message
        for text in (self.map_id, self.kind):
            encoded = text.encode("utf-8")
            parts.append(struct.pack(">I", len(encoded)))
            parts.append(encoded)
        parts.append(struct.pack(">d", self.inlier_probability))
        return b"".join(parts)

    @classmethod
    def lcm_decode(cls, data: bytes | BinaryIO) -> LocationConstraint:
        buf = data if isinstance(data, (bytes, bytearray)) else data.read()
        offset = 0
        (ts,) = struct.unpack_from(">d", buf, offset)
        offset += 8
        texts: list[str] = []
        for _ in range(_HEAD_TEXT_COUNT):
            (length,) = struct.unpack_from(">I", buf, offset)
            offset += 4
            texts.append(buf[offset : offset + length].decode("utf-8"))
            offset += length
        to_id, frame_id, constraint_instance_id = texts
        px, py, pz, qx, qy, qz, qw = struct.unpack_from(">7d", buf, offset)
        offset += 56
        pose = Pose()
        pose.position = Vector3(px, py, pz)
        pose.orientation = Quaternion(qx, qy, qz, qw)
        covariance = list(struct.unpack_from(">36d", buf, offset))
        offset += _COVARIANCE_LENGTH * 8
        tail: list[str] = []
        for _ in range(2):  # map_id, kind — absent on pre-merge payloads
            if offset + 4 > len(buf):
                tail.append("")
                continue
            (length,) = struct.unpack_from(">I", buf, offset)
            offset += 4
            tail.append(buf[offset : offset + length].decode("utf-8"))
            offset += length
        map_id, kind = tail
        # absent on payloads from before it existed: unset
        inlier_probability = 0.0
        if offset + 8 <= len(buf):
            (inlier_probability,) = struct.unpack_from(">d", buf, offset)
        return cls(
            to_id=to_id,
            frame_id=frame_id,
            pose=pose,
            covariance=covariance,
            constraint_instance_id=constraint_instance_id,
            map_id=map_id,
            kind=kind,
            ts=ts,
            inlier_probability=inlier_probability,
        )
