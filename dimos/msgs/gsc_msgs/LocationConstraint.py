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
  ``[rot(3), trans(3)]`` (row-major, 36 values). Degenerate DOFs (e.g. a
  position-only fix) get a huge variance on the rotation block.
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
  noise (that is ``covariance``). ``0`` or NaN
  means unset (sent as ``has_inlier_probability`` false): the consumer uses its own default. ``1`` means a known inlier
  that robust estimation must never reject.
"""

from __future__ import annotations

import math
import time
from typing import BinaryIO

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseWithCovarianceStamped import sec_nsec
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.gsc_msgs.LocationConstraint import LocationConstraint as LCMLocationConstraint
from dimos.types.timestamped import Timestamped

# pose degrees of freedom: rotation(3) + translation(3)
_POSE_DOF = 6
# 6x6 covariance, row-major
_COVARIANCE_LENGTH = _POSE_DOF * _POSE_DOF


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
        msg = LCMLocationConstraint()
        msg.header.stamp.sec, msg.header.stamp.nsec = sec_nsec(self.ts)
        msg.header.frame_id = self.frame_id
        msg.to_id = self.to_id
        msg.map_id = self.map_id
        msg.kind = self.kind
        msg.constraint_instance_id = self.constraint_instance_id
        msg.pose = self.pose
        msg.covariance = list(self.covariance)
        msg.has_inlier_probability = (
            not math.isnan(self.inlier_probability) and self.inlier_probability != 0
        )
        msg.inlier_probability = self.inlier_probability if msg.has_inlier_probability else 0.0
        return msg.lcm_encode()  # type: ignore[no-any-return]

    @classmethod
    def lcm_decode(cls, data: bytes | BinaryIO) -> LocationConstraint:
        msg = LCMLocationConstraint.lcm_decode(data)
        pose = Pose()
        pose.position = Vector3(msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)
        pose.orientation = Quaternion(
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        )
        return cls(
            to_id=msg.to_id,
            frame_id=msg.header.frame_id,
            pose=pose,
            covariance=list(msg.covariance),
            constraint_instance_id=msg.constraint_instance_id,
            map_id=msg.map_id,
            kind=msg.kind,
            ts=msg.header.stamp.sec + msg.header.stamp.nsec / 1e9,
            inlier_probability=msg.inlier_probability if msg.has_inlier_probability else 0.0,
        )
