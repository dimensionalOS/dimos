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

"""WorldState, plus a fast read of its body and joint rows into numpy arrays without building one object per row."""

from __future__ import annotations

import struct

import numpy as np

from dimos.msgs.raw.world_msgs.WorldState import WorldState as LCMWorldState

VECTOR3 = [("x", ">f8"), ("y", ">f8"), ("z", ">f8")]
TWIST = [("linear", VECTOR3), ("angular", VECTOR3)]
POSE = [
    ("position", VECTOR3),
    ("orientation", [("x", ">f8"), ("y", ">f8"), ("z", ">f8"), ("w", ">f8")]),
]
# world_msgs.BodyState and world_msgs.JointState as they lie on the wire, rows back to back
BODY_DTYPE = np.dtype(
    [("entity_id", ">i8"), ("pose", POSE), ("velocity", TWIST), ("acceleration", TWIST)]
)
JOINT_DTYPE = np.dtype(
    [("entity_id", ">i8"), ("position", ">f8"), ("velocity", ">f8"), ("effort", ">f8")]
)
COUNT = struct.Struct(">i")
# SampleHeader's four int64s before frame_id, then acquired_at_wall_ns and model_revision
SAMPLE_HEADER_NUMBERS = struct.Struct(">qqqq")
WALL_AND_REVISION = struct.Struct(">qq")
INCREMENTAL_AND_BASE = struct.Struct(">bq")


class WorldState(LCMWorldState):  # type: ignore[misc]
    msg_name = "world_msgs.WorldState"

    # for _get_field_type() to work when decoding in _decode_one()
    __annotations__ = LCMWorldState.__annotations__

    @staticmethod
    def rows(data: bytes) -> tuple[np.ndarray, np.ndarray]:
        """The bodies and joints of an encoded WorldState as numpy record arrays (BODY_DTYPE, JOINT_DTYPE), read in place."""
        fingerprint = LCMWorldState._get_packed_fingerprint()
        if data[: len(fingerprint)] != fingerprint:
            raise ValueError("not a world_msgs.WorldState")
        offset = len(fingerprint) + SAMPLE_HEADER_NUMBERS.size
        (frame_id_length,) = COUNT.unpack_from(data, offset)
        offset += COUNT.size + frame_id_length + WALL_AND_REVISION.size + INCREMENTAL_AND_BASE.size
        (body_count,) = COUNT.unpack_from(data, offset)
        offset += COUNT.size
        bodies = np.frombuffer(data, BODY_DTYPE, body_count, offset)
        offset += body_count * BODY_DTYPE.itemsize
        (joint_count,) = COUNT.unpack_from(data, offset)
        joints = np.frombuffer(data, JOINT_DTYPE, joint_count, offset + COUNT.size)
        return bodies, joints
