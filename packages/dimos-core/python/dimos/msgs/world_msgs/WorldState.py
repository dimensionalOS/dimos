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

"""WorldState, decoded with its body and joint rows read in place into numpy arrays instead of one object per row."""

from __future__ import annotations

from collections.abc import Callable, Iterator, Sequence
import importlib
from io import BytesIO
import struct
from typing import Any, Generic, TypeVar, overload

import numpy as np

from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.BodyState import BodyState
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.WorldState import WorldState as LCMWorldState

# Big-endian numpy and struct codes of the LCM primitive types the generated classes name.
_PRIMITIVE_DTYPES = {"int64_t": ">i8", "int32_t": ">i4", "double": ">f8", "boolean": ">i1"}
_PRIMITIVE_STRUCT = {"int64_t": "q", "int32_t": "i", "double": "d", "boolean": "b"}


def _generated(typename: str) -> Any:
    package, _, name = typename.partition(".")
    return getattr(importlib.import_module(f"dimos.msgs.raw.{package}.{name}"), name)


def _wire_dtype(message: Any) -> list[tuple[str, Any]]:
    """A generated fixed-size message's fields as a numpy record layout, as LCM lays them on the wire."""
    return [
        (slot, _PRIMITIVE_DTYPES.get(typename) or _wire_dtype(_generated(typename)))
        for slot, typename in zip(message.__slots__, message.__typenames__, strict=True)
    ]


def _wire_struct(message: Any, slots: Sequence[str]) -> str:
    return "".join(
        _PRIMITIVE_STRUCT.get(typename)
        or _wire_struct(_generated(typename), _generated(typename).__slots__)
        for slot, typename in zip(message.__slots__, message.__typenames__, strict=True)
        if slot in slots
    )


# world_msgs.BodyState and world_msgs.JointState as they lie on the wire, rows back to back
BODY_DTYPE = np.dtype(_wire_dtype(BodyState))
JOINT_DTYPE = np.dtype(_wire_dtype(JointState))
COUNT = struct.Struct(">i")
_LEADING_SLOTS = LCMWorldState.__slots__[: LCMWorldState.__slots__.index("bodies_length")]
# sequence, model_revision, incremental and base_sequence, after the timestamp
SCALARS = struct.Struct(">" + _wire_struct(LCMWorldState, _LEADING_SLOTS[1:]))
# std_msgs.Time and the scalars above, before the bodies
LEADING_FIELDS = struct.Struct(">" + _wire_struct(LCMWorldState, _LEADING_SLOTS))

Row = TypeVar("Row")


class Records(Sequence[Row], Generic[Row]):
    """Rows read in place from the wire; the generated objects are built only when a row is indexed."""

    def __init__(self, records: np.ndarray, row_type: Any) -> None:
        self.records = records
        self._row_type = row_type
        self._rows: list[Row] | None = None

    def _built(self) -> list[Row]:
        if self._rows is None:
            decode: Callable[[BytesIO], Row] = self._row_type._decode_one
            self._rows = [decode(BytesIO(record.tobytes())) for record in self.records]
        return self._rows

    def __len__(self) -> int:
        return len(self.records)

    @overload
    def __getitem__(self, index: int) -> Row: ...
    @overload
    def __getitem__(self, index: slice) -> list[Row]: ...
    def __getitem__(self, index: int | slice) -> Row | list[Row]:
        return self._built()[index]

    def __iter__(self) -> Iterator[Row]:
        return iter(self._built())

    def __eq__(self, other: object) -> bool:
        return list(self) == other if isinstance(other, (list, Records)) else NotImplemented


def records(dtype: np.dtype, ids: Sequence[int], values: np.ndarray) -> np.ndarray:
    """Wire rows of ``dtype`` (BODY_DTYPE or JOINT_DTYPE): each id followed by its row of ``values``."""
    rows = np.empty(len(ids), dtype)
    rows.view(">f8").reshape(len(ids), dtype.itemsize // 8)[:, 1:] = values
    rows["entity_id"] = ids
    return rows


class WorldState(LCMWorldState):  # type: ignore[misc]
    msg_name = "world_msgs.WorldState"

    # for _get_field_type() to work when decoding in _decode_one()
    __annotations__ = LCMWorldState.__annotations__

    @staticmethod
    def _rows(data: bytes) -> tuple[np.ndarray, np.ndarray, int]:
        fingerprint = LCMWorldState._get_packed_fingerprint()
        if data[: len(fingerprint)] != fingerprint:
            raise ValueError("not a world_msgs.WorldState")
        offset = len(fingerprint) + LEADING_FIELDS.size
        (body_count,) = COUNT.unpack_from(data, offset)
        offset += COUNT.size
        bodies = np.frombuffer(data, BODY_DTYPE, body_count, offset)
        offset += body_count * BODY_DTYPE.itemsize
        (joint_count,) = COUNT.unpack_from(data, offset)
        offset += COUNT.size
        joints = np.frombuffer(data, JOINT_DTYPE, joint_count, offset)
        return bodies, joints, offset + joint_count * JOINT_DTYPE.itemsize

    def lcm_encode(self) -> bytes:
        """As the generated encoder, writing Records rows as they are."""
        if not (isinstance(self.bodies, Records) and isinstance(self.joints, Records)):
            return bytes(super().lcm_encode())
        buffer = BytesIO()
        buffer.write(LCMWorldState._get_packed_fingerprint())
        self.timestamp._encode_one(buffer)
        buffer.write(
            SCALARS.pack(self.sequence, self.model_revision, self.incremental, self.base_sequence)
        )
        for rows in (self.bodies, self.joints):
            buffer.write(COUNT.pack(len(rows)))
            buffer.write(rows.records.tobytes())
        buffer.write(COUNT.pack(len(self.cbor_observations)))
        for observation in self.cbor_observations:
            observation._encode_one(buffer)
        return buffer.getvalue()

    @classmethod
    def lcm_decode(cls, data: bytes) -> WorldState:
        """As the generated decoder, but bodies and joints are Records over the wire bytes."""
        data = bytes(data)
        bodies, joints, offset = cls._rows(data)
        sec, nsec, sequence, revision, incremental, base = LEADING_FIELDS.unpack_from(
            data, len(cls._get_packed_fingerprint())
        )
        buffer = BytesIO(data)
        buffer.seek(offset)
        (count,) = COUNT.unpack(buffer.read(COUNT.size))
        observations = [CborObservation._decode_one(buffer) for _ in range(count)]
        return cls(
            timestamp=Time(sec=sec, nsec=nsec),
            sequence=sequence,
            model_revision=revision,
            incremental=bool(incremental),
            base_sequence=base,
            bodies_length=len(bodies),
            bodies=Records[BodyState](bodies, BodyState),
            joints_length=len(joints),
            joints=Records[JointState](joints, JointState),
            cbor_observations_length=count,
            cbor_observations=observations,
        )
