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

"""What a simulated world observed at one step; packages/dimos-core/msgs/world_msgs/WorldObservations.lcm documents the fields."""

from __future__ import annotations

from typing import BinaryIO

from dimos.constants import NS_PER_SECOND
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.BodyState import BodyState
from dimos.msgs.raw.world_msgs.CborKeyValue import CborKeyValue
from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.WorldObservations import (
    WorldObservations as LCMWorldObservations,
)


class WorldObservations(LCMWorldObservations):  # type: ignore[misc]
    msg_name = "world_msgs.WorldObservations"

    # for _get_field_type() to work when decoding in _decode_one()
    __annotations__ = LCMWorldObservations.__annotations__

    def __init__(
        self,
        ts_ns: int = 0,
        frame: int = 0,
        cbor_key_values: list[CborKeyValue] | None = None,
        body_states: list[BodyState] | None = None,
        joint_states: list[JointState] | None = None,
    ) -> None:
        cbor_key_values = list(cbor_key_values or [])
        body_states = list(body_states or [])
        joint_states = list(joint_states or [])
        super().__init__(
            timestamp=Time(*divmod(ts_ns, NS_PER_SECOND)),
            frame=frame,
            cbor_key_values=cbor_key_values,
            body_states=body_states,
            joint_states=joint_states,
        )

    # The LCM wire counts, always derived from the lists; the base decoder assigns them.
    @property
    def cbor_key_values_length(self) -> int:
        return len(self.cbor_key_values)

    @cbor_key_values_length.setter
    def cbor_key_values_length(self, _: int) -> None:
        pass

    @property
    def body_states_length(self) -> int:
        return len(self.body_states)

    @body_states_length.setter
    def body_states_length(self, _: int) -> None:
        pass

    @property
    def joint_states_length(self) -> int:
        return len(self.joint_states)

    @joint_states_length.setter
    def joint_states_length(self, _: int) -> None:
        pass

    @classmethod
    def lcm_decode(cls, data: bytes | BinaryIO) -> WorldObservations:
        msg = LCMWorldObservations.lcm_decode(data)
        return cls(
            msg.timestamp.sec * NS_PER_SECOND + msg.timestamp.nsec,
            msg.frame,
            list(msg.cbor_key_values),
            list(msg.body_states),
            list(msg.joint_states),
        )

    @property
    def ts_ns(self) -> int:
        return int(self.timestamp.sec * NS_PER_SECOND + self.timestamp.nsec)

    @property
    def ts(self) -> float:
        return self.ts_ns / NS_PER_SECOND
