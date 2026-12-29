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

"""What a simulated world should do before its next physics step; packages/dimos-core/msgs/world_msgs/WorldAction.lcm documents the fields."""

from __future__ import annotations

from typing import BinaryIO

from dimos.constants import NS_PER_SECOND
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.CborKeyValue import CborKeyValue
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.WorldAction import WorldAction as LCMWorldAction


class WorldAction(LCMWorldAction):  # type: ignore[misc]
    msg_name = "world_msgs.WorldAction"

    # for _get_field_type() to work when decoding in _decode_one()
    __annotations__ = LCMWorldAction.__annotations__

    def __init__(
        self,
        ts_ns: int = 0,
        frame: int = 0,
        joint_commands: list[JointCommand] | None = None,
        cbor_key_value_commands: list[CborKeyValue] | None = None,
    ) -> None:
        joint_commands = list(joint_commands or [])
        cbor_key_value_commands = list(cbor_key_value_commands or [])
        super().__init__(
            timestamp=Time(*divmod(ts_ns, NS_PER_SECOND)),
            frame=frame,
            joint_commands=joint_commands,
            cbor_key_value_commands=cbor_key_value_commands,
        )

    # The LCM wire counts, always derived from the lists; the base decoder assigns them.
    @property
    def joint_commands_length(self) -> int:
        return len(self.joint_commands)

    @joint_commands_length.setter
    def joint_commands_length(self, _: int) -> None:
        pass

    @property
    def cbor_key_value_commands_length(self) -> int:
        return len(self.cbor_key_value_commands)

    @cbor_key_value_commands_length.setter
    def cbor_key_value_commands_length(self, _: int) -> None:
        pass

    @classmethod
    def lcm_decode(cls, data: bytes | BinaryIO) -> WorldAction:
        msg = LCMWorldAction.lcm_decode(data)
        return cls(
            msg.timestamp.sec * NS_PER_SECOND + msg.timestamp.nsec,
            msg.frame,
            list(msg.joint_commands),
            list(msg.cbor_key_value_commands),
        )

    @property
    def ts_ns(self) -> int:
        return int(self.timestamp.sec * NS_PER_SECOND + self.timestamp.nsec)

    @property
    def ts(self) -> float:
        return self.ts_ns / NS_PER_SECOND
