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

"""The keyframes one pose-graph solve moved: each one's pose before and the delta (GscPGO's loop_closure_event)."""

from __future__ import annotations

from typing import BinaryIO

from dimos.msgs.raw.gsc_msgs.LoopClosureEvent import LoopClosureEvent as LCMLoopClosureEvent
from dimos.msgs.raw.gsc_msgs.PoseChange import PoseChange
from dimos.msgs.raw.std_msgs.Header import Header


class LoopClosureEvent(LCMLoopClosureEvent):  # type: ignore[misc]
    msg_name = "gsc_msgs.LoopClosureEvent"

    def __init__(
        self,
        header: Header | None = None,
        changes: list[PoseChange] | None = None,
        version: int = 0,
    ) -> None:
        self.header = header if header is not None else Header()
        self.changes = list(changes or [])
        self.version = version

    @property
    def changes_length(self) -> int:
        return len(self.changes)

    @changes_length.setter
    def changes_length(self, _: int) -> None:
        pass

    @classmethod
    def lcm_decode(cls, data: bytes | BinaryIO) -> LoopClosureEvent:
        msg = LCMLoopClosureEvent.lcm_decode(data)
        return cls(msg.header, list(msg.changes), msg.version)
