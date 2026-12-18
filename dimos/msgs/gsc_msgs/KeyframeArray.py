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

"""New keyframes: each one's node id, data time, raw odometry pose and the box around its scans (GscPGO's new_keyframe)."""

from __future__ import annotations

from typing import BinaryIO

from dimos.msgs.raw.gsc_msgs.Keyframe import Keyframe
from dimos.msgs.raw.gsc_msgs.KeyframeArray import KeyframeArray as LCMKeyframeArray
from dimos.msgs.raw.std_msgs.Header import Header


class KeyframeArray(LCMKeyframeArray):  # type: ignore[misc]
    msg_name = "gsc_msgs.KeyframeArray"

    def __init__(
        self,
        header: Header | None = None,
        keyframes: list[Keyframe] | None = None,
    ) -> None:
        self.header = header if header is not None else Header()
        self.keyframes = list(keyframes or [])

    @property
    def keyframes_length(self) -> int:
        return len(self.keyframes)

    @keyframes_length.setter
    def keyframes_length(self, _: int) -> None:
        pass

    @classmethod
    def lcm_decode(cls, data: bytes | BinaryIO) -> KeyframeArray:
        msg = LCMKeyframeArray.lcm_decode(data)
        return cls(msg.header, list(msg.keyframes))
