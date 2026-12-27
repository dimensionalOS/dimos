#!/usr/bin/env python3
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

"""String message type."""

from __future__ import annotations

from typing import TYPE_CHECKING, ClassVar

from dimos.msgs.helpers import needs_rerun
from dimos.msgs.raw.std_msgs.String import String as LCMString

if TYPE_CHECKING:
    from rerun._baseclasses import Archetype


class String(LCMString):  # type: ignore[misc]
    """ROS-compatible String message."""

    msg_name: ClassVar[str] = "std_msgs.String"

    def __init__(self, data: str = "") -> None:
        """Initialize String with data value."""
        self.data = data

    @needs_rerun
    def to_rerun(self) -> Archetype:
        import rerun as rr

        return rr.TextLog(self.data)
