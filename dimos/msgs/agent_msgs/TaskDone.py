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

"""A robot-use agent's word that it finished a task, carried as JSON."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from typing import ClassVar

from dimos.msgs.raw.std_msgs.String import String as LCMString


@dataclass(frozen=True)
class TaskDone:
    """The robot-use agent has finished a task.

    Attributes:
        episode: The ``RobotTask.episode`` it was working on. A robot that has moved on to a
            new episode (a benchmark restarting a trial) ignores a late one for the old one.
        status: How it ended, e.g. ``"done: ..."`` or ``"over: ..."``.
    """

    msg_name: ClassVar[str] = "agent_msgs.TaskDone"

    episode: int
    status: str

    def lcm_encode(self) -> bytes:
        return LCMString(data=json.dumps(asdict(self))).lcm_encode()  # type: ignore[no-any-return]

    @classmethod
    def lcm_decode(cls, data: bytes) -> TaskDone:
        return cls(**json.loads(LCMString.lcm_decode(data).data))
