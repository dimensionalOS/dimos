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

"""A task for a robot-use agent, published by the robot (or its benchmark), carried as JSON."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from typing import ClassVar

from dimos.msgs.raw.std_msgs.String import String as LCMString


@dataclass(frozen=True)
class RobotTask:
    """A task for the robot-use agent, and where its episode logs go.

    Attributes:
        instruction: What to do, in a sentence.
        detailed_instruction: More detail, if any.
        step_limit: Control steps the task may use, if limited (a benchmark's budget).
        task_name: A short name for logs.
        log_dir: The episode's log folder; every module appends to its ``events.jsonl``.
        episode: Counts tasks; a new number is a new task.
        over: The episode has ended (the robot no longer takes commands).
    """

    msg_name: ClassVar[str] = "agent_msgs.RobotTask"

    instruction: str
    detailed_instruction: str = ""
    step_limit: int | None = None
    task_name: str | None = None
    log_dir: str | None = None
    episode: int = 0
    over: bool = False

    def lcm_encode(self) -> bytes:
        return LCMString(data=json.dumps(asdict(self))).lcm_encode()  # type: ignore[no-any-return]

    @classmethod
    def lcm_decode(cls, data: bytes) -> RobotTask:
        return cls(**json.loads(LCMString.lcm_decode(data).data))
