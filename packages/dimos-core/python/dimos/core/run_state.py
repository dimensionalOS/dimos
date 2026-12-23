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

"""The state of a run, as a file in its log folder.

The coordinator writes it and `dimos status` reads it. A file can still be read when the
coordinator is stuck or gone, and it needs no bus.
"""

from __future__ import annotations

import os
from pathlib import Path

from pydantic import BaseModel

STATE_FILE = "state.json"

# What a worker reads as when the forkserver died before it. A worker can also exit with it.
UNKNOWN_EXIT_CODE = 255


class WorkerExit(BaseModel):
    """How a worker exited without being asked to."""

    # Negative for a signal.
    code: int
    signal: str | None
    # ISO 8601, in UTC.
    time: str

    @property
    def cause(self) -> str:
        if self.code == UNKNOWN_EXIT_CODE:
            return f"exit code {self.code} or unknown"
        return self.signal or f"exit code {self.code}"


class WorkerState(BaseModel):
    id: int
    pid: int
    modules: list[str]
    exit: WorkerExit | None = None


class RunState(BaseModel):
    workers: list[WorkerState] = []

    def save(self, log_dir: Path) -> None:
        """Replace the file in one step, so that a reader never sees half of it."""
        path = log_dir / STATE_FILE
        # Two fragments of a hosted run can share a log folder.
        partial = path.with_name(f"{path.name}.{os.getpid()}.tmp")
        partial.write_text(self.model_dump_json(indent=2))
        partial.replace(path)

    @classmethod
    def load(cls, log_dir: Path) -> RunState | None:
        """None for a run without the file, or with one that this version cannot read."""
        try:
            return cls.model_validate_json((log_dir / STATE_FILE).read_text())
        except (OSError, ValueError):
            return None
