# Copyright 2026-2027 Dimensional Inc.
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
    # The ID of the Host, for a fragment of a hosted run.
    host: str | None = None
    workers: list[WorkerState] = []

    def save(self, log_dir: Path) -> None:
        """Replace the file in one step, so that a reader never sees half of it."""
        # Fragments of one hosted run can share a log folder. Each keeps its own file.
        name = STATE_FILE if self.host is None else f"state-{self.host}.json"
        path = log_dir / name
        partial = path.with_name(f"{path.name}.tmp")
        partial.write_text(self.model_dump_json(indent=2))
        partial.replace(path)

    @classmethod
    def load_all(cls, log_dir: Path) -> list[RunState]:
        """The state files of a log folder, without those that this version cannot read.

        A run has one. A hosted run has one for each of its fragments that logs to the folder.
        """
        states = []
        for path in sorted(log_dir.glob("state*.json")):
            try:
                states.append(cls.model_validate_json(path.read_text()))
            except (OSError, ValueError):
                continue
        return states


_host: str | None = None


def set_state_host(host_id: str) -> None:
    """Name the Host that this process runs a fragment for, before its workers start."""
    global _host
    _host = host_id


def state_host() -> str | None:
    return _host
