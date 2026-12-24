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

"""Log viewer for per-run DimOS logs."""

from __future__ import annotations

from collections import deque
from datetime import datetime
import json
import os
from pathlib import Path
import time
from typing import TYPE_CHECKING

from dimos.constants import LOG_DIR
from dimos.core.run_registry import get_most_recent, list_runs

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator

_STANDARD_KEYS = {"timestamp", "level", "logger", "event", "func_name", "lineno"}
_LEVEL_COLORS = {"err": "\033[31m", "war": "\033[33m", "deb": "\033[2m"}
_RESET = "\033[0m"


def resolve_log_path(
    run_id: str = "",
    *,
    domain_id: str | None = None,
    include_legacy: bool = False,
) -> Path | None:
    """Find the requested log, the domain's live log, or the latest stopped log."""
    # A run leaves the registry when it exits, but its log stays in LOG_DIR.
    if run_id:
        for entry in list_runs(alive_only=False):
            if entry.run_id == run_id:
                return _log_path_if_exists(entry.log_dir)
        if Path(run_id).name != run_id or run_id == "..":
            return None
        return _log_path_if_exists(LOG_DIR / run_id)

    # Prefer alive run in this domain, fall back to most recent stopped run.
    alive = get_most_recent(alive_only=True, domain_id=domain_id, include_legacy=include_legacy)
    if alive is not None:
        return _log_path_if_exists(alive.log_dir)
    other_alive_dirs = {Path(run.log_dir).resolve() for run in list_runs(alive_only=True)}
    candidates = (
        path
        for path in LOG_DIR.glob("*/main.jsonl")
        if path.parent.resolve() not in other_alive_dirs
    )
    # Timestamped run IDs sort by start time, matching the registry's ordering.
    return max(candidates, key=lambda path: path.parent.name, default=None)


def format_line(raw: str, *, json_output: bool = False) -> str:
    """Format a JSONL log line for display.

    Default: ``HH:MM:SS [lvl] logger           event  k=v …`` in local time.
    """
    if json_output:
        return raw.rstrip()
    try:
        rec: dict[str, object] = json.loads(raw)
    except json.JSONDecodeError:
        return raw.rstrip()

    ts = str(rec.get("timestamp", ""))
    try:
        # The record stamp is UTC. Print local time, like the console does.
        hms = datetime.fromisoformat(ts.replace("Z", "+00:00")).astimezone().strftime("%H:%M:%S")
    except ValueError:
        hms = ts
    level = str(rec.get("level", "?"))[:3]
    logger = Path(str(rec.get("logger", "?"))).name
    event = str(rec.get("event", ""))
    color = _LEVEL_COLORS.get(level, "")

    extras = " ".join(f"{k}={v}" for k, v in rec.items() if k not in _STANDARD_KEYS)
    line = f"{hms} {color}[{level}]{_RESET} {logger:17} {event}"
    if extras:
        line += f"  {extras}"
    return line


def is_linked_log(path: Path) -> bool:
    """Report linked logs as missing at lookup. The opener enforces this again at read time."""
    return path.parent.is_symlink() or path.is_symlink()


def open_run_log(path: str, flags: int) -> int:
    """Opener for open(): pin the run directory and refuse links at both opens."""
    file = Path(path)
    directory = os.open(file.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        return os.open(file.name, flags | os.O_NOFOLLOW, dir_fd=directory)
    finally:
        os.close(directory)


def read_log(path: Path, count: int | None = 50) -> list[str]:
    """Read last *count* lines from a log file (``None`` = all)."""
    with open(path, opener=open_run_log) as f:
        if count is None:
            return f.read().splitlines(keepends=True)
        return list(deque(f, maxlen=count))


def follow_log(
    path: Path, stop: Callable[[], bool] | None = None, *, count: int | None = 50
) -> Iterator[str]:
    """Yield the last *count* lines, then new lines (``None`` = all history).

    *stop* is an optional callable; when it returns ``True`` the
    generator exits cleanly.
    """
    with open(path, opener=open_run_log) as f:
        history: deque[str] = deque(maxlen=count)
        for line in f:
            if stop is not None and stop():
                return
            history.append(line)
        for line in history:
            if stop is not None and stop():
                return
            yield line
        while stop is None or not stop():
            line = f.readline()
            if line:
                yield line
            else:
                time.sleep(0.1)


def _log_path_if_exists(log_dir: str | Path) -> Path | None:
    path = Path(log_dir) / "main.jsonl"
    return path if not is_linked_log(path) and path.is_file() else None
