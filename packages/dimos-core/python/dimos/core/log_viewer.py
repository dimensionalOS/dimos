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
import errno
import json
import os
from pathlib import Path
import stat
import time
from typing import TYPE_CHECKING

from dimos.constants import LOG_DIR

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator

_STANDARD_KEYS = {"timestamp", "level", "logger", "event", "func_name", "lineno"}
_LEVEL_COLORS = {"err": "\033[31m", "war": "\033[33m", "deb": "\033[2m"}
_RESET = "\033[0m"


def is_safe_run_id(run_id: str) -> bool:
    """True when *run_id* names one direct child folder without separators or traversal."""
    return (
        isinstance(run_id, str)
        and bool(run_id)
        and run_id not in (".", "..")
        and "/" not in run_id
        and "\\" not in run_id
        and "\x00" not in run_id
    )


def safe_log_file(log_dir: str | Path, *, strict: bool = False) -> Path | None:
    """Return ``<log_dir>/main.jsonl`` when run folder and log file are regular non-symlinks.

    With *strict*, raise ``FileNotFoundError`` instead of returning ``None`` when the folder
    or log file is missing.
    """
    try:
        directory = Path(log_dir)
        if directory.name in ("", ".", "..") or not stat.S_ISDIR(directory.lstat().st_mode):
            return None
        path = directory / "main.jsonl"
        return path if stat.S_ISREG(path.lstat().st_mode) else None
    except FileNotFoundError:
        if strict:
            raise
        return None
    except (OSError, TypeError, ValueError):
        return None


def open_log_fd(path: str | Path, flags: int) -> int:
    """``open()`` opener that fails unless the run folder and the log file are regular non-symlinks.

    ``safe_log_file`` checks with ``lstat`` before the open; this checks as part of the open,
    so a path swapped for a symlink in between is refused instead of read.
    """
    path = Path(path)
    dir_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        # O_NONBLOCK: a FIFO swapped in for the log must not hang the open.
        fd = os.open(path.name, flags | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=dir_fd)
    finally:
        os.close(dir_fd)
    if not stat.S_ISREG(os.fstat(fd).st_mode):
        os.close(fd)
        raise OSError(errno.EINVAL, "not a regular file", str(path))
    os.set_blocking(fd, True)
    return fd


def iter_run_logs(root: Path) -> Iterator[tuple[str, Path]]:
    """Yield ``(run_id, main_jsonl)`` for direct regular non-symlink run folders under *root*."""
    try:
        with os.scandir(root) as entries:
            for entry in entries:
                if is_safe_run_id(entry.name) and (path := safe_log_file(entry.path)) is not None:
                    yield entry.name, path
    except (OSError, TypeError, ValueError):
        return


def resolve_log_path(
    run_id: str = "",
    *,
    domain_id: str | None = None,
    include_legacy: bool = False,
) -> Path | None:
    """Find the requested log, the domain's live log, or the latest stopped log."""
    from dimos.core.run_registry import get_most_recent, list_runs

    # A run leaves the registry when it exits, but its log stays in LOG_DIR.
    if run_id:
        if not is_safe_run_id(run_id):
            return None
        for entry in list_runs(alive_only=False):
            if entry.run_id == run_id:
                return safe_log_file(entry.log_dir)
        return safe_log_file(LOG_DIR / run_id)

    # Prefer alive run in this domain, fall back to most recent stopped run.
    alive = get_most_recent(alive_only=True, domain_id=domain_id, include_legacy=include_legacy)
    if alive is not None:
        return safe_log_file(alive.log_dir) if is_safe_run_id(alive.run_id) else None
    other_alive = list_runs(alive_only=True)
    other_alive_ids = {run.run_id for run in other_alive}
    # Resolved, so a live run registered through a symlinked folder is still excluded.
    other_alive_dirs = {Path(run.log_dir).resolve() for run in other_alive}
    candidates = (
        path
        for name, path in iter_run_logs(LOG_DIR)
        if name not in other_alive_ids
        and (not other_alive_dirs or path.parent.resolve() not in other_alive_dirs)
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


def read_log(path: Path, count: int | None = 50) -> list[str]:
    """Read last *count* lines from a log file (``None`` = all)."""
    with open(path, opener=open_log_fd) as log_file:
        if count is None:
            return log_file.read().splitlines(keepends=True)
        # Only keep the tail — avoids loading the full file into a list.
        return list(deque(log_file, maxlen=count))


def follow_log(
    path: Path, stop: Callable[[], bool] | None = None, *, count: int | None = 50
) -> Iterator[str]:
    """Yield the last *count* lines, then new lines (``None`` = all history).

    *stop* is an optional callable; when it returns ``True`` the
    generator exits cleanly.
    """
    with open(path, opener=open_log_fd) as log_file:
        history: deque[str] = deque(maxlen=count)
        for line in log_file:
            if stop is not None and stop():
                return
            history.append(line)
        for line in history:
            if stop is not None and stop():
                return
            yield line
        while stop is None or not stop():
            line = log_file.readline()
            if line:
                yield line
            else:
                time.sleep(0.1)
