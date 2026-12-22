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
from functools import partial
import json
from operator import itemgetter
import os
from pathlib import Path, PosixPath
import stat
import time
from typing import TYPE_CHECKING

from dimos.constants import LOG_DIR
from dimos.core import run_registry
from dimos.core.run_registry import is_safe_run_id

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator, Sequence

    from dimos.core.run_registry import RunEntry

_STANDARD_KEYS = {"timestamp", "level", "logger", "event", "func_name", "lineno"}
_LEVEL_COLORS = {"err": "\033[31m", "war": "\033[33m", "deb": "\033[2m"}
_RESET = "\033[0m"


class _LogPath(PosixPath):
    """Keep the selected file's identity even when a configured root is a symlink."""

    identity: tuple[int, int]


def _single_log(info: os.stat_result) -> bool:
    return stat.S_ISREG(info.st_mode) and info.st_nlink == 1


def safe_log_file(log_dir: str | Path, *, strict: bool = False) -> _LogPath | None:
    """Return ``<log_dir>/main.jsonl`` when run folder and log file are regular non-symlinks.

    With *strict*, raise ``FileNotFoundError`` instead of returning ``None`` when the folder
    or log file is missing.
    """
    try:
        directory = Path(log_dir)
        if directory.name in ("", ".", "..") or not stat.S_ISDIR(directory.lstat().st_mode):
            return None
        path = _LogPath(directory, "main.jsonl")
        info = path.lstat()
        if not _single_log(info):
            return None
        path.identity = info.st_dev, info.st_ino
        return path
    except FileNotFoundError:
        if strict:
            raise
        return None
    except (OSError, TypeError, ValueError):
        return None


def resolved_log_dir(directory: str | Path) -> Path | None:
    """Resolve aliases for directory comparisons only, never for opening a log."""
    try:
        return Path(directory).resolve(strict=True)
    except (OSError, RuntimeError, TypeError, ValueError):
        return None


def log_opener(path: Path) -> Callable[[str, int], int]:
    # open() passes its opener a string, losing the identity captured during selection.
    if isinstance(path, _LogPath):
        return partial(open_log_fd, expected=path.identity)
    return open_log_fd


def open_log_fd(path: str | Path, flags: int, *, expected: tuple[int, int] | None = None) -> int:
    """``open()`` opener that fails unless the run folder and the log file are regular non-symlinks.

    ``safe_log_file`` checks with ``lstat`` before the open; this checks as part of the open,
    so a path swapped for a symlink in between is refused instead of read.
    """
    path = Path(path)
    # O_PATH (Linux) and O_SEARCH (macOS) let us open a known file without listing the folder.
    access = getattr(os, "O_PATH", getattr(os, "O_SEARCH", os.O_RDONLY))
    dir_fd = os.open(path.parent, access | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        # O_NONBLOCK: a FIFO swapped in for the log must not hang the open.
        fd = os.open(path.name, flags | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=dir_fd)
    finally:
        os.close(dir_fd)
    try:
        info = os.fstat(fd)
        changed = expected is not None and (info.st_dev, info.st_ino) != expected
        if changed or not _single_log(info):
            raise OSError(errno.EINVAL, "log changed or has multiple links", str(path))
        os.set_blocking(fd, True)
    except BaseException:
        os.close(fd)
        raise
    return fd


def iter_run_logs(root: Path, requested: str | None = None) -> Iterator[tuple[str, _LogPath]]:
    """Yield ``(run_id, main_jsonl)`` for direct regular non-symlink run folders under *root*."""
    if requested is not None:
        if is_safe_run_id(requested) and (path := safe_log_file(root / requested)):
            yield requested, path
        return
    try:
        with os.scandir(root) as entries:
            for entry in entries:
                if is_safe_run_id(entry.name) and (path := safe_log_file(entry.path)) is not None:
                    yield entry.name, path
    except (OSError, TypeError, ValueError):
        return


def iter_log_files(
    roots: Sequence[Path],
    registered: Sequence[RunEntry],
    states: dict[str, bool | None],
    *,
    requested: str | None = None,
    registered_only: bool = False,
) -> Iterator[tuple[str, Path]]:
    """Only a stopped run with a missing registered log may use a saved copy."""
    reserved: set[str] = set()
    owners: dict[tuple[int, int], str | None] = {}
    files: dict[str, _LogPath] = {}
    resolved_roots = {resolved_log_dir(root) for root in roots}
    resolved_roots.discard(None)
    for run in registered:
        if not is_safe_run_id(run.run_id):
            continue
        state = states[run.run_id]
        try:
            file = safe_log_file(run.log_dir, strict=True)
        except FileNotFoundError:
            if state is not False:
                reserved.add(run.run_id)
            continue
        reserved.add(run.run_id)
        if file is None:
            # An unsafe live or uncertain alias still reserves its target. Never read through it.
            if state is False:
                continue
            try:
                info = (Path(run.log_dir) / "main.jsonl").stat()
            except (OSError, TypeError, ValueError):
                continue
            identity = info.st_dev, info.st_ino
        else:
            identity = file.identity
            # A real custom folder is fine, but a different run directly under a
            # discovery root already has an ID of its own.
            conflict = (
                file.parent.name != run.run_id
                and resolved_log_dir(file.parent.parent) in resolved_roots
            )
            if not conflict and state is not None and (state or not registered_only):
                files[run.run_id] = file
        owners[identity] = run.run_id if identity not in owners else None

    for run_id, file in files.items():
        if (requested is None or requested == run_id) and owners[file.identity] == run_id:
            yield run_id, file
    if registered_only or requested in reserved:
        return
    for root in roots:
        for run_id, file in iter_run_logs(root, requested):
            if run_id not in reserved and file.identity not in owners:
                yield run_id, file


def find_run_log(
    run_id: str, roots: Sequence[Path], *, registered_only: bool = False
) -> Path | None:
    """Look up one ID without listing the archive. Active reads require a live registration."""
    if not is_safe_run_id(run_id):
        return None
    registered = run_registry.list_runs(alive_only=False)
    files = iter_log_files(
        roots,
        registered,
        run_registry.run_states(registered),
        requested=run_id,
        registered_only=registered_only or not roots,
    )
    return next((path for _, path in files), None)


def resolve_log_path(
    run_id: str = "",
    *,
    domain_id: str | None = None,
    include_legacy: bool = False,
) -> Path | None:
    """Find the requested log, the domain's live log, or the latest stopped log."""
    # A run leaves the registry when it exits, but its log stays in LOG_DIR.
    if run_id:
        return find_run_log(run_id, [LOG_DIR])

    # Prefer alive run in this domain, fall back to most recent stopped run.
    registered = run_registry.list_runs(alive_only=False)
    states = run_registry.run_states(registered)
    live = [run for run in registered if states[run.run_id] is not False]
    scoped = [
        run
        for run in live
        if run_registry._matches_domain(run, domain_id, include_legacy=include_legacy)
    ]
    alive = run_registry.select_run(scoped, domain_id=domain_id)
    if alive is not None:
        selected = iter_log_files(
            [LOG_DIR], registered, states, requested=alive.run_id, registered_only=True
        )
        return next((path for _, path in selected), None)
    files = iter_log_files([LOG_DIR], registered, states)
    candidates = ((name, path) for name, path in files if not states.get(name))
    # A custom directory's name need not be the timestamped run ID.
    newest = max(candidates, key=itemgetter(0), default=None)
    return newest[1] if newest else None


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
    with open(path, opener=log_opener(path)) as log_file:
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
    with open(path, opener=log_opener(path)) as log_file:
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
