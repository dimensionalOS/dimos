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

"""Deletes the logs of old runs, so that the log folder does not fill the disk."""

from __future__ import annotations

import os
from pathlib import Path
import re
import shutil
from stat import S_ISREG
import threading
import time

from filelock import FileLock, Timeout
import psutil

from dimos.constants import (
    LOOSE_LOG_MAX_AGE,
    RUN_LOG_MAX_AGE,
    RUN_LOG_MIN_AGE,
    RUN_LOGS_MAX_BYTES,
)
from dimos.core.run_registry import blueprint_from_run_id, list_runs
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

RUN_LOG = re.compile(r"main\.jsonl(?:\.[1-9][0-9]*)?")
# What a process outside a run logs to, and the files that its rotation leaves.
_LOOSE_FILE = re.compile(r"dimos_\d{8}_\d{6}_(\d+)\.jsonl(\.\d+)?")


def prune_logs(log_root: Path) -> None:
    """Delete the folders of old runs in `log_root`, and the old files of processes outside a run.

    A run folder goes when nothing in it changed for RUN_LOG_MAX_AGE. Then the oldest go until
    the rest is under RUN_LOGS_MAX_BYTES. The folder of a live run stays and is not counted.
    One that changed in the last RUN_LOG_MIN_AGE stays too.
    """
    log_root = log_root.resolve()
    try:
        with FileLock(log_root / ".prune.lock", timeout=0):
            _prune(log_root)
    except Timeout:
        # Another pass is at work here. Each of the two would delete down to the limit from
        # the same count, and together they would delete too much.
        pass


def _prune(log_root: Path) -> None:
    now = time.time()
    in_use = _folders_in_use()
    # A process that is up for weeks can be silent for one of them, and still has its file open.
    live_pids = set(psutil.pids())
    folders: list[tuple[float, int, Path]] = []
    removed_folders = removed_files = removed_bytes = 0

    with os.scandir(log_root) as entries:
        for entry in entries:
            path = Path(entry.path)
            try:
                if entry.is_dir(follow_symlinks=False):
                    if blueprint_from_run_id(entry.name) is None or path in in_use:
                        continue
                    # Rotation can leave only numbered backups if the writer dies.
                    with os.scandir(path) as files:
                        if not any(
                            RUN_LOG.fullmatch(file.name) and file.is_file(follow_symlinks=False)
                            for file in files
                        ):
                            continue
                    stats = _changed_and_size(path)
                    if stats is not None:
                        folders.append((*stats, path))
                elif loose := _LOOSE_FILE.fullmatch(entry.name):
                    stat = entry.stat(follow_symlinks=False)
                    if now - stat.st_mtime > LOOSE_LOG_MAX_AGE and int(loose[1]) not in live_pids:
                        path.unlink()
                        removed_files += 1
                        removed_bytes += stat.st_size
            except OSError:
                # Another prune deleted it, or it is not ours to delete.
                continue

    kept_bytes = sum(size for _, size, _ in folders)
    for changed, size, path in sorted(folders):
        age = now - changed
        if age < RUN_LOG_MIN_AGE:
            break
        if age <= RUN_LOG_MAX_AGE and kept_bytes <= RUN_LOGS_MAX_BYTES:
            break
        kept_bytes -= size
        try:
            shutil.rmtree(path)
        except OSError:
            # Not ours to delete, so it is not counted. Counted, it would keep the rest over
            # the limit, and every newer folder would go for it.
            continue
        removed_folders += 1
        removed_bytes += size

    if removed_folders or removed_files:
        logger.info(
            "Pruned old logs",
            folders=removed_folders,
            files=removed_files,
            bytes=removed_bytes,
        )


def prune_logs_in_background(log_root: Path) -> None:
    """Call it when the run is ready. The first prune on a machine can delete 100,000 files."""
    threading.Thread(target=prune_logs, args=(log_root,), name="prune-logs", daemon=True).start()


def _folders_in_use() -> set[Path]:
    """The log folders of the runs that are alive.

    The registry does not have every one of them: a hosted fragment whose root is on another
    machine, a run that is still starting, a run of a session with another state folder. Their
    watchdog and their workers have the folder in the environment.
    """
    in_use = {Path(entry.log_dir).resolve() for entry in list_runs(alive_only=True)}
    for process in psutil.process_iter():
        try:
            folder = process.environ().get("DIMOS_RUN_LOG_DIR")
        except (psutil.Error, OSError):
            continue
        if folder:
            in_use.add(Path(folder).resolve())
    return in_use


def _changed_and_size(folder: Path) -> tuple[float, int] | None:
    """Return the newest change and total bytes, or skip a folder containing recordings."""
    changed, size = folder.stat().st_mtime, 0
    for parent, _, names in os.walk(folder):
        for name in names:
            # The recordings directory may have been the log root when this run was recorded.
            if name.lower().endswith((".mcap", ".db", ".rrd", ".sqlite", ".sqlite3")):
                return None
            path = os.path.join(parent, name)
            try:
                stat = os.lstat(path)
                # Both the SQLite and MCAP recorders accept arbitrary filenames.
                if S_ISREG(stat.st_mode) and stat.st_size >= 8:
                    with os.fdopen(
                        os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK), "rb"
                    ) as file:
                        if file.read(16).startswith((b"SQLite format 3\x00", b"\x89MCAP0\r\n")):
                            return None
            except OSError:
                return None
            changed = max(changed, stat.st_mtime)
            size += stat.st_size
    return changed, size
