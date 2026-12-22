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

from __future__ import annotations

from collections.abc import Callable, Iterable, Iterator
import json
from operator import itemgetter
from pathlib import Path
import re
from typing import TYPE_CHECKING, Any

from dimos.constants import LOG_DIR
from dimos.core.log_viewer import is_safe_run_id, iter_run_logs, open_log_fd, safe_log_file
from experimental.gateway import constants

if TYPE_CHECKING:
    from dimos.core.run_registry import RunEntry

LEVEL_RANK = {"debug": 10, "warning": 30, "warn": 30, "error": 40, "critical": 50}
_PID_REUSE_TOLERANCE_S = 1.0


def logs_dirs(dimos_dir: Path) -> list[Path]:
    return list(dict.fromkeys([LOG_DIR, dimos_dir / LOG_DIR.name]))


def _text(value: Any) -> str:
    if value is None:
        return ""
    return value if isinstance(value, str) else json.dumps(value, separators=(",", ":"))


def parse_line(line: str) -> dict[str, Any] | None:
    if not line.strip():
        return None
    try:
        data = json.loads(line)
    except ValueError:
        data = None
    if not isinstance(data, dict):
        return {
            "timestamp": "",
            "level": "raw",
            "logger": "",
            "event": line,
            "extra": {},
            "raw": line,
        }
    return {
        "timestamp": _text(data.get("timestamp")),
        "level": _text(data.get("level")).lower() or "info",
        "logger": _text(data.get("logger")),
        "event": _text(data.get("event")),
        "extra": {
            key: value
            for key, value in data.items()
            if key not in ("timestamp", "level", "logger", "event")
        },
        "raw": line,
    }


def matches(record: dict[str, Any], query: str | None, min_level: str | None) -> bool:
    if min_level and LEVEL_RANK.get(record["level"], 20) < LEVEL_RANK.get(min_level.lower(), 20):
        return False
    return not query or query.lower() in record["raw"].lower()


def _is_live_run(run: RunEntry) -> bool:
    """True unless the PID is gone or a newer process started after the registry file."""
    from dimos.core.run_registry import is_pid_alive
    from experimental.gateway import launches

    if not is_pid_alive(run.pid):
        return False
    pid_started = launches.started_time(run.pid)
    if pid_started is None:
        return True
    try:
        registered_at = run.registry_path.stat().st_mtime
    except OSError:
        return True
    return pid_started <= registered_at + _PID_REUSE_TOLERANCE_S


def _run_logs(
    dimos_dir: Path,
    registered: Iterable[RunEntry],
    *,
    registered_only: bool = False,
    is_live: Callable[[RunEntry], bool] = _is_live_run,
) -> Iterator[tuple[str, Path]]:
    """Yield the registry's log location first when a run also appears under a checkout."""
    registered_ids: set[str] = set()
    for run in registered:
        if not is_safe_run_id(run.run_id):
            continue
        try:
            file = safe_log_file(run.log_dir, strict=True)
        except FileNotFoundError:
            if not registered_only and is_live(run):
                registered_ids.add(run.run_id)
            continue  # stale moved folder may still be found below; live runs wait for their log
        registered_ids.add(run.run_id)
        if file is not None:
            yield run.run_id, file
    if registered_only:
        return
    for root in sorted(logs_dirs(dimos_dir), reverse=True):
        for run_id, file in iter_run_logs(root):
            if run_id not in registered_ids:
                yield run_id, file


def find(dimos_dir: Path, run_id: str, *, registered_only: bool = False) -> tuple[str, Path] | None:
    from dimos.core.run_registry import list_runs

    if run_id != "latest" and not is_safe_run_id(run_id):
        return None
    registered = list_runs(alive_only=False)
    if run_id != "latest":
        registered = [run for run in registered if run.run_id == run_id]
    files = _run_logs(dimos_dir, registered, registered_only=registered_only)
    if run_id == "latest":
        return max(files, key=itemgetter(0), default=None)
    return next((entry for entry in files if entry[0] == run_id), None)


def history(dimos_dir: Path) -> list[dict[str, Any]]:
    """Every run with a log, newest first, with its blueprint and start when the run registry knows them."""
    from dimos.core.run_registry import list_runs

    known = {run.run_id: run for run in list_runs(alive_only=False)}
    live_cache: dict[str, bool] = {}

    def is_live(run: RunEntry) -> bool:
        if run.run_id not in live_cache:
            live_cache[run.run_id] = _is_live_run(run)
        return live_cache[run.run_id]

    files: dict[str, Path] = {}
    for run_id, file in _run_logs(dimos_dir, known.values(), is_live=is_live):
        files.setdefault(run_id, file)
    alive = {run_id for run_id in files if run_id in known and is_live(known[run_id])}
    return [
        {
            "runId": run_id,
            # a stopped run leaves the registry: its blueprint is in its id, its start in its log
            "blueprint": known[run_id].blueprint if run_id in known else blueprint_of(run_id),
            "startedAt": known[run_id].started_at if run_id in known else first_time(files[run_id]),
            "endedAt": None if run_id in alive else last_time(files[run_id]),
            "running": run_id in alive,
        }
        for run_id in sorted(files, reverse=True)
    ]


def blueprint_of(run_id: str) -> str | None:
    """The blueprint in a run id: `<YYYYMMDD-HHMMSS>[-<4 hex>]-<blueprint>`."""
    found = re.fullmatch(r"\d{8}-\d{6}-(?:[0-9a-f]{4}-)?(.+)", run_id)
    return found.group(1) if found else None


def first_time(file: Path | None) -> str | None:
    """The timestamp of a log's first record."""
    if file is None:
        return None
    try:
        with open(file, "rb", opener=open_log_fd) as handle:
            lines = (
                handle.read(constants.LOG_TIMESTAMP_PROBE_BYTES)
                .decode("utf-8", "replace")
                .splitlines()
            )
    except OSError:
        return None
    for line in lines:
        record = parse_line(line)
        if record is not None and record["timestamp"]:
            return str(record["timestamp"])
    return None


def last_time(file: Path | None) -> str | None:
    """The timestamp of a log's last record."""
    if file is None:
        return None
    try:
        with open(file, "rb", opener=open_log_fd) as handle:
            handle.seek(max(0, handle.seek(0, 2) - constants.LOG_TIMESTAMP_PROBE_BYTES))
            lines = handle.read().decode("utf-8", "replace").splitlines()
    except OSError:
        return None
    for line in reversed(lines):
        record = parse_line(line)
        if record is not None and record["timestamp"]:
            return str(record["timestamp"])
    return None


def read(
    file: Path | None,
    run_id: str,
    after: int | None,
    limit: int | None,
    query: str | None = None,
    min_level: str | None = None,
) -> dict[str, Any]:
    empty = {"runId": run_id, "records": [], "offset": after or 0, "loggers": []}
    if file is None:
        return empty
    try:
        with open(file, "rb", opener=open_log_fd) as handle:
            size = handle.seek(0, 2)
            start = after if after is not None and after <= size else 0
            start = max(start, size - constants.LOG_MAX_READ_BYTES)
            handle.seek(start)
            buffer = handle.read(size - start)
    except OSError:
        return empty
    consumed = buffer.rfind(b"\n") + 1
    lines = buffer[:consumed].decode("utf-8", "replace").splitlines()
    if start > 0 and after is None and lines:
        lines.pop(0)
    every = [record for record in map(parse_line, lines) if record is not None]
    records = [record for record in every if matches(record, query, min_level)]
    if after is None and limit is not None:
        records = records[-limit:]
    loggers = sorted({record["logger"] for record in every if record["logger"]})
    return {"runId": run_id, "records": records, "offset": start + consumed, "loggers": loggers}
