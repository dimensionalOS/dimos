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

"""Keep what a process of a daemon prints in a file of the run."""

import contextlib
import io
import os
from pathlib import Path
import sys
import threading
import time
from typing import Any

from dimos.utils.logging_config import turn_console_off

OUTPUT_LIMIT = 20 * 1024 * 1024
CHECK_PERIOD_S = 1.0

_redirected = False


class _LossyFile(io.FileIO):
    """Drops what it cannot write. On a full disk, a print() must not raise in a module."""

    def write(self, data: Any) -> int:
        try:
            super().write(data)
        except OSError:
            pass
        return len(data)


def redirect_output(process_name: str, *, or_devnull: bool = False) -> None:
    """Send stdout and stderr of this process to `stdio-<process_name>.log` in the run folder.

    This replaces the file descriptors, so it covers native code and child processes too.
    Log records are in `main.jsonl` already, so they no longer go to stdout. A second call
    does nothing.

    With `or_devnull`, the output is thrown away if the file cannot be opened. That is for
    a process whose terminal is gone, where a print() must not raise.
    """
    global _redirected
    if _redirected:
        return
    path = _output_path(process_name)
    try:
        fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_APPEND, 0o644)
    except OSError:
        if not or_devnull:
            raise
        path = Path(os.devnull)
        fd = os.open(path, os.O_RDWR)
    _redirected = True
    turn_console_off()
    # A terminal that hung up takes nothing more. A signal handler that calls this may have
    # interrupted a print(), and the flush then raises RuntimeError.
    with contextlib.suppress(OSError, RuntimeError):
        sys.stdout.flush()
    with contextlib.suppress(OSError, RuntimeError):
        sys.stderr.flush()
    os.dup2(fd, 1)
    os.dup2(fd, 2)
    sys.stdout = _open_stream(1)
    sys.stderr = _open_stream(2)
    threading.Thread(target=_limit_size, args=(fd, path), name="stdio-limit", daemon=True).start()


def is_redirected() -> bool:
    """Whether `redirect_output` took the output of this process away from its terminal."""
    return _redirected


def _open_stream(fd: int) -> io.TextIOWrapper:
    # Python buffers what it prints to a file. Without line buffering a crash loses the last lines.
    return io.TextIOWrapper(
        io.BufferedWriter(_LossyFile(fd, "w", closefd=False)),
        encoding="utf-8",
        errors="backslashreplace",
        line_buffering=True,
    )


def limit_output_of_exited(process_name: str) -> None:
    """Apply the limit to what a process printed after its own last check."""
    path = _output_path(process_name)
    # The restart of a module goes through here, and must not fail because of a log file.
    with contextlib.suppress(OSError), path.open("r+b") as file:
        _cut(file.fileno(), path)


def _output_path(process_name: str) -> Path:
    return Path(os.environ["DIMOS_RUN_LOG_DIR"]) / f"stdio-{process_name}.log"


def _limit_size(fd: int, path: Path) -> None:
    while True:
        time.sleep(CHECK_PERIOD_S)
        _cut(fd, path)


def _cut(fd: int, path: Path) -> None:
    """Empty the file if it passed the limit, and keep its newest part in one older file.

    The file is not replaced, because child processes write to it as well.
    """
    size = os.fstat(fd).st_size
    if size <= OUTPUT_LIMIT:
        return
    # On a full disk the copy fails, and emptying the file matters most.
    with contextlib.suppress(OSError), path.with_name(f"{path.name}.1").open("wb") as older:
        older.write(os.pread(fd, OUTPUT_LIMIT, size - OUTPUT_LIMIT))
        # What was printed during that copy, which takes some milliseconds.
        older.write(os.pread(fd, OUTPUT_LIMIT, size))
    os.ftruncate(fd, 0)
