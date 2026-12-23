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


class _LossyFile(io.FileIO):
    """Drops what it cannot write. On a full disk, a print() must not raise in a module."""

    def write(self, data: Any) -> int:
        try:
            super().write(data)
        except OSError:
            pass
        return len(data)


def redirect_output(process_name: str) -> None:
    """Send stdout and stderr of this process to `stdio-<process_name>.log` in the run folder.

    This replaces the file descriptors, so it covers native code and child processes too.
    Log records are in `main.jsonl` already, so they no longer go to stdout.
    """
    path = Path(os.environ["DIMOS_RUN_LOG_DIR"]) / f"stdio-{process_name}.log"
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_APPEND, 0o644)
    turn_console_off()
    sys.stdout.flush()
    sys.stderr.flush()
    os.dup2(fd, 1)
    os.dup2(fd, 2)
    sys.stdout = _open_stream(1)
    sys.stderr = _open_stream(2)
    threading.Thread(target=_limit_size, args=(fd, path), name="stdio-limit", daemon=True).start()


def _open_stream(fd: int) -> io.TextIOWrapper:
    # Python buffers what it prints to a file. Without line buffering a crash loses the last lines.
    return io.TextIOWrapper(
        io.BufferedWriter(_LossyFile(fd, "w", closefd=False)),
        encoding="utf-8",
        errors="backslashreplace",
        line_buffering=True,
    )


def _limit_size(fd: int, path: Path) -> None:
    """Keep the file below the limit, and the newest part of what was cut in one older file.

    The file is emptied and not replaced, because child processes write to it as well.
    """
    older = path.with_name(f"{path.name}.1")
    while True:
        time.sleep(CHECK_PERIOD_S)
        size = os.fstat(fd).st_size
        if size > OUTPUT_LIMIT:
            # On a full disk the copy fails, and emptying the file matters most.
            with contextlib.suppress(OSError):
                older.write_bytes(os.pread(fd, OUTPUT_LIMIT, size - OUTPUT_LIMIT))
            os.ftruncate(fd, 0)
