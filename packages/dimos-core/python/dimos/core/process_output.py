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

import atexit
import contextlib
import io
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
from typing import IO, Any

from dimos.core import process_output_writer
from dimos.utils.logging_config import turn_console_off

OUTPUT_LIMIT = 20 * 1024 * 1024

_redirected = False
_writer: subprocess.Popen[bytes] | None = None


class _LossyFile(io.FileIO):
    """Drops what it cannot write. On a full disk, a print() must not raise in a module."""

    def write(self, data: Any) -> int:
        try:
            # FileIO returns None when a non-blocking descriptor cannot take more.
            return super().write(data) or len(data)
        except OSError:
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
        stream = _start_writer(path)
    except OSError:
        if not or_devnull:
            raise
        stream = open(os.devnull, "wb")
    _redirected = True
    turn_console_off()
    _flush_output()
    with stream:
        os.dup2(stream.fileno(), 1)
        os.dup2(stream.fileno(), 2)
    sys.stdout = _open_stream(1)
    sys.stderr = _open_stream(2)


def _flush_output() -> None:
    # A terminal that hung up takes nothing more. A signal handler that calls this may have
    # interrupted a print(), and the flush then raises RuntimeError.
    with contextlib.suppress(OSError, RuntimeError, ValueError):
        sys.stdout.flush()
    with contextlib.suppress(OSError, RuntimeError, ValueError):
        sys.stderr.flush()


def _start_writer(path: Path) -> IO[bytes]:
    global _writer
    # Open here so a daemon that cannot create its log reports startup failure.
    with path.open("a+b") as output:
        reader, sender = socket.socketpair()
        with reader, sender:
            # A write already in progress when shutdown starts must also unblock. The
            # kernel timeout (timeval, 100 ms) applies to native writes and children too.
            sender.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, struct.pack("ll", 0, 100_000))
            _writer = subprocess.Popen(
                [
                    sys.executable,
                    "-I",
                    "-S",
                    process_output_writer.__file__,
                    str(path),
                    str(OUTPUT_LIMIT),
                ],
                stdin=reader.fileno(),
                stdout=output,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            atexit.register(close_output)
            return os.fdopen(sender.detach(), "wb")


def begin_shutdown() -> None:
    """Keep stop hooks running even when the log writer is stalled."""
    if _writer is not None:
        # Both descriptors share one socket. A module may have closed stdout.
        with contextlib.suppress(OSError):
            os.set_blocking(1, False)


def close_output() -> None:
    """Give the writer EOF and reap it before the worker or coordinator exits."""
    global _writer
    if _writer is None:
        return
    begin_shutdown()
    writer, _writer = _writer, None
    _flush_output()
    with open(os.devnull, "wb") as sink:
        os.dup2(sink.fileno(), 1)
        os.dup2(sink.fileno(), 2)
    try:
        writer.wait(timeout=1.0)
    except subprocess.TimeoutExpired:
        # A child may still hold the socket open, or the filesystem may have stalled.
        writer.kill()
        with contextlib.suppress(subprocess.TimeoutExpired):
            writer.wait(timeout=1.0)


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
    """Trim an exited worker's file if anything bypassed the log writer."""
    path = _output_path(process_name)
    # The restart of a module goes through here, and must not fail because of a log file.
    with contextlib.suppress(OSError), path.open("r+b") as file:
        if os.fstat(file.fileno()).st_size > OUTPUT_LIMIT:
            process_output_writer.rotate(file.fileno(), str(path), OUTPUT_LIMIT)


def _output_path(process_name: str) -> Path:
    return Path(os.environ["DIMOS_RUN_LOG_DIR"]) / f"stdio-{process_name}.log"
