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
from threading import Thread
from typing import Any, NamedTuple

from dimos.core import process_output_writer
from dimos.utils.logging_config import setup_logger, turn_console_off

logger = setup_logger()

OUTPUT_LIMIT = 20 * 1024 * 1024


class _Writer(NamedTuple):
    process: subprocess.Popen[bytes]
    sender: socket.socket
    reader: socket.socket
    owner_pid: int


_redirected = False
_writer: _Writer | None = None


class _LossyFile(io.FileIO):
    """Drops what it cannot write. On a full disk, a print() must not raise in a module."""

    def write(self, data: Any) -> int:
        try:
            writer = _writer
            if writer is None:
                return len(data)
            # At shutdown a module may have replaced the descriptor with a full pipe.
            # Flush pending lines through our own nonblocking handle instead.
            if not writer.sender.getblocking():
                return writer.sender.send(data)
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
    global _redirected, _writer
    if _redirected:
        return
    path = _output_path(process_name)
    try:
        _writer = _start_writer(path)
    except OSError:
        if not or_devnull:
            raise
    _redirected = True
    turn_console_off()
    _flush_output()
    if _writer is None:
        with open(os.devnull, "wb") as sink:
            _redirect_to(sink.fileno())
    else:
        _redirect_to(_writer.sender.fileno())
        atexit.register(close_output)
        Thread(target=_watch_writer, args=(_writer, path), daemon=True).start()


def _redirect_to(fd: int) -> None:
    os.dup2(fd, 1)
    os.dup2(fd, 2)
    sys.stdout = _open_stream(1)
    sys.stderr = _open_stream(2)


def _flush_output() -> None:
    # A terminal that hung up takes nothing more. A signal handler that calls this may have
    # interrupted a print(), and the flush then raises RuntimeError.
    with contextlib.suppress(OSError, RuntimeError, ValueError):
        sys.stdout.flush()
    with contextlib.suppress(OSError, RuntimeError, ValueError):
        sys.stderr.flush()


def _start_writer(path: Path) -> _Writer:
    # Open here so a daemon that cannot create its log reports startup failure.
    with path.open("a+b") as output:
        reader, sender = socket.socketpair()
        with reader, sender:
            # A write already in progress when shutdown starts must also unblock. The
            # kernel timeout (timeval, 100 ms) applies to native writes and children too.
            sender.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, struct.pack("ll", 0, 100_000))
            process = subprocess.Popen(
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
            # Keep our own descriptor. A module can close or reuse stdout and stderr.
            return _Writer(process, sender.dup(), reader.dup(), os.getpid())


def _watch_writer(writer: _Writer, path: Path) -> None:
    with writer.reader:
        code = writer.process.wait()
        if _writer is not writer:
            return
        logger.error(
            "Output writer exited unexpectedly. Further output will be lost.",
            file=path.name,
            exit_code=code,
        )
        # Native code and existing children still write to this socket. Drain it
        # until shutdown so a log failure cannot kill them with SIGPIPE.
        with contextlib.suppress(OSError):
            while writer.reader.recv(64 * 1024):
                pass


def begin_shutdown() -> None:
    """Keep stop hooks running even when the log writer is stalled."""
    if _writer is not None and _writer.owner_pid == os.getpid():
        _writer.sender.setblocking(False)


def close_output() -> None:
    """Give the writer EOF and reap it before the worker or coordinator exits."""
    global _writer
    # A forked helper inherits this atexit callback and shares the parent's socket.
    writer = _writer
    if writer is None or writer.owner_pid != os.getpid():
        return
    begin_shutdown()
    _flush_output()
    _writer = None
    # Native cleanup may still write after this callback. Leave reused descriptors alone.
    socket_stat = os.fstat(writer.sender.fileno())
    with contextlib.suppress(OSError), open(os.devnull, "wb") as sink:
        for fd in (1, 2):
            with contextlib.suppress(OSError):
                if os.path.samestat(os.fstat(fd), socket_stat):
                    os.dup2(sink.fileno(), fd)
    # Send EOF even if a child inherited the socket.
    with writer.sender, contextlib.suppress(OSError):
        writer.sender.shutdown(socket.SHUT_WR)
    try:
        writer.process.wait(timeout=1.0)
    except subprocess.TimeoutExpired:
        # A stalled filesystem must not hold up shutdown.
        writer.process.kill()
        with contextlib.suppress(subprocess.TimeoutExpired):
            writer.process.wait(timeout=1.0)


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
