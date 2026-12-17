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

"""The Rust recording engine: one transport recorder process beside a run.

``start_recorder`` starts it and ``stop_recorder`` stops it. The recorder is detached and
finishes its own file, so the two may be called from different processes.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from typing import Literal

import psutil

from dimos.constants import RECORDINGS_DIR
from dimos.core.coordination.process_lifecycle import (
    DIMOS_RUN_ID_ENV,
    is_pid_alive,
    wait_for_pid_exit,
)
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.native_module import NativeModuleConfig, rust_log_level
from dimos.core.run_registry import RecorderEntry, RunEntry
from dimos.memory.tap import topic_globs
from dimos.protocol.service.zenohservice import ZENOH_LOG_DIRECTIVES
from dimos.utils.data import writable_data_path
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# The most bytes of messages the recorder holds between zenoh and the file. Past it, it drops.
BYTE_BUDGET = 512 * 1024 * 1024
_READY_TIMEOUT = 10.0
# The recorder logs these three lines at info, and its state is read from them.
READY_MESSAGE = "transport recorder ready"
FINISHING_MESSAGE = "finishing the recording"
FINISHED_MESSAGE = "transport recorder finished"
_LOG_TARGET = "dimos_transport_recorder"

RecorderState = Literal["recording", "finishing", "dead"]


class RecorderStartError(RuntimeError):
    """The recorder did not get as far as recording."""


class RecorderBinaryConfig(NativeModuleConfig):
    """Where the recorder's binary is and how it is built. It runs as a plain process, never as a module."""

    executable: str = "result/bin/dimos-transport-recorder"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-transport-recorder"
    source_dir: str | None = "dimos/experimental/memory/transport_recorder"


_EXECUTABLE_NAME = Path(RecorderBinaryConfig.model_fields["executable"].default).name


def check_mcap_recording(g: GlobalConfig = global_config) -> None:
    """Raise ``ValueError`` when the run is on a transport the recorder can't record."""
    if g.transport != "zenoh":
        raise ValueError(
            f"--record mcap records zenoh, not {g.transport}: use --transport zenoh, "
            "or --record sqlite"
        )


def stream_name(topic: str) -> str:
    """The name the recorder gives the stream on ``topic``, which ``--record-topics`` selects by."""
    return topic.strip("/").replace("/", "_")


def prepare_rust_recorder() -> Path:
    """Build the recorder when it is unavailable or explicitly requested."""
    config = RecorderBinaryConfig()
    rust_dir, executable_path = config.resolve_paths()
    executable = Path(executable_path)
    # An install runs the binary it ships and never builds.
    if config.prebuilt_executable() is not None:
        return executable
    if executable.exists() and not global_config.build_native:
        return executable

    logger.info("Building the Rust recorder", executable=str(executable))
    started = time.perf_counter()
    assert config.build_command is not None
    process = subprocess.Popen(
        config.build_command,
        shell=True,
        cwd=rust_dir,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    assert process.stdout is not None
    for raw in process.stdout:
        line = raw.decode("utf-8", errors="replace").rstrip()
        if line:
            logger.info(line, module="rust-recorder-build")
    returncode = process.wait()
    if returncode != 0:
        raise RecorderStartError(
            "Rust recorder build failed "
            f"after {time.perf_counter() - started:.2f}s (exit {returncode})"
        )
    if not executable.exists():
        raise FileNotFoundError(f"Rust recorder build did not produce {executable}")

    return executable


def recording_path(entry: RunEntry, file_name: str) -> Path:
    """Where the file ``file_name`` of the run ``entry`` is recorded."""
    return writable_data_path(RECORDINGS_DIR / entry.run_id / file_name).absolute()


def start_recorder(entry: RunEntry, *, file_name: str, topics: str) -> RecorderEntry:
    """Start a recorder writing the streams of the run ``entry`` that ``topics`` selects.

    The file is ``file_name`` in the run's recordings folder. Returns once the recorder is
    subscribed. It finishes the file when it is stopped, and on its own when the run's
    process exits.
    """
    if entry.zenoh is None:
        raise RecorderStartError(f"{entry.run_id} is not on zenoh, which the recorder needs")
    executable = prepare_rust_recorder()
    path = recording_path(entry, file_name)
    if path.exists():
        raise RecorderStartError(f"{path} already exists, and a recording is never overwritten")
    path.parent.mkdir(parents=True, exist_ok=True)
    log_dir = Path(entry.log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    log = log_dir / f"recorder-{path.stem}.log"
    config = {
        "key_prefix": entry.zenoh.key_prefix,
        "topics": topic_globs(topics),
        "output": str(path),
        "log": str(log),
        "byte_budget": BYTE_BUDGET,
        "watch_pid": entry.pid,
        "session": entry.zenoh.session,
    }
    level = rust_log_level()
    # The recorder's own lines stay at info when the run logs less, since its state is read from them.
    own_level = "info" if level in ("warn", "error") else level
    # Without the run's id, so the sweep of a run's leftover processes never kills it mid-file.
    env = {key: value for key, value in os.environ.items() if key != DIMOS_RUN_ID_ENV}
    env["RUST_LOG"] = f"{level},{ZENOH_LOG_DIRECTIVES},{_LOG_TARGET}={own_level}"
    # It logs to a file, never to a pipe, so it outlives whoever started it. The file is this
    # recorder's alone, since its state is read from the lines in it.
    try:
        # Appended, as the recorder's own logging is, so its stderr never overwrites a logged line.
        flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_APPEND
        errors = os.fdopen(os.open(log, flags, 0o644), "ab")
    except FileExistsError as error:
        raise RecorderStartError(
            f"{log} is another recorder's log, so {path.name} is taken"
        ) from error
    with errors:
        process = subprocess.Popen(
            [executable],
            env=env,
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=errors,
            start_new_session=True,
        )
    assert process.stdin is not None
    recorder = RecorderEntry(pid=process.pid, path=str(path), log=str(log))
    # It is ready once its session links, which can take as long as the run's connect timeout.
    connect_ms = entry.zenoh.session.get("connect_timeout_ms", 0)
    ready_timeout = _READY_TIMEOUT + (
        connect_ms / 1000 if isinstance(connect_ms, (int, float)) else 0
    )
    deadline = time.monotonic() + ready_timeout
    try:
        try:
            process.stdin.write(json.dumps(config).encode() + b"\n")
            process.stdin.close()
        except BrokenPipeError:
            # It exited before it read its config. The wait below reports that.
            pass
        while not _logged(recorder, READY_MESSAGE):
            if process.poll() is not None:
                raise RecorderStartError(
                    f"Rust recorder exited with status {process.returncode} before it was ready, see {log}"
                )
            if time.monotonic() > deadline:
                raise RecorderStartError(
                    f"Rust recorder did not report ready within {ready_timeout:g}s, see {log}"
                )
            time.sleep(0.02)
    except BaseException:
        # Nothing else knows of the recorder yet, so an interrupted start stops it here.
        process.kill()
        process.wait()
        raise
    threading.Thread(
        target=_watch, args=(process, recorder), daemon=True, name="rust-recorder"
    ).start()
    logger.info("Rust recorder ready", path=str(path), pid=process.pid, log=str(log))
    return recorder


def _watch(process: subprocess.Popen[bytes], recorder: RecorderEntry) -> None:
    """Collect the recorder's exit, and say so when it did not finish its file."""
    status = process.wait()
    if status != 0:
        logger.error("Rust recorder exited", status=status, path=recorder.path, log=recorder.log)


def _logged(recorder: RecorderEntry, message: str) -> bool:
    try:
        return message in Path(recorder.log).read_text(errors="replace")
    except OSError:
        return False


def _alive(recorder: RecorderEntry) -> bool:
    """Whether the recorder's process is running. Its PID may have gone to another process since."""
    if not is_pid_alive(recorder.pid):
        return False
    try:
        command = psutil.Process(recorder.pid).cmdline()
    except psutil.Error:
        return False
    # The executable comes first, or second behind the interpreter that runs it.
    return any(Path(argument).name == _EXECUTABLE_NAME for argument in command[:2])


def recorder_state(recorder: RecorderEntry) -> RecorderState:
    if not _alive(recorder):
        return "dead"
    return "finishing" if _logged(recorder, FINISHING_MESSAGE) else "recording"


def stop_recorder(recorder: RecorderEntry, *, force: bool = False) -> bool:
    """Ask the recorder to finish its file and wait until it has. True when the file is finished.

    The wait has no time limit: a long recording takes a while to index. ``force`` kills
    it instead, which leaves the file unfinished.
    """
    if _alive(recorder):
        try:
            os.kill(recorder.pid, signal.SIGKILL if force else signal.SIGTERM)
        except ProcessLookupError:
            pass
        wait_for_pid_exit(recorder.pid, poll_interval=0.1)
    return _logged(recorder, FINISHED_MESSAGE)
