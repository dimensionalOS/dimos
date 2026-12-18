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
finishes its own file, so the two may be called from different processes. What they share is
in the run's log folder: the run's zenoh settings, and each recorder's entry, state and lock.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from typing import TYPE_CHECKING, Any, Literal

from pydantic import BaseModel, Field

from dimos.constants import RECORDINGS_DIR
from dimos.core.coordination.process_lifecycle import DIMOS_RUN_ID_ENV
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.native_module import NativeModuleConfig
from dimos.core.run_registry import RunEntry
from dimos.protocol.service.zenohservice import ZENOH_LOG_DIRECTIVES
from dimos.utils.data import writable_data_path
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import Blueprint

logger = setup_logger()

_READY_LINE = b"ready\n"
_RUN_ZENOH_FILE = "zenoh.json"

RecorderState = Literal["recording", "finishing", "finished", "dead"]


class RecorderConfig(BaseModel):
    """How a recorder records. Python owns every value the recorder uses."""

    byte_budget: int = Field(
        default=512 * 1024 * 1024,
        description="Most bytes of messages held between zenoh and the file; past it, messages drop",
    )
    chunk_bytes: int = Field(
        default=8 * 1024 * 1024,
        description="Uncompressed bytes per MCAP chunk: larger compresses better, smaller loses less on a crash",
    )
    zstd_level: int = Field(
        default=1, description="zstd level of each chunk: higher is smaller but costs more CPU"
    )
    compression_threads: int = Field(
        default=0,
        description="zstd worker threads; 0 compresses on the writer thread, so the recorder never takes a CPU per core",
    )
    max_recorded_bytes: int | None = Field(
        default=None,
        description="Payload bytes after which the recorder finishes its file; None records until stopped",
    )
    log_level: str = Field(
        default="info", description="Rust log level of the recorder's log, unless RUST_LOG is set"
    )
    watch_period_s: float = Field(
        default=0.5, description="How often the recorder checks that the run is still there"
    )
    health_period_s: float = Field(
        default=60.0, description="How often the recorder logs its throughput and memory"
    )
    drop_warning_period_s: float = Field(
        default=5.0, description="Least time between two dropped-message warnings on one key"
    )


@dataclass
class RecorderEntry:
    """A recorder process writing one file of a run. Its state and lock sit beside its log."""

    pid: int
    path: str
    log: str

    @property
    def state_file(self) -> Path:
        return Path(self.log).with_suffix(".state")

    @property
    def lock_file(self) -> Path:
        return Path(self.log).with_suffix(".lock")

    @property
    def entry_file(self) -> Path:
        return Path(self.log).with_suffix(".json")


@dataclass
class RunZenoh:
    """Where a run's streams are on zenoh, and the session settings that reach them."""

    key_prefix: str
    session: dict[str, object]


class RecorderStartError(RuntimeError):
    """The recorder did not get as far as recording."""


class RecordingNameTakenError(RecorderStartError):
    """Another recording of the run has the file name."""


class RecorderBinaryConfig(NativeModuleConfig):
    """Where the recorder's binary is and how it is built. It runs as a plain process, never as a module."""

    executable: str = "result/bin/dimos-transport-recorder"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-transport-recorder"
    source_dir: str | None = "dimos/experimental/memory/transport_recorder"


def check_mcap_recording(run_config: GlobalConfig = global_config) -> None:
    """Raise ``ValueError`` when the run is on a transport the recorder can't record."""
    if run_config.transport != "zenoh":
        raise ValueError(
            f"--record mcap records zenoh, not {run_config.transport}: use --transport zenoh, "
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


def recorded_stream_names(
    blueprint: Blueprint, run_config: GlobalConfig = global_config
) -> set[str]:
    """The stream names ``--record-topics`` can select: a pinned LCM or zenoh stream's topic, else its own name."""
    from dimos.core.coordination.module_coordinator import stream_name_types
    from dimos.core.stream import TransportSpec
    from dimos.core.transport import LCMTransport, ZenohTransport, pLCMTransport, pZenohTransport
    from dimos.core.transport_factory import zenoh_prefix

    streams = stream_name_types(blueprint)
    names = set()
    for name, stream_type in streams:
        pinned: Any = blueprint.transport_map.get((name, stream_type))
        if isinstance(pinned, TransportSpec):
            # One that takes a config is built from the run's overrides, and is never plain LCM or zenoh.
            if pinned.config_cls is not None:
                continue
            pinned = pinned.build()
        if pinned is None:
            if sum(1 for other, _ in streams if other == name) == 1:
                names.add(stream_name(name))
        elif type(pinned) in (LCMTransport, ZenohTransport, pLCMTransport, pZenohTransport):
            topic: str = pinned.topic if isinstance(pinned.topic, str) else pinned.topic.topic
            prefixes = (zenoh_prefix(run_config), "dimos/")
            prefix = next((start for start in prefixes if topic.startswith(start)), "")
            names.add(stream_name(topic.removeprefix(prefix)))
    return names


def save_run_zenoh(entry: RunEntry, zenoh: RunZenoh) -> None:
    """Keep where the run's streams are, for a recorder started later from another process."""
    log_dir = Path(entry.log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    (log_dir / _RUN_ZENOH_FILE).write_text(json.dumps(asdict(zenoh)))


def run_zenoh(entry: RunEntry) -> RunZenoh | None:
    """Where the run's streams are, or None for a run on another transport."""
    try:
        return RunZenoh(**json.loads((Path(entry.log_dir) / _RUN_ZENOH_FILE).read_text()))
    except FileNotFoundError:
        return None


def run_recorders(entry: RunEntry) -> list[RecorderEntry]:
    """Every recorder started for the run, oldest first, finished ones too."""
    entries = sorted(
        Path(entry.log_dir).glob("recorder-*.json"), key=lambda path: path.stat().st_mtime
    )
    return [RecorderEntry(**json.loads(path.read_text())) for path in entries]


def recording_path(entry: RunEntry, file_name: str) -> Path:
    """Where the file ``file_name`` of the run ``entry`` is recorded."""
    return writable_data_path(RECORDINGS_DIR / entry.run_id / file_name).absolute()


def start_recorder(
    entry: RunEntry,
    *,
    file_name: str,
    topics: str,
    config: RecorderConfig | None = None,
) -> RecorderEntry:
    """Start a recorder writing the streams of the run ``entry`` that ``topics`` selects.

    The file is ``file_name`` in the run's recordings folder. Returns once the recorder is
    subscribed. It finishes the file when it is stopped, and on its own when the run's
    process exits.
    """
    zenoh = run_zenoh(entry)
    if zenoh is None:
        raise RecorderStartError(f"{entry.run_id} is not on zenoh, which the recorder needs")
    executable = prepare_rust_recorder()
    path = recording_path(entry, file_name)
    if path.exists():
        raise RecordingNameTakenError(
            f"{path} already exists, and a recording is never overwritten"
        )
    path.parent.mkdir(parents=True, exist_ok=True)
    log = Path(entry.log_dir) / f"recorder-{path.stem}.log"
    recorder = RecorderEntry(pid=0, path=str(path), log=str(log))
    config = config or RecorderConfig()
    settings = {
        "key_prefix": zenoh.key_prefix,
        "topics": [glob.strip().strip("/") for glob in topics.split(",")],
        "output": str(path),
        "log": str(log),
        "state": str(recorder.state_file),
        "lock": str(recorder.lock_file),
        "watch_pid": entry.pid,
        "session": zenoh.session,
        **config.model_dump(exclude={"log_level"}),
    }
    # Without the run's id, so the sweep of a run's leftover processes never kills it mid-file.
    env = {key: value for key, value in os.environ.items() if key != DIMOS_RUN_ID_ENV}
    env.setdefault("RUST_LOG", f"{config.log_level},{ZENOH_LOG_DIRECTIVES}")
    try:
        # The log is this recorder's alone, which also makes its name a claim on the file name.
        errors = log.open("xb")
    except FileExistsError as error:
        raise RecordingNameTakenError(
            f"{log} is another recorder's log, so {path.name} is taken"
        ) from error
    with errors:
        # It logs to a file, never to a pipe, so it outlives whoever started it.
        process = subprocess.Popen(
            [executable],
            env=env,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=errors,
            start_new_session=True,
        )
    assert process.stdin is not None and process.stdout is not None
    recorder.pid = process.pid
    partial = recorder.entry_file.with_suffix(".tmp")
    try:
        try:
            process.stdin.write(json.dumps(settings).encode() + b"\n")
            process.stdin.close()
        except BrokenPipeError:
            # It exited before it read its config. The read below reports that.
            pass
        # One line once it is subscribed, or nothing when it exits first.
        ready = process.stdout.readline() == _READY_LINE
        process.stdout.close()
        if not ready:
            raise RecorderStartError(
                f"Rust recorder exited with status {process.wait()} before it was ready, see {log}"
            )
        # Written beside it and renamed, so a reader of the run's entries never sees half of one.
        partial.write_text(json.dumps(asdict(recorder)))
        partial.replace(recorder.entry_file)
    except BaseException:
        # Nothing else knows of the recorder until its entry is in place, so a failed start stops it here.
        process.kill()
        process.wait()
        partial.unlink(missing_ok=True)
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


def _running(recorder: RecorderEntry, *, wait: bool = False) -> bool:
    """Whether the recorder holds its lock. ``wait`` waits until it lets go, and returns False."""
    try:
        lock = recorder.lock_file.open("rb")
    except FileNotFoundError:
        return False
    with lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_SH | (0 if wait else fcntl.LOCK_NB))
        except BlockingIOError:
            return True
    return False


def recorder_state(recorder: RecorderEntry) -> RecorderState:
    try:
        written = recorder.state_file.read_text()
    except FileNotFoundError:
        written = ""
    if _running(recorder):
        return "finishing" if written == "finishing" else "recording"
    return "finished" if written == "finished" else "dead"


def stop_recorder(recorder: RecorderEntry, *, force: bool = False) -> bool:
    """Ask the recorder to finish its file and wait until it has. True when the file is finished.

    The wait has no time limit: a long recording takes a while to index. ``force`` kills
    it instead, which leaves the file unfinished.
    """
    if _running(recorder):
        try:
            os.kill(recorder.pid, signal.SIGKILL if force else signal.SIGTERM)
        except ProcessLookupError:
            pass
        _running(recorder, wait=True)
    return recorder_state(recorder) == "finished"
