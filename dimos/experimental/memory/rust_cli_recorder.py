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

"""Managed standalone Rust recorder used by the experimental CLI engine."""

from __future__ import annotations

from dataclasses import dataclass
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from typing import IO, Any

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT, RUN_SHUTDOWN_TIMEOUT
from dimos.core.global_config import global_config, parse_periods
from dimos.core.transport import LCMTransport, ZenohTransport
from dimos.core.transport_factory import make_transport, session_config
from dimos.experimental.memory.rust_recorder import (
    RustContinuousMode,
    RustDiskWindow,
    RustEventConfig,
    RustRecorderConfig,
    RustStreamSpec,
)
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.tap import matching, recording_dir
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.std_msgs.String import String
from dimos.protocol.service.zenohservice import ZENOH_LOG_DIRECTIVES
from dimos.utils.data import writable_data_path
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_READY_TIMEOUT = 10.0
_DEFAULT_ENCODING_THREADS = 4
_READY_MESSAGE = "memory recorder ready"
# Event mode drains its whole window on stop. Only the run's own shutdown budget bounds it.
_STOP_TIMEOUT = RUN_SHUTDOWN_TIMEOUT


@dataclass(frozen=True)
class RustRecordingPlan:
    """Validated topics, schemas, and artifact for one native recording."""

    backend: str
    topics: dict[str, str]
    streams: list[RustStreamSpec]
    payload_types: dict[str, type[Any]]
    path: Path
    mode: RustContinuousMode | RustEventConfig
    lcm_url: str | None = None


def prepare_rust_recorder() -> Path:
    """Build the native recorder when it is unavailable or explicitly requested."""
    config = RustRecorderConfig()
    rust_dir, executable_path = config.resolve_paths()
    executable = Path(executable_path)
    # An install runs the binary it ships and never builds.
    if config.prebuilt_executable() is not None:
        return executable
    if executable.exists() and not global_config.build_native:
        return executable

    logger.info("Building experimental Rust recorder", executable=str(executable))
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
        raise RuntimeError(
            "Rust recorder build failed "
            f"after {time.perf_counter() - started:.2f}s (exit {returncode})"
        )
    if not executable.exists():
        raise FileNotFoundError(f"Rust recorder build did not produce {executable}")

    return executable


def make_plan(transports: dict[tuple[str, type], Any]) -> RustRecordingPlan:
    """Resolve and validate the stream plan the standalone recorder will receive.

    With ``--record-events`` the trigger stream is always recorded, so ``dimos topic send``
    can start a clip.
    """
    events = (
        RustEventConfig(
            default_period=global_config.record_default_period,
            type_periods=parse_periods(global_config.record_type_periods),
            stream_periods=parse_periods(global_config.record_stream_periods),
            max_window_mib=global_config.record_window_mib,
            ram_window=global_config.record_window_ram,
        )
        if global_config.record_events
        else None
    )
    transports = dict(transports)
    selected = matching(global_config.record_topics, (name for name, _ in transports))
    if events is not None:
        if not any(name == events.trigger for name, _ in transports):
            lcm_transport = next(
                (
                    transport
                    for (name, _), transport in transports.items()
                    if name in selected and type(transport) is LCMTransport
                ),
                None,
            )
            transports[(events.trigger, String)] = (
                make_transport(events.trigger, String)
                if lcm_transport is None
                else LCMTransport(f"/{events.trigger}", String, url=lcm_transport.lcm.config.url)
            )
        selected.add(events.trigger)
    unsupported_transports: list[str] = []
    streams: list[RustStreamSpec] = []
    topics: dict[str, str] = {}
    payload_types: dict[str, type[Any]] = {}
    backends: set[str] = set()
    lcm_urls: set[str] = set()

    for index, ((name, payload_type), transport) in enumerate(transports.items()):
        if name not in selected:
            continue
        if not hasattr(payload_type, "lcm_encode") or not hasattr(payload_type, "lcm_decode"):
            logger.info(
                "--record: stream is not a DimOS LCM message type; skipped",
                stream=name,
                payload_type=str(payload_type),
            )
            continue
        if type(transport) is LCMTransport:
            backend = "lcm"
            config = transport.lcm.config
            if config.lcm is not None or not config.url:
                raise ValueError(
                    "Rust recording requires an explicit LCM URL, not an external LCM connection"
                )
            lcm_urls.add(config.url)
        elif type(transport) is ZenohTransport:
            backend = "zenoh"
        else:
            unsupported_transports.append(f"{name} ({type(transport).__name__})")
            continue

        backends.add(backend)
        port = f"stream_{index}"
        streams.append(
            RustStreamSpec(
                port=port,
                name=name,
                payload_type=f"{payload_type.__module__}.{payload_type.__qualname__}",
                codec="jpeg" if issubclass(payload_type, Image) else "lcm",
            )
        )
        topics[port] = transport.channel
        payload_types[name] = payload_type

    if unsupported_transports:
        details = ", ".join(sorted(unsupported_transports))
        raise ValueError(
            "The Rust recorder supports only exact LCMTransport and ZenohTransport streams; "
            f"unsupported selections: {details}. Narrow --record-topics or use "
            "--record-engine python."
        )
    if not streams:
        raise ValueError(
            f"--record-topics {global_config.record_topics!r} selected no Rust-recordable streams"
        )
    names = [stream.name for stream in streams]
    duplicates = sorted({name for name in names if names.count(name) > 1})
    if duplicates:
        raise ValueError(f"Duplicate recorded stream names: {duplicates}")
    if len(backends) != 1:
        raise ValueError(
            "The Rust recorder cannot open mixed LCM and Zenoh streams in one artifact; "
            "narrow --record-topics or use --record-engine python."
        )

    if len(lcm_urls) > 1:
        raise ValueError("The Rust recorder cannot record conflicting LCM URLs in one artifact")

    suffix = "db" if global_config.record == "sqlite" else "mcap"
    path = recording_dir() / f"memory.{suffix}"
    return RustRecordingPlan(
        backend=backends.pop(),
        lcm_url=next(iter(lcm_urls), None),
        topics=topics,
        streams=streams,
        payload_types=payload_types,
        path=path,
        mode=(RustContinuousMode() if events is None else events.resolve(streams, path)),
    )


def _prepare_artifact(plan: RustRecordingPlan) -> None:
    writable_data_path(plan.path).parent.mkdir(parents=True, exist_ok=True)
    if plan.path.exists():
        plan.path.unlink()
    if global_config.record == "mcap":
        return
    with SqliteStore(path=str(plan.path)) as store:
        for stream in plan.streams:
            store.stream(stream.name, plan.payload_types[stream.name], codec=stream.codec)


class RustRecordingSession:
    """Own the recorder subprocess from explicit readiness through final flush."""

    def __init__(self, plan: RustRecordingPlan) -> None:
        self.plan = plan
        self._ready = threading.Event()
        self._stopping = threading.Event()
        self._failure: str | None = None
        self._process: subprocess.Popen[bytes] | None = None
        self._executable: Path | None = None
        self._threads: list[threading.Thread] = []

    def start(self) -> None:
        executable = prepare_rust_recorder()
        self._executable = executable
        _prepare_artifact(self.plan)
        store = {"kind": global_config.record, "path": str(self.plan.path)}
        launch = {
            "topics": self.plan.topics,
            "config": {
                "store": store,
                "encoding_threads": global_config.record_encoding_threads
                or _DEFAULT_ENCODING_THREADS,
                "streams": [stream.model_dump(exclude_none=True) for stream in self.plan.streams],
                "mode": self.plan.mode.model_dump(),
            },
            "session": session_config().to_wire() if self.plan.backend == "zenoh" else {},
        }
        level = os.environ.get("DIMOS_LOG_LEVEL", "info").lower()
        env = {
            **os.environ,
            "DIMOS_TRANSPORT": self.plan.backend,
            "RUST_LOG": f"{level},{ZENOH_LOG_DIRECTIVES}",
        }
        if self.plan.lcm_url is not None:
            env["LCM_DEFAULT_URL"] = self.plan.lcm_url
        self._process = subprocess.Popen(
            [executable],
            env=env,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            start_new_session=True,
        )
        assert self._process.stdin is not None
        self._process.stdin.write(json.dumps(launch).encode() + b"\n")
        self._process.stdin.close()

        self._threads = [
            self._start_thread(self._read_logs, self._process.stdout, "info"),
            self._start_thread(self._read_logs, self._process.stderr, "warning"),
            self._start_thread(self._watch_process),
        ]
        ready = self._ready.wait(_READY_TIMEOUT)
        if not ready or self._failure is not None or self._process.poll() is not None:
            message = self._failure or f"did not report ready within {_READY_TIMEOUT:g}s"
            self.stop()
            raise RuntimeError(f"Rust recorder startup failed: {message}")
        logger.info(
            "Experimental Rust recorder ready",
            artifact_path=str(self.plan.path),
            streams=len(self.plan.streams),
            pid=self._process.pid,
        )

    def _start_thread(self, target: Any, *args: Any) -> threading.Thread:
        thread = threading.Thread(target=target, args=args, daemon=True, name="rust-recorder")
        thread.start()
        return thread

    def _read_logs(self, stream: IO[bytes] | None, fallback_level: str) -> None:
        if stream is None:
            return
        for raw in stream:
            line = raw.decode("utf-8", errors="replace").rstrip()
            if not line:
                continue
            try:
                data = json.loads(line)
                fields = data.pop("fields", {})
                message = fields.pop("message", line)
                level = data.pop("level", fallback_level).lower()
                log = logger.warning if level in {"warn", "warning"} else getattr(logger, level)
                log(message, module="rust-recorder", **fields, **data)
                if message == _READY_MESSAGE:
                    self._ready.set()
            except (json.JSONDecodeError, TypeError, AttributeError):
                getattr(logger, fallback_level)(line, module="rust-recorder")
        stream.close()

    def _watch_process(self) -> None:
        assert self._process is not None
        returncode = self._process.wait()
        if not self._stopping.is_set() and not self._ready.is_set():
            self._failure = f"process exited with status {returncode}"
            self._ready.set()
        elif not self._stopping.is_set():
            logger.error("Experimental Rust recorder exited", status=returncode)
            self._report_leftover_window()

    def _report_leftover_window(self) -> None:
        """Point at the recovery tool when an event recording left its window behind."""
        mode = self.plan.mode
        if (
            not isinstance(mode, RustEventConfig)
            or not isinstance(mode.window, RustDiskWindow)
            or self._executable is None
        ):
            return
        window = Path(mode.window.dir)
        if not window.exists():
            return
        recover = self._executable.with_name("dimos-memory-recover")
        logger.error(
            "Event recording window left behind; recover it into the recording",
            window_dir=str(window),
            command=f"{recover} {window}",
        )

    def stop(self) -> None:
        process = self._process
        if process is None:
            return
        self._stopping.set()
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
            try:
                process.wait(timeout=_STOP_TIMEOUT)
            except subprocess.TimeoutExpired:
                logger.warning("Rust recorder did not flush in time; sending SIGKILL")
                process.kill()
                try:
                    process.wait(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
                except subprocess.TimeoutExpired:
                    logger.error("Rust recorder could not be reaped after SIGKILL")
        for thread in self._threads:
            if thread is not threading.current_thread():
                thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        if process.returncode not in (None, 0):
            logger.warning("Rust recorder stopped with an error", status=process.returncode)
            self._report_leftover_window()
        self._process = None
