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

from collections import deque
from dataclasses import dataclass
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
from typing import IO, Any, NoReturn

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.coordination.process_lifecycle import is_pid_alive
from dimos.core.global_config import global_config
from dimos.core.native_module import native_log_filter
from dimos.core.transport import LCMTransport, ZenohTransport
from dimos.core.transport_factory import session_config
from dimos.experimental.memory.rust_recorder import RustRecorderConfig, RustStreamSpec
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.tap import matching, recording_dir
from dimos.msgs.sensor_msgs.Image import Image
from dimos.utils.data import writable_data_path
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_READY_TIMEOUT = 10.0
_DEFAULT_ENCODING_THREADS = 4
_READY_MESSAGE = "memory recorder ready"
_READY_TARGET = "dimos_memory_recorder"
_POPEN_TYPE = subprocess.Popen


@dataclass(frozen=True)
class RustRecordingPlan:
    """Validated topics, schemas, and artifact for one native recording."""

    backend: str
    topics: dict[str, str]
    streams: list[RustStreamSpec]
    payload_types: dict[str, type[Any]]
    path: Path
    lcm_url: str | None = None


def prepare_rust_recorder(*, build_native: bool | None = None) -> Path:
    """Resolve a native recorder built from the current sources before starting workers."""
    config = RustRecorderConfig()
    cwd, path = config.resolve_paths()
    executable = Path(path)
    return config.prepare_executable(
        cwd,
        executable,
        "Rust recorder",
        build_native=global_config.build_native if build_native is None else build_native,
    )


def make_plan(transports: dict[tuple[str, type], Any]) -> RustRecordingPlan:
    """Resolve and validate the stream plan the standalone recorder will receive."""
    selected = matching(global_config.record_topics, (name for name, _ in transports))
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
    return RustRecordingPlan(
        backend=backends.pop(),
        lcm_url=next(iter(lcm_urls), None),
        topics=topics,
        streams=streams,
        payload_types=payload_types,
        path=recording_dir() / f"memory.{suffix}",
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
        self._startup_output: deque[str] | None = deque(maxlen=8)
        self._process: subprocess.Popen[bytes] | None = None
        self._threads: list[threading.Thread] = []

    def start(self, executable: Path | None = None) -> None:
        if executable is None:
            executable = prepare_rust_recorder()
        _prepare_artifact(self.plan)
        store = {"kind": global_config.record, "path": str(self.plan.path)}
        launch = {
            "topics": self.plan.topics,
            "config": {
                "store": store,
                "encoding_threads": global_config.record_encoding_threads
                or _DEFAULT_ENCODING_THREADS,
                "streams": [stream.model_dump(exclude_none=True) for stream in self.plan.streams],
            },
            "session": session_config().to_wire() if self.plan.backend == "zenoh" else {},
        }
        env = {
            **os.environ,
            "DIMOS_TRANSPORT": self.plan.backend,
            "RUST_LOG": native_log_filter(ready_target=_READY_TARGET),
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
            self._start_thread(self._read_logs, self._process.stdout, "info", False),
            self._start_thread(self._read_logs, self._process.stderr, "warning", True),
            self._start_thread(self._watch_process),
        ]
        ready = self._ready.wait(_READY_TIMEOUT)
        returncode = self._collect_exited_returncode(self._process, self._process.poll())
        if not ready or self._failure is not None or returncode is not None:
            self._fail_startup(returncode)
        logger.info(
            "Experimental Rust recorder ready",
            artifact_path=str(self.plan.path),
            streams=len(self.plan.streams),
            pid=self._process.pid,
        )

    def _collect_exited_returncode(
        self, process: subprocess.Popen[bytes], returncode: int | None
    ) -> int | None:
        if (
            returncode is not None
            or not isinstance(process, _POPEN_TYPE)
            or is_pid_alive(process.pid)
        ):
            return returncode
        try:
            return process.wait(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        except subprocess.TimeoutExpired:
            if self._failure is None:
                self._failure = "process exited before status was collected"
            return process.returncode

    def _check_running(self) -> None:
        process = self._process
        returncode = (
            self._collect_exited_returncode(process, process.poll())
            if process is not None
            else None
        )
        if process is None or self._failure is not None or returncode is not None:
            self._fail_startup(returncode)

    def _fail_startup(self, returncode: int | None) -> NoReturn:
        if self._failure is not None:
            message = self._failure
        elif returncode is not None:
            message = f"process exited with status {returncode}"
        elif self._process is None:
            message = "process stopped before startup completed"
        else:
            message = f"did not report ready within {_READY_TIMEOUT:g}s"
        self.stop()  # Drain stderr before constructing the error returned to the daemon.
        if self._startup_output:
            message += ": " + " | ".join(self._startup_output)
        raise RuntimeError(f"Rust recorder startup failed: {message}")

    def _accept_ready(self, streams: Any) -> None:
        expected = len(self.plan.streams)
        if type(streams) is not int or streams != expected:
            if self._failure is None:
                self._failure = f"reported {streams!r} ready streams for {expected} planned"
            self._ready.set()
            return
        if not self.plan.path.is_file():
            if self._failure is None:
                self._failure = f"recording artifact was not created: {self.plan.path}"
            self._ready.set()
            return
        self._ready.set()

    def _start_thread(self, target: Any, *args: Any) -> threading.Thread:
        thread = threading.Thread(target=target, args=args, daemon=True, name="rust-recorder")
        thread.start()
        return thread

    def _read_logs(
        self, stream: IO[bytes] | None, fallback_level: str, allow_ready: bool = False
    ) -> None:
        if stream is None:
            return
        for raw in stream:
            line = raw.decode("utf-8", errors="replace").rstrip()
            if not line:
                continue
            level = fallback_level
            message = line
            try:
                data = json.loads(line)
                fields = data.pop("fields", {})
                streams = fields.get("streams")
                message = fields.pop("message", line)
                raw_level = data.pop("level", None)
                level = raw_level.lower() if isinstance(raw_level, str) else fallback_level
                log = logger.warning if level in {"warn", "warning"} else getattr(logger, level)
                log(message, module="rust-recorder", **fields, **data)
                if (
                    allow_ready
                    and isinstance(raw_level, str)
                    and level == "info"
                    and data.get("target") == _READY_TARGET
                    and message == _READY_MESSAGE
                ):
                    self._accept_ready(streams)
            except (json.JSONDecodeError, TypeError, AttributeError):
                getattr(logger, fallback_level)(line, module="rust-recorder")
            output = self._startup_output
            if output is not None and level in {"error", "warn", "warning"}:
                output.append(" ".join(str(message).splitlines())[:512])
        stream.close()

    def _watch_process(self) -> None:
        assert self._process is not None
        returncode = self._process.wait()
        if self._stopping.is_set():
            return
        failure = f"process exited with status {returncode}"
        if not self._ready.is_set():
            if self._failure is None:
                self._failure = failure
            self._ready.set()
        else:
            if self._failure is None:
                self._failure = failure
            logger.error("Experimental Rust recorder exited", status=returncode)

    def stop(self) -> None:
        process = self._process
        if process is None:
            return
        self._stopping.set()
        if self._collect_exited_returncode(process, process.poll()) is None:
            process.send_signal(signal.SIGTERM)
            try:
                process.wait(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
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
        self._process = None
