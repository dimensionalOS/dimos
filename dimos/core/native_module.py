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

"""NativeModule: blueprint-integrated wrapper for native executables.

A NativeModule is a thin Python Module subclass that declares In/Out/IO ports
for blueprint wiring but delegates all real work to a managed subprocess.
The native process receives its topic names via CLI args, or as a JSON line on
stdin when ``stdin_config`` is set, and does pub/sub on them directly.

Example usage::

    @dataclass(kw_only=True)
    class MyConfig(NativeModuleConfig):
        executable: str = "./build/my_module"
        some_param: float = 1.0

    class MyCppModule(NativeModule):
        config: MyConfig
        pointcloud: Out[PointCloud2]
        cmd_vel: In[Twist]

    # Works with autoconnect, remappings, etc.
    from dimos.core.coordination.module_coordinator import ModuleCoordinator
    ModuleCoordinator.build(autoconnect(
        MyCppModule.blueprint(),
        SomeConsumer.blueprint(),
    )).loop()
"""

from __future__ import annotations

import enum
import functools
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from typing import IO, Any, cast

from pydantic import Field, model_validator

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.global_config import global_config
from dimos.core.module import Module, ModuleConfig
from dimos.core.tf_module import TfModule, TfModuleConfig
from dimos.core.transport_factory import session_config
from dimos.protocol.service.lcmservice import LCMConfig
from dimos.protocol.service.spec import SessionConfig
from dimos.protocol.service.zenohservice import ZENOH_LOG_DIRECTIVES, ZenohConfig
from dimos.utils.data import get_project_root
from dimos.utils.logging_config import setup_logger

if sys.platform.startswith("linux"):
    import ctypes
    from ctypes.util import find_library

    _LIBC = ctypes.CDLL(find_library("c"), use_errno=True)

    def _set_process_to_die_when_parent_dies() -> None:
        _PR_SET_PDEATHSIG = 1
        if _LIBC.prctl(_PR_SET_PDEATHSIG, signal.SIGTERM) != 0:
            err = ctypes.get_errno()
            raise OSError(err, f"_set_process_to_die_when_parent_dies failed: {os.strerror(err)}")
else:
    _set_process_to_die_when_parent_dies = None  # type: ignore[assignment]

if sys.version_info < (3, 13):
    from typing_extensions import TypeVar
else:
    from typing import TypeVar

logger = setup_logger()

# Released native binaries pin the SDK independently of this checkout. Keep
# their known TF startup diagnostics at info until publishers have had time to
# start, too. Match both target and message so other failures keep their level.
_TF_STARTUP_GRACE_S = 10.0
_TF_STARTUP_MESSAGES = {
    ("dimos_module::tf", "No transform found between frames"),
    (
        "dimos_voxel_ray_tracing::module",
        "No transform within tolerance of the cloud stamp, dropped a cloud.",
    ),
}


class LogFormat(enum.Enum):
    TEXT = "text"
    JSON = "json"


# convert to Python levels
_NATIVE_TO_PYTHON_LEVELS = {
    "trace": "debug",
    "debug": "debug",
    "info": "info",
    "warn": "warning",
    "warning": "warning",
    "err": "error",
    "error": "error",
    "fatal": "critical",
    "critical": "critical",
}

# convert to Rust levels
_PYTHON_TO_RUST_LEVELS = {
    "DEBUG": "debug",
    "INFO": "info",
    "WARNING": "warn",
    "ERROR": "error",
    "CRITICAL": "error",
}


_NO_MESSAGE = "<no message>"


def prebuilt_native_dir() -> Path | None:
    """The directory named by DIMOS_NATIVE_DIR. An install keeps its built native modules there."""
    value = os.environ.get("DIMOS_NATIVE_DIR")
    return Path(value).expanduser().resolve() if value else None


def _check_legacy_cwd(values: Any) -> Any:
    if isinstance(values, dict) and "cwd" in values:
        raise ValueError(
            "cwd was removed: use source_dir for source builds; external binaries run "
            "from their executable directory. Pass absolute resource paths or use a launcher."
        )
    return values


class NativeModuleConfig(ModuleConfig):
    """Configuration for a native subprocess module."""

    executable: str
    source_dir: str | None = None
    build_command: str | None = None
    extra_args: list[str] = Field(default_factory=list)
    extra_env: dict[str, str] = Field(default_factory=dict)
    # Session settings for this module alone, e.g. opening it as the zenoh router
    # the rest of the graph connects to. None follows the global config.
    session: ZenohConfig | LCMConfig | None = None
    shutdown_timeout: float = DEFAULT_THREAD_JOIN_TIMEOUT
    log_format: LogFormat = LogFormat.JSON
    auto_build: bool = False

    stdin_config: bool = False

    cli_exclude: frozenset[str] = frozenset()
    cli_name_override: dict[str, str] = Field(default_factory=dict)

    # Native config structs reject unknown fields, so a base field only crosses
    # the boundary if that module's native struct declares it.
    base_fields: frozenset[str] = frozenset()

    @model_validator(mode="before")
    @classmethod
    def _reject_legacy_cwd(cls, values: Any) -> Any:
        return _check_legacy_cwd(values)

    @model_validator(mode="after")
    def _validate_source_paths(self) -> NativeModuleConfig:
        if self.build_command and self.source_dir is None:
            raise ValueError("Source builds require source_dir relative to the project checkout")
        if self.source_dir is not None:
            source = Path(self.source_dir)
            if not self.source_dir or source.is_absolute() or ".." in source.parts:
                raise ValueError("source_dir must stay relative to the project checkout")
            if not self.executable or Path(self.executable).is_absolute():
                raise ValueError(
                    "Source builds require a relative executable; "
                    "for an external binary set source_dir=None and build_command=None"
                )
            artifact = os.path.normpath(source / self.executable)
            if artifact == ".." or artifact.startswith("../"):
                raise ValueError("executable must stay within the project checkout")
        return self

    def prebuilt_executable(self) -> Path | None:
        """Where an install keeps this module's binary: <DIMOS_NATIVE_DIR>/<name>/bin/<name>.

        None in a checkout, and for an external binary.
        """
        native_dir = prebuilt_native_dir()
        if native_dir is None or self.source_dir is None:
            return None
        name = Path(self.executable).name
        return native_dir / name / "bin" / name

    def resolve_paths(self) -> tuple[str | None, str]:
        """Resolve source builds once; external binary paths do not fetch sources."""
        prebuilt = self.prebuilt_executable()
        if prebuilt is not None:
            if not prebuilt.is_file():
                raise FileNotFoundError(
                    f"Native module '{prebuilt.name}' has no prebuilt binary: {prebuilt} "
                    "is missing. DIMOS_NATIVE_DIR is set, so native modules are not built "
                    "on this machine."
                )
            return str(prebuilt.parent), str(prebuilt)
        if self.source_dir is not None:
            root = get_project_root()
            build_cwd = root / self.source_dir
            return str(build_cwd), str(Path(os.path.normpath(build_cwd / self.executable)))
        executable = Path(self.executable).absolute()
        return str(executable.parent), str(executable)

    @model_validator(mode="after")
    def _session_needs_the_stdin_line(self) -> NativeModuleConfig:
        if self.session is not None and not self.stdin_config:
            raise ValueError(
                f"{self.executable} pins a session config but has stdin_config off, "
                "so the module would open its own defaults instead"
            )
        return self

    @model_validator(mode="after")
    def _tf_needs_the_stdin_line(self) -> NativeModuleConfig:
        if isinstance(self, TfModuleConfig) and not self.stdin_config:
            raise ValueError(
                f"{self.executable} is a TfModule, whose frames and edges only reach the "
                "process on the stdin line; set stdin_config"
            )
        return self

    def _ignore_fields(self) -> set[str]:
        # A tf module's frames and edges go in the launch's tf section, not its config.
        tf_fields = set(TfModuleConfig.model_fields) if isinstance(self, TfModuleConfig) else set()
        from dimos.hardware.hardware_module import HardwareModuleConfig

        if isinstance(self, HardwareModuleConfig):
            tf_fields |= set(HardwareModuleConfig.model_fields)
        return (set(NativeModuleConfig.model_fields) | tf_fields) - self.base_fields

    def to_config_dict(self) -> dict[str, Any]:
        """Module-specific config fields as a plain dict, for the stdin JSON."""
        ignore_fields = self._ignore_fields()
        # An opted-in base field is sent even when None, so the native struct
        # reports a null it can name rather than a field that looks unset.
        return {
            k: v
            for k, v in self.model_dump().items()
            if k not in ignore_fields and (v is not None or k in self.base_fields)
        }

    def to_cli_args(self) -> list[str]:
        """Convert subclass config fields to CLI args (--name value)."""
        ignore_fields = self._ignore_fields()
        args: list[str] = []
        for f in self.__class__.model_fields:
            if f in ignore_fields:
                continue
            if f in self.cli_exclude:
                continue
            val = getattr(self, f)
            if val is None:
                continue
            cli_name = self.cli_name_override.get(f, f)
            if isinstance(val, bool):
                args.extend([f"--{cli_name}", str(val).lower()])
            elif isinstance(val, list):
                args.extend([f"--{cli_name}", ",".join(str(v) for v in val)])
            else:
                args.extend([f"--{cli_name}", str(val)])
        return args


_NativeConfig = TypeVar("_NativeConfig", bound=NativeModuleConfig, default=NativeModuleConfig)


class NativeModule(Module):
    """
    Module that wraps a native executable as a managed subprocess.

    Subclass this, declare In/Out/IO ports, and annotate ``config`` with a
    :class:`NativeModuleConfig` subclass pointing at the executable.

    On ``start()``, the binary is launched with CLI args::

        <executable> --<port_name> <topic> ... --<config_field> <value> ... <extra_args>

    Each topic is the wire channel for that port on the transport named by the
    ``DIMOS_TRANSPORT`` env var. With ``stdin_config``, the topics, config,
    publisher QoS and session settings also arrive as one JSON line on stdin.

    The native process should parse whichever it uses and pub/sub on the given
    topics directly. On ``stop()``, the process receives SIGTERM.
    """

    config: NativeModuleConfig
    warm_up_inputs = False  # the native process subscribes and decodes itself

    _process: subprocess.Popen[bytes] | None = None
    _watchdog: threading.Thread | None = None
    _stopping: bool = False
    _stop_lock: threading.Lock
    _cwd: str | None = None
    _executable: str = ""
    _prepared: bool = False

    @functools.cached_property
    def _module_label(self) -> str:
        exe = Path(self.config.executable).name if self.config.executable else "?"
        return f"{type(self).__name__}({exe})"

    def __init__(self, **kwargs: Any) -> None:
        _check_legacy_cwd(kwargs)
        super().__init__(**kwargs)
        self._stop_lock = threading.Lock()

        if self.config.source_dir is None:
            self._cwd, self._executable = self.config.resolve_paths()
            self.config.executable = self._executable

    @rpc
    def build(self) -> None:
        super().build()
        self._prepare_native(force=True)

    def _prepare_native(self, *, force: bool = False) -> None:
        if self._prepared and not force:
            return
        if not self._executable:
            self._cwd, self._executable = self.config.resolve_paths()
        self._prepared = False
        self._maybe_build()
        self._prepared = True

    def _spawn_env(self) -> dict[str, str]:
        env = {**os.environ, **self.config.extra_env}

        env["DIMOS_TRANSPORT"] = global_config.transport

        level = _PYTHON_TO_RUST_LEVELS.get(os.environ.get("DIMOS_LOG_LEVEL", "").upper(), "info")
        env["RUST_LOG"] = f"{level},{ZENOH_LOG_DIRECTIVES}"
        return env

    def _session(self) -> SessionConfig:
        """The session this module's process opens on the active transport."""
        pinned = self.config.session
        if pinned is None:
            return session_config()
        if pinned.transport != global_config.transport:
            raise ValueError(
                f"[{self._module_label}] pins a {pinned.transport} session config, "
                f"but the transport is {global_config.transport}"
            )
        # A blueprint builds its config before global config is settled.
        return pinned.rebased()

    def _argv(self, topics: dict[str, str]) -> list[str]:
        """The command line the native process is spawned with."""
        cmd = [self._executable]
        for name, topic_str in topics.items():
            cmd.extend([f"--{name}", topic_str])
        cmd.extend(self.config.to_cli_args())
        cmd.extend(self.config.extra_args)
        return cmd

    def _stdin_blob(self, topics: dict[str, str]) -> bytes:
        """The JSON line the native process reads its launch from."""
        config_dict = self.config.to_config_dict()
        if "frame_id_prefix" in self.config.base_fields:
            # The namespace lives in the instance name, so send the resolved prefix.
            config_dict["frame_id_prefix"] = self.frame_id_prefix or None
        blob: dict[str, Any] = {
            "kind": self._kind,
            "topics": topics,
            "config": config_dict or None,
            "session": self._session().to_wire(),
        }
        if isinstance(self, TfModule):
            blob["tf"] = {
                "frames": self.tf_frames,
                "edges": sorted(self.tf_edge_ids),
                "skip_tf_checks": self.config.skip_tf_checks,
            }
        if self._kind == "hardware":
            blob["hardware"] = self._hardware_section()
        qos = self._collect_output_qos()
        if qos:
            blob["qos"] = qos
        return json.dumps(blob).encode() + b"\n"

    def provide_hardware_files(self) -> None:
        """A hardware module's process serves its files itself, so its wrapper does not."""

    def publish_static_tf(self) -> None:
        """A hardware module's process publishes its static tf itself, so its wrapper does not."""

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        from dimos.hardware.hardware_module import HardwareModule

        # The two no-ops above only win over HardwareModule's when NativeModule comes first.
        if issubclass(cls, HardwareModule) and cls.__mro__.index(NativeModule) > cls.__mro__.index(
            HardwareModule
        ):
            raise TypeError(f"{cls.__name__} must list NativeModule before HardwareModule")

    def _hardware_section(self) -> dict[str, Any]:
        """What a Rust hardware module reads its USD from, and how it publishes and checks it; its frame ids are in the tf section."""
        from dimos.hardware.hardware_module import HardwareModule

        hardware = cast("HardwareModule", self)
        usd = hardware.config.usd
        return {
            "usd": usd.usd,
            "asset_root": None if usd.asset_root is None else str(usd.asset_root.absolute()),
            "usd_hashes": hardware.config.usd_hashes,
            "check_usd_skeleton": hardware.config.check_usd_skeleton,
            "static_tf_rate_hz": hardware.config.static_tf_rate_hz,
            "namespace": hardware.namespace,
            "attached_to": hardware.config.attached_to,
            # In declaration order: the first role or mount naming a frame is its name on tf.
            "tf_frames_local": list(hardware.config.tf_frames_local.items()),
            "mounts": list(hardware.mounts.roles().items()),
        }

    @property
    def _kind(self) -> str:
        """Which base wraps the process (basic, tf or hardware); its Rust `#[module(kind = ...)]` must match."""
        from dimos.hardware.hardware_module import HardwareModule

        if isinstance(self, HardwareModule):
            return "hardware"
        return "tf" if isinstance(self, TfModule) else "basic"

    @rpc
    def start(self) -> None:
        self._prepare_native()
        super().start()
        if self._process is not None and self._process.poll() is None:
            logger.warning(
                "Native process already running",
                module=self._module_label,
                pid=self._process.pid,
            )
            return

        topics = self._collect_topics()
        cmd = self._argv(topics)

        # Built before the spawn: a config that cannot be serialized must fail
        # without leaving a child blocked on a stdin line it will never get.
        stdin_blob = self._stdin_blob(topics) if self.config.stdin_config else None

        env = self._spawn_env()
        cwd = self._cwd or str(Path(self._executable).resolve().parent)

        logger.info(
            "Starting native process",
            module=self._module_label,
            cmd=" ".join(cmd),
            cwd=cwd,
        )

        self._process = subprocess.Popen(
            cmd,
            env=env,
            cwd=cwd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            start_new_session=True,
            preexec_fn=_set_process_to_die_when_parent_dies,
        )
        assert self._process.stdin is not None
        if stdin_blob is not None:
            self._process.stdin.write(stdin_blob)
        self._process.stdin.close()
        logger.info(
            "Native process started",
            module=self._module_label,
            pid=self._process.pid,
        )

        watchdog = threading.Thread(
            target=self._watch_process,
            daemon=True,
            name=f"native-watchdog-{self._module_label}",
        )
        with self._stop_lock:
            self._stopping = False
            self._watchdog = watchdog
        watchdog.start()

    @rpc
    def stop(self) -> None:
        # Capture refs under lock, but signal/wait/join outside it to avoid
        # deadlocking with the watchdog's own stop() call.
        with self._stop_lock:
            if self._stopping:
                return
            self._stopping = True
            proc = self._process
            watchdog = self._watchdog

        if proc is not None and proc.poll() is None:
            logger.info(
                "Stopping native process",
                module=self._module_label,
                pid=proc.pid,
            )
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=self.config.shutdown_timeout)
            except subprocess.TimeoutExpired:
                logger.warning(
                    "Native process did not exit, sending SIGKILL",
                    module=self._module_label,
                    pid=proc.pid,
                )
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=self.config.shutdown_timeout)
                except subprocess.TimeoutExpired:
                    logger.error(
                        "Native process not reapable after SIGKILL",
                        module=self._module_label,
                        pid=proc.pid,
                    )

        if watchdog is not None and watchdog is not threading.current_thread():
            watchdog.join(timeout=self.config.shutdown_timeout)

        with self._stop_lock:
            self._watchdog = None
            self._process = None

        super().stop()

    def _watch_process(self) -> None:
        proc = self._process
        if proc is None:
            return
        pid = proc.pid

        stdout_t = self._start_reader(proc.stdout, "info", pid)
        stderr_t = self._start_reader(proc.stderr, "warning", pid)
        rc = proc.wait()
        stdout_t.join(timeout=self.config.shutdown_timeout)
        stderr_t.join(timeout=self.config.shutdown_timeout)

        if self._stopping:
            logger.info(
                "Native process exited (expected)",
                module=self._module_label,
                pid=pid,
                returncode=rc,
            )
            return

        logger.error(
            "Native process died unexpectedly",
            module=self._module_label,
            pid=pid,
            returncode=rc,
        )
        self.stop()

    def _start_reader(
        self,
        stream: IO[bytes] | None,
        level: str,
        pid: int,
    ) -> threading.Thread:
        t = threading.Thread(
            target=self._read_log_stream,
            args=(stream, level, pid),
            daemon=True,
            name=f"native-reader-{level}-{self._module_label}",
        )
        t.start()
        return t

    def _read_log_stream(
        self,
        stream: IO[bytes] | None,
        level: str,
        pid: int,
    ) -> None:
        if stream is None:
            return
        startup_deadline = time.monotonic() + _TF_STARTUP_GRACE_S
        default_log_fn = getattr(logger, level)
        for raw in stream:
            line = raw.decode("utf-8", errors="replace").rstrip()
            if not line:
                continue
            if self.config.log_format == LogFormat.JSON:
                try:
                    data = json.loads(line)
                    fields = data.pop("fields", None)
                    if fields:
                        data.update(fields)
                    message = data.pop("message", None) or _NO_MESSAGE
                    msg_level = data.pop("level", None)
                    method = (
                        _NATIVE_TO_PYTHON_LEVELS.get(msg_level.lower(), level)
                        if msg_level
                        else level
                    )
                    if (
                        method == "warning"
                        and (data.get("target"), message) in _TF_STARTUP_MESSAGES
                        and time.monotonic() < startup_deadline
                    ):
                        method = "info"
                    getattr(logger, method)(message, module=self._module_label, pid=pid, **data)
                    continue
                except (json.JSONDecodeError, TypeError, AttributeError):
                    pass
            default_log_fn(line, module=self._module_label, pid=pid)
        stream.close()

    def _maybe_build(self) -> None:
        # An install runs the binary it ships. resolve_paths() checked that it is there.
        if self.config.prebuilt_executable() is not None:
            return

        exe = Path(self._executable)

        if self.config.build_command is None:
            if not exe.exists():
                raise FileNotFoundError(
                    f"[{self._module_label}] Executable not found: {exe}. "
                    "Set build_command in config to auto-build, or build it manually."
                )
            return

        if exe.exists() and not self.config.auto_build and not self.config.g.build_native:
            return

        logger.info(
            "Building native module",
            executable=str(exe),
            build_command=self.config.build_command,
        )
        build_start = time.perf_counter()
        proc = subprocess.Popen(
            self.config.build_command,
            shell=True,
            cwd=self._cwd,
            env={**os.environ, **self.config.extra_env},
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
        assert proc.stdout is not None
        for raw in iter(proc.stdout.readline, b""):
            line = raw.decode("utf-8", errors="replace").rstrip()
            if line:
                logger.info(line, module=self._module_label)
        proc.wait()
        build_elapsed = time.perf_counter() - build_start

        if proc.returncode != 0:
            raise RuntimeError(
                f"[{self._module_label}] Build command failed after {build_elapsed:.2f}s "
                f"(exit {proc.returncode}): {self.config.build_command}"
            )
        if not exe.exists():
            raise FileNotFoundError(
                f"[{self._module_label}] Build command succeeded but executable still not found: {exe}"
            )

        logger.info(
            "Build command completed",
            module=self._module_label,
            executable=str(exe),
            duration_sec=round(build_elapsed, 3),
        )

    def _collect_topics(self) -> dict[str, str]:
        topics: dict[str, str] = {}
        for name in list(self.inputs) + list(self.outputs) + list(self.ios):
            stream = getattr(self, name, None)
            if stream is None:
                continue
            transport = getattr(stream, "_transport", None)
            if transport is None:
                continue
            channel = getattr(transport, "channel", None)
            if channel is not None:
                topics[name] = channel
        return topics

    def _collect_output_qos(self) -> dict[str, dict[str, str]]:
        """Publisher QoS per published channel, keyed by channel."""
        qos_map: dict[str, dict[str, str]] = {}
        for name in list(self.outputs) + list(self.ios):
            stream = getattr(self, name, None)
            if stream is None:
                continue
            transport = getattr(stream, "_transport", None)
            if transport is None:
                continue
            channel = getattr(transport, "channel", None)
            qos = getattr(transport, "publish_qos", None)
            if channel is not None and qos:
                qos_map[channel] = qos
        return qos_map
