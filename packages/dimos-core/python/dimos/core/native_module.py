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

from collections.abc import Collection
import contextlib
import enum
import functools
import json
import os
from pathlib import Path
import queue
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import IO, TYPE_CHECKING, Any, ClassVar, ParamSpec, cast

from pydantic import Field, model_validator

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT, MODULE_REGISTRATION_KIND, REGISTER_CHANNEL
from dimos.core.core import rpc
from dimos.core.global_config import global_config
from dimos.core.module import Module, ModuleConfig
from dimos.core.transport_factory import make_transport, session_config
from dimos.native_python.process import NativeProcess, rpc_names
from dimos.protocol.encode.cbor import TAG_TUPLE
from dimos.protocol.rpc.pubsubrpc import RPC_WIRE_VERSION
from dimos.protocol.service.lcmservice import LCMConfig, default_lcm_url
from dimos.protocol.service.spec import SessionConfig
from dimos.protocol.service.zenohservice import ZENOH_LOG_DIRECTIVES, ZenohConfig
from dimos.utils.data import get_project_root, has_project_root
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Callable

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

P = ParamSpec("P")
R = TypeVar("R")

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

    def require_nix(self) -> None:
        """Say where native binaries come from when Nix has to build this one and is missing."""
        if (self.build_command or "").split()[:1] != ["nix"]:
            return
        # The build runs with extra_env, so look where it finds its programs.
        if shutil.which("nix", path=self.extra_env.get("PATH")) is None:
            raise FileNotFoundError(
                f"Native module '{Path(self.executable).name}' has no binary here, and Nix, "
                "which builds it, is not installed. The dimos packages hold no native binaries. "
                "The DimOS AppImage has them all. With Nix (https://nixos.org/download), dimos "
                "builds them in a clone of its repository."
            )

    def require_nix_for_clone(self) -> None:
        """Ahead of resolve_paths(): a clone takes a while and is of no use without Nix."""
        if self.prebuilt_executable() is None and not has_project_root():
            self.require_nix()

    @model_validator(mode="after")
    def _session_needs_the_stdin_line(self) -> NativeModuleConfig:
        if self.session is not None and not self.stdin_config:
            raise ValueError(
                f"{self.executable} pins a session config but has stdin_config off, "
                "so the module would open its own defaults instead"
            )
        return self

    def _ignore_fields(self, exclude: Collection[str] = ()) -> set[str]:
        return (set(NativeModuleConfig.model_fields) | set(exclude)) - self.base_fields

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

    def to_cli_args(self, exclude: Collection[str] = ()) -> list[str]:
        """Convert subclass config fields to CLI args (--name value); ``exclude`` names fields sent elsewhere."""
        ignore_fields = self._ignore_fields(exclude)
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


# The forwarding stubs @native_rpc made, so a module can tell which of its rpcs its process serves.
_native_rpc_stubs: set[Callable[..., Any]] = set()
# Where a process that serves rpcs serves its start. Python serves the module's own start
# rpc and calls this one from it, so that the module's events say how its start went.
_PROCESS_START = "start_process"


def native_rpc(fn: Callable[P, R]) -> Callable[P, R]:
    """An RPC the native process serves; the stub's signature is its spec and calling it forwards to the process."""

    @functools.wraps(fn)
    def forward(self: NativeModule, *args: Any, **kwargs: Any) -> Any:
        result, _ = self.rpc.call_sync(f"{self._rpc_address}/{fn.__name__}", (args, kwargs))
        return result

    _native_rpc_stubs.add(forward)
    return rpc(cast("Callable[P, R]", forward))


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

    A process that gets the stdin launch line (the Rust or C++ SDK, or a Python
    :class:`NativeProcess`) serves a start rpc, which ``start()`` calls, this module's
    ``stop`` rpc and its ``@native_rpc`` methods. Its start and stop hooks run on those.
    A Python process's ``@rpc`` methods become those when ``process_class`` names its
    class. ``build()`` launches it and waits until it registers on ``REGISTER_CHANNEL``,
    saying which rpcs it serves.
    """

    config: NativeModuleConfig
    warm_up_inputs = False  # the native process subscribes and decodes itself
    process_class: ClassVar[type[NativeProcess] | None] = None

    _process: subprocess.Popen[bytes] | None = None
    _registrations: queue.Queue[dict[str, Any] | None] | None = None
    _registered: bool = False
    # The channel the process registers on, set just before a launch that waits for it.
    _register_channel: str | None = None
    _watchdog: threading.Thread | None = None
    # Set by the stop rpc's reply or by the process exiting, whichever comes first.
    _stop_settled: threading.Event | None = None
    _stop_requested: bool = False
    _stopping: bool = False
    _stop_lock: threading.Lock
    _cwd: str | None = None
    _executable: str = ""
    _prepared: bool = False

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        process_class = vars(cls).get("process_class")
        for name in rpc_names(process_class) if process_class is not None else []:
            # A method the wrapper defines itself wins.
            if name not in vars(cls):
                setattr(cls, name, native_rpc(getattr(process_class, name)))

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

    @classmethod
    def native_rpc_names(cls) -> list[str]:
        """The ``@native_rpc`` methods, which the native process serves."""
        return sorted(name for name, fn in cls.rpcs.items() if fn in _native_rpc_stubs)

    @property
    def rpcs_served_by_process(self) -> frozenset[str]:
        """The rpcs the process serves at this module's address, so Python must not."""
        lifecycle = ["stop"] if self._sends_the_launch_line else []
        return frozenset([*self.native_rpc_names(), *lifecycle])

    @rpc
    def build(self) -> None:
        if self.native_rpc_names() and not self._sends_the_launch_line:
            raise ValueError(
                f"[{self._module_label}] has @native_rpc methods, whose address only "
                "reaches the process on the stdin line; set stdin_config"
            )
        super().build()
        self._prepare_native(force=True)
        if self._sends_the_launch_line:
            self._launch_serving_process()

    def _prepare_native(self, *, force: bool = False) -> None:
        if self._prepared and not force:
            return
        if not self._executable:
            self.config.require_nix_for_clone()
            self._cwd, self._executable = self.config.resolve_paths()
        self._prepared = False
        self._maybe_build()
        self._prepared = True

    def _spawn_env(self) -> dict[str, str]:
        env = {**os.environ, **self.config.extra_env}

        env["DIMOS_TRANSPORT"] = global_config.transport
        if global_config.transport == "lcm" and "LCM_DEFAULT_URL" not in env:
            pinned = getattr(self.config, "session", None)
            env["LCM_DEFAULT_URL"] = (
                pinned.rebased().url if isinstance(pinned, LCMConfig) else default_lcm_url()
            )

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
        cmd.extend(self.config.to_cli_args(self._launch_section_fields()))
        cmd.extend(self.config.extra_args)
        return cmd

    def _stdin_blob(self, topics: dict[str, str]) -> bytes:
        """The JSON line the native process reads its launch from."""
        # Fields a launch section carries stay out of the config.
        config_dict = {
            k: v
            for k, v in self.config.to_config_dict().items()
            if k not in self._launch_section_fields()
        }
        if "frame_id_prefix" in self.config.base_fields:
            # The namespace lives in the instance name, so send the resolved prefix.
            config_dict["frame_id_prefix"] = self.frame_id_prefix or None
        sections = self._launch_sections()
        blob: dict[str, Any] = {
            "traits": list(sections),
            "topics": topics,
            "config": config_dict or None,
            "session": self._session().to_wire(),
            "rpc": self._rpc_section(),
            **sections,
        }
        qos = self._collect_output_qos()
        if qos:
            blob["qos"] = qos
        return json.dumps(blob).encode() + b"\n"

    @property
    def _sends_the_launch_line(self) -> bool:
        """Whether the process gets the stdin launch line: when asked, and always for a module with a launch section, which reaches it no other way."""
        return self.config.stdin_config or any(
            "native_launch_section" in vars(base) for base in type(self).__mro__
        )

    def _launch_sections(self) -> dict[str, Any]:
        """Each base's own ``native_launch_section`` (name -> section), most basic first; the names are the launch's traits, which its Rust ``#[module(traits(...))]`` must match."""
        sections: dict[str, Any] = {}
        for base in reversed(type(self).__mro__):
            if "native_launch_section" in vars(base):
                sections.update(vars(base)["native_launch_section"](self))
        return sections

    @classmethod
    def _launch_section_fields(cls) -> frozenset[str]:
        """The config fields a base's launch section carries (its ``native_launch_fields``), which leave the config."""
        return frozenset().union(
            *(vars(base).get("native_launch_fields", ()) for base in cls.__mro__)
        )

    def _rpc_section(self) -> dict[str, Any]:
        """Where the process serves each rpc and registers, so it never has to know how Python names them."""

        transport = self.rpc
        if transport is None:
            raise RuntimeError(f"[{self._module_label}] stopped before launch")

        def address(method: str) -> dict[str, str]:
            name = f"{self._rpc_address}/{method}"
            return {"name": name, **transport.call_address(name)}

        section: dict[str, Any] = {"calls": {m: address(m) for m in self.native_rpc_names()}}
        if self._sends_the_launch_line:
            section["start"] = address(_PROCESS_START)
            section["stop"] = address("stop")
            # How dimos tags a tuple in a call's arguments, for a process that can't import dimos.
            section["tuple_tag"] = TAG_TUPLE
            # The rpc message version, for a process that can't import dimos.
            section["wire_version"] = RPC_WIRE_VERSION
            section["register"] = {
                "channel": self._register_channel,
                "kind": MODULE_REGISTRATION_KIND,
                "name": self._rpc_address,
            }
        return section

    @rpc
    def start(self) -> None:
        if self._sends_the_launch_line:
            self._launch_serving_process()
            timeout = self.config.rpc_timeouts.get("start", self.config.default_rpc_timeout)
            self.rpc.call_sync(
                f"{self._rpc_address}/{_PROCESS_START}", ((), {}), rpc_timeout=timeout
            )
            return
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
        # Built before the spawn: a config that cannot be serialized must fail
        # without leaving a child blocked on a stdin line it will never get.
        stdin_blob = self._stdin_blob(topics) if self._sends_the_launch_line else None
        self._registrations = None
        self._launch(self._argv(topics), stdin_blob)

    def _launch_serving_process(self) -> None:
        """Launch the process and wait until it registers its rpcs; a running one is kept."""
        if self._process is not None and self._process.poll() is None:
            return
        self._prepare_native()
        topics = self._collect_topics()
        # Heard before the spawn, so the process cannot register before anyone listens.
        register = make_transport(REGISTER_CHANNEL)
        registrations: queue.Queue[dict[str, Any] | None] = queue.Queue()
        self._registrations = registrations
        self._registered = False

        def heard(registration: dict[str, Any]) -> None:
            # Every registration shares REGISTER_CHANNEL; keep only this module's.
            if (
                registration.get("kind") == MODULE_REGISTRATION_KIND
                and registration.get("name") == self._rpc_address
            ):
                registrations.put(registration)

        unsubscribe = register.subscribe(heard)
        try:
            self._register_channel = register.channel
            stdin_blob = self._stdin_blob(topics)
            self._launch(self._argv(topics), stdin_blob)
            self._await_registration(registrations)
        except BaseException:
            # A process that failed its registration is never kept, so a retry relaunches it.
            self._end_process()
            raise
        finally:
            unsubscribe()
            register.stop()

    def _launch(self, cmd: list[str], stdin_blob: bytes | None) -> None:
        env = self._spawn_env()
        cwd = self._cwd or str(Path(self._executable).resolve().parent)

        logger.info(
            "Starting native process",
            module=self._module_label,
            cmd=" ".join(cmd),
            cwd=cwd,
        )

        # Preparation may have outlived stop(). Either shutdown wins here or it
        # sees both the child and its started watchdog. Write the stdin line after releasing it.
        with self._stop_lock:
            if self._stop_requested or self._stopping:
                raise RuntimeError(f"[{self._module_label}] stopped before launch")
            proc = subprocess.Popen(
                cmd,
                env=env,
                cwd=cwd,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                start_new_session=True,
                preexec_fn=_set_process_to_die_when_parent_dies,
            )
            self._process = proc
            self._stop_settled = threading.Event()
            self._watchdog = threading.Thread(
                target=self._watch_process,
                daemon=True,
                name=f"native-watchdog-{self._module_label}",
            )
            self._watchdog.start()

        assert proc.stdin is not None
        with contextlib.closing(proc.stdin):
            if stdin_blob is not None:
                proc.stdin.write(stdin_blob)
        logger.info("Native process started", module=self._module_label, pid=proc.pid)

    def _await_registration(self, registrations: queue.Queue[dict[str, Any] | None]) -> None:
        """Wait for the process to register, and check it serves the @native_rpc methods."""
        timeout = self.config.rpc_timeouts.get("start", self.config.default_rpc_timeout)
        try:
            registration = registrations.get(timeout=timeout)
        except queue.Empty:
            raise TimeoutError(f"[{self._module_label}] did not register in {timeout}s") from None
        if registration is None:
            raise RuntimeError(f"[{self._module_label}] exited before it registered")
        served = sorted(registration["rpcs"])
        if served != self.native_rpc_names():
            raise RuntimeError(
                f"[{self._module_label}] serves rpcs {served}, "
                f"but its @native_rpc methods are {self.native_rpc_names()}"
            )
        with self._stop_lock:
            if self._process is None or self._process.poll() is not None:
                raise RuntimeError(f"[{self._module_label}] exited before it registered")
            self._registered = True

    @rpc
    def stop(self) -> None:
        with self._stop_lock:
            if self._stop_requested:
                return
            self._stop_requested = True
        self._end_process()
        super().stop()

    def _end_process(self) -> None:
        """End the child, allowing a retry after failed registration."""
        # Capture refs under lock, but signal/wait/join outside it to avoid
        # deadlocking with the watchdog's own stop() call.
        with self._stop_lock:
            if self._stopping:
                return
            self._stopping = True
            proc = self._process
            watchdog = self._watchdog
            stop_settled = self._stop_settled

        # Only a process that registered serves its stop rpc; any other gets SIGTERM at once.
        if proc is not None and stop_settled is not None and self._registered:
            # The stop hook runs, then the process exits; SIGTERM below only if it does not.
            def replied(result: Any) -> None:
                if isinstance(result, BaseException):
                    logger.error(
                        "Native stop hook failed", module=self._module_label, error=str(result)
                    )
                stop_settled.set()

            unsubscribe = self.rpc.call(f"{self._rpc_address}/stop", ((), {}), replied)
            # A process that exits without answering ends the wait too.
            stop_settled.wait(self.config.shutdown_timeout)
            unsubscribe()
            with contextlib.suppress(subprocess.TimeoutExpired):
                proc.wait(timeout=self.config.shutdown_timeout)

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
            self._stopping = False

    def _watch_process(self) -> None:
        proc = self._process
        stop_settled = self._stop_settled
        if proc is None:
            return
        pid = proc.pid

        stdout_t = self._start_reader(proc.stdout, "info", pid)
        stderr_t = self._start_reader(proc.stderr, "warning", pid)
        rc = proc.wait()
        if stop_settled is not None:
            stop_settled.set()
        if self._registrations is not None:
            # Wakes a start() still waiting for the process to register.
            self._registrations.put(None)
        stdout_t.join(timeout=self.config.shutdown_timeout)
        stderr_t.join(timeout=self.config.shutdown_timeout)

        with self._stop_lock:
            # Failed registration belongs to the launcher. Closing the module
            # here would also prevent a subsequent start from retrying.
            if proc is not self._process or (
                self._registrations is not None and not self._registered
            ):
                return
            stopping = self._stopping
        if stopping:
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
        self._events.publish(
            "module_crashed", error=RuntimeError(f"The native process exited with code {rc}")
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

        self.config.require_nix()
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
