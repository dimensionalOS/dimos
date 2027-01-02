# Copyright 2025-2026 Dimensional Inc.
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
import asyncio
from collections.abc import AsyncGenerator, Callable
from dataclasses import dataclass
from functools import partial
import inspect
import json
import sys
import threading
from types import SimpleNamespace
from typing import (
    TYPE_CHECKING,
    Any,
    ClassVar,
    Literal,
    Protocol,
    TypeGuard,
    get_args,
    get_origin,
    get_type_hints,
)

from pydantic import Field
import reactivex as rx
from reactivex import operators as ops
from reactivex.disposable import CompositeDisposable, Disposable
from reactivex.scheduler import TimeoutScheduler

from dimos.core.core import T, rpc
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.introspection.module.info import (
    RpcInfo,
    StreamDescriptor,
    extract_module_info,
    extract_rpc_info,
)
from dimos.core.introspection.module.render import render_module_io
from dimos.core.module_events import (
    ModuleEvent,
    ModuleEventPublisher,
    ModuleEventWatcher,
    SkillInfo as SkillInfo,
    run_namespace,
)
from dimos.core.resource import CompositeResource
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import IO, In, Out, RemoteOut, Transport, TransportSpec
from dimos.core.transport import PubSubTransport
from dimos.core.transport_factory import rpc_backend
from dimos.protocol.rpc.spec import DEFAULT_RPC_TIMEOUT, DEFAULT_RPC_TIMEOUTS, RPCSpec
from dimos.protocol.service.spec import BaseConfig, Configurable
from dimos.protocol.tf.tf import TF
from dimos.utils import colors
from dimos.utils.generic import classproperty
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

if TYPE_CHECKING:
    from reactivex import Observable
    from reactivex.abc import DisposableBase

    from dimos.core.coordination.blueprints import Blueprint
    from dimos.core.introspection.module.info import ModuleInfo

if sys.version_info >= (3, 14):
    from annotationlib import Format

if sys.version_info >= (3, 13):
    from typing import TypeVar
else:
    from typing_extensions import TypeVar


# Skill metadata derives from the class, so one build serves every instance.
# The lock makes a worker's deploy warm-up and the module's start share it.
_skills_by_class: dict[type, list[SkillInfo]] = {}
_skills_lock = threading.Lock()


@dataclass(frozen=True, slots=True)
class PeekNotFound:
    """Sentinel returned by `Module.peek_stream` when the named stream is
    not present on a module. A class instance survives the RPC round trip so
    `Dimos.peek_stream` can `isinstance(result, PeekNotFound)`-test the reply.
    """

    def __repr__(self) -> str:
        return "<PeekNotFound>"


def _run_loop(loop: asyncio.AbstractEventLoop) -> None:
    try:
        loop.run_forever()
    finally:
        # A stopped loop that is never closed warns (ResourceWarning) when it is collected.
        loop.close()


def get_loop() -> tuple[asyncio.AbstractEventLoop, threading.Thread | None]:
    try:
        running_loop = asyncio.get_running_loop()
        return running_loop, None
    except RuntimeError:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        loop.set_task_factory(_logging_task_factory)

        thr = threading.Thread(target=_run_loop, args=(loop,), daemon=True)
        thr.start()
        return loop, thr


Deployment = Literal["python", "docker"]


class ModuleConfig(BaseConfig):
    rpc_transport: type[RPCSpec] = Field(default_factory=rpc_backend)
    default_rpc_timeout: float = DEFAULT_RPC_TIMEOUT
    rpc_timeouts: dict[str, float] = Field(default_factory=lambda: dict(DEFAULT_RPC_TIMEOUTS))
    frame_id_prefix: str | None = None
    frame_id: str | None = None
    # Blueprint identity for a named instance (see BlueprintAtom.instance_name).
    # Also supplies the default RPC alias when set.
    instance_name: str | None = None
    # Optional RPC alias in a blueprint. The coordinator passes the resolved
    # wire address to the module, independently of its instance and stream names.
    rpc_name: str | None = None
    # The names of the modules of the deployment, this one included. The coordinator
    # passes them, so that a module can tell when all of them have started.
    deployed_modules: tuple[str, ...] = ()
    g: GlobalConfig = global_config


ModuleConfigT = TypeVar("ModuleConfigT", bound=ModuleConfig, default=ModuleConfig)


class _BlueprintPartial(Protocol):
    def __call__(self, **kwargs: Any) -> "Blueprint": ...


class ModuleBase(Configurable, CompositeResource):
    config: ModuleConfig

    # Deployment target. Worker managers declare which deployment type they
    # handle; the coordinator routes modules accordingly.
    deployment: ClassVar[Deployment] = "python"

    # When True, this module must be the only one running on its worker
    # process. Used for heavy modules that would otherwise contend with
    # each other for CPU and the GIL.
    dedicated_worker: ClassVar[bool] = False

    # When True, this module gets its own worker started with `spawn` instead of `forkserver`.
    spawn_worker: ClassVar[bool] = False

    # When True, the worker imports the input types' decode dependencies right
    # after construction (see python_worker._start_warm_up). Set False where
    # Python never decodes the inputs, e.g. native modules, or when a heavy
    # input is optional.
    warm_up_inputs: ClassVar[bool] = True

    # The dotted path of a class that `dimos shell` builds with this module's handle
    # and binds to the variable the class gives as `name`. Its `banner` is one line
    # of the shell's banner that says what the helper is for.
    shell_helper: ClassVar[str | None] = None

    # When True, ``module_ready`` follows ``module_started`` at once. Set False where
    # other modules can only use this one after more work, and call ``announce_ready``
    # each time that work is done.
    ready_when_started: ClassVar[bool] = True

    _rpc: RPCSpec | None = None
    _tf: TF | None = None
    _loop: asyncio.AbstractEventLoop | None = None
    _loop_thread: threading.Thread | None
    _module_closed: bool = False
    _module_closed_lock: threading.Lock
    _loop_lock: threading.Lock
    _loop_thread_timeout: float = 2.0
    _main_gen: AsyncGenerator[None, None] | None = None
    _main_setup: asyncio.Task[None] | None = None
    _main_stopping: bool = False
    _tools: dict[str, Any]
    _tools_lock: threading.Lock

    def __init__(self, config_args: dict[str, Any]) -> None:
        super().__init__(**config_args)
        self._module_closed_lock = threading.Lock()
        self._loop_lock = threading.Lock()
        self._tools = {}
        self._tools_lock = threading.Lock()
        self._loop, self._loop_thread = get_loop()
        self._events = ModuleEventPublisher(
            self.config.instance_name or type(self).__name__, self._rpc_address, type(self).rpcs
        )
        try:
            self.rpc = self.config.rpc_transport(  # type: ignore[call-arg]
                rpc_timeouts=self.config.rpc_timeouts,
                default_rpc_timeout=self.config.default_rpc_timeout,
            )
            # start() before serve_module_rpc(): Zenoh's subscribe needs an open
            # session (acquired in start()), whereas LCM tolerates either order.
            self.rpc.start()  # type: ignore[attr-defined]
            self.rpc.serve_module_rpc(
                self,
                name=self._rpc_address,
                skip=self.rpcs_served_by_process,
                replace={"start": self._start_and_announce},
            )
        except ValueError:
            ...

    @classproperty
    def name(self) -> str:
        """Name for this module to be used for blueprint configs."""
        return self.__name__.lower()  # type: ignore[attr-defined,no-any-return]

    @property
    def _rpc_address(self) -> str:
        """Where this module's RPCs are served."""
        return self.config.rpc_name or self.config.instance_name or type(self).__name__

    @property
    def namespace(self) -> str:
        """The ``Blueprint.namespace`` levels in the instance name: ``fleet/robot0`` for ``fleet/robot0/odom``."""
        return (self.config.instance_name or "").rpartition("/")[0]

    @property
    def frame_id_prefix(self) -> str:
        """The namespace, then the config's own frame_id_prefix: ``robot0/custom``."""
        return "/".join(part for part in (self.namespace, self.config.frame_id_prefix) if part)

    @property
    def frame_id(self) -> str:
        base = self.config.frame_id or self.__class__.__name__
        return f"{self.frame_id_prefix}/{base}" if self.frame_id_prefix else base

    @rpc
    def build(self) -> None:
        """Optional build step for heavy one-time work (docker builds, LFS downloads, etc.).

        Called after deploy and stream wiring but before start().
        Has a very long timeout (24h) so long-running builds don't fail.
        Default is a no-op — override in subclasses that need a build step.
        """

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        """Raise ImportError with an install hint before starting any workers.

        Receives pinned module config kwargs merged with resolved overrides,
        without constructing the module. These kwargs are sparse; overrides
        must resolve any missing config defaults and must not create runtime resources.
        """

    @rpc
    def start(self) -> None:
        self._start_main()
        self._auto_bind_handlers()

    @rpc
    def stop(self) -> None:
        self._stop_main()
        super().stop()
        self._close_module()

    def _start_and_announce(self) -> None:
        """The ``start`` that other processes call: it also publishes how the start went."""
        try:
            self.start()
        except Exception as error:
            self._events.publish("module_crashed", error=error)
            raise
        try:
            skills = self.get_skills()
        except ImportError:
            skills = []  # no agent stack installed, so nothing will use skills
        except Exception:
            # A skill that cannot be described is not offered. The module still runs.
            logger.exception("Could not describe the module's skills", module=type(self).__name__)
            skills = []
        self._events.publish("module_started", skills=skills)
        if self.ready_when_started:
            self._events.publish("module_ready")

    def announce_ready(self) -> None:
        """Publish ``module_ready``: what this module offers to other modules is up to date.

        During ``start()`` it is held back until ``module_started`` is out.
        """
        self._events.publish("module_ready")

    def watch_modules(
        self, callback: Callable[[ModuleEvent], None], rpc_name: str | None = None
    ) -> None:
        """Call ``callback`` with each event of this coordinator's modules until this module stops.

        A module publishes ``module_started``, with its skills, and ``module_ready`` when
        it starts, and ``module_stopped`` when it stops. ``module_crashed`` says its
        ``start()`` raised or its process died. The events of the modules that already
        run come first, and all calls are made on one thread.

        With ``rpc_name``, the RPC address of a module, only its events come. That
        module may run under another coordinator.
        """
        watcher = ModuleEventWatcher(callback, rpc_name or run_namespace(self._rpc_address))
        watcher.start()
        self.register_disposable(Disposable(watcher.stop))

    def when_modules_started(self, callback: Callable[[], None]) -> None:
        """Call ``callback`` once every module of the deployment has started, this one included.

        A module that was not deployed from a blueprint gets the call at once.
        """
        waiting = set(self.config.deployed_modules)
        if not waiting:
            callback()
            return

        def on_event(event: ModuleEvent) -> None:
            if event.event == "module_started" and event.name in waiting:
                waiting.remove(event.name)
                if not waiting:
                    callback()

        self.watch_modules(on_event)

    def module_client(self, event: ModuleEvent) -> RPCClient:
        """A client for the RPCs of the module that ``event`` is about."""
        return RPCClient(
            None, None, event.rpc_name, event.rpcs, rpc=self.rpc, instance_name=event.name
        )

    def _close_module(self) -> None:
        with self._module_closed_lock:
            if self._module_closed:
                return
            self._module_closed = True

        self._close_all_tools()
        self._close_rpc()
        self._events.close()

        # Save into local variables to avoid race when stopping concurrently
        # (from RPC and worker shutdown)
        with self._loop_lock:
            loop_thread = getattr(self, "_loop_thread", None)
            loop = getattr(self, "_loop", None)

            if loop_thread:
                if loop_thread.is_alive():
                    if loop:
                        loop.call_soon_threadsafe(loop.stop)
                    loop_thread.join(timeout=self._loop_thread_timeout)
                self._loop = None
                self._loop_thread = None

        if self._tf is not None:
            self._tf.dispose()
            self._tf = None

        # Stop transports and break the In/Out -> owner -> self reference
        # cycle so the instance can be freed by refcount instead of waiting for GC.
        for attr in [*self.inputs.values(), *self.outputs.values(), *self.ios.values()]:
            attr.stop()
            attr.owner = None

    def _close_all_tools(self) -> None:
        with self._tools_lock:
            streams = list(self._tools.values())
            self._tools.clear()
        for stream in streams:
            try:
                stream.stop()
            except Exception:
                logger.exception("failed to stop tool-stream during module close")

    def _close_rpc(self) -> None:
        if self.rpc:
            self.rpc.stop()  # type: ignore[attr-defined]
            self.rpc = None  # type: ignore[assignment]

    @property
    def outputs(self) -> dict[str, Out]:  # type: ignore[type-arg]
        return {
            name: s
            for name, s in self.__dict__.items()
            if isinstance(s, Out) and not name.startswith("_")
        }

    @property
    def inputs(self) -> dict[str, In]:  # type: ignore[type-arg]
        return {
            name: s
            for name, s in self.__dict__.items()
            if isinstance(s, In) and not name.startswith("_")
        }

    @property
    def ios(self) -> dict[str, IO[Any]]:
        return {
            name: s
            for name, s in self.__dict__.items()
            if isinstance(s, IO) and not name.startswith("_")
        }

    @property
    def tfbuffer(self) -> TF:
        """Lazy transform buffer over the module's declared ``tf`` port.

        Built on first touch, disposed with the module. Requires a
        ``tf: In[TFMessage]`` or ``tf: IO[TFMessage]`` port declaration.
        """
        if self._tf is None:
            port = getattr(self, "tf", None)
            if not isinstance(port, (In, IO, Out)):
                raise TypeError(
                    f"{type(self).__name__} has no tf port — declare "
                    "`tf: In[TFMessage]` (or IO[TFMessage]) to use tfbuffer"
                )
            if getattr(port, "_transport", None) is None:
                raise RuntimeError(
                    f"{type(self).__name__}.tf port has no transport yet — "
                    "deploy via a blueprint or call set_transport('tf', ...) first"
                )
            self._tf = self._create_tfbuffer(port)
        return self._tf

    def _create_tfbuffer(self, port: Any) -> TF:
        return TF(port)

    @property
    def rpcs_served_by_process(self) -> frozenset[str]:
        """Rpcs this module's own process serves at its address, so Python must not."""
        return frozenset()

    @classproperty
    def rpcs(self) -> dict[str, Callable[..., Any]]:
        return {
            name: getattr(self, name)
            for name in dir(self)
            if not name.startswith("_")
            and name != "rpcs"  # Exclude the rpcs property itself to prevent recursion
            and callable(getattr(self, name, None))
            and hasattr(getattr(self, name), "__rpc__")
        }

    @rpc
    def _io_instance(self, color: bool = True) -> str:
        """Instance-level io() - shows actual running streams."""
        # IO ports are both, so they show under inputs and outputs alike.
        return render_module_io(
            name=self.__class__.__name__,
            inputs={**self.inputs, **self.ios},
            outputs={**self.outputs, **self.ios},
            rpcs=self.rpcs,
            color=color,
        )

    @rpc
    def get_stream_descriptors(self) -> list[StreamDescriptor]:
        """Describe current instance wiring, including transports set after deployment."""
        descriptors = []
        streams: dict[str, In[Any] | Out[Any] | IO[Any]] = {
            **self.inputs,
            **self.outputs,
            **self.ios,
        }
        for stream in streams.values():
            transport = stream.transport
            if transport is None:
                continue
            descriptors.append(
                StreamDescriptor(
                    module=self.config.instance_name or type(self).__name__,
                    name=stream.name,
                    direction="inout"
                    if isinstance(stream, IO)
                    else "in"
                    if isinstance(stream, In)
                    else "out",
                    type_name=f"{stream.type.__module__}.{stream.type.__qualname__}",
                    channel=transport.channel
                    if isinstance(transport, PubSubTransport)
                    else type(transport).__name__,
                    type=stream.type,
                    transport=TransportSpec.of(transport),
                )
            )
        return descriptors

    @rpc
    def get_config(self) -> dict[str, Any]:
        return self.config.model_dump(mode="json", fallback=repr)

    @rpc
    def get_rpc_signatures(self) -> list[RpcInfo]:
        """Describe every RPC's parameters and return annotation."""
        return [extract_rpc_info(fn) for fn in self.rpcs.values()]

    @classmethod
    def _io_class(cls, color: bool = True) -> str:
        """Class-level io() - shows declared stream types from annotations."""
        hints = _module_hints(cls)

        _yellow = colors.yellow if color else (lambda x: x)
        _green = colors.green if color else (lambda x: x)

        def is_stream(hint: type, stream_type: type) -> bool:
            origin = get_origin(hint)
            if origin is stream_type:
                return True
            if isinstance(hint, type) and issubclass(hint, stream_type):
                return True
            return False

        def format_stream(name: str, hint: type) -> str:
            args = get_args(hint)
            type_name = args[0].__name__ if args else "?"
            return f"{_yellow(name)}: {_green(type_name)}"

        inputs = {
            name: format_stream(name, hint)
            for name, hint in hints.items()
            if is_stream(hint, In) or is_stream(hint, IO)
        }
        outputs = {
            name: format_stream(name, hint)
            for name, hint in hints.items()
            if is_stream(hint, Out) or is_stream(hint, IO)
        }

        return render_module_io(
            name=cls.__name__,
            inputs=inputs,
            outputs=outputs,
            rpcs=cls.rpcs,
            color=color,
        )

    class _io_descriptor:
        """Descriptor that makes io() work on both class and instance."""

        def __get__(
            self, obj: "ModuleBase | None", objtype: "type[ModuleBase]"
        ) -> Callable[[bool], str]:
            if obj is None:
                return objtype._io_class
            return obj._io_instance

    io = _io_descriptor()

    @classmethod
    def _module_info_class(cls) -> "ModuleInfo":
        """Class-level module_info() - returns ModuleInfo from annotations."""

        hints = _module_hints(cls)

        def is_stream(hint: type, stream_type: type) -> bool:
            origin = get_origin(hint)
            if origin is stream_type:
                return True
            if isinstance(hint, type) and issubclass(hint, stream_type):
                return True
            return False

        def format_stream(name: str, hint: type) -> str:
            args = get_args(hint)
            type_name = args[0].__name__ if args else "?"
            return f"{name}: {type_name}"

        inputs = {
            name: format_stream(name, hint)
            for name, hint in hints.items()
            if is_stream(hint, In) or is_stream(hint, IO)
        }
        outputs = {
            name: format_stream(name, hint)
            for name, hint in hints.items()
            if is_stream(hint, Out) or is_stream(hint, IO)
        }

        return extract_module_info(
            name=cls.__name__,
            inputs=inputs,
            outputs=outputs,
            rpcs=cls.rpcs,
        )

    class _module_info_descriptor:
        """Descriptor that makes module_info() work on both class and instance."""

        def __get__(
            self, obj: "ModuleBase | None", objtype: "type[ModuleBase]"
        ) -> "Callable[[], ModuleInfo]":
            if obj is None:
                return objtype._module_info_class
            # For instances, extract from actual streams
            return lambda: extract_module_info(
                name=obj.__class__.__name__,
                inputs={**obj.inputs, **obj.ios},
                outputs={**obj.outputs, **obj.ios},
                rpcs=obj.rpcs,
            )

    module_info = _module_info_descriptor()

    @classproperty
    def blueprint(self) -> _BlueprintPartial:
        # Here to prevent circular imports.
        from dimos.core.coordination.blueprints import Blueprint

        return partial(Blueprint.create, self)  # type: ignore[arg-type]

    @rpc
    def set_module_ref(self, name: str, module_ref: "RPCClient") -> None:
        setattr(self, name, module_ref)

    @rpc
    def get_skills(self) -> list[SkillInfo]:
        cls = type(self)
        with _skills_lock:
            if cls not in _skills_by_class:
                _skills_by_class[cls] = self._build_skills()
            return _skills_by_class[cls]

    def _build_skills(self) -> list[SkillInfo]:
        cls = type(self)
        # Static lookup on the class: getattr on the instance would evaluate
        # properties, and those may raise when unconfigured (tfbuffer without
        # a tf port) or block on a lazy load.
        names = [
            name
            for name in dir(cls)
            if hasattr(inspect.getattr_static(cls, name, None), "__skill__")
        ]
        if not names:
            return []
        from langchain_core.tools import tool  # ~170ms: deferred to avoid CLI startup cost

        skills: list[SkillInfo] = []
        for name in names:
            attr = getattr(self, name)
            schema = json.dumps(tool(attr).args_schema.model_json_schema())
            uses = tuple(getattr(attr, "__skill_uses__", ()) or ())
            lifecycle = getattr(attr, "__skill_lifecycle__", "instant")
            skills.append(
                SkillInfo(
                    class_name=cls.__name__,
                    func_name=name,
                    args_schema=schema,
                    uses=uses,
                    lifecycle=lifecycle,
                )
            )
        return skills

    def spawn(self, coro: Any) -> Any:
        """
        Schedule a coroutine on self._loop from any thread.

        Use this instead of bare `asyncio.run_coroutine_threadsafe(coro,
        self._loop)` when scheduling a long-running async task sync context like
        start().

        Unhandled exceptions are routed to the module logger instead of being
        silently stored in the returned Future, which is the common pitfall when
        nothing ever reads `.result()`.
        """

        loop = self._loop
        if loop is None or not loop.is_running():
            raise RuntimeError(f"{type(self).__name__}._loop is not running")
        future = asyncio.run_coroutine_threadsafe(coro, loop)
        future.add_done_callback(self._log_async_handler_error)
        return future

    def process_observable(
        self,
        observable: "Observable[Any]",
        async_cb: Callable[[Any], Any],
    ) -> "DisposableBase":
        """Subscribe `async_cb` (an async function) to `observable`, dispatching
        each emitted value onto self._loop. Invocations are serialized through a
        per-subscription dispatcher task with LATEST coalescing. The subscription
        is registered for cleanup on stop()."""
        if not inspect.iscoroutinefunction(async_cb):
            raise TypeError("process_observable requires an `async def` callback")
        on_msg, dispatcher_disp = self._make_async_dispatch(async_cb)
        sub = observable.subscribe(on_msg)
        return self.register_disposable(CompositeDisposable(sub, dispatcher_disp))

    def start_tool(self, name: str) -> None:
        """Open a tool-stream channel named `name` for this module.

        Must be called from inside a `@skill` method's main thread. The caller's
        `progressToken` is captured at this moment so later updates can be
        routed as `notifications/progress` frames bound to the originating
        `tools/call`.

        If a stream named `name` is already active, this is a same-tool re-invoke
        (a capability takeover): the live stream is re-stamped with this
        invocation's acquire token -- so its eventual stop frame releases *this*
        hold -- and no second stream is opened. Background skills can therefore
        call `start_tool` unconditionally before any "already running" return.
        """
        # Lazy import
        from dimos.agents.mcp.tool_stream import ToolStream

        with self._tools_lock:
            existing = self._tools.get(name)
            if existing is not None:
                existing.rebind_acquire_token()
                return
            self._tools[name] = ToolStream(name)

    def tool_update(self, name: str, message: str) -> None:
        """Publish `message` on the tool-stream channel named `name`.

        Safe to call from any thread. If `name` is not currently active (never
        started, or already stopped), logs a warning and returns. Background
        loops racing against teardown don't need to guard themselves.
        """
        with self._tools_lock:
            stream = self._tools.get(name)
        if stream is None:
            logger.warning(
                "tool_update on unknown tool",
                tool=name,
                module=type(self).__name__,
            )
            return
        stream.send(message)

    def stop_tool(self, name: str) -> None:
        """Close the tool-stream channel named `name`."""
        with self._tools_lock:
            stream = self._tools.pop(name, None)
        if stream is None:
            return
        try:
            stream.stop()
        except Exception:
            logger.exception("Failed to stop tool-stream", tool=name)

    def _start_main(self) -> None:
        """
        If the subclass defines `async def main(self)` as an async generator
        with exactly one `yield`, run everything before the `yield` as part of
        start().
        """
        main_fn = getattr(type(self), "main", None)
        if main_fn is None:
            return
        if not inspect.isasyncgenfunction(main_fn):
            raise TypeError(
                f"{type(self).__name__}.main must be an `async def` with exactly "
                "one `yield` (an async generator function)"
            )
        gen = main_fn(self)

        async def setup() -> None:
            self._main_setup = asyncio.current_task()
            try:
                await gen.__anext__()
                if self._main_stopping:
                    # A generator can catch cancellation and still yield. Do not
                    # bind handlers or continue the caller's startup in that case.
                    raise asyncio.CancelledError
            except StopAsyncIteration:
                raise RuntimeError(
                    f"{type(self).__name__}.main must contain exactly one `yield` (found none)"
                ) from None
            finally:
                self._main_setup = None

        # Register and schedule together. Never hold the lock while waiting for
        # the first yield, as stop may need to interrupt a hardware wait.
        with self._loop_lock:
            loop = self._loop
            if self._main_stopping or loop is None or not loop.is_running():
                raise RuntimeError(f"{type(self).__name__}._loop is not running")
            self._main_gen = gen
            started = asyncio.run_coroutine_threadsafe(setup(), loop)
        started.result()

    def _stop_main(self) -> None:
        """Cancel unfinished setup or run teardown if main reached its yield."""
        with self._loop_lock:
            self._main_stopping = True
            gen = self._main_gen
            if gen is None:
                return
            self._main_gen = None
            loop = self._loop
            if loop is None or not loop.is_running():
                return

            async def finish() -> None:
                task = self._main_setup
                if task is not None:
                    task.cancel()
                    # Wait for async finally blocks. Setup may catch cancellation
                    # and yield anyway, in which case teardown still has to run.
                    await asyncio.gather(task, return_exceptions=True)
                await gen.__anext__()

            try:
                asyncio.run_coroutine_threadsafe(finish(), loop).result()
            except StopAsyncIteration:
                return
            except BaseException as e:
                # Do not fail teardown if main raises. Log and continue with best
                # effort to close the module.
                logger.exception(
                    f"Error during {type(self).__name__}.main teardown: {type(e).__name__}: {e}"
                )
                return
            # No StopAsyncIteration means main yielded a second time.
            try:
                asyncio.run_coroutine_threadsafe(gen.aclose(), loop).result()
            except BaseException:
                pass
        logger.error(
            f"{type(self).__name__}.main yielded more than once; "
            "expected exactly one yield (setup, then teardown)"
        )

    def _auto_bind_handlers(self) -> None:
        """
        For each declared `x: In[T]` or `x: IO[T]`, if `async def handle_x` exists,
        subscribe it via process_observable so it runs on self._loop.
        """
        # Validate every handler before subscribing any of them.
        bindings: list[tuple[Any, Callable[[Any], Any]]] = []
        for input_name, in_stream in {**self.inputs, **self.ios}.items():
            handler = getattr(self, f"handle_{input_name}", None)
            if handler is None:
                continue
            # Async @rpc wraps the coroutine fn in a sync dispatcher. Unwrap it
            # so we subscribe the raw coroutine fn instead of the wrapper (which
            # would block on run_coroutine_threadsafe from the rx thread).
            if hasattr(handler, "aio"):
                handler = handler.aio.__get__(self, type(self))
            if not inspect.iscoroutinefunction(handler):
                raise TypeError(
                    f"{type(self).__name__}.handle_{input_name} must be `async def` "
                    "(use a manual self.<input>.subscribe(...) for sync handlers)"
                )
            bindings.append((in_stream, handler))

        for in_stream, handler in bindings:
            # process_observable runs each handler through a per-subscription
            # dispatcher task on self._loop that serializes invocations and
            # keeps only the latest unprocessed message. We subscribe to
            # pure_observable() because the dispatcher already provides
            # backpressure.
            self.process_observable(in_stream.pure_observable(), handler)

    def _make_async_dispatch(
        self, async_handler: Callable[[Any], Any]
    ) -> tuple[Callable[[Any], None], "DisposableBase"]:
        """Build a sync callback that delivers `msg` into a single-slot LATEST
        mailbox drained by a dedicated dispatcher task on `self._loop`.

        Guarantees:
          - The handler is invoked at most one-at-a-time (no interleaving across
            awaits).
          - If messages arrive faster than the handler can process them,
            intermediate messages are dropped and only the most recent unprocessed
            message is kept (LATEST policy).
          - The returned Disposable cancels the dispatcher task.
        """
        loop = self._loop
        if loop is None or not loop.is_running():
            raise RuntimeError(f"{type(self).__name__}._loop is not running")

        async def _bootstrap() -> tuple[asyncio.Event, dict[str, Any], asyncio.Task[None]]:
            event = asyncio.Event()
            slot: dict[str, Any] = {"value": None, "has_value": False}

            async def dispatcher() -> None:
                try:
                    while True:
                        await event.wait()
                        event.clear()
                        if not slot["has_value"]:
                            continue
                        msg = slot["value"]
                        slot["value"] = None
                        slot["has_value"] = False
                        try:
                            await async_handler(msg)
                        except asyncio.CancelledError:
                            raise
                        except BaseException as e:
                            self._log_async_handler_exception(e)
                except asyncio.CancelledError:
                    return

            return event, slot, asyncio.create_task(dispatcher())

        event, slot, task = asyncio.run_coroutine_threadsafe(_bootstrap(), loop).result(timeout=5.0)

        def on_msg(msg: Any) -> None:
            loop_now = self._loop
            if loop_now is None or not loop_now.is_running():
                return

            def _set() -> None:
                slot["value"] = msg
                slot["has_value"] = True
                event.set()

            loop_now.call_soon_threadsafe(_set)

        disposed = False

        def _dispose() -> None:
            nonlocal disposed
            if disposed:
                return
            disposed = True
            loop_now = self._loop
            if loop_now is not None and loop_now.is_running():
                loop_now.call_soon_threadsafe(task.cancel)

        return on_msg, Disposable(_dispose)

    def _log_async_handler_exception(self, e: BaseException) -> None:
        if isinstance(e, asyncio.CancelledError):
            return  # task cancelled during shutdown
        # A coroutine interacting with a stopped loop surfaces as
        # RuntimeError ("Event loop is closed", "no running event loop",
        # etc.). Only swallow that when the loop is actually gone.  Anything
        # else (including RuntimeError raised by user code while the loop is
        # healthy) is a real bug worth logging.
        loop = self._loop
        if isinstance(e, RuntimeError) and (loop is None or not loop.is_running()):
            return
        # Include exception type+message in the event string so it is
        # visible on consoles whose formatters strip exc_info/traceback.
        logger.exception(
            f"Unhandled error in async task on {type(self).__name__}._loop: {type(e).__name__}: {e}"
        )

    def _log_async_handler_error(self, fut: Any) -> None:
        try:
            fut.result()
        except BaseException as e:
            self._log_async_handler_exception(e)


def _module_hints(
    module: type, *, defining: bool = False, instance: object | None = None
) -> dict[str, Any]:
    """Resolve each effective annotation in the class that declared it."""
    unresolved = (NameError, AttributeError, KeyError, ImportError, TypeError)

    def stream_origin(annotation: Any, globalns: dict[str, Any], localns: dict[str, Any]) -> Any:
        """Follow aliases to the outer stream without evaluating a missing payload."""
        import ast
        from typing import Annotated, ForwardRef

        seen: set[str] = set()
        while True:
            if isinstance(annotation, ForwardRef):
                annotation = annotation.__forward_arg__
            if get_origin(annotation) is Annotated:
                annotation = get_args(annotation)[0]
                continue
            if not isinstance(annotation, str):
                return get_origin(annotation)
            if annotation in seen:
                return None
            seen.add(annotation)
            node = ast.parse(annotation.strip(), mode="eval").body
            if isinstance(node, ast.Constant):
                annotation = node.value
                continue
            root = node.value if isinstance(node, ast.Subscript) else node
            attributes: list[str] = []
            while isinstance(root, ast.Attribute):
                attributes.append(root.attr)
                root = root.value
            if not isinstance(root, ast.Name):
                return None
            annotation = localns.get(root.id, globalns.get(root.id))
            try:
                for attribute in reversed(attributes):
                    annotation = getattr(annotation, attribute)
            except unresolved:
                return None
            if isinstance(node, ast.Subscript):
                if (
                    annotation is Annotated
                    and isinstance(node.slice, ast.Tuple)
                    and node.slice.elts
                ):
                    annotation = ast.unparse(node.slice.elts[0])
                    continue
                return annotation

    declared_by: dict[str, type] = {}
    by_class: list[tuple[type, dict[str, Any]]] = []
    for base in reversed(module.__mro__):
        if sys.version_info >= (3, 14):
            try:
                annotations = inspect.get_annotations(base, format=Format.FORWARDREF)
            except unresolved:
                # A known module with a missing attribute can fail even in FORWARDREF.
                annotations = inspect.get_annotations(base, format=Format.STRING)
        else:
            annotations = inspect.get_annotations(base)
        if annotations:
            by_class.append((base, annotations))
            declared_by.update(dict.fromkeys(annotations, base))

    # Resolve each class's fields together without re-evaluating inherited
    # annotations in a subclass's namespace.
    hints: dict[str, Any] = {}
    for base, annotations in by_class:
        fields = {name: value for name, value in annotations.items() if declared_by[name] is base}
        if not fields:
            continue
        owner = sys.modules.get(base.__module__)
        globalns = vars(owner).copy() if owner is not None else {}
        # Class locals shadow type parameters, which shadow module globals.
        localns = {param.__name__: param for param in getattr(base, "__type_params__", ())}
        # A proxy placeholder such as image = None must not hide image.Image.
        localns.update(
            (name, value)
            for name, value in vars(base).items()
            if value is not None or name not in declared_by
        )
        resolve = partial(get_type_hints, globalns=globalns, localns=localns)
        try:
            hints.update(resolve(SimpleNamespace(__annotations__=fields)))
        except unresolved:
            # One missing name must not hide the other ports.
            defaults = {"In": In, "Out": Out, "IO": IO, "Any": Any, **globalns}
            target = module if instance is None else instance
            implicit_io = object()
            probe = {"IO": implicit_io, **globalns} if "IO" not in globalns else None
            for name, annotation in fields.items():
                # A type-only typing.IO looks just like a type-only dimOS IO.
                # Only protect existing state when the outer IO would be inferred.
                if probe is not None:
                    existing = inspect.getattr_static(target, name, None)
                    if (
                        existing is not None
                        and not isinstance(existing, IO)
                        and stream_origin(annotation, probe, localns) is implicit_io
                    ):
                        hints[name] = annotation
                        continue
                field = SimpleNamespace(__annotations__={name: annotation})
                try:
                    hints.update(resolve(field, globalns=defaults))
                except unresolved:
                    hints[name] = annotation
                    origin = stream_origin(annotation, defaults, localns)
                    if origin is In or origin is Out or origin is IO:
                        if not defining:
                            raise
                        # Only the proxy hook needs a marker. Re-resolve at every use.
                        hints[name] = origin[Any]

        for name in fields:
            hint = hints[name]
            if hint is not In and hint is not Out and hint is not IO:
                continue
            # An unbound IO, In or Out may still be a user's later class.
            # At definition, reject only bare streams that resolve without stand-ins.
            if defining and hint.__name__ not in globalns:
                field = SimpleNamespace(__annotations__={name: fields[name]})
                try:
                    resolve(field)
                except NameError:
                    continue
            raise TypeError(
                f"{module.__name__}.{name} needs a message type: use {hint.__name__}[MessageType]"
            )
    return {name: hints[name] for name in declared_by}


class Module(ModuleBase):
    def __init_subclass__(cls, **kwargs: Any) -> None:
        """Reject bare streams and set class-level None attributes for typed streams.

        This is needed because Dask's Actor proxy looks up attributes on the class
        (not instance) when proxying attribute access. Without class-level attributes,
        the proxy would fail with AttributeError even though the instance has the attrs.
        """
        super().__init_subclass__(**kwargs)

        for name, hint in _module_hints(cls, defining=True).items():
            if get_origin(hint) in (In, Out, IO):
                # Set class-level attribute if not already set.
                if not hasattr(cls, name) or getattr(cls, name) is None:
                    setattr(cls, name, None)

    def __init__(self, **kwargs: Any) -> None:
        self.ref = None

        for name, ann in _module_hints(type(self), instance=self).items():
            origin = get_origin(ann)
            if origin is Out:
                inner, *_ = get_args(ann) or (Any,)
                stream = Out(inner, name, self)  # type: ignore[var-annotated]
                setattr(self, name, stream)
            elif origin is In:
                inner, *_ = get_args(ann) or (Any,)
                stream = In(inner, name, self)  # type: ignore[assignment]
                setattr(self, name, stream)
            elif origin is IO:
                inner, *_ = get_args(ann) or (Any,)
                stream = IO(inner, name, self)  # type: ignore[assignment]
                setattr(self, name, stream)
        super().__init__(config_args=kwargs)

    def __str__(self) -> str:
        return f"{self.__class__.__name__}"

    @rpc
    def set_transport(self, stream_name: str, transport: Transport) -> bool:  # type: ignore[type-arg]
        stream = getattr(self, stream_name, None)
        if not stream:
            raise ValueError(f"{stream_name} not found in {self.__class__.__name__}")

        if not isinstance(stream, (In, Out, IO)):
            raise TypeError(f"Output {stream_name} is not a valid stream")

        stream._transport = transport
        return True

    @rpc
    def peek_stream(self, stream_name: str, timeout: float) -> Any:
        """Return the next emission on a named stream, a `PeekNotFound`
        sentinel if no such stream exists, or `None` on timeout/error.

        Used by `Dimos.peek_stream` to scan running modules.
        """
        stream = (
            self.outputs.get(stream_name)
            or self.inputs.get(stream_name)
            or self.ios.get(stream_name)
        )
        if stream is None:
            return PeekNotFound()
        try:
            if isinstance(stream, Out) and stream.transport is not None:
                # External sources such as DimSim publish straight to the bus.
                # Keep local emissions too: send-only transports do not loop back.
                return (
                    rx.merge(stream.pure_observable(), stream.transport.pure_observable())
                    .pipe(ops.first(), ops.timeout(timeout, scheduler=TimeoutScheduler.singleton()))
                    .run()
                )
            return stream.get_next(timeout)
        except Exception:
            return None

    # called from remote
    def connect_stream(self, input_name: str, remote_stream: RemoteOut[T]):  # type: ignore[no-untyped-def]
        input_stream = getattr(self, input_name, None)
        if not input_stream:
            raise ValueError(f"{input_name} not found in {self.__class__.__name__}")
        if not isinstance(input_stream, In):
            raise TypeError(f"Input {input_name} is not a valid stream")
        input_stream.connection = remote_stream


ModuleSpec = tuple[type[ModuleBase], GlobalConfig, dict[str, Any]]


def is_module_type(value: object) -> TypeGuard[type[Module]]:
    try:
        return inspect.isclass(value) and issubclass(value, Module)
    except Exception:
        return False


def _logging_task_factory(
    loop: asyncio.AbstractEventLoop, coro: Any, **kwargs: Any
) -> asyncio.Task[Any]:
    """
    Adds a done callback to log unhandled exceptions from any task created on
    the loop.
    """
    task = asyncio.Task(coro, loop=loop, **kwargs)
    task.add_done_callback(_log_task_exception)
    return task


def _log_task_exception(task: asyncio.Task[Any]) -> None:
    if task.cancelled():
        return
    try:
        exc = task.exception()
    except asyncio.InvalidStateError:
        return
    if exc is None or isinstance(exc, (asyncio.CancelledError, StopAsyncIteration)):
        return
    # Calling task.exception() above marks the exception as retrieved, so
    # asyncio's GC-time logger won't fire. We must log here.
    name = task.get_name()
    logger.error(
        f"Unhandled exception in async task {name!r}: {type(exc).__name__}: {exc}",
        exc_info=exc,
    )
