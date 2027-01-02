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

from __future__ import annotations

from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, field
import enum
from functools import partial
from threading import RLock
from typing import (
    TYPE_CHECKING,
    Any,
    Generic,
    Literal,
    TypeAlias,
    TypeVar,
)

from pydantic import BaseModel
import reactivex as rx
from reactivex import operators as ops
from reactivex.disposable import CompositeDisposable, Disposable, SerialDisposable
from reactivex.scheduler import TimeoutScheduler

from dimos.core.resource import Resource
from dimos.utils import colors
from dimos.utils.callback_guard import CallbackCounts, CallbackGuard
from dimos.utils.logging_config import setup_logger
import dimos.utils.reactive as reactive
from dimos.utils.reactive import backpressure, to_observable

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator, Mapping

    from reactivex.observable import Observable

T = TypeVar("T")


logger = setup_logger()


# How a module declares a stream: In, Out or IO.
StreamDirection: TypeAlias = Literal["in", "out", "inout"]


class ObservableMixin(Generic[T]):
    # subscribes and returns the first value it receives
    # might be nicer to write without rxpy but had this snippet ready
    def get_next(self, timeout: float = 10.0) -> T:
        source = self.observable().pipe(ops.first())
        if timeout is not None:
            # An explicit scheduler: the default one keeps its cancelled timer thread
            # sleeping for the whole timeout after the value has arrived.
            source = source.pipe(ops.timeout(timeout, scheduler=TimeoutScheduler.singleton()))
        try:
            return source.run()  # type: ignore[no-any-return]
        except Exception as e:
            raise Exception(f"No value received after {timeout} seconds") from e

    def hot_latest(self) -> Callable[[], T]:
        return reactive.getter_streaming(self.observable())

    def pure_observable(self) -> Observable[T]:
        def _subscribe(observer, scheduler=None):  # type: ignore[no-untyped-def]
            unsubscribe = self.subscribe(observer.on_next)  # type: ignore[attr-defined]
            return Disposable(unsubscribe)

        return rx.create(_subscribe)

    # default return is backpressured because most
    # use cases will want this by default
    def observable(self) -> Observable[T]:
        return backpressure(self.pure_observable())


class State(enum.Enum):
    UNBOUND = "unbound"  # descriptor defined but not bound
    READY = "ready"  # bound to owner but not yet connected
    CONNECTED = "connected"  # input bound to an output
    FLOWING = "flowing"  # runtime: data observed


class Transport(Resource, ObservableMixin[T]):
    # Transports that expose a pydantic config override surface set this to the
    # config class; the blueprint config flow picks them up automatically. None
    # means "no overridable config" (LCM transports).
    _config_cls: type[BaseModel] | None = None

    # used by any local publishing stream (Out/IO); selfstream is None when
    # publishing without a source stream
    def broadcast(self, selfstream: Stream[T] | None, value: T) -> None:
        raise NotImplementedError

    def broadcast_if_current(self, stream: Out[T], value: T, cancelled: Callable[[], bool]) -> None:
        # Keep a stop behind a drive already in the transport. Local subscribers
        # run outside this lock so that a stalled callback cannot block a stop.
        with stream._send_lock:
            if not cancelled():
                self.broadcast(stream, value)

    # used by local Input
    def subscribe(
        self, callback: Callable[[T], Any], selfstream: Stream[T] | None = None
    ) -> Callable[[], None]:
        raise NotImplementedError

    def publish(self, msg: T) -> None:
        self.broadcast(None, msg)

    @classmethod
    def spec(cls, *args: Any, **kwargs: Any) -> TransportSpec:
        """Defer construction: capture ctor args for the coordinator to build later."""
        return TransportSpec(cls, args, kwargs)


@dataclass(frozen=True)
class TransportSpec:
    """Deferred transport construction: a transport class plus its ctor args.

    Blueprint authors declare transports via ``Cls.spec(...)`` so nothing is
    constructed at blueprint-definition time. The coordinator materializes
    specs at build time, once CLI/env/config overrides have resolved. A live
    transport is described the same way (``TransportSpec.of``) when stream
    metadata crosses a process boundary, so listing streams opens no sockets.
    """

    cls: type[Transport[Any]]
    args: tuple[Any, ...] = ()
    kwargs: Mapping[str, Any] = field(default_factory=dict)

    @classmethod
    def of(cls, transport: Transport[Any]) -> TransportSpec:
        """The spec that rebuilds ``transport``: its class plus the kwargs ``cbor_encode()`` reports."""
        encode = getattr(type(transport), "cbor_encode", None)
        if encode is None:
            raise TypeError(
                f"{type(transport).__name__} has no cbor_encode(), so it cannot be "
                "described to another process"
            )
        return cls(type(transport), kwargs=encode(transport))

    @property
    def config_cls(self) -> type[BaseModel] | None:
        # Set by transports that expose a pydantic config override surface
        return self.cls._config_cls

    def build(self, config: BaseModel | None = None) -> Transport[Any]:
        extra = {"config": config} if config is not None else {}
        return self.cls(*self.args, **self.kwargs, **extra)


class Stream(Generic[T]):
    _transport: Transport[T] | None

    def __init__(
        self,
        type: type[T],
        name: str,
        owner: Any | None = None,
        transport: Transport[T] | None = None,
    ) -> None:
        self.name = name
        self.owner = owner
        self.type = type
        if transport:
            self._transport = transport
        if not hasattr(self, "_transport"):
            self._transport = None

    @property
    def type_name(self) -> str:
        return getattr(self.type, "__name__", repr(self.type))

    def _color_fn(self) -> Callable[[str], str]:
        if self.state == State.UNBOUND:  # type: ignore[attr-defined]
            return colors.orange
        if self.state == State.READY:  # type: ignore[attr-defined]
            return colors.blue
        if self.state == State.CONNECTED:  # type: ignore[attr-defined]
            return colors.green
        return lambda s: s

    def __str__(self) -> str:
        return (
            self.__class__.__name__
            + " "
            + self._color_fn()(f"{self.name}[{self.type_name}]")
            + " @ "
            + colors.green(self.owner)  # type: ignore[arg-type]
            + ("" if not self._transport else " via " + str(self._transport))
        )

    def stop(self) -> None:
        if self._transport is not None:
            self._transport.stop()


def _module_name(owner: Any) -> str | None:
    if owner is None:
        return None
    config = getattr(owner, "config", None)
    return getattr(config, "instance_name", None) or type(owner).__name__


class ModuleStream(Stream[T], ObservableMixin[T]):
    """A stream as its module sees it. Its subscribers are called through a guard each.

    `callbacks` has the calls and the failures of all of them.
    """

    def __init__(self, *argv, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*argv, **kwargs)
        self.callbacks = CallbackCounts()

    def _subscribe(self, cb: Callable[[T], Any]) -> Callable[[], None]:
        """Subscribe `cb` as it is. Returns the unsubscribe function."""
        raise NotImplementedError

    def subscribe(self, cb: Callable[[T], Any]) -> Callable[[], None]:
        """Subscribe `cb`. Returns the unsubscribe function."""
        name = getattr(cb, "__qualname__", None) or repr(cb)
        return self._subscribe(partial(self._guard(callback=name).call, cb))

    def observable(self) -> Observable[T]:
        # The guard is where the subscriber runs, on the thread of its subscription. rx
        # stands between that thread and the subscriber, so its name is not known.
        return backpressure(to_observable(self._subscribe), make_guard=self._guard)

    def _guard(self, **fields: str) -> CallbackGuard:
        return CallbackGuard(
            self.callbacks, module=_module_name(self.owner), stream=self.name, **fields
        )


class Out(ModuleStream[T]):
    _transport: Transport[T]
    _subscribers: list[Callable[[T, Callable[[], bool] | None], None]]

    def __init__(self, *argv, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*argv, **kwargs)
        self._subscribers = []
        self._send_lock = RLock()

    @property
    def transport(self) -> Transport[T]:
        return self._transport

    @transport.setter
    def transport(self, value: Transport[T]) -> None:
        self._transport = value

    @property
    def state(self) -> State:
        return State.UNBOUND if self.owner is None else State.READY

    def cbor_encode(self) -> dict[str, Any]:
        return _remote_payload(self)

    @classmethod
    def cbor_decode(cls, data: dict[str, Any]) -> RemoteOut[Any]:
        return RemoteOut(**data)

    def publish(self, msg: T, *, cancelled: Callable[[], bool] | None = None) -> None:
        """Skip remaining deliveries if the sender cancels during a callback."""
        if cancelled is not None and cancelled():
            return
        if hasattr(self, "_transport") and self._transport is not None:
            if cancelled is None:
                self._transport.broadcast(self, msg)
            else:
                self._transport.broadcast_if_current(self, msg, cancelled)
        # Snapshot: a callback may unsubscribe during delivery (a peek completes on
        # its first value), and removing from the live list would skip the next one.
        for cb in list(self._subscribers):
            if cancelled is not None and cancelled():
                return
            cb(msg, cancelled)

    def _subscribe(self, cb: Callable[[T], Any]) -> Callable[[], None]:
        return self._subscribe_with_cancel(lambda msg, _: cb(msg))

    def _subscribe_with_cancel(
        self, cb: Callable[[T, Callable[[], bool] | None], None]
    ) -> Callable[[], None]:
        self._subscribers.append(cb)

        def unsubscribe() -> None:
            self._subscribers.remove(cb)

        return unsubscribe


def _remote_payload(stream: Stream[Any]) -> dict[str, Any]:
    """A module-side stream as seen from another process: a handle on the owner's Actor."""
    if stream.owner is None or not hasattr(stream.owner, "ref"):
        raise ValueError(f"Cannot serialise {type(stream).__name__} without an owner ref")
    return {
        "type": stream.type,
        "name": stream.name,
        "owner": stream.owner.ref,
        "transport": stream._transport,
    }


class RemoteStream(Stream[T]):
    @property
    def state(self) -> State:
        return State.UNBOUND if self.owner is None else State.READY

    def cbor_encode(self) -> dict[str, Any]:
        return {
            "type": self.type,
            "name": self.name,
            "owner": self.owner,
            "transport": self._transport,
        }

    @classmethod
    def cbor_decode(cls, data: dict[str, Any]) -> RemoteStream[Any]:
        return cls(**data)

    # this won't work but nvm
    @property
    def transport(self) -> Transport[T]:
        return self._transport  # type: ignore[return-value]

    @transport.setter
    def transport(self, value: Transport[T]) -> None:
        self.owner.set_transport(self.name, value).result()  # type: ignore[union-attr]
        self._transport = value


class RemoteOut(RemoteStream[T]):
    def connect(self, other: RemoteIn[T]):  # type: ignore[no-untyped-def]
        return other.connect(self)

    def subscribe(self, cb: Callable[[T], Any]) -> Callable[[], None]:
        return self.transport.subscribe(cb, self)


class IO(ModuleStream[T]):
    """Bidirectional stream: publishes to and subscribes on the same topic.

    An IO port sees the whole topic, including its own publishes (delivered
    back through transport loopback).
    """

    _transport: Transport[T]

    @property
    def transport(self) -> Transport[T]:
        return self._transport

    @transport.setter
    def transport(self, value: Transport[T]) -> None:
        self._transport = value

    @property
    def state(self) -> State:
        return State.UNBOUND if self.owner is None else State.READY

    def cbor_encode(self) -> dict[str, Any]:
        return _remote_payload(self)

    @classmethod
    def cbor_decode(cls, data: dict[str, Any]) -> RemoteIO[Any]:
        return RemoteIO(**data)

    def publish(self, msg: T) -> None:
        self._transport.broadcast(self, msg)

    def _subscribe(self, cb: Callable[[T], Any]) -> Callable[[], None]:
        return self.transport.subscribe(cb, self)


# representation of an IO port outside of the module
class RemoteIO(RemoteStream[T]):
    def publish(self, msg: T) -> None:
        self.transport.broadcast(self, msg)

    def subscribe(self, cb: Callable[[T], Any]) -> Callable[[], None]:
        return self.transport.subscribe(cb, self)


# representation of Input
# as views from inside of the module
class In(ModuleStream[T]):
    connection: RemoteOut[T] | None = None
    _transport: Transport[T]

    def __init__(
        self,
        type: type[T],
        name: str,
        owner: Any | None = None,
        transport: Transport[T] | None = None,
    ) -> None:
        super().__init__(type, name, owner, transport)
        self._local: dict[SerialDisposable, Callable[[T], Any]] = {}
        self._migrated: set[SerialDisposable] = set()
        self._connections = CompositeDisposable()
        self._forward_lock = RLock()
        self._binding = False

    def __str__(self) -> str:
        mystr = super().__str__()

        if not self.connection:
            return mystr

        return (mystr + " ◀─").ljust(60, "─") + f" {self.connection}"

    def cbor_encode(self) -> dict[str, Any]:
        return _remote_payload(self)

    @classmethod
    def cbor_decode(cls, data: dict[str, Any]) -> RemoteIn[Any]:
        return RemoteIn(**data)

    @contextmanager
    def _transport_binding(self) -> Iterator[None]:
        # subscribe can reenter before it returns the unsubscribe handle.
        with self._forward_lock:
            if self._binding:
                raise RuntimeError(f"Transport binding already in progress for input {self.name}")
            self._binding = True
        try:
            yield
        finally:
            with self._forward_lock:
                self._binding = False

    def _connect_remote(self, output: RemoteOut[T]) -> None:
        with self._transport_binding():
            with self._forward_lock:
                if self._connections.is_disposed:
                    return
                # Leave transport selection lazy until the first subscriber needs it.
                if not self._local:
                    self.connection = output
                    return

            if (transport := output.transport) is None:
                raise AttributeError(
                    f"Cannot bind input {self.name} to an output without a transport"
                )
            self._bind_local_subscriptions(transport, output)

    @property
    def transport(self) -> Transport[T]:
        if self._transport is None and self.connection is not None:
            self._transport = self.connection.transport
        return self._transport

    @transport.setter
    def transport(self, value: Transport[T]) -> None:
        with self._transport_binding():
            with self._forward_lock:
                if self._connections.is_disposed:
                    return
                if value is None or not self._local:
                    self._transport = value
                    return
            self._bind_local_subscriptions(value)

    def _bind_local_subscriptions(
        self, transport: Transport[T], output: RemoteOut[T] | None = None
    ) -> None:
        def bind(subscription: SerialDisposable, callback: Callable[[T], Any]) -> None:
            # A provider can keep a copy of deliver across an await, even after unsubscribe.
            target: tuple[CompositeDisposable, Callable[[T], Any]] | None = (
                self._connections,
                callback,
            )

            def release() -> None:
                nonlocal target
                target = None

            binding = CompositeDisposable(Disposable(release))
            rollback.callback(binding.dispose)
            subscription.disposable = binding

            def deliver(message: T) -> None:
                current = target
                if current is None:
                    return
                connections, receive = current
                if not binding.is_disposed and not connections.is_disposed:
                    receive(message)

            # If subscribe cancelled synchronously, add disposes the late handle immediately.
            binding.add(Disposable(transport.subscribe(deliver, self)))

        def stop_pending_transport() -> None:
            # Stream.stop could not see this transport while subscribe was running.
            if self._connections.is_disposed:
                transport.stop()

        # Keep local delivery intact until every bind succeeds. Transport.subscribe
        # can wait for callbacks, so release the lock and pick up any new subscribers.
        bound: set[SerialDisposable] = set()
        with ExitStack() as rollback:
            rollback.callback(stop_pending_transport)
            while True:
                with self._forward_lock:
                    if self._connections.is_disposed:
                        return
                    pending = [
                        (subscription, callback)
                        for subscription, callback in self._local.items()
                        if subscription not in bound
                    ]
                    if not pending:
                        self._transport = transport
                        if output is not None:
                            self.connection = output
                        # A shared provider can outlive the transport. Keep the handles for stop.
                        self._migrated.update(self._local)
                        self._local.clear()
                        break
                for subscription, callback in pending:
                    if subscription.is_disposed:
                        continue
                    bind(subscription, callback)
                    bound.add(subscription)
            rollback.pop_all()

    def connect(self, value: Out[T]) -> None:
        """Forward a local output until this input stops."""

        def forward(message: T, cancelled: Callable[[], bool] | None) -> None:
            def stopped() -> bool:
                return (cancelled is not None and cancelled()) or self._connections.is_disposed

            # Out.publish may have copied this callback before the input stopped.
            with self._forward_lock:
                if self._connections.is_disposed:
                    return
                transport = self.transport
                callbacks = list(self._local.items()) if transport is None else ()

            # A stop must be able to overtake a stalled encoder or listener.
            if transport is not None:
                if cancelled is None:
                    transport.publish(message)
                else:
                    transport.broadcast_if_current(value, message, stopped)
                return
            for subscription, callback in callbacks:
                if stopped():
                    return
                if not subscription.is_disposed:
                    callback(message)

        guard = value._guard(callback=forward.__qualname__)

        def guarded(message: T, cancelled: Callable[[], bool] | None) -> None:
            guard.call(partial(forward, cancelled=cancelled), message)

        self._connections.add(Disposable(value._subscribe_with_cancel(guarded)))

    def stop(self) -> None:
        with self._forward_lock:
            self._connections.dispose()
            subscriptions = self._migrated
            self._migrated = set()
            subscriptions.update(self._local)
            self._local.clear()
        # Unsubscribe outside the lock, even if another unsubscribe raises.
        with ExitStack() as cleanup:
            cleanup.callback(super().stop)
            for subscription in subscriptions:
                cleanup.callback(subscription.dispose)

    @property
    def state(self) -> State:
        return State.UNBOUND if self.owner is None else State.READY

    def _subscribe(self, cb: Callable[[T], Any]) -> Callable[[], None]:
        with self._forward_lock:
            if (transport := self.transport) is None:
                if self.connection is not None:
                    raise AttributeError(f"Remote output for input {self.name} has no transport")
                if self._connections.is_disposed:
                    raise RuntimeError(f"Cannot subscribe to stopped input {self.name}")
                if not self._connections:
                    logger.warning(
                        "Input has no source. Connect an output or assign a transport to receive messages.",
                        stream=self.name,
                    )
                subscription = SerialDisposable()
                self._local[subscription] = cb

                def unsubscribe() -> None:
                    with self._forward_lock:
                        self._local.pop(subscription, None)
                        self._migrated.discard(subscription)
                    subscription.dispose()

                return unsubscribe
        return transport.subscribe(cb, self)


# representation of input outside of module
# used for configuring streams, setting a transport
class RemoteIn(RemoteStream[T]):
    def connect(self, other: RemoteOut[T]) -> None:
        return self.owner.connect_stream(self.name, other).result()  # type: ignore[no-any-return, union-attr]

    # this won't work but that's ok
    @property  # type: ignore[misc]
    def transport(self) -> Transport[T]:
        return self._transport  # type: ignore[return-value]

    def publish(self, msg) -> None:  # type: ignore[no-untyped-def]
        self.transport.broadcast(self, msg)

    @transport.setter  # type: ignore[attr-defined, no-redef, untyped-decorator]
    def transport(self, value: Transport[T]) -> None:
        self.owner.set_transport(self.name, value).result()  # type: ignore[union-attr]
        self._transport = value
