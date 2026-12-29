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

"""The Orchestrator module."""

from collections import deque
from collections.abc import Callable, Mapping
from dataclasses import replace
from functools import partial
import json
from pathlib import Path
import threading
import time

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.introspection.module.info import RpcInfo, StreamDescriptor
from dimos.core.module import Module, ModuleConfig
from dimos.core.module_events import ModuleEvent
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import In, Out, Transport
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.String import String
from dimos.orchestration import engine
from dimos.orchestration.binding import Deployed, bind, resolve, streams
from dimos.orchestration.checks import CheckedDefinition
from dimos.orchestration.definition import OrchestratorDefinition, StreamValue
from dimos.orchestration.engine import (
    DEFAULT_LIMITS,
    AfterTimer,
    Call,
    ClearTimer,
    Effect,
    FaultReport,
    Limits,
    QueueItem,
    ReturnItem,
    Runtime,
    SendCancel,
    SendStart,
    SetTimer,
    StreamItem,
    Timer,
    TimerItem,
    TransitionRecord,
)
from dimos.orchestration.expressions import Plain
from dimos.orchestration.loader import LoadError, load_and_check
from dimos.orchestration.plain import field_to_plain, from_plain, to_plain
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# A start may run for as long as its node is active, so its RPC gets no practical deadline.
_START_TIMEOUT_S = 365 * 24 * 3600.0


def _named_modules(definition: OrchestratorDefinition) -> set[str]:
    """Every module a definition names in an RPC or a stream."""
    targets = [
        target
        for activity in definition.activities
        for target in (activity.start, activity.cancel)
        if target
    ]
    return {target.partition(".")[0] for target in [*targets, *streams(definition)]}


def _handled(item: QueueItem) -> str:
    """What a step handled, in words."""
    match item:
        case StreamItem(stream):
            return f"message on {stream}"
        case ReturnItem(call, _, raised):
            return f"{call.kind} of {call.rpc} {'raised' if raised else 'returned'}"
        case TimerItem(AfterTimer(node)):
            return f"after timer of {node}"
        case TimerItem(timer):
            return f"cancel deadline of {timer.node}"


def _remaining(
    timer: Timer, now: float, host_now: float, cancellations: dict[Timer, float]
) -> float:
    if timer in cancellations:
        return cancellations[timer] - host_now
    return timer.due - now


def _state(
    checked: CheckedDefinition, runtime: Runtime, now: float, cancellations: dict[Timer, float]
) -> dict[str, Plain]:
    """The active nodes, the values that change, the RPCs still out and the timers."""
    host_now = time.monotonic()
    constants = checked.definition.constants
    calls: list[Plain] = [
        {
            "node": call.node,
            "kind": call.kind,
            "phase": call.phase,
            "rpc": call.rpc,
            "args": dict(call.args),
        }
        for call in runtime.calls
    ]
    timers: list[Plain] = [
        {
            "node": timer.node,
            "kind": "after" if isinstance(timer, AfterTimer) else "cancel_deadline",
            "due_in_s": _remaining(timer, now, host_now, cancellations),
        }
        for timer in runtime.timers
    ]
    return {
        "active": [name for name in checked.tree.nodes if name in runtime.active],
        "blackboard": {k: v for k, v in runtime.blackboard.items() if k not in constants},
        "calls": calls,
        "timers": timers,
    }


class OrchestratorConfig(ModuleConfig):
    file: Path
    # A name the file uses for a module, to the module it means in this blueprint
    aliases: dict[str, str] = {}
    cancel_deadline_s: float = DEFAULT_LIMITS.cancel_deadline_s
    transition_cap: int = DEFAULT_LIMITS.transition_cap


class Orchestrator(Module):
    """Runs the state machine of an orchestrator file by calling other modules' RPCs."""

    config: OrchestratorConfig

    # The state after each step, and again whenever orchestrator_state_request is True.
    orchestrator_state: Out[String]
    orchestrator_state_request: In[Bool]
    # Manual text inputs. Orchestrator workflow matches the string to what it triggers
    orchestrator_request: In[String]

    def __init__(self, **kwargs: object) -> None:
        super().__init__(**kwargs)
        self._checked: CheckedDefinition | None = None
        self._rpcs: Mapping[str, RpcInfo] = {}
        # The RPCs and streams the file uses, as the state message describes them to a viewer.
        self._interface: dict[str, Plain] = {"rpcs": {}, "streams": {}}
        # Each deployed module's RPC address, by the name the file uses for it.
        self._addresses: dict[str, str] = {}
        # The modules that have started, by the name they were deployed under, and
        # the names of those that went away. start() waits on them.
        self._modules: dict[str, RPCClient] = {}
        self._gone: set[str] = set()
        self._stopping = False
        self._modules_changed = threading.Condition()
        self._queue: deque[QueueItem] = deque()
        self._wake = threading.Condition()
        self._running = False
        self._thread: threading.Thread | None = None
        # Only the engine thread touches the timers.
        self._timers: list[Timer] = []
        self._cancel_due: dict[Timer, float] = {}
        if self.clock.simulated:
            self.clock.on_tick(self._clock_tick)
        self._transports: list[Transport[object]] = []
        self._unsubscribes: list[Callable[[], None]] = []
        self._unreadable: set[str] = set()
        self._published = 0
        # The last state published, for orchestrator_state_request. Guarded by _publishing.
        self._latest: tuple[CheckedDefinition, Runtime, dict[Timer, float]] | None = None
        self._publishing = threading.RLock()

    @rpc
    def start(self) -> None:
        super().start()
        definition = load_and_check(self.config.file)
        if self.orchestrator_state_request.transport is not None:
            self.register_disposable(
                Disposable(self.orchestrator_state_request.subscribe(self._on_state_request))
            )
        # Against every module of the deployment, started or not, so that a name means
        # the same module whichever of them starts first.
        deployed_modules = set(self.config.deployed_modules)
        definition = resolve(definition, self.namespace, deployed_modules, self.config.aliases)
        # The check of the file reports a name that is not deployed.
        named = _named_modules(definition) & deployed_modules
        # A file may name this module, which says it has started only when start() returns.
        name = self.config.instance_name or type(self).__name__
        self._modules[name] = RPCClient(
            None, None, self._rpc_address, type(self).rpcs, rpc=self.rpc, instance_name=name
        )
        self.watch_modules(self._on_module_event)

        def settled() -> bool:
            return self._stopping or bool(named & self._gone) or named <= self._modules.keys()

        # The modules the file names get as long to start as any module does.
        timeout = self.config.rpc_timeouts.get("start", self.config.default_rpc_timeout)
        with self._modules_changed:
            self._modules_changed.wait_for(settled, timeout)
            if self._stopping:
                return
            started = dict(self._modules)
        not_started = sorted(named - started.keys())
        if not_started:
            raise RuntimeError(
                f"{self.config.file} names {', '.join(not_started)}, which did not start"
            )
        self._bind(definition, [started[module] for module in named])

    def _on_module_event(self, event: ModuleEvent) -> None:
        with self._modules_changed:
            if event.event == "module_started":
                self._modules[event.name] = self.module_client(event)
            elif event.gone:
                self._gone.add(event.name)
            self._modules_changed.notify_all()

    def _bind(self, definition: OrchestratorDefinition, modules: list[RPCClient]) -> None:
        """Check the file against the modules it names. The engine starts once every module has."""
        self._addresses = {module.instance_name: module.remote_name for module in modules}
        deployed, descriptors = self._describe(definition, modules)
        checked = bind(definition, deployed)
        if checked.problems:
            raise LoadError(self.config.file, checked.problems)

        self._checked = checked
        self._rpcs = deployed.rpcs
        targets = {t for a in definition.activities for t in (a.start, a.cancel) if t}
        self._interface = {
            "rpcs": {
                name: {"signature": info.signature, "doc": info.documentation}
                for name, info in deployed.rpcs.items()
                if name in targets
            },
            "streams": {
                name: getattr(deployed.streams[name], "msg_name", deployed.streams[name].__name__)
                for name in streams(definition)
                if name in deployed.streams
            },
        }
        for activity in definition.activities:
            self.rpc.rpc_timeouts[self._address(activity.start)] = _START_TIMEOUT_S
        with self._wake:
            self._running = True
        for stream, values in streams(definition).items():
            transport = descriptors[stream].transport.build()
            self._transports.append(transport)
            received = partial(self._on_message, stream, values)
            self._unsubscribes.append(transport.subscribe(received))
        # A module the file does not name may listen to what the first activity sets
        # off, so the engine waits for every module of the deployment.
        self.when_modules_started(partial(self._launch, checked))

    def _launch(self, checked: CheckedDefinition) -> None:
        with self._modules_changed:
            if self._stopping:
                return
            self._thread = threading.Thread(
                target=self._run, args=(checked,), name="orchestrator-engine", daemon=True
            )
            self._thread.start()

    @rpc
    def stop(self) -> None:
        with self._modules_changed:
            self._stopping = True
            self._modules_changed.notify_all()
        self._halt()
        # The engine thread ends first, so no start it is sending follows the cancels.
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._cancel_all()
        super().stop()

    def _describe(
        self, definition: OrchestratorDefinition, modules: list[RPCClient]
    ) -> tuple[Deployed, dict[str, StreamDescriptor]]:
        """Ask each module the definition names for its RPCs or its streams."""
        clients = {module.instance_name: module for module in modules}
        targets = [t for a in definition.activities for t in (a.start, a.cancel) if t]
        rpcs: dict[str, RpcInfo] = {}
        for module in sorted({target.partition(".")[0] for target in targets} & clients.keys()):
            infos: list[RpcInfo] = clients[module].get_rpc_signatures()
            rpcs.update({f"{module}.{info.name}": info for info in infos})
        descriptors: dict[str, StreamDescriptor] = {}
        publishers = {stream.partition(".")[0] for stream in streams(definition)}
        for module in sorted(publishers & clients.keys()):
            found: list[StreamDescriptor] = clients[module].get_stream_descriptors()
            descriptors.update({f"{module}.{descriptor.name}": descriptor for descriptor in found})
        message_types = {name: descriptor.type for name, descriptor in descriptors.items()}
        return Deployed(frozenset(clients), rpcs, message_types), descriptors

    def _run(self, checked: CheckedDefinition) -> None:
        limits = Limits(self.config.cancel_deadline_s, self.config.transition_cap)
        runtime = Runtime({})
        try:
            now = self.clock.now()
            runtime, effects = engine.start(checked, now, limits)
            self._perform(effects)
            self._publish(checked, runtime, now, "startup", effects)
            while (item := self._next()) is not None:
                before, now = runtime, self.clock.now()
                if isinstance(item, TimerItem):
                    self._cancel_due.pop(item.timer, None)
                runtime, effects = engine.step(checked, runtime, item, now, limits)
                self._perform(effects)
                # A step that only wrote stream values is not published.
                if effects or runtime.calls != before.calls or runtime.timers != before.timers:
                    self._publish(checked, runtime, now, _handled(item), effects)
        except Exception as error:
            logger.exception("Orchestrator engine stopped on an error")
            self._halt()
            self._cancel_all()
            stopped = replace(runtime, active=frozenset(), calls=(), timers=())
            rule = f"an engine error: {type(error).__name__}: {error}"
            self._publish(checked, stopped, self.clock.now(), "engine error", [], rule)

    def _publish(
        self,
        checked: CheckedDefinition,
        runtime: Runtime,
        now: float,
        handled: str,
        effects: list[Effect],
        error: str | None = None,
        *,
        cancellations: dict[Timer, float] | None = None,
    ) -> None:
        """Publish what one step did, the state after it and the definition, as JSON."""
        transitions: list[Plain] = [
            {"node": effect.node, "cause": effect.cause, "goto": effect.goto}
            for effect in effects
            if isinstance(effect, TransitionRecord)
        ]
        faults: list[Plain] = [
            {"rule": effect.rule, "node": effect.node}
            for effect in effects
            if isinstance(effect, FaultReport)
        ]
        if error is not None:
            faults = [{"rule": error, "node": None}]
        with self._publishing:
            self._published += 1
            if cancellations is None:
                # Only the engine reads its live timers. State requests use this snapshot
                # even if _next has already dequeued a deadline for the next step.
                cancellations = self._cancel_due.copy()
                self._latest = (checked, runtime, cancellations)
            message: dict[str, Plain] = {
                "seq": self._published,
                "handled": handled,
                "transitions": transitions,
                "fault": faults[0] if faults else None,
                **_state(checked, runtime, now, cancellations),
                "definition": checked.definition.model_dump(mode="json", by_alias=True),
                **self._interface,
            }
            # Under the lock, so the messages go out in seq order.
            self.orchestrator_state.publish(String(json.dumps(message)))

    def _on_state_request(self, message: Bool) -> None:
        """Publish the state again, for a viewer that joined between steps."""
        with self._publishing:
            if message.data and self._latest is not None:
                checked, runtime, cancellations = self._latest
                self._publish(
                    checked,
                    runtime,
                    self.clock.now(),
                    "state request",
                    [],
                    cancellations=cancellations,
                )

    def _clock_tick(self) -> None:
        with self._wake:
            self._wake.notify()

    def _next(self) -> QueueItem | None:
        """The next queue item, after adding the timers that are due. None once stopped."""
        with self._wake:
            while self._running:
                now = self.clock.now()
                host_now = time.monotonic()

                def remaining(timer: Timer, host_now: float = host_now, now: float = now) -> float:
                    return _remaining(timer, now, host_now, self._cancel_due)

                for timer in sorted(self._timers, key=remaining):
                    if remaining(timer) <= 0:
                        self._timers.remove(timer)
                        engine.enqueue(self._queue, TimerItem(timer))
                if self._queue:
                    return self._queue.popleft()
                # A paused graph still needs to enforce RPC cancellation timeouts.
                waits = [
                    remaining(t)
                    for t in self._timers
                    if not self.clock.simulated or t in self._cancel_due
                ]
                self._wake.wait(min(*waits, threading.TIMEOUT_MAX) if waits else None)
            return None

    def _add(self, item: QueueItem) -> None:
        with self._wake:
            if self._running:
                engine.enqueue(self._queue, item)
                self._wake.notify()

    def _perform(self, effects: list[Effect]) -> None:
        for effect in effects:
            match effect:
                case SendStart(call) | SendCancel(call):
                    self._send(call)
                case SetTimer(timer):
                    self._timers.append(timer)
                    if self.clock.simulated and not isinstance(timer, AfterTimer):
                        self._cancel_due[timer] = time.monotonic() + self.config.cancel_deadline_s
                case ClearTimer(timer):
                    if timer in self._timers:
                        self._timers.remove(timer)
                    self._cancel_due.pop(timer, None)
                case TransitionRecord(node, cause, goto):
                    logger.info("Orchestrator transition", node=node, cause=cause, goto=goto)
                case FaultReport(rule, node, event, blackboard):
                    # The logger keeps the keyword event for its own message.
                    logger.error(
                        "Orchestrator fault",
                        rule=rule,
                        node=node,
                        handling=event,
                        blackboard=dict(blackboard),
                    )
                    self._halt()

    def _address(self, target: str) -> str:
        """The RPC name of a target written `Module.rpc`, at that module's address."""
        module, _, rpc = target.partition(".")
        return f"{self._addresses.get(module, module)}/{rpc}"

    def _send(self, call: Call) -> None:
        with self._wake:
            if call.kind == "start" and not self._running:
                return
        name = self._address(call.rpc)
        annotations = {param.name: param.annotation for param in self._rpcs[call.rpc].params}
        try:
            arguments = {
                key: from_plain(value, annotations.get(key, object))
                for key, value in call.args.items()
            }
            if call.node is None:
                # A cancel sent by a fault. The engine ignores its return.
                self.rpc.call_nowait(name, ((), arguments))
            else:
                self.rpc.call(name, ((), arguments), partial(self._returned, call))
        except Exception as error:
            logger.error("Orchestrator could not send an RPC", rpc=call.rpc, error=str(error))
            self._add(ReturnItem(call, raised=True))

    def _returned(self, call: Call, value: object) -> None:
        checked = self._checked
        wanted = (
            checked is not None
            and call.kind == "start"
            and call.node is not None
            and checked.tree.nodes[call.node].result is not None
        )
        if isinstance(value, BaseException):
            logger.warning("Orchestrator RPC raised", rpc=call.rpc, error=str(value))
            self._add(ReturnItem(call, raised=True))
        elif not wanted:
            self._add(ReturnItem(call))
        else:
            try:
                self._add(ReturnItem(call, to_plain(value)))
            except TypeError as error:
                logger.error("Orchestrator cannot keep a result", rpc=call.rpc, error=str(error))
                self._add(ReturnItem(call, raised=True))

    def _on_message(self, stream: str, values: tuple[StreamValue, ...], message: object) -> None:
        """Queue one message with every stream value read from it. One that cannot be read drops it."""
        read: dict[str, Plain] = {}
        for value in values:
            try:
                read[value.name] = field_to_plain(message, value.field, value.name)
            except (AttributeError, TypeError) as error:
                if value.name not in self._unreadable:
                    self._unreadable.add(value.name)
                    logger.error(
                        "Orchestrator cannot read a stream value",
                        value=value.name,
                        error=str(error),
                    )
                return
        self._add(StreamItem(stream, read))

    def _halt(self) -> None:
        """Take no more items and drop every stream subscription."""
        with self._wake:
            self._running = False
            self._queue.clear()
            self._wake.notify_all()
            unsubscribes, self._unsubscribes = self._unsubscribes, []
            transports, self._transports = self._transports, []
        for unsubscribe in unsubscribes:
            unsubscribe()
        for transport in transports:
            transport.stop()

    def _cancel_all(self) -> None:
        """Send the cancel of every activity without waiting, as a fault does."""
        checked = self._checked
        if checked is None:
            return
        for target in checked.tree.cancel_rpcs:
            self.rpc.call_nowait(self._address(target), ((), {}))
