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


def _state(checked: CheckedDefinition, runtime: Runtime, now: float) -> dict[str, Plain]:
    """The active nodes, the values that change, the RPCs still out and the timers."""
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
            "due_in_s": timer.due - now,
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
        self._transports: list[Transport[object]] = []
        self._unsubscribes: list[Callable[[], None]] = []
        self._unreadable: set[str] = set()
        self._published = 0
        # The last state published, for orchestrator_state_request. Guarded by _publishing.
        self._latest: tuple[CheckedDefinition, Runtime] | None = None
        self._publishing = threading.Lock()
        self._descriptors: dict[str, StreamDescriptor] = {}
        # Bumped by every engine start, so a reply or message from an earlier run is dropped.
        self._generation = 0
        # The current run's starts still out, by call id, so a stop can drop their retries.
        self._pending: dict[int, Callable[[], object] | None] = {}
        # The engine's runtime after its last step, read once the engine thread has ended.
        self._runtime = Runtime({})
        # Serializes starting and stopping the engine; guards _shut_down.
        self._control = threading.Lock()
        self._shut_down = False
        # True while a stop waits for a stuck engine to finish its send, to cancel once more after it.
        self._cleanup_pending = False
        # Cancels still being sent, guarded by _wake; a restart waits for them so none hits its first goal.
        self._senders: list[threading.Thread] = []
        # The starts a stop left running because they have no cancel RPC, replayed with every state.
        self._untracked: list[str] = []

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
        with self._control:
            if self._shut_down:
                return
            self._addresses = {module.instance_name: module.remote_name for module in modules}
            deployed, descriptors = self._describe(definition, modules)
            checked = bind(definition, deployed)
            if checked.problems:
                raise LoadError(self.config.file, checked.problems)

            self._rpcs = deployed.rpcs
            targets = {
                target
                for activity in definition.activities
                for target in (activity.start, activity.cancel)
                if target
            }
            self._interface = {
                "rpcs": {
                    name: {"signature": info.signature, "doc": info.documentation}
                    for name, info in deployed.rpcs.items()
                    if name in targets
                },
                "streams": {
                    name: getattr(
                        deployed.streams[name], "msg_name", deployed.streams[name].__name__
                    )
                    for name in streams(definition)
                    if name in deployed.streams
                },
            }
            for activity in definition.activities:
                self.rpc.rpc_timeouts[self._address(activity.start)] = _START_TIMEOUT_S
            self._descriptors = descriptors
        # A module the file does not name may listen to what the first activity sets
        # off, so the engine waits for every module of the deployment.
        self.when_modules_started(partial(self._launch, checked))

    def _launch(self, checked: CheckedDefinition) -> None:
        # Held through the first start, so start_orchestration can't race it.
        with self._control:
            if self._shut_down:
                return
            self._checked = checked
            self._start_engine(checked)

    @rpc
    def start_orchestration(self) -> str:
        """Run the orchestrator file again from its start. Does nothing while it is already running."""
        with self._control:
            checked = self._checked
            if self._shut_down:
                return "The orchestrator is shutting down."
            if checked is None:
                return "The orchestrator has not started its file yet."
            if self._still_stopping():
                return "The orchestration is still stopping: an RPC send has not finished."
            if self._thread is not None and self._thread.is_alive():
                return "The orchestration is already running."
            self._start_engine(checked)
            return "Started the orchestration."

    @rpc
    def stop_orchestration(self) -> str:
        """Stop the orchestration and cancel the activities it started. The module keeps running."""
        with self._control:
            checked = self._checked
            if self._cleanup_pending:
                # the first stop's cleanup owns this run until the stuck engine ends
                return "The orchestration is still stopping: an RPC send has not finished."
            if checked is None or self._thread is None or not self._thread.is_alive():
                return "The orchestration is not running."
            ended, untracked = self._stop_and_cancel(checked)
            # nothing is owned any more, so a later stop or unload cancels nothing
            self._runtime = replace(self._runtime, active=frozenset(), calls=(), timers=())
            names = sorted({call.rpc for call in untracked})
            self._untracked = names
            # Published under _control, so a restart's first state can't come before it.
            self._publish(checked, self._runtime, time.monotonic(), "stop request", [])
        result = "Stopped the orchestration"
        if names:
            result += f", but {', '.join(names)} has no cancel and keeps running"
        if not ended:
            result += ". Its engine is still finishing an RPC send; it will be cancelled again then"
        return result + "."

    @rpc
    def stop(self) -> None:
        with self._modules_changed:
            self._stopping = True
            self._modules_changed.notify_all()
        with self._control:
            self._shut_down = True
            if self._checked is not None:
                self._stop_and_cancel(self._checked)
        super().stop()

    def _stop_and_cancel(self, checked: CheckedDefinition) -> tuple[bool, tuple[Call, ...]]:
        """Stop the engine, cancel what it owns, and return whether it ended plus the untracked starts."""
        # a stuck engine may deliver a start after these cancels, so they are resent once it ends
        ended = self._stop_engine()
        runtime = self._runtime
        untracked = self._cancel_owned(checked, runtime)
        if not ended and self._thread is not None:
            self._cleanup_pending = True
            threading.Thread(
                target=self._cancel_after,
                args=(self._thread, checked, runtime),
                name="orchestrator-cleanup",
                daemon=True,
            ).start()
        return ended, untracked

    def _still_stopping(self) -> bool:
        """True while a stuck engine's cleanup or any cancel send has not finished."""
        with self._wake:
            self._senders = [sender for sender in self._senders if sender.is_alive()]
            sending = bool(self._senders)
        return self._cleanup_pending or sending

    def _cancel_after(
        self, engine_thread: threading.Thread, checked: CheckedDefinition, runtime: Runtime
    ) -> None:
        engine_thread.join()
        with self._control:
            self._cancel_owned(checked, runtime)
            self._cleanup_pending = False

    def _start_engine(self, checked: CheckedDefinition) -> None:
        with self._wake:
            self._running = True
            self._generation += 1
            generation = self._generation
            self._timers = []
            self._runtime = Runtime({})
            self._untracked = []
        try:
            for stream, values in streams(checked.definition).items():
                transport = self._descriptors[stream].transport.build()
                self._transports.append(transport)
                received = partial(self._on_message, generation, stream, values)
                self._unsubscribes.append(transport.subscribe(received))
        except Exception:
            # Drop what was subscribed, so a retry starts clean.
            self._halt()
            raise
        self._thread = threading.Thread(
            target=self._run, args=(checked, generation), name="orchestrator-engine", daemon=True
        )
        self._thread.start()

    def _stop_engine(self) -> bool:
        """Halt the engine and wait for its thread. False when the thread did not end."""
        self._halt()
        with self._wake:
            # a new generation, so an engine still finishing a send publishes nothing after the stop
            self._generation += 1
        # The engine thread ends first, so no start it is sending follows the cancels.
        if self._thread is not None:
            self._thread.join(timeout=self.config.cancel_deadline_s)
            return not self._thread.is_alive()
        return True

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

    def _run(self, checked: CheckedDefinition, generation: int) -> None:
        limits = Limits(self.config.cancel_deadline_s, self.config.transition_cap)
        runtime = Runtime({})
        try:
            now = time.monotonic()
            runtime, effects = engine.start(checked, now, limits)
            self._runtime = runtime
            self._perform(effects, generation)
            if generation == self._generation:
                self._publish(checked, runtime, now, "startup", effects)
            while (item := self._next()) is not None:
                before, now = runtime, time.monotonic()
                runtime, effects = engine.step(checked, runtime, item, now, limits)
                self._runtime = runtime
                self._perform(effects, generation)
                # A step that only wrote stream values is not published.
                changed = runtime.calls != before.calls or runtime.timers != before.timers
                if (effects or changed) and generation == self._generation:
                    self._publish(checked, runtime, now, _handled(item), effects)
        except Exception as error:
            logger.exception("Orchestrator engine stopped on an error")
            with self._wake:
                retired = generation != self._generation
            if retired:
                # a stop already took this run over and does its cleanup
                return
            self._halt()
            self._cancel_owned(checked, runtime)
            self._runtime = replace(runtime, active=frozenset(), calls=(), timers=())
            rule = f"an engine error: {type(error).__name__}: {error}"
            self._publish(checked, self._runtime, time.monotonic(), "engine error", [], rule)

    def _publish(
        self,
        checked: CheckedDefinition,
        runtime: Runtime,
        now: float,
        handled: str,
        effects: list[Effect],
        error: str | None = None,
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
            self._latest = (checked, runtime)
            message: dict[str, Plain] = {
                "seq": self._published,
                "handled": handled,
                "transitions": transitions,
                "fault": faults[0] if faults else None,
                **_state(checked, runtime, now),
                "definition": checked.definition.model_dump(mode="json", by_alias=True),
                "untracked": list(self._untracked),
                **self._interface,
            }
            # Under the lock, so the messages go out in seq order.
            self.orchestrator_state.publish(String(json.dumps(message)))

    def _on_state_request(self, message: Bool) -> None:
        """Publish the state again, for a viewer that joined between steps."""
        with self._publishing:
            latest = self._latest
        if message.data and latest is not None:
            self._publish(*latest, time.monotonic(), "state request", [])

    def _next(self) -> QueueItem | None:
        """The next queue item, after adding the timers that are due. None once stopped."""
        with self._wake:
            while self._running:
                now = time.monotonic()
                for timer in sorted(self._timers, key=lambda timer: timer.due):
                    if timer.due <= now:
                        self._timers.remove(timer)
                        engine.enqueue(self._queue, TimerItem(timer))
                if self._queue:
                    return self._queue.popleft()
                due = min((timer.due for timer in self._timers), default=None)
                self._wake.wait(None if due is None else min(due - now, threading.TIMEOUT_MAX))
            return None

    def _add(self, item: QueueItem, generation: int) -> None:
        with self._wake:
            # Call ids restart with each run, so an item from an earlier run could match a newer call.
            if self._running and generation == self._generation:
                engine.enqueue(self._queue, item)
                self._wake.notify()

    def _perform(self, effects: list[Effect], generation: int) -> None:
        for effect in effects:
            match effect:
                case SendStart(call) | SendCancel(call):
                    self._send(call, generation)
                case SetTimer(timer):
                    self._timers.append(timer)
                case ClearTimer(timer):
                    if timer in self._timers:
                        self._timers.remove(timer)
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

    def _send(self, call: Call, generation: int) -> None:
        with self._wake:
            if call.kind == "start" and not (self._running and generation == self._generation):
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
                return
            if call.kind == "start":
                with self._wake:
                    # a placeholder, so a reply that comes before call() returns can clear it
                    self._pending[call.id] = None
            returned = partial(self._returned, call, generation)
            unsubscribe = self.rpc.call(name, ((), arguments), returned)
        except Exception as error:
            with self._wake:
                if call.id in self._pending and self._pending[call.id] is None:
                    del self._pending[call.id]
            logger.error("Orchestrator could not send an RPC", rpc=call.rpc, error=str(error))
            self._add(ReturnItem(call, raised=True), generation)
            return
        if call.kind == "start":
            with self._wake:
                current = self._running and generation == self._generation
                # not pending any more when it already replied
                if current and call.id in self._pending:
                    self._pending[call.id] = unsubscribe
            if not current:
                # Stopped while it was being sent, so it must not keep retrying.
                unsubscribe()

    def _returned(self, call: Call, generation: int, value: object) -> None:
        with self._wake:
            if generation == self._generation:
                self._pending.pop(call.id, None)
        checked = self._checked
        wanted = (
            checked is not None
            and call.kind == "start"
            and call.node is not None
            and checked.tree.nodes[call.node].result is not None
        )
        if isinstance(value, BaseException):
            logger.warning("Orchestrator RPC raised", rpc=call.rpc, error=str(value))
            self._add(ReturnItem(call, raised=True), generation)
        elif not wanted:
            self._add(ReturnItem(call), generation)
        else:
            try:
                self._add(ReturnItem(call, to_plain(value)), generation)
            except TypeError as error:
                logger.error("Orchestrator cannot keep a result", rpc=call.rpc, error=str(error))
                self._add(ReturnItem(call, raised=True), generation)

    def _on_message(
        self, generation: int, stream: str, values: tuple[StreamValue, ...], message: object
    ) -> None:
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
        self._add(StreamItem(stream, read), generation)

    def _halt(self) -> None:
        """Take no more items, drop every stream subscription and stop retrying starts still out."""
        with self._wake:
            self._running = False
            self._queue.clear()
            self._wake.notify_all()
            unsubscribes, self._unsubscribes = self._unsubscribes, []
            transports, self._transports = self._transports, []
            pending, self._pending = list(self._pending.values()), {}
        for unsubscribe in unsubscribes:
            unsubscribe()
        for transport in transports:
            transport.stop()
        for drop in pending:
            if drop is not None:
                drop()

    def _cancel_owned(self, checked: CheckedDefinition, runtime: Runtime) -> tuple[Call, ...]:
        """Cancel this run's activities, each answered before a restart; returns starts with no cancel."""
        tree = checked.tree
        # an activity stays under way while its node is active, even after its start returned
        activities = [tree.activity(tree.nodes[name]) for name in runtime.active]
        cancels = dict.fromkeys(
            activity.cancel for activity in activities if activity is not None and activity.cancel
        )
        # a start still out with no cancel RPC is work that keeps running
        uncancellable = tuple(
            call
            for call in runtime.calls
            if call.kind == "start"
            and call.node is not None
            and (activity := tree.activity(tree.nodes[call.node])) is not None
            and activity.cancel is None
        )
        deadline = time.monotonic() + self.config.cancel_deadline_s

        def cancel(target: str) -> None:
            try:
                self.rpc.call_sync(
                    self._address(target), ((), {}), rpc_timeout=self.config.cancel_deadline_s
                )
            except Exception as error:
                logger.error("Orchestrator cancel was not answered", rpc=target, error=str(error))

        # each on its own thread, so a send blocked by congestion holds no stop past the deadline
        senders = [
            threading.Thread(target=cancel, args=(target,), name="orchestrator-cancel", daemon=True)
            for target in cancels
        ]
        for sender in senders:
            sender.start()
        with self._wake:
            self._senders.extend(senders)
        for sender in senders:
            sender.join(max(0.0, deadline - time.monotonic()))
            if sender.is_alive():
                logger.warning("Orchestrator cancel still sending at its deadline")
        return uncancellable
