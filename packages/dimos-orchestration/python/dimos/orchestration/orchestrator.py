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
from concurrent.futures import FIRST_COMPLETED, Future, wait
from dataclasses import dataclass, field, replace
from functools import partial
import json
from pathlib import Path
import threading
import time

from pydantic import FiniteFloat
from reactivex.disposable import Disposable

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.introspection.module.info import RpcInfo, StreamDescriptor
from dimos.core.module import Module, ModuleConfig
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
from dimos.protocol.rpc.spec import GuardedReply, RPCSpec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# A start may run for as long as its node is active, so its RPC gets no practical deadline.
_START_TIMEOUT_S = 365 * 24 * 3600.0


@dataclass
class _PendingStart:
    """A start whose reply can still arrive after the engine has halted."""

    cancel: str
    cancel_requested: bool = False
    resending: bool = False


@dataclass
class _Stop:
    """Only an external owner joins the RPC handlers during shutdown."""

    draining: Future[None] | None
    finished: Future[None] = field(default_factory=Future)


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
    cancel_deadline_s: FiniteFloat = DEFAULT_LIMITS.cancel_deadline_s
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
        self._definition: OrchestratorDefinition | None = None
        self._checked: CheckedDefinition | None = None
        self._rpcs: Mapping[str, RpcInfo] = {}
        # The RPCs and streams the file uses, as the state message describes them to a viewer.
        self._interface: dict[str, Plain] = {"rpcs": {}, "streams": {}}
        # Each deployed module's RPC address, by the name the file uses for it.
        self._addresses: dict[str, str] = {}
        self._queue: deque[QueueItem] = deque()
        self._wake = threading.Condition()
        # Guarded by _wake. Unlike the engine queue, this survives a fault or stop.
        self._starting: dict[int, _PendingStart] = {}
        self._unconfirmed_sends: dict[str, object] = {}
        self._stop: _Stop | None = None
        self._retrying = 0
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

    @rpc
    def start(self) -> None:
        super().start()
        self._definition = load_and_check(self.config.file)
        if self.orchestrator_state_request.transport is not None:
            self.register_disposable(
                Disposable(self.orchestrator_state_request.subscribe(self._on_state_request))
            )

    @rpc
    def on_system_modules(self, modules: list[RPCClient]) -> None:
        """Check the file against the running blueprint, then start the engine. Runs once."""
        definition = self._definition
        if definition is None or self._checked is not None:
            logger.info("Orchestrator ignores a change to the system's modules")
            return
        namespace = (self.config.instance_name or "").rpartition("/")[0]
        self._addresses = {module.instance_name: module.remote_name for module in modules}
        definition = resolve(definition, namespace, set(self._addresses), self.config.aliases)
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
        self._thread = threading.Thread(
            target=self._run, args=(checked,), name="orchestrator-engine", daemon=True
        )
        self._thread.start()

    @rpc
    def stop(self) -> None:
        """Stop activities and close the module.

        A stop handler joining an external shutdown raises RuntimeError if its
        own pool must drain before shutdown can finish. Other callers wait for
        the final result. Neither confirms execution of a remote cancel.
        """
        client = self.rpc
        handler = isinstance(client, RPCSpec) and client.in_handler_thread()
        with self._wake:
            previous = self._stop
            if previous is None or self._can_retry_stop(previous.finished):
                stop = self._stop = _Stop(draining=None if handler else Future())
            else:
                stop = previous
        if stop is previous:
            # A handler must return before the owner can finish draining its pool.
            # Local callers, including worker undeploy, need the final close result.
            outcomes = [stop.finished]
            if handler and stop.draining is not None:
                outcomes.append(stop.draining)
            timeout = max(0.0, self.config.cancel_deadline_s) + 2 * DEFAULT_THREAD_JOIN_TIMEOUT
            timeout = min(timeout, threading.TIMEOUT_MAX)
            if not wait(outcomes, timeout=timeout, return_when=FIRST_COMPLETED).done:
                raise TimeoutError("Orchestrator local cleanup is still in progress")
            if not stop.finished.done():
                # The owner needs this handler to exit before it can close the RPC client.
                raise RuntimeError("Orchestrator shutdown is still in progress")
            stop.finished.result()
            return

        try:
            self._stop_activities(cancel=previous is None)
            if stop.draining is not None:
                stop.draining.set_result(None)
                if isinstance(client, RPCSpec):
                    client.drain_handlers()
            self._finish_cancels()
            # Module marks itself closed before stopping RPC. Close it first so a failed
            # RPC shutdown can be retried before the worker forgets this instance.
            self._close_rpc()
            super().stop()
        except BaseException as error:
            stop.finished.set_exception(error)
            raise
        stop.finished.set_result(None)

    def _can_retry_stop(self, previous: Future[None]) -> bool:
        if not previous.done() or previous.exception() is None:
            return False
        # Module._close_module skips cleanup once it has marked itself closed.
        with self._module_closed_lock:
            return not self._module_closed

    def _stop_activities(self, *, cancel: bool) -> None:
        self._stop_receiving()
        if cancel:
            self._cancel_all()
        if self._thread is not None:
            self._thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
            if self._thread.is_alive():
                raise TimeoutError("Orchestrator engine is still running")
        with self._wake:
            if not self._wake.wait_for(lambda: not self._retrying, DEFAULT_THREAD_JOIN_TIMEOUT):
                raise TimeoutError("Orchestrator start retry is still in progress")
            timeout = min(self.config.cancel_deadline_s, threading.TIMEOUT_MAX)
            self._wake.wait_for(lambda: not self._starting, timeout)
            self._check_resends()
        # Keep outstanding starts available to late replies until stream cleanup succeeds.
        error = self._close_streams()
        if error is not None:
            raise error
        with self._wake:
            self._check_resends()

    def _finish_cancels(self) -> None:
        # A reply can still arrive while the handler pool is draining.
        with self._wake:
            self._check_resends()
            pending = sorted({start.cancel for start in self._starting.values()})
            self._starting.clear()
            unsent = sorted(self._unconfirmed_sends)
        # The worker removes the instance only when stop returns normally.
        if pending or unsent:
            logger.error(
                "Orchestrator cannot confirm remote cancellation",
                pending_starts=pending,
                unconfirmed_sends=unsent,
            )

    def _check_resends(self) -> None:
        """With _wake held, distinguish missing replies from sends still using the client."""
        if any(start.resending for start in self._starting.values()):
            raise TimeoutError("Orchestrator cancel resend is still in progress")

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
            now = time.monotonic()
            runtime, effects = engine.start(checked, now, limits)
            self._perform(effects)
            self._publish(checked, runtime, now, "startup", effects)
            while (item := self._next()) is not None:
                before, now = runtime, time.monotonic()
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
            self._publish(checked, stopped, time.monotonic(), "engine error", [], rule)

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

    def _send(self, call: Call) -> None:
        if call.node is None:
            self._cancel_nowait(call.rpc)
            return
        name = self._address(call.rpc)
        pending = None
        annotations = {param.name: param.annotation for param in self._rpcs[call.rpc].params}
        try:
            arguments = {
                key: from_plain(value, annotations.get(key, object))
                for key, value in call.args.items()
            }
            returned: Callable[[object], None] = partial(self._returned, call)
            if call.kind == "start":
                returned = GuardedReply(returned, partial(self._retry_start, call.id))
                with self._wake:
                    if not self._running:
                        return
                    if self._checked is not None:
                        tree = self._checked.tree
                        activity = tree.activity(tree.nodes[call.node])
                        if activity is not None and activity.cancel is not None:
                            pending = _PendingStart(activity.cancel)
                            self._starting[call.id] = pending
            self.rpc.call(name, ((), arguments), returned)
        except Exception as error:
            logger.error("Orchestrator could not send an RPC", rpc=call.rpc, error=str(error))
            self._returned(call, error)
            return

        # Shutdown may have cancelled after registration but before publication.
        # Repeat after dispatch, and keep the reply path for out-of-order delivery.
        if pending is not None:
            self._cancel_nowait(pending.cancel, published=call.id)

    def _retry_start(self, call_id: int, send: Callable[[], None]) -> None:
        """Reject new retries after stop. A retry already sending needs its own cancel."""
        with self._wake:
            pending = self._starting.get(call_id)
            if not self._running or (pending is not None and pending.cancel_requested):
                return
            self._retrying += 1
        try:
            send()
        finally:
            if pending is not None:
                self._cancel_nowait(pending.cancel, published=call_id)
            with self._wake:
                self._retrying -= 1
                self._wake.notify_all()

    def _returned(self, call: Call, value: object) -> None:
        with self._wake:
            pending = self._starting.get(call.id)
            if pending is not None:
                if pending.resending:
                    return
                if pending.cancel_requested:
                    pending.resending = True
                else:
                    del self._starting[call.id]
                    pending = None
        if pending is not None:
            # The emergency cancel may have run first. Repeat it after the handler has run,
            # before stop closes the RPC client. Never feed this result back to the engine.
            try:
                self._cancel_nowait(pending.cancel)
            finally:
                with self._wake:
                    self._starting.pop(call.id, None)
                    self._wake.notify_all()
            return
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

    def _stop_receiving(self) -> None:
        with self._wake:
            self._running = False
            self._queue.clear()
            self._wake.notify_all()

    def _halt(self) -> None:
        """On a fault, stop receiving and release streams on the engine thread."""
        self._stop_receiving()
        self._close_streams()

    def _close_streams(self) -> Exception | None:
        """Run on the engine thread or after it has exited. Keep failed work for retry."""
        cleanup = self._unsubscribes + [transport.stop for transport in self._transports]
        self._unsubscribes = []
        self._transports = []
        first_error = None
        for close in cleanup:
            try:
                close()
            except Exception as error:
                self._unsubscribes.append(close)
                first_error = first_error or error
                logger.exception("Orchestrator could not close a stream")
        return first_error

    def _cancel_nowait(self, target: str, *, published: int | None = None) -> None:
        """A fault or stop must reach even a start that blocks until cancelled."""
        with self._wake:
            if published is not None:
                # A reply can have already taken responsibility for the resend.
                pending = self._starting.get(published)
                if pending is None or not pending.cancel_requested or pending.resending:
                    return
            for start in self._starting.values():
                if start.cancel == target:
                    start.cancel_requested = True
            # A reply can trigger another send before this one returns. Only the latest
            # attempt for this target can clear its outstanding send.
            attempt = self._unconfirmed_sends[target] = object()
        try:
            self.rpc.call_nowait(self._address(target), ((), {}))
        except Exception:
            logger.exception("Orchestrator could not send a cancel", rpc=target)
        else:
            with self._wake:
                if self._unconfirmed_sends.get(target) is attempt:
                    del self._unconfirmed_sends[target]

    def _cancel_all(self) -> None:
        """Send the cancel of every activity without waiting, as a fault does."""
        checked = self._checked
        if checked is None:
            return
        for target in checked.tree.cancel_rpcs:
            self._cancel_nowait(target)
