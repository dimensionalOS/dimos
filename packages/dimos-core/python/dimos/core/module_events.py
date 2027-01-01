# Copyright 2026-2027 Dimensional Inc.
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

"""The events each module publishes about itself, and a way to follow them.

A module publishes on ``<zenoh prefix>module_events/<its RPC address>`` with a Zenoh
advanced publisher. Zenoh keeps the last event of a module while its publisher is up, and
each event says all there is to know about the module, so a watcher that joins late still
learns of it. The events always travel on Zenoh, whatever transport the streams use.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import asdict, dataclass, replace
import queue
import threading
import time
import traceback
from typing import Any, Literal

import cbor2
import zenoh
import zenoh.ext
from zenoh.handlers import Callback

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.protocol.service.zenohservice import ZenohService, zenoh_key_prefix
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

ModuleEventName = Literal["module_started", "module_ready", "module_stopped", "module_crashed"]

EVENTS_KEY = "module_events/"
# What Zenoh puts between a publisher's key and its id in the key of its liveliness token.
_PUBLISHER_TOKEN = "/@adv/pub/"
# A module's last event and the end of its publisher arrive in no fixed order.
LAST_EVENT_GRACE_S = 2.0


@dataclass(frozen=True)
class SkillInfo:
    class_name: str
    func_name: str
    args_schema: str
    uses: tuple[str, ...] = ()
    lifecycle: str = "instant"


@dataclass(frozen=True)
class ModuleEvent:
    event: ModuleEventName
    # The name the module was deployed under.
    name: str
    # Where the module's RPCs are served.
    rpc_name: str
    # Nanoseconds since the epoch, by the clock of the module's host.
    timestamp: int
    rpcs: tuple[str, ...] = ()
    skills: tuple[SkillInfo, ...] = ()
    error: str = ""
    traceback: str = ""

    @property
    def gone(self) -> bool:
        """Whether the module no longer runs."""
        return self.event in ("module_stopped", "module_crashed")


def run_namespace(rpc_name: str) -> str:
    """The part of an RPC address that the modules of one coordinator share, or "" without one."""
    namespace, found, _ = rpc_name.partition("/modules/")
    return f"{namespace}/modules" if found else ""


class ModuleEventPublisher:
    """Publishes the events of one module.

    The Zenoh publisher is declared with the first event, so a module that is never
    started opens nothing.
    """

    def __init__(self, name: str, rpc_name: str, rpcs: Iterable[str]) -> None:
        self._name = name
        self._rpc_name = rpc_name
        self._rpcs = sorted(rpcs)
        self._lock = threading.Lock()
        self._service = ZenohService()
        self._publisher: zenoh.ext.AdvancedPublisher | None = None
        self._closed = False
        self._started = False
        self._ready_waits = False
        self._crashed = False
        self._skills: list[dict[str, Any]] = []

    def publish(
        self,
        event: ModuleEventName,
        *,
        error: BaseException | None = None,
        skills: Iterable[SkillInfo] = (),
    ) -> None:
        with self._lock:
            if self._closed:
                return
            if event == "module_ready" and not self._started:
                # A module that is ready while it starts says so once it has started.
                self._ready_waits = True
                return
            if event == "module_started":
                self._skills = [asdict(skill) for skill in skills]
            if self._publisher is None:
                self._publisher = self._declare()
            self._publisher.put(self._encode(event, error))
            self._crashed = event == "module_crashed"
            if event == "module_started":
                self._started = True
                if self._ready_waits:
                    self._publisher.put(self._encode("module_ready"))

    def _encode(self, event: ModuleEventName, error: BaseException | None = None) -> bytes:
        payload: dict[str, Any] = {
            "event": event,
            "name": self._name,
            "timestamp": time.time_ns(),
            "rpcs": self._rpcs,
            "skills": self._skills,
        }
        if error is not None:
            payload["error"] = f"{type(error).__name__}: {error}"
            payload["traceback"] = "".join(traceback.format_exception(error))
        return cbor2.dumps(payload)

    def _declare(self) -> zenoh.ext.AdvancedPublisher:
        self._service.start()
        return zenoh.ext.declare_advanced_publisher(
            self._service.session,
            f"{zenoh_key_prefix()}{EVENTS_KEY}{self._rpc_name}",
            encoding=zenoh.Encoding.APPLICATION_CBOR,
            congestion_control=zenoh.CongestionControl.BLOCK,
            # A module may say it is ready any number of times, and the last event is enough.
            cache=zenoh.ext.CacheConfig(max_samples=1),
            # Watchers see the publisher go, which is how they notice a dead process.
            publisher_detection=True,
            # Stamps each event with this publisher's id, which watchers match to its token.
            sample_miss_detection=zenoh.ext.MissDetectionConfig(
                heartbeat=None, sporadic_heartbeat=None
            ),
        )

    def close(self) -> None:
        """Publish ``module_stopped`` if the module started and did not crash, then stop publishing."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            publisher = self._publisher
        if publisher is None:
            return
        try:
            if not self._crashed:
                publisher.put(self._encode("module_stopped"))
            publisher.undeclare()
        except zenoh.ZError:
            # The session can be closed already when a process exits. Watchers then
            # report the module as crashed, and the rest of the stop goes on.
            logger.exception("Could not publish module_stopped", module=self._name)
        self._service.stop()


class ModuleEventWatcher:
    """Calls ``callback`` with the events of the modules whose RPC address is under ``namespace``.

    The events of the modules that already run come first. All calls are made on one
    thread, so the callback may block. A module whose publisher goes without a
    ``module_stopped`` or ``module_crashed``, because its process died or cannot be
    reached, is reported with a ``module_crashed`` made here. The end of a module is
    left out once another one has started at its RPC address, as after a restart.
    Nothing is delivered once ``stop`` has been called.
    """

    def __init__(self, callback: Callable[[ModuleEvent], None], namespace: str = "") -> None:
        self._callback = callback
        self._namespace = namespace
        self._events_key = f"{zenoh_key_prefix()}{EVENTS_KEY}"
        self._service = ZenohService()
        # Held while the subscribers are declared, so that a callback that stops the
        # watcher at its first event finds them.
        self._declaring = threading.Lock()
        self._samples: queue.Queue[zenoh.Sample | None] = queue.Queue()
        self._stopped = threading.Event()
        self._thread = threading.Thread(target=self._run, name="module-events", daemon=True)
        self._subscriber: zenoh.ext.AdvancedSubscriber[Any] | None = None
        self._tokens: zenoh.Subscriber[Any] | None = None

    def start(self) -> None:
        self._service.start()
        scope = f"{self._namespace}/" if self._namespace else ""
        self._thread.start()
        with self._declaring:
            # The handlers run on Zenoh's own thread and only queue, which keeps the
            # events and the tokens in the order they came.
            self._subscriber = zenoh.ext.declare_advanced_subscriber(
                self._service.session,
                f"{self._events_key}{scope}**",
                Callback(self._samples.put, indirect=False),
                history=zenoh.ext.HistoryConfig(detect_late_publishers=True, max_samples=1),
            )
            self._tokens = self._subscriber.detect_publishers(
                Callback(self._samples.put, indirect=False), history=True
            )

    def stop(self) -> None:
        # First, so that an event still queued is not delivered after this returns.
        self._stopped.set()
        with self._declaring:
            if self._tokens is not None:
                self._tokens.undeclare()
                self._tokens = None
            if self._subscriber is not None:
                self._subscriber.undeclare()
                self._subscriber = None
        self._samples.put(None)
        # A callback may stop its own watcher, and one that is blocked must not hold the stop.
        if self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        self._service.stop()

    def _run(self) -> None:
        # The last event of each publisher that is up, by publisher id.
        latest: dict[str, ModuleEvent] = {}
        # Publishers that went without a last word, and until when one may still come.
        deadlines: dict[str, float] = {}
        # The publisher of the module that runs at each RPC address.
        current: dict[str, str] = {}

        def end(publisher: str, event: ModuleEvent) -> None:
            # Left out when another module has started at the address since.
            if current.get(event.rpc_name, publisher) == publisher:
                current.pop(event.rpc_name, None)
                self._deliver(event)

        while True:
            wait_s = max(0.0, min(deadlines.values()) - time.monotonic()) if deadlines else None
            try:
                sample = self._samples.get(timeout=wait_s)
            except queue.Empty:
                sample = None
            if self._stopped.is_set():
                return
            if sample is None:
                now = time.monotonic()
                due = [publisher for publisher, deadline in deadlines.items() if deadline <= now]
                for publisher in due:
                    del deadlines[publisher]
                    last = latest.pop(publisher, None)
                    if last is not None:
                        end(publisher, _crashed(last))
                continue
            key, is_token, publisher = str(sample.key_expr).partition(_PUBLISHER_TOKEN)
            if is_token:
                publisher = "/".join(publisher.split("/")[:2])
                if sample.kind == zenoh.SampleKind.PUT:
                    deadlines.pop(publisher, None)
                elif publisher in latest and latest[publisher].gone:
                    del latest[publisher]
                else:
                    deadlines[publisher] = time.monotonic() + LAST_EVENT_GRACE_S
                continue
            event = _decode(key.removeprefix(self._events_key), sample)
            source = sample.source_info
            if event is None or source is None:
                continue
            publisher = f"{source.source_id.zid}/{source.source_id.eid}"
            if event.event == "module_ready" and publisher not in latest:
                # A watcher that joins late gets the last event only, which says the same.
                current[event.rpc_name] = publisher
                self._deliver(replace(event, event="module_started"))
            if event.gone and publisher in deadlines:
                del deadlines[publisher]
                latest.pop(publisher, None)
            else:
                latest[publisher] = event
            if event.gone:
                end(publisher, event)
            else:
                if event.event == "module_started":
                    current[event.rpc_name] = publisher
                self._deliver(event)

    def _deliver(self, event: ModuleEvent) -> None:
        if self._stopped.is_set():
            return
        try:
            self._callback(event)
        except Exception:
            logger.exception(
                "A module event handler raised", module_event=event.event, module=event.name
            )


def _decode(rpc_name: str, sample: zenoh.Sample) -> ModuleEvent | None:
    try:
        payload = cbor2.loads(sample.payload.to_bytes())
        return ModuleEvent(
            event=payload["event"],
            name=payload["name"],
            rpc_name=rpc_name,
            timestamp=payload["timestamp"],
            rpcs=tuple(payload.get("rpcs", ())),
            skills=tuple(
                SkillInfo(**{**skill, "uses": tuple(skill["uses"])})
                for skill in payload.get("skills", ())
            ),
            error=payload.get("error", ""),
            traceback=payload.get("traceback", ""),
        )
    except (cbor2.CBORDecodeError, KeyError, TypeError):
        logger.warning(
            "Ignoring a module event that cannot be read", module=rpc_name, exc_info=True
        )
        return None


def _crashed(last: ModuleEvent) -> ModuleEvent:
    return replace(
        last,
        event="module_crashed",
        timestamp=time.time_ns(),
        error="The module went away without stopping",
        traceback="",
    )
