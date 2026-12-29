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

"""``--record``: subscribe to every stream transport in the blueprint and write one store.

Runs in the ``dimos run`` process. Each stream is tapped on its own transport (LCM,
Zenoh, ...), so whatever carries it is what gets recorded. One ``memory.db`` per
run at ``recordings/<run-id>/``, streams named by their blueprint stream name.
Poses are not resolved here; ``tf`` is recorded like any other stream and
``dimos map pose-fill`` writes a copy with attached poses.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable, Iterator
from contextlib import ExitStack, closing, contextmanager
import fnmatch
import os
from pathlib import Path
import queue
import re
import threading
import time
from typing import TYPE_CHECKING, Any

from dimos.constants import RECORDINGS_DIR
from dimos.core.clock import Clock
from dimos.core.global_config import global_config
from dimos.core.transport_factory import make_transport
from dimos.memory.codecs.base import codec_for
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.timestamps import observation_time
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.module_coordinator import ModuleCoordinator
    from dimos.core.stream import Transport
    from dimos.memory.stream import Stream

logger = setup_logger()


def recording_dir() -> Path:
    """``recordings/<run-id>`` for this ``dimos run``; a timestamp when run outside it."""
    run_id = os.environ.get("DIMOS_RUN_ID") or time.strftime("%Y%m%d-%H%M%S")
    return RECORDINGS_DIR / run_id


def _globs(topics: str) -> list[str]:
    return [g.strip().strip("/") for g in topics.split(",")]


def matching(topics: str, names: Iterable[str]) -> set[str]:
    """Stream *names* selected by the comma-separated ``--record-topics`` globs."""
    globs = _globs(topics)
    return {n for n in names if any(fnmatch.fnmatch(n, g) for g in globs)}


def check_topics(topics: str, names: Iterable[str]) -> None:
    """Raise ``ValueError`` when *topics* selects none of *names*."""
    names = sorted(names)
    if not matching(topics, names):
        raise ValueError(f"--record-topics {topics!r} matched none of: {', '.join(names)}")


class TransportRecorder:
    """Appends every message seen on a tapped transport to ``store``, one stream per name.

    Transport callbacks only enqueue; one writer thread does the encoding and SQLite
    work, so a slow append never stalls a transport's handler thread. When the queue
    is full the message is dropped and counted.

    A stream is opened on its first message, so its codec can depend on what the
    stream carries: depth images are stored losslessly, colour images as JPEG.
    """

    def __init__(
        self,
        store: SqliteStore,
        topics: str = "*",
        queue_size: int = 1000,
        *,
        clock: Clock | None = None,
    ) -> None:
        self.store = store
        self._clock = clock or Clock(global_config.use_sim_time)
        self._topics = topics
        self._queue: queue.Queue[tuple[str, type, Any, float] | None] = queue.Queue(queue_size)
        self._streams: dict[str, Stream[Any]] = {}
        self.dropped = 0
        self._writer = threading.Thread(target=self._drain, name="record-writer", daemon=True)
        self._writer.start()

    def _drain(self) -> None:
        used: set[str] = set()
        while (item := self._queue.get()) is not None:
            name, stream_type, msg, ts = item
            try:
                stream = self._streams.get(name)
                if stream is None:
                    codec = codec_for(stream_type, sample=msg)
                    # SQL identifiers cannot contain a namespace separator. Retain the
                    # wire name in the registry, even when two names have the same slug.
                    identifier = re.sub(r"[^a-zA-Z0-9_]", "_", name.strip("/"))
                    if not identifier or not identifier[0].isalpha():
                        identifier = "stream_" + identifier
                    while identifier.casefold() in used:
                        identifier += "_"
                    stream = self.store.stream(
                        identifier, stream_type, codec=codec, recorded_topic=name
                    )
                    used.add(identifier.casefold())
                    self._streams[name] = stream
                stream.append(msg, ts=ts)
            except Exception:
                logger.exception("--record: failed to append to %s", name)

    def close(self) -> None:
        """Flush queued messages and stop the writer."""
        self._queue.put(None)
        self._writer.join()
        if self.dropped:
            logger.warning("--record: dropped %d messages (writer queue full)", self.dropped)

    def tap(
        self, name: str, stream_type: type, transport: Transport[Any]
    ) -> Callable[[], None] | None:
        """Subscribe *transport* and record into stream *name*; returns the unsubscribe."""
        if not matching(self._topics, [name]):
            return None
        if not hasattr(stream_type, "lcm_encode"):
            logger.info("--record: %s (%s) is not a dimos message type, skipped", name, stream_type)
            return None

        def on_msg(msg: Any) -> None:
            try:
                ts = observation_time(msg, self._clock)
            except Exception:
                logger.exception("--record: skipping invalid timestamp on %s", name)
                return
            try:
                self._queue.put_nowait((name, stream_type, msg, ts))
            except queue.Full:
                self.dropped += 1
                if self.dropped % 1000 == 1:
                    logger.warning("--record: writer queue full, %d dropped so far", self.dropped)

        logger.info("Recording %s (%s) via %s", name, stream_type.__name__, transport)
        return transport.subscribe(on_msg)


@contextmanager
def recording(coordinator: ModuleCoordinator) -> Iterator[None]:
    """Record streams with the Python engine while ``--record`` selects it.

    It follows runtime additions to the coordinator. The Rust engine is a process
    ``dimos run`` starts beside the run, so there is nothing to do for it here.
    """
    if global_config.record != "sqlite" or global_config.replay:
        yield
        return
    transports = coordinator.transports
    names = {n for n, _ in transports}
    if global_config.use_sim_time:
        names.add(global_config.clock_topic)
    check_topics(global_config.record_topics, names)

    path = recording_dir() / "memory.db"
    with ExitStack() as stack:
        store = stack.enter_context(SqliteStore(path=str(path)))
        clock = stack.enter_context(closing(Clock(global_config.use_sim_time)))
        if clock.simulated:
            # The clock is private to the graph and may be outside the topic filter.
            ticks = make_transport(global_config.clock_topic, SampleHeader, g=global_config)
            stack.callback(ticks.stop)
            stack.callback(ticks.subscribe(clock.advance))
        recorder = stack.enter_context(
            closing(TransportRecorder(store, global_config.record_topics, clock=clock))
        )

        def tap_transport(name: str, payload_type: type, transport: Transport[Any]) -> None:
            if (unsubscribe := recorder.tap(name, payload_type, transport)) is not None:
                stack.callback(unsubscribe)

        # Include the private clock in an all-topics recording for replay.
        if clock.simulated and (global_config.clock_topic, SampleHeader) not in transports:
            tap_transport(global_config.clock_topic, SampleHeader, ticks)
        with coordinator.observe_transports(tap_transport):
            logger.info("Recording to %s", path)
            yield
