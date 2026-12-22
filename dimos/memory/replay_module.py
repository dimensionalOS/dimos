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

"""Replay a recording as a module: one ``Out`` port per recorded stream.

The port set depends on the recording. :func:`replay_module` builds a class with the
ports as annotations so ``autoconnect`` can wire them; the instance also creates any
missing ``Out`` from its ``dataset`` config, so a worker that imported a port-less
class still ends up with the same ports.
"""

from __future__ import annotations

from collections import deque
from contextlib import ExitStack
from copy import deepcopy
from dataclasses import dataclass
from decimal import Decimal
from functools import partial
import heapq
from itertools import chain, groupby, islice
import json
from math import ceil, inf
from pathlib import Path
import sys
from tempfile import SpooledTemporaryFile
from threading import Condition, Event, Lock, Thread, current_thread
import time
from typing import TYPE_CHECKING, Any

from pydantic import Field
from reactivex import interval

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import Out
from dimos.memory.backend import closing_rows
from dimos.memory.cli.dataset import open_dataset, open_store, resolve_dataset, stream_payload_types
from dimos.memory.store.base import Store
from dimos.memory.store.mcap import McapStore
from dimos.memory.tap import check_topics, matching
from dimos.memory.utils.time_window import RecordingWindow
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.utils.generic import classproperty
from dimos.utils.logging_config import setup_logger
from dimos.utils.timeseries.base import LOOP_GAP

if TYPE_CHECKING:
    from collections.abc import Callable, Generator, Iterator

    from dimos.memory.stream import Stream
    from dimos.memory.type.observation import Observation

logger = setup_logger()


class ReplayModuleConfig(ModuleConfig):
    # A recording path, a data reference or name, or a directory: its newest recording.
    dataset: str = ""
    topics: str = "*"
    speed: float = 1.0
    loop: bool = False
    # Shut the run down once every replayed stream has ended.
    exit_on_end: bool = False
    # With ``loop``, recording seconds between the last frame of a pass and the first of the next.
    # A zero-duration pass with no explicit gap waits 50 ms of wall time.
    loop_gap: float = Field(default=0.0, ge=0.0)
    seek: float | None = None
    duration: float | None = None
    # Decoded frames read ahead of the publisher; start() returns once this many are ready.
    buffer_size: int = Field(default=128, gt=0)
    # Seconds the publisher may fall behind schedule before it warns.
    lag_warning: float = 0.5


def dataset_path(name: str, *, explicit: bool = True) -> str:
    """``--replay-db`` as a file path: a path, or a dataset reference or name resolved like
    ``--replay`` does (cwd, then ``get_data``).

    A reference or name is only resolved when the user passed it (*explicit*), so importing
    the blueprint with the config default (registry, tests) never opens a database or
    downloads one.
    """
    if not explicit and not Path(name).is_file():
        return ""
    try:
        return str(resolve_dataset(name))
    except (OSError, ValueError):
        return ""


def _wire_type(t: type) -> type:
    """The class that owns *t*'s ``msg_name``: the type a port must declare so a consumer
    of the base message shares its topic (unitree ``Odometry`` -> ``PoseStamped``)."""
    for cls in t.__mro__:
        if "msg_name" in vars(cls):
            return cls
    return t


def stream_types_of(dataset: str) -> dict[str, type]:
    """Stream name -> port type for every stream in *dataset*."""
    store = open_dataset(dataset)
    store.start()
    try:
        return {n: _wire_type(t) for n, t in stream_payload_types(store).items()}
    finally:
        store.stop()


class ReplayModule(Module):
    """Publishes each ``Out`` port from the recorded stream of the same name, in recorded order.

    Subclass it and declare the ports to replay; a class that declares none gets one
    per stream in its ``dataset``. ``start()`` fills the playback buffer, the clock
    starts in ``on_system_modules_ready`` once every subscriber is listening, and
    ``stop()`` stops reading before the recording closes.
    """

    config: ReplayModuleConfig
    stream_types: dict[str, type] = {}  # set by replay_module()
    topics: str = "*"  # set by replay_module(); carried to workers via the blueprint kwargs
    _store: Store | None = None
    _static: list[tuple[Out[Any], Any]] = []
    _anchor: float | None = None
    _end: float = inf
    _ticks_per_second = 1

    @classproperty
    def blueprint(cls) -> Any:  # noqa: N805
        from dimos.core.coordination.blueprints import Blueprint

        return partial(Blueprint.create, cls, topics=cls.topics)  # type: ignore[arg-type]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._rows: dict[str, Stream[Any]] = {}
        self._calibration: set[str] = set()
        self._repeat_images: set[str] = set()
        self._repeat_ready: dict[str, Any] = {}
        self._repeat_delivered: set[str] = set()
        self._tick_lock = Condition()
        self._calibration_owner: dict[str, str | None] = {}  # None during an in-flight repeat
        self._active_ticks = 0
        self._ticks_closed = False
        self._failed_at = inf
        self._stopped = Event()
        # RPCs run on their own threads, so start() and on_system_modules_ready() take turns.
        self._start_lock = Lock()
        self._buffer = _Buffer(self.config.buffer_size, self._stopped)
        self._reader: Thread | None = None
        self._read_done = Event()
        self._publisher: Thread | None = None
        self._error: Exception | None = None
        self.replay_done = Event()  # set once the last frame is published, or the replay failed
        if self.config.dataset and not self.outputs:
            try:
                self._add_ports()
            except Exception:
                self.stop()  # Module.__init__ already spun up its threads
                raise

    def _add_ports(self) -> None:
        types = stream_types_of(self.config.dataset)
        for name in _port_names(self.config.topics, types):
            setattr(self, name, Out(types[name], name, self))

    @rpc
    def start(self) -> None:
        with self._start_lock:
            if self._store is None:  # a second start() does nothing
                self._start()

    def _start(self) -> None:
        """Open the recording and fill the playback buffer; runs once, under the start lock."""
        super().start()
        if not self.config.dataset:
            raise ValueError("no recording: pass --replay-db <memory.db>")
        path = recording_path(self.config.dataset)
        store: Store = open_store(path)
        store.start()
        self._store = store
        available = set(store.list_streams())
        sources = {
            port_name: source
            for port_name in self.outputs
            if (source := self._stream_name(port_name, available)) is not None
        }
        missing = sorted(
            port_name for port_name, source in sources.items() if source not in available
        )
        if missing:
            logger.warning("Recording has no stream for these ports", path=str(path), ports=missing)
        full: dict[str, Stream[Any]] = {
            port_name: store.stream(source)
            for port_name, source in sources.items()
            if source in available
        }
        self._calibration = {
            port_name
            for port_name, stream in full.items()
            if issubclass(stream.data_type or object, CameraInfo)
        }
        # Pay the first reads and decodes here, before the clock starts.
        self._reader = Thread(
            target=self._read,
            args=(store, full),
            name="replay-reader",
            daemon=True,
        )
        self._reader.start()
        self._buffer.wait_full(self._read_done)

    def _stream_name(self, port: str, available: set[str]) -> str | None:
        """The recorded stream that feeds *port* (the one of the same name), or None to not replay it."""
        return port

    @rpc
    def on_system_modules_ready(self, _modules: list[RPCClient]) -> None:
        # Every module has started, so every subscriber is listening for the first frame.
        with self._start_lock:
            if self._reader is None or self._publisher is not None or self._stopped.is_set():
                return  # not started, already playing, or stopped
            self._play()

    def _play(self) -> None:
        for port, msg in self._static:
            self._repeat(port, msg)
        self._static = []
        for port_name in sorted(self._repeat_images):
            self._repeat(self.outputs[port_name], _PENDING)
        self._publisher = Thread(
            target=self._publish, args=(time.monotonic(),), name="replay-publisher", daemon=True
        )
        self._publisher.start()

    @rpc
    def stop(self) -> None:
        # Stop reading and publishing before the recording closes.
        self._stopped.set()
        with self._tick_lock:
            self._tick_lock.notify_all()
        self._buffer.wake()
        for thread in (self._reader, self._publisher):
            if thread is not None and thread is not current_thread():
                thread.join()
        super().stop()
        with self._tick_lock:
            self._repeat_ready.clear()
            self._repeat_delivered.clear()
        self._static = []
        self._buffer.clear()
        if self._store is not None:
            self._store.stop()
            self._store = None

    def _repeat(self, port: Out[Any], msg: Any) -> None:
        self.register_disposable(interval(1.0).subscribe(partial(self._republish, port, msg)))

    def _republish(self, port: Out[Any], msg: Any, _tick: int) -> None:
        frame = msg.frame_id if isinstance(msg, CameraInfo) else None
        with self._tick_lock:
            if self._stopped.is_set() or self._ticks_closed or time.monotonic() >= self._failed_at:
                return
            if frame is not None:
                if self._calibration_owner.get(frame) != port.name:
                    return
                self._calibration_owner[frame] = None
            if msg is _PENDING:
                msg = self._repeat_ready.get(port.name, _PENDING)
                if msg is _PENDING:
                    return
                self._repeat_delivered.add(port.name)
            self._active_ticks += 1
        try:
            if isinstance(msg, CameraInfo):
                msg = deepcopy(msg)
            port.publish(msg)
        finally:
            with self._tick_lock:
                if frame is not None:
                    self._calibration_owner[frame] = port.name
                    self._tick_lock.notify_all()
                self._active_ticks -= 1
                if self._ticks_closed:
                    self._finish()

    def _finish(self) -> None:
        """Under the tick lock, let the last delivery finish the replay.

        Never wait for a subscriber here. It may call stop() and join the publisher.
        """
        self._ticks_closed = True
        if self._active_ticks or self._stopped.is_set():
            return
        if self._error is None:
            logger.info("Replay finished", source=self.config.dataset)
            self._ticks_closed = self.config.exit_on_end
        self.replay_done.set()
        if self._error is None and self.config.exit_on_end:
            # Keep the RPC round trip off the publisher thread.
            Thread(target=self._request_shutdown, daemon=True).start()

    def _read(self, store: Store, full: dict[str, Stream[Any]]) -> None:
        try:
            with ExitStack() as resources:
                if isinstance(store, McapStore):
                    self._ticks_per_second = 1_000_000_000
                    names = (
                        set(store.list_streams())
                        if self.config.seek or self.config.duration is not None
                        else {stream.name for stream in full.values() if stream.name is not None}
                    )
                    resources.enter_context(store._replay_index(names, self._stopped.is_set))
                if not self._stopped.is_set():
                    self._read_window(store, full, resources)
        except Exception as error:
            if not self._stopped.is_set():
                self._buffer.put((0.0, "", _ReadError(error)))
        finally:
            self._read_done.set()
            self._buffer.wake()

    def _read_window(
        self, store: Store, full: dict[str, Stream[Any]], resources: ExitStack
    ) -> None:
        seek, duration = self.config.seek or 0.0, self.config.duration
        if isinstance(store, McapStore):
            # Keep the integer clock until subtracting the pass anchor. Both
            # edges round up because the end of the window is exclusive.
            start_tick = Decimal(str(seek)) * self._ticks_per_second
            seek = ceil(start_tick)
            if duration is not None:
                duration = ceil(start_tick + Decimal(str(duration)) * self._ticks_per_second) - seek
        window = RecordingWindow.from_store(store, seek, duration)
        rows: dict[str, Stream[Any]] = {
            port_name: window.apply(stream).order_by("ts") for port_name, stream in full.items()
        }
        bounds: dict[str, tuple[float, float]] = {}
        static: set[str] = set()
        for port_name, stream in rows.items():
            if not hasattr(stream, "_iter_metadata"):
                if stream.count():
                    bounds[port_name] = stream.first().ts, stream.last().ts
                continue
            first_obs = _first_metadata(stream)
            if first_obs is None:
                continue
            last_obs = _first_metadata(stream.order_by("ts", desc=True))
            assert last_obs is not None
            first_ts, last_ts = first_obs.ts, last_obs.ts
            bounds[port_name] = (first_ts, last_ts)
            if first_ts == last_ts and _has_multiple_metadata(stream):
                static.add(port_name)
        # Repeated images need the model valid at their timestamp, but like
        # other single-stamp repeats they must not extend the playback clock.
        timed = [span for port_name, span in bounds.items() if port_name not in static]
        image_ports = {
            port_name
            for port_name, stream in full.items()
            if (self._calibration or self.config.exit_on_end)
            and issubclass(stream.data_type or object, Image)
        }
        self._repeat_images = static & image_ports
        frames = timed + [bounds[name] for name in self._repeat_images]
        start = min((first for first, _ in frames), default=inf)
        frame_end = max((last for _, last in frames), default=inf)
        tied = static & self._calibration
        static -= tied
        candidates = {
            name
            for name in tied
            if window.end == inf or _first_metadata(full[name].time_range(window.end, inf)) is None
        }
        once: set[str] = self._calibration - bounds.keys()
        self._static = []
        self._rows = rows
        models = _Calibration(resources, self._stopped, candidates)
        # One ordered selection per calibration port. Leave its cursor at the
        # first in-window row after reducing the prefix to one model per camera.
        calibration = []
        for name in sorted(self._calibration):
            stream = self._rows[name]
            # A calibration tie can be the only in-window data and still need a prior.
            if self.config.seek and (frames or tied):
                end = window.start if name in once else window.end
                stream = full[name].before(end).order_by("ts")
            cursor = resources.enter_context(closing_rows(self._rows_of(name, stream)))
            boundary = name in bounds and bounds[name][0] <= start and name not in once
            calibration.append(models.split(name, cursor, window.start, boundary))
        groups = groupby(heapq.merge(*calibration, key=_timestamp), key=_timestamp)
        models.groups = iter(groups)
        # A tie beyond the last frame can extend the pass. Compare complete
        # groups on the playback cursor before fixing the clock.
        if self._calibration:
            tail = any(bounds[name][0] > frame_end for name in tied)
            models.prime(start, bool(self._repeat_images) or tail)
        if self._stopped.is_set():
            return
        if models.failure and models.failure[0] == -inf:
            self._buffer.put((0.0, models.failure[1], models.failure[2]))
            return
        timed.extend(bounds[name] for name in tied - models.static.keys())
        self._anchor = min((first for first, _ in timed), default=None)
        self._end = max((last for _, last in timed), default=inf)
        if self._anchor is not None:
            start = min(start, self._anchor)
            frame_end = max(frame_end, self._end) if frames else self._end
        for name, msg in models.static.items():
            ts = bounds[name][0]
            if ts > frame_end:
                # Only a proven identical model can be dropped as future metadata.
                self._rows.pop(name)
            elif ts <= start:
                self._static.append((self.outputs[name], msg))
                models.repeats[name] = msg.frame_id
                once.add(name)
        loop_rows: dict[str, Stream[Any]] = {}
        if self.config.loop:
            loop_rows = {
                port_name: stream
                for port_name, stream in self._rows.items()
                if port_name not in once
            }
        logger.info(
            "Replay started",
            source=self.config.dataset,
            path=str(getattr(store.config, "path", self.config.dataset)),
            duration_s=(self._end - self._anchor) / self._ticks_per_second
            if self._anchor is not None
            else 0.0,
            speed=self.config.speed,
            loop=self.config.loop,
        )
        for name in self._rows:
            logger.debug("Replaying %s -> %s", name, self.outputs[name])
        primed: dict[str, _ArmRepeat | _ReadError | Iterator[Observation[Any]]] = {}
        if static:
            limits = models.limits(self._rows, loop_rows if self._anchor is not None else {})
            for name in sorted(static):
                if self._stopped.is_set():
                    return
                ts = bounds[name][0]
                if models.failure and ts >= models.failure[0]:
                    self._repeat_images.discard(name)
                    continue
                try:
                    images = resources.enter_context(
                        closing_rows(self._rows[name]._iter_metadata())
                    )
                    obs = next(images)
                    msg = obs.data
                except Exception as error:
                    self._repeat_images.discard(name)
                    primed[name] = _ReadError(error)
                    continue
                applicable, _, hold = (
                    _camera_limits(msg.frame_id, limits)
                    if isinstance(msg, Image)
                    else (False, -inf, -inf)
                )
                if name not in self._repeat_images:
                    self._static.append((self.outputs[name], msg))
                    self._rows.pop(name)
                elif not applicable:
                    with self._tick_lock:
                        self._repeat_ready[name] = msg
                    self._rows.pop(name)
                elif ts < hold:
                    self._repeat_images.discard(name)
                    primed[name] = chain((obs,), images)
                    continue
                else:
                    due = ts if self._anchor is None else max(self._anchor, hold)
                    primed[name] = _ArmRepeat(due, msg)
                loop_rows.pop(name, None)
        if self._read_passes(loop_rows, models, primed, bounds):
            self._buffer.put((inf, "", _END))

    def _read_passes(
        self,
        loop_rows: dict[str, Stream[Any]],
        models: _Calibration,
        primed: dict[str, _ArmRepeat | _ReadError | Iterator[Observation[Any]]],
        bounds: dict[str, tuple[float, float]],
    ) -> bool:
        """Buffer every pass. Only the publisher may expose a queued error."""
        offset = 0.0
        can_loop = bool(loop_rows and self._anchor is not None)
        seen_image_ids: dict[str, str | None] = {}
        recurring_count = 0
        repeat: tuple[float, str, Callable[[], Any]] | None = None
        limits: dict[str, list[tuple[float, float]]] = {}

        def emit(ts: float, name: str, value: Any, *, wrapped: bool) -> bool:
            nonlocal offset
            if self._stopped.is_set():
                return False
            if wrapped and self._anchor is not None:
                gap = self.config.loop_gap
                if self._end == self._anchor and gap == 0:
                    gap = LOOP_GAP * self.config.speed
                offset += (self._end - self._anchor) / self._ticks_per_second + gap
            # Pin prior and static rows to the timed pass without changing their order.
            due = (
                0.0
                if self._anchor is None
                else (min(max(ts, self._anchor), self._end) - self._anchor) / self._ticks_per_second
                + offset
            )
            return self._buffer.put((due, name, value)) and not isinstance(value, _ReadError)

        def run_pass(active: dict[str, Stream[Any]], *, first: bool) -> bool:
            nonlocal recurring_count, repeat
            wrapped = not first
            with ExitStack() as stack:
                rows = [stack.enter_context(closing_rows(models.rows(first, active, can_loop)))]
                for name in sorted(active, key=lambda port: port not in self._repeat_images):
                    if name in self._calibration:
                        continue
                    initial = primed.get(name) if first else None
                    if isinstance(initial, (_ReadError, _ArmRepeat)):
                        ts = initial.ts if isinstance(initial, _ArmRepeat) else bounds[name][0]
                        rows.append(iter([(ts, name, initial)]))
                    else:
                        rows.append(
                            stack.enter_context(
                                closing_rows(self._rows_of(name, active[name], initial))
                            )
                        )
                for ts, name, item in heapq.merge(*rows, key=_timestamp):
                    if self._stopped.is_set():
                        return False
                    recurring = first and can_loop and name in loop_rows
                    if recurring:
                        recurring_count += 1
                        repeat = None
                    if isinstance(item, (_ArmRepeat, _ReadError)):
                        value: Any = item
                    elif isinstance(item, CameraInfo):
                        value = item
                        if recurring and recurring_count == 1:
                            repeat = ts, name, partial(deepcopy, deepcopy(item))
                    else:
                        try:
                            if recurring and recurring_count == 1:
                                prep = getattr(active[name], "prepare_repeat", None)
                                loader = (
                                    prep(item)
                                    if prep is not None
                                    else getattr(item, "_loader", None)
                                )
                                if loader is not None:
                                    repeat = ts, name, loader
                            value = item.data
                        except Exception as error:
                            value = _ReadError(error)
                    if isinstance(value, Image):
                        if not first and ts < _camera_limits(value.frame_id, limits)[1]:
                            continue
                        if (
                            first
                            and can_loop
                            and seen_image_ids.setdefault(name, value.frame_id) != value.frame_id
                        ):
                            seen_image_ids[name] = None
                    if not emit(ts, name, value, wrapped=wrapped):
                        return False
                    wrapped = False
            return not wrapped

        if not run_pass(self._rows, first=True):
            return False
        if not can_loop or recurring_count == 0:
            return True
        limits = models.limits(self._rows, loop_rows)
        # The single-row shortcut cannot restore a prior from a different port.
        if models.loop_priors:
            repeat = None
        # Restore the startup model from the spool when another port took over its camera.
        for name, camera in models.repeats.items():
            if len(limits[camera]) > 1:
                loop_rows[name] = self._rows[name]
                repeat = None
        for name, frame_id in seen_image_ids.items():
            if name in loop_rows and frame_id is not None:
                _, resume_at, _ = _camera_limits(frame_id, limits)
                if resume_at > -inf:
                    loop_rows[name] = loop_rows[name].time_range(resume_at, inf)
        while not self._stopped.is_set():
            if repeat is not None:
                ts, name, reload_frame = repeat
                try:
                    value = reload_frame()
                except Exception as error:
                    value = _ReadError(error)
                if not emit(ts, name, value, wrapped=True):
                    return False
            elif not run_pass(loop_rows, first=False):
                return False
        return False

    def _rows_of(
        self,
        name: str,
        stream: Stream[Any] | None = None,
        primed: Iterator[Observation[Any]] | None = None,
    ) -> Generator[tuple[float, str, Any], None, None]:
        """Heap lookahead reads metadata only, even for eager sensor streams."""
        if stream is None:
            stream = self._rows[name]
        ts = -inf
        try:
            if self._stopped.is_set():
                return
            if primed is None:
                metadata = getattr(stream, "_iter_metadata", None)
                primed = metadata() if metadata is not None else iter(stream)
            with closing_rows(primed):
                for obs in primed:
                    ts = obs.ts
                    yield ts, name, obs
                    if self._stopped.is_set():
                        return
        except Exception as error:
            if not self._stopped.is_set():
                yield ts, name, _ReadError(error)

    def _publish(self, wall_t0: float) -> None:
        behind = False
        while (item := self._buffer.get()) is not None:
            ts, name, value = item
            if value is not _END:
                due = wall_t0 + ts / self.config.speed
                if isinstance(value, _ReadError):
                    with self._tick_lock:
                        self._failed_at = due
                early = due - time.monotonic()
                if early > 0:
                    behind = False
                    if self._stopped.wait(early):
                        return
                elif -early > self.config.lag_warning and not behind:
                    behind = True
                    logger.warning("Replay is behind schedule", lag_s=round(-early, 3), stream=name)
            if isinstance(value, _ReadError):
                self._error = value.error
                logger.error(
                    "Replay stopped: recording could not be read", stream=name, exc_info=value.error
                )
            if value is _END or isinstance(value, _ReadError):
                pending_final: list[tuple[str, Any]] = []
                with self._tick_lock:
                    self._ticks_closed = True
                    if value is _END and self.config.exit_on_end and not self._stopped.is_set():
                        for repeat_name in sorted(self._repeat_images):
                            if (
                                repeat_name in self._repeat_ready
                                and repeat_name not in self._repeat_delivered
                            ):
                                self._repeat_delivered.add(repeat_name)
                                pending_final.append((repeat_name, self._repeat_ready[repeat_name]))
                    if pending_final:
                        self._active_ticks += 1
                    else:
                        self._finish()
                if pending_final:
                    try:
                        for repeat_name, repeat_msg in pending_final:
                            if self._stopped.is_set():
                                break
                            try:
                                self.outputs[repeat_name].publish(repeat_msg)
                            except Exception:
                                logger.exception("Replay subscriber failed", stream=repeat_name)
                    finally:
                        with self._tick_lock:
                            self._active_ticks -= 1
                            self._finish()
                return
            if isinstance(value, _ArmRepeat):
                with self._tick_lock:
                    self._repeat_ready[name] = value.msg
                continue
            if isinstance(value, CameraInfo):
                # Finish an older tick before handing this frame to a new port.
                # Subscribers can call stop(), so publish outside the lock.
                with self._tick_lock:
                    while (
                        self._calibration_owner.get(value.frame_id, name) is None
                        and not self._stopped.is_set()
                    ):
                        self._tick_lock.wait()
                    if self._stopped.is_set():
                        return
                    self._calibration_owner[value.frame_id] = name
            try:
                self.outputs[name].publish(value)
            except Exception:
                # A subscriber's bug is logged, not allowed to stop the replay for the others.
                logger.exception("Replay subscriber failed", stream=name)

    def _request_shutdown(self) -> None:
        logger.info("Requesting coordinator shutdown after replay", source=self.config.dataset)
        from dimos.core.coordination.coordinator_rpc import CoordinatorRPC

        try:
            client = CoordinatorRPC.connect(timeout=10.0)
            try:
                client.call("shutdown", requesting_module=self.config.rpc_name)
            finally:
                client.stop()
        except Exception:
            logger.error("Failed to request coordinator shutdown", exc_info=True)


# A buffered item is (ts, port, value): ts is recording seconds from the first frame plus the loop passes before
# it, and value is a decoded frame or one of these.
_END = object()  # the recording has no more frames
_PENDING = object()  # a 1 Hz interval waiting for its stream's calibration to finish


@dataclass(slots=True)
class _CameraSpan:
    first_ts: float
    last_ts: float
    first_fields: dict[str, Any]
    changed: bool = False


@dataclass(slots=True)
class _ArmRepeat:
    ts: float
    msg: Image


@dataclass(slots=True)
class _ReadError:
    error: Exception


_Row = tuple[float, str, Any]


def _timestamp(row: _Row) -> float:
    return row[0]


def _checked_page(port: Iterator[_Row]) -> Iterator[_Row]:
    """Check a bounded page of tied metadata before decoding its payloads."""
    while page := tuple(islice(port, 256)):
        if isinstance(page[-1][2], _ReadError):
            yield page[-1]
            return
        yield from page


class _Calibration:
    """Merge calibration ports once. Commit to the spool only at complete tick boundaries."""

    def __init__(self, resources: ExitStack, stopped: Event, candidates: set[str]) -> None:
        self._stopped = stopped
        self._candidates = candidates
        self._file = resources.enter_context(SpooledTemporaryFile(max_size=64 * 1024))
        self._end = 0
        self.groups: Iterator[tuple[float, Iterator[_Row]]] = iter(())
        self._pending: dict[str, Observation[CameraInfo]] = {}
        self._latest: dict[tuple[str, str], tuple[float, int, CameraInfo]] = {}
        self.loop_priors: set[tuple[str, str]] = set()
        self._spans: dict[tuple[str, str], _CameraSpan] = {}
        self.static: dict[str, CameraInfo] = {}
        self.repeats: dict[str, str] = {}
        self.failure: tuple[float, str, _ReadError] | None = None

    def _prior(self, name: str, obs: Observation[CameraInfo]) -> None:
        msg = obs.load()
        self._latest[name, msg.frame_id] = obs.ts, obs.id, msg

    def split(
        self, name: str, rows: Iterator[_Row], start: float, boundary: bool
    ) -> Iterator[_Row]:
        """Keep at most one pending prior per port while checking boundary coverage."""
        for ts, _, item in rows:
            if self._stopped.is_set() or self.failure:
                return
            if ts >= start:
                yield ts, name, item
                yield from rows
                return
            if isinstance(item, _ReadError):
                self.failure = -inf, name, item
                return
            # A single-stamp slice of a changing stream is not a static stream.
            self._candidates.discard(name)
            if boundary and name not in self._pending:
                self._pending[name] = item
                continue
            try:
                if name in self._pending:
                    self._prior(name, self._pending.pop(name))
                    boundary = False
                if not self._stopped.is_set():
                    self._prior(name, item)
            except Exception as error:
                self.failure = -inf, name, _ReadError(error)
                return

    def prime(self, start: float, lookahead: bool) -> None:
        # Pulling the first merged key also consumes the pre-window prefix of every port.
        first = next(self.groups, None)
        if self.failure or self._stopped.is_set():
            return
        while first is not None and first[0] <= start:
            self._save(*first)
            if self._stopped.is_set():
                return
            if self.failure:
                break  # Earlier complete groups still need their pre-window models.
            first = next(self.groups, None)
        for name, obs in self._pending.items():
            if self._stopped.is_set():
                return
            try:
                self._prior(name, obs)
            except Exception as error:
                self.failure = -inf, name, _ReadError(error)
                return
        self._pending.clear()
        for key in self._spans:
            self._latest.pop(key, None)
        if self.failure:
            if not self._spans:
                self._latest.clear()  # The first group failed. Publish nothing.
            return
        if first is not None:
            self.groups = chain((first,), self.groups)
        if lookahead:
            for ts, group in self.groups:
                self._save(ts, group)
                if self.failure or self._stopped.is_set():
                    break

    def _save(self, ts: float, group: Iterator[_Row]) -> None:
        # A failed port invalidates this entire timestamp, including earlier ports.
        # Delay both publication and any decisions about repeats until the last row.
        changes: dict[tuple[str, str], _CameraSpan] = {}
        constants: dict[str, CameraInfo] = {}
        self._file.seek(self._end)
        for name, port in groupby(group, key=lambda row: row[1]):
            constant = name in self._candidates
            first: CameraInfo | None = None
            for _, _, obs in _checked_page(port):
                if self._stopped.is_set():
                    return
                if isinstance(obs, _ReadError):
                    self.failure = ts, name, obs
                    return
                try:
                    msg = obs.load()
                    if self._stopped.is_set():
                        return
                    # CameraInfo.to_dict() and __eq__ omit ROI. Use the same
                    # complete fields for comparison and detached delivery.
                    fields = vars(msg)
                    if constant:
                        if first is None:
                            first = msg
                        elif fields != vars(first):
                            constant = False
                    camera = name, msg.frame_id
                    if camera not in changes:
                        changes[camera] = _CameraSpan(ts, ts, fields)
                    elif changes[camera].first_fields != fields:
                        changes[camera].changed = True
                    self._file.write(json.dumps((ts, name, fields)).encode() + b"\n")
                    if first is msg:
                        after_first = self._file.tell()
                except Exception as error:
                    self.failure = ts, name, _ReadError(error)
                    return
            if constant and first is not None:
                self._file.seek(after_first)
                constants[name] = first
        self.static.update(constants)
        for camera, span in changes.items():
            history = self._spans.setdefault(camera, span)
            history.last_ts = ts
            history.changed |= span.changed or span.first_fields != history.first_fields
        self._end = self._file.tell()

    def rows(self, first: bool, active: dict[str, Stream[Any]], loop: bool) -> Iterator[_Row]:
        priors = sorted(
            (
                (ts, name, row_id, msg)
                for (name, frame), (ts, row_id, msg) in self._latest.items()
                if (name in active if first else (name, frame) in self.loop_priors)
            ),
            key=lambda item: item[:3],
        )
        for ts, name, _, msg in priors:
            yield ts, name, deepcopy(msg)
        self._file.seek(0)
        while not self._stopped.is_set():
            while self._file.tell() < self._end:
                ts, name, fields = json.loads(self._file.readline())
                if name in active:
                    msg = CameraInfo(ts=fields["ts"])
                    vars(msg).update(fields)
                    yield ts, name, msg
                    if self._stopped.is_set():
                        return
            if self.failure:
                yield self.failure
                return
            if not first:
                return
            group = next(self.groups, None)
            if group is None:
                return
            if not loop:
                self._end = 0
            pos = self._end
            self._save(*group)
            self._file.seek(pos)

    def limits(
        self, active: dict[str, Stream[Any]], loop_rows: dict[str, Stream[Any]]
    ) -> dict[str, list[tuple[float, float]]]:
        """Select the priors to replay and derive image limits from that selection."""
        limits: dict[str, list[tuple[float, float]]] = {}
        first: dict[str, float] = {}
        first_fields: dict[str, dict[str, Any] | None] = {}
        self.loop_priors.clear()
        if loop_rows:
            for (name, frame), history in self._spans.items():
                if frame and name in active:
                    first[frame] = min(first.get(frame, inf), history.first_ts)
            # Match the order in rows(). An update on any port needs the winning
            # prior for that frame, even if the prior's port has no in-window rows.
            prior: dict[str, tuple[float, str]] = {}
            for (name, frame), (ts, _, _) in self._latest.items():
                if frame and name in active:
                    prior[frame] = max(prior.get(frame, (-inf, "")), (ts, name))
                elif not frame and name in loop_rows:
                    self.loop_priors.add((name, frame))
            for frame, (_, name) in prior.items():
                if frame in first or name in loop_rows:
                    self.loop_priors.add((name, frame))
                    first[frame] = -inf
                    # A replayed prior followed by an update rules out a permanent repeat.
                    first_fields[frame] = None
        restored = set(self.repeats.values()) if loop_rows else set()
        for camera in self._latest.keys() | self._spans.keys():
            name, frame_id = camera
            if name not in active:
                continue
            span = self._spans.get(camera)
            resume = first.get(frame_id, -inf)
            hold = inf if resume == inf else -inf
            if span is not None and frame_id in restored and name not in self.repeats:
                # The startup model covers earlier images again on each pass.
                hold = inf
            elif span is not None:
                if not frame_id and camera not in self._latest:
                    resume = span.first_ts
                hold = span.last_ts
                if loop_rows and (
                    camera in self._latest
                    or span.changed
                    or first_fields.setdefault(frame_id, span.first_fields) != span.first_fields
                ):
                    hold = inf
            limits.setdefault(frame_id, []).append((resume, hold))
        return limits


class _Buffer:
    """Bounded FIFO between the reader and the publisher that a stop wakes up."""

    def __init__(self, size: int, stopped: Event) -> None:
        self._size = size
        self._items: deque[tuple[float, str, Any]] = deque()
        self._stopped = stopped
        self._changed = Condition()

    def put(self, item: tuple[float, str, Any]) -> bool:
        """False once stopped, without adding *item*."""
        with self._changed:
            self._changed.wait_for(lambda: len(self._items) < self._size or self._stopped.is_set())
            if self._stopped.is_set():
                return False
            self._items.append(item)
            self._changed.notify_all()
            return True

    def get(self) -> tuple[float, str, Any] | None:
        """None once stopped."""
        with self._changed:
            self._changed.wait_for(lambda: self._items or self._stopped.is_set())
            if self._stopped.is_set():
                return None
            item = self._items.popleft()
            self._changed.notify_all()
            return item

    def wait_full(self, done: Event) -> None:
        """Until full, *done* is set, or stopped."""
        with self._changed:
            self._changed.wait_for(
                lambda: len(self._items) >= self._size or done.is_set() or self._stopped.is_set()
            )

    def clear(self) -> None:
        with self._changed:
            self._items.clear()

    def wake(self) -> None:
        with self._changed:
            self._changed.notify_all()


def recording_path(dataset: str) -> Path:
    """*dataset* resolved to one recording; a directory resolves to its newest."""
    path = resolve_dataset(Path(dataset).expanduser())
    if not path.is_dir():
        return path
    recordings = [p for p in path.iterdir() if p.suffix in (".db", ".mcap")]
    if not recordings:
        raise FileNotFoundError(f"No .db or .mcap recordings in {path}")
    return max(recordings, key=lambda p: p.stat().st_mtime)


def _first_metadata(stream: Stream[Any]) -> Observation[Any] | None:
    with closing_rows(stream.limit(1)._iter_metadata()) as rows:
        return next(rows, None)


def _has_multiple_metadata(stream: Stream[Any]) -> bool:
    with closing_rows(stream.limit(2)._iter_metadata()) as rows:
        return next(rows, None) is not None and next(rows, None) is not None


def _camera_limits(
    frame_id: str,
    limits: dict[str, list[tuple[float, float]]],
) -> tuple[bool, float, float]:
    """Return whether any selected calibration can affect *frame_id*, plus its limits."""
    if not limits:
        return False, -inf, -inf
    if not frame_id:
        entries = [pair for pairs in limits.values() for pair in pairs]
    else:
        entries = [*limits.get(frame_id, ()), *limits.get("", ())]
    if not entries:
        return False, -inf, -inf
    return (
        True,
        max(resume for resume, _ in entries),
        max(hold for _, hold in entries),
    )


def _port_names(topics: str, types: dict[str, type]) -> list[str]:
    check_topics(topics, types)
    names = []
    for n in sorted(matching(topics, types)):
        if hasattr(ReplayModule, n):
            logger.warning(
                "Skipping recorded stream %r: it clashes with a ReplayModule attribute", n
            )
            continue
        names.append(n)
    return names


def replay_module(dataset: str, topics: str = "*", name: str = "Replay") -> type[ReplayModule]:
    """Build a :class:`ReplayModule` subclass with an ``Out`` per stream in *dataset*.

    Assign the result to *name* at module level: deploying to a worker sends the
    class by that import path. An empty *dataset* yields a port-less class.
    """
    ports: dict[str, Any] = {}
    if dataset:
        types = stream_types_of(dataset)
        for n in _port_names(topics, types):
            ports[n] = Out[types[n]]  # type: ignore[valid-type]
    caller = sys._getframe(1).f_globals.get("__name__", __name__)
    namespace = {
        "__annotations__": ports,
        "__module__": caller,
        "stream_types": {n: types[n] for n in ports} if dataset else {},
        "topics": topics,
    }
    return type(name, (ReplayModule,), namespace)


_VIS_KEYS = ("blueprint", "static", "visual_override", "max_hz", "tf_axes")


def recorded_rerun_config(dataset: str) -> dict[str, Any]:
    """Viewer config of the blueprint that made *dataset*: layout, robot body, converters, rate caps.

    Run dirs are named after their run ID (``generate_run_id``). Anything else, or
    a blueprint without a Rerun bridge, yields ``{}``.
    """
    from dimos.core.run_registry import blueprint_from_run_id

    name = blueprint_from_run_id(Path(dataset).parent.name)
    if name is None:
        return {}
    from dimos.robot.all_blueprints import all_blueprints
    from dimos.robot.get_all_blueprints import get_blueprint_by_name
    from dimos.visualization.rerun.bridge import RerunBridgeModule

    if name not in all_blueprints:
        return {}
    for atom in autoconnect(get_blueprint_by_name(name)).solidify().blueprints:
        if atom.module is RerunBridgeModule:
            return {k: atom.kwargs[k] for k in _VIS_KEYS if k in atom.kwargs}
    return {}


def rerun_layout(stream_types: dict[str, type]) -> Any:
    """A Rerun blueprint showing every recorded stream: one 3D world view, one 2D view per image."""
    import rerun.blueprint as rrb

    images = [
        rrb.Spatial2DView(origin=f"world/{n}", name=n)
        for n, t in stream_types.items()
        if issubclass(t, Image)
    ]
    plots = [
        rrb.TimeSeriesView(origin="plots/odom", name="odom"),
        rrb.TimeSeriesView(origin="plots/cmd_vel", name="cmd_vel"),
    ]
    world = rrb.Spatial3DView(origin="world", name="3D")
    if not images:
        return rrb.Blueprint(world)
    return rrb.Blueprint(rrb.Horizontal(rrb.Vertical(*images, *plots), world, column_shares=[1, 2]))
