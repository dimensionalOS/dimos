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

"""Shim layer exposing the legacy ``TimedSensorReplay`` API over memory.

``TimedSensorReplay(name, autocast=...)`` opens the memory SQLite database at
``{get_data_dir}/{dataset}.db`` and reads the named stream. ``name`` is expected
to be ``"<dataset>/<stream>"``.

Callers that still need to read from legacy pickle dirs should import
``LegacyPickleStore`` directly from ``dimos.utils.testing.legacy_pickle``. The
write-side (``TimedSensorStorage``/``SensorStorage``) still points at
``LegacyPickleStore`` — out of scope for the memory migration.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
from pathlib import Path
import threading
import time
from typing import Any, Generic, TypeVar, cast

import reactivex as rx
from reactivex.abc import DisposableBase, ObserverBase, SchedulerBase
from reactivex.disposable import Disposable, SerialDisposable, SingleAssignmentDisposable
from reactivex.observable import Observable
from reactivex.scheduler import TimeoutScheduler

from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.type.observation import Observation
from dimos.utils.data import get_data
from dimos.utils.testing.legacy_pickle import LegacyPickleStore
from dimos.utils.timeseries.base import LOOP_GAP, _playback_frames

T = TypeVar("T")


# Shared SqliteStore per .db path: several adapters often open the same
# dataset, so sharing a connection avoids redundant opens.
_stores: dict[str, SqliteStore] = {}


def _resolve_db_path(dataset: str) -> Path:
    """Map a dataset to an on-disk .db path (downloaded on first use).

    - A reference without its suffix, ``"<hash>/go2_bigoffice"`` → ``<hash>/go2_bigoffice.db``
    - Absolute/relative paths are used as-is.
    """
    p = Path(dataset)
    if p.is_absolute() or p.exists():
        return p
    return get_data(f"{dataset}.db")


def _get_store(dataset: str) -> SqliteStore:
    db_path = _resolve_db_path(dataset)
    key = str(db_path)
    store = _stores.get(key)
    if store is None:
        store = SqliteStore(path=key, read_only=True)
        store.start()
        _stores[key] = store
    return store


def _close_all() -> None:
    """Close every cached SqliteStore. For test teardown."""
    for store in _stores.values():
        store.stop()
    _stores.clear()


def timed_playback(
    source: Callable[[], Iterator[tuple[float, T]]],
    speed: float = 1.0,
    detect_loop: bool = True,
    *,
    loop: bool = False,
) -> Observable[T]:
    """Replay a ``(ts, data)`` iterator as an Observable at real-time speed.

    Anchors on the first timestamp and schedules subsequent emissions with
    ``scheduler.schedule_relative`` at ``anchor + (ts - first_ts) / speed``.
    When ``detect_loop`` is set, a backwards-going timestamp re-anchors — use
    this for sources that already loop. Pass a finite source and ``loop=True``
    to repeat it with a 50 ms gap, including a single-timestamp pass.

    ``source`` is a factory: called fresh on each subscription so the same
    Observable can be re-subscribed without iterator collisions.

    Only one emission is ever pending at a time, so a SerialDisposable holds
    the current timer — assigning a new one disposes the previous and prevents
    cancelled/fired timers from accumulating along with their captured frame
    data.

    Source failures close the iterator before notifying on_error.
    """
    return _timed_playback_entries(
        lambda: ((ts, data, None) for ts, data in source()),
        speed=speed,
        detect_loop=detect_loop,
        loop=loop,
    )


def _timed_playback_entries(
    source: Callable[[], Iterator[tuple[float, T, Callable[[], T] | None]]],
    speed: float = 1.0,
    detect_loop: bool = True,
    *,
    loop: bool = False,
) -> Observable[T]:
    def subscribe(
        observer: ObserverBase[T],
        scheduler: SchedulerBase | None = None,
    ) -> DisposableBase:
        sched = scheduler or TimeoutScheduler()
        disp = SerialDisposable()
        disposed = threading.Event()
        emission_lock = threading.RLock()
        iterator = _playback_frames(source, loop)
        iterator_disposable = Disposable(getattr(iterator, "close", None))

        def dispose() -> None:
            disposed.set()
            disp.dispose()
            with emission_lock:
                iterator_disposable.dispose()

        def terminate(error: Exception | None = None) -> None:
            if disposed.is_set():
                return
            dispose()
            if error is None:
                observer.on_completed()
            else:
                observer.on_error(error)

        try:
            first_ts, first_data, _ = next(iterator)
        except StopIteration:
            terminate()
            return Disposable()
        except Exception as error:
            terminate(error)
            return Disposable()

        start_local_time = time.time()
        start_replay_time = first_ts

        observer.on_next(first_data)

        prev_ts = first_ts

        def advance() -> None:
            if disposed.is_set():
                return
            try:
                message = next(iterator)
            except StopIteration:
                terminate()
                return
            except Exception as error:
                terminate(error)
                return
            schedule_emission(message)

        def schedule_emission(message: tuple[float, T, bool]) -> None:
            nonlocal start_local_time, start_replay_time, prev_ts

            if disposed.is_set():
                return

            ts, data, wrapped = message

            if wrapped:
                delay = LOOP_GAP
            else:
                now = time.time()
                if detect_loop and ts < prev_ts:
                    start_local_time, start_replay_time = now, ts
                target_time = start_local_time + (ts - start_replay_time) / speed
                delay = max(0.0, target_time - now)
            prev_ts = ts

            def emit(_scheduler: SchedulerBase, _state: object) -> DisposableBase | None:
                nonlocal start_local_time, start_replay_time
                with emission_lock:
                    if disposed.is_set():
                        return None
                    if wrapped:
                        start_local_time, start_replay_time = time.time(), ts
                    observer.on_next(data)
                    advance()
                return None

            # A timer that fires right away can schedule its successor before this
            # call returns. Install the slot first, so that storing this timer late
            # cannot dispose the successor and stop the replay.
            scheduled = SingleAssignmentDisposable()
            disp.disposable = scheduled
            scheduled.disposable = sched.schedule_relative(delay, emit)

        advance()

        return Disposable(dispose)

    return rx.create(subscribe)


class MemoryReplayAdapter(Generic[T]):
    """Memory-backed replacement for the legacy ``TimedSensorReplay``.

    Accepts names shaped like ``"<dataset>/<stream>"`` (e.g.
    ``"<hash>/go2_bigoffice/lidar"``). ``autocast`` is applied after the codec
    decode, matching legacy behavior.
    """

    def __init__(self, name: str | Path, autocast: Callable[[Any], T] | None = None) -> None:
        parts = str(name).rsplit("/", 1)
        if len(parts) != 2:
            raise ValueError(
                f"Expected '<dataset>/<stream>' name, got {name!r}. "
                "E.g. TimedSensorReplay('<hash>/go2_bigoffice/lidar')."
            )
        self._dataset, self._stream_name = parts
        self._autocast = autocast

    @property
    def _stream(self) -> Any:
        return _get_store(self._dataset).stream(self._stream_name)

    def _decode(self, obs: Any) -> T:
        data = obs.data
        if self._autocast is not None:
            data = self._autocast(data)
        return cast("T", data)

    def _clip_entries(
        self,
        seek: float | None,
        duration: float | None,
        from_timestamp: float | None,
        *,
        loop: bool,
    ) -> Callable[[], Iterator[tuple[float, T, Callable[[], T] | None]]]:
        s = self._stream

        first_ts = self.first_timestamp()
        if first_ts is None:
            return lambda: iter(())

        start: float | None = None
        if from_timestamp is not None:
            start = from_timestamp
        elif seek is not None:
            start = first_ts + seek

        end: float | None = None
        if duration is not None:
            start_ts = start if start is not None else first_ts
            end = start_ts + duration

        # Time-bound stream using memory filters. time_range is inclusive on
        # both sides; .after is exclusive. Use time_range with +inf for the
        # inclusive-start semantics legacy callers rely on.
        if start is not None and end is not None:
            bound = s.time_range(start, end)
        elif start is not None:
            bound = s.time_range(start, float("inf"))
        elif end is not None:
            bound = s.before(end)  # no start → include from beginning
        else:
            bound = s

        def entries() -> Iterator[tuple[float, T, Callable[[], T] | None]]:
            first_row = loop
            for obs in bound:
                reload: Callable[[], T] | None = None
                if first_row:
                    first_row = False
                    loader = s.prepare_repeat(obs)
                    if loader is not None:

                        def _reload(
                            load_data: Callable[[], Any] = loader, observation: Any = obs
                        ) -> T:
                            return self._decode(
                                Observation(
                                    id=observation.id,
                                    ts=observation.ts,
                                    data_type=observation.data_type,
                                    _loader=load_data,
                                )
                            )

                        reload = _reload
                yield (obs.ts, self._decode(obs), reload)

        return entries

    def iterate_ts(
        self,
        seek: float | None = None,
        duration: float | None = None,
        from_timestamp: float | None = None,
        loop: bool = False,
    ) -> Iterator[tuple[float, T]]:
        rows = self._clip_entries(seek, duration, from_timestamp, loop=loop)
        for ts, data, _ in _playback_frames(rows, loop):
            yield ts, data

    def iterate(self) -> Iterator[T]:
        for _, data in self.iterate_ts():
            yield data

    def first_timestamp(self) -> float | None:
        try:
            return float(self._stream.order_by("ts").first().ts)
        except LookupError:
            return None

    def first(self) -> T | None:
        try:
            return self._decode(self._stream.first())
        except LookupError:
            return None

    def find_closest(self, timestamp: float, tolerance: float = 1.0) -> T | None:
        try:
            obs = self._stream.at(timestamp, tolerance).first()
        except LookupError:
            return None
        return self._decode(obs)

    def find_closest_seek(self, seconds: float) -> T | None:
        first_ts = self.first_timestamp()
        if first_ts is None:
            return None
        try:
            obs = self._stream.time_range(first_ts + seconds, float("inf")).first()
        except LookupError:
            return None
        return self._decode(obs)

    def count(self) -> int:
        return int(self._stream.count())

    @property
    def files(self) -> list[Path]:
        """Compat stub — memory has no per-frame files."""
        return []

    def load_one(self, name: int | str | Path) -> tuple[float, T]:
        """Compat stub — index-based access by offset."""
        if not isinstance(name, int):
            raise TypeError(
                f"MemoryReplayAdapter.load_one only supports integer offsets; got {name!r}"
            )
        obs = self._stream.limit(1).offset(int(name)).first()
        return (obs.ts, self._decode(obs))

    def stream(
        self,
        speed: float = 1.0,
        seek: float | None = None,
        duration: float | None = None,
        from_timestamp: float | None = None,
        loop: bool = False,
    ) -> Observable[T]:
        """Real-time scheduled playback as an RxPY Observable."""
        return rx.defer(
            lambda _: _timed_playback_entries(
                self._clip_entries(seek, duration, from_timestamp, loop=loop),
                speed=speed,
                loop=loop,
            )
        )


TimedSensorReplay = MemoryReplayAdapter

# Write-side + non-timed read-side stay on legacy pickle.
SensorReplay = LegacyPickleStore
SensorStorage = LegacyPickleStore
TimedSensorStorage = LegacyPickleStore
