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

"""Pure dataset alignment and inspection helpers.

Dataset declarations live in `schema.py`. The stateless functions below walk samples — `resolve_field`, `extract_episodes`,
`iter_episode_samples`. Pure and side-effect-free; importable without
booting a Module.

The impure orchestration that composes these (opening the store, driving
the writer, writing files) lives in `build.py`.
"""

from __future__ import annotations

import bisect
from collections import deque
from collections.abc import Iterator
from dataclasses import dataclass
from itertools import pairwise
import math
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray
from pydantic import PrivateAttr

from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.dataprep.schema import (
    Episode,
    EpisodeExtractor,
    EpisodeQualityReport,
    EpisodeReport,
    FeatureSpec,
    IncompleteEpisode,
    Inspector,
    QualityConfig,
    Sample,
    SourceKind,
    SyncConfig,
    Writer,
    validate_source_kinds,
)
from dimos.memory.store.mcap import McapStore
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String

if TYPE_CHECKING:
    from dimos.memory.store.base import Store
    from dimos.memory.stream import Stream

# ─────────────────────────────────────────────────────────────────────────────
# Pure helpers — used by format writers and run_dataprep
# ─────────────────────────────────────────────────────────────────────────────


_NS_PER_SECOND = 1_000_000_000
_NS_PER_MS = 1_000_000
_SOURCE_TIMESTAMP_RESOLUTION_S = 1e-9


def _seconds_to_ns(timestamp: float) -> int:
    """Convert a finite second timestamp to the nearest MCAP integer nanosecond."""
    numerator, denominator = timestamp.as_integer_ratio()
    quotient, remainder = divmod(numerator * _NS_PER_SECOND, denominator)
    twice_remainder = remainder * 2
    if twice_remainder > denominator or (twice_remainder == denominator and quotient & 1):
        return quotient + 1
    return quotient


def _ns_ceil(timestamp: float) -> int:
    """First MCAP tick whose public float timestamp is at least ``timestamp``."""
    # Several uint64 ticks can share one float at epoch scale. Search in the
    # same seconds representation as the stream so every tied tick is included.
    lo, hi = 0, 1 << 64
    while lo < hi:
        mid = (lo + hi) // 2
        if mid / _NS_PER_SECOND < timestamp:
            lo = mid + 1
        else:
            hi = mid
    return lo


def _ns_floor(timestamp: float) -> int:
    """Last MCAP tick before the next representable float timestamp."""
    return _ns_ceil(math.nextafter(timestamp, math.inf)) - 1


def _timestamp_ns_ratio(timestamp: float) -> tuple[int, int] | None:
    """Exact nanosecond rational ``(numerator, denominator)`` for a tick or finite float."""
    if isinstance(timestamp, _TickTimestamp):
        return timestamp.tick_ns, 1
    if not math.isfinite(timestamp):
        return None
    numerator, denominator = timestamp.as_integer_ratio()
    numerator *= _NS_PER_SECOND
    divisor = math.gcd(numerator, denominator)
    return numerator // divisor, denominator // divisor


def _decimal_ratio(value: float) -> tuple[int, int]:
    """Convert a finite float's decimal text to a reduced ``(numerator, denominator)``."""
    mantissa, _, exponent = str(value).lower().partition("e")
    whole, _, frac = mantissa.partition(".")
    numerator = int(whole + frac)
    power = (int(exponent) if exponent else 0) - len(frac)
    if power >= 0:
        return numerator * (10**power), 1
    denominator = 10 ** (-power)
    divisor = math.gcd(numerator, denominator)
    return numerator // divisor, denominator // divisor


class _TickTimestamp(float):
    """Float second timestamp carrying its exact MCAP wire tick in nanoseconds."""

    __slots__ = ("tick_ns",)
    tick_ns: int

    def __new__(cls, tick_ns: int) -> _TickTimestamp:
        value = super().__new__(cls, tick_ns / _NS_PER_SECOND)
        value.tick_ns = tick_ns
        return value

    def _compare(self, other: object) -> int | None:
        if isinstance(other, _TickTimestamp):
            return (self.tick_ns > other.tick_ns) - (self.tick_ns < other.tick_ns)
        if isinstance(other, int):
            other_ns = other * _NS_PER_SECOND
            return (self.tick_ns > other_ns) - (self.tick_ns < other_ns)
        if not isinstance(other, float) or math.isnan(other):
            return None
        if math.isinf(other):
            return -1 if other > 0 else 1
        numerator, denominator = float(other).as_integer_ratio()
        left, right = self.tick_ns * denominator, numerator * _NS_PER_SECOND
        return (left > right) - (left < right)

    def __lt__(self, other: object) -> bool:
        if not isinstance(other, (int, float)):
            return NotImplemented
        order = self._compare(other)
        return order is not None and order < 0

    def __le__(self, other: object) -> bool:
        if not isinstance(other, (int, float)):
            return NotImplemented
        order = self._compare(other)
        return order is not None and order <= 0

    def __gt__(self, other: object) -> bool:
        if not isinstance(other, (int, float)):
            return NotImplemented
        order = self._compare(other)
        return order is not None and order > 0

    def __ge__(self, other: object) -> bool:
        if not isinstance(other, (int, float)):
            return NotImplemented
        order = self._compare(other)
        return order is not None and order >= 0

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, (int, float)):
            return NotImplemented
        return self._compare(other) == 0

    def __ne__(self, other: object) -> bool:
        if not isinstance(other, (int, float)):
            return NotImplemented
        return self._compare(other) != 0

    def __hash__(self) -> int:
        return super().__hash__()

    def __sub__(self, other: float) -> float:
        if isinstance(other, _TickTimestamp):
            return (self.tick_ns - other.tick_ns) / _NS_PER_SECOND
        return super().__sub__(other)


def _joint_values(msg: JointState, field: str) -> dict[str, float]:
    values = getattr(msg, field)
    if len(msg.name) != len(values):
        raise ValueError(f"JointState has {len(msg.name)} names but {len(values)} {field} values")
    if len(msg.name) != len(set(msg.name)):
        raise ValueError("JointState contains duplicate joint names")
    return dict(zip(msg.name, values, strict=True))


def resolve_field(msg: Any, ref: FeatureSpec) -> NDArray[Any]:
    """Project `msg` through `ref` (attribute access) and coerce to ndarray.

    Single source of truth for obs/action construction across train and
    live inference. Behavior:
      - `ref.field is None`: best-effort coerce the whole message
        (Image → `.data`, ndarray pass-through, list/tuple → asarray).
      - `ref.field` set: `getattr(msg, ref.field)` (or `msg[ref.field]`
        for dict payloads) then coerce.
    """
    value: Any
    if isinstance(msg, JointState) and ref.field in {"position", "velocity", "effort"}:
        by_name = _joint_values(msg, ref.field)
        missing = [name for name in ref.names if name not in by_name]
        if missing:
            raise ValueError(f"JointState is missing configured joints: {missing}")
        value = [by_name[name] for name in ref.names]
    elif ref.field is None:
        value = msg
    elif isinstance(msg, dict):
        value = msg[ref.field]
    else:
        value = getattr(msg, ref.field)

    if isinstance(value, np.ndarray):
        return value
    if hasattr(value, "data") and isinstance(value.data, np.ndarray):
        # e.g. Image → use its underlying ndarray
        return value.data
    return np.asarray(value)


def is_image_array(arr: NDArray[Any]) -> bool:
    """Image-like per-frame array (→ video) vs low-dim feature (→ parquet).

    3D+ is always an image; 2D is a grayscale frame only if integer — float 2D
    is a low-dim matrix (pose/rotation/jacobian) and stays in the parquet.
    (Writers on time-stacked (T, …) arrays use ``ndim >= 3`` directly.)
    """
    if arr.ndim >= 3:
        return True
    if arr.ndim == 2:
        return np.issubdtype(arr.dtype, np.integer)
    return False


class _McapEpisode(Episode):
    """Episode extracted from MCAP status events with exact wire tick bounds."""

    _start_ns: int = PrivateAttr()
    _end_ns: int = PrivateAttr()

    def __init__(self, *, start_ns: int, end_ns: int, **data: Any) -> None:
        super().__init__(**data)
        self._start_ns = start_ns
        self._end_ns = end_ns

    def __eq__(self, other: object) -> bool:
        if type(other) is Episode:
            return self.model_dump() == other.model_dump()
        return super().__eq__(other)


def _status_timestamp(
    ev_ts: float, wire_tick: int, *, uses_publish_time: bool
) -> tuple[float, int]:
    """Resolve an MCAP status boundary from JSON ``ev.ts`` and its wire tick."""
    tick_ns = _seconds_to_ns(ev_ts)
    if uses_publish_time:
        scaled = ev_ts * _NS_PER_SECOND
        scaled_ns = round(scaled) if math.isfinite(scaled) else None
        if wire_tick in (tick_ns, scaled_ns):
            tick_ns = wire_tick
    return tick_ns / _NS_PER_SECOND, tick_ns


def extract_episodes(store: Store, cfg: EpisodeExtractor) -> list[Episode]:
    """Walk recorded events into Episodes per the configured strategy.

    EPISODE_STATUS: scan `cfg.status_stream` for state transitions emitted
        by `EpisodeMonitorModule`. State machine (mirrors the live monitor):
            ev.last_event == "start":   begin (auto-commit any prior pending)
            ev.last_event == "save":    commit (success=True)
            ev.last_event == "discard": drop (success=False)
            end of stream with pending: dropped (matches live spec)

    RANGES: emit one Episode per (start, end) tuple in `cfg.ranges`.
    """
    return inspect_episodes(store, cfg).episodes


def inspect_episodes(store: Store, cfg: EpisodeExtractor) -> EpisodeReport:
    """Extract completed episodes and retain any recording left open at EOF."""
    if cfg.extractor == "ranges":
        if not cfg.ranges:
            return EpisodeReport()
        return EpisodeReport(
            episodes=[
                Episode(id=f"ep_{i:06d}", start_ts=t0, end_ts=t1)
                for i, (t0, t1) in enumerate(cfg.ranges)
            ]
        )

    # episode_status (default)
    if isinstance(store, McapStore):
        uses_publish_time = store._observation_uses_publish_time.get(cfg.status_stream, False)
        events_with_ticks: list[tuple[int | None, Any]] = list(
            store._stream_with_ticks(cfg.status_stream)
        )
    else:
        uses_publish_time = False
        status_stream: Stream[Any, Any] = store.stream(cfg.status_stream)
        events_with_ticks = [(None, obs) for obs in status_stream]

    episodes: list[Episode] = []
    pending_start_ts: float | None = None
    pending_start_ns: int | None = None
    pending_label: str | None = None
    counter = 0

    def _commit(end_ts: float, end_ns: int | None, success: bool, label: str | None) -> None:
        nonlocal counter, pending_start_ts, pending_start_ns, pending_label
        if pending_start_ts is None:
            return
        fields: dict[str, Any] = {
            "id": f"ep_{counter:06d}",
            "start_ts": pending_start_ts,
            "end_ts": end_ts,
            "task_label": label,
            "success": success,
        }
        episodes.append(
            _McapEpisode(start_ns=pending_start_ns, end_ns=end_ns, **fields)
            if pending_start_ns is not None and end_ns is not None
            else Episode(**fields)
        )
        counter += 1
        pending_start_ts = pending_start_ns = pending_label = None

    for wire_tick, obs in events_with_ticks:
        ev = obs.data
        if isinstance(ev, String):
            ev = EpisodeStatus.from_json(ev.data)
        last_event = getattr(ev, "last_event", None)
        if wire_tick is not None and math.isfinite(ev.ts):
            ts, tick_ns = _status_timestamp(ev.ts, wire_tick, uses_publish_time=uses_publish_time)
        else:
            ts, tick_ns = ev.ts, None
        label = getattr(ev, "task_label", None)

        if last_event == "start":
            # Auto-commit any prior pending episode (success=True per state-machine spec).
            _commit(ts, tick_ns, success=True, label=pending_label)
            # The JSON document carries the button press time; reception time
            # must never shift an episode boundary.
            pending_start_ts = ts
            pending_start_ns = tick_ns
            pending_label = label
        elif last_event == "save":
            _commit(ts, tick_ns, success=True, label=pending_label or label)
        elif last_event == "discard":
            _commit(ts, tick_ns, success=False, label=pending_label or label)
        # "init" and unknown events are no-ops.

    incomplete = (
        [IncompleteEpisode(start_ts=pending_start_ts, task_label=pending_label)]
        if pending_start_ts is not None
        else []
    )
    return EpisodeReport(episodes=episodes, incomplete=incomplete)


@dataclass(frozen=True)
class _AlignedFrame:
    ts: float
    indices: dict[str, int]
    filled: bool


@dataclass(frozen=True)
class _AlignmentPlan:
    targets: list[float]
    frames: list[_AlignedFrame]
    first_incomplete: float | None
    max_error_s: float


def _scaled_tolerance(tolerance_ms: float) -> tuple[int | None, int]:
    """Convert a millisecond tolerance to reduced nanoseconds ``(numerator, denominator)``."""
    if not math.isfinite(tolerance_ms):
        return None, 1
    numerator, denominator = _decimal_ratio(tolerance_ms)
    numerator *= _NS_PER_MS
    divisor = math.gcd(numerator, denominator)
    return numerator // divisor, denominator // divisor


@dataclass(frozen=True)
class _TickSeries:
    real_ticks: list[int]
    real_offset: int
    seed_ratio: tuple[int, int] | None


def _build_tick_series(series: _FeatureSeries) -> _TickSeries | None:
    timestamps = series.timestamps
    if not timestamps:
        return _TickSeries([], 0, None)
    real_offset = int(
        series.source_kind == "joint_position_updates"
        and not isinstance(timestamps[0], _TickTimestamp)
    )
    seed_ratio: tuple[int, int] | None = None
    if real_offset:
        seed_ts = timestamps[0]
        if math.isfinite(seed_ts):
            seed_ratio = _timestamp_ns_ratio(seed_ts)
        elif seed_ts != -math.inf:
            return None
    real_ticks = [
        timestamp.tick_ns
        for timestamp in timestamps[real_offset:]
        if isinstance(timestamp, _TickTimestamp)
    ]
    if len(real_ticks) != len(timestamps) - real_offset:
        return None
    return _TickSeries(real_ticks, real_offset, seed_ratio)


def _causal_tick_index(
    series: _TickSeries, target_num: int, target_den: int, floor_tick: int
) -> int:
    pos = bisect.bisect_right(series.real_ticks, floor_tick)
    if pos > 0:
        return series.real_offset + pos - 1
    if series.real_offset == 0:
        return -1
    if series.seed_ratio is None:
        return 0
    seed_num, seed_den = series.seed_ratio
    return 0 if seed_num * target_den <= target_num * seed_den else -1


def _alignment_plan(
    features: dict[str, _FeatureSeries],
    sync: SyncConfig,
    quality: QualityConfig,
) -> _AlignmentPlan:
    """Select source indices once for both validation and sample emission."""
    timestamps = {key: series.timestamps for key, series in features.items()}
    if sync.anchor not in timestamps:
        raise ValueError(f"sync.anchor {sync.anchor!r} not in streams: {sorted(timestamps)}")

    anchor = timestamps[sync.anchor]
    if sync.rate_hz > 0 and anchor:
        anchor_start = float(anchor[0])
        anchor_end = float(anchor[-1])
        period = 1.0 / sync.rate_hz
        targets: list[float] = []
        if math.isfinite(anchor_start) and math.isfinite(anchor_end):
            target = anchor_start
            # Stamped messages round to nanoseconds; float epoch timestamps can be coarser.
            endpoint_tolerance = max(_SOURCE_TIMESTAMP_RESOLUTION_S, math.ulp(anchor_end))
            while target <= anchor_end + endpoint_tolerance:
                targets.append(target)
                target = anchor_start + len(targets) * period
    else:
        targets = [float(value) for value in anchor]

    tolerance_ms = min(sync.tolerance_ms, quality.max_alignment_error_ms)
    tolerance_s = tolerance_ms / 1000.0
    ticks_by_key: dict[str, _TickSeries | None] | None = None
    target_den = 1
    step_num = 0
    origin_num = 0
    tol_ns_num: int | None = None
    tol_ns_den = 1
    if anchor and any(
        isinstance(values[-1], _TickTimestamp) for values in timestamps.values() if values
    ):
        ticks_by_key = {key: _build_tick_series(series) for key, series in features.items()}
        anchor_origin = _timestamp_ns_ratio(anchor[0])
        if ticks_by_key[sync.anchor] is None or (sync.rate_hz > 0 and anchor_origin is None):
            return _AlignmentPlan(
                targets=targets,
                frames=[],
                first_incomplete=targets[0] if targets else None,
                max_error_s=0.0,
            )
        if sync.rate_hz > 0:
            assert anchor_origin is not None
            origin_num_0, origin_den_0 = anchor_origin
            rate_num, rate_den = _decimal_ratio(sync.rate_hz)
            step_num_0 = _NS_PER_SECOND * rate_den
            divisor = math.gcd(step_num_0, rate_num)
            step_num_0 //= divisor
            step_den_0 = rate_num // divisor
            target_den = math.lcm(origin_den_0, step_den_0)
            origin_num = origin_num_0 * (target_den // origin_den_0)
            step_num = step_num_0 * (target_den // step_den_0)
        tol_ns_num, tol_ns_den = _scaled_tolerance(tolerance_ms)

    frames: list[_AlignedFrame] = []
    first_incomplete: float | None = None
    max_error_s = 0.0
    for step, target in enumerate(targets):
        target_num = floor_tick = ceil_tick = 0
        step_target_den = target_den
        if ticks_by_key is not None:
            if sync.rate_hz > 0:
                target_num = origin_num + step * step_num
            else:
                step_ratio = _timestamp_ns_ratio(anchor[step])
                if step_ratio is None:
                    if first_incomplete is None:
                        first_incomplete = target
                    continue
                target_num, step_target_den = step_ratio
            floor_tick, remainder = divmod(target_num, step_target_den)
            ceil_tick = floor_tick + bool(remainder)
        error_scale = step_target_den * _NS_PER_SECOND
        indices: dict[str, int] = {}
        filled = False
        for key, values in timestamps.items():
            tick_series = ticks_by_key[key] if ticks_by_key is not None else None
            if not values or (ticks_by_key is not None and tick_series is None):
                break
            if features[key].source_kind == "joint_position_updates":
                previous = (
                    _causal_tick_index(tick_series, target_num, step_target_den, floor_tick)
                    if tick_series is not None
                    else bisect.bisect_right(values, target) - 1
                )
                if previous < 0:
                    break
                indices[key] = previous
                continue
            ticks = tick_series.real_ticks if tick_series is not None else None
            index = (
                bisect.bisect_left(ticks, ceil_tick)
                if ticks is not None
                else bisect.bisect_left(values, target)
            )
            if index == 0:
                nearest = 0
            elif index == len(values):
                nearest = index - 1
            else:
                closer_right = (
                    ticks[index] * step_target_den - target_num
                    < target_num - ticks[index - 1] * step_target_den
                    if ticks is not None
                    else values[index] - target < target - values[index - 1]
                )
                nearest = index if closer_right else index - 1
            if ticks is not None:
                error_num = abs(ticks[nearest] * step_target_den - target_num)
                error = error_num / error_scale
                within_tolerance = (
                    not math.isnan(tolerance_ms)
                    if tol_ns_num is None
                    else error_num * tol_ns_den <= tol_ns_num * step_target_den
                )
            else:
                error = abs(values[nearest] - target)
                within_tolerance = error <= tolerance_s
            if within_tolerance:
                indices[key] = nearest
                max_error_s = max(max_error_s, error)
                continue
            previous = (
                bisect.bisect_right(ticks, floor_tick) - 1
                if ticks is not None
                else bisect.bisect_right(values, target) - 1
            )
            if quality.mode == "fill" and previous >= 0:
                indices[key] = previous
                fill_error = (
                    (target_num - ticks[previous] * step_target_den) / error_scale
                    if ticks is not None
                    else abs(values[previous] - target)
                )
                max_error_s = max(max_error_s, fill_error)
                filled = True
                continue
            max_error_s = max(max_error_s, error)
            break
        if len(indices) == len(timestamps):
            frames.append(_AlignedFrame(ts=target, indices=indices, filled=filled))
        elif first_incomplete is None:
            first_incomplete = target
    return _AlignmentPlan(
        targets=targets,
        frames=frames,
        first_incomplete=first_incomplete,
        max_error_s=max_error_s,
    )


@dataclass
class _FeatureSeries:
    source_kind: SourceKind
    timestamps: list[float]
    values: list[NDArray[Any] | None]
    errors: list[str | None]


def _source_messages(
    store: Store, episode: Episode, stream: str, source_kind: SourceKind
) -> Iterator[tuple[float, Any]]:
    """Read a recorded source once, independently of its feature projections."""
    start = -math.inf if source_kind == "joint_position_updates" else episode.start_ts
    if isinstance(store, McapStore):
        if isinstance(episode, _McapEpisode):
            start_ns = None if source_kind == "joint_position_updates" else episode._start_ns
            end_ns: int | None = episode._end_ns
        else:
            if (
                math.isnan(start)
                or math.isnan(episode.end_ts)
                or start == math.inf
                or episode.end_ts == -math.inf
            ):
                return
            start_ns = _ns_ceil(float(start)) if math.isfinite(start) else None
            end_ns = _ns_floor(episode.end_ts) if math.isfinite(episode.end_ts) else None
        pending_ticks = deque(
            sorted(store._stream_with_ticks(stream, start_ns, end_ns), key=lambda item: item[0])
        )
        while pending_ticks:
            tick, observation = pending_ticks.popleft()
            yield _TickTimestamp(tick), observation.data
        return
    source: Stream[Any, Any] = store.stream(stream).time_range(start, episode.end_ts)
    # Release observations as we consume them so inspection does not retain images.
    pending = deque(sorted(source, key=lambda observation: observation.ts))
    while pending:
        observation = pending.popleft()
        yield observation.ts, observation.data


def _joint_position_updates(
    messages: Iterator[tuple[float, Any]], start_ts: float, stream: str
) -> Iterator[tuple[float, JointState]]:
    """Reconstruct effective targets; omitted joints retain their last command."""
    targets: dict[str, float] = {}
    seeded = False
    for timestamp, message in messages:
        if not seeded and timestamp >= start_ts:
            yield (
                start_ts,
                JointState(ts=start_ts, name=list(targets), position=list(targets.values())),
            )
            seeded = True
        try:
            if not isinstance(message, JointState):
                raise ValueError("joint_position_updates requires JointState messages")
            update = _joint_values(message, "position")
            if not all(math.isfinite(value) for value in update.values()):
                raise ValueError("JointState update contains non-finite values")
        except (TypeError, ValueError) as error:
            raise ValueError(f"{stream}: invalid update at {timestamp}: {error}") from error
        targets.update(update)
        if timestamp >= start_ts:
            yield (
                timestamp,
                JointState(ts=timestamp, name=list(targets), position=list(targets.values())),
            )
    if not seeded:
        yield start_ts, JointState(ts=start_ts, name=list(targets), position=list(targets.values()))


def _episode_features(
    store: Store,
    episode: Episode,
    streams: dict[str, FeatureSpec],
    anchor: str,
    *,
    retain_values: bool,
) -> dict[str, _FeatureSeries]:
    validate_source_kinds(streams.values())
    decimal_start: _TickTimestamp | None = None
    ordered = list(streams.items())
    if isinstance(store, McapStore):
        if isinstance(episode, _McapEpisode):
            episode = episode.model_copy(update={"start_ts": _TickTimestamp(episode._start_ns)})
        elif math.isfinite(episode.start_ts):
            first, last = _ns_ceil(episode.start_ts), _ns_floor(episode.start_ts)
            # A snapshot can anchor at the earliest tied tick.
            if first == last or (first < last and streams[anchor].source_kind == "snapshot"):
                episode = episode.model_copy(update={"start_ts": _TickTimestamp(first)})
            elif first < last:
                # Keep the fractional held origin unless a recorded snapshot
                # confirms the exact decimal tick before we seed commands.
                numerator, denominator = _decimal_ratio(episode.start_ts)
                tick, remainder = divmod(numerator * _NS_PER_SECOND, denominator)
                if not remainder:
                    decimal_start = _TickTimestamp(tick)
                    ordered.sort(key=lambda item: item[1].source_kind != "snapshot")
    projections: dict[str, dict[str, FeatureSpec]] = {}
    result = {key: _FeatureSeries(spec.source_kind, [], [], []) for key, spec in streams.items()}
    for key, spec in ordered:
        projections.setdefault(spec.stream, {})[key] = spec
    for stream, specs in projections.items():
        source_kind = next(iter(specs.values())).source_kind
        messages = _source_messages(store, episode, stream, source_kind)
        if source_kind == "joint_position_updates":
            messages = _joint_position_updates(messages, episode.start_ts, stream)
        for timestamp, message in messages:
            for key, spec in specs.items():
                series = result[key]
                value = None
                error = None
                try:
                    value = _feature_value(message, key, spec)
                except ValueError as exc:
                    error = str(exc)
                series.timestamps.append(timestamp)
                series.errors.append(error)
                if retain_values and spec.dtype != "video":
                    series.values.append(value)
        if decimal_start is not None and source_kind == "snapshot":
            times = result[next(iter(specs))].timestamps
            pos = bisect.bisect_left(times, decimal_start)
            if pos < len(times) and times[pos] == decimal_start:
                episode = episode.model_copy(update={"start_ts": decimal_start})
                decimal_start = None
    return result


def _frame_errors(frame: _AlignedFrame, features: dict[str, _FeatureSeries]) -> list[str]:
    return [
        f"{error} at dataset timestamp {frame.ts}"
        for key, index in frame.indices.items()
        if (error := features[key].errors[index]) is not None
    ]


def iter_episode_samples(
    store: Store,
    episode: Episode,
    streams: dict[str, FeatureSpec],  # observation ∪ action
    sync: SyncConfig,
    quality: QualityConfig,
    obs_keys: set[str] | None = None,
    action_keys: set[str] | None = None,
) -> Iterator[Sample]:
    """Yield synced (obs, action) Samples for one episode.

    Walks the anchor stream at `sync.rate_hz` between `episode.start_ts` and
    `episode.end_ts`. For each anchor timestamp, picks the nearest sample
    from each configured stream within `sync.tolerance_ms`. Skips frames
    where any required stream lacks a nearby sample.

    `obs_keys` / `action_keys` partition `streams` into observation vs
    action. If omitted, every key is treated as observation (used by
    callers that only need raw aligned data).

    Held joint positions use causal command history, including before the episode.
    In strict mode callers validate every target before iterating. In fill mode,
    a target without a nearby value uses the last value at or before the target
    and marks the frame as filled. Leading targets without a complete causal
    sample are trimmed rather than fabricated.
    """
    if sync.anchor not in streams:
        raise ValueError(f"sync.anchor {sync.anchor!r} not in streams: {sorted(streams)}")

    obs_keys = obs_keys if obs_keys is not None else set(streams)
    action_keys = action_keys if action_keys is not None else set()

    features = _episode_features(store, episode, streams, sync.anchor, retain_values=True)
    plan = _alignment_plan(features, sync, quality)
    video_streams = {spec.stream for spec in streams.values() if spec.dtype == "video"}
    videos = {
        stream: _source_messages(store, episode, stream, "snapshot") for stream in video_streams
    }
    video_indices = dict.fromkeys(video_streams, -1)
    video_messages: dict[str, Any] = {}
    for frame in plan.frames:
        if _frame_errors(frame, features):
            continue
        obs_dict: dict[str, NDArray[Any]] = {}
        act_dict: dict[str, NDArray[Any]] = {}
        for key, spec in streams.items():
            arr: NDArray[Any] | None
            if spec.dtype == "video":
                while video_indices[spec.stream] < frame.indices[key]:
                    _, video_messages[spec.stream] = next(videos[spec.stream])
                    video_indices[spec.stream] += 1
                arr = _feature_value(video_messages[spec.stream], key, spec)
            else:
                arr = features[key].values[frame.indices[key]]
                assert arr is not None
            if key in action_keys:
                act_dict[key] = arr
            elif key in obs_keys:
                obs_dict[key] = arr
        yield Sample(
            ts=frame.ts,
            episode_id=episode.id,
            observation=obs_dict,
            action=act_dict,
            task_label=episode.task_label,
            complementary_info={"is_filled": np.asarray([frame.filled], dtype=np.bool_)},
        )


def _feature_value(msg: Any, key: str, spec: FeatureSpec) -> NDArray[Any]:
    """Resolve and validate one interpreted feature for both inspect and prepare."""
    try:
        value = resolve_field(msg, spec)
    except (AttributeError, KeyError, TypeError, ValueError) as error:
        raise ValueError(f"{key}: cannot resolve {spec.stream}.{spec.field}: {error}") from error
    if tuple(value.shape) != spec.shape:
        raise ValueError(f"{key}: expected shape {spec.shape}, got {tuple(value.shape)}")
    if spec.dtype == "video":
        if not is_image_array(value) or value.dtype != np.uint8:
            raise ValueError(
                f"{key}: video source must be a uint8 image, got {value.dtype} {value.shape}"
            )
    else:
        try:
            value = value.astype(np.dtype(spec.dtype), copy=False)
        except (TypeError, ValueError) as error:
            raise ValueError(f"{key}: cannot convert to {spec.dtype}: {error}") from error
        if np.issubdtype(value.dtype, np.number) and not np.isfinite(value).all():
            raise ValueError(f"{key}: contains non-finite values")
    return value


def inspect_episode_quality(
    store: Store,
    episode: Episode,
    streams: dict[str, FeatureSpec],
    sync: SyncConfig,
    quality: QualityConfig,
) -> EpisodeQualityReport:
    """Validate one saved episode without retaining payloads in memory."""
    report = EpisodeQualityReport(episode_id=episode.id, valid=True, mode=quality.mode)
    if sync.anchor not in streams:
        report.rejection_reasons.append(
            f"sync.anchor {sync.anchor!r} not in features {sorted(streams)}"
        )
        report.valid = False
        return report

    try:
        features = _episode_features(store, episode, streams, sync.anchor, retain_values=False)
    except ValueError as error:
        report.rejection_reasons.append(str(error))
        report.valid = False
        return report
    timestamps = {key: series.timestamps for key, series in features.items()}
    for key, spec in streams.items():
        values = timestamps[key]
        if not values:
            report.rejection_reasons.append(f"{key}: stream {spec.stream!r} has no episode data")

        if spec.dtype == "video":
            if len(values) > 1:
                duration = values[-1] - values[0]
                rate = (len(values) - 1) / duration if duration > 0 else 0.0
                gap_ms = max(b - a for a, b in pairwise(values)) * 1000.0
            else:
                rate = 0.0
                gap_ms = math.inf
            report.source_rates_hz[key] = rate
            report.max_gaps_ms[key] = gap_ms
            if quality.mode == "strict" and rate < sync.rate_hz * quality.min_source_rate_ratio:
                report.rejection_reasons.append(
                    f"{key}: source rate {rate:.2f}Hz is below "
                    f"{sync.rate_hz * quality.min_source_rate_ratio:.2f}Hz"
                )
            if quality.mode == "strict" and gap_ms > quality.max_camera_gap_ms:
                report.rejection_reasons.append(
                    f"{key}: maximum source gap {gap_ms:.1f}ms exceeds "
                    f"{quality.max_camera_gap_ms:.1f}ms"
                )

    plan = _alignment_plan(features, sync, quality)
    report.expected_frames = len(plan.targets)
    reported_frame_error = False
    for frame in plan.frames:
        errors = _frame_errors(frame, features)
        if errors:
            # One failing frame explains the rejection without flooding the CLI.
            if not reported_frame_error:
                report.rejection_reasons.extend(errors)
                reported_frame_error = True
        else:
            report.emitted_frames += 1
            report.filled_frames += frame.filled
    report.max_alignment_error_ms = plan.max_error_s * 1000.0
    if quality.mode == "strict" and plan.first_incomplete is not None:
        report.rejection_reasons.append(
            f"fixed-rate target at {plan.first_incomplete:.6f} has no complete aligned sample"
        )
    if not plan.targets:
        report.rejection_reasons.append("anchor stream has no episode data")
    if not report.emitted_frames:
        report.rejection_reasons.append("episode has no complete output frames")
    report.valid = not report.rejection_reasons
    return report


def get_writer(format_name: str) -> Writer:
    """Lazy-import the format writer's `write` function."""
    if format_name == "lerobot":
        raise ValueError("LeRobot export runs in the isolated runtime; use run_lerobot_dataprep")
    elif format_name == "hdf5":
        from dimos.imitation.dataprep.formats.hdf5.writer import write
    else:
        raise ValueError(f"Unknown format: {format_name!r}")
    return write


def get_inspector(format_name: str) -> Inspector:
    """Lazy-import the format reader's `inspect` function."""
    if format_name == "lerobot":
        from dimos.imitation.dataprep.formats.lerobot.adapter import (
            inspect_lerobot_dataset as inspect,
        )
    elif format_name == "hdf5":
        from dimos.imitation.dataprep.formats.hdf5.reader import inspect
    else:
        raise ValueError(f"Unknown format: {format_name!r}")
    return inspect


def summarize_lengths(lengths: list[int]) -> dict[str, Any]:
    """Min/max/mean of per-episode frame counts + whether they're all equal."""
    if not lengths:
        return {"min": 0, "max": 0, "mean": 0.0, "uniform": True}
    return {
        "min": min(lengths),
        "max": max(lengths),
        "mean": sum(lengths) / len(lengths),
        "uniform": min(lengths) == max(lengths),
    }
