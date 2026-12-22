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
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from fractions import Fraction
from itertools import pairwise
import math
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray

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
_SOURCE_TIMESTAMP_RESOLUTION_S = 1e-9


class _TickTimestamp(float):
    """An MCAP timestamp in float seconds that also carries its exact nanosecond tick.

    About 240 ticks share one float at epoch scale. Compare two MCAP timestamps
    by tick, but keep ordinary seconds semantics for comparisons with floats.
    The tick is fractional only when a held anchor starts between two ticks.
    """

    __slots__ = ("tick_ns",)
    tick_ns: int | Fraction

    def __new__(cls, tick_ns: int | Fraction) -> _TickTimestamp:
        value = super().__new__(cls, tick_ns / _NS_PER_SECOND)
        value.tick_ns = tick_ns
        return value

    def __reduce__(self) -> tuple[Any, ...]:
        return type(self), (self.tick_ns,)  # copy and pickle from the tick, not the float

    def __lt__(self, other: float) -> bool:
        if isinstance(other, _TickTimestamp):
            return self.tick_ns < other.tick_ns
        return super().__lt__(other)

    def __le__(self, other: float) -> bool:
        if isinstance(other, _TickTimestamp):
            return self.tick_ns <= other.tick_ns
        return super().__le__(other)

    def __gt__(self, other: float) -> bool:
        if isinstance(other, _TickTimestamp):
            return self.tick_ns > other.tick_ns
        return super().__gt__(other)

    def __ge__(self, other: float) -> bool:
        if isinstance(other, _TickTimestamp):
            return self.tick_ns >= other.tick_ns
        return super().__ge__(other)

    def __eq__(self, other: object) -> bool:
        if isinstance(other, _TickTimestamp):
            return self.tick_ns == other.tick_ns
        return super().__eq__(other)

    def __ne__(self, other: object) -> bool:
        if isinstance(other, _TickTimestamp):
            return self.tick_ns != other.tick_ns
        return super().__ne__(other)

    __hash__ = float.__hash__

    def __sub__(self, other: float) -> float:
        if isinstance(other, _TickTimestamp):
            return float((self.tick_ns - other.tick_ns) / _NS_PER_SECOND)
        return super().__sub__(other)


def _exact(timestamp: float) -> float | Fraction:
    """The number to compare: an MCAP tick in nanoseconds, or another store's float seconds."""
    return timestamp.tick_ns if isinstance(timestamp, _TickTimestamp) else timestamp


def _ns_ceil(timestamp: float) -> int:
    """First MCAP tick at ``timestamp``, or whose public float is at least ``timestamp``."""
    if isinstance(timestamp, _TickTimestamp):
        return math.ceil(timestamp.tick_ns)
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
    """Last MCAP tick at ``timestamp``, or before the next representable float."""
    if isinstance(timestamp, _TickTimestamp):
        return math.floor(timestamp.tick_ns)
    return _ns_ceil(math.nextafter(timestamp, math.inf)) - 1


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


def _status_timestamp(
    event_ts: float, wire_tick: int, *, uses_publish_time: bool
) -> _TickTimestamp:
    """The exact MCAP tick of a status event's JSON time."""
    # Some recorders scaled seconds to nanoseconds in floating point. Follow the wire if so.
    scaled = event_ts * _NS_PER_SECOND
    if uses_publish_time and math.isfinite(scaled) and wire_tick == round(scaled):
        return _TickTimestamp(wire_tick)
    return _TickTimestamp(round(Fraction(event_ts) * _NS_PER_SECOND))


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
    pending_label: str | None = None
    counter = 0

    def _commit(end_ts: float, success: bool, label: str | None) -> None:
        nonlocal counter, pending_start_ts, pending_label
        if pending_start_ts is None:
            return
        episode = Episode(
            id=f"ep_{counter:06d}",
            start_ts=pending_start_ts,
            end_ts=end_ts,
            task_label=label,
            success=success,
        )
        if isinstance(end_ts, _TickTimestamp):
            # Validation keeps only the floats, so put the exact ticks back.
            episode = episode.model_copy(update={"start_ts": pending_start_ts, "end_ts": end_ts})
        episodes.append(episode)
        counter += 1
        pending_start_ts = None
        pending_label = None

    for wire_tick, obs in events_with_ticks:
        ev = obs.data
        if isinstance(ev, String):
            ev = EpisodeStatus.from_json(ev.data)
        last_event = getattr(ev, "last_event", None)
        ts = ev.ts
        if wire_tick is not None and math.isfinite(ts):
            ts = _status_timestamp(ts, wire_tick, uses_publish_time=uses_publish_time)
        label = getattr(ev, "task_label", None)

        if last_event == "start":
            # Auto-commit any prior pending episode (success=True per state-machine spec).
            _commit(ts, success=True, label=pending_label)
            # The JSON document carries the button press time; reception time
            # must never shift an episode boundary.
            pending_start_ts = ts
            pending_label = label
        elif last_event == "save":
            _commit(ts, success=True, label=pending_label or label)
        elif last_event == "discard":
            _commit(ts, success=False, label=pending_label or label)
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
        period = 1.0 / sync.rate_hz
        targets: list[float] = []
        target = anchor[0]
        # Stamped messages round to nanoseconds; float epoch timestamps can be coarser.
        endpoint_tolerance = max(_SOURCE_TIMESTAMP_RESOLUTION_S, math.ulp(anchor[-1]))
        # Stepping from or to an infinite bound, which explicit ranges allow, would never end.
        while -math.inf < target <= anchor[-1] + endpoint_tolerance < math.inf:
            targets.append(target)
            target = anchor[0] + len(targets) * period
    else:
        targets = list(anchor)

    tolerance_ms = min(sync.tolerance_ms, quality.max_alignment_error_ms)
    times: dict[str, list[Any]] = dict(timestamps)
    points: Iterable[Any] = targets
    tolerance = tolerance_ms / 1000.0
    units_per_second = 1
    if sync.rate_hz > 0 and targets and isinstance(anchor[0], _TickTimestamp):
        # Align MCAP ticks as integers, in fractions of a nanosecond that hold both the
        # first target and the period exactly. Epoch floats would merge neighboring ticks.
        origin_ns = anchor[0].tick_ns
        period_ns = _NS_PER_SECOND / Fraction(str(sync.rate_hz))
        scale = math.lcm(origin_ns.denominator, period_ns.denominator)
        times = {key: [_exact(ts) * scale for ts in values] for key, values in timestamps.items()}
        first, step = int(origin_ns * scale), int(period_ns * scale)
        points = range(first, first + step * len(targets), step)
        if math.isfinite(tolerance_ms):
            tolerance = math.floor(Fraction(str(tolerance_ms)) * 1_000_000 * scale)
        units_per_second = _NS_PER_SECOND * scale

    frames: list[_AlignedFrame] = []
    first_incomplete: float | None = None
    max_error: Any = 0
    for target, point in zip(targets, points, strict=True):
        indices: dict[str, int] = {}
        filled = False
        for key, values in times.items():
            if not values:
                break
            if features[key].source_kind == "joint_position_updates":
                previous = bisect.bisect_right(values, point) - 1
                if previous < 0:
                    break
                indices[key] = previous
                continue
            index = bisect.bisect_left(values, point)
            if index == 0:
                nearest = 0
            elif index == len(values):
                nearest = index - 1
            else:
                nearest = index if values[index] - point < point - values[index - 1] else index - 1
            error = abs(values[nearest] - point)
            if error <= tolerance:
                indices[key] = nearest
                max_error = max(max_error, error)
                continue
            previous = bisect.bisect_right(values, point) - 1
            if quality.mode == "fill" and previous >= 0:
                indices[key] = previous
                max_error = max(max_error, abs(values[previous] - point))
                filled = True
                continue
            max_error = max(max_error, error)
            break
        if len(indices) == len(times):
            frames.append(_AlignedFrame(ts=target, indices=indices, filled=filled))
        elif first_incomplete is None:
            first_incomplete = target
    return _AlignmentPlan(
        targets=targets,
        frames=frames,
        first_incomplete=first_incomplete,
        max_error_s=max_error / units_per_second,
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
    rows: Iterable[tuple[float, Any]]
    if isinstance(store, McapStore):
        if math.isnan(start) or math.isnan(episode.end_ts):
            return
        ticks = store._stream_with_ticks(stream, _ns_ceil(start), _ns_floor(episode.end_ts))
        rows = ((_TickTimestamp(tick), observation) for tick, observation in ticks)
    else:
        source: Stream[Any, Any] = store.stream(stream).time_range(start, episode.end_ts)
        rows = ((observation.ts, observation) for observation in source)
    # Release observations as we consume them so inspection does not retain images.
    pending = deque(sorted(rows, key=lambda row: _exact(row[0])))
    while pending:
        timestamp, observation = pending.popleft()
        yield timestamp, observation.data


def _joint_position_updates(
    messages: Iterator[tuple[float, Any]], start_ts: float, stream: str
) -> Iterator[tuple[float, JointState]]:
    """Reconstruct effective targets; omitted joints retain their last command."""
    targets: dict[str, float] = {}
    seeded = False
    start = _exact(start_ts)
    for timestamp, message in messages:
        if not seeded and _exact(timestamp) >= start:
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
        if _exact(timestamp) >= start:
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
    ordered = list(streams.items())
    # Only MCAP rows carry ticks. An episode extracted from one may be read from another store.
    start_ts = episode.start_ts if isinstance(store, McapStore) else float(episode.start_ts)
    decimal_ns: Fraction | None = None
    if isinstance(store, McapStore) and math.isfinite(start_ts):
        first, last = _ns_ceil(start_ts), _ns_floor(start_ts)
        if first == last or streams[anchor].source_kind == "snapshot":
            start_ts = _TickTimestamp(first)
        else:
            # Several ticks or none share this float, and a held anchor starts the timeline
            # right here. Use the float's exact value, unless a snapshot was recorded at the
            # tick that its decimal text names. Read snapshots first to find out.
            decimal_ns = Fraction(str(start_ts)) * _NS_PER_SECOND
            start_ts = _TickTimestamp(Fraction(start_ts) * _NS_PER_SECOND)
            ordered.sort(key=lambda item: item[1].source_kind != "snapshot")
    projections: dict[str, dict[str, FeatureSpec]] = {}
    result = {key: _FeatureSeries(spec.source_kind, [], [], []) for key, spec in streams.items()}
    for key, spec in ordered:
        projections.setdefault(spec.stream, {})[key] = spec
    for stream, specs in projections.items():
        source_kind = next(iter(specs.values())).source_kind
        messages = _source_messages(store, episode, stream, source_kind)
        if source_kind == "joint_position_updates":
            messages = _joint_position_updates(messages, start_ts, stream)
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
        if decimal_ns is not None and source_kind == "snapshot":
            if any(_exact(ts) == decimal_ns for ts in result[next(iter(specs))].timestamps):
                start_ts = _TickTimestamp(decimal_ns)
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
