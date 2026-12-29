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
from dataclasses import dataclass, field
from itertools import pairwise
import math
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray

from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.dataprep.schema import (
    CameraMiss,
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


_SOURCE_TIMESTAMP_RESOLUTION_S = 1e-9
_MAX_CAMERA_MISSES = 10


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
    status_stream: Stream[Any, Any] = store.stream(cfg.status_stream)
    events = list(status_stream)  # observations in storage order

    episodes: list[Episode] = []
    pending_start_ts: float | None = None
    pending_label: str | None = None
    counter = 0

    def _commit(end_ts: float, success: bool, label: str | None) -> None:
        nonlocal counter, pending_start_ts, pending_label
        if pending_start_ts is None:
            return
        episodes.append(
            Episode(
                id=f"ep_{counter:06d}",
                start_ts=pending_start_ts,
                end_ts=end_ts,
                task_label=label,
                success=success,
            )
        )
        counter += 1
        pending_start_ts = None
        pending_label = None

    for obs in events:
        ev = obs.data
        if isinstance(ev, String):
            ev = EpisodeStatus.from_json(ev.data)
        last_event = getattr(ev, "last_event", None)
        # MCAP stores all source timestamps as integer nanoseconds. Compare
        # episode boundaries at that same precision, including the final frame.
        ts = round(ev.ts * 1e9) / 1e9 if isinstance(store, McapStore) else ev.ts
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
    camera_misses: list[CameraMiss]
    omitted_camera_misses: int


def _alignment_plan(
    features: dict[str, _FeatureSeries],
    sync: SyncConfig,
    quality: QualityConfig,
    *,
    cameras: dict[str, str] | None = None,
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
        while target <= anchor[-1] + endpoint_tolerance:
            targets.append(target)
            target = anchor[0] + len(targets) * period
    else:
        targets = list(anchor)

    tolerance_ms = min(sync.tolerance_ms, quality.max_alignment_error_ms)
    tolerance_s = tolerance_ms / 1000.0
    misses: list[CameraMiss] = []
    omitted = 0

    def record_miss(key: str, target: float, error_s: float | None) -> None:
        nonlocal omitted
        if not cameras or key not in cameras:
            return
        if len(misses) >= _MAX_CAMERA_MISSES:
            omitted += 1
            return
        misses.append(
            CameraMiss(
                feature=key,
                stream=cameras[key],
                target_ts=target,
                nearest_error_ms=None if error_s is None else error_s * 1000.0,
                tolerance_ms=tolerance_ms,
            )
        )

    frames: list[_AlignedFrame] = []
    first_incomplete: float | None = None
    max_error_s = 0.0
    for target in targets:
        indices: dict[str, int] = {}
        filled = False
        incomplete = False
        for key, values in timestamps.items():
            # After the first failure, only inspect remaining cameras. Preserve
            # the original short circuit for selection and maximum error.
            if incomplete:
                if not cameras:
                    break
                if key not in cameras:
                    continue
            if not values:
                record_miss(key, target, None)
                incomplete = True
                continue
            if features[key].source_kind == "joint_position_updates":
                previous = bisect.bisect_right(values, target) - 1
                if previous < 0:
                    incomplete = True
                    continue
                indices[key] = previous
                continue
            index = bisect.bisect_left(values, target)
            if index == 0:
                nearest = 0
            elif index == len(values):
                nearest = index - 1
            else:
                nearest = (
                    index if values[index] - target < target - values[index - 1] else index - 1
                )
            error = abs(values[nearest] - target)
            if error <= tolerance_s:
                if incomplete:
                    continue
                indices[key] = nearest
                max_error_s = max(max_error_s, error)
                continue
            record_miss(key, target, error)
            if incomplete:
                continue
            previous = bisect.bisect_right(values, target) - 1
            if quality.mode == "fill" and previous >= 0:
                indices[key] = previous
                max_error_s = max(max_error_s, abs(values[previous] - target))
                filled = True
                continue
            max_error_s = max(max_error_s, error)
            incomplete = True
        if len(indices) == len(timestamps):
            frames.append(_AlignedFrame(ts=target, indices=indices, filled=filled))
        elif first_incomplete is None:
            first_incomplete = target
    return _AlignmentPlan(
        targets=targets,
        frames=frames,
        first_incomplete=first_incomplete,
        max_error_s=max_error_s,
        camera_misses=misses,
        omitted_camera_misses=omitted,
    )


@dataclass
class _FeatureSeries:
    source_kind: SourceKind
    timestamps: list[float]
    oldest_command_ts: list[float | None] = field(default_factory=list, init=False)
    values: list[NDArray[Any] | None]
    errors: list[str | None]


def _source_messages(
    store: Store, episode: Episode, stream: str, source_kind: SourceKind
) -> Iterator[tuple[float, Any]]:
    """Read a recorded source once, independently of its feature projections."""
    start = -math.inf if source_kind == "joint_position_updates" else episode.start_ts
    try:
        recorded: Stream[Any, Any] = store.stream(stream)
    except (TypeError, KeyError):
        if stream not in store.list_streams():
            return  # Never recorded, so callers report it like a stream with no messages.
        raise
    source = recorded.time_range(start, episode.end_ts)
    # Release observations as we consume them so inspection does not retain images.
    pending = deque(sorted(source, key=lambda observation: observation.ts))
    while pending:
        observation = pending.popleft()
        yield observation.ts, observation.data


def _joint_position_updates(
    messages: Iterator[tuple[float, Any]],
    start_ts: float,
    stream: str,
    *,
    last_update_ts: dict[str, float] | None = None,
) -> Iterator[tuple[float, JointState]]:
    """Reconstruct targets and, for inspection, track each joint's last update at each yield."""
    targets: dict[str, float] = {}
    seeded = False
    for timestamp, message in messages:
        in_episode = timestamp >= start_ts
        if not seeded and in_episode:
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
        if last_update_ts is not None:
            for name in update:
                last_update_ts[name] = timestamp
        if in_episode:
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
    *,
    retain_values: bool,
) -> dict[str, _FeatureSeries]:
    validate_source_kinds(streams.values())
    projections: dict[str, dict[str, FeatureSpec]] = {}
    result = {key: _FeatureSeries(spec.source_kind, [], [], []) for key, spec in streams.items()}
    for key, spec in streams.items():
        projections.setdefault(spec.stream, {})[key] = spec
    for stream, specs in projections.items():
        source_kind = next(iter(specs.values())).source_kind
        messages = _source_messages(store, episode, stream, source_kind)
        last_update_ts: dict[str, float] | None = None
        if source_kind == "joint_position_updates":
            if not retain_values:
                last_update_ts = {}
            messages = _joint_position_updates(
                messages, episode.start_ts, stream, last_update_ts=last_update_ts
            )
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
                elif last_update_ts is not None:
                    oldest = (
                        min(last_update_ts[name] for name in spec.names) if error is None else None
                    )
                    series.oldest_command_ts.append(oldest)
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

    features = _episode_features(store, episode, streams, retain_values=True)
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
        features = _episode_features(store, episode, streams, retain_values=False)
    except ValueError as error:
        report.rejection_reasons.append(str(error))
        report.valid = False
        return report
    timestamps = {key: series.timestamps for key, series in features.items()}
    command_times = {
        key: series.oldest_command_ts
        for key, series in features.items()
        if series.oldest_command_ts
    }
    cameras: dict[str, str] = {}
    video_keys: dict[str, str] = {}
    for key, spec in streams.items():
        values = timestamps[key]
        if not values:
            report.rejection_reasons.append(f"{key}: stream {spec.stream!r} has no episode data")

        if spec.dtype == "video":
            cameras[key] = spec.stream
            # Projections of one source share timestamps and selected indices.
            video_keys[spec.stream] = key
            if len(values) > 1:
                duration = values[-1] - values[0]
                rate = (len(values) - 1) / duration if duration > 0 else 0.0
                gap_ms = max(b - a for a, b in pairwise(values)) * 1000.0
                report.max_gaps_ms[key] = gap_ms
            else:
                rate = 0.0
                gap_ms = math.inf  # Not in the report, because JSON has no infinity.
            report.source_rates_hz[key] = rate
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

    plan = _alignment_plan(features, sync, quality, cameras=cameras)
    report.camera_misses = plan.camera_misses
    report.omitted_camera_misses = plan.omitted_camera_misses
    report.expected_frames = len(plan.targets)
    report.reused_video_frames = dict.fromkeys(video_keys, 0)
    previous: _AlignedFrame | None = None
    reported_frame_error = False
    for frame in plan.frames:
        errors = _frame_errors(frame, features)
        if errors:
            # One failing frame explains the rejection without flooding the CLI.
            if not reported_frame_error:
                report.rejection_reasons.extend(errors)
                reported_frame_error = True
            continue
        report.emitted_frames += 1
        report.filled_frames += frame.filled

        for key, times in command_times.items():
            oldest = times[frame.indices[key]]
            if oldest is not None:
                age_ms = (frame.ts - oldest) * 1000.0
                report.max_command_age_ms[key] = max(
                    report.max_command_age_ms.get(key, 0.0), age_ms
                )

        selected_times = []
        for stream, key in video_keys.items():
            index = frame.indices[key]
            selected_times.append(timestamps[key][index])
            if previous is not None and previous.indices[key] == index:
                report.reused_video_frames[stream] += 1
        previous = frame
        if len(selected_times) > 1:
            spread_ms = (max(selected_times) - min(selected_times)) * 1000.0
            if report.max_camera_spread_ms is None or spread_ms > report.max_camera_spread_ms:
                report.max_camera_spread_ms = spread_ms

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
