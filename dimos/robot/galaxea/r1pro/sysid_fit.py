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

"""Offline R1 Pro system identification; no ROS or robot connection required."""

from __future__ import annotations

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field
from itertools import pairwise
import json
import math
from pathlib import Path
import struct
from typing import Any

from mcap.exceptions import McapError
from mcap.reader import make_reader
import numpy as np
from scipy.optimize import least_squares
from zstandard import ZstdError

from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.robot.galaxea.r1pro.config import R1PRO_BODY_AXES
from dimos.robot.galaxea.r1pro.joints import UPPER_BODY_JOINTS, coordinator_name

NS = 1_000_000_000
TICK_S = 0.02
RUN_GAP_S = 0.25
BASE_TX = "/motion_target/target_speed_chassis"
BASE_RX = "/motion_control/chassis_speed"
PARTS = {"torso": (0, 4), "arm_left": (4, 11), "arm_right": (11, 18)}
UPPER_NAMES = tuple(map(coordinator_name, UPPER_BODY_JOINTS))
TARGETS = {"torso-j2": 1, "shoulder": 4, "elbow": 7, "wrist": 9}
BASE_AXES = ("vx", "vy", "wz")
POSES = {"zero": {}, "arms-forward": {4: -0.95, 11: -0.95}, "torso-bent": {1: 0.20}}
DIAGNOSTICS = "r1pro_diagnostics"
FALLBACK_TYPES: dict[str, type[JointState | Odometry | Imu]] = {
    "joint_state": JointState,
    "odometry": Odometry,
    "imu_chassis": Imu,
    "imu_torso": Imu,
}
STREAM_TYPES: dict[str, type[String | JointState | Odometry | Imu]] = {
    DIAGNOSTICS: String,
    **FALLBACK_TYPES,
    "r1pro_position_command": JointState,
    "r1pro_velocity_command": JointState,
}
FEEDBACK_TOPICS = {BASE_RX, *(f"/hdas/feedback_{part}" for part in PARTS)}


@dataclass(frozen=True)
class Event:
    direction: str
    topic: str
    monotonic_ns: int
    unix_ns: int
    header_ns: int | None
    seq: int
    values: dict[str, Any]

    @property
    def age_ms(self) -> float | None:
        if self.header_ns is None:
            return None
        return (self.unix_ns - self.header_ns) / 1e6


@dataclass(frozen=True)
class DecodedSample:
    log_time_ns: int
    publish_time_ns: int
    message: JointState | Odometry | Imu


@dataclass
class Recording:
    events: list[Event] = field(default_factory=list)
    fallback: dict[str, list[DecodedSample]] = field(default_factory=lambda: defaultdict(list))
    channel_counts: Counter[str] = field(default_factory=Counter)
    decoded_counts: Counter[str] = field(default_factory=Counter)
    corrupt_counts: Counter[str] = field(default_factory=Counter)
    warnings: list[str] = field(default_factory=list)
    is_mcap: bool = False


@dataclass(frozen=True)
class Window:
    """Bounds in seconds from the first diagnostic event; end is exclusive."""

    start_s: float
    end_s: float

    def __post_init__(self) -> None:
        if not (math.isfinite(self.end_s) and 0 <= self.start_s < self.end_s):
            raise ValueError("window must satisfy 0 <= START < END < infinity")


def _vector(value: Any, size: int) -> list[float]:
    if (
        not isinstance(value, list)
        or len(value) != size
        or not all(type(x) in (float, int) and math.isfinite(x) for x in value)
    ):
        raise ValueError(f"expected {size} finite values")
    return value


def _twist(fields: dict[str, Any]) -> tuple[float, float, float]:
    x, y, _ = _vector(fields["linear"], 3)
    return x, y, _vector(fields["angular"], 3)[2]


def _event(value: dict[str, Any]) -> Event:
    if not isinstance(value, dict) or type(value.get("schema")) is not int or value["schema"] != 1:
        raise ValueError("expected a v1 diagnostic event")
    direction, topic, fields = value["direction"], value["topic"], value["values"]
    if direction not in ("tx", "rx") or not isinstance(topic, str) or not isinstance(fields, dict):
        raise ValueError("invalid diagnostic direction, topic or values")
    mono, unix, seq, header = (
        value[key] for key in ("monotonic_ns", "unix_ns", "seq", "header_ns")
    )
    if any(type(x) is not int or not 0 <= x < 2**63 for x in (mono, unix, seq)) or (
        header is not None and type(header) is not int
    ):
        raise ValueError("invalid diagnostic clocks or sequence")
    if topic in (BASE_TX, BASE_RX):
        _twist(fields)
    for part, (lo, hi) in PARTS.items():
        if topic in (f"/motion_target/target_joint_state_{part}", f"/hdas/feedback_{part}"):
            _vector(fields["position"], hi - lo)
    return Event(direction, topic, mono, unix, header, seq, fields)


def _read_mcap(path: Path, recording: Recording) -> None:
    # Rust CLI writes stream.name (not the Zenoh key), schema ID 0 and LCM
    # bytes, including the fingerprint. Never import a class named by the file.
    with path.open("rb") as source:
        try:
            reader = make_reader(source, validate_crcs=True)
            for _, channel, msg in reader.iter_messages(log_time_order=False):
                recording.channel_counts[channel.topic] += 1
                name = channel.topic.strip("/")
                kind = STREAM_TYPES.get(name)
                if kind is None:
                    continue
                try:
                    payload_type = channel.metadata.get("dimos.payload_type")
                    if channel.message_encoding != "lcm" or (
                        payload_type and payload_type != f"{kind.__module__}.{kind.__qualname__}"
                    ):
                        raise ValueError("unexpected MCAP encoding or payload type")
                    decoded = kind.lcm_decode(msg.data)
                    if isinstance(decoded, String):
                        recording.events.append(_event(json.loads(decoded.data)))
                    elif name in FALLBACK_TYPES:
                        recording.fallback[name].append(
                            DecodedSample(msg.log_time, msg.publish_time, decoded)
                        )
                    recording.decoded_counts[name] += 1
                except (
                    ValueError,
                    TypeError,
                    KeyError,
                    AssertionError,
                    struct.error,
                    IndexError,
                    OverflowError,
                ):
                    recording.corrupt_counts[name] += 1
        except (
            McapError,
            EOFError,
            ValueError,
            struct.error,
            RuntimeError,
            ZstdError,
            KeyError,
        ) as exc:
            recording.warnings.append(
                f"MCAP read failed ({type(exc).__name__}): {exc}; results may be partial"
            )


def read_recording(path: str | Path) -> Recording:
    """Read Rust CLI MCAP or one diagnostic v1 JSON object per JSONL line."""
    path = Path(path)
    recording = Recording(is_mcap=path.suffix.lower() == ".mcap")
    if recording.is_mcap:
        _read_mcap(path, recording)
    elif path.suffix.lower() == ".jsonl":
        with path.open("rb") as source:
            for line in source:
                if not line.strip():
                    continue
                recording.channel_counts[DIAGNOSTICS] += 1
                try:
                    recording.events.append(_event(json.loads(line)))
                except (ValueError, KeyError, TypeError, OverflowError):
                    recording.corrupt_counts[DIAGNOSTICS] += 1
                else:
                    recording.decoded_counts[DIAGNOSTICS] += 1
    else:
        raise ValueError("expected .mcap or .jsonl input")
    recording.events.sort(key=lambda event: (event.monotonic_ns, event.seq))
    for samples in recording.fallback.values():
        samples.sort(key=lambda sample: sample.log_time_ns)
    return recording


def _stats(values: Iterable[float]) -> dict[str, Any] | None:
    a = np.array(list(values), dtype=float)
    if not len(a):
        return None
    return {
        "count": len(a),
        "min": float(a.min()),
        "p05": float(np.percentile(a, 5)),
        "median": float(np.median(a)),
        "p95": float(np.percentile(a, 95)),
        "max": float(a.max()),
        "mean": float(a.mean()),
        "std": float(a.std()),
    }


def _cadence(stamps: Sequence[int]) -> dict[str, Any]:
    delta = [(b - a) / 1e6 for a, b in pairwise(stamps)]
    active = [d for d in delta if 0 < d <= RUN_GAP_S * 1000]
    return {
        "hz": 1000 / float(np.mean(active)) if active else None,
        "jitter_ms": float(np.std(active)) if active else None,
        "active_period_ms": _stats(active),
        "all_period_ms": _stats(delta),
        "long_gaps": sum(d > RUN_GAP_S * 1000 for d in delta),
        "duplicate_times": delta.count(0),
    }


def audit_recording(recording: Recording) -> dict[str, Any]:
    """Audit capture quality independently of model fitting."""
    warnings = list(recording.warnings)
    for name, count in sorted(recording.corrupt_counts.items()):
        warnings.append(f"{name}: {count} corrupt or unsupported record(s) skipped")
    expected = (DIAGNOSTICS, *FALLBACK_TYPES) if recording.is_mcap else (DIAGNOSTICS,)
    for name in expected:
        if not recording.decoded_counts[name]:
            warnings.append(f"{name}: missing usable stream")
    groups = defaultdict(list)
    for event in recording.events:
        groups[(event.direction, event.topic)].append(event)
    if not any(direction == "tx" for direction, _ in groups):
        warnings.append("No raw TX diagnostics; trial identification and fitting unavailable")
    if recording.events:
        for name in sorted(FEEDBACK_TOPICS):
            if ("rx", name) not in groups:
                warnings.append(f"Raw RX {name} missing; any fallback has different timing")

    seq_counts = Counter(event.seq for event in recording.events)
    gaps = [(a + 1, b - 1) for a, b in pairwise(sorted(seq_counts)) if b > a + 1]
    duplicates = sum(n - 1 for n in seq_counts.values())
    if gaps:
        warnings.append("Diagnostic seq gaps: records dropped or not captured")
    if duplicates:
        warnings.append("Duplicate diagnostic seq values: check for multiple tap sessions")
    streams = {}
    for (direction, topic), events in sorted(groups.items()):
        ages = [age for e in events if (age := e.age_ms) is not None]
        future = sum(age < -10 for age in ages)
        stale = sum(age > 150 for age in ages)
        if future or stale:
            warnings.append(f"{direction} {topic}: {future} future / {stale} stale header stamp(s)")
        streams[f"{direction} {topic}"] = {
            "count": len(events),
            **_cadence([e.monotonic_ns for e in events]),
            "header_age_ms": _stats(ages),
            "header_missing": len(events) - len(ages),
            "future_headers": future,
            "stale_headers": stale,
        }
    return {
        "channel_counts": dict(recording.channel_counts),
        "decoded_counts": dict(recording.decoded_counts),
        "corrupt_counts": dict(recording.corrupt_counts),
        "raw_streams": streams,
        "seq_gaps": [{"first": a, "last": b} for a, b in gaps],
        "seq_missing": sum(b - a + 1 for a, b in gaps),
        "seq_duplicates": duplicates,
        "fallback_streams": {
            name: {"count": len(samples), **_cadence([s.log_time_ns for s in samples])}
            for name, samples in recording.fallback.items()
        },
        "warnings": warnings,
    }


@dataclass(frozen=True)
class _Sample:
    t: float
    value: float
    effort: float | None = None
    age_ms: float | None = None
    speed_limit: float | None = None


@dataclass(frozen=True)
class _Signal:
    tx: list[_Sample]
    rx: list[_Sample]
    rx_source: str


def _at(values: Any, idx: int) -> float | None:
    if idx < len(values) and type(values[idx]) in (int, float) and math.isfinite(values[idx]):
        return float(values[idx])
    return None


def _twist_axis(odom: Odometry, idx: int) -> float:
    return (odom.twist.linear.x, odom.twist.linear.y, odom.twist.angular.z)[idx]


def _signals(recording: Recording, origin: int) -> dict[str, _Signal]:
    groups = defaultdict(list)
    for e in recording.events:
        groups[(e.direction, e.topic)].append(e)
    # Recorder reception is only a proxy for the raw callback. Map it into
    # the diagnostic clock domain via a nearby paired wall/monotonic stamp.
    unix_events = sorted(recording.events, key=lambda e: e.unix_ns)
    wall = np.array([e.unix_ns for e in unix_events], dtype=np.int64)
    signals = {}
    for axis, joint in [(a, None) for a in BASE_AXES] + [(j, i) for i, j in enumerate(UPPER_NAMES)]:
        if joint is None:
            tx_topic, rx_topic = BASE_TX, BASE_RX
            idx = BASE_AXES.index(axis)
            name = R1PRO_BODY_AXES[idx]
        else:
            part, lo = next((part, lo) for part, (lo, hi) in PARTS.items() if lo <= joint < hi)
            tx_topic, rx_topic = (
                f"/motion_target/target_joint_state_{part}",
                f"/hdas/feedback_{part}",
            )
            idx, name = joint - lo, axis
        tx: list[_Sample] = []
        rx: list[_Sample] = []
        for direction, topic, samples in (("tx", tx_topic, tx), ("rx", rx_topic, rx)):
            for e in groups[(direction, topic)]:
                fields = e.values
                samples.append(
                    _Sample(
                        (e.monotonic_ns - origin) / NS,
                        _twist(fields)[idx] if joint is None else fields["position"][idx],
                        _at(fields.get("effort", []), idx)
                        if isinstance(fields.get("effort"), list)
                        else None,
                        e.age_ms,
                        _at(fields.get("velocity", []), idx)
                        if isinstance(fields.get("velocity"), list)
                        else None,
                    )
                )
        source = "raw_rx"
        if not rx and len(wall):
            for fallback in ("odometry", "joint_state") if joint is None else ("joint_state",):
                for sample in recording.fallback.get(fallback, []):
                    msg = sample.message
                    effort = None
                    value: float | None
                    if isinstance(msg, Odometry):
                        value = _twist_axis(msg, idx)
                    elif isinstance(msg, JointState) and name in msg.name:
                        k = list(msg.name).index(name)
                        value = _at(msg.velocity if joint is None else msg.position, k)
                        effort = _at(msg.effort, k)
                    else:
                        continue
                    if value is None or not math.isfinite(value):
                        continue
                    pos = int(np.searchsorted(wall, sample.log_time_ns))
                    nearest = min(
                        unix_events[max(0, pos - 1) : pos + 1],
                        key=lambda e: abs(e.unix_ns - sample.log_time_ns),
                    )
                    if abs(nearest.unix_ns - sample.log_time_ns) > NS:
                        continue
                    t = (sample.log_time_ns - nearest.unix_ns + nearest.monotonic_ns - origin) / NS
                    rx.append(_Sample(t, value, effort))
                if rx:
                    source = f"{fallback}_recorder_clock"
                    break
        # Equal stamps cannot be interpolated. Keep the final sample at each stamp.
        signals[axis] = _Signal(
            sorted({s.t: s for s in tx}.values(), key=lambda s: s.t),
            sorted({s.t: s for s in rx}.values(), key=lambda s: s.t),
            source if rx else "missing",
        )
    return signals


def _slice(samples: list[_Sample], start: float, end: float) -> list[_Sample]:
    lo = bisect_left(samples, start, key=lambda s: s.t)
    hi = bisect_left(samples, end, lo=lo, key=lambda s: s.t)
    return samples[lo:hi]


def _runs(samples: list[_Sample]) -> Iterable[list[_Sample]]:
    start = 0
    for i in range(1, len(samples)):
        if samples[i].t - samples[i - 1].t > RUN_GAP_S:
            yield samples[start:i]
            start = i
    if samples:
        yield samples[start:]


def _pose_at(signals: dict[str, _Signal], t: float) -> str | None:
    value = []
    for joint in UPPER_NAMES:
        near = _slice(signals[joint].tx, t - 0.10, t + 0.10)
        if not near:
            return None
        value.append(min(near, key=lambda s: abs(s.t - t)).value)
    for pose, targets in POSES.items():
        if max(abs(q - targets.get(i, 0.0)) for i, q in enumerate(value)) < 0.005:
            return pose
    return None


def _upper_holds(signals: dict[str, _Signal], start: float, end: float) -> list[dict[str, Any]]:
    # Detect command changes on *all* 18 joints; one stationary joint is not a pose.
    changes: list[float] = []
    for joint in UPPER_NAMES:
        tx = _slice(signals[joint].tx, start, end)
        changes.extend(b.t for a, b in pairwise(tx) if abs(b.value - a.value) > 1e-6)
    edges = [start, *sorted(set(changes)), end]
    result = []
    for a, b in pairwise(edges):
        if b - a >= 2.0 and (pose := _pose_at(signals, b - 0.5)) is not None:
            result.append({"kind": "gravity_hold", "pose": pose, "start_s": a, "end_s": b})
    return result


def _step_edges(tx: list[_Sample], baseline: float, minimum: float) -> list[int]:
    u = np.array([baseline, *(s.value for s in tx)])
    return [int(i) for i in np.flatnonzero(np.abs(np.diff(u)) >= minimum)]


def _upper_excited(signal: _Signal, start: float, end: float) -> bool:
    tx = _slice(signal.tx, start, end)
    if len(tx) < 5:
        return False
    # An abrupt change or an oscillating command; exclude one-way pose ramps.
    changes = np.diff([sample.value for sample in tx])
    if np.max(np.abs(changes)) >= 0.025:
        return True
    moving = changes[np.abs(changes) > 1e-5]
    if len(moving) and np.count_nonzero(np.diff(np.sign(moving))) >= 4:
        return True
    # The first command can already be the step on the live task. Don't
    # interpret a subsequent measured hold or slew as that first command.
    before = _baseline(signal, tx[0].t)
    prior = _slice(signal.tx, start - 0.22, start)
    return bool(
        not len(moving)
        and (
            (prior and abs(prior[-1].value - tx[0].value) >= 0.025)
            or (not prior and before and abs(before[0] - tx[0].value) >= 0.025)
        )
    )


def _motion_windows(signals: dict[str, _Signal], windows: Sequence[Window]) -> list[dict[str, Any]]:
    result = []
    for window in windows:
        a, b = window.start_s, window.end_s
        base = _slice(signals["vx"].tx, a, b)
        # All three chassis fields are carried in every TwistStamped.
        active_times = {
            s.t for axis in BASE_AXES for s in _slice(signals[axis].tx, a, b) if abs(s.value) > 1e-5
        }
        for run in _runs(base):
            start = None
            for s in run:
                if s.t in active_times:
                    if start is None:
                        start = s.t
                elif start is not None:
                    result.append(
                        {"kind": "chassis", "start_s": start, "end_s": s.t, "return_to_zero": True}
                    )
                    start = None
            if start is not None:
                result.append(
                    {
                        "kind": "chassis",
                        "start_s": start,
                        "end_s": run[-1].t + 1e-6,
                        "return_to_zero": False,
                    }
                )
        upper_tx = sorted(
            {
                s.t: s
                for axis in TARGETS.values()
                for s in _slice(signals[UPPER_NAMES[axis]].tx, a, b)
            }.values(),
            key=lambda s: s.t,
        )
        for run in _runs(upper_tx):
            start, end = run[0].t, run[-1].t + 1e-6
            if end - start < 0.15:
                continue
            holds = _upper_holds(signals, start, end)
            result.extend(holds)
            # Preserve excitation between stable holds rather than treating a
            # continuous command run as entirely a pose trial.
            moving = zip(
                [start, *(h["end_s"] for h in holds)],
                [*(h["start_s"] for h in holds), end],
                strict=True,
            )
            for lo, hi in moving:
                if hi - lo < 0.15:
                    continue
                axes = [
                    label
                    for label, i in TARGETS.items()
                    if _upper_excited(signals[UPPER_NAMES[i]], lo, hi)
                ]
                if axes:
                    result.append({"kind": "upper_body", "start_s": lo, "end_s": hi, "axes": axes})
    return sorted(result, key=lambda segment: segment["start_s"])


def _xy(samples: list[_Sample]) -> tuple[np.ndarray, np.ndarray]:
    return np.array([s.t for s in samples]), np.array([s.value for s in samples])


def _delay_units(seconds: float) -> dict[str, float]:
    return {"ms": float(seconds * 1000), "ticks_50hz": float(seconds / TICK_S)}


def _xcorr(
    tx: list[_Sample], rx: list[_Sample], start: float, end: float, baseline: float
) -> dict[str, Any] | None:
    """Correlate the command and response derivatives over causal lags."""
    rt, y = _xy(rx)
    tt, u = _xy(tx)
    dt = max(float(np.median(np.diff(rt))), 0.001)
    # Center a differencing bin on the first input edge. A floating point
    # grid landing just before a TX stamp otherwise shifts the lag by a bin.
    lo, hi = max(rt[0], start - 0.12), min(rt[-1], end)
    first = math.ceil((lo - start) / dt + 0.5)
    last = math.floor((hi - start) / dt + 0.5)
    grid = start + (np.arange(first, last + 1) - 0.5) * dt
    if len(grid) < 12:
        return None
    idx = np.searchsorted(tt, grid, side="right") - 1
    du = np.diff(np.where(idx < 0, baseline, u[idx]))
    dy = np.diff(np.interp(grid, rt, y))
    scores = []
    for offset in range(min(len(du) // 3, round(0.35 / dt)) + 1):
        a, b = du[: len(du) - offset], dy[offset:]
        a, b = a - a.mean(), b - b.mean()
        norm = np.linalg.norm(a) * np.linalg.norm(b)
        scores.append(float(np.dot(a, b) / norm) if norm > 1e-12 else 0.0)
    best = int(np.argmax(scores))
    if scores[best] < 0.12:
        return None
    lag = float(best)
    if 0 < best < len(scores) - 1:
        left, peak, right = scores[best - 1 : best + 2]
        if 2 * peak > left + right:
            lag += 0.5 * (right - left) / (2 * peak - left - right)
    return {**_delay_units(dt * lag), "coefficient": scores[best], "grid_ms": dt * 1000}


def _step_onset(
    rx: list[_Sample], start: float, baseline: float, delta: float, noise: float
) -> dict[str, Any] | None:
    # A sustained threshold crossing is observable onset, not pure dead time.
    threshold = max(0.002 * abs(delta), 5 * noise, 0.0002)
    sign = math.copysign(1, delta)
    for i in range(len(rx) - 1):
        sample = rx[i]
        if sample.t < start or sample.t > start + 0.60:
            continue
        v = sign * (sample.value - baseline)
        if v < threshold or sign * (rx[i + 1].value - baseline) < threshold:
            continue
        if i == 0:
            return None  # no bracket for an onset
        prev = rx[i - 1]
        v0 = sign * (prev.value - baseline)
        if v0 >= threshold:
            return None  # movement already in progress at TX
        frac = (threshold - v0) / (v - v0)
        onset = max(start, prev.t + frac * (sample.t - prev.t))
        result = {
            "tx_to_callback_onset": _delay_units(onset - start),
            "threshold": threshold,
            "rx_bracket_ms": (sample.t - prev.t) * 1000,
        }
        age0, age1 = prev.age_ms, sample.age_ms
        if age0 is not None and age1 is not None and 0 <= age0 <= 150 and 0 <= age1 <= 150:
            age = (age0 + frac * (age1 - age0)) / 1000
            result["rx_header_to_callback_proxy"] = _delay_units(age)
            result["tx_to_source_onset_proxy"] = _delay_units(onset - start - age)
        return result
    return None


def _second_step(t: np.ndarray, wn: float, zeta: float) -> np.ndarray:
    if zeta < 1 - 1e-5:
        beta = math.sqrt(1 - zeta**2)
        phase = wn * beta * t
        return 1 - np.exp(-zeta * wn * t) * (np.cos(phase) + zeta / beta * np.sin(phase))
    if zeta > 1 + 1e-5:
        beta = math.sqrt(zeta**2 - 1)
        slow, fast = wn * (zeta - beta), wn * (zeta + beta)
        return 1 - (fast * np.exp(-slow * t) - slow * np.exp(-fast * t)) / (fast - slow)
    return 1 - np.exp(-wn * t) * (1 + wn * t)


def _response_fit(
    tx: list[_Sample], rx: list[_Sample], baseline: float, *, upper: bool
) -> dict[str, Any] | None:
    tt, u = _xy(tx)
    rt, y = _xy(rx)
    increments = np.diff(u, prepend=baseline)
    changed = np.abs(increments) > 1e-10
    if not changed.any() or len(rx) < 12 or np.ptp(y) < 1e-4:
        return None
    # Superpose exact continuous step responses to the zero-order-held input.
    # Use actual RX times; no interpolation is necessary for model fitting.
    offset = rt[:, None] - tt[changed]
    increments = increments[changed]
    yscale = float(np.ptp(y))

    def residual(p: np.ndarray) -> np.ndarray:
        elapsed = np.maximum(0, offset - p[0])
        response = _second_step(elapsed, p[3], p[4]) if upper else -np.expm1(-elapsed / p[3])
        return np.asarray((p[1] + p[2] * np.sum(response * increments, axis=1) - y) / yscale)

    pad = max(yscale, 0.01)
    lower = [0, float(y.min()) - pad, 0.01, 0.5 if upper else 0.005]
    upper_bounds = [0.35, float(y.max()) + pad, 4.0, 150 if upper else 4.0]
    if upper:
        lower.append(0.06)
        upper_bounds.append(3.0)
    pre = y[rt < tt[changed][0]]
    y0 = float(np.median(pre)) if len(pre) else float(y[0])
    best = min(
        (
            least_squares(
                residual,
                [delay, y0, 1.0, *([wn, 0.7] if upper else [0.15])],
                bounds=(lower, upper_bounds),
                max_nfev=120,
            )
            for delay, wn in ((0.015, 12.0), (0.065, 20.0), (0.13, 7.0))
        ),
        key=lambda fit: fit.cost,
    )
    delay, _, gain, scale = map(float, best.x[:4])
    nrmse = float(np.sqrt(np.mean(best.fun**2)))
    flags = []
    if nrmse > 0.08:
        flags.append("nonlinear_or_poor_model_fit")
    if np.any(best.active_mask[2:]) or delay > 0.349:
        flags.append("parameter_at_fit_bound")
    if not best.success:
        flags.append("optimizer_did_not_converge")
    result = {
        "model_dead_time": _delay_units(delay),
        "steady_state_gain": gain,
        "nrmse": nrmse,
        "rx_samples": len(rx),
        "flags": flags,
    }
    if upper:
        zeta = float(best.x[4])
        # |H(jw)|/|H(0)| = 1/sqrt(2) at the closed-loop -3 dB frequency.
        bw = (
            scale * math.sqrt(1 - 2 * zeta**2 + math.sqrt(2 - 4 * zeta**2 + 4 * zeta**4)) / math.tau
        )
        t = np.linspace(0, max(30 / scale, 10 / (scale * zeta)), 8000)
        outside = np.flatnonzero(np.abs(_second_step(t, scale, zeta) - 1) > 0.02)
        settling = float(t[outside[-1] + 1]) if len(outside) and outside[-1] + 1 < len(t) else None
        result.update(
            wn_rad_s=scale,
            zeta=zeta,
            bw_hz=bw,
            model_overshoot_pct=100 * math.exp(-math.pi * zeta / math.sqrt(1 - zeta**2))
            if zeta < 1
            else 0.0,
            model_settling_time_s=settling,
        )
    else:
        result.update(tau_s=scale, bw_hz=1 / (math.tau * scale))
    return result


def _coast(
    rx: list[_Sample], zero: float, end: float, baseline: float, delay: float
) -> dict[str, Any] | None:
    tail = _slice(rx, zero + delay, end)
    if len(tail) < 6 or any(b.t - a.t > 0.12 for a, b in pairwise(tail)):
        return None
    t, v = _xy(tail)
    speed = np.abs(v - baseline)
    entry = float(speed[0])
    if entry < 0.01 or speed.min() > 0.5 * entry:
        return None
    low = int(np.argmax(speed <= 0.2 * entry)) if np.any(speed <= 0.2 * entry) else len(speed) - 1
    pick = (speed <= 0.8 * entry) & (np.arange(len(speed)) <= low)
    if pick.sum() < 4:
        return None
    slope, intercept = np.polyfit(t[pick] - t[0], speed[pick], 1)
    if slope >= 0:
        return None
    residual = speed[pick] - (slope * (t[pick] - t[0]) + intercept)
    return {
        "deceleration": float(-slope),
        "rx_samples": int(pick.sum()),
        "r_squared": float(
            1 - np.sum(residual**2) / np.sum((speed[pick] - speed[pick].mean()) ** 2)
        ),
    }


def _ramp_fit(
    tx: list[_Sample], rx: list[_Sample], y0: float, calibration: dict[str, Any] | None
) -> dict[str, Any] | None:
    if len(tx) < 10 or len(rx) < 12 or any(b.t - a.t > 0.12 for a, b in pairwise(rx)):
        return None
    tt, u = _xy(tx)
    rt, y = _xy(rx)
    sign = math.copysign(1, u[-1])
    u, y = sign * u, sign * (y - y0)
    if np.ptp(u) < 0.015 or np.ptp(y) < 0.005 or np.mean(np.diff(u) >= -1e-5) < 0.9:
        return None
    delay = calibration["model_dead_time"]["ms"] / 1000 if calibration else 0.0
    elapsed = np.maximum(0, rt[:, None] - tt - delay)
    scale = float(np.ptp(y))

    def residual(p: np.ndarray) -> np.ndarray:
        deadband, gain, tau = p
        increments = np.diff(np.maximum(u - deadband, 0), prepend=0)
        return np.asarray(
            (gain * np.sum(-np.expm1(-elapsed / tau) * increments, axis=1) - y) / scale
        )

    fit = least_squares(
        residual,
        [0.5 * float(u.max()), 1.0, 0.12],
        bounds=([0, 0.01, 0.005], [float(u.max()), 4.0, 2.0]),
    )
    nrmse = float(np.sqrt(np.mean(fit.fun**2)))
    return {
        "deadband": float(fit.x[0]),
        "delay_assumed_ms": delay * 1000,
        "delay_from_step_calibration": calibration is not None,
        "nrmse": nrmse,
        "qualified": bool(fit.success and nrmse <= 0.08 and not np.any(fit.active_mask)),
    }


def _baseline(signal: _Signal, start: float) -> tuple[float, float, list[_Sample]] | None:
    pre = _slice(signal.rx, start - 0.22, start)
    if len(pre) < 3:
        return None
    values = [s.value for s in pre]
    center = float(np.median(values))
    return center, float(1.4826 * np.median(np.abs(np.array(values) - center))), pre


def _fit_axis(signal: _Signal, start: float, end: float, *, upper: bool) -> list[dict[str, Any]]:
    tx = _slice(signal.tx, start, end)
    if len(tx) < 5 or not signal.rx:
        return []
    prior = _slice(signal.tx, start - 0.22, start)
    initial = tx[0].value
    if prior:
        initial = prior[-1].value
    elif upper and (initial_feedback := _baseline(signal, tx[0].t)):
        # No prior command (normal for the live single-trial task). Use the
        # stationary pre-roll as the incremental reference, not a zero pose.
        initial = initial_feedback[0]
        if abs(tx[0].value - initial) < 0.025:
            initial = tx[0].value
    baseline = initial if upper else 0.0
    edges = _step_edges(tx, baseline, 0.025 if upper else 0.06)
    changes = np.diff([s.value for s in tx])
    dense = float(np.mean(np.abs(changes) > 1e-5)) > 0.35
    pieces = []
    if upper and dense and np.ptp([s.value for s in tx]) > 0.03:
        # Reject slow one-way approach (not a chirp).
        signs = np.sign(changes[np.abs(changes) > 1e-5])
        if np.count_nonzero(np.diff(signs)) >= 4:
            quiet = tx[0].value
            first = next(i for i, sample in enumerate(tx) if abs(sample.value - quiet) > 1e-5)
            pieces.append(("chirp", tx[first:], tx[first].t, end, quiet))
    elif not dense:
        for j, idx in enumerate(edges):
            previous = tx[idx - 1].value if idx else baseline
            stop = tx[edges[j + 1]].t if j + 1 < len(edges) else end
            if stop - tx[idx].t < 0.25:
                continue
            if upper and not idx and not prior and initial == tx[0].value:
                continue
            pieces.append(("step", [tx[idx]], tx[idx].t, stop, previous))
    result = []
    for waveform, input_samples, a, b, u0 in pieces:
        base = _baseline(signal, a)
        if base is None:
            continue
        y0, noise, pre = base
        rx = pre + _slice(signal.rx, a, b)
        if len(rx) < 12 or np.max(np.diff([s.t for s in rx])) > 0.12:
            continue
        fit = _response_fit(input_samples, rx, u0, upper=upper)
        if not fit:
            continue
        fit.update(waveform=waveform, start_s=a, end_s=b, rx_source=signal.rx_source)
        if any(s.age_ms is not None and not -10 <= s.age_ms <= 150 for s in rx):
            fit["flags"].append("invalid_rx_header_age")
        if signal.rx_source == "raw_rx":
            fit["cross_correlation"] = _xcorr(input_samples, rx, a, b, u0)
        if waveform == "step":
            delta = input_samples[0].value - u0
            fit["command_delta"] = delta
            if signal.rx_source == "raw_rx":
                fit["step_onset"] = _step_onset(rx, a, y0, delta, noise)
            active = [s.value for s in rx if s.t >= a]
            if active:
                fit["observed_plateau_gain"] = (
                    float(np.median(active[-max(3, len(active) // 5) :])) - y0
                ) / delta
        if upper:
            cap = _stats(
                s.speed_limit for s in tx if s.speed_limit is not None and s.speed_limit > 0
            )
            if cap:
                t, y = _xy(rx)
                fraction = float(np.mean(np.abs(np.diff(y) / np.diff(t)) >= 0.9 * cap["median"]))
                fit["tracking_speed_cap_rad_s"] = cap["median"]
                fit["near_speed_cap_fraction"] = fraction
                if fraction > 0.15:
                    fit["flags"].append("possible_tracking_speed_saturation")
        result.append(fit)
    return result


def _hold_stats(segment: dict[str, Any], signals: dict[str, _Signal]) -> dict[str, Any]:
    end = segment["end_s"]
    start = end - 1.0
    result = {}
    for name in UPPER_NAMES:
        signal = signals[name]
        tx = _slice(signal.tx, start, end)
        rx = _slice(signal.rx, start, end)
        if not tx or len(rx) < 3:
            continue
        q_des = float(np.median([s.value for s in tx]))
        droop = _stats(q_des - s.value for s in rx)
        result[name] = {
            "q_des_rad": q_des,
            "droop_rad": droop,
            "rx_source": signal.rx_source,
            "vendor_effort": _stats(s.effort for s in rx if s.effort is not None),
        }
    return {**segment, "steady_window_s": [start, end], "joints": result}


def _range(values: list[float]) -> list[float] | None:
    return [min(values), max(values)] if values else None


def _recommend(
    chassis: dict[str, Any], upper: dict[str, Any], holds: list[dict[str, Any]]
) -> dict[str, Any]:
    delays: list[float] = []
    base_ranges: dict[str, Any] = {}
    upper_ranges: dict[str, Any] = {}
    for axes, ranges, mapping in (
        (
            chassis,
            base_ranges,
            {
                "velocity_filter_tau_s": "tau_s",
                "velocity_gain": "steady_state_gain",
                "velocity_bandwidth_hz": "bw_hz",
            },
        ),
        (
            upper,
            upper_ranges,
            {
                "joint_wn_rad_s": "wn_rad_s",
                "joint_zeta": "zeta",
                "joint_bandwidth_hz": "bw_hz",
                "joint_tracking_gain": "steady_state_gain",
            },
        ),
    ):
        for axis, data in axes.items():
            fits = [
                fit for fit in data["fits"] if fit["rx_source"] == "raw_rx" and not fit["flags"]
            ]
            delays.extend(fit["model_dead_time"]["ms"] for fit in fits)
            fields = {key: _range([fit[param] for fit in fits]) for key, param in mapping.items()}
            if axes is chassis:
                for key, trials in (("deadband", data["ramps"]), ("decel", data["coasts"])):
                    unit = (
                        ("rad_s" if key == "deadband" else "rad_s2")
                        if axis == "wz"
                        else ("mps" if key == "deadband" else "mps2")
                    )
                    field = f"{key}_{unit}"
                    fields[field] = _range(
                        [p[field] for p in trials if p["qualified"] and p["rx_source"] == "raw_rx"]
                    )
            ranges[axis] = fields
    latest = max(delays, default=None)
    pose_biases = defaultdict(list)
    for hold in holds:
        for joint, data in hold["joints"].items():
            if data["rx_source"] == "raw_rx":
                pose_biases[joint].append(data["droop_rad"]["median"])
    latency = {
        "model_dead_time_ms": _range(delays),
        "action_delay_ticks_50hz": [math.floor(min(delays) / 20), math.ceil(max(delays) / 20)]
        if delays
        else None,
        "measured_delay_ge_30ms": latest >= 30 - 1e-6 if latest is not None else None,
        "measured_delay_ge_40ms": latest >= 40 - 1e-6 if latest is not None else None,
    }
    return {
        "latency": latency,
        "mujoco_chassis_ranges": base_ranges,
        "mujoco_upper_closed_loop_ranges": upper_ranges,
        "superreach_joint_tracking_droop_rad_range": {
            joint: _range(values) for joint, values in pose_biases.items()
        },
        "notes": [
            "Observed ranges from qualified raw fits, not confidence intervals or safe deployment settings.",
            "Represent dead time with a command buffer; avoid adding the RX header age or cross-correlation lag again.",
            "Match chassis velocity actuator/filter and dead-zone/coast behavior; these data alone do not identify floor friction.",
            "Match joint closed-loop bandwidth/damping in simulation before choosing PD gains. Inertia, Coulomb friction, payload and calibrated torque are not separately identified.",
            "SuperReach offline stress sweep: 20 ms was near nominal, 40 ms degraded settling, 60 ms produced 0/8 settled. Check any >=30 ms or >=40 ms flag before deployment.",
        ],
    }


def analyze(recording: Recording, windows: Sequence[Window] = ()) -> dict[str, Any]:
    """Return a JSON-serializable audit, segmented fits and DR recommendations."""
    windows = sorted(windows, key=lambda w: w.start_s)
    if any(a.end_s > b.start_s for a, b in pairwise(windows)):
        raise ValueError("explicit windows must not overlap")
    quality = audit_recording(recording)
    origin = min((e.monotonic_ns for e in recording.events), default=None)
    report = {"schema_version": 1, "quality": quality, "origin_monotonic_ns": origin}
    chassis: dict[str, Any] = {a: {"fits": [], "ramps": [], "coasts": []} for a in BASE_AXES}
    upper: dict[str, Any] = {a: {"fits": [], "flags": []} for a in TARGETS}
    holds = []
    segments = []
    signals = {}
    if origin is not None:
        scopes = windows or (
            Window(0, (max(e.monotonic_ns for e in recording.events) - origin + 1) / NS),
        )
        signals = _signals(recording, origin)
        segments = _motion_windows(signals, scopes)
        ramps = []
        for idx, segment in enumerate(segments):
            a, b = segment["start_s"], segment["end_s"]
            segment.setdefault("axes", [])
            if segment["kind"] == "gravity_hold":
                holds.append(_hold_stats(segment, signals))
                continue
            if segment["kind"] == "upper_body":
                for label in segment["axes"]:
                    fits = _fit_axis(signals[UPPER_NAMES[TARGETS[label]]], a, b, upper=True)
                    for fit in fits:
                        upper[label]["fits"].append({**fit, "segment": idx})
                continue
            scope_end = min(w.end_s for w in scopes if w.start_s <= a < w.end_s)
            next_start = min(
                (s["start_s"] for s in segments if s["kind"] == "chassis" and s["start_s"] >= b),
                default=scope_end,
            )
            for axis in BASE_AXES:
                signal = signals[axis]
                tx = _slice(signal.tx, a, b)
                if not tx or max(abs(s.value) for s in tx) < 1e-5:
                    continue
                segment["axes"].append(axis)
                fits = _fit_axis(signal, a, b, upper=False)
                chassis[axis]["fits"].extend({**fit, "segment": idx} for fit in fits)
                base = _baseline(signal, a)
                if base:
                    ramps.append((axis, idx, tx, _slice(signal.rx, a, b), base[0]))
                if base and segment["return_to_zero"] and b < min(next_start, scope_end):
                    delay = fits[-1]["model_dead_time"]["ms"] / 1000 if fits else 0.0
                    coast = _coast(signal.rx, b, min(b + 1, next_start, scope_end), base[0], delay)
                    if coast:
                        field = "decel_rad_s2" if axis == "wz" else "decel_mps2"
                        chassis[axis]["coasts"].append(
                            {
                                field: coast.pop("deceleration"),
                                **coast,
                                "segment": idx,
                                "rx_source": signal.rx_source,
                                "qualified": coast["r_squared"] >= 0.85,
                            }
                        )
        for axis, idx, tx, rx, y0 in ramps:
            fits = [f for f in chassis[axis]["fits"] if not f["flags"]]
            calibration = min(fits, key=lambda f: f["nrmse"], default=None)
            if ramp := _ramp_fit(tx, rx, y0, calibration):
                field = "deadband_rad_s" if axis == "wz" else "deadband_mps"
                chassis[axis]["ramps"].append(
                    {
                        field: ramp.pop("deadband"),
                        **ramp,
                        "segment": idx,
                        "rx_source": signals[axis].rx_source,
                    }
                )
        for data in upper.values():
            fits = data["fits"]
            positive, negative = (
                [f for f in fits if sign * f.get("command_delta", 0) > 0 and not f["flags"]]
                for sign in (1, -1)
            )
            if positive and negative:
                for key in ("steady_state_gain", "wn_rad_s"):
                    p, n = (
                        float(np.median([f[key] for f in group])) for group in (positive, negative)
                    )
                    if abs(p - n) > 0.25 * max(p, n):
                        data["flags"].append(
                            "direction_asymmetry_possible_friction_or_nonlinearity"
                        )
                        break
    if not segments:
        quality["warnings"].append("No identifiable excitation/hold windows")
    for axis, data in {**chassis, **upper}.items():
        label = UPPER_NAMES[TARGETS[axis]] if axis in TARGETS else axis
        if label in signals and signals[label].rx_source.endswith("_clock"):
            quality["warnings"].append(
                f"{axis}: fallback RX uses recorder clock; no raw latency or DR calibration"
            )
        if any(axis in s["axes"] for s in segments) and not data["fits"] and not data.get("ramps"):
            quality["warnings"].append(f"{axis}: insufficient matched response for a dynamics fit")
    return {
        **report,
        "segments": segments,
        "chassis": chassis,
        "upper_body": upper,
        "gravity_holds": holds,
        "sim2real_recommendations": _recommend(chassis, upper, holds),
    }


def analyze_file(path: str | Path, windows: Sequence[Window] = ()) -> dict[str, Any]:
    return analyze(read_recording(path), windows)


def render_markdown(report: dict[str, Any]) -> str:
    """Render the main results and warnings without repeating the full JSON audit."""
    quality = report["quality"]
    latency = report["sim2real_recommendations"]["latency"]
    lines = [
        "# R1 Pro offline SysID",
        "",
        f"Trials/holds: {len(report['segments'])}; diagnostic sequence samples missing: {quality['seq_missing']}.",
        "",
    ]
    for warning in quality["warnings"]:
        lines.append(f"- **Quality:** {warning}")
    lines.extend(
        [
            "",
            "## End-to-end delay",
            "",
            "Dead time includes the TX-to-response/RX path; it is not transport RTT.",
        ]
    )
    if span := latency["model_dead_time_ms"]:
        lines.append(
            f"Qualified raw model dead time: {span[0]:.2f}-{span[1]:.2f} ms; 50 Hz DR ticks: {latency['action_delay_ticks_50hz']}."
        )
    else:
        lines.append("No qualified raw delay estimate.")
    for threshold in (30, 40):
        flag = latency[f"measured_delay_ge_{threshold}ms"]
        lines.append(
            f"- ≥{threshold} ms: {'unavailable' if flag is None else 'YES' if flag else 'no'}"
        )
    lines.extend(
        [
            "",
            "## Dynamics",
            "",
            "| Axis | Method | Delay (ms) | Response | Fit flags |",
            "| --- | --- | ---: | --- | --- |",
        ]
    )
    for axis, data in {**report["chassis"], **report["upper_body"]}.items():
        for fit in data["fits"]:
            response = (
                f"τ={fit['tau_s']:.3f} s"
                if "tau_s" in fit
                else f"ωn={fit['wn_rad_s']:.2f} rad/s, ζ={fit['zeta']:.2f}"
            )
            delay = (
                f"{fit['model_dead_time']['ms']:.2f}"
                if fit["rx_source"] == "raw_rx"
                else "proxy only"
            )
            lines.append(
                f"| {axis} | {fit['waveform']} | {delay} | {response}, BW={fit['bw_hz']:.2f} Hz | {', '.join(fit['flags']) or '—'} |"
            )
    for axis, data in report["chassis"].items():
        for trials, key in ((data["ramps"], "deadband"), (data["coasts"], "decel")):
            for trial in trials:
                metric = next(
                    k
                    for k in trial
                    if k.startswith(f"{key}_") and k.endswith(("mps", "mps2", "rad_s", "rad_s2"))
                )
                lines.append(f"- {axis} {metric}: {trial[metric]:.4g} ({trial['rx_source']})")
    lines.extend(["", "## Gravity holds", ""])
    for hold in report["gravity_holds"]:
        droops = [abs(data["droop_rad"]["median"]) for data in hold["joints"].values()]
        text = f"max |median droop| {max(droops):.4f} rad" if droops else "no matched feedback"
        lines.append(f"- {hold['pose']}: {text}")
    lines.append(
        "\nSee JSON for onset / correlation, signed droop and vendor effort, and per-axis DR ranges."
    )
    return "\n".join(lines) + "\n"


def main(argv: Sequence[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path, help="memory.mcap or v1 diagnostic .jsonl")
    parser.add_argument("--out", type=Path, help="write JSON here (default: stdout)")
    parser.add_argument("--markdown", type=Path, help="write a Markdown summary here")
    parser.add_argument(
        "--window",
        nargs=2,
        action="append",
        type=float,
        metavar=("START", "END"),
        help="restrict analysis to relative seconds; repeat for multiple trials",
    )
    args = parser.parse_args(argv)
    try:
        windows = [Window(*pair) for pair in args.window or []]
        paths = [
            path.resolve() for path in (args.recording, args.out, args.markdown) if path is not None
        ]
        if len(set(paths)) != len(paths):
            raise ValueError("input and outputs must be separate files")
        report = analyze_file(args.recording, windows)
        payload = json.dumps(report, indent=2, allow_nan=False) + "\n"
        if args.out:
            args.out.write_text(payload, encoding="utf-8")
        else:
            print(payload, end="")
        if args.markdown:
            args.markdown.write_text(render_markdown(report), encoding="utf-8")
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
