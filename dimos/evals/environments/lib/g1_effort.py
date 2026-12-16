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

"""Test command timing against G1 effort on an independent recording interval.

This is a recording diagnostic. A fitted shift combines timestamp, transport
and measurement phase. It is not a motor constant. The caller supplies the
plant's vectorized torque law, including its joint order and units.
"""

from collections.abc import Callable, Sequence
from dataclasses import dataclass
import hashlib

import numpy as np
from numpy.typing import NDArray

from dimos.control.policy_record import PolicyCommandRecord
from dimos.imitation.dataprep.schema import Episode
from dimos.memory.store.base import Store
from dimos.msgs.sensor_msgs.JointState import sec_nsec
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES

Array = NDArray[np.float64]
TorqueLaw = Callable[[Array, Array, Array, Array, Array, Array, Array], Array]


@dataclass(frozen=True)
class EffortCheck:
    """Counts apply to the requested intervals. Times are seconds into the episode."""

    policy: str
    recorded_commands: int
    policy_records: int
    exact_matches: int
    missing_sequences: int
    discontinuities_s: tuple[float, ...]
    fit_rows: int
    fit_excluded: int
    validation_rows: int
    validation_excluded: int
    effective_delay_s: float
    fit_rmse_nm: tuple[float, ...]
    validation_baseline_rmse_nm: float
    validation_rmse_nm: float


def pd_demand(
    q: Array, dq: Array, kp: Array, kd: Array, tau: Array, pos: Array, vel: Array
) -> Array:
    """Compare the full unclipped motor demand, including commanded velocity."""
    return kp * (q - pos) + kd * (dq - vel) + tau


def _clock(values: Array, source: str) -> None:
    if (
        values.ndim != 1
        or values.size < 2
        or not np.isfinite(values).all()
        or np.any(np.diff(values) <= 0)
    ):
        raise ValueError(f"{source} requires a finite, strictly increasing clock")


def check_effort(
    store: Store,
    episode: Episode,
    torque: TorqueLaw,
    *,
    fit: tuple[float, float],
    validation: tuple[float, float],
    delays_s: Sequence[float],
    max_command_gap_s: float,
    max_state_gap_s: float,
) -> EffortCheck:
    """Compare a time-aligned PD prediction to 29 measured joint efforts.

    All offsets see exactly the same samples. Each candidate command must
    match the published digest and be bracketed by consecutive records from one policy.
    Keep the final interval outside the fit, including its history window.
    The input delays start at zero. No commands are interpolated.
    """
    delays = np.asarray(delays_s, dtype=np.float64)
    _clock(delays, "delays")
    duration = episode.end_ts - episode.start_ts
    if (
        delays[0] != 0
        or not 0 <= fit[0] < fit[1]
        or not fit[1] + delays[-1] < validation[0]
        or not validation[0] < validation[1] <= duration
    ):
        raise ValueError("Provide disjoint fit and validation windows within one episode")
    if not all(np.isfinite(limit) and limit > 0 for limit in (max_command_gap_s, max_state_gap_s)):
        raise ValueError("Require positive finite recording gap limits")
    a, b = episode.start_ts, episode.end_ts
    missing = {"motor_command", "policy_command_record", "joint_state"}.difference(
        store.list_streams()
    )
    if missing:
        raise ValueError(f"Missing G1 recording streams: {sorted(missing)}")
    cmds: list[MotorCommandArray] = []
    for row in store.streams["motor_command"].time_range(a, b):
        cmd = row.data
        if row.ts != cmd.timestamp or cmd.num_joints != len(G1_JOINT_NAMES):
            raise ValueError("G1 motor payload size or timestamp disagrees with the recording")
        cmds.append(cmd)
    times = np.array([c.timestamp - a for c in cmds])
    _clock(times, "motor_command")
    meta: list[PolicyCommandRecord] = []
    for row in store.streams["policy_command_record"].time_range(a, b):
        m = row.data
        if (
            row.ts != m.ts
            or m.command_port != "motor_command"
            or m.robot != "g1"
            or m.command_type != f"{MotorCommandArray.__module__}.{MotorCommandArray.__qualname__}"
        ):
            raise ValueError("Unrecognized G1 command provenance")
        meta.append(m)
    _clock(np.array([r.ts - a for r in meta]), "policy_command_record")
    if len({(r.session, r.epoch, r.task, r.policy_type, r.variant) for r in meta}) != 1:
        raise ValueError("Select one policy epoch")
    _clock(np.array([r.sequence for r in meta], dtype=np.float64), "policy sequence")
    index = {(r.ts, r.command_sha256): r.sequence for r in meta}
    sequence = np.array(
        [index.get((c.timestamp, hashlib.sha256(c.lcm_encode()).hexdigest()), -1) for c in cmds]
    )
    # A missing receipt invalidates the interval on BOTH sides of that tick.
    bad = (np.diff(sequence) != 1) | (sequence[:-1] < 0) | (np.diff(times) > max_command_gap_s)
    breaks = np.r_[0, np.cumsum(bad)]

    states = []
    state_stamps = []
    for row in store.streams["joint_state"].time_range(a, b):
        state = row.data
        # A recorder indexes the original stamp before JointState encodes
        # it as integer seconds and nanoseconds. Accept only that exact
        # projection or the original stamp, keeping the index for alignment.
        if not np.isfinite(row.ts):
            raise ValueError("Nonfinite joint recording timestamp")
        sec, nsec = sec_nsec(row.ts)
        if state.ts not in (row.ts, sec + nsec / 1_000_000_000) or tuple(state.name) != tuple(
            G1_JOINT_NAMES
        ):
            raise ValueError("G1 joint clock or order differs from the control contract")
        states.append(state)
        state_stamps.append(row.ts)
    t = np.asarray(state_stamps) - a
    _clock(t, "joint_state")
    joints = np.array([(x.position, x.velocity, x.effort) for x in states], dtype=np.float64)
    targets = np.array([(c.q, c.dq, c.kp, c.kd, c.tau) for c in cmds], dtype=np.float64)
    if (
        joints.shape != (len(t), 3, len(G1_JOINT_NAMES))
        or targets.shape != (len(times), 5, len(G1_JOINT_NAMES))
        or not np.isfinite(joints).all()
        or not np.isfinite(targets).all()
    ):
        raise ValueError("Expected complete finite G1 joint and motor vectors")

    left = np.searchsorted(times, t - delays[-1], side="right") - 1
    right = np.searchsorted(times, t, side="right")
    valid = (left >= 0) & (right < len(times)) & np.r_[False, np.diff(t) <= max_state_gap_s]
    # Require command continuity from the earliest trial delay through
    # the first sample after t. Never extrapolate the last command.
    valid &= breaks[np.minimum(right, len(times) - 1)] == breaks[np.maximum(left, 0)]

    def select(start: float, end: float) -> tuple[NDArray[np.intp], int]:
        inside = (start <= t) & (t < end)
        rows = np.flatnonzero(inside & valid)
        if not rows.size:
            raise ValueError("No complete effort observations in requested interval")
        return rows, int(inside.sum() - len(rows))

    def error(rows: NDArray[np.intp], delay: float) -> float:
        ix = np.searchsorted(times, t[rows] - delay, side="right") - 1
        q, dq, kp, kd, ff = targets[ix].transpose(1, 0, 2)
        pos, vel, effort = joints[rows].transpose(1, 0, 2)
        estimate = torque(q, dq, kp, kd, ff, pos, vel)
        if estimate.shape != effort.shape or not np.isfinite(estimate).all():
            raise ValueError("Invalid effort prediction")
        return float(np.sqrt(np.mean(np.square(estimate - effort))))

    train, excluded = select(*fit)
    curve = tuple(error(train, dt) for dt in delays)
    if np.ptp(curve) <= 1e-10:
        raise ValueError("Effort does not distinguish the proposed command delays")
    selected = float(delays[np.argmin(curve)])
    test, skipped = select(*validation)
    return EffortCheck(
        policy=meta[0].task,
        recorded_commands=len(cmds),
        policy_records=len(meta),
        exact_matches=int((sequence > 0).sum()),
        missing_sequences=meta[-1].sequence - meta[0].sequence + 1 - len(meta),
        discontinuities_s=tuple(map(float, times[1:][bad])),
        fit_rows=len(train),
        fit_excluded=excluded,
        validation_rows=len(test),
        validation_excluded=skipped,
        effective_delay_s=selected,
        fit_rmse_nm=curve,
        validation_baseline_rmse_nm=error(test, 0),
        validation_rmse_nm=error(test, selected),
    )
