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

"""Measured policy feedback paired with motor commands published by the coordinator."""

from collections import deque
from collections.abc import Mapping
from dataclasses import dataclass
import math
import threading

from dimos.control.task import CoordinatorState
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES


@dataclass(frozen=True, slots=True)
class PublishedControlFrame:
    """One controller observation and its subsequent complete motor publication.

    Times use the coordinator's monotonic clock; observation is the tick's
    feedback snapshot, not a sensor hardware capture timestamp. Publication is not motor receipt
    or evidence of physical execution. These tuples own their data; subsequent
    feedback, task buffers or connection holds cannot rewrite past observations.
    Root translation/contact are deliberately absent, not filled with zero poses.
    """

    observed_at: float
    published_at: float
    q: tuple[float, ...]
    dq: tuple[float, ...]
    quaternion: tuple[float, ...]
    gyro: tuple[float, ...]
    target: tuple[float, ...]
    target_velocity: tuple[float, ...]
    feedforward: tuple[float, ...]
    kp: tuple[float, ...]
    kd: tuple[float, ...]

    @classmethod
    def capture(
        cls, state: CoordinatorState, command: Mapping[str, float], published_at: float
    ) -> "PublishedControlFrame":
        imu = state.sensors.readings["g1/imu"]
        result = cls(
            state.t_now,
            published_at,
            tuple(state.joints.joint_positions[name] for name in G1_JOINT_NAMES),
            tuple(state.joints.joint_velocities[name] for name in G1_JOINT_NAMES),
            tuple(imu[key] for key in ("qw", "qx", "qy", "qz")),
            tuple(imu[key] for key in ("gx", "gy", "gz")),
            *(
                tuple(command[f"{name}/{field}"] for name in G1_JOINT_NAMES)
                for field in ("position", "velocity", "effort", "kp", "kd")
            ),
        )
        values = (
            result.q,
            result.dq,
            result.quaternion,
            result.gyro,
            result.target,
            result.target_velocity,
            result.feedforward,
            result.kp,
            result.kd,
        )
        if not all(math.isfinite(x) for group in values for x in group):
            raise ValueError("nonfinite feedback or motor publication")
        if not math.isclose(sum(x * x for x in result.quaternion), 1.0, abs_tol=0.002, rel_tol=0):
            raise ValueError("invalid measured pelvis quaternion")
        if (
            not math.isfinite(state.t_now)
            or not math.isfinite(published_at)
            or published_at < state.t_now
        ):
            raise ValueError("invalid observation/publication clock")
        return result


class PublishedControlHistory:
    """Bounded per-owner history; gaps and failed publication break continuity."""

    def __init__(self, *, capacity: int = 64, maximum_gap: float = 0.04) -> None:
        if capacity < 2 or not math.isfinite(maximum_gap) or maximum_gap <= 0:
            raise ValueError("Control history needs positive capacity and a finite time bound")
        self._frames: deque[PublishedControlFrame] = deque(maxlen=capacity)
        self._owner: int | None = None
        self._lock = threading.Lock()
        self.maximum_gap = maximum_gap
        self.reason: str | None = "No complete motor publication"
        self.last_discontinuity: str | None = None

    def clear(self, reason: str) -> None:
        with self._lock:
            self._frames.clear()
            self._owner = None
            self.reason = reason
            self.last_discontinuity = reason

    def append(self, owner: int, frame: PublishedControlFrame) -> None:
        with self._lock:
            if frame.published_at - frame.observed_at > self.maximum_gap:
                self._frames.clear()
                self.reason = "Observation expired before motor publication"
                self.last_discontinuity = self.reason
                return
            if self._owner != owner:
                if self._owner is not None:
                    self.last_discontinuity = "Policy owner changed"
                self._frames.clear()
            if (
                self._frames
                and not 0
                < frame.observed_at - self._frames[-1].observed_at
                <= self.maximum_gap + 1e-9
            ):
                self._frames.clear()
                self.last_discontinuity = "Nonconsecutive policy observation clock"
            self._owner = owner
            self._frames.append(frame)
            self.reason = None

    def recent(self, count: int, now: float) -> tuple[PublishedControlFrame, ...]:
        with self._lock:
            if count <= 0 or count > len(self._frames):
                raise ValueError(
                    "Not enough contiguous published control history: "
                    f"{self.last_discontinuity or self.reason or 'collecting initial frames'}"
                )
            result = tuple(self._frames)[-count:]
            if (
                not math.isfinite(now)
                or not result[-1].published_at <= now
                or not 0 <= now - result[-1].observed_at <= self.maximum_gap
            ):
                raise ValueError("Published control history is stale or in the future")
            return result

    def status(self, now: float) -> dict[str, int | float | str | None]:
        with self._lock:
            return {
                "frames": len(self._frames),
                "capacity": self._frames.maxlen,
                "last_observation_age_ms": (now - self._frames[-1].observed_at) * 1000
                if self._frames
                else None,
                "observation_to_publication_ms": (
                    self._frames[-1].published_at - self._frames[-1].observed_at
                )
                * 1000
                if self._frames
                else None,
                "reason": self.reason,
                "last_discontinuity": self.last_discontinuity,
                "scope": "controller feedback and complete publication; not actuator acknowledgement or contact",
            }
