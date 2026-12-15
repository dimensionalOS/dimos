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

"""Capture-clock and discontinuity checks for estimated Global root inputs."""

from collections import deque
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu


@dataclass
class CaptureClock:
    """Advance the newest encoder capture using elapsed monotonic time.

    Root and encoder timestamps must share a clock, as sim2 sensor stamps do.
    A late delivery cannot make old root data fresh, and wall-clock adjustments
    cannot change its age. The encoder's own delivery delay remains an upper
    bound on the age underestimate; connection freshness is checked separately.
    """

    capture: float | None = None
    received: float = 0.0

    def observe(self, capture: float, received: float) -> None:
        if np.isfinite(capture) and (self.capture is None or capture > self.capture):
            self.capture, self.received = capture, received

    def age(self, capture: float, now: float) -> float | None:
        if self.capture is None:
            return None
        return self.capture + (now - self.received) - capture


def validate_root(msg: Odometry) -> None:
    """Reject corrupt input before it becomes the next accepted root sample."""
    values = [msg.ts, *msg.position, *msg.orientation, *msg.linear_velocity, *msg.angular_velocity]
    if not np.isfinite(values).all():
        raise ValueError("Root pose contains nonfinite capture, pose or velocity")
    if abs(np.linalg.norm(tuple(msg.orientation)) - 1) > 1e-3:
        raise ValueError("Root orientation must be a unit quaternion")


class GyroHistory:
    """Corroborate orientation changes using captured pelvis gyro samples.

    This integrates angular velocity only: no simulator/world orientation is
    copied from the IMU. Constant endpoint angular velocity is not sufficient
    to classify a pose jump during a rapid reversal.
    """

    def __init__(self, maximum_gap: float = 0.02) -> None:
        self.samples: deque[tuple[float, NDArray[np.float64]]] = deque(maxlen=1500)
        self.maximum_gap = maximum_gap

    def add(self, msg: Imu) -> None:
        omega = np.array(tuple(msg.angular_velocity), dtype=float)
        if not np.isfinite(msg.ts) or not np.isfinite(omega).all():
            raise ValueError("Pelvis gyro capture and angular velocity must be finite")
        if not self.samples or msg.ts > self.samples[-1][0]:
            self.samples.append((msg.ts, omega))

    @property
    def latest_capture(self) -> float | None:
        return self.samples[-1][0] if self.samples else None

    def orientation(self, root: Odometry) -> Rotation:
        """Advance root orientation to the newest captured gyro, without extrapolation.

        The root capture stamp remains its localization-validity clock. This
        compensation neither refreshes that stamp nor uses the IMU quaternion.
        Translation and velocity still belong to the original root sample.
        """
        end = self.latest_capture
        if end is None:
            raise ValueError("Missing pelvis gyro history for root orientation")
        return Rotation.from_quat(tuple(root.orientation)) * self.rotation(root.ts, end)

    def rotation(self, start: float, end: float) -> Rotation:
        if end < start or not self.samples:
            raise ValueError("Missing pelvis gyro history for root validation")
        stamps = np.array([s[0] for s in self.samples])
        if start < stamps[0] - 1e-6 or end > stamps[-1] + 1e-6:
            raise ValueError("Pelvis gyro history does not bracket root capture times")
        values = np.array([s[1] for s in self.samples])
        lo = max(0, int(np.searchsorted(stamps, start, side="right")) - 1)
        hi = min(len(stamps), int(np.searchsorted(stamps, end, side="left")) + 1)
        if np.any(np.diff(stamps[lo:hi]) > self.maximum_gap + 1e-6):
            raise ValueError("Pelvis gyro capture gap is too large for root validation")
        times = np.r_[start, stamps[(stamps > start) & (stamps < end)], end]
        omega = np.column_stack([np.interp(times, stamps, values[:, i]) for i in range(3)])
        result = Rotation.identity()
        for dt, a, b in zip(np.diff(times), omega[:-1], omega[1:], strict=True):
            result = result * Rotation.from_rotvec(dt * (a + b) / 2)
        return result


def predict_root(
    previous: Odometry, capture: float, relative_rotation: Rotation
) -> tuple[NDArray[np.float64], Rotation]:
    """Advance child-frame velocity and measured rotation to the requested capture."""
    dt = capture - previous.ts
    rotation = Rotation.from_quat(tuple(previous.orientation))
    predicted_position = np.array(tuple(previous.position)) + dt * rotation.apply(
        tuple(previous.linear_velocity)
    )
    predicted_rotation = rotation * relative_rotation
    return predicted_position, predicted_rotation


def root_innovation(
    previous: Odometry, current: Odometry, relative_rotation: Rotation
) -> tuple[float, float]:
    """Compare translation prediction and gyro-corroborated orientation.

    Small drift can pass this check; it is not an absolute-accuracy monitor.
    Navigation/localization must independently qualify the world frame.
    """
    predicted_position, predicted_rotation = predict_root(previous, current.ts, relative_rotation)
    return (
        float(np.linalg.norm(np.array(tuple(current.position)) - predicted_position)),
        float(
            (predicted_rotation.inv() * Rotation.from_quat(tuple(current.orientation))).magnitude()
        ),
    )
