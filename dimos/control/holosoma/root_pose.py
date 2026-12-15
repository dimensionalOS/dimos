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


class _CaptureHistory:
    """Timestamped pelvis measurements shared by both attitude sources."""

    def __init__(self, maximum_gap: float = 0.02) -> None:
        self.samples: deque[tuple[float, NDArray[np.float64]]] = deque(maxlen=1500)
        self.maximum_gap = maximum_gap

    @property
    def latest_capture(self) -> float | None:
        return self.samples[-1][0] if self.samples else None


class ImuHistory(_CaptureHistory):
    """Integrate captured pelvis rates, never the device's absolute orientation."""

    def add(self, msg: Imu) -> None:
        reading = np.array([*msg.angular_velocity, *msg.linear_acceleration], dtype=float)
        if not np.isfinite(msg.ts) or not np.isfinite(reading).all():
            raise ValueError(
                "Pelvis gyro capture, angular velocity and acceleration must be finite"
            )
        if not self.samples or msg.ts > self.samples[-1][0]:
            self.samples.append((msg.ts, reading))

    def orientation(self, root: Odometry) -> Rotation:
        end = self.latest_capture
        if end is None:
            raise ValueError("Missing pelvis gyro history for root orientation")
        return Rotation.from_quat(tuple(root.orientation)) * self.rotation(root.ts, end)

    def _window(self, start: float, end: float) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        if not np.isfinite((start, end)).all() or end < start or not self.samples:
            raise ValueError("Missing pelvis gyro history for root validation")
        if start < self.samples[0][0] - 1e-6 or end > self.samples[-1][0] + 1e-6:
            raise ValueError("Pelvis gyro history does not bracket root capture times")
        # Only copy the samples spanning this scan, including both brackets.
        window: list[tuple[float, NDArray[np.float64]]] = []
        for sample in reversed(self.samples):
            if sample[0] >= end:
                window.clear()
            window.append(sample)
            if sample[0] <= start:
                break
        stamps = np.array([s[0] for s in reversed(window)])
        if np.any(np.diff(stamps) > self.maximum_gap + 1e-6):
            raise ValueError("Pelvis gyro capture gap is too large for root validation")
        samples = np.array([s[1] for s in reversed(window)])
        times = np.r_[start, stamps[(stamps > start) & (stamps < end)], end]
        values = np.column_stack([np.interp(times, stamps, axis) for axis in samples.T])
        return times, values

    def rotation(self, start: float, end: float) -> Rotation:
        times, readings = self._window(start, end)
        result = Rotation.identity()
        rates = (readings[1:, :3] + readings[:-1, :3]) / 2
        for delta in Rotation.from_rotvec(rates * np.diff(times)[:, None]):
            result = result * delta
        return result

    def propagate(
        self, root: Odometry, end: float, lever: NDArray[np.float64], *, max_age: float
    ) -> tuple[NDArray[np.float64], NDArray[np.float64], Rotation]:
        """Advance a measured pelvis to a bracketed IMU stamp without renewing the fix.

        The accelerometer measures specific force at the IMU, offset from the pelvis.
        Integrate at that point, then remove the rotated arm and its tangential speed.
        The initial velocity and angular rates are in the pelvis frame.
        """
        if end - root.ts > max_age + 1e-6:
            raise ValueError("Inertial update exceeded the LiDAR capture deadline")
        times, readings = self._window(root.ts, end)
        dt = np.diff(times)
        rates = (readings[1:, :3] + readings[:-1, :3]) / 2
        initial = Rotation.from_quat(tuple(root.orientation))
        rotations = [initial]
        for delta in Rotation.from_rotvec(rates * dt[:, None]):
            rotations.append(rotations[-1] * delta)
        current = rotations[-1]
        acceleration = Rotation.concatenate(rotations).apply(readings[:, 3:]) - [0, 0, 9.81]
        increments = (acceleration[:-1] + acceleration[1:]) * (dt * 0.5)[:, None]
        velocity = initial.apply(tuple(root.linear_velocity) + np.cross(readings[0, :3], lever))
        # Integrate the first moment of linearly interpolated acceleration.
        # Earlier acceleration acts on position for longer than later samples.
        displacement = (end - times[:-1] - dt / 2) @ increments
        displacement += (dt**2 / 12) @ (acceleration[:-1] - acceleration[1:])
        position = (
            np.array(tuple(root.position))
            + velocity * (end - root.ts)
            + displacement
            + initial.apply(lever)
            - current.apply(lever)
        )
        velocity += increments.sum(axis=0) - current.apply(np.cross(readings[-1, :3], lever))
        if not np.isfinite((position, velocity)).all():
            raise ValueError("Invalid inertial pelvis state")
        return position, velocity, current


class FusedAttitudeHistory(_CaptureHistory):
    """Relative motion between firmware-fused attitudes, independent of IMU world yaw.

    The G1 already integrates gyro at the sensor rate. A dropped transport
    sample does not remove that rotation from the next absolute reading.
    """

    def __init__(self, feedback_timeout: float) -> None:
        super().__init__()
        self._timeout = feedback_timeout

    def add(self, msg: Imu) -> None:
        quat = np.array(tuple(msg.orientation), dtype=float)
        if not np.isfinite(msg.ts) or not abs(np.linalg.norm(quat) - 1.0) <= 1e-3:
            raise ValueError("Invalid fused G1 pelvis attitude")
        if not self.samples or msg.ts > self.samples[-1][0]:
            self.samples.append((msg.ts, quat))

    def _attitude(self, capture: float) -> Rotation:
        # Only interpolate the two surrounding attitudes. Never bridge a
        # feedback timeout or extrapolate a pose beyond the newest reading.
        upper = None
        for ts, q in reversed(self.samples):
            if abs(ts - capture) < 1e-6:
                return Rotation.from_quat(q)
            if ts > capture:
                upper = (ts, q)
                continue
            if upper is None or upper[0] - ts >= self._timeout:
                break
            first = Rotation.from_quat(q)
            relative = first.inv() * Rotation.from_quat(upper[1])
            weight = (capture - ts) / (upper[0] - ts)
            return first * Rotation.from_rotvec(weight * relative.as_rotvec())
        raise ValueError("No fresh fused pelvis attitudes bracketing the lidar capture")

    def rotation(self, start: float, end: float) -> Rotation:
        if end < start:
            raise ValueError("Fused pelvis capture interval reversed")
        # A series of fresh readings can span several scans. A single
        # discontinuity within it must never be hidden by fresh endpoints.
        previous = end
        for stamp, _ in reversed(self.samples):
            if stamp > end:
                continue
            if previous - max(stamp, start) >= self._timeout:
                raise ValueError("Fused pelvis feedback timeout")
            if stamp <= start:
                break
            previous = stamp
        return self._attitude(start).inv() * self._attitude(end)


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
