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

"""Time-align a measured pelvis with independently delivered gyro and encoder samples."""

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import FloatArray, RootState, finite, quaternion
from dimos.control.holosoma.root_pose import (
    CaptureClock,
    FusedAttitudeHistory,
    ImuHistory,
    predict_root,
    root_innovation,
    validate_root,
)
from dimos.control.tasks.g1_holosoma_task.config import HolosomaConfig
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.robot.unitree.g1.config import G1
from dimos.robot.unitree.g1.control_safety import FEEDBACK_TIMEOUT_SECONDS
from dimos.robot.unitree.g1.lio import simulated_pelvis_imu_offset


class RootFeedback:
    """The control task holds its lock while reading or updating this history.

    Accepted timestamps refer to acquisition. Delayed gyro callbacks never
    renew the original arrival time. The task owns all stop and recovery decisions.
    """

    def __init__(self, config: HolosomaConfig) -> None:
        self.config = config
        self.reason: str | None = None
        self.odom: Odometry | None = None
        self.received_at = -float("inf")
        self.clock = CaptureClock()
        self.gyro: FusedAttitudeHistory | ImuHistory = (
            FusedAttitudeHistory(FEEDBACK_TIMEOUT_SECONDS)
            if config.root_alignment_source == "odometry"
            else ImuHistory()
        )
        self._lever = (
            simulated_pelvis_imu_offset()
            if config.simulation and config.root_alignment_source == "premap"
            else None
        )
        self.pending: tuple[Odometry, float] | None = None
        self.deferred = 0
        self.max_gyro_lag_s = 0.0
        self.innovation: tuple[float, float] | None = None

    def receive(self, msg: Odometry, received: float, t_now: float) -> None:
        """Only commit an estimate once the gyro spans both capture times."""
        if self.config.root_frame and msg.frame_id != self.config.root_frame:
            self.reason = f"Wrong root frame {msg.frame_id!r}, expected {self.config.root_frame!r}"
            return
        if self.config.pelvis_frame and msg.child_frame_id != self.config.pelvis_frame:
            self.reason = f"Root pose must describe pelvis {self.config.pelvis_frame!r}"
            return
        validate_root(msg)
        if self.config.root_source != "simulator_truth":
            age = self.clock.age(msg.ts, t_now)
            if age is not None and age > self.config.root_timeout:
                raise ValueError(
                    f"Estimated root capture expired ({age * 1000:.1f} ms); restart and realign"
                )
            # The three channels have independent delivery times. Only
            # buffer a lead that a continuous gyro history could cover.
            # Never consume a pose ahead of the encoder tolerance.
            ahead = age is not None and age < -self.config.root_future_tolerance
            if ahead and age is not None and age < -self.gyro.maximum_gap:
                raise ValueError(
                    "Estimated root capture is ahead of encoder clock; check timestamp domains"
                )
            if self.odom is not None and msg.ts < self.odom.ts:
                raise ValueError("Estimated root capture time moved backwards; restart and realign")
            end = self.gyro.latest_capture
            if self.odom is None and (end is None or self.gyro.samples[0][0] > msg.ts + 1e-6):
                self.reason = "Waiting for a first gyro-bracketed root"
                return
            if end is None:
                raise ValueError("Missing gyro history for localization")
            if self.pending is not None:
                if msg.ts == self.pending[0].ts:
                    return
                raise ValueError("Pelvis gyro has not covered the preceding root capture")
            if end < msg.ts or ahead:
                # Odometry and IMU are independent topics. A camera
                # callback may win the task lock before the matching
                # gyro callback. Never extrapolate or move the deadline.
                self.pending = msg, received
                self.deferred += 1
                self.max_gyro_lag_s = max(self.max_gyro_lag_s, msg.ts - end)
                return
            if self.odom is not None and msg.ts > self.odom.ts:
                self.innovation = root_innovation(
                    self.odom, msg, self.gyro.rotation(self.odom.ts, msg.ts)
                )
                position, orientation = self.innovation
                if (
                    position > self.config.root_position_innovation
                    or orientation > self.config.root_orientation_innovation
                ):
                    raise ValueError(
                        f"Estimated root discontinuity ({position:.3f} m, {orientation:.3f} rad); restart and realign"
                    )
        if self.odom is not None and msg.ts <= self.odom.ts:
            return
        self.odom, self.received_at = msg, received
        self.reason = None

    def ready(self) -> tuple[Odometry, float] | None:
        if self.pending is None:
            return None
        root, received = self.pending
        end = self.gyro.latest_capture
        encoder = self.clock.capture
        if (
            end is not None
            and end >= root.ts
            and encoder is not None
            and encoder >= root.ts - self.config.root_future_tolerance
        ):
            self.pending = None
            return root, received
        return None

    def add_gyro(self, msg: Imu) -> None:
        if self.config.pelvis_frame and msg.frame_id != self.config.pelvis_frame:
            raise ValueError("Estimated root validation requires pelvis-frame gyro")
        self.gyro.add(msg)

    def problem(self, now: float) -> str | None:
        if self.odom is None or not 0 <= now - self.received_at < self.config.root_timeout:
            return "Global root pose expired; fallback has not been qualified"
        if self.config.root_source != "simulator_truth":
            age = self.clock.age(self.odom.ts, now)
            if age is None:
                return "Waiting for encoder capture clock to validate estimated root age"
            if age > self.config.root_timeout:
                return f"Estimated root capture expired ({age * 1000:.1f} ms); restart and realign"
            if age < -self.config.root_future_tolerance:
                return "Estimated root capture is ahead of encoder clock; check timestamp domains"
        return None

    def sample(self) -> tuple[RootState, FloatArray]:
        """Rotate velocity at capture and advance orientation with measured gyro."""
        odom = self.odom
        assert odom is not None
        if isinstance(self.gyro, FusedAttitudeHistory):
            end = self.gyro.latest_capture
            if end is None or not 0 <= end - odom.ts < self.config.root_timeout:
                raise ValueError("No timely G1 attitude for the latest lidar capture")
            position, attitude = predict_root(odom, end, self.gyro.rotation(odom.ts, end))
            velocity = Rotation.from_quat(tuple(odom.orientation)).apply(
                tuple(odom.linear_velocity)
            )
            # The local MID-360 frame starts at its IMU. Only height above
            # the startup floor is needed by the locomotion reference.
            position[2] += G1.internal_odom_offsets["mid360_link"].z
            return RootState(position, velocity), attitude.as_quat(scalar_first=True)
        if self._lever is not None:
            end = self.gyro.latest_capture
            if end is None:
                raise ValueError("Missing pelvis IMU for map-relative control")
            position, velocity, attitude = self.gyro.propagate(
                odom, end, self._lever, max_age=self.config.root_timeout
            )
            return RootState(position, velocity), attitude.as_quat(scalar_first=True)
        quat = quaternion(
            np.array(
                [
                    odom.orientation.w,
                    odom.orientation.x,
                    odom.orientation.y,
                    odom.orientation.z,
                ]
            ),
            "root orientation",
        )
        rotation = Rotation.from_quat(quat, scalar_first=True)
        root = RootState(
            finite(np.array([odom.x, odom.y, odom.z]), (3,), "root position"),
            finite(rotation.apply([odom.vx, odom.vy, odom.vz]), (3,), "world root velocity"),
        )
        if self.config.root_source != "simulator_truth":
            # The scan pose is older than proprioception. Integrate
            # captured gyro for the policy's current orientation;
            # retain the original pose age and world linear velocity.
            quat = self.gyro.orientation(odom).as_quat(scalar_first=True)
        return root, quat
