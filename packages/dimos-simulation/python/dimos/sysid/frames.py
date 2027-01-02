# Copyright 2027 Dimensional Inc.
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

"""Measured motion of an attachment frame for subsystem identification."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import interp1d
from scipy.spatial.transform import Rotation, Slerp
from typing_extensions import Self

from dimos.sysid.identification import Array


@dataclass(frozen=True)
class FrameMotion:
    """World-from-frame orientation and world vectors at the frame origin.

    Times are seconds relative to the replay start. Acceleration is physical
    acceleration in m/s². Angular quantities use radians. Absolute translation
    and constant linear velocity do not affect internal dynamics.
    """

    time_s: Array
    orientation: Rotation
    linear_acceleration: Array
    angular_velocity: Array
    angular_acceleration: Array

    @classmethod
    def from_imu(
        cls,
        time_s: Array,
        orientation: Rotation,
        specific_force: Array,
        gyro: Array,
        gravity: Array,
    ) -> Self:
        """Convert local accelerometer and gyro samples at the IMU origin."""
        return cls(
            time_s,
            orientation,
            orientation.apply(specific_force) + gravity,
            orientation.apply(gyro),
            orientation.apply(np.gradient(gyro, time_s, axis=0)),
        )

    def at_frame(
        self,
        position: Array,
        orientation: Rotation,
        linear_velocity: Array,
        angular_velocity: Array,
    ) -> Self:
        """Transport to a measured child, e.g. through a moving waist.

        All arguments are relative to this frame, in its axes. Supply the
        child's origin, orientation and twist from measured forward kinematics.
        Differentiate measured rates on their own clock before resampling.
        """
        rotate = self.orientation.apply
        r = rotate(position)
        w = self.angular_velocity
        return type(self)(
            self.time_s,
            self.orientation * orientation,
            self.linear_acceleration
            + np.cross(self.angular_acceleration, r)
            + np.cross(w, np.cross(w, r))
            + 2 * np.cross(w, rotate(linear_velocity))
            + rotate(np.gradient(linear_velocity, self.time_s, axis=0)),
            w + rotate(angular_velocity),
            self.angular_acceleration
            + np.cross(w, rotate(angular_velocity))
            + rotate(np.gradient(angular_velocity, self.time_s, axis=0)),
        )

    def orientation_only(self) -> Self:
        """Keep the changing gravity direction and omit inertial loads."""
        zeros = np.zeros_like(self.linear_acceleration)
        return type(self)(self.time_s, self.orientation, zeros, zeros, zeros)

    def sample(self, time_s: Array) -> Self:
        """Interpolate the measured frame at solver boundaries inside the capture."""
        vectors = np.stack(
            (self.linear_acceleration, self.angular_velocity, self.angular_acceleration)
        )
        sampled = interp1d(self.time_s, vectors, axis=1, bounds_error=True)(time_s)
        return type(self)(time_s, Slerp(self.time_s, self.orientation)(time_s), *sampled)
