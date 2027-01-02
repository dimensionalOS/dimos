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

"""Plan position commands for identification, independently of the plant and driver."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint


@dataclass(frozen=True)
class Tone:
    """Windowed sinusoid. Set sweep_hz_s for a linear frequency sweep."""

    amplitude: float
    frequency_hz: float
    phase_rad: float = 0.0
    sweep_hz_s: float = 0.0

    def offset(self, times: NDArray[np.float64]) -> NDArray[np.float64]:
        end_hz = self.frequency_hz + self.sweep_hz_s * times[-1]
        if (
            not 0 < min(self.frequency_hz, end_hz)
            or max(self.frequency_hz, end_hz) >= 0.5 / times[1]
        ):
            raise ValueError("Tone frequencies must be positive and below the Nyquist frequency")
        cycles = times * (self.frequency_hz + 0.5 * self.sweep_hz_s * times)
        envelope: NDArray[np.float64] = np.sin(np.pi * times / times[-1]) ** 2
        envelope[[0, -1]] = 0.0
        wave: NDArray[np.float64] = np.sin(2 * np.pi * cycles + self.phase_rad)
        return self.amplitude * envelope * wave


@dataclass(frozen=True)
class VelocitySweep:
    """Out and back with constant-speed sections and linear velocity ramps.

    Peak displacement is velocity * (duration / 2 - ramp_s). A negative
    velocity reverses the order. The output is still a position command.
    """

    velocity: float
    ramp_s: float

    def offset(self, times: NDArray[np.float64]) -> NDArray[np.float64]:
        leg = times[-1] / 2
        if not 0 < self.ramp_s < leg / 2:
            raise ValueError("Each leg needs two ramps and a constant-speed interval")
        t = np.minimum(times, times[-1] - times)
        # Integrate the trapezoid up to the nearest end of the outward leg.
        u = np.minimum(t, leg - t)
        distance = np.where(u < self.ramp_s, u**2 / (2 * self.ramp_s), u - self.ramp_s / 2)
        return self.velocity * np.where(t < leg / 2, distance, leg - self.ramp_s - distance)


Signals = Mapping[str, Sequence[Tone | VelocitySweep]]


@dataclass(frozen=True)
class Excitation:
    """Position-only experiments around a device's ordered holding targets.

    Specify the command period and number of intervals on the device clock.
    The robot supplies feasible holding targets, independent drive coordinates
    and amplitudes. Both endpoints are included. Other inputs stay at their
    holding targets even when mechanical coupling moves those joints.
    """

    hold: Mapping[str, float]
    period_ns: int
    intervals: int

    def trajectory(self, signals: Signals) -> JointTrajectory:
        """Sum the requested offsets per axis. An empty mapping gives a static hold."""
        if self.period_ns <= 0 or self.intervals < 2:
            raise ValueError("Excitation requires a positive period and an interior sample")
        times = np.arange(self.intervals + 1, dtype=np.int64) * self.period_ns / 1e9
        names = list(self.hold)
        positions = np.tile(np.array(list(self.hold.values()), dtype=np.float64), (len(times), 1))
        for name, components in signals.items():
            column = names.index(name)
            for component in components:
                positions[:, column] += component.offset(times)
        return JointTrajectory(
            joint_names=names,
            points=[
                TrajectoryPoint(time_from_start=float(t), positions=q.tolist())
                for t, q in zip(times, positions, strict=True)
            ],
        )

    def independent(self, signals: Signals) -> dict[str, JointTrajectory]:
        """Vary one input at a time, keeping the complete command order in every trial."""
        return {name: self.trajectory({name: components}) for name, components in signals.items()}
