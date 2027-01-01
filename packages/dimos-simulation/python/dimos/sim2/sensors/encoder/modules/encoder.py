# Copyright 2026-2027 Dimensional Inc.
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

"""Encoder acquisition from selected joint truth; no actuator feedback shortcut."""

from dataclasses import dataclass
from typing import Any

import numpy as np

from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.publication import PublicationRate
from dimos.sim2.sensors.measurement import public_measurement
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import joint_names, joint_rows, measured_ns

# The encoders' child of a seed's noise streams, so an IMU with the same seed draws other noise (its own is the root stream).
NOISE_STREAM = (1,)


@dataclass(frozen=True)
class EncoderConfig:
    # None selects the complete published set in scene order.
    joints: tuple[str, ...] | None
    hz: float = 500
    offset: float = 0
    resolution: float = 0
    noise_std: float = 0
    seed: int = 0


class EncoderModuleConfig(ModuleConfig):
    sensor: EncoderConfig
    publish_sim_time: bool = False


class SimJointEncoderModule(Module):
    config: EncoderModuleConfig
    observations: In[WorldState]
    joint_state: Out[JointState]
    sim_joint_state: Out[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        sensor = self.config.sensor
        self._sampling = Acquisition(sensor.hz)
        self._publication_rate = PublicationRate(self, "joint_state", sensor.hz)
        # The last reading, and its acquisition (source and time): a repeat of it is that reading again.
        self._last: JointState | None = None
        self._last_acquisition: tuple[int, int] | None = None
        if (
            (
                sensor.joints is not None
                and (not sensor.joints or len(set(sensor.joints)) != len(sensor.joints))
            )
            or not np.isfinite((sensor.offset, sensor.resolution, sensor.noise_std)).all()
            or min(sensor.resolution, sensor.noise_std, sensor.seed) < 0
        ):
            raise ValueError("invalid encoder joint selection/calibration")

    def measure(self, truth: WorldState) -> JointState | None:
        sensor = self.config.sensor
        acquisition = (truth.sequence, measured_ns(truth))
        if self._last is not None and acquisition == self._last_acquisition:
            return self._last
        if not self._sampling.due(truth):
            return None
        paths, rows = joint_names(truth), joint_rows(truth)
        names = paths if sensor.joints is None else sensor.joints
        indices = (
            list(range(len(names)))
            if sensor.joints is None
            else [paths.index(name) for name in names]
        )
        position = rows[indices, 0] + sensor.offset
        seed = np.random.SeedSequence([sensor.seed, measured_ns(truth)], spawn_key=NOISE_STREAM)
        rng = np.random.default_rng(seed)
        position += rng.normal(0, sensor.noise_std, len(indices))
        if sensor.resolution:
            position = np.round(position / sensor.resolution) * sensor.resolution
        # Velocity is an explicitly ideal encoder channel; effort is NOT measured.
        sample = JointState(
            name=list(names),
            position=position.tolist(),
            velocity=rows[indices, 1].tolist(),
            effort=[],
            ts=measured_ns(truth) / NS_PER_SECOND,
        )
        self._last = sample
        self._last_acquisition = acquisition
        return self._last

    async def handle_observations(self, truth: WorldState) -> None:
        self._publication_rate.received()
        sample = self.measure(truth)
        if sample is not None:
            if self.config.publish_sim_time:
                self.sim_joint_state.publish(sample)
            self.joint_state.publish(public_measurement(truth, sample))
            self._publication_rate.published()
