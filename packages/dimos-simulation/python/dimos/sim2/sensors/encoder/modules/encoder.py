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

"""Encoder acquisition from selected joint truth; no actuator feedback shortcut."""

from dataclasses import dataclass
from typing import Any, ClassVar

import numpy as np

from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.sim2.projection import public_measurement
from dimos.sim2.publication import PublicationRate
from dimos.sim2.sensors.sampling import Acquisition, same_acquisition
from dimos.sim2.state import entity_id, entity_paths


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
    # Preserve 40 ms of 200 Hz observations when the worker wakes up late.
    input_queue_depths: ClassVar[dict[str, int]] = {"observations": 8}

    config: EncoderModuleConfig
    observations: In[WorldState]
    joint_state: Out[JointState]
    sim_joint_state: Out[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        c = self.config.sensor
        self._sampling = Acquisition(c.hz)
        self._publication_rate = PublicationRate(self, "joint_state", c.hz)
        self._last: JointState | None = None
        self._last_header: SampleHeader | None = None
        if (
            (c.joints is not None and (not c.joints or len(set(c.joints)) != len(c.joints)))
            or not np.isfinite((c.offset, c.resolution, c.noise_std)).all()
            or min(c.resolution, c.noise_std, c.seed) < 0
        ):
            raise ValueError("invalid encoder joint selection/calibration")

    def measure(self, truth: WorldState) -> JointState | None:
        c = self.config.sensor
        if self._last is not None and same_acquisition(truth.header, self._last_header):
            return self._last
        if not self._sampling.due(truth.header):
            return None
        if c.joints is None:
            paths = entity_paths(truth)
            joints = truth.joints
            names = [paths[j.entity_id] for j in joints]
        else:
            by_id = {j.entity_id: j for j in truth.joints}
            names = list(c.joints)
            joints = [by_id[entity_id(name)] for name in names]
        position = np.array([j.position for j in joints]) + c.offset
        # Give encoders a distinct stream from the IMU at the same seed and tick.
        seed = np.random.SeedSequence(
            [c.seed, truth.header.sequence, truth.header.time_ns], spawn_key=(1,)
        )
        rng = np.random.default_rng(seed)
        position += rng.normal(0, c.noise_std, len(joints))
        if c.resolution:
            position = np.round(position / c.resolution) * c.resolution
        # Velocity is an explicitly ideal encoder channel; effort is NOT measured.
        sample = JointState(
            name=names,
            position=position.tolist(),
            velocity=[j.velocity for j in joints],
            effort=[],
            ts=truth.header.time_ns / 1e9,
        )
        self._last = sample
        self._last_header = truth.header
        return self._last

    async def handle_observations(self, truth: WorldState) -> None:
        self._publication_rate.begin()
        sample = self.measure(truth)
        if sample is not None:
            if self.config.publish_sim_time:
                self.sim_joint_state.publish(sample)
            self.joint_state.publish(
                public_measurement(truth, sample, use_sim_time=self.clock.simulated)
            )
            self._publication_rate.published()
