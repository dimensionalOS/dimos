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

"""Dex1 IO through sim2 world actions, sharing the hardware command contract."""

import asyncio
from collections.abc import AsyncGenerator, AsyncIterator
from contextlib import suppress
import time
from typing import Any, ClassVar, Self

from pydantic import Field, model_validator

from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.hardware.end_effectors.unitree.dex1.base import Dex1Base, Dex1Config
from dimos.msgs.raw.control_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import SimulatedRobot, SimulatedWorldSpec
from dimos.sim2.projection import DeviceState, JointTargets
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


class Dex1SimConfig(Dex1Config):
    pad_friction: float | None = Field(default=None, gt=0, le=3)

    @model_validator(mode="after")
    def apply_pad_material(self) -> Self:
        """Bind the measured sliding coefficient only to the two finger colliders."""
        if self.pad_friction is None:
            return self
        pxr = load_pxr()
        layer = layer_from(pxr, self.usd.usd, "Dex1 pad material", self.usd.asset_root)
        stage = pxr.Usd.Stage.Open(layer)
        root = stage.GetDefaultPrim()
        material = stage.DefinePrim(root.GetPath().AppendChild("pad_material"), "Material")
        physics = pxr.UsdPhysics.MaterialAPI.Apply(material)
        physics.CreateDynamicFrictionAttr(self.pad_friction)
        physics.CreateStaticFrictionAttr(self.pad_friction)
        for finger in ("finger_1", "finger_2"):
            collider = root.GetChild("base").GetChild(finger).GetChild("collision")
            if not collider or not collider.HasAPI(pxr.UsdPhysics.CollisionAPI):
                raise ValueError(f"Dex1 pad material requires a collision mesh on {finger}")
            collider.CreateRelationship("material:binding:physics", custom=False).SetTargets(
                [material.GetPath()]
            )
        self.usd = UsdModel.from_layer(layer.ExportToString(), self.usd.source_path)
        return self


class Dex1Sim(Dex1Base):
    config: Dex1SimConfig
    feedback_source: ClassVar[str] = "sim2"
    world: SimulatedWorldSpec
    observations: In[WorldState]
    actions: Out[ActionCommand]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._world = DeviceState()
        self._sample_ready = asyncio.Event()

    def connect(self) -> None:
        # DeviceState subscribes in main, once Module's event loop is running.
        pass

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        return SimulatedRobot(self.namespace, self.config.usd, free=False)

    async def main(self) -> AsyncGenerator[None, None]:
        loop = asyncio.get_running_loop()

        def sample(_: DeviceState) -> None:
            # Latch the same physics boundary on both wrists before waking the
            # publisher. A later frame can arrive before its event loop runs.
            self._read_motor()
            loop.call_soon_threadsafe(self._sample_ready.set)

        self._world.on_frame(sample, rate_hz=50.0)
        self._world.subscribe(self.observations, self.world.snapshot)
        async for _ in super().main():
            yield

    async def _feedback_ticks(self) -> AsyncIterator[None]:
        while True:
            # Keep checking the wall-clock watchdog if the world stops.
            with suppress(TimeoutError):
                await asyncio.wait_for(self._sample_ready.wait(), timeout=0.04)
            self._sample_ready.clear()
            yield

    def _read_motor(self) -> None:
        with self._world.lock:
            names, rows = self._world.joints(self.namespace)
            stamp = self._world.time
        joints = dict(zip(names, rows, strict=True))
        if "finger_1_joint" not in joints or "finger_2_joint" not in joints:
            return
        first, second = joints["finger_1_joint"], joints["finger_2_joint"]
        calibration = self.config.calibration
        self.receive_motor(
            calibration.motor_position(float((first[0] + second[0]) / 2)),
            float((first[1] + second[1]) / (2 * calibration.meters_per_radian)),
            float((first[2] + second[2]) * calibration.meters_per_radian),
            stamp=stamp,
        )

    def _send(self, q: float, kp: float, kd: float) -> None:
        if self._world.entity(self.namespace) is None:
            return
        calibration = self.config.calibration
        # Work conservation: one motor drives two opposed fingers.
        scale = 2 * calibration.meters_per_radian**2
        stamp = time.time() if self.config.record_motor_writes else 0.0
        self.actions.publish(
            self._world.action(
                JointTargets(
                    self.namespace,
                    ("finger_1_joint", "finger_2_joint"),
                    position=(calibration.finger_position(q),) * 2,
                    velocity=(0.0, 0.0),
                    effort=(0.0, 0.0),
                    kp=(kp / scale,) * 2,
                    kd=(kd / scale,) * 2,
                ),
            )
        )
        if self.config.record_motor_writes:
            self._record_write(stamp, q, kp, kd)
