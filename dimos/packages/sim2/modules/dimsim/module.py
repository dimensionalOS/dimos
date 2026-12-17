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

"""The DimSim backend: one SimWorld, its world run by DimSim's own engine (Rapier), stepped in real time (times ``speed``)."""

import asyncio
from collections.abc import AsyncIterator
import time
from typing import Any, ClassVar

from dimos.core.core import rpc
from dimos.core.module import ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.files.File import File
from dimos.msgs.std_msgs.String import String
from dimos.packages.sim2.modules.dimsim.backend import DimSimBackend
from dimos.packages.sim2.modules.mujoco.module import LatestPublisher
from dimos.packages.sim2.modules.mujoco.realtime import request_realtime
from dimos.packages.sim2.protocols.sim import SimulatedRobot, SimWorld
from dimos.packages.sim2.protocols.world_files import WorldFiles
from dimos.robot.assets.model import UsdModel


class DimSimSimConfig(ModuleConfig):
    # Seconds of world time per Rapier step, as DimSim's own server physics steps (50 Hz).
    timestep: float = 0.02
    speed: float = 1.0
    # Most world time one step() catches up on; past it the world runs slower than real time instead of spiralling. A step costs a few percent of its timestep, so this spans a stalled loop (an oversleep, a busy machine) rather than dropping it.
    max_burst_seconds: float = 0.1
    # Steps on real-time threads, this module's and the Deno world's (macOS time-constraint, Linux least timer slack and SCHED_FIFO when RLIMIT_RTPRIO allows), so both wake when a step falls due on a loaded machine; off leaves the OS's normal scheduling.
    realtime_thread: bool = True
    # The share of each timestep the macOS kernel lets each stepping thread compute before it drops it to normal priority for the rest of that timestep. An office step costs about 1 ms of a 20 ms timestep, so half leaves room for a catch-up burst while capping what it takes from other threads.
    realtime_cpu_share: float = 0.5


class DimSimSim(SimWorld):
    """The DimSim backend: robots are boxes DimSim's character controller slides on their x, y and yaw servos; the rest is Rapier rigid bodies."""

    config: DimSimSimConfig
    # It steps in real time: a module sharing its GIL (a Python camera rendering) holds a step up, and the time it was late is dropped.
    dedicated_worker: ClassVar[bool] = True
    render_file_request: In[String]
    file_info: Out[File]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._files: WorldFiles | None = None
        self._publisher: LatestPublisher | None = None

    async def main(self) -> AsyncIterator[None]:
        self._publisher = LatestPublisher(self.world_observations.publish)
        async for _ in super().main():
            yield

    def _build(self, world: UsdModel, simulated: list[SimulatedRobot]) -> DimSimBackend:
        self._files = WorldFiles(world.usd)
        return DimSimBackend(
            world,
            simulated,
            timestep=self.config.timestep,
            speed=self.config.speed,
            max_burst_seconds=self.config.max_burst_seconds,
            realtime_cpu_share=self.config.realtime_cpu_share
            if self.config.realtime_thread
            else None,
        )

    async def _run(self) -> None:
        await asyncio.to_thread(self._built.wait)
        backend, publisher = self._backend, self._publisher
        if not isinstance(backend, DimSimBackend) or publisher is None:
            return
        publisher.offer(self._first_frame)
        if self.config.realtime_thread:
            # The loop runs on this module's own event loop thread, so every task on that loop shares the priority.
            request_realtime(backend.timestep, self.config.realtime_cpu_share)
        backend.restart_clock()
        while True:
            # Woken when the next step falls due, so each frame goes out a step's cost after its world time.
            await asyncio.sleep(max(0.0, backend.next_step_at - time.monotonic()))
            publisher.offer(backend.step())

    async def handle_render_file_request(self, request: String) -> None:
        if self._files is None:
            return
        await self._files.answer(request.data, self.file_info.publish)

    @rpc
    def stop(self) -> None:
        super().stop()
        if self._publisher is not None:
            self._publisher.close()
            self._publisher = None
