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


"""The MuJoCo backend: one SimWorld, stepped in real time (times ``speed``)."""

import asyncio
from collections.abc import AsyncIterator
from threading import Event, Lock, Thread
from typing import Any, ClassVar

from dimos.core.core import rpc
from dimos.core.module import ModuleConfig
from dimos.packages.sim2.messages.world_msgs.WorldObservations import WorldObservations
from dimos.packages.sim2.modules.mujoco.backend import MujocoBackend
from dimos.packages.sim2.modules.mujoco.realtime import request_realtime
from dimos.packages.sim2.protocols.sim import Action, JointCommand, SimulatedRobot, SimWorld, merged
from dimos.robot.assets.model import UsdModel
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class MujocoSimConfig(ModuleConfig):
    speed: float = 1.0
    # Most sim time one step() catches up on; past it the world runs slower than real time instead of spiralling. A step costs a few percent of the sim time it covers, so this spans a stalled loop (an oversleep, a busy machine) rather than dropping it.
    max_burst_seconds: float = 0.1
    # Least change in a body's or joint's state that is sent again, so a body resting on contacts isn't resent every step.
    resend_tolerance: float = 1e-6
    # Steps on a real-time thread (macOS time-constraint, Linux least timer slack and SCHED_FIFO when RLIMIT_RTPRIO allows), so its one-timestep sleeps end on time on a loaded machine; off leaves the OS's normal scheduling, e.g. to keep a long CPU-bound world from taking a core from everything else.
    realtime_thread: bool = True
    # The share of each timestep the macOS kernel lets the stepping thread compute before it drops it to normal priority for the rest of that timestep. A step and its frame cost 0.3-0.6 ms of a 2 ms timestep, so 0.6 leaves room for a catch-up step while capping what it takes from other threads.
    realtime_cpu_share: float = 0.6
    # Fuses the scene's jointless bodies into the world body (robots and what they hang off stay), which halves a step in a furnished scene; off keeps every scene body, e.g. to look one up by name while debugging.
    fuse_static: bool = True
    # Keeps the compiled world on disk keyed by every byte it is built from, so a start on an unchanged world skips the USD read and compile (tens of seconds for an office); off builds it fresh, e.g. to time a cold start.
    cache_world: bool = True


class MujocoSim(SimWorld):
    config: MujocoSimConfig
    # It steps in real time: a sensor sharing its GIL holds a step up, and the time it was late is dropped.
    dedicated_worker: ClassVar[bool] = True

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._publisher: _LatestPublisher | None = None
        self._commanded: set[str] = set()
        self._held: set[str] = set()
        self._all_commanded = Event()

    async def main(self) -> AsyncIterator[None]:
        self._publisher = _LatestPublisher(self.world_observations.publish)
        async for _ in super().main():
            yield

    def _build(self, world: UsdModel, simulated: list[SimulatedRobot]) -> MujocoBackend:
        self._held = {robot.robot_id for robot in simulated if robot.held_until_commanded}
        return MujocoBackend(
            world,
            simulated,
            speed=self.config.speed,
            max_burst_seconds=self.config.max_burst_seconds,
            resend_tolerance=self.config.resend_tolerance,
            fuse_static=self.config.fuse_static,
            cache_world=self.config.cache_world,
        )

    async def _run(self) -> None:
        await asyncio.to_thread(self._built.wait)
        backend, publisher = self._backend, self._publisher
        assert isinstance(backend, MujocoBackend) and publisher is not None
        publisher.offer(self._first_frame)
        if self.config.realtime_thread:
            # The loop runs on this module's own event loop thread, so every task on that loop shares the priority.
            request_realtime(backend.timestep, self.config.realtime_cpu_share)
        backend.restart_clock()
        # Held still until every held robot is commanded, with the clock running so the readings its policy waits on stay fresh.
        held = True
        while True:
            if held and (not self._held or self._all_commanded.is_set()):
                held = False
                logger.info("sim2: every robot is being driven; starting the world")
            frame = backend.step(hold=held)
            publisher.offer(frame)
            await asyncio.sleep(backend.timestep)

    def _applied(self, actions: list[Action]) -> None:
        if not self._all_commanded.is_set():
            self._commanded |= {a.entity for a in actions if isinstance(a, JointCommand)}
            if self._held <= self._commanded:
                self._all_commanded.set()

    @rpc
    def stop(self) -> None:
        super().stop()
        if self._publisher is not None:
            self._publisher.close()
            self._publisher = None


class _LatestPublisher:
    """Publishes on its own thread; frames offered while one is in flight merge into the next."""

    def __init__(self, publish: Any) -> None:
        self._publish = publish
        self._pending: WorldObservations | None = None
        self._lock = Lock()
        self._wake = Event()
        self._closed = False
        self._thread = Thread(target=self._loop, name="world_observations", daemon=True)
        self._thread.start()

    def offer(self, frame: WorldObservations) -> None:
        # A frame carries only what changed, so a later one cannot stand in for it.
        with self._lock:
            self._pending = frame if self._pending is None else merged(self._pending, frame)
            self._wake.set()

    def close(self) -> None:
        self._closed = True
        self._wake.set()
        self._thread.join()

    def _loop(self) -> None:
        while True:
            self._wake.wait()
            with self._lock:
                self._wake.clear()
                frame, self._pending = self._pending, None
            if self._closed:
                return
            if frame is None:
                continue
            try:
                self._publish(frame)
            except Exception:
                logger.exception("sim2: publishing a frame failed")
