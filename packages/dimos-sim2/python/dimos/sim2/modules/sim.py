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

"""The modules of the simulated world: hardware the world composes, the world a physics backend runs as, and the sensors that read it."""

import asyncio
from collections.abc import AsyncIterator, Mapping
from functools import cached_property
from threading import Event, Thread
import time
from typing import Any, cast

from pydantic import model_validator
from reactivex.disposable import Disposable

from dimos.core.coordination.blueprints import (
    Blueprint,
)
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, Mount, Mounts
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.robot.assets.model import UsdModel
from dimos.sim2.protocols.scene import Environment, scene_spawn_points
from dimos.sim2.protocols.sim import (
    Action,
    Backend,
    HardwareSpec,
    SimulatedRobot,
    SimulatedRobotSpec,
    SimulatedWorldSpec,
    WorldMirror,
    compose_world,
    meeting,
    on_mount,
    read_actions,
    validate,
)
from dimos.sim2.protocols.world_msgs.WorldAction import WorldAction
from dimos.sim2.protocols.world_msgs.WorldObservations import WorldObservations
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class SimHardware(HardwareModule):
    """Hardware the world composes into itself: it says what holds it, and poses its USD's moving edges."""

    @rpc
    def attached_to(self) -> str | None:
        """The tf frame this hardware is mounted on, or None if nothing holds it."""
        return self.namespace if self.config.attached_to is not None else None

    def moving_transforms(
        self, positions: Mapping[str, float] | None = None, ts: float | None = None
    ) -> list[Transform]:
        """The USD's edges that move, at ``positions`` (the USD's own names; one not named sits at zero)."""
        return self._usd_edges_as_namespaced_transforms(
            self.tf_usd.moving_transforms(positions), ts
        )


class SimWorldConfig(HardwareModuleConfig):
    # The scene the world is built on: its USD is this hardware's, its spawn points its mounts.
    env: Environment

    @model_validator(mode="before")
    @classmethod
    def _usd_of_env(cls, values: Any) -> Any:
        if isinstance(values, dict) and "usd" not in values and "env" in values:
            return {**values, "usd": values["env"].usd()}
        return values

    @model_validator(mode="after")
    def _check_spawn_points(self) -> "SimWorldConfig":
        # Refuses a scene with no spawn points, or one whose spawn point has no volume.
        scene_spawn_points(self.usd.usd, self.usd.asset_root)
        return self


class SimWorld(SimHardware):
    """A physics backend's module, and the scene's hardware (the one everything mounts onto): builds its backend from the running hardware, steps it, publishes it and applies the actions sent to it."""

    config: SimWorldConfig
    world_actions: In[WorldAction]
    world_observations: Out[WorldObservations]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._backend: Backend | None = None
        self._built = Event()
        self._composed = Event()
        self._world_usd = ""
        self._failure: Exception | None = None

    @classmethod
    def mounts_of(cls, config: HardwareModuleConfig) -> Mounts:
        return cast("SimWorldConfig", config).env.mounts

    @cached_property
    def _static_edges(self) -> list[Transform]:
        """The edges from the scene's root to each spawn point: a real room publishes no furniture, and the world USD places it."""
        transforms = super()._static_edges
        parent_of = {t.child_frame_id: t.frame_id for t in transforms}
        needed: set[str] = set()
        for mount in self.mounts_of(self.config):
            frame = self.tf_frames[mount]
            while frame in parent_of and frame not in needed:
                needed.add(frame)
                frame = parent_of[frame]
        return [t for t in transforms if t.child_frame_id in needed]

    async def main(self) -> AsyncIterator[None]:
        self.world_actions.subscribe(self._on_actions)
        running = asyncio.create_task(self._run())
        yield
        running.cancel()

    @rpc
    def on_system_modules(self, modules: list[Any]) -> None:
        simulated = [robot.simulated_robot() for robot in meeting(SimulatedRobotSpec, modules)]
        validate(simulated)
        hardware = meeting(HardwareSpec, modules)
        # Built on its own thread: a big scene takes minutes, longer than the coordinator waits on this hook.
        Thread(
            target=self._compose_and_build,
            args=(hardware, simulated),
            name="sim2_build",
            daemon=True,
        ).start()

    def _compose_and_build(self, hardware: list[Any], simulated: list[SimulatedRobot]) -> None:
        try:
            started = time.monotonic()
            world = compose_world(hardware)
            # Sensors build their views from the composed world alone, so they start on it while the backend builds.
            self._world_usd = world.usd
            self._composed.set()
            composed = time.monotonic()
            self._backend = self._build(world, simulated)
            # The first frame exists before anyone can ask for a snapshot, so a snapshot always has one.
            self._first_frame = self._backend.frame()
            logger.info(
                f"sim2: the world composed in {composed - started:.1f} s, built in {time.monotonic() - composed:.1f} s"
            )
        except Exception as error:
            logger.exception("sim2: building the world failed")
            self._failure = error
        finally:
            self._composed.set()
            self._built.set()

    @rpc
    def get_world_usd(self) -> str:
        """The one USD of the whole world: the scene with every hardware's USD at its mount."""
        self._composed.wait()
        if self._failure is not None:
            raise self._failure
        return self._world_usd

    @rpc
    def snapshot(self) -> dict[str, Any]:
        self._built.wait()
        if self._failure is not None:
            raise self._failure
        assert self._backend is not None
        return self._backend.snapshot()

    @rpc
    def frame_on_body(self, frame: str) -> tuple[str, list[float]]:
        """The entity whose body holds tf frame ``frame`` fixed, and where the frame sits on that body (x, y, z, qx, qy, qz, qw): a body state of the entity is then the frame's too."""
        self._built.wait()
        if self._failure is not None:
            raise self._failure
        assert self._backend is not None
        return self._backend.frame_on_body(frame)

    def _build(self, world: UsdModel, simulated: list[SimulatedRobot]) -> Backend:
        raise NotImplementedError

    async def _run(self) -> None:
        """Step and publish the world, once it is built."""
        raise NotImplementedError

    def _on_actions(self, message: WorldAction) -> None:
        backend = self._backend
        if backend is None:
            return
        try:
            actions = read_actions(message, backend.world)
        except (KeyError, ValueError) as error:
            logger.warning(f"sim2: an action this world cannot read: {error}")
            return
        backend.apply(actions)
        self._applied(actions)

    def _applied(self, actions: list[Action]) -> None:
        """Called with the actions just applied."""

    @rpc
    def stop(self) -> None:
        super().stop()
        # Releases a caller blocked on a world that is never going to be built.
        self._built.set()
        self._composed.set()
        if self._backend is not None:
            self._backend.close()
            self._backend = None


class SimSensorConfig(HardwareModuleConfig):
    # Seconds a reading's stamp (the world time it read) may be off wall time and still go out; None is one sample period.
    stamp_tolerance: float | None = None


class SimSensor(SimHardware):
    """Stamps each reading with the world time it read, which is wall time when the world keeps up; a reading too far off it is not sent."""

    world: SimulatedWorldSpec
    world_observations: In[WorldObservations]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # The streams whose last reading was too far off wall time, warned about once until one is not.
        self._late: set[str] = set()

    @classmethod
    def attach(cls, mount: Mount, **kwargs: Any) -> "Blueprint":
        """This sensor on ``mount``, as HardwareModule.attach puts it, still reaching the one simulated world."""
        return on_mount(cls.blueprint(**kwargs, attached_to=mount.name), mount)

    @property
    def frame_id(self) -> str:
        """The sensor's frame: its USD's root link, under its namespace."""
        return self.tf_frames[self.config.usd.root_link]

    def publish_moving_tf(self, ts: float) -> None:
        """Publish its USD's moving edges (at zero: a sensor drives no joint) stamped ``ts``, so a sensor USD with a joint keeps it on tf."""
        transforms = self.moving_transforms(ts=ts)
        if transforms:
            self.publish_tf(*transforms)

    def on_time(self, stream: str, stamp: float, period: float, tolerance: float | None) -> bool:
        """Whether a ``stream`` reading stamped ``stamp`` is within ``tolerance`` (None: ``period``) of wall time: one that is not, the real sensor would have missed."""
        off = time.time() - stamp
        if abs(off) <= (period if tolerance is None else tolerance):
            self._late.discard(stream)
            return True
        if stream not in self._late:
            self._late.add(stream)
            logger.warning(
                f"{self.frame_id} {stream}: the world is {off:.3f} s off wall time, so its readings are dropped until it is back"
            )
        return False

    def wait_for_world(self) -> bool:
        """Until the world's first frame arrives (it sends one only once built, so its rpcs then answer at once) or this sensor stops; whether the world came."""
        arrived, stopped = Event(), Event()
        self.register_disposable(Disposable(stopped.set))
        self.register_disposable(Disposable(arrived.set))
        unsubscribe = self.world_observations.subscribe(lambda _frame: arrived.set())
        arrived.wait()
        unsubscribe()
        return not stopped.is_set()

    def mirror_world(self) -> WorldMirror:
        world = WorldMirror()
        world.subscribe(self.world_observations, self.world.snapshot)
        self.register_disposable(Disposable(world.close))
        # Stopping releases a wait for a world that never sent a frame.
        self.register_disposable(Disposable(world.built.set))
        return world
