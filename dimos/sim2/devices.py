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


"""Simulated hardware discovery and shared stream names for mounted devices."""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Protocol, TypeVar, cast

from dimos.core.coordination.blueprints import (
    Blueprint,
    BlueprintProtocol,
    ChoiceAtom,
    MetaBlueprint,
)
from dimos.core.core import rpc
from dimos.core.stream import In
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, Mount
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.assets.model import UsdModel
from dimos.sim2.clock import SensorClock, SimulationConfigSpec
from dimos.sim2.projection import DeviceState
from dimos.spec.utils import Spec, get_protocol_method_signatures
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.lfs import pull_model_assets

logger = setup_logger()


@dataclass(frozen=True)
class SimulatedRobot:
    """A robot's entity in the world: its id (the robot's namespace) and its own USD."""

    robot_id: str
    model: UsdModel
    # The world holds still until this robot is commanded: a robot held up by a policy falls before it is driven.
    held_until_commanded: bool = False
    # The tf frame the robot reports its odometry in, which sensors riding it map in.
    odom_frame: str | None = None
    # Free to move on its own (a floating base the world gives it); a robot driven on its own joints off its mount is not.
    free: bool = True
    # Opt-in measured contact snapshots. Zero leaves the existing stream unchanged.
    contact_rate_hz: float = 0.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.contact_rate_hz) or self.contact_rate_hz < 0:
            raise ValueError("Contact rate must be finite and nonnegative")


def validate(simulated: Iterable[SimulatedRobot]) -> None:
    robot_ids = [d.robot_id for d in simulated]
    if len(set(robot_ids)) != len(robot_ids):
        raise ValueError(f"duplicate simulated robot ids: {sorted(robot_ids)}")
    unnamed = [d for d in simulated if not d.robot_id]
    if unnamed:
        raise ValueError(
            "a simulated robot is named by its namespace: put it in one, e.g. .namespace('g1')"
        )


class HardwareSpec(Spec, Protocol):
    """Hardware that contributes a namespaced USD at a named mount."""

    def get_usd(self) -> str: ...
    # A module can have a namespace without being mounted; this tells them apart.
    def attached_to(self) -> str | None: ...


class SimulatedWorldSpec(SimulationConfigSpec, Protocol):
    """What a simulated sensor or robot asks the world for: the one composed USD everything is in."""

    def get_world_usd(self) -> str: ...
    def snapshot(self) -> WorldState: ...


class SimulatedRobotSpec(HardwareSpec, Protocol):
    """Hardware the world moves: its body is an entity of the world, its joints the world's to drive."""

    def simulated_robot(self) -> SimulatedRobot: ...


def sim(backends: Mapping[str, Blueprint | MetaBlueprint], default: str) -> ChoiceAtom:
    """The ``sim`` choice between physics backends: ``dimos run <blueprint> --choice sim=dimsim``."""
    return ChoiceAtom(name="sim", choices=dict(backends), default=default)


def meeting(spec: type[object], modules: Iterable[Any]) -> list[Any]:
    """The running modules (as ``on_system_modules`` hands them over) that answer every rpc of ``spec``."""
    rpcs = set(get_protocol_method_signatures(spec))
    return [module for module in modules if rpcs <= set(module.rpcs)]


def simulation_sensor_clock(modules: Iterable[Any]) -> SensorClock | None:
    """Get timing only for a mixed real/simulation consumer. Never read world state."""
    sources = meeting(SimulationConfigSpec, modules)
    if not sources:
        return None
    if len(sources) != 1:
        raise ValueError("Sensor capture time requires one simulation clock")
    return SensorClock.from_world(sources[0])


BlueprintT = TypeVar("BlueprintT", bound=BlueprintProtocol)

# Every namespaced robot and sensor reaches the one simulated world on these.
SIM_STREAMS = frozenset({"observations", "actions", "tf_static"})


def on_mount(blueprint: BlueprintT, mount: Mount, shared: Iterable[str] = ()) -> BlueprintT:
    """``blueprint`` (a robot attached to ``mount`` and the hardware on it) under the mount's name, as attach() puts one module, with whichever SIM_STREAMS it has shared."""
    names = _stream_names(cast("Blueprint | MetaBlueprint | ChoiceAtom", blueprint))
    shared = SIM_STREAMS.intersection(names).union(shared)
    return blueprint.namespace(mount.name, shared=shared)


def _stream_names(blueprint: Blueprint | MetaBlueprint | ChoiceAtom) -> set[str]:
    """Every stream name a blueprint's modules have, in any of its choices."""
    if isinstance(blueprint, ChoiceAtom):
        return set().union(*map(_stream_names, blueprint.choices.values()))
    if isinstance(blueprint, MetaBlueprint):
        return set().union(*map(_stream_names, blueprint.blueprints))
    return {
        name
        for atom in blueprint.blueprints
        for stream in atom.streams
        if isinstance(
            name := blueprint.remapping_map.get((atom.name, stream.name), stream.name), str
        )
    }


class SimSensorConfig(HardwareModuleConfig):
    # Seconds a reading's stamp (the world time it read) may be off acquisition time and still go out; None is one sample period.
    stamp_tolerance: float | None = None


class SimSensor(HardwareModule):
    """Publish only readings within tolerance on the shared sensor clock."""

    world: SimulatedWorldSpec
    observations: In[WorldState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # The streams whose last reading was too far off wall time, warned about once until one is not.
        self._late: set[str] = set()
        self._sensor_clock = SensorClock.start()

    @rpc
    def build(self) -> None:
        super().build()
        self._sensor_clock = SensorClock.from_world(self.world)

    @classmethod
    def attach(cls, mount: Mount, **kwargs: Any) -> Blueprint:
        """This sensor on ``mount``, as HardwareModule.attach puts it, still reaching the one simulated world."""
        return on_mount(cls.blueprint(**kwargs, attached_to=mount.name), mount)

    @rpc
    def start(self) -> None:
        # Before anything opens its stage, which opens every mesh layer it references.
        pull_model_assets(self.config.usd)
        super().start()

    @property
    def frame_id(self) -> str:
        """The sensor's frame: its USD's root link, under its namespace."""
        return self.tf_frames[self.config.usd.root_link]

    def publish_moving_tf(self, ts: float) -> None:
        """Publish its USD's moving edges (at zero: a sensor drives no joint) stamped ``ts``, so a sensor USD with a joint keeps it on tf."""
        transforms = self.moving_transforms(ts=ts)
        if transforms:
            self.tf.publish(TFMessage(*transforms))

    def on_time(self, stream: str, stamp: float, period: float, tolerance: float | None) -> bool:
        """Whether a ``stream`` reading stamped ``stamp`` is within ``tolerance`` (None: ``period``) of the current sensor clock."""
        off = self._sensor_clock.now() - stamp
        if abs(off) <= (period if tolerance is None else tolerance):
            self._late.discard(stream)
            return True
        if stream not in self._late:
            self._late.add(stream)
            logger.warning(
                f"{self.frame_id} {stream}: the world is {off:.3f} s off the sensor clock, so its readings are dropped until it is back"
            )
        return False

    def mirror_world(self) -> DeviceState:
        world = DeviceState()
        world.subscribe(self.observations, self.world.snapshot)
        return world

    def world_layer(self) -> Path:
        """The composed world, as a layer file a view can open."""
        from dimos.sim2.scene import layer_file

        return layer_file(self.world.get_world_usd(), "world")
