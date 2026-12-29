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
from typing import Any, TypeVar, cast

from dimos.core.coordination.blueprints import (
    Blueprint,
    BlueprintProtocol,
    ChoiceAtom,
    MetaBlueprint,
)
from dimos.hardware.hardware_module import Mount
from dimos.robot.assets.model import UsdModel
from dimos.spec.utils import get_protocol_method_signatures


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
    simulated = list(simulated)
    robot_ids = [robot.robot_id for robot in simulated]
    if len(set(robot_ids)) != len(robot_ids):
        raise ValueError(f"duplicate simulated robot ids: {sorted(robot_ids)}")
    unnamed = [robot for robot in simulated if not robot.robot_id]
    if unnamed:
        raise ValueError(
            "a simulated robot is named by its namespace: put it in one, e.g. .namespace('g1')"
        )


def sim(backends: Mapping[str, Blueprint | MetaBlueprint], default: str) -> ChoiceAtom:
    """The ``sim`` choice between physics backends: ``dimos run <blueprint> --choice sim=dimsim``."""
    return ChoiceAtom(name="sim", choices=dict(backends), default=default)


def meeting(spec: type[object], modules: Iterable[Any]) -> list[Any]:
    """The running modules (as ``on_system_modules`` hands them over) that answer every rpc of ``spec``."""
    rpcs = set(get_protocol_method_signatures(spec))
    return [module for module in modules if rpcs <= set(module.rpcs)]


BlueprintT = TypeVar("BlueprintT", bound=BlueprintProtocol)

# Every namespaced robot and sensor reaches the one simulated world on these.
SIM_STREAMS = frozenset({"observations", "actions", "tf_static"})


def on_mount(blueprint: BlueprintT, mount: Mount, shared: Iterable[str] = ()) -> BlueprintT:
    """``blueprint`` (a robot attached to ``mount`` and the hardware on it) under the mount's name, as attach() puts one module, with whichever SIM_STREAMS it has shared."""
    if isinstance(blueprint, MetaBlueprint):
        # Which SIM_STREAMS it has is known only once its choices are made.
        return blueprint._defer(_on_mount, mount.name, frozenset(shared))
    return cast(
        "BlueprintT", _on_mount(cast("Blueprint", blueprint), mount.name, frozenset(shared))
    )


def _on_mount(blueprint: Blueprint, prefix: str, shared: frozenset[str]) -> Blueprint:
    shared_streams = SIM_STREAMS.intersection(_stream_names(blueprint)) | shared
    return blueprint.namespace(prefix, shared=shared_streams)


def _stream_names(blueprint: Blueprint) -> set[str]:
    return {
        name
        for atom in blueprint.blueprints
        for stream in atom.streams
        if isinstance(
            name := blueprint.remapping_map.get((atom.name, stream.name), stream.name), str
        )
    }
