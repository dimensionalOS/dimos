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


"""Simulated hardware discovery and shared stream names for mounted devices."""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass
import threading
from typing import Any, TypeVar, cast

from reactivex.disposable import Disposable

from dimos.core.coordination.blueprints import (
    Blueprint,
    BlueprintProtocol,
    MetaBlueprint,
)
from dimos.core.module import Module
from dimos.core.stream import Out
from dimos.hardware.hardware_module import Mount
from dimos.msgs.std_msgs.Bool import Bool
from dimos.robot.assets.model import UsdModel
from dimos.spec.utils import get_protocol_method_signatures


@dataclass(frozen=True)
class SimulatedRobot:
    """A robot's entity in the world: its id (the robot's namespace) and its own USD."""

    robot_id: str
    model: UsdModel
    # The world holds still until this robot is commanded: a robot held up by a policy falls before it is driven.
    held_until_commanded: bool = False
    # Its bodies are posed by commands (MOCAP_POSES), not moved by physics: none jointed, each touching only what it is told to (a crowd, whose runtime keeps it clear).
    kinematic: bool = False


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


def when_native_world_loaded(
    module: Module,
    loaded: Out[Bool],
    on_loaded: Callable[[], None],
    on_failed: Callable[[BaseException], None],
) -> None:
    """Call ``on_loaded`` (or ``on_failed``) at the one message ``module``'s native process sends on ``loaded`` once it has tried to load the world; at once outside a blueprint, where ``loaded`` has no transport and nothing waits."""
    transport = getattr(loaded, "_transport", None)
    if transport is None:
        on_loaded()
        return
    heard = threading.Event()

    def receive(message: Bool) -> None:
        if heard.is_set():
            return
        heard.set()
        if message.data:
            on_loaded()
        else:
            on_failed(RuntimeError(f"{loaded.name}: the native process could not load the world"))

    module.register_disposable(Disposable(transport.subscribe(receive, loaded)))


def meeting(spec: type[object], modules: Iterable[Any]) -> list[Any]:
    """The running modules that answer every rpc of ``spec``."""
    rpcs = set(get_protocol_method_signatures(spec))
    return [module for module in modules if rpcs <= set(module.rpcs)]


BlueprintT = TypeVar("BlueprintT", bound=BlueprintProtocol)

# Every namespaced robot and sensor reaches the one simulated world on these.
SIM_STREAMS = frozenset({"observations", "actions", "epoch", "tf_static"})


def on_mount(blueprint: BlueprintT, mount: Mount, shared: Iterable[str] = ()) -> BlueprintT:
    """``blueprint`` (a robot attached to ``mount`` and the hardware on it) under the mount's name, as attach() puts one module, with whichever SIM_STREAMS it has shared."""
    if isinstance(blueprint, MetaBlueprint):
        # Which SIM_STREAMS it has is known only once its choices are made.
        return blueprint._defer(_on_mount, mount.name, frozenset(shared))
    return cast(
        "BlueprintT", _on_mount(cast("Blueprint", blueprint), mount.name, frozenset(shared))
    )


def _on_mount(blueprint: Blueprint, prefix: str, shared: frozenset[str]) -> Blueprint:
    stream_names = {
        name
        for atom in blueprint.blueprints
        for stream in atom.streams
        if isinstance(
            name := blueprint.remapping_map.get((atom.name, stream.name), stream.name), str
        )
    }
    return blueprint.namespace(prefix, shared=SIM_STREAMS.intersection(stream_names) | shared)
