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

"""Test-only reads of a DeviceState, an in-process topic to start a scene on, and the small scene file tests load."""

from collections.abc import Callable
from pathlib import Path
from typing import TYPE_CHECKING, Any
from unittest.mock import Mock

from dimos.core.stream import Transport
from dimos.sim2.projection import DeviceState, Entity

if TYPE_CHECKING:
    from dimos.sim2.modules.scene import SimScene

TOY = Path(__file__).parent / "assets" / "toy.usda"


def device_entity(world: DeviceState, path: str) -> Entity | None:
    with world.lock:
        return world.entities.get(world.ids.get(path, -1))


class Topic(Transport[Any]):
    """An in-process topic: each broadcast is kept in ``sent`` and handed to every subscriber on the caller's thread."""

    def __init__(self) -> None:
        self.sent: list[Any] = []
        self.callbacks: list[Callable[[Any], Any]] = []

    def broadcast(self, selfstream: Any, value: Any) -> None:
        self.sent.append(value)
        for callback in list(self.callbacks):
            callback(value)

    def subscribe(self, callback: Callable[[Any], Any], selfstream: Any = None) -> Any:
        self.callbacks.append(callback)
        return lambda: self.callbacks.remove(callback)

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass


def start_scene(scene: "SimScene") -> tuple[Topic, Topic]:
    """Start ``scene`` with each of its streams on its own in-process topic, returning (observations, scene_object_poses)."""
    topics = {name: Topic() for name in {**scene.inputs, **scene.outputs}}
    for name, stream in {**scene.inputs, **scene.outputs}.items():
        stream.transport = topics[name]
    # Complete samples only, so the mirror never asks the world for a snapshot.
    scene.world = Mock(snapshot=Mock(side_effect=AssertionError("no snapshot expected")))
    scene.start()
    return topics["observations"], topics["scene_object_poses"]
