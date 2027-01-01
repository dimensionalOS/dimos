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

"""Test-only reads of a DeviceState, an in-process topic to start a scene on, and the small scene file tests load."""

from collections.abc import Callable
from pathlib import Path
from typing import TYPE_CHECKING, Any
from unittest.mock import Mock

from dimos.core.stream import Transport
from dimos.sim2.projection import DeviceState, Entity

if TYPE_CHECKING:
    from dimos.robot.assets.model import UsdModel
    from dimos.sim2.devices import SimulatedRobot
    from dimos.sim2.modules.scene import SimScene

TOY = Path(__file__).parent / "assets" / "toy.usda"
LOGISTICS = Path(__file__).parent / "assets" / "logistics.usda"
# The logistics scene's spawn point, which the toy fits once it stands at its mount.
LOGISTICS_SPOT = "logistics/spawns/go2"


def toy_on_logistics_spot() -> tuple["UsdModel", "SimulatedRobot"]:
    """The logistics scene with the toy mounted on its spawn point, and the toy as the robot the world moves."""
    from dimos.robot.assets.model import UsdModel
    from dimos.sim2.description import compose_usds
    from dimos.sim2.devices import SimulatedRobot
    from dimos.utils.usd_utils.layers import usd_under_namespace

    toy = UsdModel.from_layer(UsdModel.from_file(TOY).usd.replace("(9, 9, 9)", "(0, 0, 0)"), TOY)
    world = compose_usds(
        [
            (UsdModel.from_file(LOGISTICS).usd, None),
            (usd_under_namespace(toy.usd, LOGISTICS_SPOT), LOGISTICS_SPOT),
        ]
    )
    return world, SimulatedRobot(LOGISTICS_SPOT, toy)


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
    for name, topic in topics.items():
        scene.set_transport(name, topic)
    # Complete samples only, so the mirror never asks the world for a snapshot.
    scene.world = Mock(snapshot=Mock(side_effect=AssertionError("no snapshot expected")))
    scene.start()
    return topics["observations"], topics["scene_object_poses"]


def toy_robot() -> "UsdModel":
    """The toy robot (a box base with a head on a motor-driven neck hinge), its base at its own origin."""
    from pathlib import Path

    from dimos.robot.assets.model import UsdModel

    toy = Path(__file__).parent / "assets" / "toy.usda"
    return UsdModel.from_layer(toy.read_text().replace("(9, 9, 9)", "(0, 0, 0)"), toy)


def toy_world(
    robot: "UsdModel", **spots: tuple[float, float, float]
) -> tuple["UsdModel", list["SimulatedRobot"]]:
    """The MuJoCo test room with ``robot`` mounted on a prim of each given name at its (x, y, z), and those robots."""
    from pathlib import Path

    from dimos.robot.assets.model import UsdModel
    from dimos.sim2.devices import SimulatedRobot
    from dimos.utils.usd_utils.layers import usd_under_namespace
    from dimos.utils.usd_utils.pxr import layer_from, load_pxr

    room = Path(__file__).parent / "mujoco" / "assets" / "scene.usda"
    prims = "".join(
        f'def Xform "{name}" {{\ndouble3 xformOp:translate = {xyz}\n'
        f'uniform token[] xformOpOrder = ["xformOp:translate"]\n}}\n'
        for name, xyz in spots.items()
    )
    pxr = load_pxr()
    text = room.read_text().replace('def Scope "Geometry"', prims + 'def Scope "Geometry"', 1)
    world = layer_from(pxr, text, "the room", None)
    top = robot.top_frame
    for name in spots:
        mounted = layer_from(pxr, usd_under_namespace(robot.usd, f"scene/{name}"), name, None)
        pxr.Sdf.CopySpec(mounted, f"/scene/{name}/{top}", world, f"/scene/{name}/{top}")
    composed = UsdModel.from_layer(str(world.ExportToString()), room)
    return composed, [SimulatedRobot(name, robot) for name in spots]
