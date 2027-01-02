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

from types import SimpleNamespace

import pytest

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import Mount
from dimos.msgs.std_msgs.Bool import Bool
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import SimulatedRobot, on_mount, validate, when_native_world_loaded


class Walker(Module):
    observations: In[int]
    actions: Out[int]


class Watcher(Module):
    observations: In[int]


def test_a_mounted_choice_shares_only_the_streams_its_selected_alternative_has() -> None:
    choice = ChoiceAtom(
        name="body",
        default="walker",
        choices={"walker": Walker.blueprint(), "watcher": Watcher.blueprint()},
    )
    mounted = on_mount(autoconnect(choice), Mount(frame="room/spawn", name="spawn"))
    for selected in ("walker", "watcher"):
        resolved = mounted.solidify(choices={"body": selected})
        (atom,) = resolved.blueprints
        assert atom.instance_name.startswith("spawn/")
        # Shared streams keep their names, so they reach the one simulated world.
        assert all(
            resolved.remapping_map.get((atom.name, stream.name), stream.name) == stream.name
            for stream in atom.streams
        )


def test_an_unnamed_robot_is_refused_even_from_a_generator() -> None:
    robot = SimulatedRobot("", UsdModel.from_layer("#usda 1.0\n"))
    with pytest.raises(ValueError, match="named by its namespace"):
        validate(robot for robot in [robot])


def _native_sensor(transport: object) -> SimpleNamespace:
    """A module's stand-in: its ``loaded`` port on ``transport``, and what happened."""
    happened: list[str] = []
    return SimpleNamespace(
        register_disposable=lambda _: None,
        loaded=SimpleNamespace(name="lidar_loaded", _transport=transport),
        happened=happened,
        on_loaded=lambda: happened.append("loaded"),
        on_failed=lambda error: happened.append(f"failed: {error}"),
    )


@pytest.mark.parametrize(
    "messages, happened",
    [
        ([True, True], ["loaded"]),
        ([False], ["failed: lidar_loaded: the native process could not load the world"]),
    ],
)
def test_a_native_sensor_is_loaded_at_its_processs_one_message(messages, happened) -> None:
    subscribers: list = []
    sensor = _native_sensor(
        SimpleNamespace(
            subscribe=lambda callback, _: subscribers.append(callback) or (lambda: None)
        )
    )
    when_native_world_loaded(sensor, sensor.loaded, sensor.on_loaded, sensor.on_failed)
    assert sensor.happened == []
    for data in messages:
        subscribers[0](Bool(data))
    assert sensor.happened == happened


def test_a_native_sensor_outside_a_blueprint_is_loaded_at_once() -> None:
    sensor = _native_sensor(None)
    when_native_world_loaded(sensor, sensor.loaded, sensor.on_loaded, sensor.on_failed)
    assert sensor.happened == ["loaded"]
