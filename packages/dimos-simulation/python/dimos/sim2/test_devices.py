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

import pytest

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import Mount
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import SimulatedRobot, on_mount, validate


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
