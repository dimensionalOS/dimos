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

import asyncio
from pathlib import Path
from unittest.mock import Mock

import pytest

from dimos.hardware.hardware_module import HardwareModuleConfig
from dimos.robot.assets.model import UsdModel
from dimos.sim2.modules.hardware import SimRobot
from dimos.sim2.test_projection import acquisition

TOY = Path(__file__).parent.parent / "fixtures" / "toy.usda"
BASE = "toy/Geometry/base"
NECK = "toy/Geometry/base/head/neck"


class _ToyConfig(HardwareModuleConfig):
    usd: UsdModel = UsdModel.from_file(TOY)


class _Toy(SimRobot):
    config: _ToyConfig


def test_a_robot_sends_its_joint_angles_and_its_base_pose_but_not_the_base_as_static(
    request: pytest.FixtureRequest,
) -> None:
    robot = _Toy()
    request.addfinalizer(robot.stop)
    robot.world = Mock(get_world_usd=Mock(return_value=TOY.read_text()))
    joint_state, wire = Mock(), Mock(subscribe=Mock(return_value=lambda: None))
    robot.joint_state.publish = joint_state
    robot.set_transport("tf", wire)

    assert BASE not in {t.child_frame_id for t in robot.static_transforms()}
    # The base moved from its rest pose (9, 9, 9) in the world; the neck turned.
    asyncio.run(
        robot.handle_observations(
            acquisition(2.0, {BASE: (1, 2, 0.5, 0, 0, 0, 1)}, joints={NECK: 0.7})
        )
    )

    (reading,) = joint_state.call_args.args
    assert (reading.name, reading.position, reading.ts) == (["neck"], [0.7], 2.0)
    (edge,) = wire.broadcast.call_args.args[1].transforms
    assert (edge.frame_id, edge.child_frame_id, edge.ts) == ("toy/Geometry", BASE, 2.0)
    assert (edge.translation.x, edge.translation.y, edge.translation.z) == pytest.approx(
        (1, 2, 0.5)
    )
