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

from collections.abc import Iterator
from typing import Any

import numpy as np
import pytest

from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.packages.m20.modules.controller.sim import M20ControllerSim
from dimos.packages.m20.utils.policy import LEG_JOINTS, M20_POLICY_JOINTS

_TARGETS = np.arange(len(M20_POLICY_JOINTS), dtype=np.float64) + 1.0


class _Policy:
    """Gives fixed targets and keeps the command it was asked for."""

    def __init__(self) -> None:
        self.commands: list[Any] = []

    def act(self, command: Any, *_: Any) -> Any:
        self.commands.append(command)
        return _TARGETS.copy()


@pytest.fixture
def controller() -> Iterator[M20ControllerSim]:
    sim = M20ControllerSim(
        attached_to="main", instance_name="main/m20controllersim", command_timeout_s=60.0
    )
    sim._policy = _Policy()  # type: ignore[assignment]
    yield sim
    sim.stop()


def _readings(sim: M20ControllerSim) -> None:
    names = list(sim.config.joint_names)
    sim._on_joint_state(
        JointState(name=names, position=[0.5] * len(names), velocity=[0.0] * len(names))
    )


async def test_it_commands_nothing_until_joint_states_and_an_imu_sample_have_come(
    controller: M20ControllerSim,
) -> None:
    assert controller.act() is None
    _readings(controller)
    assert controller.act() is None
    await controller.handle_imu(Imu(angular_velocity=Vector3(0.0, 0.0, 0.0)))
    assert controller.act() is not None


async def test_legs_go_to_their_targets_and_wheels_turn_only_on_a_command(
    controller: M20ControllerSim,
) -> None:
    _readings(controller)
    await controller.handle_imu(Imu(angular_velocity=Vector3(0.0, 0.0, 0.0)))
    standing = controller.act()
    assert standing is not None
    assert standing.position[:LEG_JOINTS] == _TARGETS[:LEG_JOINTS].tolist()
    # the wheels' positions are left where they are, their velocities held at zero with no command
    assert standing.position[LEG_JOINTS:] == [0.5] * (len(_TARGETS) - LEG_JOINTS)
    assert standing.velocity == [0.0] * len(_TARGETS)

    await controller.handle_cmd_vel(Twist(linear=Vector3(0.4, 0.0, 0.0)))
    walking = controller.act()
    assert walking is not None
    assert walking.velocity[LEG_JOINTS:] == _TARGETS[LEG_JOINTS:].tolist()
    assert controller._policy.commands[-1].tolist() == [0.4, 0.0, 0.0]  # type: ignore[union-attr]


async def test_a_cmd_vel_past_its_timeout_is_no_command(controller: M20ControllerSim) -> None:
    controller.config.command_timeout_s = 0.0
    _readings(controller)
    await controller.handle_imu(Imu(angular_velocity=Vector3(0.0, 0.0, 0.0)))
    await controller.handle_cmd_vel(Twist(linear=Vector3(0.4, 0.0, 0.0)))
    controller.act()
    assert controller._policy.commands[-1].tolist() == [0.0, 0.0, 0.0]  # type: ignore[union-attr]
