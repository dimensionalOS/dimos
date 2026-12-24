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
from pathlib import Path
import time
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from dimos.m20.modules.controller.sim import M20ControllerSim, real_target_limits
from dimos.m20.utils.policy import LEG_JOINTS, M20_POLICY_JOINTS, OBSERVATIONS, M20Policy
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState

# Small leg offsets and wheel speeds, inside every joint's limits.
_TARGETS = (np.arange(len(M20_POLICY_JOINTS), dtype=np.float64) + 1.0) / 100


class _Policy:
    """Gives ``targets`` and keeps the command it was asked for."""

    def __init__(self, targets: np.ndarray = _TARGETS) -> None:
        self.targets = targets
        self.commands: list[Any] = []

    def act(self, command: Any, *_: Any) -> Any:
        self.commands.append(command)
        return self.targets.copy()


@pytest.fixture
def controller() -> Iterator[M20ControllerSim]:
    sim = M20ControllerSim(
        attached_to="main", instance_name="main/m20controllersim", command_timeout_s=60.0
    )
    sim._policy = _Policy()  # type: ignore[assignment]
    yield sim
    sim.stop()


def _joints(sim: M20ControllerSim, age: float = 0.0, position: float = 0.5) -> None:
    names = list(sim.config.joint_names)
    sim._on_joint_state(
        JointState(
            ts=time.time() - age,
            name=names,
            position=[position] * len(names),
            velocity=[0.0] * len(names),
        )
    )


async def _imu(
    sim: M20ControllerSim, age: float = 0.0, orientation: Quaternion | None = None
) -> None:
    await sim.handle_imu(
        Imu(
            ts=time.time() - age,
            angular_velocity=Vector3(0.0, 0.0, 0.0),
            orientation=orientation or Quaternion(0.0, 0.0, 0.0, 1.0),
        )
    )


async def test_it_commands_nothing_until_fresh_joint_states_and_an_imu_sample_have_come(
    controller: M20ControllerSim,
) -> None:
    policy: _Policy = controller._policy  # type: ignore[assignment]
    # a cmd_vel first, then an IMU sample, then joint states: nothing steps until both readings are there
    await controller.handle_cmd_vel(Twist(linear=Vector3(0.4, 0.0, 0.0)))
    assert controller.act() is None
    await _imu(controller)
    assert controller.act() is None
    # joint states from before its readings timeout: still nothing, so the world stays held
    _joints(controller, age=10 * controller.config.reading_timeout_s)
    assert controller.act() is None
    assert policy.commands == []
    _joints(controller)
    assert controller.act() is not None
    assert policy.commands[-1].tolist() == [0.4, 0.0, 0.0]


@pytest.mark.parametrize(
    "spoil",
    ["stale imu", "stale joints", "nan joint", "zero quaternion"],
)
async def test_a_step_on_spoiled_readings_holds_the_last_leg_targets_with_the_wheels_stopped(
    controller: M20ControllerSim, spoil: str
) -> None:
    policy: _Policy = controller._policy  # type: ignore[assignment]
    await controller.handle_cmd_vel(Twist(linear=Vector3(0.4, 0.0, 0.0)))
    _joints(controller)
    await _imu(controller)
    walking = controller.act()
    assert walking is not None and any(walking.velocity)
    stale = 10 * controller.config.reading_timeout_s
    if spoil == "stale imu":
        await _imu(controller, age=stale)
    elif spoil == "stale joints":
        _joints(controller, age=stale)
    elif spoil == "nan joint":
        _joints(controller, position=float("nan"))
    else:
        await _imu(controller, orientation=Quaternion(0.0, 0.0, 0.0, 0.0))
    steps = len(policy.commands)
    held = controller.act()
    assert held is not None
    assert len(policy.commands) == steps, "the policy stepped on spoiled readings"
    assert held.position == walking.position
    assert held.velocity == [0.0] * len(held.velocity)
    assert controller._last_kp.tolist() == [kp for kp, _ in controller._gains.values()]
    # fresh readings again: it steps again
    _joints(controller)
    await _imu(controller)
    assert controller.act() is not None and len(policy.commands) == steps + 1


async def test_targets_never_leave_the_real_controllers_limits(
    controller: M20ControllerSim,
) -> None:
    low, high = real_target_limits(controller.config.joint_names)
    controller._policy = _Policy(np.full(len(M20_POLICY_JOINTS), 1e37))  # type: ignore[assignment]
    await controller.handle_cmd_vel(Twist(linear=Vector3(0.4, 0.0, 0.0)))
    _joints(controller)
    await _imu(controller)
    command = controller.act()
    assert command is not None
    assert command.position[:LEG_JOINTS] == high[:LEG_JOINTS].tolist()
    assert command.velocity[LEG_JOINTS:] == high[LEG_JOINTS:].tolist()


def test_the_policy_keeps_its_clipped_action_as_the_next_last_action(mocker) -> None:
    class _Session:
        def get_inputs(self) -> list[Any]:
            return [SimpleNamespace(name="obs", shape=[1, OBSERVATIONS])]

        def get_outputs(self) -> list[Any]:
            return [SimpleNamespace(name="actions", shape=[1, len(M20_POLICY_JOINTS)])]

        def run(self, *_: Any) -> list[np.ndarray]:
            return [np.full((1, len(M20_POLICY_JOINTS)), 1e37, dtype=np.float32)]

    mocker.patch("onnxruntime.InferenceSession", return_value=_Session())
    policy = M20Policy(Path("actor.onnx"), action_clip=100.0)
    zeros = np.zeros(len(M20_POLICY_JOINTS))
    policy.act(np.zeros(3), np.zeros(3), np.array([0.0, 0.0, -1.0]), zeros, zeros)
    assert policy._last_action.tolist() == [100.0] * len(M20_POLICY_JOINTS)


async def test_legs_go_to_their_targets_and_wheels_lose_their_common_mode_at_a_zero_command(
    controller: M20ControllerSim,
) -> None:
    _joints(controller)
    await _imu(controller)
    standing = controller.act()
    assert standing is not None
    assert standing.position[:LEG_JOINTS] == _TARGETS[:LEG_JOINTS].tolist()
    # the real controller's zero_command: the wheel velocity targets' mean is cancelled, the differential stays
    wheels = _TARGETS[LEG_JOINTS:]
    assert np.allclose(standing.velocity[LEG_JOINTS:], wheels - wheels.mean())
    assert standing.velocity[:LEG_JOINTS] == [0.0] * LEG_JOINTS
    # and the wheels are held where they stopped, with its hold_kp
    assert standing.position[LEG_JOINTS:] == [0.5] * (len(_TARGETS) - LEG_JOINTS)
    hold_kp = controller.config.zero_command["hold_kp"]
    assert controller._last_kp[LEG_JOINTS:].tolist() == [hold_kp] * (len(_TARGETS) - LEG_JOINTS)

    await controller.handle_cmd_vel(Twist(linear=Vector3(0.4, 0.0, 0.0)))
    walking = controller.act()
    assert walking is not None
    assert walking.velocity[LEG_JOINTS:] == wheels.tolist()
    assert controller._last_kp[LEG_JOINTS:].tolist() == [0.0] * (len(_TARGETS) - LEG_JOINTS)
    assert controller._policy.commands[-1].tolist() == [0.4, 0.0, 0.0]  # type: ignore[union-attr]


async def test_held_wheels_spring_back_to_where_they_stopped(controller: M20ControllerSim) -> None:
    _joints(controller, position=0.5)
    await _imu(controller)
    controller.act()
    # rolled 0.1 rad on: the common hold puts each wheel's target 0.1 rad back
    _joints(controller, position=0.6)
    rolled = controller.act()
    assert rolled is not None
    assert np.allclose(rolled.position[LEG_JOINTS:], 0.5)
    # a command lets them go; the next zero command holds them where they are then
    await controller.handle_cmd_vel(Twist(linear=Vector3(0.4, 0.0, 0.0)))
    controller.act()
    controller.config.command_timeout_s = 0.0
    await controller.handle_cmd_vel(Twist(linear=Vector3(0.4, 0.0, 0.0)))
    _joints(controller, position=0.9)
    stopped = controller.act()
    assert stopped is not None
    assert np.allclose(stopped.position[LEG_JOINTS:], 0.9)


async def test_a_cmd_vel_past_its_timeout_is_no_command(controller: M20ControllerSim) -> None:
    controller.config.command_timeout_s = 0.0
    _joints(controller)
    await _imu(controller)
    await controller.handle_cmd_vel(Twist(linear=Vector3(0.4, 0.0, 0.0)))
    controller.act()
    assert controller._policy.commands[-1].tolist() == [0.0, 0.0, 0.0]  # type: ignore[union-attr]
