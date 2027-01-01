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

"""The G1 policy host fed real GR00T weights readings at its own rate, without a simulator: what it commands, when, and what it refuses."""

from collections.abc import Iterator
import math

import numpy as np
import pytest

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2._sim2_test_helpers import Topic
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.state import BODY_WIDTH, named_world_state, unix_time

pytest.importorskip("pxr")
pytest.importorskip("onnxruntime")

from dimos.robot.unitree.g1.modules.sim2_policy import (
    FIRST_ARM_JOINT,
    JOINTS,
    G1PolicyConfig,
    G1PolicyModule,
)

# GR00T's checkpoints are larger than the hosted jobs may download.
pytestmark = pytest.mark.self_hosted

PERIOD_S = G1PolicyConfig.model_fields["period_ns"].default / NS_PER_SECOND
# Readings start a whole number of periods after the epoch, so each lands at the start of its period.
START_S = 1_000.0


@pytest.fixture
def policy() -> Iterator[tuple[G1PolicyModule, Topic]]:
    module = G1PolicyModule()
    actions = Topic()
    module.set_transport("actions", actions)
    module.build()
    try:
        yield module, actions
    finally:
        module.stop()


def world(module: G1PolicyModule, revision: int = 1) -> WorldState:
    """A complete packet naming the robot's joints, as the simulator numbers its entities."""
    template = WorldState(sequence=1, timestamp=unix_time(0), model_revision=revision)
    paths = list(module._joint_ids)
    return named_world_state(
        template, [], np.zeros((0, BODY_WIDTH)), paths, np.zeros((len(paths), 3))
    )


def joints(module: G1PolicyModule, stamp: float) -> JointState:
    default = module._task._config.default_positions_29
    return JointState(
        ts=stamp,
        name=list(module._joint_ids),
        position=list(default),
        velocity=[0.0] * len(JOINTS),
    )


def imu(stamp: float, orientation_covariance: list[float] | None = None) -> Imu:
    return Imu(
        linear_acceleration=Vector3(0, 0, 9.81),
        orientation=Quaternion(0, 0, 0, 1),
        orientation_covariance=orientation_covariance,
        ts=stamp,
    )


async def tick(module: G1PolicyModule, period: int) -> None:
    """The joint state and IMU of one acquisition, ``period`` periods after START_S."""
    stamp = START_S + period * PERIOD_S
    await module._receive(joints(module, stamp))
    await module._receive(imu(stamp))


async def test_no_command_before_the_world_names_the_joints(policy) -> None:
    module, actions = policy
    await tick(module, 0)
    assert actions.sent == [] and module.status()["inferences"] == 0


async def test_each_period_with_both_readings_is_one_clamped_command(policy) -> None:
    module, actions = policy
    await module.handle_observations(world(module))
    for period in range(3):
        await tick(module, period)
    assert len(actions.sent) == 3 and module.status()["inferences"] == 3
    command: SimActions = actions.sent[-1]
    stamp_ns = round((START_S + 2 * PERIOD_S) * NS_PER_SECOND)
    assert (command.apply_at_ns, command.duration_ns) == (stamp_ns, module.config.command_ttl_ns)
    ids = module._ids.resolve(module._joint_ids)
    assert [joint.joint_id for joint in command.joint_commands] == ids
    positions = np.array([joint.position for joint in command.joint_commands])
    assert np.all(positions >= module._lower) and np.all(positions <= module._upper)
    # A reading for a period already acted on is never acted on again.
    await tick(module, 2)
    assert len(actions.sent) == 3


async def test_a_gap_in_the_readings_is_counted_and_warned_once(policy) -> None:
    module, actions = policy
    await module.handle_observations(world(module))
    for period in (0, 3, 6):
        await tick(module, period)
    status = module.status()
    assert len(actions.sent) == 3
    assert (status["missed_samples"], status["repeated_warnings"]) == (4, 1)


async def test_a_new_run_starts_its_clock_over(policy) -> None:
    module, actions = policy
    await module.handle_observations(world(module))
    await tick(module, 5)
    await module.handle_epoch(Int32(1))
    # The new run's readings are earlier in time than the old run's last.
    await tick(module, 0)
    assert len(actions.sent) == 2 and module.status()["missed_samples"] == 0


async def test_a_move_lasts_its_duration_in_the_readings_time(policy) -> None:
    module, _ = policy
    await module.handle_observations(world(module))
    module.move(Twist(linear=Vector3(9, 0, 0)), duration=2 * PERIOD_S)
    await tick(module, 0)
    assert module._velocity[0] == module.config.max_velocity[0]
    assert math.isclose(module._until, START_S + 2 * PERIOD_S)
    with pytest.raises(ValueError, match="positive duration"):
        module.move(Twist(), duration=0)


async def test_gr00t_refuses_an_imu_without_an_attitude(policy) -> None:
    module, _ = policy
    await module.handle_observations(world(module))
    await module._receive(joints(module, START_S))
    with pytest.raises(ValueError, match="attitude"):
        await module._receive(imu(START_S, orientation_covariance=[-1.0] + [0.0] * 8))


def test_an_arm_joint_moves_only_within_its_limits(policy) -> None:
    module, _ = policy
    arm = JOINTS[FIRST_ARM_JOINT]
    module.arm_joint(arm, float(module._upper[FIRST_ARM_JOINT]))
    assert module._arm_targets[0] == module._upper[FIRST_ARM_JOINT]
    with pytest.raises(ValueError, match="arm joint"):
        module.arm_joint(JOINTS[0], 0.0)
    with pytest.raises(ValueError, match="within its model limits"):
        module.arm_joint(arm, float(module._upper[FIRST_ARM_JOINT]) + 1)


def test_a_command_must_outlast_the_policy_period() -> None:
    module = G1PolicyModule(command_ttl_ns=1)
    try:
        with pytest.raises(ValueError, match="command TTL"):
            module.build()
    finally:
        module.stop()
