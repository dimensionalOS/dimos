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

import math
from typing import Any

import numpy as np
import pytest

from dimos.imitation.policy.lerobot.guard import (
    ChainLink,
    ChunkGuardConfig,
    chunk_problem,
    planned_path,
    serial_chain,
    tool_positions,
    tracking_error,
)
from dimos.imitation.policy.lerobot.module import LeRobotPolicyModuleConfig

URDF = """
<robot name="arm">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="tool"/><link name="finger"/>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="l1"/><origin xyz="0 0 0.1"/><axis xyz="0 0 1"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="l1"/><child link="l2"/><origin xyz="0 0 0" rpy="1.5707963 0 0"/>
    <axis xyz="0 0 1"/>
  </joint>
  <joint name="tip" type="fixed"><parent link="l2"/><child link="tool"/><origin xyz="0.2 0 0"/></joint>
  <joint name="grip" type="revolute">
    <parent link="tool"/><child link="finger"/><axis xyz="1 0 0"/>
  </joint>
</robot>
"""


def _guard(**limits: Any) -> ChunkGuardConfig:
    return ChunkGuardConfig(
        chain=serial_chain(URDF, ["j1", "j2"], "tool"),
        **{
            "max_start_jump_m": 0.03,
            "max_step_m": 0.02,
            "workspace_min": (-0.3, -0.3, 0.0),
            "workspace_max": (0.3, 0.3, 0.4),
            **limits,
        },
    )


def test_serial_chain_follows_the_urdf_from_root_to_tip() -> None:
    chain = serial_chain(URDF, ["j1", "j2"], "tool")

    assert [link.joint for link in chain] == ["j1", "j2", None]
    assert chain[0].xyz == (0.0, 0.0, 0.1)
    assert chain[1].rpy == pytest.approx((math.pi / 2, 0.0, 0.0))
    assert chain[2].xyz == (0.2, 0.0, 0.0)


def test_serial_chain_refuses_other_joints() -> None:
    with pytest.raises(ValueError, match="turns by"):
        serial_chain(URDF, ["j1"], "tool")
    with pytest.raises(ValueError, match="no joint"):
        serial_chain(URDF, ["j1", "j2"], "base")


def test_tool_positions_turn_the_chain() -> None:
    chain = serial_chain(URDF, ["j1", "j2"], "tool")
    q = np.array([[0.0, 0.0], [math.pi / 2, 0.0], [0.0, math.pi / 2]])

    np.testing.assert_allclose(
        tool_positions(chain, q),
        [[0.2, 0.0, 0.1], [0.0, 0.2, 0.1], [0.0, 0.0, 0.3]],
        atol=1e-6,
    )


def test_a_chunk_near_the_tool_inside_the_box_passes() -> None:
    state = np.array([0.0, 0.0])
    actions = np.array([[0.01 * k, 0.0] for k in range(1, 6)])

    assert chunk_problem(_guard(), state, actions) is None


@pytest.mark.parametrize(
    ("actions", "message"),
    [
        ([[0.5, 0.0], [0.5, 0.0]], "first target is"),
        ([[0.01, 0.0], [0.02, 0.0], [0.4, 0.0]], "step 2 moves the tool"),
        ([[0.0, -0.05], [0.0, -0.1], [0.0, -0.15]], "outside the workspace box"),
    ],
)
def test_a_jumping_rushing_or_escaping_chunk_is_named(
    actions: list[list[float]], message: str
) -> None:
    # The last case dips the tool below z = 0.1 m; the box floor is raised to meet it.
    guard = _guard(workspace_min=(-0.3, -0.3, 0.095))

    problem = chunk_problem(guard, np.array([0.0, 0.0]), np.array(actions))

    assert problem is not None and message in problem


def test_guard_config_checks_its_box() -> None:
    with pytest.raises(ValueError, match="below"):
        _guard(workspace_min=(0.0, 0.0, 0.0), workspace_max=(0.1, 0.0, 0.1))
    with pytest.raises(ValueError, match="no revolute"):
        ChunkGuardConfig(
            chain=[ChainLink()],
            max_start_jump_m=0.03,
            max_step_m=0.02,
            workspace_min=(0.0, 0.0, 0.0),
            workspace_max=(1.0, 1.0, 1.0),
        )


def test_policy_config_requires_the_guard_joints() -> None:
    kwargs: dict[str, Any] = {"policy_path": "ckpt", "task": "pick", "guard": _guard()}

    LeRobotPolicyModuleConfig(joint_names=["j1", "j2", "grip"], **kwargs)
    with pytest.raises(ValueError, match="guard chain joints"):
        LeRobotPolicyModuleConfig(joint_names=["j1", "grip"], **kwargs)


def test_planned_path_runs_linearly_through_the_actions() -> None:
    guard = _guard()
    state = np.array([0.0, 0.0])
    actions = np.array([[0.1, 0.0], [0.2, 0.0]])

    times, tool = planned_path(guard, state, actions, step_s=0.1, sample_s=0.05)

    np.testing.assert_allclose(times, [0.0, 0.05, 0.1, 0.15, 0.2])
    np.testing.assert_allclose(tool[0], tool_positions(guard.chain, state))
    np.testing.assert_allclose(tool[1], tool_positions(guard.chain, [0.05, 0.0]))
    np.testing.assert_allclose(tool[-1], tool_positions(guard.chain, actions[-1]))


def test_tracking_error_allows_lag_but_not_a_stopped_arm() -> None:
    guard = _guard(max_tracking_error_m=0.01, tracking_lag_s=0.1)
    actions = np.array([[0.1 * k, 0.0] for k in range(1, 11)])  # j1 sweeps 1 rad in 1 s
    times, tool = planned_path(guard, np.zeros(2), actions, step_s=0.1)

    on_plan = tracking_error(guard, times, tool, 0.5, [0.5, 0.0])
    lagging = tracking_error(guard, times, tool, 0.5, [0.42, 0.0])  # 0.08 s behind
    stopped = tracking_error(guard, times, tool, 0.5, [0.2, 0.0])  # 0.3 s behind
    past_end = tracking_error(guard, times, tool, 5.0, [1.0, 0.0])

    assert on_plan < 1e-6 and lagging < 1e-6 and past_end < 1e-6
    # 0.2 rad short of the oldest allowed point (0.4 rad) on a 0.2 m arm
    assert stopped == pytest.approx(2 * 0.2 * math.sin(0.1), rel=1e-3)
