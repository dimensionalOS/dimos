# Copyright 2025-2026 Dimensional Inc.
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


"""Exercise registered task dispatch and feedback, replacing only the native processes."""

from __future__ import annotations

from contextlib import ExitStack
import os
from pathlib import Path
import time
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.g1_anchor_task.native import AnchorPolicy, MotionBricks, SparseMotion
from dimos.control.tasks.g1_anchor_task.task import create_task
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator


def _config() -> TaskConfig:
    return TaskConfig(
        name="anchor",
        type="g1_anchor",
        auto_start=True,
        joint_names=list(G1_JOINT_NAMES),
        params={"runtime": "unused", "simulation": True},
    )


def test_simulation_only() -> None:
    cfg = _config()
    cfg.params["simulation"] = False
    with pytest.raises(ValueError, match="simulation-only"):
        create_task(cfg, {})


def test_native_frame_order() -> None:
    positions = np.arange(75, dtype=float).reshape(5, 5, 3)
    rotations = np.tile([1.0, 0.0, 0.0, 0.0], (5, 5, 1))
    scope = SparseMotion(positions, rotations)
    policy = AnchorPolicy(Path("unused"))
    with patch.object(policy, "exchange", return_value={"q_target": [0.0] * 29}) as submit:
        policy.step(
            [0.0] * 29, [0.0] * 29, [1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 2.0], scope, reset=True
        )
        packet = submit.call_args.args[0]
    assert packet["positions"][7] == positions[1, 2].tolist()
    assert packet["orientations"][7] == [1, 0, 0, 0]
    assert packet["root_pos"] == [0, 0, 0]
    assert packet["reference_state"] == "human"
    assert packet["reset"]


def test_control_release_command_expiry_and_stop(monkeypatch: pytest.MonkeyPatch) -> None:
    now = 15.0
    monkeypatch.setattr(time, "perf_counter", lambda: now)
    monkeypatch.setattr(time, "monotonic", lambda: now)
    connection = G1WholeBodyConnectionConfig()
    connection.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    controller = G1MotorCoordinator(
        feedback_clock="g1", tick_rate=50, connections=[connection], tasks=[_config()]
    )
    for port in [*controller.inputs, *controller.outputs]:
        controller.set_transport(port, LocalTransport())
    policy = MagicMock(spec=AnchorPolicy)
    planner = MagicMock(spec=MotionBricks)
    planner.replans = 0
    policy.kp = [40.0] * 29
    policy.kd = [2.0] * 29
    targets = np.linspace(0.01, 0.12, 29).tolist()
    policy.step.return_value = targets
    sent: list[MotorCommandArray] = []

    def tick() -> None:
        nonlocal now
        now += 0.02
        controller.g1_joint_state.transport.publish(
            JointState(name=G1_JOINT_NAMES, position=[0.0] * 29, velocity=[0.0] * 29, ts=now)
        )
        controller.g1_imu.transport.publish(Imu(orientation=Quaternion(0, 0, 0, 1), ts=now))

    with ExitStack() as stack:
        stack.enter_context(
            patch("dimos.control.tasks.g1_anchor_task.task.AnchorPolicy", return_value=policy)
        )
        stack.enter_context(
            patch("dimos.control.tasks.g1_anchor_task.task.MotionBricks", return_value=planner)
        )
        stack.callback(controller.stop)
        stack.callback(controller.g1_motor_command.subscribe(sent.append))
        controller.start()
        go = Twist(linear=[0.3, -0.1, 0], angular=[0, 0, 0.4])
        controller.twist_command.transport.publish(go)
        tick()
        assert not sent
        assert controller.task_invoke("anchor", "arm", {})
        tick()
        assert not sent
        assert controller.task_invoke("anchor", "activate", {})
        tick()
        planner.step.assert_not_called()
        assert policy.step.call_args.kwargs["reset"] is True
        assert len(sent) == 1
        assert list(sent[-1].q) == pytest.approx(targets)
        assert list(sent[-1].kp) == policy.kp
        controller.twist_command.transport.publish(go)
        tick()
        planner.step.assert_called_once_with((0.3, -0.1, 0.4))
        assert policy.step.call_args.args[4] is planner.step.return_value
        assert policy.step.call_args.kwargs["reset"] is False
        controller.twist_command.transport.publish(Twist())
        tick()
        planner.step.assert_called_with((0.0, 0.0, 0.0))
        controller.twist_command.transport.publish(go)
        tick()
        planner.step.assert_called_with((0.3, -0.1, 0.4))
        now += 1.0
        tick()
        planner.step.assert_called_with((0.0, 0.0, 0.0))
        controller.set_estop(True)
        before = len(sent)
        controller.twist_command.transport.publish(go)
        tick()
        assert len(sent) == before
        planner.__exit__.assert_called_once()
    policy.__exit__.assert_called_once()


@pytest.mark.skipif("DIMOS_ANCHOR_RUNTIME" not in os.environ, reason="Needs Archon CPU release")
def test_planner_heading_is_relative_to_the_initial_orientation() -> None:
    runtime = Path(os.environ["DIMOS_ANCHOR_RUNTIME"])
    with AnchorPolicy(runtime) as policy:
        policy.initialize()
        q = policy.default_angles

    def turn(start_yaw: float) -> SparseMotion:
        with MotionBricks(runtime) as planner:
            planner.initialize([np.cos(start_yaw / 2), 0.0, 0.0, np.sin(start_yaw / 2)], q)
            for _ in range(36):
                planner.step((0.0, 0.0, 0.0))
            for _ in range(47):
                motion = planner.step((0.3, 0.0, 0.35))
            # PlannerTurnInput uses two 100 Hz filter samples per 50 Hz command.
            expected = 0.35 * 0.01 * sum(1 - 0.7**i for i in range(1, 95))
            assert planner.command_yaw == pytest.approx(expected)
            planner.step((0.0, 0.0, 0.0))
            assert planner.command_yaw == pytest.approx(expected)
            return motion

    baseline, rotated = turn(0.0), turn(2.7)
    assert baseline.positions[1, 0, 0] > 0
    np.testing.assert_allclose(baseline.positions, rotated.positions, atol=1e-6)
    np.testing.assert_allclose(baseline.orientations, rotated.orientations, atol=1e-6)


@pytest.mark.skipif("DIMOS_ANCHOR_RUNTIME" not in os.environ, reason="Needs Archon CPU release")
def test_planner_samples_on_tenth_second_and_replans_a_held_turn() -> None:
    runtime = Path(os.environ["DIMOS_ANCHOR_RUNTIME"])
    with AnchorPolicy(runtime) as policy:
        policy.initialize()
        q = policy.default_angles
    with MotionBricks(runtime) as planner:
        planner.initialize([1.0, 0.0, 0.0, 0.0], q)
        for _ in range(101):
            motion = planner.step((0.0, 0.0, 0.0))
        assert planner.replans == 0

        replans = []
        for tick in range(101, 146):
            previous = planner.replans
            hip = motion.positions[1, 0]
            motion = planner.step((0.3, 0.0, 0.0) if tick < 111 else (0.35, 0.0, 0.25))
            # The relocate encoder subtracts the previous pelvis from this
            # target. Rebasing a clip must preserve it on every planner tick.
            np.testing.assert_array_equal(motion.positions[0, 0], hip)
            if planner.replans != previous:
                replans.append(tick)
        # Mode and speed changes are urgent on the next planner tick. A held
        # yaw rate still changes the heading after the last input transition.
        assert replans[:2] == [105, 115]
        assert len(replans) >= 3
        assert all(tick % 5 == 0 for tick in replans)
