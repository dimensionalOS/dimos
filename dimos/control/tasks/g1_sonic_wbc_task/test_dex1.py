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
from dataclasses import replace
from pathlib import Path
from typing import Literal
from unittest.mock import MagicMock

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.sonic.sonic_pipeline import ONNX_TO_DDS, UPPER_BODY_ONNX_INDICES
from dimos.control.sonic.webxr._test_helpers import body_snapshot
from dimos.control.task import CoordinatorState, JointCommandOutput, SensorStateSnapshot
from dimos.control.tasks.g1_sonic_wbc_task.dex1 import SonicDex1Task
from dimos.control.tasks.g1_sonic_wbc_task.profile import sonic_task
from dimos.control.tasks.registry import control_task_registry
from dimos.hardware.end_effectors.unitree.dex1.base import Dex1Config
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.body_reference import BodyTarget
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.teleop.webxr.controller_types import Buttons


@pytest.fixture
def dex1(sonic_model: Path) -> Iterator[SonicDex1Task]:
    config = sonic_task(simulation=True, coordinated_hands=True)
    config.params.update(
        encoder_onnx=sonic_model, decoder_onnx=sonic_model, planner_onnx=sonic_model
    )
    body = G1WholeBodyConnectionConfig(
        joint_commands={n: PD_INTERFACES for n in config.joint_names}
    )
    sources = {"g1": ConnectionSource(body, ["motor_command"], ["joint_state", "imu"], 60.0)}
    sides: tuple[Literal["left", "right"], ...] = ("left", "right")
    for side in sides:
        name = f"{side}_dex1"
        sources[name] = ConnectionSource(
            Dex1Config(side=side, source=name), ["position_command"], ["joint_state"], 60.0
        )
        sources[name].on_message(
            "joint_state", JointState(name=[f"{name}/finger_1"], position=[0.02])
        )
    task = control_task_registry.create(config.type, config, connections=sources)
    assert isinstance(task, SonicDex1Task)
    try:
        task.start()
        yield task
    finally:
        task.stop()


def _feedback(task: SonicDex1Task, now: float) -> CoordinatorState:
    source = task._connection
    source.on_message(
        "joint_state",
        JointState(
            name=task.config.joint_names, position=task.default_q.tolist(), velocity=[0.0] * 29
        ),
    )
    source.on_message("imu", Imu(orientation=Quaternion(0, 0, 0, 1)))
    return CoordinatorState(
        joints=source.read_joints(),
        t_now=now,
        dt=0.02,
        sensors=SensorStateSnapshot(source.read_sensors()),
    )


def _step(task: SonicDex1Task, now: float) -> list[JointCommandOutput]:
    outputs = task.compute(_feedback(task, now))
    assert outputs is not None, task.fault_reason
    return outputs


def _target(task: SonicDex1Task) -> BodyTarget:
    return BodyTarget(
        generation=task.body_state(0.02).generation,
        execution_id="reach",
        drive=np.array([0.25, 0.0, 0.0]),
        height=0.7,
        wrists=None,
        wrist_quat=None,
        pitch=0.0,
        yaw=None,
        continuity_m_per_rad=0.0,
        openings=(0.0, 1.0),
        gravity=True,
        running=True,
    )


def test_operator_walk_releases_reference_and_preserves_gripper_targets(
    dex1: SonicDex1Task, sonic_pipeline: MagicMock
) -> None:
    assert dex1.body_state(0.0).planner_yaw_offset == 0.0
    assert dex1.compute(_feedback(dex1, 0.0)) is None
    dex1.activate()
    _step(dex1, 0.02)
    target = _target(dex1)
    dex1.on_body_target(target, 0.02)
    body, left, right = _step(dex1, 0.04)
    assert dex1.claim().joints == set(body.joint_names + left.joint_names + right.joint_names)
    calibration = Dex1Calibration()
    assert left.positions == pytest.approx([calibration.finger_position(0.5)])
    assert right.positions == pytest.approx([calibration.finger_position(5.4)])
    sonic_pipeline.set_velocity.assert_called_with(0.25, 0.0, 0.0)
    sonic_pipeline.set_base_height.assert_called_with(0.7)
    assert dex1.body_state(0.04).blocking_reason is None

    dex1.on_twist_command(Twist(linear=Vector3(0, 0.5, 0)), 0.05)
    state = dex1.body_state(0.05)
    assert state.generation != target.generation
    assert state.blocking_reason == "Release drive before starting an action"
    _, left_after, right_after = _step(dex1, 0.06)
    assert (left_after.positions, right_after.positions) == (left.positions, right.positions)
    sonic_pipeline.set_upper_body_wire17.assert_called_with(None, None)
    sonic_pipeline.set_base_height.assert_called_with(-1.0)
    sonic_pipeline.set_velocity.assert_called_with(0.0, 0.5, 0.0)
    dex1.on_body_target(target, 1.1)
    _step(dex1, 1.1)
    sonic_pipeline.set_velocity.assert_called_with(0.0, 0.0, 0.0)


def test_manual_gripper_change_takes_over_and_shared_stop_suppresses_all_outputs(
    dex1: SonicDex1Task, sonic_pipeline: MagicMock
) -> None:
    dex1.arm()
    _step(dex1, 0.0)
    dex1.on_left_gripper(Float32(data=0.0), 0.01)
    target = _target(dex1)
    dex1.on_body_target(target, 0.02)
    _step(dex1, 0.02)
    dex1.on_left_gripper(Float32(data=0.0), 0.03)
    assert dex1.body_state(0.03).generation == target.generation

    dex1.on_left_gripper(Float32(data=1.0), 0.04)
    _, left, _ = _step(dex1, 0.06)
    assert dex1.body_state(0.06).generation != target.generation
    assert left.positions == pytest.approx([Dex1Calibration().finger_position(5.4)])
    sonic_pipeline.set_velocity.assert_called_with(0.0, 0.0, 0.0)

    before = dex1.body_state(0.06)
    stop = Buttons()
    stop.left_primary = stop.right_primary = stop.left_secondary = stop.right_secondary = True
    dex1.on_teleop_buttons(stop, 0.07)
    stopped = dex1.body_state(0.07)
    assert stopped.generation != before.generation
    assert stopped.cancelled_reason == "operator stop"
    with pytest.raises(RuntimeError, match="damping stop is latched"):
        dex1.set_estop(False)
    assert not dex1.reset_runtime_state()
    assert dex1.compute(_feedback(dex1, 0.08)) is None
    assert not dex1.can_command_gripper("left_dex1")


def test_cancel_invalidates_queued_references_and_does_not_refresh_drive(
    dex1: SonicDex1Task, sonic_pipeline: MagicMock
) -> None:
    dex1.arm()
    _step(dex1, 0.0)
    target = _target(dex1)
    dex1.on_body_target(target, 0.02)
    body, _, _ = _step(dex1, 0.02)
    assert body.efforts is not None
    _step(dex1, 1.04)
    sonic_pipeline.set_velocity.assert_called_with(0.0, 0.0, 0.0)

    dex1.on_body_target(replace(target, running=False, cancelled_reason="Cancelled"), 1.05)
    body, _, _ = _step(dex1, 1.06)
    assert body.efforts is None
    assert dex1.body_state(1.06).cancelled_reason == "Cancelled"
    dex1.on_body_target(target, 1.07)
    _step(dex1, 1.08)
    sonic_pipeline.set_velocity.assert_called_with(0.0, 0.0, 0.0)
    sonic_pipeline.set_upper_body_wire17.assert_called_with(None, None)


def test_reset_drops_queued_targets_before_reactivation(
    dex1: SonicDex1Task, sonic_pipeline: MagicMock
) -> None:
    dex1.arm()
    _step(dex1, 0.0)
    target = _target(dex1)
    dex1.on_body_target(target, 0.01)
    assert dex1.reset_runtime_state()
    assert dex1.body_state(0.02).generation != target.generation
    _step(dex1, 0.04)
    dex1.on_body_target(target, 0.05)
    body, _, _ = _step(dex1, 0.06)
    assert body.efforts is None
    sonic_pipeline.set_velocity.assert_called_with(0.0, 0.0, 0.0)


def test_webxr_takes_control_and_invalidates_the_current_generation(
    dex1: SonicDex1Task, sonic_pipeline: MagicMock, mocker: MockerFixture
) -> None:
    clock = mocker.patch("time.perf_counter", return_value=10.0)
    dex1.arm()
    _step(dex1, 10.0)
    target = _target(dex1)
    dex1.on_body_target(target, 10.02)
    _step(dex1, 10.02)
    for i in range(10):
        clock.return_value = 10.1 + i * 0.02
        dex1.on_body_tracking(body_snapshot(capture_time_s=clock.return_value), clock.return_value)
    held = Buttons()
    held.left_primary = held.right_primary = True
    dex1.on_teleop_buttons(Buttons(), 10.28)
    dex1.on_teleop_buttons(held, 10.28)
    _step(dex1, 10.28)
    assert dex1.status()["reference_source"] == "webxr"
    state = dex1.body_state(10.28)
    assert state.generation != target.generation
    assert state.blocking_reason == "Return control to the planner"
    sonic_pipeline.set_upper_body_wire17.assert_called_with(None, None)


def test_only_latest_wrist_reference_reaches_encoder_and_returns_solution_in_feedback(
    dex1: SonicDex1Task, sonic_pipeline: MagicMock
) -> None:
    dex1.arm()
    _step(dex1, 0.0)
    target = _target(dex1)
    pose = KeypointKinematics().local(dex1.default_q)
    displaced = pose.positions[4:6] + np.array([0.01, 0.0, 0.0])
    dex1.on_body_target(target, 0.01)
    dex1.on_body_target(
        replace(
            target,
            wrists=displaced,
            wrist_quat=pose.orientations[4:6],
            drive=np.zeros(3),
            gravity=False,
        ),
        0.02,
    )
    _step(dex1, 0.02)
    sonic_pipeline.set_velocity.assert_called_with(0.0, 0.0, 0.0)
    wire, _ = sonic_pipeline.set_upper_body_wire17.call_args.args
    solved = dex1.body_state(0.02).previous_q
    assert solved is not None and not np.allclose(solved, dex1.default_q)
    np.testing.assert_allclose(wire, solved[ONNX_TO_DDS[UPPER_BODY_ONNX_INDICES]])

    # Finishing with no new wrist solution must keep this pose over the bench.
    dex1.on_body_target(
        replace(target, running=False, drive=np.zeros(3), wrists=None, wrist_quat=None), 0.04
    )
    _step(dex1, 0.04)
    held, _ = sonic_pipeline.set_upper_body_wire17.call_args.args
    np.testing.assert_array_equal(held, wire)
    sonic_pipeline.set_velocity.assert_called_with(0.0, 0.0, 0.0)
    # Gravity support stays active during an upper-body hold until motion is released.
    assert dex1._hold_gravity
    dex1.stop_motion()
    assert not dex1._hold_gravity
