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

"""Tracker routing, lifecycle, sparse controller input and fail-closed output."""

from __future__ import annotations

from contextlib import ExitStack
import importlib.util
import time
from typing import Any
from unittest.mock import MagicMock, PropertyMock

import numpy as np
from numpy.typing import NDArray
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
pytest.importorskip("onnx")

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.holosoma.policy import JOINT_NAMES, KeypointPoses, MotorTargets, Tracker
from dimos.control.holosoma.test_policy import tracker as tracker
from dimos.control.tasks.g1_holosoma_task.g1_holosoma_task import G1HolosomaTask, HolosomaConfig
from dimos.control.tick_loop import TickLoop
from dimos.hardware.end_effectors.unitree.dex1.base import Dex1Config
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1._test_reference_helpers import (
    learned_planner as learned_planner,
)
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.manipulation import ObjectObservation, PoseStage, ReferenceUpdate
from dimos.robot.unitree.g1.test_tin_actions import tin_sample
from dimos.robot.unitree.g1.test_tote_actions import scene as tote_scene
from dimos.robot.unitree.g1.tin_program import EDGE, LEFT, RIGHT
from dimos.robot.unitree.g1.tote_program import ToteCandidate, ToteFeedback, ToteProgram
from dimos.robot.unitree.g1.tote_walk import ToteWalk
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator, G1MotorCoordinator
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame
from dimos.spec.actions import Action
from dimos.teleop.webxr.controller_types import Buttons, Hand
from dimos.teleop.webxr.humanoid import HumanoidWebXRTeleopModule


def start_transfer(c):
    return c.task_invoke(
        "holosoma",
        "start_tote_transfer",
        {
            "candidate": "tilted_transfer",
            "object_pose": [1.41, 3.0, 0.72, 1.0, 0.0, 0.0, 0.0],
            "object_capture_time": time.time(),
            "destination_offset": [0.0, 0.16, 0.0],
            "frame_id": "episode",
        },
    )


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"with_grippers": True, "initial_yaw": np.pi}], indirect=True
)
@pytest.mark.parametrize("takeover", ["stop", "drive", "mode", "gripper", "estop"])
def test_tote_execution_is_cancelled_at_coordinator_input_boundary(coordinator, takeover):
    c, sent, clock, _, q = coordinator
    task = c.get_task("holosoma")
    initial = start_transfer(c)
    clock.return_value += 0.02
    feedback(c, q, stamp=1.02, yaw=np.pi)
    c._tick_loop._tick()
    assert task.execution.program.phase == "raise"
    if takeover == "stop":
        c.task_invoke("holosoma", "stop_motion")
    elif takeover == "drive":
        c.twist_command.transport.publish(Twist(linear=[0.1, 0, 0]))
    elif takeover == "mode":
        c.task_invoke("holosoma", "set_mode", {"mode": "walk"})
    elif takeover == "gripper":
        c.left_gripper_command.transport.publish(Float32(0.5))
    else:
        c.set_estop(True)
    cancelled = c.task_invoke("holosoma", "status")["tote_execution"]
    assert cancelled["execution_id"] == initial["execution_id"]
    assert cancelled["state"] == "cancelled"
    assert cancelled["physical_success"] is None
    count = len(sent)
    clock.return_value += 6.0
    feedback(c, q, stamp=7.02, yaw=np.pi)
    c._tick_loop._tick()
    assert task.execution.program.phase == "raise"
    assert len(sent) == count + int(takeover != "estop")


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"with_grippers": True, "initial_yaw": np.pi}], indirect=True
)
def test_tote_status_is_read_only_and_cancel_requires_current_identity(coordinator):
    c, _, _, _, _ = coordinator
    started = start_transfer(c)
    with pytest.raises(ValueError, match="identity"):
        c.task_invoke("holosoma", "cancel_tote_transfer", {"execution_id": "old-run"})
    with pytest.raises(ValueError, match="already running"):
        start_transfer(c)
    assert c.task_invoke("holosoma", "status")["tote_execution"]["state"] == "running"
    cancelled = c.task_invoke(
        "holosoma", "cancel_tote_transfer", {"execution_id": started["execution_id"]}
    )
    assert cancelled["state"] == "cancelled"


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"with_grippers": True, "initial_yaw": np.pi}], indirect=True
)
def test_gripper_heartbeat_does_not_override_program_but_changed_intent_does(coordinator):
    c, _, clock, _, q = coordinator
    task = c.get_task("holosoma")
    c.left_gripper_command.transport.publish(Float32(1.0))
    start_transfer(c)
    clock.return_value += 0.02
    feedback(c, q, stamp=1.02, yaw=np.pi)
    c._tick_loop._tick()
    c.left_gripper_command.transport.publish(Float32(1.0))
    assert task.execution.state == "running"
    c.left_gripper_command.transport.publish(Float32(0.4))
    assert task.execution.state == "cancelled"
    assert task.grippers[0].opening == pytest.approx(0.4)


@pytest.mark.parametrize("tracker", ["local", "global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"with_grippers": True, "initial_yaw": np.pi}], indirect=True
)
def test_dex_position_output_uses_calibration_and_manual_input_expires(coordinator):
    c, body_commands, clock, _, q = coordinator
    commands = []
    records = []
    with ExitStack() as resources:
        resources.callback(c.left_dex1_position_command.subscribe(commands.append))
        resources.callback(c.policy_command_record.subscribe(records.append))
        body_count = len(body_commands)
        c.left_gripper_command.transport.publish(Float32(0.3))
        c._tick_loop._tick()
        task = c.get_task("holosoma")
        calibration = task.gripper_calibration
        assert commands[-1].position == pytest.approx(
            [calibration.finger_position(calibration.opening_position(0.3))]
        )
        count = len(commands)
        clock.return_value += 0.2
        feedback(c, q, stamp=1.2, yaw=np.pi)
        c._tick_loop._tick()
        assert len(commands) == count
        assert len(records) == len(body_commands) - body_count
        assert {record.robot for record in records} == {"g1"}


@pytest.mark.parametrize("tracker", ["local", "global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [{"with_grippers": True}, {"with_grippers": True, "learned_reference": True}],
    indirect=True,
)
def test_serialized_controller_grip_and_trigger_reach_dex_joint_output(coordinator, webxr):
    c, _, clock, _, _ = coordinator
    commands = []
    with ExitStack() as resources:
        resources.callback(c.left_dex1_position_command.subscribe(commands.append))
        for side in ("left", "right"):
            joy = Joy(
                ts=clock.return_value,
                frame_id=side,
                axes=[0, 0, 0.7, 1],
                buttons=[1, 1, 0, 0, 0, 0],
            )
            assert webxr._dispatch_binary_message(joy.lcm_encode())
        webxr._publish_button_state(webxr._controllers[Hand.LEFT], webxr._controllers[Hand.RIGHT])
        c._tick_loop._tick()
        calibration = c.get_task("holosoma").gripper_calibration
        assert commands[-1].position == pytest.approx(
            [calibration.finger_position(calibration.opening_position(0.3))]
        )


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"with_grippers": True, "initial_yaw": np.pi}], indirect=True
)
def test_stale_gripper_cancels_program_without_falling_back_to_direct_control(coordinator, mocker):
    c, _, clock, _, q = coordinator
    task = c.get_task("holosoma")
    start_transfer(c)
    clock.return_value += 0.02
    feedback(c, q, stamp=1.02, yaw=np.pi)
    mocker.patch.object(task.grippers[0].connection, "ready_for_control", return_value=False)
    commands = []
    with ExitStack() as resources:
        resources.callback(c.left_dex1_position_command.subscribe(commands.append))
        c._tick_loop._tick()
    state = c.task_invoke("holosoma", "status")
    assert state["tote_execution"]["state"] == "cancelled"
    assert state["tote_execution"]["reason"] == "Gripper feedback expired"
    assert state["world_trajectory"] is None
    assert commands == []


@pytest.mark.parametrize(
    "overrides, reason",
    [
        ({"root_alignment_source": "simulator_truth"}, "requires root_alignment_source"),
        ({"variant": "local"}, "Global simulation qualification"),
        ({"simulation": False}, "Global simulation qualification"),
    ],
)
def test_estimated_control_rejects_mislabelled_or_unqualified_config(overrides, reason):
    params = {
        "variant": "global_superodom",
        "simulation": True,
        "root_source": "pointlio",
        "root_alignment_source": "simulator_truth_once",
    }
    with pytest.raises(ValueError, match=reason):
        HolosomaConfig(**(params | overrides))


def test_bundle_cannot_enable_another_policy_or_hardware(tmp_path):
    with pytest.raises(ValueError, match="interactive"):
        HolosomaConfig(tote_action_bundle=tmp_path / "pick.zip", variant="global_mocap")
    with pytest.raises(ValueError, match="simulator truth"):
        HolosomaConfig(
            interactive_kitchen=True,
            simulation=False,
            variant="global_mocap",
            tote_action_bundle=tmp_path / "pick.zip",
        )


def feedback(
    c: G1MotorCoordinator,
    q: NDArray[np.float64],
    *,
    stamp: float = 1.0,
    root: bool = True,
    yaw: float = 0.0,
    position: tuple[float, float, float] = (2, 3, 0.8),
) -> None:
    c.g1_joint_state.transport.publish(
        JointState(ts=stamp, name=G1_JOINT_NAMES, position=q.tolist(), velocity=[0.0] * 29)
    )
    c.g1_imu.transport.publish(Imu(ts=stamp, frame_id="pelvis"))
    if isinstance(c, G1Dex1MotorCoordinator):
        for side in ("left", "right"):
            getattr(c, f"{side}_dex1_joint_state").transport.publish(
                JointState(
                    ts=stamp,
                    name=[f"{side}_dex1/finger_1", f"{side}_dex1/finger_2"],
                    position=[0.02, 0.02],
                    velocity=[0.0, 0.0],
                )
            )
    if root:
        c.g1_odom.transport.publish(
            Odometry(
                ts=stamp,
                frame_id="episode",
                child_frame_id="pelvis",
                pose=Pose(position=position, orientation=Rotation.from_euler("z", yaw).as_quat()),
                twist=Twist(linear=[1, 0, 0]),
            )
        )


@pytest.fixture
def coordinator(tracker, mocker, tmp_path, request, learned_planner):
    overrides = dict(getattr(request, "param", {}))
    initial_root = overrides.pop("initial_root", True)
    initial_yaw = overrides.pop("initial_yaw", 0.0)
    grippers = overrides.pop("with_grippers", False)
    clock = mocker.patch("time.perf_counter", return_value=10.0)
    mocker.patch("time.monotonic", side_effect=lambda: clock.return_value)
    mocker.patch.object(TickLoop, "start")
    mocker.patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
    module = "dimos.control.tasks.g1_holosoma_task.g1_holosoma_task"
    mocker.patch(f"{module}.setup_models")
    mocker.patch(f"{module}.Tracker", return_value=tracker)
    coordinator_type = G1Dex1MotorCoordinator if grippers else G1MotorCoordinator
    c = coordinator_type(
        tick_rate=50,
        connections=[
            G1WholeBodyConnectionConfig(joint_commands={n: PD_INTERFACES for n in G1_JOINT_NAMES}),
            *(
                [Dex1Config(side=side, source=f"{side}_dex1") for side in ("left", "right")]
                if grippers
                else []
            ),
        ],
        tasks=[
            TaskConfig(
                name="holosoma",
                type="g1_holosoma",
                joint_names=G1_JOINT_NAMES,
                auto_start=True,
                params={
                    "simulation": True,
                    "variant": tracker.variant,
                    "auto_arm": True,
                    "auto_dry_run": False,
                    "default_ramp_seconds": 0.0,
                    "motion_directory": tmp_path,
                    "root_frame": "episode",
                    "pelvis_frame": "pelvis",
                    **({"gripper_sources": ("left_dex1", "right_dex1")} if grippers else {}),
                    **overrides,
                },
            )
        ],
    )
    for port in [*c.inputs, *c.outputs]:
        c.set_transport(port, LocalTransport())
    sent = []
    unsubscribe = c.g1_motor_command.subscribe(sent.append)
    order = [tracker.contract.dof_names.index(name) for name in JOINT_NAMES]
    q = np.asarray(tracker.contract.default_joint_pos)[order]
    try:
        c.start()
        feedback(c, q, root=initial_root, yaw=initial_yaw)
        c._tick_loop._tick()
        yield c, sent, clock, tracker, q
    finally:
        unsubscribe()
        c.stop()


@pytest.mark.parametrize("tracker", ["local", "global_mocap", "global_superodom"], indirect=True)
def test_holosoma_history_matches_the_complete_published_motor_command(coordinator):
    c, sent, clock, _, q = coordinator
    frame = c.control_history.recent(1, clock.return_value)[0]

    np.testing.assert_array_equal(frame.q, q)
    assert frame.target == tuple(sent[-1].q)
    assert frame.kp == tuple(sent[-1].kp)
    assert frame.kd == tuple(sent[-1].kd)


@pytest.mark.parametrize("tracker", ["local", "global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize(
    "offset, expected_effort, expected_velocity", [(0.2, -1.9, 0.0), (4.0, -35.0, -9.8)]
)
def test_policy_pd_setpoint_conversion_preserves_published_torque_and_history(
    coordinator, mocker, offset, expected_effort, expected_velocity
):
    c, sent, clock, tracker, q = coordinator
    task = c._tasks["holosoma"]
    index = JOINT_NAMES.index("waist_pitch_joint")
    raw = q.copy()
    raw[index] = task.lower[index] - offset
    command = MotorTargets(raw, np.zeros(29), np.full(29, 0.1), np.full(29, 10.0), np.full(29, 0.5))
    mocker.patch.object(tracker, "step", return_value=command)
    clock.return_value += 0.02
    feedback(c, q, stamp=1.02)
    c._tick_loop._tick()

    published = sent[-1]
    assert published.q[index] == pytest.approx(task.lower[index])
    assert published.tau[index] == pytest.approx(expected_effort)
    assert published.dq[index] == pytest.approx(expected_velocity)
    np.testing.assert_allclose(
        np.array(published.kp) * (np.array(published.q) - q)
        + np.array(published.kd) * published.dq
        + published.tau,
        command.kp * (command.q - q) + command.kd * command.dq + command.tau,
        atol=1e-14,
    )
    status = c.task_invoke("holosoma", "status")
    assert status["fault_reason"] is None
    assert status["pd_reparameterization"]["joints"] == [G1_JOINT_NAMES[index]]
    assert status["pd_reparameterization"]["max_added_feedforward_nm"] == pytest.approx(
        abs(expected_effort - 0.1)
    )
    assert status["pd_reparameterization"]["max_velocity_target_change_rad_s"] == pytest.approx(
        abs(expected_velocity)
    )
    history = c.control_history.recent(1, clock.return_value)[0]
    assert history.target == tuple(published.q)
    assert history.target_velocity == tuple(published.dq)
    assert history.feedforward == tuple(published.tau)


@pytest.mark.parametrize("tracker", ["local", "global_mocap", "global_superodom"], indirect=True)
def test_unrepresentable_pd_effort_latches_fault_before_any_motor_write(coordinator, mocker):
    c, sent, clock, tracker, q = coordinator
    raw = q.copy()
    raw[JOINT_NAMES.index("waist_pitch_joint")] = -100.0
    step = mocker.patch.object(
        tracker,
        "step",
        return_value=MotorTargets(raw, np.zeros(29), np.zeros(29), np.full(29, 40.0), np.ones(29)),
    )
    before = len(sent)
    clock.return_value += 0.02
    feedback(c, q, stamp=1.02)
    c._tick_loop._tick()
    assert len(sent) == before
    status = c.task_invoke("holosoma", "status")
    assert "effort/velocity command limits" in status["fault_reason"]
    assert status["control_state"] == "fault"
    clock.return_value += 0.02
    feedback(c, q, stamp=1.04)
    c._tick_loop._tick()
    assert len(sent) == before
    step.assert_called_once()


@pytest.mark.parametrize("coordinator", [{"auto_dry_run": True}], indirect=True)
def test_dry_run_keeps_hold_without_converting_or_executing_policy(coordinator, mocker):
    c, sent, clock, tracker, q = coordinator
    step = mocker.spy(tracker, "step")
    clock.return_value += 0.02
    feedback(c, q, stamp=1.02)
    c._tick_loop._tick()
    step.assert_not_called()
    np.testing.assert_allclose(sent[-1].q, q)
    np.testing.assert_array_equal(sent[-1].tau, np.zeros(29))
    assert c.task_invoke("holosoma", "status")["pd_reparameterization"] is None


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [
        {"initial_root": False},
        {
            "initial_root": False,
            "root_source": "pointlio",
            "root_alignment_source": "simulator_truth_once",
        },
    ],
    indirect=True,
)
def test_global_waits_for_root_before_releasing_simulation_startup(coordinator, mocker):
    c, sent, clock, tracker, q = coordinator
    step = mocker.spy(tracker, "step")
    for i in range(1, 16):
        clock.return_value = 10 + i * 0.02
        feedback(c, q, stamp=1 + i * 0.02, root=False)
        c._tick_loop._tick()
    status = c.task_invoke("holosoma", "status")
    assert sent == []  # Even a preparation command releases the simulated floating base.
    assert not status["armed"]
    assert status["fault_reason"] is None
    assert "Waiting for valid" in status["reason"]
    step.assert_not_called()

    feedback(c, q, stamp=1.3)
    c._tick_loop._tick()
    assert sent[-1].q == pytest.approx(q)
    assert c.task_invoke("holosoma", "status")["armed"]
    step.assert_not_called()
    clock.return_value += 0.02
    feedback(c, q, stamp=1.32)
    c._tick_loop._tick()
    step.assert_called_once()
    np.testing.assert_allclose(step.call_args.kwargs["root"].position, [2, 3, 0.8])


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [{"root_source": "pointlio", "root_alignment_source": "simulator_truth_once"}],
    indirect=True,
)
@pytest.mark.parametrize(
    "fault, expected",
    [
        ("late", "capture expired"),
        ("future", "ahead of encoder clock"),
        ("dropout", "root pose expired"),
        ("gyro_gap", "gyro capture gap"),
        ("position_jump", "discontinuity"),
        ("heading_jump", "discontinuity"),
        ("clock_reset", "moved backwards"),
        ("bad_pose", "nonfinite"),
    ],
)
def test_estimated_root_faults_stop_output_and_do_not_self_resume(coordinator, fault, expected):
    c, sent, clock, _, q = coordinator
    clock.return_value += 0.02
    feedback(c, q, stamp=1.02, root=False)
    msg = Odometry(
        ts=1.02,
        frame_id="episode",
        child_frame_id="pelvis",
        pose=Pose(position=[2.02, 3, 0.8]),
        twist=Twist(linear=[1, 0, 0]),
    )
    if fault == "late":
        feedback(c, q, stamp=1.2, root=False)
    elif fault == "future":
        msg.ts = 1.2
        msg.pose.pose.position.x = 2.2
    elif fault == "dropout":
        clock.return_value += 0.15
        feedback(c, q, stamp=1.17, root=False)
    elif fault == "gyro_gap":
        clock.return_value += 0.024
        msg.ts = 1.044
        feedback(c, q, stamp=msg.ts, root=False)
    elif fault == "position_jump":
        msg.pose.pose.position.x += 0.5
    elif fault == "heading_jump":
        msg.pose.pose.orientation = Quaternion(*Rotation.from_euler("z", 0.3).as_quat())
    elif fault == "clock_reset":
        msg.ts = 0.9
    elif fault == "bad_pose":
        msg.pose.pose.position.x = np.nan
    before = len(sent)
    if fault != "dropout":
        c.g1_odom.transport.publish(msg)
    c._tick_loop._tick()
    status = c.task_invoke("holosoma", "status")
    assert len(sent) == before
    assert expected in status["fault_reason"]
    assert status["reason"] == status["fault_reason"]
    assert status["root_source"] == "pointlio"
    assert status["root_alignment_source"] == "simulator_truth_once"
    if fault == "late":
        # Rejected input never replaces the last accepted sample.
        assert status["root_capture_time_s"] == 1
        assert status["root_capture_age_ms"] == pytest.approx(200)
        assert status["fault_diagnostics"]["received_root_capture"] == 1.02
    clock.return_value += 0.02
    feedback(c, q, stamp=1.22)
    c._tick_loop._tick()
    assert len(sent) == before
    assert not c.task_invoke("holosoma", "arm")
    assert not c.task_invoke("holosoma", "activate")


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [{"root_source": "pointlio", "root_alignment_source": "simulator_truth_once"}],
    indirect=True,
)
def test_small_root_drift_is_not_misrepresented_as_detectable_absolute_error(coordinator, mocker):
    c, _, clock, native, q = coordinator
    step = mocker.spy(native, "step")
    # 1 mm/capture drift is continuous and must not be magically corrected by
    # truth or rejected as a jump. Its effect belongs in closed-loop evaluation.
    for frame in range(1, 11):
        clock.return_value = 10 + frame * 0.02
        stamp = 1 + frame * 0.02
        feedback(c, q, stamp=stamp, root=False)
        c.g1_odom.transport.publish(
            Odometry(
                ts=stamp,
                frame_id="episode",
                child_frame_id="pelvis",
                pose=Pose(position=[2 + frame * 0.001, 3, 0.8]),
                twist=Twist(linear=[0.05, 0, 0]),
            )
        )
        c._tick_loop._tick()
    assert c.task_invoke("holosoma", "status")["fault_reason"] is None
    np.testing.assert_allclose(step.call_args.kwargs["root"].position, [2.01, 3, 0.8])


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [{"root_source": "pointlio", "root_alignment_source": "simulator_truth_once"}],
    indirect=True,
)
def test_root_guard_accepts_gyro_corroborated_rotation_with_changing_angular_velocity(coordinator):
    c, sent, clock, _, q = coordinator
    # An angular pulse returns to zero. A constant endpoint-velocity predictor
    # would call this real 0.2rad motion a discontinuity; gyro integration must not.
    c.g1_imu.transport.publish(Imu(ts=1.005, frame_id="pelvis", angular_velocity=Vector3(0, 0, 40)))
    clock.return_value += 0.01
    feedback(c, q, stamp=1.01, root=False)
    before = len(sent)
    c.g1_odom.transport.publish(
        Odometry(
            ts=1.01,
            frame_id="episode",
            child_frame_id="pelvis",
            pose=Pose(position=[2.01, 3, 0.8], orientation=Rotation.from_euler("z", 0.2).as_quat()),
            twist=Twist(linear=[1, 0, 0]),
        )
    )
    c._tick_loop._tick()
    status = c.task_invoke("holosoma", "status")
    assert status["fault_reason"] is None
    assert len(sent) == before + 1
    np.testing.assert_allclose(status["root_innovation"], [0, 0], atol=1e-12)


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize(
    "coordinator",
    [{"root_source": "pointlio", "root_alignment_source": "simulator_truth_once"}],
    indirect=True,
)
def test_estimated_orientation_uses_gyro_without_renewing_localization(coordinator, mocker):
    c, sent, clock, native, q = coordinator
    # This test checks the observation and its expiry, independently of the
    # toy ONNX fixture's unbounded response to the deliberate gyro pulse.
    step = mocker.patch.object(
        native,
        "step",
        return_value=MotorTargets(q.copy(), np.zeros(29), np.zeros(29), np.ones(29), np.ones(29)),
    )
    # No new odometry. IMU world orientation deliberately disagrees with the
    # localizer: only integrated body gyro may advance the estimated heading.
    for stamp in (1.005, 1.01):
        c.g1_imu.transport.publish(
            Imu(
                ts=stamp,
                frame_id="pelvis",
                orientation=Quaternion(1, 0, 0, 0),
                angular_velocity=Vector3(0, 0, 20),
            )
        )
    clock.return_value += 0.01
    c._tick_loop._tick()
    np.testing.assert_allclose(
        Rotation.from_quat(step.call_args.args[2], scalar_first=True).as_rotvec(),
        [0, 0, 0.15],
        atol=1e-12,
    )
    np.testing.assert_allclose(step.call_args.kwargs["root"].position, [2, 3, 0.8])
    np.testing.assert_allclose(step.call_args.kwargs["root"].velocity, [1, 0, 0])
    status = c.task_invoke("holosoma", "status")
    assert status["root_capture_time_s"] == 1
    assert status["root_orientation_capture_time_s"] == 1.01
    assert status["root_capture_age_ms"] == pytest.approx(10)
    before = len(sent)
    clock.return_value += 0.15
    feedback(c, q, stamp=1.16, root=False)
    c._tick_loop._tick()
    assert len(sent) == before
    assert "expired" in c.task_invoke("holosoma", "status")["fault_reason"]


def test_native_gains_and_action_flow_through_single_motor_owner(coordinator):
    c, sent, clock, native, q = coordinator
    clock.return_value += 0.02
    c._tick_loop._tick()
    status = c.task_invoke("holosoma", "status")
    assert status["control_state"] == "control"
    assert status["fault_reason"] is None
    assert sent[-1].kp == pytest.approx(native.native.joint_kp)
    assert sent[-1].kd == pytest.approx(native.native.joint_kd)
    assert len(sent[-1].q) == 29
    assert not np.allclose(sent[-1].q, q)


def test_list_motion_is_read_only_and_modes_reflect_reference_support(coordinator):
    c, _, _, native, _ = coordinator
    before = c.task_invoke("holosoma", "status")
    assert c.task_invoke("holosoma", "list_motion_clips") == []
    assert c.task_invoke("holosoma", "status") == before
    c.twist_command.transport.publish(Twist(linear=[0.3, 0, 0]))
    status = c.task_invoke("holosoma", "status")
    if native.variant == "local":
        assert status["reference_mode"] == "hold"
        assert "not available" in status["reason"]
        assert not status["capabilities"]["walk_while_tracking"]
        assert c.task_invoke("holosoma", "list_modes") == ["hold"]
    else:
        assert status["reference_mode"] == "walk"
        assert status["capabilities"]["walk_while_tracking"]
        assert c.task_invoke("holosoma", "list_modes") == ["hold", "walk", "three_point"]


def test_global_uses_odom_orientation_and_rotates_child_frame_velocity(coordinator, mocker):
    c, _, clock, native, q = coordinator
    step = mocker.spy(native, "step")
    clock.return_value += 0.02
    feedback(c, q, stamp=2.0, yaw=np.pi / 2)
    c._tick_loop._tick()
    root = step.call_args.kwargs["root"]
    if native.variant == "local":
        assert root is None
        return
    np.testing.assert_allclose(root.position, [2, 3, 0.8])
    np.testing.assert_allclose(root.velocity, [0, 1, 0], atol=1e-7)
    np.testing.assert_allclose(step.call_args.args[2], [np.sqrt(0.5), 0, 0, np.sqrt(0.5)])


def world_request(
    c: G1MotorCoordinator, *, distance: float = 0.12, duration: float = 2.0
) -> dict[str, Any]:
    task = c._tasks["holosoma"]
    assert (
        isinstance(task, G1HolosomaTask)
        and task.kinematics is not None
        and task.current_root is not None
    )
    actual = task.kinematics.world(task.current_q, task.current_root.position, task.current_quat)
    poses = np.column_stack((actual.positions[[4, 5, 1]], actual.orientations[[4, 5, 1]]))
    poses[:, 0] += distance
    return {
        "left_wrist": poses[0].tolist(),
        "right_wrist": poses[1].tolist(),
        "torso": poses[2].tolist(),
        "frame_id": "episode",
        "duration": duration,
    }


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_walk_and_hold_status_report_executed_world_targets_without_mutating_control(coordinator):
    c, sent, clock, _, q = coordinator
    assert c.task_invoke("holosoma", "status")["world_reference"] is None
    start = world_request(c, distance=0)
    assert c.task_invoke("holosoma", "set_mode", {"mode": "walk"})
    c.twist_command.transport.publish(Twist(linear=[0.1, 0, 0]))
    clock.return_value += 0.02
    feedback(c, q, stamp=2.0)
    c._tick_loop._tick()

    state = c.task_invoke("holosoma", "status")
    reference = state["world_reference"]
    assert state["world_trajectory"] is None
    assert reference["frame_id"] == "episode"
    assert reference["body_names"] == ["left_wrist", "right_wrist", "torso"]
    for i, body in enumerate(reference["body_names"]):
        np.testing.assert_allclose(
            reference["positions"][i], np.array(start[body][:3]) + np.array([0.002, 0, 0])
        )
        np.testing.assert_allclose(reference["orientations_wxyz"][i], start[body][3:])
        assert reference["tracking_errors"][body]["position_m"] == pytest.approx(0.002)

    c.task_invoke("holosoma", "stop_motion")
    publications = len(sent)
    held = c.task_invoke("holosoma", "status")["world_reference"]
    np.testing.assert_allclose(held["positions"], reference["positions"])
    held["positions"][0][0] += 10.0
    np.testing.assert_allclose(
        c.task_invoke("holosoma", "status")["world_reference"]["positions"], reference["positions"]
    )
    assert len(sent) == publications


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_world_trajectory_stops_at_executed_reference_and_drive_takes_over(coordinator, mocker):
    c, sent, clock, native, q = coordinator
    reset = mocker.spy(native, "reset")
    reference = mocker.spy(native, "set_reference")
    kwargs = world_request(c)
    assert c.task_invoke("holosoma", "list_reference_frames") == ["episode"]
    assert c.task_invoke("holosoma", "move_to_world_targets", kwargs)
    clock.return_value += 0.5
    feedback(c, q, stamp=2.0)
    c._tick_loop._tick()
    executed = reference.call_args.kwargs["sparse"]
    expected_x = kwargs["left_wrist"][0] - 0.12 + 0.12 * 0.103515625
    assert executed.positions[0, 4, 0] == pytest.approx(expected_x)
    assert len(sent) >= 2
    state = c.task_invoke("holosoma", "status")
    assert state["world_trajectory"]["reference_state"] == "advancing"
    assert state["world_trajectory"]["tracking_errors"]["left_wrist"]["position_m"] > 0.01
    np.testing.assert_allclose(
        state["world_reference"]["positions"], executed.positions[0, [4, 5, 1]]
    )

    c.task_invoke("holosoma", "stop_motion")
    clock.return_value += 0.02
    feedback(c, q, stamp=3.0)
    c._tick_loop._tick()
    held = reference.call_args.kwargs["sparse"]
    np.testing.assert_allclose(held.positions[0], executed.positions[0], atol=1e-14)
    assert c.task_invoke("holosoma", "status")["reference_mode"] == "hold"

    assert c.task_invoke("holosoma", "move_to_world_targets", kwargs)
    c.twist_command.transport.publish(Twist(linear=[0.1, 0, 0]))
    state = c.task_invoke("holosoma", "status")
    assert state["reference_mode"] == "walk"
    assert state["world_trajectory"] is None
    reset.assert_not_called()


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize(
    "change, reason",
    [({"frame_id": "object"}, "Resolve world targets"), ({"duration": 0.01}, "speed limits")],
)
def test_rejected_world_request_preserves_running_reference(coordinator, change, reason):
    c, _, _, _, _ = coordinator
    kwargs = world_request(c)
    assert c.task_invoke("holosoma", "move_to_world_targets", kwargs)
    original = c._tasks["holosoma"].world_trajectory
    assert not c.task_invoke("holosoma", "move_to_world_targets", kwargs | change)
    assert c._tasks["holosoma"].world_trajectory is original
    assert reason in c.task_invoke("holosoma", "status")["reason"]


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_world_trajectory_time_completion_is_not_reported_as_physical_arrival(coordinator):
    c, _, clock, _, q = coordinator
    assert c.task_invoke("holosoma", "move_to_world_targets", world_request(c))
    clock.return_value += 2.1
    feedback(c, q, stamp=2.0)
    c._tick_loop._tick()
    state = c.task_invoke("holosoma", "status")
    assert state["world_trajectory"]["reference_state"] == "holding_endpoint"
    assert state["world_trajectory"]["tracking_errors"]["left_wrist"][
        "position_m"
    ] == pytest.approx(0.12)


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_world_trajectory_cannot_bypass_estop(coordinator):
    c, sent, clock, _, q = coordinator
    kwargs = world_request(c)
    assert c.task_invoke("holosoma", "move_to_world_targets", kwargs)
    c.set_estop(True)
    before = len(sent)
    clock.return_value += 0.02
    feedback(c, q, stamp=2.0)
    c._tick_loop._tick()
    assert len(sent) == before
    assert not c.task_invoke("holosoma", "move_to_world_targets", kwargs)
    assert c.task_invoke("holosoma", "status")["control_state"] == "fault"


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_invalid_world_quaternion_does_not_replace_valid_trajectory(coordinator):
    c, _, _, _, _ = coordinator
    kwargs = world_request(c)
    assert c.task_invoke("holosoma", "move_to_world_targets", kwargs)
    original = c._tasks["holosoma"].world_trajectory
    kwargs["left_wrist"][3:] = [0, 0, 0, 0]
    with pytest.raises(ValueError, match="unit WXYZ"):
        c.task_invoke("holosoma", "move_to_world_targets", kwargs)
    assert c._tasks["holosoma"].world_trajectory is original


@pytest.mark.parametrize("tracker", ["local"], indirect=True)
def test_local_does_not_advertise_or_accept_world_targets(coordinator):
    c, _, _, _, _ = coordinator
    pose = [0, 0, 0, 1, 0, 0, 0]
    assert not c.task_invoke(
        "holosoma",
        "move_to_world_targets",
        {
            "left_wrist": pose,
            "right_wrist": pose,
            "torso": pose,
            "frame_id": "episode",
            "duration": 2,
        },
    )
    state = c.task_invoke("holosoma", "status")
    assert not state["capabilities"]["world_targets"]
    assert "require Global" in state["reason"]


def test_global_does_not_accept_repeated_root_stamp_as_fresh(coordinator):
    c, sent, clock, native, q = coordinator
    clock.return_value += 0.2
    feedback(c, q, stamp=1.0)
    count = len(sent)
    c._tick_loop._tick()
    status = c.task_invoke("holosoma", "status")
    if native.variant == "local":
        assert status["fault_reason"] is None
        return
    assert len(sent) == count
    assert "root pose expired" in status["fault_reason"]
    clock.return_value += 0.02
    feedback(c, q, stamp=3.0)
    c._tick_loop._tick()
    assert len(sent) == count  # no unannounced recovery after the fault


def test_root_frame_rejection_clears_when_valid_data_arrives(coordinator):
    c, _, clock, _, q = coordinator
    c.g1_odom.transport.publish(Odometry(ts=2.0, frame_id="wrong", child_frame_id="pelvis"))
    assert "Wrong root frame" in c.task_invoke("holosoma", "status")["reason"]
    clock.return_value += 0.02
    feedback(c, q, stamp=3.0)
    assert c.task_invoke("holosoma", "status")["reason"] is None


@pytest.mark.parametrize("stop", ["desktop", "controllers"])
def test_common_estop_suppresses_fallback_motor_commands(coordinator, stop):
    c, sent, clock, _, q = coordinator
    if stop == "desktop":
        c.set_estop(True)
    else:
        buttons = Buttons()
        for field in ("left_primary", "right_primary", "left_secondary", "right_secondary"):
            setattr(buttons, field, True)
        c.teleop_buttons.transport.publish(buttons)
    count = len(sent)
    clock.return_value += 0.02
    feedback(c, q, stamp=2.0)
    c._tick_loop._tick()
    assert len(sent) == count
    assert c.task_invoke("holosoma", "status")["control_state"] == "fault"


def test_clip_end_and_stop_preserve_last_reference_and_episode_alignment(
    coordinator, tmp_path, mocker
):
    c, _, clock, native, q = coordinator
    poses = np.tile(q, (4, 1))
    poses[:, 18] += np.linspace(0, 0.05, 4)
    np.savez(
        tmp_path / "reach.npz",
        fps=50.0,
        joint_names=JOINT_NAMES,
        joint_pos=poses,
        joint_vel=np.zeros_like(poses),
        body_names=["pelvis"],
        body_quat_w=np.tile([1.0, 0, 0, 0], (4, 1, 1)),
        body_pos_w=np.tile([2.0, 3.0, 0.8], (4, 1, 1)),
    )
    assert c.task_invoke("holosoma", "play_motion_clip", kwargs={"name": "reach"})
    reset = mocker.spy(native, "reset")
    for frame in range(5):
        clock.return_value += 0.02
        feedback(c, q, stamp=frame + 2.0)
        c._tick_loop._tick()
    assert c.task_invoke("holosoma", "status")["reference_mode"] == "hold"
    c.task_invoke("holosoma", "stop_motion")
    task = c._tasks["holosoma"]
    np.testing.assert_allclose(task.reference.joint_pos(0), poses[-1])
    reset.assert_not_called()


def test_clip_rejects_pose_jump_and_dry_run_requires_explicit_reactivation(coordinator, tmp_path):
    c, sent, clock, native, q = coordinator
    np.savez(
        tmp_path / "jump.npz",
        fps=50.0,
        joint_names=JOINT_NAMES,
        joint_pos=(q + 1)[None],
        joint_vel=np.zeros((1, 29)),
        body_names=["pelvis"],
        body_quat_w=np.array([[[1.0, 0, 0, 0]]]),
        body_pos_w=np.array([[[2.0, 3.0, 0.8]]]),
    )
    assert not c.task_invoke("holosoma", "play_motion_clip", kwargs={"name": "jump"})
    assert "entry limit" in c.task_invoke("holosoma", "status")["reason"]
    assert c.task_invoke("holosoma", "disarm")
    c.task_invoke("holosoma", "set_dry_run", kwargs={"enabled": True})
    clock.return_value += 0.02
    c._tick_loop._tick()
    assert sent[-1].q == pytest.approx(q)
    assert c.task_invoke("holosoma", "activate", kwargs={"ramp_seconds": 0.0})
    clock.return_value += 0.02
    c._tick_loop._tick()
    status = c.task_invoke("holosoma", "status")
    assert status["armed"] and not status["dry_run"] and status["fault_reason"] is None


@pytest.fixture
def continuation_clips(coordinator, tmp_path):
    q = coordinator[-1]
    first = np.tile(q, (3, 1))
    first[:, 18] += [0.0, 0.01, 0.02]
    next_pose = np.tile(first[-1], (4, 1))
    next_pose[2:, 18] += [0.01, 0.02]
    for name in ("first", "next", "joint_jump", "anchor_turn", "anchor_shift", "moving_start"):
        poses = first.copy() if name == "first" else next_pose.copy()
        roots = np.tile([2.0, 3.0, 0.8], (len(poses), 1, 1))
        rotations = np.tile([1.0, 0, 0, 0], (len(poses), 1, 1))
        velocity = np.zeros_like(poses)
        if name == "joint_jump":
            poses[:, 18] += 0.01
        elif name == "anchor_turn":
            rotations[:] = Rotation.from_euler("z", 0.01).as_quat(scalar_first=True)
        elif name == "anchor_shift":
            roots[:, :, 0] += 0.01
        elif name == "moving_start":
            poses[1, 18] += 0.01
            velocity[0, 18] = 0.5
        np.savez(
            tmp_path / f"{name}.npz",
            fps=50.0,
            joint_names=JOINT_NAMES,
            joint_pos=poses,
            joint_vel=velocity,
            body_names=["pelvis"],
            body_quat_w=rotations,
            body_pos_w=roots,
        )
    return first, next_pose


@pytest.mark.parametrize("tracker", ["local", "global_mocap", "global_superodom"], indirect=True)
def test_clip_continuation_preserves_episode_and_advances_next_reference(
    coordinator, continuation_clips, mocker
):
    c, sent, clock, native, q = coordinator
    assert c.task_invoke("holosoma", "play_motion_clip", {"name": "first"})
    # Existing steady tracking error must not turn a continuous reference into
    # a new episode entry. Physical endpoint acceptance belongs to the caller.
    measured = q.copy()
    measured[18] -= 0.27
    reset = mocker.spy(native, "reset")
    step = mocker.patch.object(
        native,
        "step",
        return_value=MotorTargets(q, np.zeros(29), np.zeros(29), np.ones(29), np.ones(29)),
    )
    for frame in range(3):
        clock.return_value += 0.02
        feedback(c, measured, stamp=2.0 + frame * 0.02)
        c._tick_loop._tick()
    task = c._tasks["holosoma"]
    episode_start = task.started_at
    previous_elapsed = step.call_args.kwargs["elapsed_seconds"]
    previous_count = len(sent)
    assert c.task_invoke("holosoma", "continue_motion_clip", {"name": "next"})
    for frame in range(3):
        clock.return_value += 0.02
        feedback(c, measured, stamp=3.0 + frame * 0.02)
        c._tick_loop._tick()
    reset.assert_not_called()
    assert task.started_at == episode_start
    assert step.call_args.kwargs["elapsed_seconds"] > previous_elapsed
    assert len(sent) == previous_count + 3
    np.testing.assert_array_equal(
        task.reference.joint_pos(task.last_reference_frame),
        continuation_clips[1][2].astype(np.float32),
    )
    assert c.task_invoke("holosoma", "status")["clip"] == "next"


@pytest.mark.parametrize(
    "tracker,name",
    [
        (variant, name)
        for variant in ("local", "global_mocap", "global_superodom")
        for name in ("joint_jump", "anchor_turn", "anchor_shift", "moving_start")
        if not (variant == "local" and name == "anchor_shift")
    ],
    indirect=["tracker"],
)
def test_clip_continuation_rejects_discontinuity_without_changing_reference(
    coordinator, continuation_clips, name, mocker
):
    c, _, clock, native, q = coordinator
    assert c.task_invoke("holosoma", "play_motion_clip", {"name": "first"})
    assert not c.task_invoke("holosoma", "continue_motion_clip", {"name": "next"})
    assert "completed dense motion hold" in c.task_invoke("holosoma", "status")["reason"]
    for frame in range(3):
        clock.return_value += 0.02
        feedback(c, q, stamp=2.0 + frame * 0.02)
        c._tick_loop._tick()
    task = c._tasks["holosoma"]
    held_reference = task.reference
    reset = mocker.spy(native, "reset")
    assert not c.task_invoke("holosoma", "continue_motion_clip", {"name": name})
    assert "match the held" in c.task_invoke("holosoma", "status")["reason"]
    assert task.reference is held_reference
    assert task.mode == "hold"
    reset.assert_not_called()
    c.set_estop(True)
    assert not c.task_invoke("holosoma", "continue_motion_clip", {"name": "next"})


@pytest.fixture
def webxr(coordinator):
    c, _, _, native, _ = coordinator
    module = HumanoidWebXRTeleopModule(policy=f"holosoma_{native.variant}")
    for port in [*module.inputs, *module.outputs]:
        module.set_transport(port, LocalTransport())
    for source, target in (
        ("tele_cmd_vel", "twist_command"),
        ("teleop_buttons", "teleop_buttons"),
        ("left_controller_output", "left_cartesian_command"),
        ("right_controller_output", "right_cartesian_command"),
        ("head_pose", "head_pose"),
        ("left_gripper_command", "left_gripper_command"),
        ("right_gripper_command", "right_gripper_command"),
    ):
        module.set_transport(source, getattr(c, target).transport)
    try:
        yield module
    finally:
        module.stop()


def xr_frame(
    coordinator: tuple[
        G1MotorCoordinator, list[MotorCommandArray], MagicMock, Tracker, NDArray[np.float64]
    ],
    webxr: HumanoidWebXRTeleopModule,
    *,
    l3: int = 0,
    r3: int = 0,
    reach: float = 0.0,
    forward: float = 0.0,
    yaw: float = 0.0,
    head_yaw: float = 0.0,
    translation: float = 0.0,
    poses: bool = True,
    buttons: bool = True,
    face: bool = False,
) -> None:
    c, _, clock, _, q = coordinator
    clock.return_value += 0.02
    stamp = clock.return_value
    feedback(c, q, stamp=stamp)
    if poses:
        for side, position in (
            ("left", [-0.25 + translation, 1.2 + reach, -0.3]),
            ("right", [0.25 + translation, 1.2, -0.3]),
            ("head", [translation, 1.6, 0.0]),
        ):
            pose = PoseStamped(
                ts=stamp,
                frame_id=side,
                position=position,
                orientation=Rotation.from_euler("y", head_yaw if side == "head" else 0).as_quat(),
            )
            assert webxr._dispatch_binary_message(pose.lcm_encode())
    if buttons:
        for side in ("left", "right"):
            joy = Joy(
                ts=stamp,
                frame_id=side,
                axes=[-yaw if side == "right" else 0, -forward if side == "left" else 0, 0, 0],
                buttons=[0, 0, 0, l3 if side == "left" else r3, int(face), int(face)],
            )
            assert webxr._dispatch_binary_message(joy.lcm_encode())
        webxr._publish_button_state(webxr._controllers[Hand.LEFT], webxr._controllers[Hand.RIGHT])
    assert c._tick_loop is not None
    c._tick_loop._tick()


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_serialized_l3_takes_over_world_trajectory_and_recalibrates(coordinator, webxr, mocker):
    c, sent, _, native, _ = coordinator
    reset = mocker.spy(native, "reset")
    assert c.task_invoke("holosoma", "move_to_world_targets", world_request(c))

    xr_frame(coordinator, webxr, l3=1)

    state = c.task_invoke("holosoma", "status")
    assert state["reference_mode"] == "three_point"
    assert state["world_trajectory"] is None
    assert state["three_point"]["calibrated"]
    assert sent[-1].kp == pytest.approx(native.native.joint_kp)
    reset.assert_not_called()


def test_webxr_l3_wrist_reach_and_drive_keep_sparse_tracking_and_motor_gains(
    coordinator, webxr, mocker
):
    c, sent, _, native, _ = coordinator
    reset = mocker.spy(native, "reset")
    xr_frame(coordinator, webxr, l3=1)
    status = c.task_invoke("holosoma", "status")
    if native.variant == "local":
        assert status["reference_mode"] == "hold"
        assert "dense references" in status["reason"]
        return
    assert status["reference_mode"] == "three_point" and not status["tracking_paused"]
    task = c._tasks["holosoma"]
    initial = task.global_reference.local_positions.copy()
    previous_command = np.asarray(sent[-1].q)
    xr_frame(coordinator, webxr, reach=0.1)
    assert task.global_reference.local_positions[4, 2] == pytest.approx(initial[4, 2] + 0.1)
    assert np.linalg.norm(np.asarray(sent[-1].q) - previous_command) > 0.01
    held = task.global_reference.local_positions.copy()
    anchor = task.global_reference.position.copy()
    xr_frame(coordinator, webxr, reach=0.1, forward=0.4, yaw=0.4)
    assert c.task_invoke("holosoma", "status")["reference_mode"] == "three_point"
    np.testing.assert_array_equal(task.global_reference.local_positions, held)
    assert np.linalg.norm(task.global_reference.position - anchor) > 0.003
    assert sent[-1].kp == pytest.approx(native.native.joint_kp)
    assert sent[-1].kd == pytest.approx(native.native.joint_kd)
    reset.assert_not_called()


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_head_look_and_common_room_translation_do_not_change_torso_or_wrists(coordinator, webxr):
    c, _, _, _, _ = coordinator
    xr_frame(coordinator, webxr, l3=1)
    task = c._tasks["holosoma"]
    initial = task.global_reference.window(np.zeros(3), [0])
    xr_frame(coordinator, webxr, head_yaw=0.8, translation=0.2)
    changed = task.global_reference.window(np.zeros(3), [0])
    np.testing.assert_allclose(changed.positions, initial.positions, atol=1e-6)
    np.testing.assert_allclose(changed.orientations, initial.orientations, atol=1e-6)


@pytest.mark.parametrize("missing", ["poses", "buttons"])
@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_tracking_expiry_holds_last_targets_until_explicit_l3_recovery(
    coordinator, webxr, missing, mocker
):
    c, _, _, native, _ = coordinator
    xr_frame(coordinator, webxr, l3=1)
    xr_frame(coordinator, webxr, reach=0.1)
    task = c._tasks["holosoma"]
    held = task.global_reference.window(np.zeros(3), [0])
    reset = mocker.spy(native, "reset")
    for _ in range(9):
        xr_frame(
            coordinator, webxr, reach=0.1, poses=missing != "poses", buttons=missing != "buttons"
        )
    status = c.task_invoke("holosoma", "status")
    assert status["tracking_paused"] and status["fault_reason"] is None
    assert "L3" in status["reason"]
    xr_frame(coordinator, webxr, reach=0.25, forward=0.4)
    still_held = task.global_reference.window(np.zeros(3), [0])
    np.testing.assert_array_equal(still_held.positions, held.positions)
    np.testing.assert_array_equal(still_held.orientations, held.orientations)
    assert c.task_invoke("holosoma", "status")["tracking_paused"]
    xr_frame(coordinator, webxr, l3=1, reach=0.25)
    assert not c.task_invoke("holosoma", "status")["tracking_paused"]
    reset.assert_not_called()


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_drive_release_and_expiry_stop_anchor_without_resetting_wrist_targets(coordinator, webxr):
    c, _, clock, _, q = coordinator
    c.twist_command.transport.publish(Twist(linear=[0.2, 0, 0]))
    clock.return_value += 0.02
    feedback(c, q, stamp=clock.return_value)
    c._tick_loop._tick()
    task = c._tasks["holosoma"]
    anchor = task.global_reference.position.copy()
    c.twist_command.transport.publish(Twist())
    clock.return_value += 0.02
    c._tick_loop._tick()
    np.testing.assert_array_equal(task.global_reference.position, anchor)
    c.twist_command.transport.publish(Twist(linear=[0.2, 0, 0]))
    clock.return_value += 0.16
    feedback(c, q, stamp=clock.return_value)
    c._tick_loop._tick()
    np.testing.assert_array_equal(task.global_reference.position, anchor)
    assert "expired" in c.task_invoke("holosoma", "status")["reason"]


def test_controller_stop_still_suppresses_motors_during_sparse_tracking(coordinator, webxr):
    c, sent, _, native, _ = coordinator
    xr_frame(coordinator, webxr, l3=1)
    count = len(sent)
    xr_frame(coordinator, webxr, face=True)
    assert len(sent) == count
    assert c.task_invoke("holosoma", "status")["control_state"] == "fault"


@pytest.mark.parametrize("tracker", ["local", "global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize("coordinator", [{"learned_reference": True}], indirect=True)
def test_webxr_drive_and_wrists_use_dense_reference_without_history_reset(
    coordinator, webxr, mocker, learned_planner
):
    c, sent, _, native, _ = coordinator
    reset = mocker.spy(native, "reset")
    assert c.task_invoke("holosoma", "list_modes") == ["hold", "walk", "three_point"]
    xr_frame(coordinator, webxr, l3=1)
    for _ in range(8):
        xr_frame(coordinator, webxr, reach=0.04, forward=0.4)
    state = c.task_invoke("holosoma", "status")
    assert state["reference_mode"] == "three_point"
    assert state["fault_reason"] is None
    assert state["reference_generation"]["frame"] >= 8
    assert sent[-1].kp == pytest.approx(native.native.joint_kp)
    assert learned_planner.generate.call_args.kwargs["mode"] == 1
    reset.assert_not_called()
    assert c.task_invoke("holosoma", "stop_motion") is None
    xr_frame(coordinator, webxr)
    assert learned_planner.generate.call_args.kwargs["mode"] == 0
    reset.assert_not_called()
    before = len(sent)
    c.set_estop(True)
    c._tick_loop._tick()
    assert len(sent) == before


@pytest.mark.parametrize("tracker", ["local", "global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize("coordinator", [{"learned_reference": True}], indirect=True)
def test_r3_from_three_point_walks_with_finite_held_wrists(
    coordinator: tuple[
        G1MotorCoordinator, list[MotorCommandArray], MagicMock, Tracker, NDArray[np.float64]
    ],
    webxr: HumanoidWebXRTeleopModule,
    mocker: MockerFixture,
) -> None:
    c, sent, _, tracker, _ = coordinator
    reference = mocker.spy(tracker, "set_reference")
    xr_frame(coordinator, webxr, l3=1)
    xr_frame(coordinator, webxr, reach=0.04)
    task = c._tasks["holosoma"]
    assert c.task_invoke("holosoma", "status")["reference_mode"] == "three_point"
    assert isinstance(task, G1HolosomaTask)
    assert task.learned is not None and task.learned.wrist_targets is not None
    positions, orientations = (value.copy() for value in task.learned.wrist_targets)
    before = len(sent)
    for tick in range(24):
        xr_frame(coordinator, webxr, r3=int(tick < 2), forward=0.4, reach=0.08)
        assert task.fault_reason is None
        assert task.mode == "walk"
        assert len(sent) == before + tick + 1
        assert np.isfinite(sent[-1].q).all()
        motion = reference.call_args.args[0]
        for offset in tracker.native.lookahead_offsets:
            assert np.isfinite(motion.joint_pos(offset)).all()
            assert np.isfinite(motion.joint_vel(offset)).all()
    assert task.learned.command[0] > 0
    np.testing.assert_array_equal(task.learned.wrist_targets[0], positions)
    np.testing.assert_array_equal(task.learned.wrist_targets[1], orientations)
    xr_frame(coordinator, webxr)
    np.testing.assert_array_equal(task.learned.command, np.zeros(3))
    xr_frame(coordinator, webxr, l3=1)
    assert c.task_invoke("holosoma", "status")["reference_mode"] == "three_point"
    assert task.fault_reason is None


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"learned_reference": True, "initial_yaw": np.pi / 2}], indirect=True
)
def test_global_plans_in_the_entry_frame_across_replans(coordinator, mocker, learned_planner):
    c, _, clock, native, q = coordinator
    reference = mocker.spy(native, "set_reference")
    reset = mocker.spy(native, "reset")

    # Keep feedback stationary to make accidental reseeding on each replan visible.
    for frame in range(32):
        clock.return_value += 0.02
        feedback(c, q, stamp=clock.return_value, yaw=np.pi / 2)
        if frame % 4 == 0:
            c.twist_command.transport.publish(Twist(linear=[0.2, 0, 0]))
        c._tick_loop._tick()

    status = c.task_invoke("holosoma", "status")
    assert status["fault_reason"] is None
    assert status["reference_generation"]["reference_frame"] == "episode"
    assert learned_planner.generate.call_count >= 2
    assert reference.call_args.kwargs["sparse"] is None
    motion = reference.call_args.args[0]
    # The first plan starts two frames in. Forward at +90 degrees is world +Y.
    for offset in (0, 2, 4, 6, 8):
        np.testing.assert_allclose(
            motion.anchor_pos_w(offset), [2, 3 + (31 - 2 + offset) * 0.2 / 50, 0.8], atol=1e-6
        )
    np.testing.assert_allclose(status["reference_anchor"], motion.anchor_pos_w(0))
    reset.assert_not_called()


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize("coordinator", [{"learned_reference": True}], indirect=True)
def test_walk_after_interrupted_reach_eases_only_the_arms(coordinator, mocker, learned_planner):
    c, sent, clock, native, q = coordinator
    task = c.get_task("holosoma")
    reaching = q.copy()
    reaching[15] += 0.8
    reaching[22] -= 0.9
    generate = learned_planner.generate.side_effect

    def walk(context, **kwargs):
        poses = generate(context, **kwargs)
        poses[:, 7 + 15 :] = q[15:]
        return poses

    learned_planner.generate.side_effect = walk
    previous = reaching.copy()
    previous[27] = task.upper[27] + 0.1
    previous[20] = task.upper[20]
    output = MotorTargets(previous, np.zeros(29), np.zeros(29), np.full(29, 10.0), np.full(29, 0.5))
    policy = mocker.patch.object(native, "step", return_value=output)
    assert c.task_invoke("holosoma", "move_to_world_targets", world_request(c))
    clock.return_value += 0.02
    feedback(c, reaching, stamp=clock.return_value)
    c._tick_loop._tick()
    held = sent[-1]
    assert held.tau[27] == pytest.approx(1.0)
    c.task_invoke("holosoma", "stop_motion")
    walking = q.copy()
    walking[0] += 0.15
    # Blending two identical wrist limits must preserve the endpoint exactly.
    walking[20] = task.upper[20]
    policy.return_value = MotorTargets(walking, np.zeros(29), np.zeros(29), output.kp, output.kd)

    references = []
    for frame in range(140):
        clock.return_value += 0.02
        feedback(c, reaching, stamp=clock.return_value)
        if frame % 3 == 0:
            c.twist_command.transport.publish(Twist(linear=[-0.2, 0, 0]))
        c._tick_loop._tick()
        assert task.fault_reason is None
        references.append(task.reference.joint_pos(0).copy())
        assert task.last_targets[20] == task.upper[20]
        if frame == 0:
            np.testing.assert_allclose(sent[-1].q[15:], held.q[15:])
            np.testing.assert_allclose(sent[-1].tau[15:], held.tau[15:])
            assert sent[-1].q[0] == pytest.approx(walking[0])
        if frame == 15:
            assert task.reference.anchor_pos_w(0)[0] < 2.0
            assert 0 < sent[-1].tau[27] < held.tau[27]
        if frame == 50:
            preview = task.reference.joint_pos(8).copy()

    arms = np.array(references)[:, 15:]
    np.testing.assert_allclose(arms[:25], np.tile(reaching[15:], (25, 1)), atol=1e-6)
    np.testing.assert_allclose(arms[58], preview[15:], atol=1e-6)
    assert np.max(np.abs(np.diff(arms, axis=0))) < 0.02
    np.testing.assert_allclose(arms[-1], q[15:], atol=1e-6)
    np.testing.assert_allclose(sent[-1].q, walking)
    np.testing.assert_allclose(sent[-1].tau, 0.0)
    assert c.task_invoke("holosoma", "status")["arm_return_remaining_s"] == 0.0


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize("coordinator", [{"learned_reference": True}], indirect=True)
def test_global_world_targets_replace_pending_walk_and_drive_resumes_from_feedback(
    coordinator, mocker
):
    c, _, clock, native, q = coordinator
    reference = mocker.spy(native, "set_reference")
    reset = mocker.spy(native, "reset")
    c.twist_command.transport.publish(Twist(linear=[0.2, 0, 0]))
    c._tick_loop._tick()

    # Only an accepted target may supersede the pending job.
    assert not c.task_invoke("holosoma", "move_to_world_targets", world_request(c, duration=0.01))
    assert c.task_invoke("holosoma", "status")["reference_generation"]["planning"]
    assert c.task_invoke("holosoma", "move_to_world_targets", world_request(c))
    clock.return_value += 0.02
    feedback(c, q, stamp=clock.return_value, position=(2.05, 3, 0.8))
    c._tick_loop._tick()
    assert reference.call_args.kwargs["sparse"] is not None
    assert c.task_invoke("holosoma", "status")["reference_generation"] is None

    c.twist_command.transport.publish(Twist(linear=[-0.2, 0, 0]))
    clock.return_value += 0.02
    feedback(c, q, stamp=clock.return_value, position=(2.05, 3, 0.8))
    c._tick_loop._tick()
    status = c.task_invoke("holosoma", "status")
    assert status["fault_reason"] is None
    assert status["world_trajectory"] is None
    assert status["reference_mode"] == "walk"
    assert reference.call_args.kwargs["sparse"] is None
    np.testing.assert_allclose(status["reference_anchor"], [2.05, 3, 0.8])
    reset.assert_not_called()


@pytest.mark.parametrize("tracker", ["local", "global_mocap", "global_superodom"], indirect=True)
@pytest.mark.parametrize("coordinator", [{"learned_reference": True}], indirect=True)
def test_drive_from_hold_needs_no_headset_and_expires_visibly(coordinator, learned_planner):
    c, sent, clock, native, q = coordinator
    c.twist_command.transport.publish(Twist(linear=[0.2, 0, 0]))
    c._tick_loop._tick()
    assert c.task_invoke("holosoma", "status")["reference_mode"] == "walk"
    assert learned_planner.generate.call_args.kwargs["mode"] == 1
    assert sent[-1].kp == pytest.approx(native.native.joint_kp)
    clock.return_value += 0.16
    feedback(c, q, stamp=clock.return_value)
    c._tick_loop._tick()
    status = c.task_invoke("holosoma", "status")
    assert learned_planner.generate.call_args.kwargs["mode"] == 0
    assert status["command_velocity"] == [0, 0, 0]
    assert "expired" in status["reason"]
    assert status["fault_reason"] is None


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_root_received_after_tick_snapshot_is_not_expired(coordinator, mocker):
    c, sent, clock, _, q = coordinator
    task = c.get_task("holosoma")
    read_sensors = c._tick_loop._read_all_sensors
    clock.return_value += 0.02
    feedback(c, q, stamp=1.02)

    def receive_before_compute():
        # A callback wins the task lock after TickLoop built CoordinatorState.
        clock.return_value += 0.002
        feedback(c, q, stamp=1.022)
        assert task.odom_at > c._tick_loop._last_tick_time
        return read_sensors()

    mocker.patch.object(c._tick_loop, "_read_all_sensors", side_effect=receive_before_compute)
    before = len(sent)
    c._tick_loop._tick()
    assert task.status()["fault_reason"] is None
    assert len(sent) == before + 1


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_root_expiring_while_tick_waits_is_rejected(coordinator, mocker):
    c, sent, clock, _, q = coordinator
    task = c.get_task("holosoma")
    read_sensors = c._tick_loop._read_all_sensors
    clock.return_value += 0.02
    feedback(c, q, stamp=1.02)

    def wait_before_compute():
        clock.return_value += task.config.root_timeout + 0.001
        feedback(c, q, stamp=1.5, root=False)
        return read_sensors()

    mocker.patch.object(c._tick_loop, "_read_all_sensors", side_effect=wait_before_compute)
    before = len(sent)
    c._tick_loop._tick()
    assert "root pose expired" in task.status()["fault_reason"]
    assert len(sent) == before


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize("action", ["operator_stop", "drive", "estop"])
def test_loaded_steps_preserve_history_and_yield_to_operator(
    coordinator: tuple[
        G1MotorCoordinator, list[MotorCommandArray], MagicMock, Tracker, NDArray[np.float64]
    ],
    mocker: MockerFixture,
    action: str,
) -> None:
    c, sent, clock, native, q = coordinator
    task = c._tasks["holosoma"]
    assert isinstance(task, G1HolosomaTask) and task.kinematics is not None
    position = (0.0, 0.1, 0.77)

    def advance(seconds: float) -> None:
        assert c._tick_loop is not None
        clock.return_value += seconds
        feedback(c, q, stamp=clock.return_value, yaw=np.pi, position=position)
        c._tick_loop._tick()

    advance(0.02)
    reset = mocker.spy(native, "reset")
    reference = mocker.spy(native, "set_reference")
    kwargs = world_request(c, distance=0.04, duration=1.0)
    assert c.task_invoke("holosoma", "move_to_world_targets", kwargs)
    advance(1.02)
    previous = reference.call_args.kwargs["sparse"]
    assert previous.mode == "three_point"
    actual = task.kinematics.world(q, np.asarray(position), task.current_quat)
    actual.positions[2:4] = [[0.004, 0.23, 0.035], [-0.03, -0.03, 0.035]]
    goal = KeypointPoses(actual.positions[[4, 5, 1]], actual.orientations[[4, 5, 1]])
    goal.positions[2, :2] = [-0.91, 2.095]
    walk = ToteWalk()
    update = ReferenceUpdate(goal, walk.duration, walk=walk)
    assert not task._apply_program_reference(update, actual, "wrong-frame")
    assert task._apply_program_reference(update, actual, "episode")
    advance(0.02)
    loaded = reference.call_args.kwargs["sparse"]
    assert loaded.mode == "five_point"
    np.testing.assert_allclose(loaded.positions[0, 2:4], actual.positions[2:4])
    np.testing.assert_allclose(
        loaded.positions[0, [4, 5, 1]], previous.positions[0, [4, 5, 1]], atol=2e-6
    )
    advance(1.72)
    assert reference.call_args.kwargs["sparse"].positions[0, 2, 2] > 0.1
    assert sent and not reset.called
    if action == "estop":
        c.set_estop(True)
    elif action == "drive":
        c.twist_command.transport.publish(Twist(linear=[0.1, 0, 0]))
    else:
        c.task_invoke("holosoma", "stop_motion")
    before = len(sent)
    advance(0.02)
    status = c.task_invoke("holosoma", "status")
    assert status["world_trajectory"] is None
    if action == "estop":
        assert status["fault_reason"]
        assert len(sent) == before
    else:
        assert status["reference_mode"] == ("walk" if action == "drive" else "hold")
        assert reference.call_args.kwargs["sparse"].mode == "three_point"
        assert not reset.called


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize("coordinator", [{"with_grippers": True}], indirect=True)
@pytest.mark.parametrize("takeover", ["expired", "gripper", "drive", "estop"])
def test_feedback_transfer_uses_current_tick_and_cancels_through_motor_owner(
    coordinator: tuple[
        G1Dex1MotorCoordinator, list[MotorCommandArray], MagicMock, Tracker, NDArray[np.float64]
    ],
    mocker: MockerFixture,
    takeover: str,
) -> None:
    c, sent, clock, native, q = coordinator
    task = c._tasks["holosoma"]
    assert isinstance(task, G1HolosomaTask) and task.kinematics is not None
    assert c._tick_loop is not None
    position = (2.01, 3.0, 0.8)
    pose = task.kinematics.world(q, np.asarray(position), task.current_quat)
    stage = PoseStage(
        "raise", KeypointPoses(pose.positions[[4, 5, 1]], pose.orientations[[4, 5, 1]]), 4, 1
    )
    candidate = ToteCandidate(walk=ToteWalk(), feedback=ToteFeedback())
    source = (2.55, 3.0, 0.72)
    program = ToteProgram(candidate, (stage,), object_position=source)
    with pytest.raises(ValueError, match="observation frame"):
        task._begin_program(program, "other", "candidate")
    reference = mocker.spy(native, "set_reference")
    execution = task._begin_program(program, "episode", "candidate")
    with pytest.raises(ValueError, match="already running"):
        task._begin_program(program, "episode", "other")
    clock.return_value += 0.02
    feedback(c, q, stamp=clock.return_value, position=position)
    execution.observation = ObjectObservation(
        clock.return_value, source, (0, 0), 8.3, 0, (1, 0, 0, 0)
    )
    c._tick_loop._tick()
    assert execution.running and execution.program.phase == "raise"
    assert execution.maximum_duration == 150
    np.testing.assert_allclose(reference.call_args.kwargs["sparse"].positions[0, 0], position)
    count = len(sent)
    if takeover == "gripper":
        c.right_gripper_command.transport.publish(Float32(0.5))
    elif takeover == "drive":
        c.twist_command.transport.publish(Twist(linear=[0.1, 0, 0]))
    elif takeover == "estop":
        c.set_estop(True)
    clock.return_value += 0.12 if takeover == "expired" else 0.02
    feedback(c, q, stamp=clock.return_value, position=position)
    c._tick_loop._tick()
    status = c.task_invoke("holosoma", "status")["tote_execution"]
    assert status["execution_id"] == execution.execution_id
    assert status["candidate_sha256"] == "candidate"
    assert status["state"] == "cancelled" and status["physical_success"] is None
    if takeover == "expired":
        assert "fresh object/contact" in status["reason"]
    assert len(sent) == count + int(takeover != "estop")


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"with_grippers": True, "interactive_kitchen": True}], indirect=True
)
def test_queued_tin_frames_keep_capture_order_and_age(coordinator, mocker):
    c, _, clock, _, _ = coordinator
    task = c.get_task("holosoma")
    wall = mocker.patch("time.time", return_value=100.0)
    tins = task.kitchen.tins

    def frame(stamp):
        return KitchenFrame(objects=tuple(tin_sample(tin, stamp) for tin in (RIGHT, LEFT)))

    task.on_object_contacts(frame(100.0), 10.0)
    first = tins.fresh(10.0).observation.time
    # The next 50 Hz capture spent 32 ms waiting for the coordinator lock.
    # Dispatch time is earlier than the paired readings inside the callback.
    wall.return_value = 100.052
    clock.return_value = 10.052
    task.on_object_contacts(frame(100.02), 10.02)
    second = tins.fresh(clock.return_value).observation.time

    assert second - first == pytest.approx(0.02)
    assert clock.return_value - second == pytest.approx(0.032)
    task.on_object_contacts(frame(100.01), 10.052)
    assert tins.fresh(clock.return_value).observation.time == second

    wall.return_value = 100.25
    clock.return_value = 10.25
    task.on_object_contacts(frame(100.04), 10.04)
    with pytest.raises(ValueError, match="stale"):
        tins.fresh(clock.return_value)


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"with_grippers": True, "interactive_kitchen": True}], indirect=True
)
@pytest.mark.parametrize("interrupt", ["estop", "gripper", "expired", "cancel", "drive"])
@pytest.mark.parametrize("tin", [False, True])
def test_operator_interaction_requires_measured_object_and_yields_to_takeover(
    coordinator: tuple[
        G1Dex1MotorCoordinator, list[MotorCommandArray], MagicMock, Tracker, NDArray[np.float64]
    ],
    mocker: MockerFixture,
    interrupt: str,
    tin: bool,
) -> None:
    c, sent, clock, native, q = coordinator
    wall = mocker.patch("time.time", return_value=100.0)
    task = c._tasks["holosoma"]
    assert isinstance(task, G1HolosomaTask) and task.kinematics is not None
    assert c._tick_loop is not None
    position = (0.0, 0.0, 0.77)
    clock.return_value += 0.02
    feedback(c, q, stamp=clock.return_value, position=position)
    c._tick_loop._tick()
    pick = Action(verb="pick", target="tote_sand")
    with pytest.raises(ValueError, match="Waiting"):
        c.start_action(pick, c.action_context().revision)
    assert task.execution is None
    if tin:
        spawn = (*EDGE.root[:2], 0.0, *Rotation.from_euler("z", EDGE.heading).as_quat())
        for frame in range(26):
            clock.return_value += 0.02
            wall.return_value = 100.0 + 0.02 * frame
            feedback(c, q, stamp=clock.return_value, position=position)
            objects = tuple(
                tin_sample(item, wall.return_value).model_copy(update={"main_pose": spawn})
                for item in (RIGHT, LEFT)
            )
            c.object_contacts.transport.publish(KitchenFrame(objects=objects))
            c._tick_loop._tick()
        pick = Action(verb="slide", target=RIGHT.name)
    else:
        c.object_contacts.transport.publish(KitchenFrame(objects=(tote_scene(),)))
    ctx = c.action_context()
    assert ctx.offers[0].reason is None
    with pytest.raises(ValueError, match="expired"):
        c.start_action(pick, "another")
    # Desktop's gateway supplies JSON-compatible dicts at the transport boundary.
    result = c.start_action(pick.model_dump(), ctx.revision)  # type: ignore[arg-type]
    assert result.state == "running"
    with pytest.raises(ValueError, match="expired"):
        c.start_action(pick, ctx.revision)
    clock.return_value += 0.02
    feedback(c, q, stamp=clock.return_value, position=position)
    c._tick_loop._tick()
    assert c.action_context().current.phase == "raise"
    if tin:
        assert c.task_invoke("holosoma", "list_tote_executions") == []
        assert c.task_invoke("holosoma", "status")["tote_execution"] is None
    with pytest.raises(ValueError, match="current"):
        c.cancel_action("another")
    count = len(sent)
    if interrupt == "estop":
        c.set_estop(True)
    elif interrupt == "gripper":
        c.left_gripper_command.transport.publish(Float32(0.5))
    elif interrupt == "drive":
        c.twist_command.transport.publish(Twist(linear=[0.1, 0, 0]))
    elif interrupt == "cancel":
        assert c.cancel_action(result.id).state == "cancelled"
    clock.return_value += 0.12 if interrupt == "expired" else 0.02
    feedback(c, q, stamp=clock.return_value, position=position)
    c._tick_loop._tick()
    assert c.action_context().current.state == "cancelled"
    assert len(sent) == count + int(interrupt != "estop")


@pytest.mark.parametrize("tracker", ["global_mocap", "global_superodom"], indirect=True)
def test_drive_after_world_motion_uses_new_heading_and_origin(coordinator):
    c, _, clock, _, q = coordinator
    assert c.task_invoke("holosoma", "move_to_world_targets", world_request(c))
    clock.return_value += 0.02
    feedback(c, q, stamp=2.0, position=(2.1, 3.0, 0.8), yaw=np.pi / 2)
    c._tick_loop._tick()
    task = c._tasks["holosoma"]
    assert isinstance(task, G1HolosomaTask) and task.global_reference is not None
    held = task.global_reference.window(np.zeros(3), [0])
    c.twist_command.transport.publish(Twist(linear=[0.1, 0, 0]))
    assert task.mode == "walk"
    np.testing.assert_allclose(task.global_reference.position, [2.1, 3.0, 0.8])
    ahead = task.global_reference.window(np.array([0.1, 0, 0]), [0, 50])
    indices = [4, 5, 1]
    np.testing.assert_allclose(ahead.positions[0, indices], held.positions[0, indices], atol=1e-8)
    np.testing.assert_allclose(
        ahead.orientations[0, indices], held.orientations[0, indices], atol=1e-8
    )
    np.testing.assert_allclose(
        ahead.positions[1, indices], held.positions[0, indices] + [0, 0.1, 0], atol=1e-8
    )


@pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True)
@pytest.mark.parametrize(
    "coordinator", [{"with_grippers": True, "interactive_kitchen": True}], indirect=True
)
@pytest.mark.parametrize("reason", ["release", "timeout", "hold", "estop", "interrupted"])
def test_walking_preview_never_outlives_the_drive_input(
    coordinator: tuple[
        G1Dex1MotorCoordinator, list[MotorCommandArray], MagicMock, Tracker, NDArray[np.float64]
    ],
    mocker: MockerFixture,
    reason: str,
) -> None:
    c, sent, clock, native, q = coordinator
    task = c._tasks["holosoma"]
    assert isinstance(task, G1HolosomaTask) and task.kitchen is not None
    assert c._tick_loop is not None
    reset = mocker.spy(native, "reset")
    reference = mocker.spy(native, "set_reference")
    assert task.kinematics is not None
    height = 0.035 - task.kinematics.local(q).positions[2, 2]

    def tick(dt: float = 0.02) -> None:
        clock.return_value += dt
        feedback(c, q, stamp=clock.return_value, position=(2, 3, height))
        assert c._tick_loop is not None
        c._tick_loop._tick()

    for _ in range(13):
        c.twist_command.transport.publish(Twist(linear=[0.3, 0, 0]))
        tick()
    step = reference.call_args.kwargs["sparse"]
    assert step.mode == "five_point"
    report = task.status()["world_reference"]
    assert report["body_names"][-2:] == ["right_ankle", "left_ankle"]
    np.testing.assert_array_equal(report["positions"][-2:], step.positions[0, 2:4])
    assert task.global_reference is not None
    anchor = task.global_reference.position.copy()
    if reason == "estop":
        count = len(sent)
        c.set_estop(True)
        tick()
        assert len(sent) == count and task.status()["control_state"] == "fault"
        assert task.status()["world_reference"]["reference_mode"] == "three_point"
        return
    if reason == "release":
        c.twist_command.transport.publish(Twist())
    elif reason == "hold":
        task.stop_motion()
    elif reason == "interrupted":
        task.kitchen.active.state = "interrupted"
    tick(0.16 if reason == "timeout" else 0.02)
    assert reference.call_args.kwargs["sparse"].mode == "three_point"
    assert task.status()["world_reference"]["body_names"] == ["left_wrist", "right_wrist", "torso"]
    if reason != "interrupted":
        np.testing.assert_array_equal(task.global_reference.position, anchor)
        assert task.status()["command_velocity"] == [0, 0, 0]
    reset.assert_not_called()


def test_context_before_policy_registration_is_empty_and_rejects_motion() -> None:
    coordinator = G1Dex1MotorCoordinator()
    try:
        context = coordinator.action_context()
        assert context.state == "waiting"
        assert context.offers == () and context.current is None
        with pytest.raises(ValueError, match="does not supply contextual actions"):
            coordinator.start_action(Action(verb="pick", target="tote_sand"), context.revision)
    finally:
        coordinator.stop()
