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

import time

import numpy as np
import pytest

from dimos.control.sonic.sonic_pipeline import DEFAULT_ANGLES_DDS
from dimos.control.sonic.webxr._test_helpers import body_snapshot
from dimos.control.task import CoordinatorState, SensorStateSnapshot
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.teleop.webxr.controller_types import Buttons


def _step(task, t_now, positions=0.0):
    task._connection.on_message(
        "joint_state",
        JointState(
            name=list(task.config.joint_names),
            position=[positions] * 29,
            velocity=[0.0] * 29,
            effort=[0.0] * 29,
        ),
    )
    task._connection.on_message("imu", Imu(orientation=Quaternion(0, 0, 0, 1)))
    output = task.compute(
        CoordinatorState(
            joints=task._connection.read_joints(),
            t_now=t_now,
            dt=0.02,
            sensors=SensorStateSnapshot(task._connection.read_sensors()),
        )
    )
    return None if output is None else output.positions


def _arm(task):
    task.start()
    task.arm()
    _step(task, 0.0)
    return _step(task, 3.0)


def test_hold_and_measured_pose_ramp_precede_policy_output(task):
    task.start()
    hold = _step(task, 9.0, positions=0.25)
    assert hold == pytest.approx([0.25] * 29)

    task.arm()
    first = _step(task, 10.0, positions=0.4)
    halfway = _step(task, 11.5, positions=0.4)
    complete = _step(task, 13.0, positions=0.4)

    assert first == pytest.approx([0.4] * 29)
    assert halfway == pytest.approx((0.4 + 0.5 * (DEFAULT_ANGLES_DDS - 0.4)).tolist())
    assert complete == pytest.approx(DEFAULT_ANGLES_DDS.tolist())
    task._policy.step.assert_not_called()
    assert _step(task, 13.02) == pytest.approx([0.1] * 29)


def test_dry_run_republishes_hold_while_policy_runs(task):
    ramp = _arm(task)
    task.set_dry_run(True)

    first = _step(task, 3.02)
    second = _step(task, 3.04)

    assert first == second == ramp
    assert first != [0.1] * 29
    assert task._policy.step.call_count == 2


@pytest.mark.parametrize("operation", ["arm", "live", "reactivate"])
def test_unlocked_clocks_reject_activation_without_changing_control_state(
    task, clock_check, monkeypatch, operation
):
    task.start()
    task.set_dry_run(True)
    # Keep fake feedback IO but exercise the hardware clock prerequisite.
    monkeypatch.setattr(task.config, "simulation", False)
    clock_check.side_effect = RuntimeError("SONIC requires locked Jetson CPU/GPU clocks")

    with pytest.raises(RuntimeError, match="requires locked Jetson"):
        if operation == "arm":
            task.arm()
        elif operation == "live":
            task.set_dry_run(False)
        else:
            task.reset_runtime_state(reactivate=True)

    state = task.status()
    assert state["control_state"] == "unarmed"
    assert state["arm_pending"] is False
    assert state["dry_run"] is True
    assert state["fault_reason"] is None


def test_simulation_skips_jetson_clock_requirements(task, clock_check):
    clock_check.side_effect = RuntimeError("unlocked clocks")
    task.start()
    task.set_dry_run(True)

    task.set_dry_run(False)
    assert task.arm()
    assert task.reset_runtime_state(reactivate=True)
    assert task.status()["dry_run"] is False
    clock_check.assert_not_called()


def test_runtime_reset_clears_velocity_and_repeats_the_measured_pose_ramp(task):
    _arm(task)
    task.set_velocity_command(0.5, 0.0, 0.0, t_now=3.0)
    _step(task, 3.02)
    task._policy.set_velocity.assert_called_with(0.5, 0.0, 0.0)

    assert task.reset_runtime_state()
    first = _step(task, 4.0, positions=0.4)
    complete = _step(task, 7.0, positions=0.4)
    live = _step(task, 7.02)

    assert first == pytest.approx([0.4] * 29)
    assert complete == pytest.approx(DEFAULT_ANGLES_DDS.tolist())
    assert live == pytest.approx([0.1] * 29)
    task._policy.set_velocity.assert_called_with(0.0, 0.0, 0.0)


def test_disarm_holds_measured_pose_until_explicit_rearm(task):
    _arm(task)
    _step(task, 3.02)
    task._policy.step.reset_mock()

    assert task.disarm()
    assert _step(task, 4.0, positions=0.6) == pytest.approx([0.6] * 29)
    assert _step(task, 7.0, positions=0.6) == pytest.approx([0.6] * 29)
    assert task.status()["control_state"] == "unarmed"
    task._policy.step.assert_not_called()

    task.arm(ramp_seconds=0.0)
    _step(task, 8.0, positions=0.6)
    assert _step(task, 8.02) == pytest.approx([0.1] * 29)
    assert task.status()["control_state"] == "control"


def test_velocity_timeout_stops_motion_but_keeps_balancing(task):
    _arm(task)
    task.set_velocity_command(0.5, 0.0, 0.0, t_now=3.0)
    _step(task, 3.5)
    task._policy.set_velocity.assert_called_with(0.5, 0.0, 0.0)

    assert _step(task, 4.02) == pytest.approx([0.1] * 29)
    task._policy.set_velocity.assert_called_with(0.0, 0.0, 0.0)
    assert task.status()["armed"]


@pytest.mark.parametrize(
    "operator_stop, reason", [(False, "decoder failed"), (True, "operator stop")]
)
def test_fault_during_inference_discards_targets_and_stays_latched(task, operator_stop, reason):
    _arm(task)

    def inference(**kwargs):
        if operator_stop:
            task.set_estop(True)
            return np.ones(29, dtype=np.float32)
        raise RuntimeError("decoder failed")

    task._policy.step.side_effect = inference

    assert _step(task, 3.02) is None
    with pytest.raises(RuntimeError, match="restart"):
        task.start()
    assert _step(task, 3.04, positions=0.4) is None
    assert task.status()["fault_reason"] == reason
    task._policy.step.assert_called_once()
    assert task.reset_runtime_state(reactivate=True) is False
    with pytest.raises(RuntimeError, match="restart"):
        task.arm()
    with pytest.raises(RuntimeError, match="restart"):
        task.set_estop(False)


def test_arm_references_ramp_from_feedback_and_retarget_without_jumps(task):
    _arm(task)
    _step(task, 3.02, positions=0.4)
    targets = [0.9, -0.1] + [0.43] * 12
    task.set_upper_body(targets)
    _step(task, 3.04, positions=0.4)
    np.testing.assert_allclose(
        task._policy.set_upper_body.call_args.args[0],
        [0.42, 0.38] + [0.42] * 12,
    )

    task.set_upper_body(targets)
    _step(task, 3.06, positions=0.4)
    np.testing.assert_allclose(
        task._policy.set_upper_body.call_args.args[0],
        [0.44, 0.36] + [0.43] * 12,
    )

    task.clear_upper_body()
    _step(task, 3.08, positions=0.4)
    np.testing.assert_allclose(task._policy.set_upper_body.call_args.args[0][:2], [0.42, 0.34])


@pytest.mark.parametrize("command_while_disarmed", [False, True])
def test_rearm_does_not_replay_old_walking_commands(task, command_while_disarmed):
    _arm(task)
    task.set_velocity_command(0.5, 0.0, 0.0, t_now=3.0)
    _step(task, 3.02)
    task._policy.set_velocity.assert_called_with(0.5, 0.0, 0.0)
    assert task.disarm()
    if command_while_disarmed:
        task.set_velocity_command(0.8, 0.0, 0.0, t_now=3.03)

    assert task.arm(ramp_seconds=0.0)
    _step(task, 3.04)
    assert _step(task, 3.06) == pytest.approx([0.1] * 29)
    task._policy.set_velocity.assert_called_with(0.0, 0.0, 0.0)
    assert task.status()["armed"]

    task.set_velocity_command(-0.2, 0.0, 0.0, t_now=3.07)
    _step(task, 3.08)
    assert task._policy.set_velocity.call_args.args == pytest.approx((-0.2, 0.0, 0.0))


def test_feedback_timeout_disables_output_and_does_not_recover(task, mocker):
    _arm(task)
    mocker.patch(
        "dimos.control.connection_source.time.monotonic", return_value=time.monotonic() + 61.0
    )
    assert task.compute(CoordinatorState(joints=task._connection.read_joints())) is None
    assert task.status()["fault_reason"] == "SONIC feedback timeout"
    assert not task.can_command()
    assert _step(task, 4.0) is None


def test_task_never_claims_only_arms_and_preemption_latches_stop(task):
    _arm(task)
    assert task.claim().joints == frozenset(task.config.joint_names)
    task.on_preempted("other", frozenset({task.config.joint_names[20]}))
    assert not task.can_command()
    assert _step(task, 4.0) is None
    assert "preempted" in task.status()["fault_reason"]


def test_task_stop_prevents_default_hold_from_rearming_the_connection(task):
    _arm(task)
    task.stop()
    assert not task.is_active()
    assert not task.can_command()
    assert not task.reset_runtime_state(reactivate=True)


def test_named_arm_commands_condition_policy_without_overwriting_its_targets(task):
    _arm(task)
    task.on_twist_command(Twist(linear=Vector3(0.3, 0.1, 0)), 3.0)
    task.on_joint_command(JointState(name=[task.config.joint_names[15]], position=[0.7]), 3.0)
    assert _step(task, 3.02) == pytest.approx([0.1] * 29)
    task._policy.set_velocity.assert_called_once_with(pytest.approx(0.3), pytest.approx(0.1), 0.0)
    assert task._policy.set_upper_body.call_args.args[0][0] == pytest.approx(0.02)
    with pytest.raises(ValueError, match="only accepts arm"):
        task.on_joint_command(JointState(name=[task.config.joint_names[0]], position=[0.7]), 3.0)


def test_activate_requires_fresh_feedback_then_ramps_into_live_control(task):
    task.start()
    task.set_dry_run(True)
    with pytest.raises(RuntimeError, match="Waiting for joint"):
        task.activate()
    assert task.status()["dry_run"] is True
    _step(task, 9.0, positions=0.4)
    assert task.activate()
    assert _step(task, 10.0, positions=0.4) == pytest.approx([0.4] * 29)
    assert _step(task, 13.0) == pytest.approx(DEFAULT_ANGLES_DDS.tolist())
    assert _step(task, 13.02) == pytest.approx([0.1] * 29)
    assert task.status()["dry_run"] is False


def test_stop_motion_clears_references_but_keeps_balancing(task):
    _arm(task)
    task.set_velocity_command(0.5, 0.0, 0.0, t_now=3.0)
    task.stop_motion()
    assert _step(task, 3.02) == pytest.approx([0.1] * 29)
    task._policy.stop_clip.assert_called_once()
    task._policy.clear_vr_3point.assert_called_once()
    task._policy.set_velocity.assert_called_with(0.0, 0.0, 0.0)
    assert task.status()["armed"]


def test_status_reports_independent_joint_and_imu_receipt_age(task, mocker):
    clock = mocker.patch("dimos.control.connection_source.time.monotonic", return_value=10.0)
    task._connection.on_message(
        "joint_state", JointState(name=task.config.joint_names, position=[0.0] * 29)
    )
    clock.return_value = 10.03
    task._connection.on_message("imu", Imu(orientation=Quaternion(0, 0, 0, 1)))
    clock.return_value = 10.05
    status = task.status()
    assert status["feedback_age_ms"] == pytest.approx(50.0)
    assert status["imu_age_ms"] == pytest.approx(20.0)
    assert status["feedback_received"]


@pytest.mark.parametrize("task", [True], indirect=True)
def test_webxr_buttons_cannot_arm_and_stop_motion_returns_to_planner(task, mocker):
    c = task
    clock = mocker.patch(
        "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task.time.perf_counter",
        return_value=10.0,
    )
    held = Buttons()
    held.left_primary = held.right_primary = True
    task.start()
    c.on_teleop_buttons(Buttons(), 0.0)
    c.on_teleop_buttons(held, 0.0)
    assert not task.status()["arm_pending"]
    assert task.status()["control_state"] == "unarmed"
    task.arm(0)
    _step(task, 10)
    for i in range(10):
        clock.return_value = 11 + i * 0.02
        c.on_body_tracking(body_snapshot(capture_time_s=clock.return_value), 0.0)
    c.on_teleop_buttons(Buttons(), 0.0)
    c.on_teleop_buttons(held, 0.0)
    _step(task, 11.18)
    c._policy.begin_pose_transition.assert_called_once_with(1.0)
    assert task.status()["reference_source"] == "webxr"
    with pytest.raises(RuntimeError, match="WebXR pose mode"):
        task.set_upper_body([0.0] * 14)
    task.stop_motion()
    _step(task, 11.20)
    c._policy.return_to_planner.assert_called_once_with(1.0)
    assert task.status()["control_state"] == "control"
    assert task.status()["webxr"]["mode"] == "returning"
    task.disarm()
    assert task.status()["webxr"]["buffered_frames"] == 0
    assert task.status()["webxr"]["mode"] == "planner"


@pytest.mark.parametrize("task", [True], indirect=True)
def test_webxr_tick_uses_time_after_waiting_for_input_lock(task, mocker):
    c = task
    clock = mocker.patch(
        "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task.time.perf_counter",
        return_value=10.0,
    )
    task.start()
    task.arm(0)
    _step(task, 10.0)
    for i in range(10):
        clock.return_value = 11.0 + i * 0.02
        c.on_body_tracking(body_snapshot(capture_time_s=clock.return_value), 0.0)
    c.on_teleop_buttons(Buttons(), 0.0)
    held = Buttons()
    held.left_primary = held.right_primary = True
    c.on_teleop_buttons(held, 0.0)

    # A callback completes while the tick waits for the lock: the loop's old
    # timestamp would be 11.17, but the newest input was received at 11.18.
    clock.return_value = 11.17
    lock = mocker.patch.object(c, "_control_lock")
    lock.__enter__.side_effect = lambda: setattr(clock, "return_value", 11.19)
    _step(task, 11.17)

    assert c._webxr.mode == "entering"
    assert c._webxr.reason is None
    c._policy.return_to_planner.assert_not_called()

    # Correct clock ordering must not weaken the one-second freshness check.
    lock.__enter__.side_effect = lambda: setattr(clock, "return_value", 12.20)
    _step(task, 12.20)
    assert c._webxr.mode == "returning"
    assert c._webxr.reason == "WebXR body or controller input timed out"
    c._policy.return_to_planner.assert_called_once_with(1.0)


@pytest.mark.parametrize("task", [True], indirect=True)
def test_webxr_four_button_stop_latches_damping(task):
    _arm(task)
    buttons = Buttons()
    buttons.left_primary = buttons.right_primary = True
    buttons.left_secondary = buttons.right_secondary = True
    task.on_teleop_buttons(buttons, 0.0)
    assert task.status()["fault_reason"] == "operator stop"
    assert not task.can_command()
    assert _step(task, 3.02) is None


def test_policy_targets_respect_connection_joint_limits(task):
    _arm(task)
    targets = DEFAULT_ANGLES_DDS.copy()
    targets[4] = 0.90  # learned PD target beyond the ankle's physical travel
    targets[5] = -0.40
    task._policy.step.return_value = targets
    result = _step(task, 3.02)
    assert result[4] == pytest.approx(0.5236)
    assert result[5] == pytest.approx(-0.2618)
    assert result[:4] == pytest.approx(targets[:4])
    assert task.fault_reason is None


@pytest.mark.parametrize("task", [{"webxr_enabled": True}], indirect=True)
def test_controller_grips_do_not_select_an_arm_reference(task):
    _arm(task)
    buttons = Buttons()
    buttons.left_grip = buttons.right_grip = True
    task.on_teleop_buttons(buttons, 3.02)
    assert _step(task, 3.04) == pytest.approx([0.1] * 29)
    task.on_teleop_buttons(Buttons(), 3.08)
    _step(task, 3.10)
    task._policy.set_upper_body.assert_not_called()
    assert task.status()["webxr"]["mode"] == "planner"


@pytest.mark.parametrize("task", [{"webxr_enabled": True}], indirect=True)
def test_controller_three_point_uses_measured_fk_and_sonics_existing_api(task, mocker):
    clock = mocker.patch(
        "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task.time.perf_counter",
        return_value=10.0,
    )
    _arm(task)
    for name, xyz in (
        ("left", (-0.2, 1.2, -0.3)),
        ("right", (0.2, 1.2, -0.3)),
        ("head", (0, 1.6, 0)),
    ):
        task.on_three_point_pose(PoseStamped(ts=10.0, frame_id=name, position=Vector3(*xyz)), 10.0)
    task.on_teleop_buttons(Buttons(), 10.0)
    button = Buttons()
    button.left_thumbstick = True
    task.on_teleop_buttons(button, 10.0)
    _step(task, 10.0)
    assert task.status()["webxr"]["mode"] == "three_point"
    before = task._policy.set_vr_3point.call_args.args[0].copy()
    np.testing.assert_allclose(
        before, task._three_point_robot_reference()[:, :3].reshape(9), atol=1e-6
    )
    # Advance past the entry ramp so subsequent frames reflect pure hand displacement.
    for step in range(1, 35):
        t = 10.0 + step * 0.02
        clock.return_value = t
        for name, xyz in (
            ("left", (-0.2, 1.2, -0.3)),
            ("right", (0.2, 1.2, -0.3)),
            ("head", (0, 1.6, 0)),
        ):
            task.on_three_point_pose(PoseStamped(ts=t, frame_id=name, position=Vector3(*xyz)), t)
        task.on_teleop_buttons(Buttons(), t)
        _step(task, t)
    settled = task._policy.set_vr_3point.call_args.args[0].copy()

    t_partial = 10.70
    clock.return_value = t_partial
    task.on_three_point_pose(
        PoseStamped(ts=t_partial, frame_id="left", position=Vector3(-0.2, 1.3, -0.3)), t_partial
    )
    task.on_teleop_buttons(Buttons(), t_partial)
    _step(task, t_partial)
    # One point arriving early must not mix captures or end the mode.
    np.testing.assert_array_equal(task._policy.set_vr_3point.call_args.args[0], settled)
    assert task.status()["webxr"]["mode"] == "three_point"
    t_complete = 10.72
    clock.return_value = t_complete
    for name, xyz in (("right", (0.2, 1.2, -0.3)), ("head", (0, 1.6, 0))):
        task.on_three_point_pose(
            PoseStamped(ts=t_partial, frame_id=name, position=Vector3(*xyz)), t_complete
        )
    _step(task, t_complete)
    after = task._policy.set_vr_3point.call_args.args[0]
    from dimos.control.sonic.webxr.reference import SONIC_HAND_SCALE

    np.testing.assert_allclose(
        after - settled, [0, 0, 0.1 * SONIC_HAND_SCALE, 0, 0, 0, 0, 0, 0], atol=1e-5
    )
    assert task.fault_reason is None


@pytest.mark.parametrize("task", [{"webxr_enabled": True}], indirect=True)
def test_body_tracking_handover_clears_prior_arm_references(task, mocker):
    clock = mocker.patch(
        "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task.time.perf_counter",
        return_value=10.0,
    )
    _arm(task)
    task.set_upper_body([0.2] * 14)
    for i in range(10):
        clock.return_value = 11 + i * 0.02
        task.on_body_tracking(body_snapshot(capture_time_s=clock.return_value), clock.return_value)
    held = Buttons()
    held.left_grip = held.right_grip = True
    task.on_teleop_buttons(Buttons(), 11.18)
    held.left_primary = held.right_primary = True
    task.on_teleop_buttons(held, 11.18)
    _step(task, 11.18)
    assert task.status()["webxr"]["mode"] == "entering"
    np.testing.assert_array_equal(
        task._policy.set_upper_body.call_args.args[0], DEFAULT_ANGLES_DDS[15:]
    )

    task.stop_motion()
    task._policy.reference_transition_active = False
    _step(task, 11.20)
    assert task.status()["webxr"]["mode"] == "planner"
    held.left_primary = held.right_primary = False
    task._policy.set_upper_body.reset_mock()
    task.on_teleop_buttons(held, 11.22)
    task.on_teleop_buttons(Buttons(), 11.24)
    task.on_teleop_buttons(held, 11.26)
    assert _step(task, 11.28) == pytest.approx([0.1] * 29)
    task._policy.set_upper_body.assert_not_called()
    assert task.fault_reason is None


@pytest.mark.parametrize("task", [{"walk_arm_guard": True}], indirect=True)
def test_walk_arm_guard_ramps_arms_to_clearance_posture(task) -> None:
    from dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task import WALK_ARM_GUARD_DDS_14

    task.start()
    task.arm(ramp_seconds=0.0)
    _step(task, 0.0)  # completes ramp -> CONTROL
    for i in range(1, 60):
        _step(task, i * 0.02)
    np.testing.assert_allclose(
        task._policy.set_upper_body.call_args.args[0], WALK_ARM_GUARD_DDS_14, atol=1e-5
    )


def test_out_of_range_pd_target_preserves_torque_in_feedforward_effort(sonic_model) -> None:
    from dimos.control.connection_source import ConnectionSource
    from dimos.control.contract.limits import PD_INTERFACES
    from dimos.control.sonic.sonic_pipeline import SONIC_KP
    from dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task import (
        G1SonicWBCTask,
        G1SonicWBCTaskConfig,
    )
    from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
    from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import (
        G1WholeBodyConnectionConfig,
    )

    cfg = G1WholeBodyConnectionConfig()
    cfg.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    source = ConnectionSource(cfg, ["motor_command"], ["joint_state", "imu"], 60.0)
    motor_task = G1SonicWBCTask(
        "sonic",
        G1SonicWBCTaskConfig(
            encoder_onnx=sonic_model,
            decoder_onnx=sonic_model,
            planner_onnx=sonic_model,
            simulation=True,
            auto_dry_run=False,
        ),
        source,
    )
    try:
        motor_task.start()
        motor_task.arm(ramp_seconds=0.0)
        _step(motor_task, 0.0)

        def step_out(t_now: float):
            source.on_message(
                "joint_state",
                JointState(
                    name=list(motor_task.config.joint_names),
                    position=[0.0] * 29,
                    velocity=[0.0] * 29,
                    effort=[0.0] * 29,
                ),
            )
            source.on_message("imu", Imu(orientation=Quaternion(0, 0, 0, 1)))
            return motor_task.compute(
                CoordinatorState(
                    joints=source.read_joints(),
                    t_now=t_now,
                    dt=0.02,
                    sensors=SensorStateSnapshot(source.read_sensors()),
                )
            )

        # In-range target: no feedforward effort needed.
        motor_task._policy.step.return_value = DEFAULT_ANGLES_DDS.copy()
        out_in = step_out(0.02)
        assert out_in is not None and out_in.efforts is None

        # Ankle pitch PD overshoot (+0.5 rad past +0.5236 upper travel limit):
        # position stays at +0.5236 while excess torque kp*0.5 enters efforts.
        hi_ankle = float(motor_task._position_upper[10])
        overshoot = DEFAULT_ANGLES_DDS.copy()
        overshoot[10] = hi_ankle + 0.5
        motor_task._policy.step.return_value = overshoot
        out_over = step_out(0.04)
        assert out_over is not None and out_over.positions is not None and out_over.efforts is not None
        assert out_over.positions[10] == pytest.approx(hi_ankle)
        expected_tau = min(float(motor_task._effort_upper[10]), SONIC_KP[10] * 0.5)
        assert out_over.efforts[10] == pytest.approx(expected_tau, rel=1e-4)
        assert out_over.efforts[0] == pytest.approx(0.0)
    finally:
        motor_task.stop()
