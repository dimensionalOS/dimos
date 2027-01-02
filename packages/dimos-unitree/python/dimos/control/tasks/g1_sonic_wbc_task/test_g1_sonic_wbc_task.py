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
from dimos.control.task import CoordinatorState, SensorStateSnapshot
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState


def _step(task, t_now, positions: float | list[float] = 0.0):
    pos = positions if isinstance(positions, list) else [positions] * 29
    task._connection.on_message(
        "joint_state",
        JointState(
            name=list(task.config.joint_names),
            position=pos,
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
    first = _step(task, 10.0, positions=0.2)
    halfway = _step(task, 11.5, positions=0.2)
    complete = _step(task, 13.0, positions=0.2)

    assert first == pytest.approx([0.2] * 29)
    assert halfway == pytest.approx((0.2 + 0.5 * (DEFAULT_ANGLES_DDS - 0.2)).tolist())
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
    first = _step(task, 4.0, positions=0.2)
    complete = _step(task, 7.0, positions=0.2)
    live = _step(task, 7.02)

    assert first == pytest.approx([0.2] * 29)
    assert complete == pytest.approx(DEFAULT_ANGLES_DDS.tolist())
    assert live == pytest.approx([0.1] * 29)
    task._policy.set_velocity.assert_called_with(0.0, 0.0, 0.0)


def test_disarm_holds_measured_pose_until_explicit_rearm(task):
    _arm(task)
    _step(task, 3.02)
    task._policy.step.reset_mock()

    assert task.disarm()
    assert _step(task, 4.0, positions=0.25) == pytest.approx([0.25] * 29)
    assert _step(task, 7.0, positions=0.25) == pytest.approx([0.25] * 29)
    assert task.status()["control_state"] == "unarmed"
    task._policy.step.assert_not_called()

    task.arm(ramp_seconds=0.0)
    _step(task, 8.0, positions=0.25)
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
    _step(task, 9.0, positions=0.2)
    assert task.activate()
    assert _step(task, 10.0, positions=0.2) == pytest.approx([0.2] * 29)
    assert _step(task, 13.0) == pytest.approx(DEFAULT_ANGLES_DDS.tolist())
    assert _step(task, 13.02) == pytest.approx([0.1] * 29)
    assert task.status()["dry_run"] is False


def test_installed_motion_clip_preserves_joint_order_and_root_orientation(task, sonic_model):
    _arm(task)
    assert task.list_motion_clips() == []
    clip = sonic_model.parent / "motions" / "reach"
    clip.mkdir(parents=True)
    # Each body has its own quaternion. Only the first is the root.
    joints = np.arange(58, dtype=np.float32).reshape(2, 29) / 100
    velocities = np.full_like(joints, -0.25)
    bodies = np.array([[1, 0, 0, 0, 0, 1, 0, 0], [0, 0, 0, 1, 0, 0, 1, 0]])
    for name, values in (("joint_pos", joints), ("joint_vel", velocities), ("body_quat", bodies)):
        np.savetxt(clip / f"{name}.csv", values, delimiter=",", header=name)

    assert task.list_motion_clips() == ["reach"]
    assert task.play_motion_clip("reach") == {"clip": "reach", "frames": 2, "seconds": 0.04}
    (motion,) = task._policy.play_clip.call_args.args
    np.testing.assert_array_equal(motion.joint_pos, joints)
    np.testing.assert_array_equal(motion.joint_vel, velocities)
    np.testing.assert_array_equal(motion.root_quat, bodies[:, :4])
    assert motion.timesteps == 2
    task.stop_motion()
    task._policy.stop_clip.assert_called_once()
    assert _step(task, 3.02) == pytest.approx([0.1] * 29)


def test_unknown_motion_does_not_start_a_clip(task):
    _arm(task)
    with pytest.raises(ValueError, match="unknown or uninstalled motion clip"):
        task.play_motion_clip("uninstalled")
    task._policy.play_clip.assert_not_called()


def test_stop_motion_clears_references_but_keeps_balancing(task):
    _arm(task)
    task.set_velocity_command(0.5, 0.0, 0.0, t_now=3.0)
    positions = [0.3, 0.2, 0.1, 0.3, -0.2, 0.1, 0.0, 0.0, 0.4]
    orientations = [1.0, 0.0, 0.0, 0.0] * 3
    task.set_vr_3point(positions, orientations, t_now=3.0)
    call = task._policy.set_vr_3point.call_args
    np.testing.assert_allclose(call.args[0], positions)
    np.testing.assert_allclose(call.args[1], orientations)
    assert call.kwargs["t_now"] == 3.0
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


@pytest.mark.parametrize("task", [{"walk_arm_guard": True}], indirect=True)
def test_walk_guard_handoff_uses_one_fraction_from_measured_pose(task) -> None:
    from dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task import WALK_ARM_GUARD_DDS_14

    task.start()
    task.arm(ramp_seconds=0.0)
    _step(task, 0.0)
    _step(task, 0.02, positions=0.2)
    delta = WALK_ARM_GUARD_DDS_14 - 0.2
    expected = 0.2 + delta * (0.02 / np.max(np.abs(delta)))
    np.testing.assert_allclose(task._policy.set_upper_body.call_args.args[0], expected)

    # A skill owns the arms until it releases the waist + arms reference.
    task._policy.has_upper_body_wire17 = True
    task._policy.set_upper_body.reset_mock()
    _step(task, 0.04, positions=0.5)
    task._policy.set_upper_body.assert_not_called()
    task._policy.has_upper_body_wire17 = False
    _step(task, 0.06, positions=0.4)
    delta = WALK_ARM_GUARD_DDS_14 - 0.4
    expected = 0.4 + delta * (0.02 / np.max(np.abs(delta)))
    np.testing.assert_allclose(task._policy.set_upper_body.call_args.args[0], expected)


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
        assert (
            out_over is not None and out_over.positions is not None and out_over.efforts is not None
        )
        assert out_over.positions[10] == pytest.approx(hi_ankle)
        expected_tau = min(float(motor_task._effort_upper[10]), SONIC_KP[10] * 0.5)
        assert out_over.efforts[10] == pytest.approx(expected_tau, rel=1e-4)
        assert out_over.efforts[0] == pytest.approx(0.0)
    finally:
        motor_task.stop()


def test_unarmed_hold_and_arming_ramp_clamp_measured_pose_to_joint_limits(task) -> None:
    task.start()
    measured = [0.0] * 29
    measured[4] = 0.90  # past +0.5236 ankle pitch limit
    measured[5] = -0.40  # past -0.2618 ankle roll limit

    hold = _step(task, 0.0, positions=measured)
    assert hold[4] == pytest.approx(0.5236)
    assert hold[5] == pytest.approx(-0.2618)

    task.arm(ramp_seconds=1.0)
    ramp_start = _step(task, 0.02, positions=measured)
    assert ramp_start[4] == pytest.approx(0.5236)
    assert ramp_start[5] == pytest.approx(-0.2618)
    assert task.fault_reason is None


def test_play_motion_clip_requires_armed_control(task, sonic_model) -> None:
    task.start()
    clip = sonic_model.parent / "motions" / "reach"
    clip.mkdir(parents=True)
    joints = np.zeros((2, 29), dtype=np.float32)
    bodies = np.array([[1, 0, 0, 0], [1, 0, 0, 0]], dtype=np.float32)
    for name, values in (("joint_pos", joints), ("joint_vel", joints), ("body_quat", bodies)):
        np.savetxt(clip / f"{name}.csv", values, delimiter=",", header=name)

    with pytest.raises(RuntimeError, match="armed"):
        task.play_motion_clip("reach")
    task._policy.play_clip.assert_not_called()

    _arm(task)
    task._policy.set_source_stream.assert_called_with(False)


def test_set_vr_3point_and_clip_reject_nonfinite_values(task, sonic_model) -> None:
    _arm(task)
    bad_pos = [float("nan"), 0.0, 0.0] * 3
    good_ori = [1.0, 0.0, 0.0, 0.0] * 3
    with pytest.raises(ValueError, match="finite"):
        task.set_vr_3point(bad_pos, good_ori)
    task._policy.set_vr_3point.assert_not_called()
    assert task.fault_reason is None

    clip = sonic_model.parent / "motions" / "bad"
    clip.mkdir(parents=True)
    joints = np.zeros((2, 29), dtype=np.float32)
    joints[0, 0] = float("nan")
    bodies = np.array([[1, 0, 0, 0], [1, 0, 0, 0]], dtype=np.float32)
    for name, values in (
        ("joint_pos", joints),
        ("joint_vel", np.zeros((2, 29))),
        ("body_quat", bodies),
    ):
        np.savetxt(clip / f"{name}.csv", values, delimiter=",", header=name)

    with pytest.raises(ValueError, match="non-finite"):
        task.play_motion_clip("bad")
    task._policy.play_clip.assert_not_called()
    assert task.fault_reason is None
