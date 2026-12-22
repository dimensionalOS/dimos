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

"""Exercise the HGPT lifecycle through real coordinator routing and arbitration."""

from types import SimpleNamespace
from unittest.mock import PropertyMock

import numpy as np
import pytest

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.humanoid_gpt.constants import ACTION_SCALE, DEFAULT_QPOS, TRACK_KP, WALK_KP
from dimos.control.tick_loop import TickLoop
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.robot.unitree.g1._test_reference_helpers import learned_planner as learned_planner
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import Buttons, Hand
from dimos.teleop.webxr.humanoid import HumanoidWebXRTeleopModule
from dimos.teleop.webxr.three_point import THREE_POINT_TIMEOUT


@pytest.fixture
def coordinator(mocker, tmp_path, request, learned_planner):
    overrides = dict(getattr(request, "param", {}))
    clock = mocker.patch("time.perf_counter", return_value=10.0)
    mocker.patch("time.monotonic", side_effect=lambda: clock.return_value)
    mocker.patch.object(TickLoop, "start")
    mocker.patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
    tracker = mocker.Mock()
    tracker.get_inputs.return_value = [SimpleNamespace(name="obs", shape=[1, 16, 136])]
    tracker.run.return_value = [np.zeros((1, 29), dtype=np.float32)]
    walker = mocker.Mock()
    walker.run.return_value = [np.zeros((1, 12), dtype=np.float32)]
    mocker.patch("dimos.control.humanoid_gpt.policy.session", side_effect=[tracker, walker])
    c = G1MotorCoordinator(
        tick_rate=50,
        connections=[
            G1WholeBodyConnectionConfig(joint_commands={n: PD_INTERFACES for n in G1_JOINT_NAMES})
        ],
        tasks=[
            TaskConfig(
                name="humanoid_gpt",
                type="g1_humanoid_gpt",
                joint_names=G1_JOINT_NAMES,
                auto_start=True,
                params={
                    "model_directory": tmp_path,
                    "simulation": True,
                    "auto_arm": True,
                    "auto_dry_run": False,
                    "default_ramp_seconds": 0.0,
                    **overrides,
                },
            )
        ],
    )
    for port in [*c.inputs, *c.outputs]:
        c.set_transport(port, LocalTransport())
    sent = []
    unsubscribe = c.g1_motor_command.subscribe(sent.append)
    try:
        c.start()
        c.g1_joint_state.transport.publish(
            JointState(name=G1_JOINT_NAMES, position=DEFAULT_QPOS[7:].tolist(), velocity=[0.0] * 29)
        )
        c.g1_imu.transport.publish(Imu())
        c._tick_loop._tick()
        yield c, sent, clock, tracker, walker
    finally:
        unsubscribe()
        c.stop()


def poses(c, capture, delta=0.0):
    for name, position, port in (
        ("left", [-0.25, 1.2, -0.3 - delta], c.left_cartesian_command),
        ("right", [0.25, 1.2, -0.3], c.right_cartesian_command),
        ("head", [0, 1.6, 0], c.head_pose),
    ):
        port.transport.publish(PoseStamped(ts=capture, frame_id=name, position=position))
    c.teleop_buttons.transport.publish(Buttons())


def mode(c, value):
    return c.task_invoke("humanoid_gpt", "set_mode", kwargs={"mode": value})


@pytest.mark.parametrize("coordinator", [{"learned_reference": True}], indirect=True)
def test_learned_drive_from_hold_needs_no_headset_and_expires_visibly(coordinator, learned_planner):
    c, sent, clock, _, walker = coordinator
    c.twist_command.transport.publish(Twist(linear=[0.2, 0, 0]))
    c._tick_loop._tick()
    assert c.task_invoke("humanoid_gpt", "status")["reference_mode"] == "walk"
    assert learned_planner.generate.call_args.kwargs["mode"] == 1
    assert sent[-1].kp == pytest.approx(TRACK_KP)
    clock.return_value += THREE_POINT_TIMEOUT + 0.05
    c.g1_joint_state.transport.publish(
        JointState(name=G1_JOINT_NAMES, position=DEFAULT_QPOS[7:].tolist(), velocity=[0.0] * 29)
    )
    c.g1_imu.transport.publish(Imu())
    c._tick_loop._tick()
    status = c.task_invoke("humanoid_gpt", "status")
    assert learned_planner.generate.call_args.kwargs["mode"] == 0
    assert "expired" in status["reason"]
    assert status["fault_reason"] is None
    walker.run.assert_not_called()


def test_mode_switch_changes_position_and_gains_in_the_same_motor_message(coordinator):
    c, sent, _, _, _ = coordinator
    c._tick_loop._tick()
    assert sent[-1].kp == pytest.approx(TRACK_KP)
    assert mode(c, "walk")
    c._tick_loop._tick()
    assert sent[-1].kp == pytest.approx(WALK_KP)
    assert sent[-1].q == pytest.approx(DEFAULT_QPOS[7:])
    assert mode(c, "hold")
    c._tick_loop._tick()
    assert sent[-1].kp == pytest.approx(TRACK_KP)


def test_control_history_records_published_pd_and_the_computed_state_not_newer_feedback(
    coordinator,
):
    c, sent, clock, tracker, _ = coordinator
    original = DEFAULT_QPOS[7:].copy()
    newer = original + 0.01

    def infer(*args, **kwargs):
        c.g1_joint_state.transport.publish(
            JointState(name=G1_JOINT_NAMES, position=newer.tolist(), velocity=[0.2] * 29)
        )
        return [np.zeros((1, 29), dtype=np.float32)]

    tracker.run.side_effect = infer
    clock.return_value += 0.02
    c._tick_loop._tick()

    frame = c.control_history.recent(1, clock.return_value)[0]
    np.testing.assert_array_equal(frame.q, original)
    assert frame.target == tuple(sent[-1].q)
    assert frame.target_velocity == tuple(sent[-1].dq)
    assert frame.feedforward == tuple(sent[-1].tau)
    assert frame.kp == tuple(sent[-1].kp)
    assert frame.kd == tuple(sent[-1].kd)


def test_failed_motor_publication_never_becomes_handover_history(coordinator, mocker):
    c, sent, clock, _, _ = coordinator
    before = len(sent)
    mocker.patch.object(c.g1_motor_command, "publish", side_effect=RuntimeError("publish failed"))
    clock.return_value += 0.02

    c._tick_loop._tick()

    assert len(sent) == before
    assert c.control_history_status()["frames"] == 0
    assert c.control_history_status()["reason"] == "Motor publication failed"


def test_emergency_stop_invalidates_published_history(coordinator):
    c, _, _, _, _ = coordinator
    assert c.control_history_status()["frames"] == 1

    c.set_estop(True)

    assert c.control_history_status()["frames"] == 0
    assert c.control_history_status()["reason"] == "Emergency stop"


def test_candidate_preparation_uses_published_history_without_command_or_activation(coordinator):
    c, sent, clock, _, _ = coordinator
    for index in range(16):
        clock.return_value += 0.02
        c.g1_joint_state.transport.publish(
            JointState(
                name=G1_JOINT_NAMES,
                position=(DEFAULT_QPOS[7:] + (index + 1) * 0.001).tolist(),
                velocity=[0.0] * 29,
            )
        )
        c.g1_imu.transport.publish(Imu())
        c._tick_loop._tick()
    frames = c.control_history.recent(17, clock.return_value)
    c.set_activated(False)
    c.set_dry_run(True)
    task = c.get_task("humanoid_gpt")
    count = len(sent)

    assert (
        task.prepare_stationary_handover(
            c.control_history, DEFAULT_QPOS.tolist(), clock.return_value
        )
        == 16
    )

    assert len(sent) == count
    assert task.status()["control_state"] == "unarmed"
    assert task.status()["simulation"] is True
    assert task.status()["dry_run"] is True
    expected = np.stack([np.asarray(frame.q) - DEFAULT_QPOS[7:] for frame in frames[1:]])
    np.testing.assert_allclose(task.tracker.history[:, 6:35], expected, atol=1e-7)
    np.testing.assert_allclose(task.tracker.history[:, 64:93], 0, atol=1e-7)
    c.set_activated(True)
    assert task.prepared_handover_at is None
    assert task.tracker.history is None


def test_preparation_cannot_reset_an_active_or_estopped_policy(coordinator):
    c, _, clock, _, _ = coordinator
    task = c.get_task("humanoid_gpt")
    with pytest.raises(RuntimeError, match="unarmed dry-run"):
        task.prepare_stationary_handover(
            c.control_history, DEFAULT_QPOS.tolist(), clock.return_value
        )
    assert task.status()["control_state"] == "control"
    c.set_estop(True)
    with pytest.raises(RuntimeError, match="unarmed dry-run"):
        task.prepare_stationary_handover(
            c.control_history, DEFAULT_QPOS.tolist(), clock.return_value
        )
    assert task.status()["fault_reason"] == "Operator stop; restart stack"


def test_controller_loss_holds_reference_until_explicit_reentry(coordinator):
    c, _, clock, tracker, _ = coordinator
    poses(c, 1.0)
    assert mode(c, "three_point")
    clock.return_value = 10.02
    poses(c, 2.0, 0.08)
    c._tick_loop._tick()
    reference = tracker.run.call_args.args[1]["obs"][0, -1, 93:122].copy()
    assert np.linalg.norm(reference) > 0.01
    clock.return_value = 10.02 + THREE_POINT_TIMEOUT + 0.05
    c.g1_joint_state.transport.publish(
        JointState(name=G1_JOINT_NAMES, position=DEFAULT_QPOS[7:].tolist(), velocity=[0.0] * 29)
    )
    c.g1_imu.transport.publish(Imu())
    c._tick_loop._tick()
    assert c.task_invoke("humanoid_gpt", "status")["tracking_paused"]
    clock.return_value += 0.02
    poses(c, 3.0, 0.25)
    c._tick_loop._tick()
    np.testing.assert_array_equal(tracker.run.call_args.args[1]["obs"][0, -1, 93:122], reference)
    assert mode(c, "three_point")
    assert not c.task_invoke("humanoid_gpt", "status")["tracking_paused"]


def test_controller_chords_select_modes_and_reject_missing_legs(coordinator):
    c, _, _, _, _ = coordinator
    poses(c, 1.0)
    buttons = Buttons()
    buttons.left_thumbstick = True
    c.teleop_buttons.transport.publish(buttons)
    assert c.task_invoke("humanoid_gpt", "status")["reference_mode"] == "three_point"
    c.teleop_buttons.transport.publish(Buttons())
    buttons = Buttons()
    buttons.left_primary = True
    buttons.right_primary = True
    c.body_tracking.transport.publish(
        BodyTrackingSnapshot(
            type="body_tracking_snapshot", capture_time_s=1.0, frame_id="local-floor", joints=None
        )
    )
    c.teleop_buttons.transport.publish(buttons)
    status = c.task_invoke("humanoid_gpt", "status")
    assert status["reference_mode"] == "three_point"
    assert "hips" in status["reason"]


def test_estop_latches_and_suppresses_every_motor_command(coordinator):
    c, sent, _, _, _ = coordinator
    before = len(sent)
    buttons = Buttons()
    buttons.left_primary = buttons.right_primary = buttons.left_secondary = (
        buttons.right_secondary
    ) = True
    c.teleop_buttons.transport.publish(buttons)
    assert c._estopped and c._tasks_estopped
    c._tick_loop._tick()
    assert len(sent) == before
    assert not c.task_invoke("humanoid_gpt", "activate")
    with pytest.raises(RuntimeError, match="restart"):
        c.set_estop(False)


def test_feedback_expiry_during_inference_cannot_publish_or_resume(coordinator):
    c, sent, clock, tracker, _ = coordinator

    def slow_inference(*args):
        clock.return_value = 11.0
        return [np.zeros((1, 29), dtype=np.float32)]

    tracker.run.side_effect = slow_inference
    before = len(sent)
    c._tick_loop._tick()
    assert len(sent) == before
    assert "feedback expired" in c.task_invoke("humanoid_gpt", "status")["fault_reason"]
    c.g1_joint_state.transport.publish(
        JointState(name=G1_JOINT_NAMES, position=DEFAULT_QPOS[7:].tolist(), velocity=[0.0] * 29)
    )
    c.g1_imu.transport.publish(Imu())
    c._tick_loop._tick()
    assert len(sent) == before


def test_stale_imu_reports_port_age_without_running_inference(coordinator):
    c, sent, clock, tracker, _ = coordinator
    clock.return_value = 10.19
    c.g1_joint_state.transport.publish(
        JointState(name=G1_JOINT_NAMES, position=DEFAULT_QPOS[7:].tolist(), velocity=[0.0] * 29)
    )
    clock.return_value = 10.21
    before = len(sent)
    c._tick_loop._tick()
    status = c.task_invoke("humanoid_gpt", "status")
    assert status["fault_reason"] == "G1 feedback expired"
    assert status["fault_diagnostics"]["feedback_age_ms"] == pytest.approx(
        {"joint_state": 20.0, "imu": 210.0}
    )
    assert status["fault_diagnostics"]["tick_dt_ms"] == pytest.approx(210.0)
    assert status["fault_diagnostics"]["feedback_timeout_ms"] == 200.0
    assert status["fault_diagnostics"]["reference_mode"] == "hold"
    assert status["fault_diagnostics"]["joint_positions"]["g1/right_elbow"] == pytest.approx(1.28)
    tracker.run.assert_not_called()
    assert len(sent) == before


def test_switching_out_of_clip_releases_reference_ownership(coordinator, tmp_path):
    c, _, _, _, _ = coordinator
    directory = tmp_path / "storage/test"
    directory.mkdir(parents=True)
    np.savez(directory / "clip.npz", qpos=np.repeat(DEFAULT_QPOS[None], 10, axis=0))
    assert c.task_invoke("humanoid_gpt", "play_motion_clip", kwargs={"name": "clip"})
    poses(c, 1.0)
    assert mode(c, "three_point")
    status = c.task_invoke("humanoid_gpt", "status")
    assert status["reference_mode"] == "three_point"
    assert status["clip"] is None


def test_status_exposes_activation_state_to_generic_desktop_controls(coordinator):
    c, _, _, _, _ = coordinator
    assert c.task_invoke("humanoid_gpt", "status")["armed"]
    assert c.task_invoke("humanoid_gpt", "disarm")
    status = c.task_invoke("humanoid_gpt", "status")
    assert not status["armed"] and not status["arming"]
    assert c.task_invoke("humanoid_gpt", "activate")
    status = c.task_invoke("humanoid_gpt", "status")
    assert status["arming"] and not status["armed"]


def test_drive_input_selects_walking_and_release_and_expiry_stop_velocity(coordinator):
    c, sent, clock, _, walker = coordinator
    c.twist_command.transport.publish(Twist())
    assert c.task_invoke("humanoid_gpt", "status")["reference_mode"] == "hold"
    c.twist_command.transport.publish(Twist(linear=(0.3, 0.0, 0.0)))
    c._tick_loop._tick()
    assert c.task_invoke("humanoid_gpt", "status")["reference_mode"] == "walk"
    assert walker.run.call_args.args[1]["obs"][0, 65:68] == pytest.approx([0.3, 0, 0])
    assert sent[-1].kp == pytest.approx(WALK_KP)
    c.twist_command.transport.publish(Twist())
    c._tick_loop._tick()
    assert walker.run.call_args.args[1]["obs"][0, 65:68] == pytest.approx([0, 0, 0])
    c.twist_command.transport.publish(Twist(linear=(0.3, 0.0, 0.0)))
    clock.return_value += THREE_POINT_TIMEOUT + 0.05
    c.g1_joint_state.transport.publish(
        JointState(name=G1_JOINT_NAMES, position=DEFAULT_QPOS[7:].tolist(), velocity=[0.0] * 29)
    )
    c.g1_imu.transport.publish(Imu())
    c._tick_loop._tick()
    assert walker.run.call_args.args[1]["obs"][0, 65:68] == pytest.approx([0, 0, 0])
    assert c.task_invoke("humanoid_gpt", "status")["fault_reason"] is None


@pytest.mark.parametrize(
    "lifecycle,kwargs", [("disarm", {}), ("arm", {}), ("set_dry_run", {"enabled": True})]
)
def test_drive_cannot_activate_or_queue_motion_before_live_control(coordinator, lifecycle, kwargs):
    c, _, _, _, walker = coordinator
    c.task_invoke("humanoid_gpt", lifecycle, kwargs=kwargs)
    c.twist_command.transport.publish(Twist(linear=(0.3, 0.0, 0.0)))
    status = c.task_invoke("humanoid_gpt", "status")
    assert status["reference_mode"] == "hold"
    assert "Drive unavailable" in status["reason"]
    c.task_invoke("humanoid_gpt", "activate")
    c._tick_loop._tick()
    c._tick_loop._tick()
    walker.run.assert_not_called()


@pytest.fixture
def webxr(coordinator):
    c, *_ = coordinator
    module = HumanoidWebXRTeleopModule(policy="humanoid_gpt")
    for port in [*module.inputs, *module.outputs]:
        module.set_transport(port, LocalTransport())
    for source, target in (
        ("tele_cmd_vel", "twist_command"),
        ("teleop_buttons", "teleop_buttons"),
        ("left_controller_output", "left_cartesian_command"),
        ("right_controller_output", "right_cartesian_command"),
        ("head_pose", "head_pose"),
    ):
        module.set_transport(source, getattr(c, target).transport)
    try:
        yield module
    finally:
        module.stop()


def test_webxr_l3_arm_movement_and_sticks_reach_the_active_policy(coordinator, webxr):
    c, sent, _, tracker, walker = coordinator

    def frame(capture, forward=0.0, l3=0, reach=0.0):
        for side, position in (
            ("left", [-0.25, 1.2 + reach, -0.3]),
            ("right", [0.25, 1.2, -0.3]),
            ("head", [0.0, 1.6, 0.0]),
        ):
            webxr._on_pose(PoseStamped(ts=capture, frame_id=side, position=position))
        for side in ("left", "right"):
            webxr._on_joy(
                Joy(
                    frame_id=side,
                    axes=[0, -forward, 0, 0],
                    buttons=[0, 0, 0, l3 if side == "left" else 0, 0, 0],
                )
            )
        webxr._publish_button_state(webxr._controllers[Hand.LEFT], webxr._controllers[Hand.RIGHT])
        c._tick_loop._tick()

    frame(1.0, l3=1)
    assert c.task_invoke("humanoid_gpt", "status")["reference_mode"] == "three_point"
    reference = tracker.run.call_args.args[1]["obs"][0, -1, 93:122].copy()
    frame(2.0, reach=0.1)
    assert np.linalg.norm(tracker.run.call_args.args[1]["obs"][0, -1, 93:122] - reference) > 0.01
    frame(3.0, forward=0.6)
    assert c.task_invoke("humanoid_gpt", "status")["reference_mode"] == "walk"
    assert walker.run.call_args.args[1]["obs"][0, 65:68] == pytest.approx([0.3, 0, 0])
    assert sent[-1].kp == pytest.approx(WALK_KP)
    frame(4.0, l3=1)
    assert c.task_invoke("humanoid_gpt", "status")["reference_mode"] == "three_point"
    assert sent[-1].kp == pytest.approx(TRACK_KP)


def test_drive_from_extended_arm_preserves_target_then_returns_at_bounded_speed(coordinator):
    c, sent, clock, tracker, _ = coordinator
    extended = DEFAULT_QPOS[7:].copy()
    extended[25] = -0.5
    tracker.run.return_value = [((extended - DEFAULT_QPOS[7:]) / ACTION_SCALE)[None]]
    c.g1_joint_state.transport.publish(
        JointState(name=G1_JOINT_NAMES, position=extended.tolist(), velocity=[0.0] * 29)
    )
    c._tick_loop._tick()
    previous = np.array(sent[-1].q)

    c.twist_command.transport.publish(Twist(linear=(0.3, 0.0, 0.0)))
    c._tick_loop._tick()
    np.testing.assert_allclose(sent[-1].q[12:], previous[12:])
    np.testing.assert_allclose(sent[-1].kp[12:], TRACK_KP[12:])
    assert c.task_invoke("humanoid_gpt", "status")["transition"] is not None
    targets = [sent[-1].q]
    for _ in range(150):
        clock.return_value += 0.02
        c.g1_joint_state.transport.publish(
            JointState(name=G1_JOINT_NAMES, position=sent[-1].q, velocity=[0.0] * 29)
        )
        c.g1_imu.transport.publish(Imu())
        c._tick_loop._tick()
        targets.append(sent[-1].q)
    targets = np.asarray(targets)
    assert np.max(np.abs(np.diff(targets[:, 12:], axis=0))) <= 1.5 * 0.02 + 1e-6
    assert np.max(np.abs(np.diff(targets[:, 12:], n=2, axis=0))) <= 6.0 * 0.02**2 + 1e-6
    np.testing.assert_allclose(targets[:, :12], np.tile(DEFAULT_QPOS[7:19], (len(targets), 1)))
    np.testing.assert_allclose(targets[-1], DEFAULT_QPOS[7:])
    assert sent[-1].kp == pytest.approx(WALK_KP)
    assert c.task_invoke("humanoid_gpt", "status")["transition"] is None


@pytest.mark.parametrize("coordinator", [{"learned_reference": True}], indirect=True)
def test_learned_drive_keeps_three_point_tracker_gains_and_holds_wrists_on_expiry(
    coordinator, learned_planner
):
    c, sent, clock, tracker, walker = coordinator
    poses(c, 1.0)
    assert mode(c, "three_point")
    for frame in range(1, 8):
        clock.return_value = 10 + frame * 0.02
        poses(c, 1 + frame * 0.02, 0.04)
        c.g1_joint_state.transport.publish(
            JointState(name=G1_JOINT_NAMES, position=DEFAULT_QPOS[7:].tolist(), velocity=[0.0] * 29)
        )
        c.g1_imu.transport.publish(Imu())
        c.twist_command.transport.publish(Twist(linear=(0.2, 0, 0)))
        c._tick_loop._tick()
    status = c.task_invoke("humanoid_gpt", "status")
    assert status["reference_mode"] == "three_point"
    assert status["fault_reason"] is None
    assert status["capabilities"]["walk_while_tracking"]
    walker.run.assert_not_called()
    assert sent[-1].kp == pytest.approx(TRACK_KP)
    assert learned_planner.generate.call_args.kwargs["mode"] == 1
    task = c._tasks["humanoid_gpt"]
    held = task.learned.wrist_targets[0].copy()
    clock.return_value += THREE_POINT_TIMEOUT + 0.05
    c.g1_joint_state.transport.publish(
        JointState(name=G1_JOINT_NAMES, position=DEFAULT_QPOS[7:].tolist(), velocity=[0.0] * 29)
    )
    c.g1_imu.transport.publish(Imu())
    c._tick_loop._tick()
    assert c.task_invoke("humanoid_gpt", "status")["tracking_paused"]
    assert learned_planner.generate.call_args.kwargs["mode"] == 0
    np.testing.assert_array_equal(task.learned.wrist_targets[0], held)
    before = len(sent)
    c.set_estop(True)
    c._tick_loop._tick()
    assert len(sent) == before
