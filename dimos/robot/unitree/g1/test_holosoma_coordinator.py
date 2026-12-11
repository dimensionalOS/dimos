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

"""Dense tracker routing, lifecycle, root coordinates and fail-closed output."""

import importlib.util
from unittest.mock import PropertyMock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
pytest.importorskip("onnx")

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.holosoma.policy import JOINT_NAMES
from dimos.control.holosoma.test_policy import tracker as tracker
from dimos.control.tick_loop import TickLoop
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator
from dimos.teleop.webxr.controller_types import Buttons


def feedback(c, q, *, stamp=1.0, root=True, yaw=0.0):
    c.g1_joint_state.transport.publish(
        JointState(name=G1_JOINT_NAMES, position=q.tolist(), velocity=[0.0] * 29)
    )
    c.g1_imu.transport.publish(Imu())
    if root:
        c.g1_odom.transport.publish(
            Odometry(
                ts=stamp,
                frame_id="episode",
                child_frame_id="pelvis",
                pose=Pose(
                    position=[2, 3, 0.8], orientation=Rotation.from_euler("z", yaw).as_quat()
                ),
                twist=Twist(linear=[1, 0, 0]),
            )
        )


@pytest.fixture
def coordinator(tracker, mocker, tmp_path):
    clock = mocker.patch("time.perf_counter", return_value=10.0)
    mocker.patch("time.monotonic", side_effect=lambda: clock.return_value)
    mocker.patch.object(TickLoop, "start")
    mocker.patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
    module = "dimos.control.tasks.g1_holosoma_task.g1_holosoma_task"
    mocker.patch(f"{module}.setup_models")
    mocker.patch(f"{module}.Tracker", return_value=tracker)
    c = G1MotorCoordinator(
        tick_rate=50,
        connections=[
            G1WholeBodyConnectionConfig(joint_commands={n: PD_INTERFACES for n in G1_JOINT_NAMES})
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
        feedback(c, q)
        c._tick_loop._tick()
        yield c, sent, clock, tracker, q
    finally:
        unsubscribe()
        c.stop()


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


def test_list_motion_has_no_control_side_effect_and_drive_rejection_is_visible(coordinator):
    c, _, _, _, _ = coordinator
    before = c.task_invoke("holosoma", "status")
    assert c.task_invoke("holosoma", "list_motion_clips") == []
    assert c.task_invoke("holosoma", "status") == before
    c.twist_command.transport.publish(Twist(linear=[0.3, 0, 0]))
    status = c.task_invoke("holosoma", "status")
    assert status["reference_mode"] == "hold"
    assert "not available" in status["reason"]
    assert not status["capabilities"]["walk_while_tracking"]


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
