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


"""Contract between the five-point controller, G1 coordinator and the two Dex1 drivers."""

from contextlib import ExitStack
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("mujoco")
pytest.importorskip("pxr")
pytest.importorskip("pinocchio")

from dimos.control.tasks.g1_anchor_task.native import AnchorPolicy, MotionBricks, SparseMotion
from dimos.control.tasks.g1_anchor_task.packing import AnchorPackingTask, create_task, wrist_window
from dimos.control.tasks.g1_anchor_task.profile import anchor_packing_task
from dimos.evals.agents.lib.g1_coordinator import SteppedG1
from dimos.evals.environments.lib.g1_plant import surveyed_assembly
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.packing import PackingFeedback
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.robot.unitree.g1.test_packing import POLICY, SITE
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator


def test_window_retains_planner_feet_and_pelvis_when_tracking_both_hands() -> None:
    planned = SparseMotion(
        np.arange(75, dtype=float).reshape(5, 5, 3) * 0.02,
        np.tile([1.0, 0.0, 0.0, 0.0], (5, 5, 1)),
    )
    before = planned.positions.copy()
    turn = Rotation.from_euler("z", 90, degrees=True)
    offsets = np.array([[0.4, 0.15, 0.24], [0.4, -0.15, 0.24]])
    wrists = Rotation.from_euler("x", [[0.2], [-0.2]])
    ref = wrist_window(planned, offsets, wrists.as_quat(scalar_first=True), turn)
    np.testing.assert_array_equal(planned.positions, before)
    np.testing.assert_array_equal(ref.positions[:, [0, 3, 4]], before[:, [0, 3, 4]])
    np.testing.assert_array_equal(
        ref.orientations[:, [0, 3, 4]], planned.orientations[:, [0, 3, 4]]
    )
    np.testing.assert_allclose(
        ref.positions[:, 1:3],
        before[:, :1] + [[-0.15, 0.4, 0.24], [0.15, 0.4, 0.24]],
        atol=1e-14,
    )
    expected = (turn * wrists).as_quat(scalar_first=True)
    np.testing.assert_allclose(ref.orientations[:, 1:3], np.tile(expected, (5, 1, 1)))


def test_packing_task_requires_simulation_and_the_29_ordered_joints() -> None:
    cfg = anchor_packing_task(Path("unused"))
    cfg.params["simulation"] = False
    with pytest.raises(ValueError, match="simulation-only"):
        create_task(cfg, {})
    cfg.params["simulation"] = True
    cfg.joint_names.reverse()
    with pytest.raises(ValueError, match="hardware joint order"):
        create_task(cfg, {})


def test_anchor_pair_respects_activation_drive_release_grippers_and_shared_stop() -> None:
    cfg = anchor_packing_task(Path("unused"))
    params = dict(
        surveyed_assembly()[1].kwargs, feedback_clock=None, feedback_decimation=1, tasks=[cfg]
    )
    controller = G1Dex1MotorCoordinator(**params)
    policy = MagicMock(spec=AnchorPolicy)
    planner = MagicMock(spec=MotionBricks)
    planner.step.return_value = SparseMotion(
        np.zeros((5, 5, 3)), np.tile([1.0, 0, 0, 0], (5, 5, 1))
    )
    policy.kp = [40.0] * 29
    policy.kd = [2.0] * 29
    policy.step.return_value = [0.05] * 29

    with ExitStack() as stack:
        stack.enter_context(
            patch("dimos.control.tasks.g1_anchor_task.packing.AnchorPolicy", return_value=policy)
        )
        stack.enter_context(
            patch("dimos.control.tasks.g1_anchor_task.packing.MotionBricks", return_value=planner)
        )
        io = SteppedG1(stack, None, controller)

        def fingers(side: str) -> JointState:
            return JointState(
                ts=io.stamp,
                name=[f"{side}_dex1/finger_{i}" for i in (1, 2)],
                position=[0.0, 0.0],
                velocity=[0.0, 0.0],
            )

        def feedback() -> None:
            io.stamp += 0.02
            io.publish_sensors(
                JointState(
                    name=G1_JOINT_NAMES, position=[0.0] * 29, velocity=[0.0] * 29, ts=io.stamp
                ),
                Imu(orientation=Quaternion(0, 0, 0, 1), ts=io.stamp, frame_id="main/base_link"),
                None,
            )
            io.recorded_hands(fingers("left"), fingers("right"))

        feedback()
        assert io.tick() is None
        assert controller.task_invoke("anchor", "arm", {})
        feedback()
        assert io.tick() is None
        assert controller.task_invoke("anchor", "activate", {})
        feedback()
        controller.left_gripper_command.transport.publish(Float32(data=0.25))
        controller.right_gripper_command.transport.publish(Float32(data=0.75))
        controller.twist_command.transport.publish(Twist(linear=[0.3, 0, 0]))
        cmd = io.tick()
        assert cmd and cmd.q == pytest.approx(policy.step.return_value)
        planner.step.assert_called_once_with((0.3, 0.0, 0.0))
        dex = Dex1Calibration()
        assert io.write_hands() == pytest.approx(
            {
                f"{side}_dex1/finger_1/position": dex.finger_position(dex.opening_position(v))
                for side, v in (("left", 0.25), ("right", 0.75))
            }
        )
        controller.twist_command.transport.publish(Twist())
        feedback()
        assert io.tick() is not None
        planner.step.assert_called_with((0.0, 0.0, 0.0))
        task = controller.get_task("anchor")
        assert isinstance(task, AnchorPackingTask)
        candidate = POLICY.model_copy(
            update={"support": "gravity", "variant": "anchor_1_release_v0"}
        )
        task.bind_packing(PackingActions(candidate, "1" * 64, PackingFeedback(SITE)))
        with (
            patch.object(task, "_advance_program"),
            patch.object(task, "execution", MagicMock(running=True)),
        ):
            feedback()
            projected = io.tick()
            assert projected and np.linalg.norm(projected.tau) > 0.0
            # At q=dq=0 the projected equilibrium and support must deliver
            # exactly the native spring torque, with the original gains.
            np.testing.assert_allclose(
                np.array(projected.q) * policy.kp + projected.tau,
                np.array(policy.step.return_value) * policy.kp,
                atol=1e-5,
            )
        controller.set_estop(True)
        feedback()
        assert io.tick() is None
        assert io.write_hands(required=False) == {}
