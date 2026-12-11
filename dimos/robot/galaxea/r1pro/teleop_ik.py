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

"""R1Pro headset arm IK: its posture preference, and the IK task that drives the arm spring."""

from __future__ import annotations

from collections.abc import Mapping
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import NDArray
import pink

from dimos.control.tasks.pose_target_ik import PinkPoseTargetSolver
from dimos.control.tasks.teleop_ik_task.teleop_ik_task import (
    TeleopIKTask,
    create_task as create_teleop_ik_task,
)
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.galaxea.r1pro.config import R1PRO_HOME_POSE
from dimos.robot.manipulators.feetech.connection import GUARDED_JOINT_FRAME_ID

if TYPE_CHECKING:
    import pinocchio

    from dimos.control.coordinator import TaskConfig
    from dimos.control.task import CoordinatorState
    from dimos.control.tasks.joint_impedance_task.joint_impedance_task import JointImpedanceTask
    from dimos.control.tasks.teleop_ik_task.teleop_ik_task import _SessionState


class _HandNullspacePosture(pink.tasks.PostureTask):  # type: ignore[misc]  # Pink is untyped.
    """Apply posture preference only in directions that preserve the hand tasks.

    Include locked coordinates in the projector so a torso/base degree of freedom
    cannot be used to compensate for posture motion in an arm-only solve.
    """

    def __init__(
        self,
        cost: NDArray[np.float64],
        frames: tuple[pink.tasks.FrameTask, ...],
        locked: NDArray[np.float64],
    ) -> None:
        super().__init__(cost=cost, gain=0.1)
        self.frames = frames
        self.locked = locked

    def compute_qp_objective(
        self, configuration: pink.Configuration
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        hessian, gradient = super().compute_qp_objective(configuration)
        jacobian = np.vstack(
            [*(frame.compute_jacobian(configuration) for frame in self.frames), self.locked]
        )
        nullspace = np.eye(configuration.model.nv) - np.linalg.pinv(jacobian, rcond=1e-6) @ jacobian
        return nullspace.T @ hessian @ nullspace, nullspace.T @ gradient


class R1ProPinkPoseTargetSolver(PinkPoseTargetSolver):
    """Track the hands with a soft preference for the normal shoulder/elbow posture."""

    _posture_reference: dict[str, float] | None = None

    def set_posture_reference(self, positions: Mapping[str, float] | None) -> None:
        """Make the solver prefer these arm angles instead of the home posture.

        Args:
            positions: Angle of every arm joint in rad, keyed by the model's joint
                names (``r1pro/left_arm_joint1`` ...). None goes back to home.
        """
        self._posture_reference = None if positions is None else dict(positions)
        for context in self._control_contexts.values():
            if context.tasks is not None:
                task = context.tasks["posture/preferred"]
                task.set_target(self._preferred_posture(context.robot.model, task.target_q))

    def _preferred_posture(
        self, model: pinocchio.Model, q: NDArray[np.float64]
    ) -> NDArray[np.float64]:
        target = q.copy()
        for joint_id, model_name in enumerate(model.names):
            name = model_name.split("/")[-1]
            if "_arm_joint" not in name or name not in R1PRO_HOME_POSE:
                continue
            reference = self._posture_reference
            value = R1PRO_HOME_POSE[name] if reference is None else reference[model_name]
            target[model.joints[joint_id].idx_q] = value
        return target

    def _create_tasks(
        self,
        configuration: pink.Configuration,
        target_frames: tuple[str, ...],
    ) -> dict[str, pink.Task]:
        tasks = super()._create_tasks(configuration, target_frames)
        if self.config.posture_cost <= 0:
            raise ValueError("R1Pro teleop requires a positive posture cost")
        # Unlike posture/current, this reference never follows the solution. A
        # fixed reference prevents redundant shoulder/elbow angles from drifting
        # on repeated reaches. Wrists remain free to match the operator's rotation.
        target = self._preferred_posture(configuration.model, configuration.q)
        costs = np.zeros(configuration.model.nv, dtype=np.float64)
        # A projected preference can stabilize the redundant posture without
        # sacrificing hand tracking to a competing joint-space objective.
        weights = {1: 0.02, 2: 0.02, 3: 1.0, 4: 2.0}
        for joint_id, model_name in enumerate(configuration.model.names):
            name = model_name.split("/")[-1]
            if "_arm_joint" not in name or name not in R1PRO_HOME_POSE:
                continue
            weight = weights.get(int(name.rsplit("joint", 1)[1]), 0.0)
            costs[configuration.model.joints[joint_id].idx_v] = self.config.posture_cost * weight
        controlled = {
            configuration.model.joints[joint_id].idx_v
            for joint_id, name in enumerate(configuration.model.names)
            if name in self._control_config.joint_names
        }
        locked = np.eye(configuration.model.nv)[
            [i for i in range(configuration.model.nv) if i not in controlled]
        ]
        preferred = _HandNullspacePosture(
            costs,
            tuple(task for task in tasks.values() if isinstance(task, pink.tasks.FrameTask)),
            locked,
        )
        preferred.set_target(target)
        tasks["posture/preferred"] = preferred
        return tasks


class R1ProSpringTeleopIKTask(TeleopIKTask):
    """Headset arm IK that sets the arm spring's targets instead of moving the arms.

    Each tick the joint angles it solves go to ``spring``; it sends the arms nothing
    itself. When the headset session ends (a grip released, poses stopped, e-stop,
    stop or preemption) the spring lets go of the arms at once, as when JoyLo
    pauses, and the robot holds them where they are.
    """

    # The arm spring task. The coordinator sets it once both tasks exist.
    spring: JointImpedanceTask

    def compute(self, state: CoordinatorState) -> None:
        output = super().compute(state)
        if output is not None:
            self.spring.on_joint_command(
                JointState(name=output.joint_names, position=output.positions), state.t_now
            )
        return None

    def _end_session_locked(self, state: _SessionState) -> None:
        super()._end_session_locked(state)
        names = list(self._joint_names)
        # The spring lets go of these joints at once; it reads no time from a release.
        self.spring.on_joint_command(
            JointState(name=names, velocity=[0.0] * len(names), frame_id=GUARDED_JOINT_FRAME_ID),
            0.0,
        )


def create_spring_task(cfg: TaskConfig) -> TeleopIKTask:
    """Build an ``R1ProSpringTeleopIKTask`` from the settings of a ``teleop_ik`` task."""
    return create_teleop_ik_task(cfg, R1ProSpringTeleopIKTask)
