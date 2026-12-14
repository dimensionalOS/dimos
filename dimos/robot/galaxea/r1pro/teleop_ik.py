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

from collections.abc import Mapping, Sequence
import math
from typing import TYPE_CHECKING, Any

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
    from dimos.manipulation.planning.kinematics.pink_solver import _PinkRobotContext

_SIDES = ("left", "right")
# How far (rad) short of straight (J4 = 0) the headset IK keeps each elbow.
ELBOW_MARGIN = 0.05
# The arm driver's wrist rule (wrist_bounds in ~/dimos-control/src/motion.rs): while J6 is at
# or below 0, J7 must stay in a range that narrows as J6 goes down. The range's two edges
# as polynomials in J6 (constant term first), and J6's lowest angle (rad).
_WRIST_LOWER = (4.260748, 17.752459, 43.403286, 58.502658, 40.209266, 11.012791)
_WRIST_UPPER = (-2.2953, -3.9766, -3.333, 0.605, 2.5598, 1.0522)
_J6_MIN = -1.047198
# The driver moves a target's J7 this far (rad) inside that range.
WRIST_MARGIN = 0.05


def wrist_range(j6: float, right: bool) -> tuple[float, float]:
    """The J7 angles (rad) the arm driver lets a target keep at this J6 (rad).

    The driver moves a target's J7 into this range (hold_pose in its src/motion.rs):
    unbounded while J6 is above 0, else its vendor wrist table, WRIST_MARGIN inside.
    """
    if j6 > 0:
        return -math.inf, math.inf
    # The table: 129 points evenly over J6 from _J6_MIN to 0, straight lines between them.
    grid = min(max((j6 - _J6_MIN) * 128.0 / -_J6_MIN, 0.0), 128.0)
    i = min(math.floor(grid), 127)
    x = _J6_MIN + i * -_J6_MIN / 128.0
    x_next = x - _J6_MIN / 128.0

    def edge(coefficients: Sequence[float]) -> float:
        def poly(v: float) -> float:
            total = 0.0
            for k in reversed(coefficients):
                total = total * v + k
            return total

        first = poly(x)
        return first + (grid - i) * (poly(x_next) - first)

    lower = -0.8 * edge(_WRIST_LOWER) + 0.0006
    upper = -0.8 * edge(_WRIST_UPPER) - 0.0006
    if right:
        lower, upper = -upper, -lower
    return lower + WRIST_MARGIN, upper - WRIST_MARGIN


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


class _ArmRules(pink.limits.Limit):  # type: ignore[misc]  # Pink is untyped.
    """QP rows: each J4 stays ELBOW_MARGIN short of straight, each J7 in wrist_range.

    J7's range follows J6 along its slope at the J6 the solve starts from. A joint already
    outside its rule is only kept from going further; the envelope brings it in.
    """

    def __init__(self, model: pinocchio.Model) -> None:
        def joint(side: str, number: int) -> Any:
            return model.joints[model.getJointId(f"r1pro/{side}_arm_joint{number}")]

        self.arms = [(joint(s, 4), joint(s, 6), joint(s, 7), s == "right") for s in _SIDES]
        self.nv = model.nv

    def compute_qp_inequalities(
        self, configuration: pink.Configuration, dt: float
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        q, rows, bounds = configuration.q, [], []

        def add(entries: dict[int, float], room: float) -> None:  # sum(c * dq[i]) <= room
            row = np.zeros(self.nv)
            for index, c in entries.items():
                row[index] = c
            rows.append(row)
            bounds.append(max(room, 0.0))

        for j4, j6, j7, right in self.arms:
            q6, q7 = float(q[j6.idx_q]), float(q[j7.idx_q])
            add({j4.idx_v: 1.0}, -ELBOW_MARGIN - float(q[j4.idx_q]))
            lower, upper = wrist_range(q6, right)
            if math.isfinite(upper):
                # The range's edges are straight lines between table points 8 mrad apart.
                before = wrist_range(q6 - 1e-3, right)
                low_slope, up_slope = (lower - before[0]) / 1e-3, (upper - before[1]) / 1e-3
                add({j7.idx_v: 1.0, j6.idx_v: -up_slope}, upper - q7)
                add({j7.idx_v: -1.0, j6.idx_v: low_slope}, q7 - lower)
        return np.array(rows), np.array(bounds)


class R1ProHeadsetSolver(R1ProPinkPoseTargetSolver):
    """The headset arm IK: elbows short of straight, wrists inside the arm driver's wrist rule.

    A straight elbow can bend either way, so an IK at a straight elbow can flip it between
    solves and shake the arm; this one keeps each J4 command ELBOW_MARGIN short of straight.
    It also keeps each J7 in wrist_range at its J6, so the arm driver never moves its target.
    """

    def _solve_limits(self, configuration: pink.Configuration) -> list[pink.limits.Limit]:
        model = configuration.model
        return [model.configuration_limit, model.velocity_limit, _ArmRules(model)]

    def _apply_streaming_command_envelope(
        self, *, context: _PinkRobotContext, candidate: NDArray[np.float64], **kwargs: Any
    ) -> NDArray[np.float64]:
        # The command filter can leave a candidate a little outside the rules; the envelope
        # then moves a command that starts outside them (a straight arm) in at its speed limit.
        candidate = candidate.copy()
        names = context.mapping.dimos_joint_names
        arms = [
            ([names.index(f"r1pro/{side}_arm_joint{n}") for n in (4, 6, 7)], side == "right")
            for side in _SIDES
        ]
        for (j4, _, _), _ in arms:
            candidate[j4] = min(candidate[j4], -ELBOW_MARGIN)
        command = super()._apply_streaming_command_envelope(
            context=context, candidate=candidate, **kwargs
        )
        # J7's range is taken at the J6 the envelope lets through; the envelope handles each
        # joint on its own, so the second pass sends the same J6.
        for (_, j6, j7), right in arms:
            lower, upper = wrist_range(float(command[j6]), right)
            candidate[j7] = min(max(float(candidate[j7]), lower), upper)
        return super()._apply_streaming_command_envelope(
            context=context, candidate=candidate, **kwargs
        )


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
