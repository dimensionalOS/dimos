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

"""The arms in the robot API: each arm's frames, the grasp geometry, and their motions on
ManipulationModule (``RobotArms``), priced in control steps.

The motions go through the manipulation SDK's ``Arm`` (one per arm, on ManipulationModule's
RPCs): its state and joint presets, and the guarded moves the SDK leaves on ``Arm.rpc`` (dry
runs, ``execute_move``, contact and push, settling grippers, ``hold``). What is the robot
API's own stays here: the episode's step budget, waiting for the step a motion ended on, and
ending an episode's motions.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
import math
import threading
import time
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel

from dimos.agents.robot_use import types as api
from dimos.agents.robot_use.episode import EpisodeEndedError
from dimos.control.tasks.trajectory_task.trajectory_task import StopReason
from dimos.core.rpc_client import with_rpc_timeout
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    ExecutionResult,
    ExecutionStatus,
    ManipulationSpec,
    MoveResult,
    ObjectBox,
    PlannedPath,
    PlanningGroupState,
    PlanResult,
    PlanStatus,
)
from dimos.manipulation.sdk import Arm
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.utils.logging_config import setup_logger
from dimos.utils.transform_utils import matrix_to_pose

logger = setup_logger()

FloatArray = NDArray[np.float64]

#: Tilts ``pitch="auto"`` tries, steepest first.
AUTO_PITCHES = (90.0, 70.0, 55.0, 40.0, 25.0)
#: The agent's path names, by ManipulationModule's.
PATH_NAMES = {PlannedPath.LINE: "line", PlannedPath.FREE: "swing", PlannedPath.JOINTS: "swing"}
#: ManipulationModule's path names, by the agent's.
_PATHS: dict[str, Literal["auto", "line", "free"]] = {
    "auto": "auto",
    "line": "line",
    "swing": "free",
}
#: ``gentle=True`` moves at this share of full speed.
GENTLE_SPEED = 0.5
#: An arm whose joints all lie this close to home (rad) is home already.
HOME_TOLERANCE = 1e-3
#: How long ``state`` waits for ManipulationModule to catch up with a reading, seconds.
STATE_WAIT_S = 2.0
_STATE_POLL_S = 0.005

Axis = Literal["x", "y", "z"]
_AXES = {"x": 0, "y": 1, "z": 2}


class RobotUseArm(BaseModel):
    """One arm the robot API moves.

    Attributes:
        planning_group: Its ManipulationModule planning group.
        tip_frame: The tf frame of its grasp point (the planning group's tip): the point
            between the finger pads.
        base_frame: The tf frame of its base; a tilted reach points away from it.
        approach_axis: The tip frame's axis that points out of the gripper, toward the
            object (dimOS grasps use z).
        jaw_axis: The tip frame's axis the fingers close along (dimOS grasps use y).
        reach_m: The farthest its grasp point gets from its base frame's origin (m); objects
            located wholly beyond every arm's reach are left out. None: no limit.
    """

    planning_group: str
    tip_frame: str
    base_frame: str
    approach_axis: Axis = "z"
    jaw_axis: Axis = "y"
    reach_m: float | None = None

    def grasp_axes(self) -> FloatArray:
        """The rotation from the robot API's grasp frame (x: approach, y: jaw) to the tip
        frame's axes: ``tip_rotation @ grasp_axes()`` is the grasp frame's rotation."""
        if self.approach_axis == self.jaw_axis:
            raise ValueError("approach_axis and jaw_axis must differ")
        approach = np.eye(3)[_AXES[self.approach_axis]]
        jaw = np.eye(3)[_AXES[self.jaw_axis]]
        return np.column_stack([approach, jaw, np.cross(approach, jaw)])


def gripper_rotation(
    jaw_deg: float, pitch_deg: float, heading_deg: float, arm: RobotUseArm
) -> FloatArray:
    """World rotation of ``arm``'s tip frame for a grasp (the grasp frame: x approach, y jaw).

    ``pitch_deg``: 90 points straight down; less tilts the approach toward the horizontal
    direction ``heading_deg`` (0 = horizontal). ``jaw_deg``: the horizontal direction the
    fingers close along; when tilted, the jaw axis is that direction made perpendicular to the
    approach.
    """
    heading, pitch = math.radians(heading_deg), math.radians(pitch_deg)
    approach = math.cos(pitch) * np.array([math.cos(heading), math.sin(heading), 0.0])
    approach += math.sin(pitch) * np.array([0.0, 0.0, -1.0])
    approach /= np.linalg.norm(approach)
    wanted = np.array([math.cos(math.radians(jaw_deg)), math.sin(math.radians(jaw_deg)), 0.0])
    jaw = wanted - (wanted @ approach) * approach
    if np.linalg.norm(jaw) < 0.3:
        raise api.NotExecuted(
            f"jaw {jaw_deg:.0f} deg is (almost) along the approach direction "
            f"(heading {heading_deg:.0f} deg); use a jaw about heading +- 90"
        )
    jaw /= np.linalg.norm(jaw)
    grasp = np.column_stack([approach, jaw, np.cross(approach, jaw)])
    return np.asarray(grasp @ arm.grasp_axes().T)


def jaw_and_pitch(rotation: FloatArray, arm: RobotUseArm) -> tuple[float, float, float]:
    """``(jaw_deg, pitch_deg, heading_deg)`` of ``arm``'s tip-frame rotation."""
    grasp = rotation @ arm.grasp_axes()
    approach, jaw = grasp[:, 0], grasp[:, 1]
    pitch = math.degrees(math.asin(float(np.clip(-approach[2], -1.0, 1.0))))
    heading = math.degrees(math.atan2(approach[1], approach[0]))
    return math.degrees(math.atan2(jaw[1], jaw[0])), pitch, heading


def wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def arm_name(arm: str, arms: Mapping[str, RobotUseArm]) -> str:
    """The arm the agent named, checked."""
    if arm not in arms:
        raise api.RobotError(f"arm must be one of {', '.join(map(repr, arms))}, got {arm!r}")
    return arm


class RobotArms:
    """The arms' motions on ManipulationModule, priced in steps.

    Every move is planned from the measured state around the table and the other arms, run
    with the module's stop guards, and counted in control steps (the readings it took). A
    move is refused, before anything moves, when it and the way home after it would leave
    fewer than ``reserve_steps`` of the episode's steps.

    Args:
        manipulation: ManipulationModule, or its RPC client (a module ref).
        arms: The arms, by the name the agent uses.
        step_s: One control step, seconds of the robot's clock.
        steps_used: Steps spent so far in the episode.
        step_limit: The episode's step limit (None when unknown).
        settled: Called with the stamp of the reading a motion ended on, before the call
            returns (waits for that step's pictures).
        timeout_s: Longest a call that moves waits for ManipulationModule's answer (the
            motion's own limit is ManipulationModule's ``execution_timeout``).
        reserve_steps: Steps kept for going home.
    """

    def __init__(
        self,
        manipulation: ManipulationSpec,
        arms: Mapping[str, RobotUseArm],
        *,
        step_s: float,
        steps_used: Callable[[], int],
        step_limit: Callable[[], int | None],
        settled: Callable[[float], object] | None = None,
        timeout_s: float = 3600.0,
        reserve_steps: int = 10,
    ) -> None:
        self._manipulation = manipulation
        self.arms = dict(arms)
        self.step_s = step_s
        self.steps_used = steps_used
        self.step_limit = step_limit
        self._settled = settled
        self._timeout_s = timeout_s
        self.reserve_steps = reserve_steps
        # Each arm's SDK client, from ManipulationModule's planning groups (``begin``).
        self._sdk: dict[str, Arm] = {}
        # Set when the episode ended: motions are refused until ``begin``.
        self._over = threading.Event()

    def begin(self) -> None:
        """Start an episode: find the arms' planning groups and cancel any motion left over."""
        groups = {info.id: info for info in self._manipulation.list_planning_groups()}
        missing = [
            arm.planning_group for arm in self.arms.values() if arm.planning_group not in groups
        ]
        if missing:
            raise ValueError(f"ManipulationModule has no planning group {', '.join(missing)}")
        self._sdk = {
            side: Arm(self._manipulation, groups[arm.planning_group])
            for side, arm in self.arms.items()
        }
        self._over.clear()
        self._cancel()

    def end(self) -> None:
        """Cancel the running motion; later calls raise ``EpisodeEndedError``."""
        self._over.set()
        self._cancel()

    def episode_over(self) -> bool:
        return self._over.is_set()

    def _cancel(self) -> None:
        """Stop whatever moves; an unconfirmed stop is logged (the next move would say)."""
        result = self._manipulation.cancel()
        if result.status not in {
            ExecutionStatus.COMPLETED,
            ExecutionStatus.ABORTED,
            ExecutionStatus.NO_EXECUTION,
        }:
            logger.warning("The arms' stop was not confirmed", result=repr(result))

    def steps_left(self) -> int | None:
        limit = self.step_limit()
        return None if limit is None else max(0, limit - self.steps_used())

    def steps(self, seconds: float) -> int:
        """Control steps a motion of ``seconds`` takes."""
        return math.ceil(seconds / self.step_s - 1e-6)

    def _call(self, method: Callable[..., Any], **kwargs: Any) -> Any:
        """A call to ManipulationModule that plans or moves: refused once the episode is over,
        and waited for as long as a motion may take."""
        if self._over.is_set():
            raise EpisodeEndedError("the episode is over")
        result = with_rpc_timeout(method, self._timeout_s)(**kwargs)
        if self._over.is_set():
            raise EpisodeEndedError("the episode ended during the motion")
        return result

    def group_state(self, side: str, after: float = -math.inf) -> PlanningGroupState:
        """An arm's joints, grasp point, gripper and whether it holds an object, at the
        reading stamped ``after`` or a later one.

        ManipulationModule takes the readings on its own stream, so it can be a reading
        behind the robot API's latest; this asks again until it caught up (or
        ``STATE_WAIT_S``).
        """
        deadline = time.monotonic() + STATE_WAIT_S
        while True:
            state = self._sdk[side].state()
            pose = state.end_effector_pose
            caught_up = pose is not None and pose.ts is not None and pose.ts >= after - 1e-6
            if caught_up or time.monotonic() > deadline:
                return state
            time.sleep(_STATE_POLL_S)

    def settle(self, side: str) -> int:
        """Wait for the reading the last motion ended on (and its pictures); the steps used."""
        pose = self._sdk[side].state().end_effector_pose
        if pose is not None and self._settled is not None:
            self._settled(pose.ts)
        return self.steps_used()

    def _budget(self, push: int, final: bool) -> float | None:
        """Seconds a move and the way home after it may take; None: no limit."""
        left = self.steps_left()
        if final or left is None:
            return None
        return max(0, left - self.reserve_steps - push) * self.step_s

    def over_budget(self, result: MoveResult) -> str:
        """Why a move over the step budget was refused."""
        return (
            f"over the step budget: the move costs {self.steps(result.duration)} steps and going "
            f"home afterwards {self.steps(result.home_duration or 0.0)} more, plus a reserve of "
            f"{self.reserve_steps}, but only {self.steps_left()} steps are left; finish now or "
            "go home"
        )

    def plan(
        self, side: str, targets: Sequence[FloatArray], *, path: str = "auto", gentle: bool = False
    ) -> MoveResult:
        """Plan a move to the quickest of ``targets`` (4x4 world poses) without moving: a dry
        run, whose plan stays pending (``execute_move`` runs it)."""
        if path not in _PATHS:
            raise api.RobotError(f"path must be one of {sorted(_PATHS)}, got {path!r}")
        poses = []
        for target in targets:
            pose = matrix_to_pose(np.asarray(target, dtype=np.float64))
            poses.append(
                PoseStamped(frame_id="world", position=pose.position, orientation=pose.orientation)
            )
        arm = self._sdk[side]
        result: MoveResult = self._call(
            arm.rpc.move_to_pose,
            poses=poses,
            planning_group=arm.info.id,
            path=_PATHS[path],
            speed_scale=GENTLE_SPEED if gentle else None,
            execute=False,
        )
        return result

    def goto(
        self,
        side: str,
        targets: Sequence[FloatArray],
        *,
        path: str = "auto",
        gentle: bool = False,
        contact: bool = False,
        push: int = 0,
        final: bool = False,
    ) -> MoveResult:
        """Move the grasp point to the quickest of ``targets`` (4x4 world poses), guarded.

        The move is planned first; one that, with the way home after it, would overrun the
        step budget is refused (``NotExecuted``) before anything moves. A plan that failed
        comes back unrun.
        """
        push = max(0, int(push))
        planned = self.plan(side, targets, path=path, gentle=gentle)
        if not planned.plan.succeeded or planned.plan.plan is None:
            return planned
        budget = self._budget(push, final)
        if budget is not None and planned.duration + (planned.home_duration or 0.0) > budget:
            self._manipulation.clear_planned_path()
            raise api.NotExecuted(self.over_budget(planned))
        return self._run(planned, contact=contact or push > 0, push=push)

    def _run(self, planned: MoveResult, *, contact: bool, push: int) -> MoveResult:
        assert planned.plan.plan is not None
        result: MoveResult = self._call(
            self._manipulation.execute_move,
            plan_id=planned.plan.plan.plan_id,
            guarded=True,
            contact=contact,
            push_ticks=push,
        )
        return result

    def home(self, side: str, pose: str = "home") -> MoveResult:
        """Swing an arm to its ``pose`` joint preset, ``home`` by default (never refused for
        the budget)."""
        if self._over.is_set():
            raise EpisodeEndedError("the episode is over")
        arm = self._sdk[side]
        current = arm.state()
        joints = current.joints
        preset = current.joint_presets.get(pose)
        if preset is None and pose != "home":
            known = sorted({"home", *current.joint_presets})
            raise api.RobotError(f"the {side} arm has no {pose!r} pose; poses: {known}")
        if preset is None:  # every joint at zero
            if joints is None:
                raise api.RobotError(f"the {side} arm has no home pose and no joint reading")
            preset = JointState(name=list(joints.name), position=[0.0] * len(joints.name))
        if joints is not None:
            now = dict(zip(joints.name, joints.position, strict=True))
            if all(
                abs(now.get(name, math.inf) - goal) < HOME_TOLERANCE
                for name, goal in zip(preset.name, preset.position, strict=True)
            ):
                return MoveResult(
                    PlanResult(PlanStatus.SUCCEEDED, "already home"),
                    ExecutionResult(ExecutionStatus.COMPLETED),
                    (0.0, 0.0, 0.0),
                    True,
                    path=PlannedPath.JOINTS,
                    stop=StopReason.REACHED,
                    end_pose=current.end_effector_pose,
                    position_error=0.0,
                    orientation_error=0.0,
                )
        result: MoveResult = self._call(
            arm.rpc.move_to_joints,
            joints=preset,
            planning_group=arm.info.id,
            guarded=True,
        )
        return result

    def gripper(self, side: str, opening: float) -> tuple[float, bool, int]:
        """Move a gripper and wait until it settles: its width, holding, the steps it took."""
        start = self.steps_used()
        arm = self._sdk[side]
        if not arm.info.has_gripper:
            raise api.RobotError(f"the {side} arm has no gripper")
        result: CommandResult = self._call(
            arm.rpc.set_gripper_position,
            position=opening,
            planning_group=arm.info.id,
            settle=True,
        )
        width = result.settle.position if result.settle is not None else None
        if not result.succeeded or width is None:
            raise api.RobotError(f"the {side} gripper: {result.message}")
        return width, bool(result.holding), self.settle(side) - start

    def ignore_object(self, box: ObjectBox) -> str:
        """Cut the grasp target out of the planner's voxel map, when it has one."""
        return self._manipulation.ignore_object(box)

    def hold_object(self, side: str, box: ObjectBox) -> str:
        """The arm's gripper holds the object in ``box``: the planner carries it on the tip."""
        return self._manipulation.hold_object(box, self.arms[side].planning_group)

    def release_object(self, side: str) -> str:
        """The arm let go: its object leaves the planner and is mapped where it now is."""
        return self._manipulation.release_object(self.arms[side].planning_group)

    def wait(self, steps: int) -> int:
        """Hold every arm still for ``steps`` steps; the steps it took."""
        if steps <= 0:
            return 0
        start = self.steps_used()
        result: ExecutionResult = self._call(self._manipulation.hold, duration=steps * self.step_s)
        if not result.succeeded:
            raise api.RobotError(f"could not hold still: {result.message}")
        return self.settle(next(iter(self.arms))) - start
