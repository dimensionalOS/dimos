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

"""Small, group-native manipulation RPC contract."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Literal, Protocol

from dimos.control.tasks.trajectory_task.trajectory_task import (
    GuardStop,
    StopReason,
    TrajectoryExecutionResult,
    TrajectoryGuards,
)
from dimos.manipulation.grasp_verification import GripperSettle
from dimos.manipulation.planning.spec.models import GeneratedPlan, PlanningGroupID
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.TrajectoryStatus import TrajectoryStatus
from dimos.spec.utils import Spec


class OperationStatus(Enum):
    """Current manipulation-module operation."""

    IDLE = auto()
    PLANNING = auto()
    HAS_PLAN = auto()
    EXECUTING = auto()


class PlanStatus(Enum):
    """Outcome of a planning request."""

    SUCCEEDED = auto()
    FAILED = auto()
    INVALID_TARGET = auto()
    AMBIGUOUS_GROUP = auto()
    NO_MOTION = auto()


#: How a move's path is planned: a straight line of the tip, a free joint-space path, or
#: a line when there is one and a free path otherwise.
MovePath = Literal["auto", "line", "free"]


class PlannedPath(str, Enum):
    """How a move's path was planned."""

    LINE = "line"
    FREE = "free"
    JOINTS = "joints"


#: How a guarded move may end well.
SUCCESS_STOPS = frozenset({StopReason.REACHED, StopReason.COMPLETED, StopReason.CONTACT})


class ExecutionStatus(Enum):
    """Outcome or current state of trajectory execution."""

    IDLE = auto()
    ACCEPTED = auto()
    REJECTED = auto()
    EXECUTING = auto()
    COMPLETED = auto()
    ABORTED = auto()
    FAULT = auto()
    TIMED_OUT = auto()
    NO_PLAN = auto()
    NO_EXECUTION = auto()
    UNCERTAIN = auto()


# Execution outcomes where the arm's stop was never confirmed. A caller that
# treats these as a successful stop can command its next motion into a moving
# arm, so the module remains EXECUTING until a confirmed outcome.
UNCONFIRMED_STOP = frozenset({ExecutionStatus.UNCERTAIN, ExecutionStatus.FAULT})


class CommandStatus(Enum):
    """Outcome of a non-planning manipulation command."""

    SUCCEEDED = auto()
    REJECTED = auto()
    FAILED = auto()


@dataclass(frozen=True)
class ObjectBox:
    """An object as perception reports it to the planner: a box in the world frame.

    Attributes:
        center: The box's middle, metres.
        size: Its length along ``yaw_deg``, its width across it, and its height, metres.
        surface_top: The highest the surface is under the box; None when no surface is known.
        yaw_deg: The box's heading about the world z axis, degrees.
    """

    center: tuple[float, float, float]
    size: tuple[float, float, float]
    surface_top: float | None = None
    yaw_deg: float = 0.0


@dataclass(frozen=True, repr=False)
class PlanningGroupInfo:
    """Public planning-group capability metadata."""

    id: PlanningGroupID
    joint_names: tuple[str, ...]
    base_frame: str
    tip_frame: str | None
    has_gripper: bool

    def __repr__(self) -> str:
        return (
            f"PlanningGroupInfo({self.id!r}, joints={self.joint_names!r}, "
            f"base={self.base_frame!r}, tip={self.tip_frame!r}, "
            f"gripper={self.has_gripper})"
        )


@dataclass(frozen=True, repr=False)
class PlanningGroupState:
    """Latest state and read-only joint presets for one planning group."""

    joints: JointState | None
    end_effector_pose: PoseStamped | None
    gripper_position: float | None
    joint_presets: Mapping[str, JointState] = field(default_factory=dict)
    # The gripper's last settled close stopped on an object (and none slipped out since).
    gripper_holding: bool = False

    def __repr__(self) -> str:
        return (
            f"PlanningGroupState(joints={self.joints!r}, "
            f"end_effector_pose={self.end_effector_pose!r}, "
            f"gripper_position={self.gripper_position!r}, "
            f"gripper_holding={self.gripper_holding}, "
            f"joint_presets={dict(self.joint_presets)!r})"
        )


@dataclass(frozen=True, repr=False)
class ManipulationSnapshot:
    """One snapshot of every public manipulation group."""

    timestamp: float
    operation_status: OperationStatus
    error: str | None
    has_pending_plan: bool
    execution_status: ExecutionStatus
    groups: Mapping[PlanningGroupID, PlanningGroupState]

    def __repr__(self) -> str:
        return (
            f"ManipulationSnapshot(timestamp={self.timestamp!r}, "
            f"operation_status={self.operation_status.name}, error={self.error!r}, "
            f"has_pending_plan={self.has_pending_plan}, "
            f"execution_status={self.execution_status.name}, groups={dict(self.groups)!r})"
        )


@dataclass(frozen=True, repr=False)
class PlanResult:
    """Typed planning outcome with an inspectable plan snapshot."""

    status: PlanStatus
    message: str = ""
    plan: GeneratedPlan | None = None

    @property
    def succeeded(self) -> bool:
        return self.status is PlanStatus.SUCCEEDED

    def __repr__(self) -> str:
        if self.plan is None:
            return f"PlanResult({self.status.name}, message={self.message!r})"
        return (
            f"PlanResult({self.status.name}, groups={self.plan.group_ids!r}, "
            f"waypoints={len(self.plan.path)}, duration={self.plan.trajectory.duration:.3g}s, "
            f"path_length={self.plan.path_length:.3g}, planning_time={self.plan.planning_time:.3g}s, "
            f"iterations={self.plan.iterations}, message={self.message!r})"
        )


@dataclass(frozen=True, repr=False)
class ExecutionResult:
    """Typed dispatch or physical-execution outcome."""

    status: ExecutionStatus
    message: str = ""
    coordinator_result: TrajectoryExecutionResult | None = None
    trajectory_status: TrajectoryStatus | None = None
    #: Why a guarded run stopped and where its joints ended; None unguarded or unknown.
    guard_stop: GuardStop | None = None

    @property
    def succeeded(self) -> bool:
        """Whether dispatch was accepted or blocking execution completed."""
        return self.status in {
            ExecutionStatus.ACCEPTED,
            ExecutionStatus.COMPLETED,
        }

    def __repr__(self) -> str:
        return (
            f"ExecutionResult({self.status.name}, message={self.message!r}, "
            f"coordinator_result={self.coordinator_result!r}, "
            f"trajectory_status={self.trajectory_status!r}, guard_stop={self.guard_stop!r})"
        )


@dataclass(frozen=True, repr=False)
class CommandResult:
    """Typed result for non-motion manipulation commands.

    A gripper command that waited for the jaws to settle adds how they settled
    (``settle``: where, 0.0 closed .. 1.0 open, and whether they stopped moving in time),
    whether they stopped on an object (``holding``), and for a full close or open, why it
    did not do what it was for (``problem``: a close that holds nothing, an open that
    stopped short; None when it did), by the module's ``grasp_verification``.
    """

    status: CommandStatus
    message: str = ""
    settle: GripperSettle | None = None
    holding: bool | None = None
    problem: str | None = None

    @property
    def succeeded(self) -> bool:
        return self.status is CommandStatus.SUCCEEDED

    def __repr__(self) -> str:
        extra = ""
        if self.settle is not None:
            extra = f", settle={self.settle!r}, holding={self.holding}, problem={self.problem!r}"
        return f"CommandResult({self.status.name}, message={self.message!r}{extra})"


@dataclass(frozen=True, repr=False)
class MoveResult:
    """Planning and execution outcomes of an immediate move.

    Attributes:
        plan: The planning outcome; its plan stays pending after a dry run.
        execution: The execution outcome; None when nothing ran (a dry run, or no plan).
        delta: How far the tip is to move (or moved, for ``move_linear``), metres.
        check_collision: Whether the plan was checked against the planning world.
        path: How the path was planned; None when there is no plan.
        stop: How a guarded move ended (``SUCCESS_STOPS`` end well; ``DROPPED``: the held
            object slipped out); None for an unguarded move, or when the run reported no
            guard stop (it timed out, or failed to start).
        end_pose: Where the tip was measured when the move ended.
        position_error: Distance from ``end_pose`` to the target, metres.
        orientation_error: Angle from ``end_pose`` to the target, radians.
        duration: The planned motion's length, seconds.
        home_duration: About how long going home from the planned end takes, seconds (None
            without a home preset).
        target: The tip pose the plan reaches; None for a group without a tip.
    """

    plan: PlanResult
    execution: ExecutionResult | None
    delta: tuple[float, float, float]
    check_collision: bool
    path: PlannedPath | None = None
    stop: StopReason | None = None
    end_pose: PoseStamped | None = None
    position_error: float | None = None
    orientation_error: float | None = None
    duration: float = 0.0
    home_duration: float | None = None
    target: PoseStamped | None = None

    @property
    def succeeded(self) -> bool:
        if not self.plan.succeeded or self.execution is None:
            return False
        if self.stop is not None:
            return self.stop in SUCCESS_STOPS
        return self.execution.succeeded

    @property
    def failure(self) -> PlanResult | ExecutionResult | None:
        """What kept the move from succeeding: the plan when there was none or nothing ran
        (a dry run), else the execution; None when the move succeeded."""
        if not self.plan.succeeded or self.execution is None:
            return self.plan
        return None if self.succeeded else self.execution

    def __repr__(self) -> str:
        return (
            f"MoveResult(plan={self.plan!r}, execution={self.execution!r}, "
            f"delta={self.delta!r}, collision_check={self.check_collision}, "
            f"path={self.path and self.path.value!r}, stop={self.stop and self.stop.value!r}, "
            f"position_error={self.position_error!r})"
        )


class ManipulationSpec(Spec, Protocol):
    """Typed motion RPCs for deployed manipulation Modules and Python clients."""

    def list_planning_groups(self) -> tuple[PlanningGroupInfo, ...]: ...

    def get_state(self) -> ManipulationSnapshot: ...

    def plan_to_joints(
        self,
        targets: Mapping[PlanningGroupID, JointState],
        speed_scale: float | None = None,
    ) -> PlanResult: ...

    def plan_to_poses(
        self,
        targets: Mapping[PlanningGroupID, PoseStamped | Sequence[PoseStamped]],
        speed_scale: float | None = None,
        path: MovePath = "free",
        check_collision: bool = True,
    ) -> PlanResult: ...

    def preview_plan(
        self, plan: GeneratedPlan | None = None, duration: float | None = None
    ) -> CommandResult: ...

    def clear_planned_path(self) -> CommandResult: ...

    def get_visualization_url(self) -> str | None: ...

    def execute(
        self,
        blocking: bool = True,
        timeout: float | None = None,
        *,
        plan_id: str | None = None,
        guards: TrajectoryGuards | None = None,
    ) -> ExecutionResult: ...

    def wait_for_execution(self, timeout: float | None = None) -> ExecutionResult: ...

    def move_linear(
        self,
        dx: float = 0.0,
        dy: float = 0.0,
        dz: float = 0.0,
        planning_group: PlanningGroupID | None = None,
        check_collision: bool = True,
        speed_scale: float | None = None,
        blocking: bool = True,
        timeout: float | None = None,
    ) -> MoveResult: ...

    def move_to_pose(
        self,
        poses: PoseStamped | Sequence[PoseStamped],
        planning_group: PlanningGroupID | None = None,
        path: MovePath = "auto",
        speed_scale: float | None = None,
        guarded: bool = False,
        contact: bool = False,
        push_ticks: int = 0,
        execute: bool = True,
        check_collision: bool = True,
        blocking: bool = True,
        timeout: float | None = None,
    ) -> MoveResult: ...

    def execute_move(
        self,
        plan_id: str,
        guarded: bool = False,
        contact: bool = False,
        push_ticks: int = 0,
        blocking: bool = True,
        timeout: float | None = None,
    ) -> MoveResult: ...

    def move_to_joints(
        self,
        joints: JointState,
        planning_group: PlanningGroupID | None = None,
        speed_scale: float | None = None,
        guarded: bool = False,
        execute: bool = True,
        blocking: bool = True,
        timeout: float | None = None,
    ) -> MoveResult: ...

    def hold(
        self,
        duration: float,
        planning_groups: Sequence[PlanningGroupID] | None = None,
        timeout: float | None = None,
    ) -> ExecutionResult: ...

    def show_grasp_proposals(self, candidates: GraspCandidateArray) -> None: ...

    def set_gripper_position(
        self,
        position: float,
        planning_group: PlanningGroupID | None = None,
        settle: bool = False,
    ) -> CommandResult: ...

    def cancel(self) -> ExecutionResult: ...

    def ignore_object(self, box: ObjectBox) -> str: ...

    def hold_object(self, box: ObjectBox, planning_group: PlanningGroupID | None = None) -> str: ...

    def release_object(self, planning_group: PlanningGroupID | None = None) -> str: ...


class PlanningObstaclesSpec(Spec, Protocol):
    """The planner's named obstacles."""

    def list_planning_groups(self) -> tuple[PlanningGroupInfo, ...]: ...

    def add_obstacle(
        self,
        name: str,
        pose: Pose,
        shape: str,
        dimensions: list[float] | None = None,
        mesh_path: str | None = None,
        touch_links: list[str] | None = None,
    ) -> str: ...

    def attach_obstacle(
        self, obstacle_id: str, link: str, touch_links: list[str] | None = None
    ) -> bool: ...

    def remove_obstacle(self, obstacle_id: str) -> bool: ...
