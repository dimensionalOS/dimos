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

"""A motion backend built on Drake's collision scene and RRT-Connect."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import replace
import threading

from dimos.manipulation.planning.backends.motion_backend import MotionBackend, find_wrong_frame
from dimos.manipulation.planning.factory import (
    create_kinematics,
    create_planner,
    create_trajectory_parametrizer,
)
from dimos.manipulation.planning.groups.models import PlanningGroupSelection
from dimos.manipulation.planning.groups.utils import filter_joint_state_to_selected_joints
from dimos.manipulation.planning.kinematics.config import ManipulationKinematicsConfig
from dimos.manipulation.planning.planners.config import (
    CartesianPathConfig,
    RRTConnectPlannerConfig,
)
from dimos.manipulation.planning.spec.enums import IKStatus, PlanningStatus
from dimos.manipulation.planning.spec.models import (
    CartesianTarget,
    GeneratedPlan,
    IKResult,
    Obstacle,
    PlanningGroupID,
)
from dimos.manipulation.planning.spec.validation import PreparedRobotModel
from dimos.manipulation.planning.trajectory_generator.config import (
    SimpleTrapezoidParametrizationConfig,
)
from dimos.manipulation.planning.world.drake_world import DrakeWorld
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.utils.transform_utils import matrix_to_pose

_IK_FAILURES = {
    IKStatus.COLLISION: PlanningStatus.COLLISION_AT_GOAL,
    IKStatus.UNSUPPORTED: PlanningStatus.UNSUPPORTED,
}


class DrakeBackend(MotionBackend):
    """Plan arm motion with Drake's collision scene and RRT-Connect.

    Every method may be called from several threads at once. It plans no
    straight-line Cartesian paths (they come back UNSUPPORTED) and refuses
    voxel-map (OCTREE) obstacles.

    Args:
        world_frame: Frame that link poses carry and pose targets must be in.
        planner: Joint planner settings; RRT-Connect is the only planner. None uses it.
        kinematics: Which IK solver, Pink, Jacobian or Drake optimization, and its
            settings. None uses Pink with its defaults.
        trajectory_parametrization: Speed limits for timing plans with a simple
            trapezoid. None uses the defaults.
        planning_timeout: Longest a joint-space plan may search, in seconds.
    """

    def __init__(
        self,
        world_frame: str,
        planner: RRTConnectPlannerConfig | None = None,
        kinematics: ManipulationKinematicsConfig | None = None,
        trajectory_parametrization: SimpleTrapezoidParametrizationConfig | None = None,
        planning_timeout: float = 10.0,
    ) -> None:
        self._world_frame = world_frame
        self._world = DrakeWorld()
        self._ik = create_kinematics(config=kinematics)
        self._planner = create_planner(
            planner or RRTConnectPlannerConfig(), world=self._world, world_backend="drake"
        )
        self._parametrizer = create_trajectory_parametrizer(
            trajectory_parametrization or SimpleTrapezoidParametrizationConfig(),
            world_backend="drake",
        )
        self._planning_timeout = planning_timeout
        self._has_joint_state = False
        # The world locks its own scene and joint state. Pink IK reuses one
        # kinematics buffer across solves, so solves take turns.
        self._ik_lock = threading.Lock()

    def load_model(self, model: PreparedRobotModel) -> None:
        self._world.load_model(model)
        self._world.finalize()

    def set_joint_state(self, joint_state: JointState) -> None:
        self._world.sync_from_joint_state(joint_state)
        self._has_joint_state = True

    def add_obstacle(self, obstacle: Obstacle) -> bool:
        # The world quietly ignores an unnamed obstacle; it would read as a duplicate.
        if not obstacle.name:
            raise ValueError("Obstacle name must be non-empty")
        return self._world.add_obstacle(obstacle) is not None

    def replace_obstacle(self, obstacle: Obstacle) -> bool:
        return self._world.update_obstacle(obstacle)

    def remove_obstacle(self, name: str) -> bool:
        return self._world.remove_obstacle(name)

    def clear_obstacles(self) -> None:
        self._world.clear_obstacles()

    def attach_obstacle(self, name: str, link: str, touch_links: Sequence[str] = ()) -> bool:
        return self._world.attach_obstacle(name, link, touch_links)

    def get_obstacle_pose(self, name: str) -> PoseStamped | None:
        return self._world.get_obstacle_pose(name)

    def get_link_pose(self, link_name: str, joint_state: JointState | None = None) -> PoseStamped:
        # The world starts at the model's home pose, which is not where the robot is.
        if joint_state is None and not self._has_joint_state:
            raise ValueError("No joint state has been set")
        with self._world.scratch_context() as ctx:
            if joint_state is not None:
                self._world.set_joint_state(ctx, joint_state)
            pose = matrix_to_pose(self._world.get_link_pose(ctx, link_name))
        return PoseStamped(
            ts=None if joint_state is None else joint_state.ts,
            frame_id=self._world_frame,
            position=pose.position,
            orientation=pose.orientation,
        )

    def is_collision_free(self, joint_state: JointState) -> bool:
        return self._world.check_config_collision_free(joint_state)

    def solve_ik(
        self,
        selection: PlanningGroupSelection,
        seed: JointState,
        pose_targets: Mapping[PlanningGroupID, PoseStamped],
        check_collision: bool = True,
    ) -> IKResult:
        wrong_frame = find_wrong_frame(self._world_frame, pose_targets)
        if wrong_frame is not None:
            return IKResult(status=IKStatus.NO_SOLUTION, message=wrong_frame)
        groups = {group.id: group for group in selection.groups}
        with self._ik_lock:
            ik = self._ik.solve_pose_targets(
                world=self._world,
                pose_targets={groups[group_id]: pose for group_id, pose in pose_targets.items()},
                auxiliary_groups=tuple(g for g in selection.groups if g.id not in pose_targets),
                seed=seed,
                check_collision=check_collision,
            )
        if ik.joint_state is None:
            return ik
        # Pink answers targeted groups first; callers expect selection order.
        selected = filter_joint_state_to_selected_joints(ik.joint_state, selection.joint_names)
        return replace(ik, joint_state=selected)

    def plan_to_joints(
        self,
        selection: PlanningGroupSelection,
        start: JointState,
        goal: JointState,
        speed_scale: float = 1.0,
    ) -> GeneratedPlan:
        result = self._planner.plan_selected_joint_path(
            world=self._world,
            selection=selection,
            start=start,
            goal=goal,
            timeout=self._planning_timeout,
        )
        if not result.is_success():
            return _failed(selection, result.status, result.message)
        return self._parametrizer.materialize_plan(self._world, selection, result, speed_scale)

    def plan_to_poses(
        self,
        selection: PlanningGroupSelection,
        start: JointState,
        pose_targets: Mapping[PlanningGroupID, PoseStamped],
        speed_scale: float = 1.0,
        check_collision: bool = True,
    ) -> GeneratedPlan:
        wrong_frame = find_wrong_frame(self._world_frame, pose_targets)
        if wrong_frame is not None:
            return _failed(selection, PlanningStatus.INVALID_GOAL, wrong_frame)
        ik = self.solve_ik(selection, start, pose_targets, check_collision=check_collision)
        if not ik.is_success() or ik.joint_state is None:
            status = _IK_FAILURES.get(ik.status, PlanningStatus.NO_SOLUTION)
            return _failed(selection, status, f"IK failed: {ik.status.name}: {ik.message}")
        return self.plan_to_joints(selection, start, ik.joint_state, speed_scale)

    def plan_cartesian(
        self,
        selection: PlanningGroupSelection,
        start: JointState,
        targets: Mapping[PlanningGroupID, CartesianTarget],
        config: CartesianPathConfig,
        speed_scale: float = 1.0,
        check_collision: bool = True,
    ) -> GeneratedPlan:
        wrong_frame = find_wrong_frame(self._world_frame, targets)
        if wrong_frame is not None:
            return _failed(selection, PlanningStatus.INVALID_GOAL, wrong_frame)
        scaled = config.model_copy(
            update={
                "velocity_scale": config.velocity_scale * speed_scale,
                "acceleration_scale": config.acceleration_scale * speed_scale,
            }
        )
        result = self._planner.plan_cartesian_path(
            world=self._world,
            selection=selection,
            start=start,
            targets=targets,
            config=scaled,
            auxiliary_groups=tuple(g.id for g in selection.groups if g.id not in targets),
            check_collision=check_collision,
        )
        if not result.is_success():
            return _failed(selection, result.status, result.message)
        return self._parametrizer.materialize_plan(self._world, selection, result, speed_scale)


def _failed(
    selection: PlanningGroupSelection, status: PlanningStatus, message: str
) -> GeneratedPlan:
    return GeneratedPlan(
        group_ids=selection.group_ids,
        trajectory=JointTrajectory(joint_names=list(selection.joint_names)),
        status=status,
        message=message,
    )
