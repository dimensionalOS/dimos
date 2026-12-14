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

"""A motion backend with no robotics libraries, for tests."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from copy import deepcopy

import numpy as np

from dimos.manipulation.planning.backends.motion_backend import MotionBackend, find_wrong_frame
from dimos.manipulation.planning.groups.models import PlanningGroupSelection
from dimos.manipulation.planning.groups.utils import filter_joint_state_to_selected_joints
from dimos.manipulation.planning.planners.config import CartesianPathConfig
from dimos.manipulation.planning.spec.enums import IKStatus, PlanningStatus
from dimos.manipulation.planning.spec.models import (
    CartesianTarget,
    GeneratedPlan,
    IKResult,
    Obstacle,
    PlanningGroupID,
)
from dimos.manipulation.planning.spec.validation import PreparedRobotModel, validate_obstacle
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.utils.transform_utils import matrix_to_pose, pose_to_matrix

# With no collision answer set, the robot is a ball of this radius (metres) at the
# world origin.
_ROBOT_RADIUS = 0.5
_TRAJECTORY_STEPS = 10


class MockMotionBackend(MotionBackend):
    """Stand-in backend that plans straight lines in joint space at constant speed.

    Attributes:
        ik_result: Answer to every IK solve and pose goal. None answers with the seed.
        collision_free: Answer to every collision check. None reports a collision
            while any obstacle's centre is within 0.5 m of the world origin. Plans
            and collision-checked IK fail while it reports a collision.
        link_poses: Pose to report per link name; other model links are at the origin.
        supports_cartesian: False makes Cartesian plans come back UNSUPPORTED.

    Args:
        world_frame: Frame that link poses carry and pose targets must be in.
    """

    def __init__(self, world_frame: str) -> None:
        self.world_frame = world_frame
        self.ik_result: IKResult | None = None
        self.collision_free: bool | None = None
        self.link_poses: dict[str, PoseStamped] = {}
        self.supports_cartesian = True
        self.model: PreparedRobotModel | None = None
        self.joint_state: JointState | None = None
        self.obstacles: dict[str, Obstacle] = {}
        # Carried obstacles: the link and the obstacle's pose relative to it.
        self.attached: dict[str, tuple[str, np.ndarray]] = {}

    def load_model(self, model: PreparedRobotModel) -> None:
        if self.model is not None:
            raise RuntimeError("A model is already loaded")
        self.model = model

    def set_joint_state(self, joint_state: JointState) -> None:
        self.joint_state = JointState(joint_state)

    def add_obstacle(self, obstacle: Obstacle) -> bool:
        validate_obstacle(obstacle, pose_to_matrix(obstacle.pose))
        if obstacle.name in self.obstacles:
            return False
        self.obstacles[obstacle.name] = deepcopy(obstacle)
        return True

    def replace_obstacle(self, obstacle: Obstacle) -> bool:
        validate_obstacle(obstacle, pose_to_matrix(obstacle.pose))
        if obstacle.name not in self.obstacles or obstacle.name in self.attached:
            return False
        self.obstacles[obstacle.name] = deepcopy(obstacle)
        return True

    def remove_obstacle(self, name: str) -> bool:
        self.attached.pop(name, None)
        return self.obstacles.pop(name, None) is not None

    def clear_obstacles(self) -> None:
        self.obstacles.clear()
        self.attached.clear()

    def attach_obstacle(self, name: str, link: str, touch_links: Sequence[str] = ()) -> bool:
        if unknown := sorted({link, *touch_links} - self._links()):
            raise ValueError(f"attach_obstacle names links the robot does not have: {unknown}")
        if name not in self.obstacles or name in self.attached:
            return False
        link_matrix = pose_to_matrix(self.get_link_pose(link))
        in_link = np.linalg.inv(link_matrix) @ pose_to_matrix(self.obstacles[name].pose)
        self.attached[name] = (link, in_link)
        return True

    def get_obstacle_pose(self, name: str) -> PoseStamped | None:
        obstacle = self.obstacles.get(name)
        if obstacle is None:
            return None
        if name not in self.attached:
            return deepcopy(obstacle.pose)
        link, in_link = self.attached[name]
        pose = matrix_to_pose(pose_to_matrix(self.get_link_pose(link)) @ in_link)
        return PoseStamped(
            frame_id=obstacle.pose.frame_id, position=pose.position, orientation=pose.orientation
        )

    def get_link_pose(self, link_name: str, joint_state: JointState | None = None) -> PoseStamped:
        if link_name not in self._links():
            raise KeyError(f"Unknown link: {link_name}")
        if joint_state is None and self.joint_state is None:
            raise ValueError("No joint state has been set")
        return deepcopy(self.link_poses.get(link_name, PoseStamped(frame_id=self.world_frame)))

    def is_collision_free(self, joint_state: JointState) -> bool:
        self._require_model()
        if self.collision_free is not None:
            return self.collision_free
        return all(o.pose.position.length() > _ROBOT_RADIUS for o in self.obstacles.values())

    def solve_ik(
        self,
        selection: PlanningGroupSelection,
        seed: JointState,
        pose_targets: Mapping[PlanningGroupID, PoseStamped],
        check_collision: bool = True,
    ) -> IKResult:
        self._require_model()
        wrong_frame = find_wrong_frame(self.world_frame, pose_targets)
        if wrong_frame is not None:
            return IKResult(status=IKStatus.NO_SOLUTION, message=wrong_frame)
        if self.ik_result is not None:
            return deepcopy(self.ik_result)
        answer = filter_joint_state_to_selected_joints(seed, selection.joint_names)
        if check_collision and not self.is_collision_free(answer):
            return IKResult(status=IKStatus.COLLISION, message="IK answer is in collision")
        return IKResult(status=IKStatus.SUCCESS, joint_state=answer)

    def plan_to_joints(
        self,
        selection: PlanningGroupSelection,
        start: JointState,
        goal: JointState,
        speed_scale: float = 1.0,
    ) -> GeneratedPlan:
        space = self._require_model().joint_space.select(selection.joint_names)
        try:
            start_q = space.from_joint_state(start)
        except ValueError as exc:
            return _failed(selection, PlanningStatus.INVALID_START, str(exc))
        try:
            goal_q = space.from_joint_state(goal)
        except ValueError as exc:
            return _failed(selection, PlanningStatus.INVALID_GOAL, str(exc))
        # The mock's collision answer does not depend on joint positions, so the start stands for the whole path.
        if not self.is_collision_free(start):
            return _failed(selection, PlanningStatus.COLLISION_AT_START, "Start is in collision")

        delta = space.delta(start_q, goal_q)
        # Constant speed: the slowest joint, at its scaled top speed, sets the duration.
        top_speeds = np.asarray(space.velocity_limits) * speed_scale
        duration = float(np.max(np.abs(delta) / top_speeds))
        names = list(selection.joint_names)
        if duration == 0.0:
            # Already at the goal: one point, nothing moves.
            points = [
                TrajectoryPoint(
                    time_from_start=0.0, positions=start_q.tolist(), velocities=[0.0] * len(names)
                )
            ]
        else:
            velocities = (delta / duration).tolist()
            points = [
                TrajectoryPoint(
                    time_from_start=duration * step / _TRAJECTORY_STEPS,
                    positions=(start_q + delta * step / _TRAJECTORY_STEPS).tolist(),
                    velocities=velocities,
                )
                for step in range(_TRAJECTORY_STEPS + 1)
            ]
        return GeneratedPlan(
            group_ids=selection.group_ids,
            trajectory=JointTrajectory(points=points, joint_names=names),
            path=[
                JointState(name=names, position=start_q.tolist()),
                JointState(name=names, position=(start_q + delta).tolist()),
            ],
            status=PlanningStatus.SUCCESS,
            path_length=float(np.linalg.norm(delta)),
        )

    def plan_to_poses(
        self,
        selection: PlanningGroupSelection,
        start: JointState,
        pose_targets: Mapping[PlanningGroupID, PoseStamped],
        speed_scale: float = 1.0,
        check_collision: bool = True,
    ) -> GeneratedPlan:
        wrong_frame = find_wrong_frame(self.world_frame, pose_targets)
        if wrong_frame is not None:
            return _failed(selection, PlanningStatus.INVALID_GOAL, wrong_frame)
        # The IK answer is the start, so plan_to_joints reports its collision (as
        # COLLISION_AT_START) whatever ``check_collision`` says.
        ik = self.solve_ik(selection, start, pose_targets, check_collision=False)
        if not ik.is_success() or ik.joint_state is None:
            return _failed(selection, PlanningStatus.NO_SOLUTION, f"IK failed: {ik.message}")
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
        if not self.supports_cartesian:
            return _failed(selection, PlanningStatus.UNSUPPORTED, "No Cartesian planning")
        wrong_frame = find_wrong_frame(self.world_frame, targets)
        if wrong_frame is not None:
            return _failed(selection, PlanningStatus.INVALID_GOAL, wrong_frame)
        # The mock's IK ignores targets, so the last waypoint resolves to the IK answer.
        return self.plan_to_poses(selection, start, {}, speed_scale)

    def _links(self) -> set[str]:
        description = self._require_model().description
        links = {description.root_link}
        links.update(
            link for joint in description.joints for link in (joint.parent_link, joint.child_link)
        )
        return links

    def _require_model(self) -> PreparedRobotModel:
        if self.model is None:
            raise RuntimeError("Load a model first")
        return self.model


def _failed(
    selection: PlanningGroupSelection, status: PlanningStatus, message: str
) -> GeneratedPlan:
    return GeneratedPlan(
        group_ids=selection.group_ids,
        trajectory=JointTrajectory(joint_names=list(selection.joint_names)),
        status=status,
        message=message,
    )
