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

"""The interface every arm motion planning backend implements."""

from __future__ import annotations

from abc import abstractmethod
from collections.abc import Mapping, Sequence
from typing import Protocol

from dimos.manipulation.planning.groups.models import PlanningGroupSelection
from dimos.manipulation.planning.planners.config import CartesianPathConfig
from dimos.manipulation.planning.spec.models import (
    CartesianTarget,
    GeneratedPlan,
    IKResult,
    Obstacle,
    PlanningGroupID,
)
from dimos.manipulation.planning.spec.validation import PreparedRobotModel
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState


class MotionBackend(Protocol):
    """Plan arm motion for one robot among obstacles and return timed joint trajectories.

    Joint positions are radians, or metres for sliding joints. Poses are in the
    world frame the backend is built with: link poses carry it, and a pose target
    in another frame is a bad request. A plan's status says how planning went,
    and a failed plan has an empty trajectory: no path is NO_SOLUTION, TIMEOUT or
    COLLISION_AT_START/GOAL, a bad request is INVALID_START/GOAL, and a goal kind
    this backend cannot plan is UNSUPPORTED.
    """

    @abstractmethod
    def load_model(self, model: PreparedRobotModel) -> None:
        """Load the robot to plan for. Call once, before any other method."""

    @abstractmethod
    def set_joint_state(self, joint_state: JointState) -> None:
        """Record where every robot joint is now.

        Joints a plan does not move stay at these positions while it plans, and
        link poses use them when no joint state is given.

        Args:
            joint_state: Every model joint by name.
        """

    @abstractmethod
    def add_obstacle(self, obstacle: Obstacle) -> bool:
        """Add an obstacle; False, changing nothing, if one with that name exists.

        Raises:
            ValueError: The backend refuses the obstacle: it is malformed, or a
                kind this backend cannot represent.
        """

    @abstractmethod
    def replace_obstacle(self, obstacle: Obstacle) -> bool:
        """Swap the obstacle with the same name for this one; False if there is none.

        Raises:
            ValueError: The backend refuses the new obstacle; the old one stays.
        """

    @abstractmethod
    def remove_obstacle(self, name: str) -> bool:
        """Remove the named obstacle; False if there is none."""

    @abstractmethod
    def clear_obstacles(self) -> None:
        """Remove every obstacle."""

    @abstractmethod
    def attach_obstacle(self, name: str, link: str, touch_links: Sequence[str] = ()) -> bool:
        """Carry the named obstacle on a robot link from where it is now.

        It then moves with the link and may touch touch_links. False, changing
        nothing, if there is none, it is already carried, or this backend cannot
        carry obstacles. A carried obstacle cannot be replaced.

        Raises:
            ValueError: A backend that can carry obstacles was given link or
                touch_links the robot does not have.
        """

    @abstractmethod
    def get_obstacle_pose(self, name: str) -> PoseStamped | None:
        """Find where the named obstacle is now; a carried one follows its link. None if there is none."""

    @abstractmethod
    def get_link_pose(self, link_name: str, joint_state: JointState | None = None) -> PoseStamped:
        """Find where a robot link is. For a planning group's tip, pass its tip_link.

        Args:
            link_name: A link of the robot model; an unknown name raises KeyError.
            joint_state: Every model joint by name. None uses the state from
                set_joint_state.
        """

    @abstractmethod
    def is_collision_free(self, joint_state: JointState) -> bool:
        """Check that the robot touches neither itself nor an obstacle.

        Args:
            joint_state: Every model joint by name.
        """

    @abstractmethod
    def solve_ik(
        self,
        selection: PlanningGroupSelection,
        seed: JointState,
        pose_targets: Mapping[PlanningGroupID, PoseStamped],
        check_collision: bool = True,
    ) -> IKResult:
        """Find joint positions that put each targeted group's tip at its pose.

        A pose target outside the world frame comes back as NO_SOLUTION.

        Args:
            selection: Groups that may move; those without a target help the others.
            seed: The selection's joints in selection order, to start the search from.
            pose_targets: Tip pose for each targeted group.
            check_collision: Refuse answers where the robot touches itself or an obstacle.
        """

    @abstractmethod
    def plan_to_joints(
        self,
        selection: PlanningGroupSelection,
        start: JointState,
        goal: JointState,
        speed_scale: float = 1.0,
    ) -> GeneratedPlan:
        """Plan a collision-free timed motion of the selected groups to joint positions.

        Args:
            selection: Groups that move.
            start: The selection's joints in selection order; the plan starts here.
            goal: The selection's joints by name, where the plan ends.
            speed_scale: Fraction of each joint's top speed and acceleration, in (0, 1].
        """

    @abstractmethod
    def plan_to_poses(
        self,
        selection: PlanningGroupSelection,
        start: JointState,
        pose_targets: Mapping[PlanningGroupID, PoseStamped],
        speed_scale: float = 1.0,
        check_collision: bool = True,
    ) -> GeneratedPlan:
        """Plan a collision-free timed motion that ends with each tip at its pose.

        A pose no joint positions can reach comes back as NO_SOLUTION.

        Args:
            selection: Groups that may move; those without a target help the others.
            start: The selection's joints in selection order; the plan starts here.
            pose_targets: Tip pose for each targeted group.
            speed_scale: Fraction of each joint's top speed and acceleration, in (0, 1].
            check_collision: Whether the IK solution must be collision-free.
        """

    @abstractmethod
    def plan_cartesian(
        self,
        selection: PlanningGroupSelection,
        start: JointState,
        targets: Mapping[PlanningGroupID, CartesianTarget],
        config: CartesianPathConfig,
        speed_scale: float = 1.0,
        check_collision: bool = True,
    ) -> GeneratedPlan:
        """Plan a timed motion that moves each tip in straight lines through waypoints.

        Args:
            selection: Groups that may move; those without targets help the others.
            start: The selection's joints in selection order; the plan starts here.
            targets: Waypoints per targeted group, either world-frame poses or
                moves relative to the tip's pose at start.
            config: Step size, tip speed limits and tolerances for the path.
            speed_scale: Fraction of each joint's top speed and acceleration, in (0, 1].
            check_collision: Refuse paths where the robot touches itself or an obstacle.
        """


def find_wrong_frame(
    world_frame: str,
    targets: Mapping[PlanningGroupID, PoseStamped] | Mapping[PlanningGroupID, CartesianTarget],
) -> str | None:
    """Describe the first pose target that is not in world_frame; None when all are."""
    for group_id, target in targets.items():
        for pose in [target] if isinstance(target, PoseStamped) else target:
            if isinstance(pose, PoseStamped) and pose.frame_id != world_frame:
                return (
                    f"Target for {group_id} is in frame {pose.frame_id!r}, "
                    f"not the world frame {world_frame!r}"
                )
    return None
