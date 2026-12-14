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

"""Robot configuration for manipulation planning."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Literal

from pydantic import Field, field_validator

from dimos.core.module import ModuleConfig
from dimos.manipulation.planning.groups.identifiers import assert_valid_joint_names
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.enums import ObstacleType
from dimos.manipulation.planning.spec.gripper import GripperConfig
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.protocol.service.spec import BaseConfig
from dimos.robot.assets.model import RobotModel


class RobotModelConfig(ModuleConfig):
    """Configuration for the logical robot model loaded into the world.

    Attributes:
        model: Portable robot model loaded by backend adapters
        srdf_path: Optional path to SRDF file containing planning group definitions
        base_pose: Placement transform for the model's base link in the world.
        joint_names: Ordered list of controllable joints in the canonical model
            namespace. This is not a planning group.
        base_link: Robot-scoped link that base_pose places in the world and
            current backends use for weld/placement.
        auto_convert_meshes: Auto-convert DAE/STL meshes to OBJ for Drake
        collision_exclusion_pairs: List of (link1, link2) pairs to exclude from collision.
            Useful for parallel linkage mechanisms like grippers where non-adjacent
            links may legitimately overlap (e.g., mimic joints).
        gripper: Where the gripper may touch a grasped object and how it closes,
            for checking grasp candidates; None skips that check.
        tf_extra_links: Links whose world poses go on tf with every published state,
            e.g. a camera mount or the links a self-mask draws.
        tf_measured_joints: Joints outside ``joint_names`` (a gripper's fingers) that pose
            ``tf_extra_links``: each URDF joint, by the joint-state name that measures it.
            A joint that mimics one of them (a second finger) follows the same reading.
            Their child links go on tf at the measured position; without a reading, where
            the model holds them.
        joint_presets: Named postures besides ``home``, e.g. one that folds the arm out of a
            camera's view: one angle per ``joint_names`` entry each. Planning groups get
            them as ``joint_presets`` alongside ``home``.
    """

    model: RobotModel
    srdf_path: Path | None = None
    base_pose: PoseStamped = Field(default_factory=PoseStamped)
    joint_names: list[str]
    base_link: str = "base_link"
    planning_groups: list[PlanningGroupDefinition] = Field(default_factory=list)
    auto_convert_meshes: bool = False
    collision_exclusion_pairs: list[tuple[str, str]] = Field(default_factory=list)
    tf_extra_links: list[str] = Field(default_factory=list)
    tf_measured_joints: dict[str, str] = Field(default_factory=dict)
    # Home/observe joint configuration for go_home skill
    home_joints: list[float] | None = None
    joint_presets: dict[str, list[float]] = Field(default_factory=dict)
    # Pre-grasp offset distance in meters (along approach direction)
    pre_grasp_offset: float = 0.10
    gripper: GripperConfig | None = None

    @field_validator("base_pose", mode="before")
    @classmethod
    def _parse_base_pose(cls, value: Any) -> Any:
        """Accept a pose object or its JSON configuration across the launcher boundary."""
        return PoseStamped(**value) if isinstance(value, dict) else value

    def model_post_init(self, __context: object) -> None:
        """Validate canonical joint-name constraints."""
        assert_valid_joint_names(self.joint_names)
        if any(not name for name in self.joint_names):
            raise ValueError("RobotModelConfig.joint_names must contain non-empty names")
        if len(self.joint_names) != len(set(self.joint_names)):
            raise ValueError("RobotModelConfig contains duplicate canonical joint names")


class StaticObstacle(BaseConfig):
    """A fixed obstacle of the planning world, in the world frame.

    Attributes:
        name: Its unique name.
        shape: ``box`` (dimensions: x, y, z sizes), ``sphere`` (radius) or ``cylinder``
            (radius, height).
        position: Its centre (m).
        orientation: Its orientation, quaternion x, y, z, w.
        dimensions: Its size, as ``shape`` says.
        touch_links: Robot links allowed to touch it, e.g. an arm's base on the table.
    """

    name: str
    shape: Literal["box", "sphere", "cylinder"] = "box"
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    dimensions: tuple[float, ...]
    touch_links: tuple[str, ...] = ()

    def obstacle(self, frame_id: str) -> Obstacle:
        return Obstacle(
            name=self.name,
            obstacle_type=ObstacleType[self.shape.upper()],
            pose=PoseStamped(
                frame_id=frame_id, position=self.position, orientation=self.orientation
            ),
            dimensions=tuple(self.dimensions),
            touch_links=tuple(self.touch_links),
        )
