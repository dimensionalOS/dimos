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

from __future__ import annotations

from pathlib import Path

from pydantic import ValidationError
import pytest

from dimos.manipulation.manipulation_module import ManipulationModuleConfig
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.manipulation.planning.spec.models import (
    Obstacle,
    VisualizationSession,
    VisualizationStateFrame,
)
from dimos.manipulation.planning.spec.protocols import VisualizationSpec
from dimos.manipulation.visualization.config import NoManipulationVisualizationConfig
from dimos.manipulation.visualization.factory import create_manipulation_visualization
from dimos.manipulation.visualization.viser.config import ViserVisualizationConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.robot.assets.model import RobotModel


class FakeVisualization:
    def initialize(self, session: VisualizationSession) -> None:
        return None

    def get_visualization_url(self) -> str | None:
        return None

    def update_state(self, frame: VisualizationStateFrame) -> None:
        return None

    def animate_trajectory(
        self, trajectory: JointTrajectory, duration: float | None = None
    ) -> None:
        return None

    def cancel_preview_animation(self) -> None:
        return None

    def close(self) -> None:
        return None

    def add_vis_obstacle(self, obstacle_id: str, obstacle: Obstacle) -> None:
        return None

    def update_vis_obstacle(self, obstacle: Obstacle) -> None:
        return None

    def update_vis_obstacle_pose(self, obstacle_id: str, pose: PoseStamped) -> None:
        return None

    def remove_vis_obstacle(self, obstacle_id: str) -> None:
        return None

    def clear_vis_obstacles(self) -> None:
        return None

    def show_grasp_proposals(self, candidates):
        return None


def _model_config() -> RobotModelConfig:
    return RobotModelConfig(
        model=RobotModel.from_file(Path("fake.urdf")),
        base_pose=PoseStamped(),
        joint_names=["joint1"],
        planning_groups=[
            PlanningGroupDefinition(
                name="manipulator",
                joint_names=("joint1",),
                base_link="base_link",
                tip_link="ee_link",
            )
        ],
    )


def test_config_defaults_to_no_visualization() -> None:
    config = ManipulationModuleConfig(model=_model_config())

    assert isinstance(config.visualization, NoManipulationVisualizationConfig)
    assert config.visualization.requires_world_visualization is False


def test_config_rejects_unknown_visualization_backend() -> None:
    with pytest.raises(ValidationError, match="visualization"):
        ManipulationModuleConfig.model_validate(
            {"model": _model_config(), "visualization": {"backend": "bad"}}
        )


def test_config_validates_viser_visualization() -> None:
    config = ManipulationModuleConfig.model_validate(
        {
            "model": _model_config(),
            "visualization": {
                "backend": "viser",
                "visualization_host": "0.0.0.0",
                "visualization_port": "8096",
                "viser_panel_enabled": "false",
            },
        },
    )

    assert isinstance(config.visualization, ViserVisualizationConfig)
    assert config.visualization.host == "0.0.0.0"
    assert config.visualization.port == 8096
    assert config.visualization.panel_enabled is False


def test_create_visualization_none_returns_none() -> None:
    assert create_manipulation_visualization(NoManipulationVisualizationConfig()) is None


def test_create_viser_visualization_has_group_preview_protocol() -> None:
    pytest.importorskip("viser")

    visualization = create_manipulation_visualization(ViserVisualizationConfig())

    assert isinstance(visualization, VisualizationSpec)
    assert isinstance(FakeVisualization(), VisualizationSpec)
