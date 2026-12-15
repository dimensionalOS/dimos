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


from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.teleop_ik_task.teleop_ik_task import TeleopIKTask, create_task
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.visualization.viser.config import ViserVisualizationConfig
from dimos.robot.manipulators.damiao.damiao_blueprint import DamiaoTeleopCoordinator
from dimos.robot.manipulators.dual_openyam.blueprints.teleop import (
    build_dual_openyam_webxr,
    teleop_webxr_dual_openyam,
)
from dimos.robot.manipulators.dual_openyam.config import dual_openyam_arm_joints


def test_visualization_configuration_preserves_teleop_composition(mocker):
    download = mocker.patch(
        "dimos.utils.data.get_data", side_effect=AssertionError("Config must not download models")
    )
    base = teleop_webxr_dual_openyam.solidify()
    configured = build_dual_openyam_webxr(
        visualization=ViserVisualizationConfig(host="0.0.0.0")
    ).solidify()

    assert configured.remapping_map == base.remapping_map
    assert [atom.module for atom in configured.blueprints] == [
        atom.module for atom in base.blueprints
    ]
    [original] = [atom for atom in base.blueprints if atom.module is ManipulationModule]
    [updated] = [atom for atom in configured.blueprints if atom.module is ManipulationModule]
    assert original.name == updated.name
    assert original.kwargs["visualization"].host == "127.0.0.1"
    assert updated.kwargs == {
        **original.kwargs,
        "visualization": ViserVisualizationConfig(host="0.0.0.0"),
    }
    assert [
        (atom.name, atom.kwargs)
        for atom in configured.blueprints
        if atom.module is not ManipulationModule
    ] == [
        (atom.name, atom.kwargs)
        for atom in base.blueprints
        if atom.module is not ManipulationModule
    ]

    parsed = BlueprintConfigParser(configured).parse(
        [
            "--manipulationmodule.visualization.host",
            "127.0.0.1",
            "--left-can-port",
            "left",
            "--right-can-port",
            "right",
        ],
        environ={},
    )
    assert parsed.module_kwargs(updated.name)["visualization"]["host"] == "127.0.0.1"
    download.assert_not_called()


def test_each_arm_follows_the_hand_at_half_its_move_and_two_rad_s(mocker):
    mocker.patch(
        "dimos.control.tasks.pose_target_ik.PinkPoseTargetSolver.__init__", return_value=None
    )
    [coordinator] = [
        atom
        for atom in teleop_webxr_dual_openyam.solidify().blueprints
        if atom.module is DamiaoTeleopCoordinator
    ]
    tasks = {
        config.name: config
        for config in coordinator.kwargs["tasks"]
        if isinstance(config, TaskConfig) and config.type == "teleop_ik"
    }
    assert set(tasks) == {"teleop_dual_openyam_left", "teleop_dual_openyam_right"}
    for side in ("left", "right"):
        task = create_task(tasks[f"teleop_dual_openyam_{side}"])
        assert isinstance(task, TeleopIKTask)
        assert task._teleop_config.position_scale == 0.5
        assert task._teleop_config.rotation_scale == 0.6
        assert task._config.joint_command_filter_cutoff_hz == 8.0
        assert task._config.max_command_tracking_error_deg == 5.0
        assert task._config.max_joint_velocity_rad_s == 2.0
        assert task._config.joint_velocity_limits_rad_s == {
            f"arm/{name}": 2.0 for name in dual_openyam_arm_joints(side)
        }
