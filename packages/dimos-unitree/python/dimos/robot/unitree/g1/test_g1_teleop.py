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

"""Construction and objective tests for shared G1 WebXR teleoperation."""

from typing import Any, cast
import xml.etree.ElementTree as ET

import numpy as np
import pytest

pytest.importorskip("dimos.registry.imitation", reason="dimos-imitation is not installed")
pytest.importorskip("dimos.registry.manipulation", reason="dimos-manipulation is not installed")
pytest.importorskip("dimos.registry.teleop", reason="dimos-teleop is not installed")

from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.g1_groot_wbc_task.g1_groot_wbc_task import (
    g1_arms,
    g1_joints,
    g1_legs_waist,
)
from dimos.control.tasks.trajectory_task.trajectory_task import JOINT_TRAJECTORY_TASK_NAME
from dimos.control.teleop_coordinator import TeleopControlCoordinator
from dimos.core.coordination.blueprints import Blueprint
from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.collection.episode_monitor import (
    EpisodeMonitorModule,
    EpisodeMonitorModuleConfig,
)
from dimos.manipulation.planning.spec.validation import prepare_robot_model
from dimos.manipulation.visualization.viser.config import ViserVisualizationConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_teleop import (
    G1CollectionRecorder,
    G1ManipulationModule,
    unitree_g1_teleop,
)
from dimos.robot.unitree.g1.blueprints.primitive.unitree_g1_groot_wbc import (
    _G1_TELEOP_MODEL,
    _G1GrootCoordinator,
    unitree_g1_groot_wbc,
)
from dimos.robot.unitree.g1.manip_config import (
    G1_LEFT_ARM_JOINTS,
    G1_RIGHT_ARM_JOINTS,
    g1_manipulation_model_config,
)
from dimos.robot.unitree.g1.teleop_ik import G1PinkPoseTargetSolver
from dimos.teleop.webxr.extensions import VideoArmTeleopModule


def _module_kwargs(blueprint: Blueprint, module_type: type) -> dict[str, Any]:
    return next(atom.kwargs for atom in blueprint.blueprints if atom.module is module_type)


def _teleop_task() -> TaskConfig:
    coordinator = next(
        atom
        for atom in unitree_g1_groot_wbc.solidify().blueprints
        if issubclass(atom.module, TeleopControlCoordinator)
    )
    return cast(
        "TaskConfig",
        next(task for task in coordinator.kwargs["tasks"] if task.type == "teleop_ik"),
    )


def test_g1_blueprint_uses_shared_bimanual_teleop_task() -> None:
    task = _teleop_task()

    assert task.name == "teleop_g1"
    assert task.joint_names == g1_arms
    assert task.priority == 20
    assert task.params["robot_model"] is _G1_TELEOP_MODEL
    assert task.params["solver_type"] is G1PinkPoseTargetSolver
    assert task.params["bindings"] == [
        {"hand": "left", "target_frame": "left_rubber_hand"},
        {"hand": "right", "target_frame": "right_rubber_hand"},
    ]
    assert _G1_TELEOP_MODEL.base_link == "pelvis"
    assert _G1_TELEOP_MODEL.joint_names == g1_arms
    assert task.params["max_joint_velocity_rad_s"] == pytest.approx(np.deg2rad(120.0))


@pytest.mark.self_hosted
def test_g1_teleop_model_passes_planning_validation() -> None:
    """The coordinator prepares this model at start; missing limits raise here."""
    assert prepare_robot_model(_G1_TELEOP_MODEL).joint_space


def test_g1_blueprint_keeps_bounded_trajectory_path_below_teleop() -> None:
    coordinator = next(
        atom
        for atom in unitree_g1_groot_wbc.solidify().blueprints
        if issubclass(atom.module, TeleopControlCoordinator)
    )

    arm_tasks = [
        task for task in coordinator.kwargs["tasks"] if set(task.joint_names) & set(g1_arms)
    ]

    assert [(task.name, task.type, task.priority) for task in arm_tasks] == [
        (JOINT_TRAJECTORY_TASK_NAME, "trajectory", 10),
        ("teleop_g1", "teleop_ik", 20),
    ]


def test_g1_teleop_wires_arm_and_recording_streams_without_webxr_locomotion() -> None:
    teleop_kwargs = _module_kwargs(unitree_g1_teleop.solidify(), VideoArmTeleopModule)

    assert "task_names" not in teleop_kwargs
    assert (
        unitree_g1_teleop.solidify().remapping_map[
            (VideoArmTeleopModule.name, "left_controller_output")
        ]
        == "left_cartesian_command"
    )
    assert (
        unitree_g1_teleop.solidify().remapping_map[
            (VideoArmTeleopModule.name, "right_controller_output")
        ]
        == "right_cartesian_command"
    )
    assert (VideoArmTeleopModule.name, "cmd_vel") not in unitree_g1_teleop.solidify().remapping_map
    assert "left_cartesian_command" in G1CollectionRecorder.__annotations__
    assert "right_cartesian_command" in G1CollectionRecorder.__annotations__


def test_g1_teleop_excludes_navigation_and_legacy_visualization() -> None:
    module_names = {atom.module.__name__ for atom in unitree_g1_teleop.solidify().active_blueprints}

    assert module_names.isdisjoint(
        {
            "PointLio",
            "RayTracingVoxelMap",
            "VoxelGridMapper",
            "CostMapper",
            "ReplanningAStarPlanner",
            "MovementManager",
            "WebsocketVisModule",
            "RerunBridgeModule",
            "RerunWebSocketServer",
        }
    )


async def test_g1_collection_accepts_blueprint_config_and_records_without_world_poses(tmp_path):
    kwargs = _module_kwargs(unitree_g1_teleop.solidify(), G1CollectionRecorder)
    recorder = G1CollectionRecorder(**{**kwargs, "db_path": str(tmp_path / "session.db")})
    try:
        ports = recorder._data_ports()
        assert {name: port.type for name, port in ports.items()} == {
            "color_image": Image,
            "coordinator_joint_state": JointState,
            "status": String,
            "left_cartesian_command": PoseStamped,
            "right_cartesian_command": PoseStamped,
        }
        assert recorder.config.record_tf is False
        for name in ports:
            assert await recorder._resolve_pose(name, JointState(ts=1.0), 1.0) is None
    finally:
        recorder.stop()


def test_g1_collection_monitor_has_a_task_and_listens_to_the_buttons() -> None:
    [monitor] = [
        atom
        for atom in unitree_g1_teleop.solidify().active_blueprints
        if atom.module is EpisodeMonitorModule
    ]

    assert EpisodeMonitorModuleConfig(**monitor.kwargs).task.strip()
    assert ("teleop_buttons", "in") in [(s.name, s.direction) for s in monitor.streams]


@pytest.mark.self_hosted
def test_g1_manipulation_model_tracks_full_body_but_plans_only_arms() -> None:
    config = g1_manipulation_model_config()

    assert config.joint_names == g1_joints
    assert [group.name for group in config.planning_groups] == ["left_arm", "right_arm"]
    assert config.planning_groups[0].joint_names == G1_LEFT_ARM_JOINTS
    assert config.planning_groups[1].joint_names == G1_RIGHT_ARM_JOINTS

    root = ET.fromstring(config.model.load().xml)
    links = {link.get("name"): link for link in root.findall("link")}
    expected_leg_links = {
        f"{joint_name.partition('/')[2]}_link" for joint_name in g1_legs_waist[:12]
    }
    assert expected_leg_links <= links.keys()
    assert all(links[name].find("collision") is not None for name in expected_leg_links)


def test_g1_teleop_wires_manipulation_to_existing_coordinator() -> None:
    manipulation_kwargs = _module_kwargs(unitree_g1_teleop.solidify(), G1ManipulationModule)
    model = manipulation_kwargs["model"]

    assert manipulation_kwargs["instance_name"] == "G1Manipulation"
    assert model.joint_names == g1_joints
    assert [group.name for group in model.planning_groups] == ["left_arm", "right_arm"]
    assert manipulation_kwargs["visualization"] == ViserVisualizationConfig(host="0.0.0.0")
    assert (
        unitree_g1_teleop.solidify().remapping_map[("G1Manipulation", "_control_coordinator")]
        is _G1GrootCoordinator
    )


@pytest.fixture
def g1_json_recorder(tmp_path):
    recorder = G1CollectionRecorder(db_path=tmp_path / "recording.db")
    try:
        yield recorder
    finally:
        recorder.stop()


def test_g1_records_episode_source_time_without_parsing_other_string_streams(
    g1_json_recorder, mocker
):
    mocker.patch("dimos.memory.module.time.time", return_value=99.0)
    event = EpisodeStatus(
        ts=12.5, state="idle", episodes_saved=1, episodes_discarded=0, last_event="save"
    )
    assert g1_json_recorder._resolve_ts("status", String(event.to_json())) == 12.5
    assert g1_json_recorder._resolve_ts("another_status", String(event.to_json())) == 99.0
