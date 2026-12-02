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


from pathlib import Path

import numpy as np

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.imitation.collection.recorder import CollectionModuleConfig
from dimos.imitation.dataprep.core import resolve_field
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.dual_openyam.blueprints.learning_collection import (
    DUAL_OPENYAM_COLLECTION_JOINTS,
    dual_openyam_quest_collection,
)
from dimos.robot.manipulators.dual_openyam.blueprints.teleop import teleop_webxr_dual_openyam
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnectionConfig
from dimos.robot.manipulators.openyam.config import OPENYAM_POLICY_MODEL_URI

DUAL_OPENYAM_COLLECTION = next(
    atom.kwargs["recording_schema"]
    for atom in dual_openyam_quest_collection.solidify().active_blueprints
    if atom.name == "recorder"
)


def test_dual_profile_projects_canonical_joint_order_and_records_both_cameras():
    schema = DUAL_OPENYAM_COLLECTION
    message = JointState(
        name=list(reversed(DUAL_OPENYAM_COLLECTION_JOINTS)), position=list(reversed(range(14)))
    )
    np.testing.assert_array_equal(resolve_field(message, schema.action["action"]), np.arange(14))
    np.testing.assert_array_equal(
        resolve_field(message, schema.observation["observation.state"]), np.arange(14)
    )
    assert schema.action["action"].source_kind == "joint_position_updates"
    assert schema.observation["observation.state"].source_kind == "snapshot"
    assert {
        key: feature.stream
        for key, feature in schema.observation.items()
        if feature.dtype == "video"
    } == {
        "observation.images.left_wrist": "left_wrist_image",
        "observation.images.right_wrist": "right_wrist_image",
    }
    [recorder] = [
        atom
        for atom in dual_openyam_quest_collection.solidify().active_blueprints
        if atom.name == "recorder"
    ]
    # Every Module inherits tf; the profile recorder does not record that input.
    assert {
        port.name for port in recorder.streams if port.direction == "in" and port.name != "tf"
    } == {
        "left_wrist_image",
        "right_wrist_image",
        "coordinator_joint_state",
        "coordinator_joint_command",
        "status",
    }


def test_dual_collection_configures_both_cameras_and_buses_through_run(tmp_path):
    blueprint = dual_openyam_quest_collection.solidify()
    parsed = BlueprintConfigParser(blueprint).parse(
        [
            "--recorder.recording",
            str(tmp_path / "dual"),
            "--episodes.task",
            "fold towel",
            "--left-can-port",
            "follower_l",
            "--right-can-port",
            "follower_r",
            "--left-wrist.hardware.camera-index",
            "/dev/video2",
            "--right-wrist.hardware.camera-index",
            "/dev/video4",
        ],
        environ={},
    )
    cameras = [atom for atom in blueprint.active_blueprints if atom.module is WebcamModule]
    assert [camera.name for camera in cameras] == ["left_wrist", "right_wrist"]
    assert blueprint.remapping_map[("left_wrist", "color_image")] == "left_wrist_image"
    assert blueprint.remapping_map[("right_wrist", "color_image")] == "right_wrist_image"
    connection = parsed.module_kwargs("dualopenyamconnection")
    effective = DualOpenYamConnectionConfig.model_validate(connection)
    assert effective.use_rl_policy is True
    assert effective.model_uri == OPENYAM_POLICY_MODEL_URI
    coordinator = parsed.module_kwargs("ControlCoordinator")
    teleop = [task for task in coordinator["tasks"] if task["type"] == "teleop_ik"]
    assert len(teleop) == 2
    assert all(not task["params"].get("direct_pose", False) for task in teleop)
    assert connection["left_can_port"] == "follower_l"
    assert connection["right_can_port"] == "follower_r"
    assert parsed.module_configs["left_wrist"]["hardware"]["camera_index"] == "/dev/video2"
    assert parsed.module_configs["right_wrist"]["hardware"]["camera_index"] == "/dev/video4"


def test_dual_collection_cli_round_trips_default_mcap_store(tmp_path: Path) -> None:
    recording = tmp_path / "dual"
    parsed = BlueprintConfigParser(dual_openyam_quest_collection.solidify()).parse(
        [
            "--left-can-port",
            "follower_l",
            "--right-can-port",
            "follower_r",
            "--left-wrist.hardware.camera-index",
            "0",
            "--right-wrist.hardware.camera-index",
            "1",
            "--task",
            "pick_and_place",
            "--recording",
            str(recording),
        ],
        environ={},
    )
    config = CollectionModuleConfig(**parsed.module_kwargs("recorder"))
    assert config.store.kind == "mcap"
    assert config.store.path == str(recording / "recording.mcap")


def test_collection_exposes_inherited_viser_without_changing_teleop(tmp_path, mocker):
    download = mocker.patch(
        "dimos.utils.data.get_data", side_effect=AssertionError("Config must not download models")
    )
    can_ports = ["--left-can-port", "follower_l", "--right-can-port", "follower_r"]
    args = [
        "--recorder.recording",
        str(tmp_path / "dual"),
        "--episodes.task",
        "fold towel",
        *can_ports,
    ]
    parser = BlueprintConfigParser(dual_openyam_quest_collection.solidify())
    collection = parser.parse(args, environ={}).module_kwargs("manipulationmodule")
    teleop = (
        BlueprintConfigParser(teleop_webxr_dual_openyam.solidify())
        .parse(can_ports, environ={})
        .module_kwargs("manipulationmodule")
    )

    assert collection["visualization"]["host"] == "0.0.0.0"
    assert teleop["visualization"]["host"] == "127.0.0.1"
    assert collection["visualization"] == {**teleop["visualization"], "host": "0.0.0.0"}
    assert collection["kinematics"] == teleop["kinematics"]
    [collection_module] = [
        atom
        for atom in dual_openyam_quest_collection.solidify().active_blueprints
        if atom.module is ManipulationModule
    ]
    [teleop_module] = [
        atom
        for atom in teleop_webxr_dual_openyam.solidify().active_blueprints
        if atom.module is ManipulationModule
    ]
    # Check inheritance without resolving the copied lazy model paths.
    assert collection_module.kwargs["model"] is teleop_module.kwargs["model"]

    restricted = parser.parse(
        [*args, "--manipulationmodule.visualization.host", "127.0.0.1"], environ={}
    ).module_kwargs("manipulationmodule")
    assert restricted["visualization"] == teleop["visualization"]
    download.assert_not_called()
