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


import numpy as np

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.imitation.dataprep.core import resolve_field
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.dual_openyam.blueprints.learning_collection import (
    DUAL_OPENYAM_COLLECTION_JOINTS,
    dual_openyam_quest_collection,
)
from dimos.robot.manipulators.dual_openyam.blueprints.teleop import teleop_webxr_dual_openyam

DUAL_OPENYAM_COLLECTION = next(
    atom.kwargs["recording_schema"]
    for atom in dual_openyam_quest_collection.solidify().active_blueprints
    if atom.name == "recorder"
)


def test_dual_profile_projects_canonical_joint_order_and_records_the_three_d405s():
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
        "observation.images.overhead": "overhead_color_image",
        "observation.images.left_wrist": "left_wrist_color_image",
        "observation.images.right_wrist": "right_wrist_color_image",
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
        "overhead_color_image",
        "left_wrist_color_image",
        "right_wrist_color_image",
        "coordinator_joint_state",
        "coordinator_joint_command",
        "status",
    }


def test_dual_collection_configures_three_cameras_and_buses_through_run(tmp_path):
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
            "--overhead-camera.serial-number",
            "230322272156",
            "--left-wrist-camera.serial-number",
            "260322272983",
            "--right-wrist-camera.serial-number",
            "260322276650",
        ],
        environ={},
    )
    cameras = [atom for atom in blueprint.active_blueprints if atom.module is RealSenseCamera]
    assert [camera.name for camera in cameras] == [
        "overhead_camera",
        "left_wrist_camera",
        "right_wrist_camera",
    ]
    for name in ("overhead", "left_wrist", "right_wrist"):
        assert blueprint.remapping_map[(f"{name}_camera", "color_image")] == f"{name}_color_image"
    connection = parsed.module_kwargs("dualopenyamconnection")
    assert connection["left_can_port"] == "follower_l"
    assert connection["right_can_port"] == "follower_r"
    assert parsed.module_configs["overhead_camera"]["serial_number"] == "230322272156"
    assert parsed.module_configs["left_wrist_camera"]["serial_number"] == "260322272983"
    assert parsed.module_configs["right_wrist_camera"]["serial_number"] == "260322276650"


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
