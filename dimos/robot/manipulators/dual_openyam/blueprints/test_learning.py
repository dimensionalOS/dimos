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
import pytest

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.global_config import global_config
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.imitation.dataprep.core import resolve_field
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.protocol.tf.static_tf_publisher import StaticTfPublisher
from dimos.robot.manipulators.damiao.mujoco_sim import DamiaoMujocoSim
from dimos.robot.manipulators.dual_openyam.blueprints.learning_collection import (
    DUAL_OPENYAM_COLLECTION_JOINTS,
    build_dual_openyam_quest_collection,
    dual_openyam_quest_collection,
)
from dimos.robot.manipulators.dual_openyam.blueprints.teleop import teleop_webxr_dual_openyam
from dimos.robot.manipulators.dual_openyam.overhead_camera_tf import OverheadCameraTf
from dimos.teleop.webxr.headset_feed import HeadsetFeedModule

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


def test_overhead_cloud_goes_to_the_headset_in_the_world_frame():
    blueprint = dual_openyam_quest_collection.solidify()
    atoms = {atom.name: atom for atom in blueprint.active_blueprints}
    overhead = atoms["overhead_camera"].kwargs
    assert overhead["enable_pointcloud"] is True
    assert overhead["align_depth_to_color"] is True
    assert overhead["enable_depth"] is False
    assert (overhead["pointcloud_fps"], overhead["pointcloud_decimation"]) == (5.0, 4)
    assert overhead["depth_trunc_m"] == 1.0
    for wrist in ("left_wrist_camera", "right_wrist_camera"):
        assert "enable_pointcloud" not in atoms[wrist].kwargs
        assert atoms[wrist].kwargs["enable_depth"] is False
    assert atoms["overhead_camera_tf"].module is OverheadCameraTf
    feed = atoms["overhead_cloud"]
    assert feed.module is HeadsetFeedModule
    assert feed.kwargs == {
        "instance_name": "overhead_cloud",
        "accumulate": False,
        "cloud_hz": 5.0,
        "cloud_voxel_m": 0.0075,
    }
    remaps = blueprint.remapping_map
    assert remaps[("overhead_camera", "pointcloud")] == "overhead_pointcloud"
    assert remaps[("overhead_camera", "depth_image")] == "overhead_depth_image"
    assert remaps[("overhead_cloud", "pointcloud")] == "overhead_pointcloud"
    assert remaps[("overhead_cloud", "vr_cloud")] == "scene_pointcloud"
    assert ("overhead_cloud", "color_image") not in remaps
    color_sources = [
        atom.name
        for atom in blueprint.active_blueprints
        for port in atom.streams
        if port.direction == "out"
        and remaps.get((atom.name, port.name), port.name) == "color_image"
    ]
    assert color_sources == []


def test_the_recorder_takes_no_cloud_or_depth():
    [recorder] = [
        atom
        for atom in dual_openyam_quest_collection.solidify().active_blueprints
        if atom.name == "recorder"
    ]
    inputs = [port for port in recorder.streams if port.direction == "in"]
    recorded = {
        feature.stream
        for feature in (
            *DUAL_OPENYAM_COLLECTION.observation.values(),
            *DUAL_OPENYAM_COLLECTION.action.values(),
        )
    }

    assert not any(port.type is PointCloud2 for port in inputs)
    for name in [*(port.name for port in inputs), *recorded]:
        assert "pointcloud" not in name
        assert "depth" not in name


@pytest.mark.self_hosted
def test_simulation_keeps_its_own_scene_cloud_and_drops_the_overhead_one(mocker):
    mocker.patch.object(global_config, "simulation", "mujoco")
    blueprint = build_dual_openyam_quest_collection().solidify()

    modules = [atom.module for atom in blueprint.active_blueprints]
    assert not any(
        issubclass(module, (RealSenseCamera, HeadsetFeedModule, StaticTfPublisher))
        for module in modules
    )
    [sim] = [atom for atom in blueprint.active_blueprints if atom.module is DamiaoMujocoSim]
    assert blueprint.remapping_map[(sim.name, "pointcloud")] == "scene_pointcloud"
