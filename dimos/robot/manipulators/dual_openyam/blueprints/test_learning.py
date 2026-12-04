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


import re
import sys

import numpy as np

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.module_coordinator import resolve_module_refs
from dimos.core.native_module import NativeModule
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.imitation.collection.episode_monitor import EpisodeMonitorModuleConfig
from dimos.imitation.collection.recorder import CollectionModuleConfig
from dimos.imitation.dataprep.core import resolve_field
from dimos.imitation.dataprep.formats.lerobot.features import canonical_feature_names
from dimos.imitation.dataprep.schema import RecordingSchema
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.dual_openyam.blueprints.learning_collection import (
    DUAL_OPENYAM_COLLECTION_JOINTS,
    dual_openyam_quest_collection,
)
from dimos.robot.manipulators.dual_openyam.blueprints.teleop import teleop_webxr_dual_openyam
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnectionConfig
from dimos.robot.manipulators.openyam.config import OPENYAM_POLICY_MODEL_URI
from dimos.teleop.webxr.extensions import ArmTeleopModule
from dimos.teleop.webxr.module import WebXRTeleopConfig

DUAL_OPENYAM_COLLECTION = next(
    atom.kwargs["recording_schema"]
    for atom in dual_openyam_quest_collection.solidify().active_blueprints
    if atom.name == "recorder"
)


def test_dual_profile_projects_canonical_joint_order_and_records_three_cameras():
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
    assert schema.action["action"].shape == schema.observation["observation.state"].shape == (14,)
    assert schema.sync.anchor == "observation.images.left_wrist"
    assert {
        key: feature.stream
        for key, feature in schema.observation.items()
        if feature.dtype == "video"
    } == {
        "observation.images.left_wrist": "left_wrist_image",
        "observation.images.right_wrist": "right_wrist_image",
        "observation.images.overhead": "overhead_image",
    }
    overhead = schema.observation["observation.images.overhead"]
    assert (overhead.field, overhead.shape, overhead.source_kind) == (
        "data",
        (480, 640, 3),
        "snapshot",
    )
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
        "overhead_image",
        "coordinator_joint_state",
        "policy_joint_command",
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
            "--left-wrist.hardware.camera-index",
            "/dev/video16",
            "--right-wrist.hardware.camera-index",
            "/dev/video10",
            "--overhead.hardware.camera-index",
            "/dev/video4",
        ],
        environ={},
    )
    cameras = [atom for atom in blueprint.active_blueprints if atom.module is WebcamModule]
    assert [camera.name for camera in cameras] == ["left_wrist", "right_wrist", "overhead"]
    assert [camera.kwargs["hardware"].camera_index for camera in cameras] == [0, 1, 4]
    for camera in cameras:
        name = camera.name
        stream = f"{name}_image"
        assert {
            (atom.name, port.direction)
            for atom in blueprint.active_blueprints
            for port in atom.streams
            if port.type is Image
            and blueprint.remapping_map.get((atom.name, port.name), port.name) == stream
        } == {(name, "out"), ("recorder", "in")}
        assert blueprint.remapping_map[(name, "camera_info")] == f"{name}_camera_info"
        assert blueprint.remapping_map[(name, "tf")] == f"{name}_tf"
        assert camera.kwargs["frame_id"] == f"{name}_camera_link"
        hardware = parsed.module_configs[name]["hardware"]
        assert (hardware["width"], hardware["height"], hardware["fps"]) == (640, 480, 30)
        assert hardware["frame_id_prefix"] == stream
    connection = parsed.module_kwargs("dualopenyamconnection")
    effective = DualOpenYamConnectionConfig.model_validate(connection)
    assert effective.use_rl_policy is True
    assert effective.model_uri == OPENYAM_POLICY_MODEL_URI
    coordinator = parsed.module_kwargs("ControlCoordinator")
    teleop = [task for task in coordinator["tasks"] if task["type"] == "teleop_ik"]
    assert len(teleop) == 2
    assert {task["name"]: task["stream_bind"] for task in teleop} == {
        "teleop_dual_openyam_left": {"right_cartesian_command": None},
        "teleop_dual_openyam_right": {"left_cartesian_command": None},
    }
    assert effective.require_pose_policy
    for side, task in zip(("left", "right"), teleop, strict=True):
        pose_port = f"{side}_ee_pose_command"
        assert task["params"]["output_mode"] == "pose"
        assert task["params"]["bindings"] == [{"hand": side, "target_frame": "arm_tcp"}]
        assert task["params"]["timeout"] == 0.25
        assert all(
            any(port.name == pose_port and port.direction == direction for port in atom.streams)
            for name, direction in (("ControlCoordinator", "out"), ("dualopenyamconnection", "in"))
            for atom in blueprint.active_blueprints
            if atom.name == name
        )
    assert any(task["name"] == "operator_hold" for task in coordinator["tasks"])
    assert connection["left_can_port"] == "follower_l"
    assert connection["right_can_port"] == "follower_r"
    assert parsed.module_configs["left_wrist"]["hardware"]["camera_index"] == "/dev/video16"
    assert parsed.module_configs["right_wrist"]["hardware"]["camera_index"] == "/dev/video10"
    assert parsed.module_configs["overhead"]["hardware"]["camera_index"] == "/dev/video4"


def test_dual_collection_reserves_y_for_home_and_a_b_for_recording() -> None:
    blueprint = dual_openyam_quest_collection.solidify()
    webxr = next(atom for atom in blueprint.active_blueprints if atom.module is ArmTeleopModule)
    episodes = next(atom for atom in blueprint.active_blueprints if atom.name == "episodes")
    teleop = WebXRTeleopConfig(**webxr.kwargs)
    monitor = EpisodeMonitorModuleConfig(task="fold towel", **episodes.kwargs)
    assert teleop.home_button == "Y"
    assert teleop.zero_button is None
    assert monitor.button_map == {"toggle": "B", "discard": "A"}
    assert resolve_module_refs(blueprint)[webxr.name, "_manipulation"] == "manipulationmodule"


def test_dual_collection_cli_round_trips_default_mcap_store(tmp_path, monkeypatch) -> None:
    monkeypatch.setenv("HOME", str(tmp_path))
    parser = BlueprintConfigParser(dual_openyam_quest_collection.solidify())
    args = [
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
    ]
    root = tmp_path / ".dimos" / "recordings"
    defaults = parser.parse(args, environ={}).module_kwargs("recorder")
    recording = defaults["recording"]
    assert recording.parent == root
    assert re.fullmatch(r"recording-\d{8}-\d{6}", recording.name)
    assert defaults["store"]["kind"] == "mcap"
    config = CollectionModuleConfig(**defaults)
    assert config.store.path == str(recording / "recording.mcap")
    assert config.store.attachments[0].path == str(recording / "schema.json")
    assert not root.exists()

    explicit_path = tmp_path / "dual"
    explicit = parser.parse([*args, "--recording", str(explicit_path)], environ={})
    config = CollectionModuleConfig(**explicit.module_kwargs("recorder"))
    assert config.recording == explicit_path
    assert config.store.path == str(explicit_path / "recording.mcap")


def test_dual_collection_saves_three_video_streams_in_mcap_schema(tmp_path, mocker):
    blueprint = dual_openyam_quest_collection.solidify()
    atom = next(atom for atom in blueprint.active_blueprints if atom.name == "recorder")
    directory = tmp_path / "dual"
    # Exercise recorder setup without opening cameras or starting native capture.
    start = mocker.patch.object(NativeModule, "start")
    recorder = atom.module(
        **atom.kwargs,
        recording=directory,
        source_dir=None,
        build_command=None,
        executable=sys.executable,
    )
    try:
        for port, _ in recorder.recording_inputs:
            getattr(recorder, port).transport = mocker.MagicMock(channel=f"dimos/{port}")
        recorder.build()
        schema = RecordingSchema.model_validate_json((directory / "schema.json").read_text())
        assert schema.payload == "recording.mcap"
        start.assert_not_called()
        recorder.start()
        start.assert_called_once_with()
        assert {stream.name for stream in recorder.config.streams if stream.codec == "jpeg"} == {
            "left_wrist_image",
            "right_wrist_image",
            "overhead_image",
        }
        assert {key: feature.stream for key, feature in schema.observation.items()} == {
            "observation.images.left_wrist": "left_wrist_image",
            "observation.images.right_wrist": "right_wrist_image",
            "observation.images.overhead": "overhead_image",
            "observation.state": "coordinator_joint_state",
        }
        assert canonical_feature_names(
            {key: feature.dtype for key, feature in schema.observation.items()}, schema.action
        ) == {
            "observation.images.left_wrist": "observation.images.left_wrist",
            "observation.images.right_wrist": "observation.images.right_wrist",
            "observation.images.overhead": "observation.images.overhead",
            "observation.state": "observation.state",
            "action": "action",
        }
    finally:
        recorder.stop()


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
