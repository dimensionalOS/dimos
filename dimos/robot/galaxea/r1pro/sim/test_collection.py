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

import pytest

from dimos.core.coordination.blueprint_config.fields import validate_module_config
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.module_coordinator import resolve_module_refs
from dimos.core.global_config import GlobalConfig
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.robot.assets.model import UsdModel
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_joylo import r1pro_openarm_joylo_sim2
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_joylo_desktop import (
    make_joylo_desktop,
    r1pro_openarm_joylo_real,
)
from dimos.robot.galaxea.r1pro.collection import CAMERAS
from dimos.robot.galaxea.r1pro.sim.config import JOINTS
from dimos.robot.galaxea.r1pro.sim.office import SCENE as OFFICE_SCENE
from dimos.robot.galaxea.r1pro.test_collection import _publishers, _solid
from dimos.robot.usd_manager import UsdManagerConfig
from dimos.sim2.scenes.compose import blueprint_robot

SIMULATION = {
    "simtfmodule",
    "simmodule",
    "simjointencodermodule",
    "r1prosimcontrol",
    "r1prosimconnection",
    "head_left_color_camera",
    "head_right_color_camera",
    "wrist_left_color_camera",
    "wrist_right_color_camera",
    "video_render",
    "head_left_depth_camera",
    "wrist_left_depth_camera",
    "wrist_right_depth_camera",
    "camerarendermodule",
}


HARDWARE = {
    "r1proconnection",
    "headleftcamera",
    "headrightcamera",
    "headcamerainfo",
    "r1spatialsensors",
    "wrist_left",
    "wrist_right",
    "r1proexternalcamera",
}


def test_simulation_is_the_hardware_stack_on_a_simulated_robot():
    real, sim = _solid(make_joylo_desktop(recording=True)), _solid(r1pro_openarm_joylo_sim2)
    hardware = {atom.name: atom for atom in _solid(real).active_blueprints}
    simulated = {atom.name: atom for atom in _solid(sim).active_blueprints}
    assert set(hardware) - set(simulated) == HARDWARE
    assert set(simulated) - set(hardware) == SIMULATION
    shared = set(hardware) & set(simulated)
    for name in shared:
        assert hardware[name].module is simulated[name].module, name

    # One dataset contract, with hardware wrist resolution declared explicitly
    # and the operator's external camera retained as an auxiliary raw stream.
    recorder = simulated["recorder"]
    assert hardware["recorder"].kwargs["input_types"] == {
        **recorder.kwargs["input_types"],
        "external_color": CompressedImage,
    }
    real_schema = hardware["recorder"].kwargs["recording_schema"].model_dump()
    sim_schema = recorder.kwargs["recording_schema"].model_dump()
    for side in ("left", "right"):
        feature = f"observation.images.{side}_wrist"
        assert real_schema["observation"][feature]["shape"] == (480, 640, 3)
        assert sim_schema["observation"][feature]["shape"] == (720, 1280, 3)
        real_schema["observation"][feature]["shape"] = (720, 1280, 3)
    assert real_schema["metadata"]["extra_streams"] == ["external_color"]
    real_schema["metadata"]["extra_streams"] = []
    assert real_schema == sim_schema
    assert _publishers(real, "external_color", CompressedImage) == ["r1proexternalcamera"]
    for port in recorder.streams:
        if port.name not in {*recorder.kwargs["input_types"], "status"}:
            continue
        assert len(_publishers(sim, port.name, port.type)) == 1, port.name
        assert len(_publishers(real, port.name, port.type)) == 1, port.name

    # One control contract: the same coordinator tasks on the same joints, the
    # same module references, and every shared module on the same streams.
    def tasks(atom):
        return [(t.name, t.type, tuple(t.joint_names), t.priority) for t in atom.kwargs["tasks"]]

    assert tasks(simulated["ControlCoordinator"]) == tasks(hardware["ControlCoordinator"])
    assert resolve_module_refs(sim) == resolve_module_refs(real)
    for name in shared - {"usdmanager"}:  # It serves a scene here and a robot model there.
        for blueprint, atom in ((real, hardware[name]), (sim, simulated[name])):
            assert {
                (s.direction, blueprint.remapping_map.get((name, s.name), s.name), s.type)
                for s in atom.streams
                if s.name != "external_color"
            } == {
                (s.direction, real.remapping_map.get((name, s.name), s.name), s.type)
                for s in hardware[name].streams
                if s.name != "external_color"
            }, name

    # One camera contract: the same streams by name and type, each with one writer.
    # A camera has one color stream, its own, and its depth has that camera's name.
    def outputs(blueprint, names):
        return {
            (blueprint.remapping_map.get((atom.name, s.name), s.name), s.type)
            for atom in _solid(blueprint).active_blueprints
            if atom.name in names
            for s in atom.streams
            if s.direction == "out" and s.name != "tf"
        }

    video = {
        f"{camera}_color" for camera in ("head_left", "head_right", "wrist_left", "wrist_right")
    }
    assert {stream for stream, _ in CAMERAS.values()} <= video
    cameras = outputs(sim, {name for name in SIMULATION if name.endswith("_camera")})
    assert cameras == outputs(
        real, {"headleftcamera", "headrightcamera", "headcamerainfo", "r1spatialsensors"}
    ) | {(f"wrist_{side}_color", CompressedImage) for side in ("left", "right")}
    assert {name for name, kind in cameras if kind is CompressedImage} == video
    for name, kind in cameras:
        assert len(_publishers(sim, name, kind)) == 1, name
        if kind is CompressedImage:
            assert len(_publishers(real, name, kind)) == 1, name
            assert sim.transport_map[name, kind] == real.transport_map[name, kind]
    # Only the simulation starts with no leader arms attached.
    assert simulated["r1proleaderconnection"].kwargs["required"] is False
    assert "required" not in hardware["r1proleaderconnection"].kwargs


def test_a_launch_option_puts_the_simulation_in_another_scene(tmp_path):
    scene = tmp_path / "kitchen" / "scene.usda"
    parsed = BlueprintConfigParser(_solid(r1pro_openarm_joylo_sim2)).parse(
        [
            f"--usdmanager.model={scene}",
            f"--recorder.recording={tmp_path / 'take'}",
            "--episodes.task=pick up the bottle",
        ],
        environ={},
    )
    kwargs = parsed.module_kwargs("usdmanager")
    config = UsdManagerConfig(**kwargs)
    assert isinstance(config.model, UsdModel)
    assert config.model.source_path == scene
    # Nothing else about the scene manager changes with the scene.
    assert config.publish_joint_tf is False


def test_the_simulation_names_its_scene_and_joints_for_another_environment():
    scene, joints = blueprint_robot(r1pro_openarm_joylo_sim2)
    assert scene.source_path == OFFICE_SCENE
    assert joints == JOINTS
    with pytest.raises(ValueError, match="not a sim2 blueprint"):
        blueprint_robot(r1pro_openarm_joylo_real)


def test_simulation_tracking_defaults_are_independent_of_hardware(tmp_path):
    blueprint = _solid(r1pro_openarm_joylo_sim2)
    parsed = BlueprintConfigParser(blueprint).parse(
        ["--recorder.recording", str(tmp_path / "take"), "--episodes.task", "move the tote"],
        environ={},
    )
    atoms = {atom.name: atom for atom in blueprint.active_blueprints}
    config = validate_module_config(
        atoms["ControlCoordinator"], parsed.module_kwargs("ControlCoordinator"), GlobalConfig()
    )
    assert (config.motion_limits["arm_rate"].rate, config.motion_limits["arm_rate"].ceiling) == (
        1.5,
        1.5,
    )
    assert (
        config.motion_limits["torso_rate"].rate,
        config.motion_limits["torso_rate"].ceiling,
    ) == (0.5, 0.5)
    assert parsed.module_kwargs("r1proleaderconnection")["filter_cutoff_hz"] is None
