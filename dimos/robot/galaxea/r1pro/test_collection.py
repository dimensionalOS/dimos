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

"""R1 episode capture -> validated data -> training action layout."""

import h5py
import numpy as np
import pytest

from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.fields import validate_module_config
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.module_coordinator import resolve_module_refs
from dimos.core.global_config import GlobalConfig
from dimos.imitation.dataprep.build import inspect_recording, run_dataprep
from dimos.imitation.dataprep.schema import OutputConfig, RecordingSchema
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.robot.assets.model import UsdModel
from dimos.robot.galaxea.r1pro._collection_test_fakes import write_collection
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_joylo import r1pro_openarm_joylo_sim2
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_joylo_desktop import (
    make_joylo_desktop,
    r1pro_openarm_joylo_collect,
    r1pro_openarm_joylo_real,
)
from dimos.robot.galaxea.r1pro.collection import CAMERAS, r1pro_collection
from dimos.robot.galaxea.r1pro.sim.config import JOINTS
from dimos.robot.galaxea.r1pro.sim.office import SCENE as OFFICE_SCENE
from dimos.robot.usd_manager import UsdManagerConfig
from dimos.sim2.scenes.compose import blueprint_robot

# Physical devices absent from simulation. Both use the same control and dataset contract.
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


def _solid(blueprint):  # type: ignore[no-untyped-def]
    """autoconnect() gives a MetaBlueprint; its atoms exist once it is solidified."""
    return blueprint.solidify() if hasattr(blueprint, "solidify") else blueprint


def _publishers(blueprint, name, kind):
    """The modules that write one stream, after remapping."""
    blueprint = _solid(blueprint)
    return [
        atom.name
        for atom in _solid(blueprint).active_blueprints
        for output in atom.streams
        if output.direction == "out"
        and output.type is kind
        and blueprint.remapping_map.get((atom.name, output.name), output.name) == name
    ]


def test_recording_exports_measured_state_compressed_cameras_and_causal_actions(tmp_path):
    directory = write_collection(tmp_path / "recording")
    schema = RecordingSchema.read(directory)
    config = schema.dataprep_config(
        directory, OutputConfig(format="hdf5", path=tmp_path / "dataset")
    )
    report = inspect_recording(directory / schema.payload, config=config)
    assert len(report["incomplete_episodes"]) == 1
    assert report["quality"][0]["valid"]
    dataset = run_dataprep(config)
    with h5py.File(dataset) as file:
        assert len(file["episodes"]) == 1  # Discarded and interrupted takes excluded.
        episode = file["episodes/episode_000000"]
        actions = episode["action/action"][:]
        # 0.4 s at the cameras' 30 Hz: one row for each head frame.
        assert actions.shape == (13, 23)
        np.testing.assert_allclose(actions[:, :20], 0.5)
        np.testing.assert_allclose(actions[:, 20], [0.2] * 3 + [0.4] * 10)
        np.testing.assert_allclose(episode["observation/observation.state"][0], np.arange(20) / 100)
        for camera, (_, shape) in CAMERAS.items():
            assert episode[f"observation/observation.images.{camera}"].shape == (13, *shape)


@pytest.mark.parametrize("fault", ["camera", "stale_commands"])
def test_incomplete_sources_cannot_silently_become_training_data(tmp_path, fault):
    directory = write_collection(
        tmp_path / "recording",
        missing_camera="left_wrist" if fault == "camera" else None,
        stale_commands=fault == "stale_commands",
    )
    schema = RecordingSchema.read(directory)
    config = schema.dataprep_config(
        directory, OutputConfig(format="hdf5", path=tmp_path / "dataset")
    )
    with pytest.raises(RuntimeError, match="failed dataset validation"):
        run_dataprep(config)
    assert not (tmp_path / "dataset.hdf5").exists()


def test_collection_contract_has_explicit_selection_and_rpc_episode_controls():
    graph = r1pro_collection(cameras=("head", "right_wrist"))
    recorder, episodes = _solid(graph).active_blueprints
    assert recorder.name == "recorder"
    assert episodes.name == "episodes"
    assert episodes.kwargs["button_map"] == {}
    assert "left_wrist" not in recorder.kwargs["input_types"]
    assert "motion_settings" in recorder.kwargs["input_types"]
    assert recorder.kwargs["recording_schema"].action_vector == ("position", "body_velocity")
    with pytest.raises(ValueError, match="unknown"):
        r1pro_collection(cameras=("missing",))


def test_hardware_run_starts_without_recording_options():
    blueprint = _solid(r1pro_openarm_joylo_real)
    BlueprintConfigParser(blueprint).parse([], environ={})
    names = {atom.name for atom in blueprint.active_blueprints}
    assert {"recorder", "episodes"}.isdisjoint(names)
    assert {"ControlCoordinator", "r1projoylo", "r1prowebxr"} <= names
    assert resolve_module_refs(blueprint)["ControlCoordinator", "_leader"] == "r1projoylo"


def test_hardware_run_speeds_and_their_launch_options(tmp_path):
    def speeds(blueprint, tokens=()):  # type: ignore[no-untyped-def]
        blueprint = _solid(blueprint)
        atoms = {atom.name: atom for atom in blueprint.active_blueprints}
        if "recorder" in atoms:
            tokens = [*tokens, "--recorder.recording", str(tmp_path / "take")]
            tokens += ["--episodes.task", "pick the cup"]
        parsed = BlueprintConfigParser(blueprint).parse(list(tokens), environ={})
        config = {
            name: validate_module_config(atoms[name], parsed.module_kwargs(name), GlobalConfig())
            for name in ("ControlCoordinator", "r1proconnection", "r1proleaderconnection")
            if name in atoms
        }
        limits = config["ControlCoordinator"].motion_limits
        return {
            "arm": (limits["arm_rate"].rate, limits["arm_rate"].ceiling),
            "torso": (limits["torso_rate"].rate, limits["torso_rate"].ceiling),
            "tracking": getattr(config.get("r1proconnection"), "tracking_speed", None),
            "filter": config["r1proleaderconnection"].filter_cutoff_hz,
        }

    fast = {"arm": (1.5, 2.0), "torso": (0.3, 0.5), "tracking": 2.0, "filter": 10.0}
    assert speeds(r1pro_openarm_joylo_real) == fast
    assert speeds(r1pro_openarm_joylo_collect) == fast
    assert speeds(r1pro_openarm_joylo_sim2) == {
        "arm": (1.5, 1.5),
        "torso": (0.5, 0.5),
        "tracking": None,
        "filter": None,
    }
    options = {
        "controlcoordinator.arm-rate": "0.75",
        "controlcoordinator.arm-ceiling": "1.0",
        "controlcoordinator.torso-rate": "0.4",
        "controlcoordinator.torso-ceiling": "0.6",
        "r1proconnection.tracking-speed": "1.0",
        "r1proleaderconnection.filter-cutoff-hz": "null",
    }
    tokens = [token for key, value in options.items() for token in (f"--{key}", value)]
    assert speeds(r1pro_openarm_joylo_real, tokens) == {
        "arm": (0.75, 1.0),
        "torso": (0.4, 0.6),
        "tracking": 1.0,
        "filter": None,
    }
    with pytest.raises(BlueprintConfigError, match="ceiling"):
        speeds(r1pro_openarm_joylo_real, ["--controlcoordinator.arm-ceiling", "1.0"])


def test_collect_run_is_the_hardware_run_recording_the_operator(tmp_path):
    real, blueprint = _solid(r1pro_openarm_joylo_real), _solid(r1pro_openarm_joylo_collect)
    BlueprintConfigParser(blueprint).parse(
        ["--recorder.recording", str(tmp_path / "take"), "--episodes.task", "pick the cup"],
        environ={},
    )
    # Same Hosts; the recorder joins the robot, the external camera the laptop.
    added = {"r1pro": {"recorder", "episodes"}, "laptop": {"r1proexternalcamera"}}
    for before, after in zip(real.hosted_placements, blueprint.hosted_placements, strict=True):
        assert (before.tags, before.local) == (after.tags, after.local)
        host = "r1pro" if before.tags else "laptop"
        extra = added.get(host, set()) if "usdmanager" not in before.module_names else set()
        assert set(after.module_names) == set(before.module_names) | extra
    modules = {atom.name: atom for atom in blueprint.active_blueprints}
    recorder = modules["recorder"]
    required_inputs = set(recorder.kwargs["input_types"]) | {"status"}
    robot, laptop = (p for p in blueprint.hosted_placements if "usdmanager" not in p.module_names)
    assert robot.module_names[0] == "recorder"
    operator = {
        "leader_readings": "r1proleaderconnection",
        "joycon_sample": "joyconteleopmodule",
        "external_color": "r1proexternalcamera",
    }
    assert {*operator, "leader_joint_command"} <= required_inputs
    schema = recorder.kwargs["recording_schema"]
    for camera in ("left_wrist", "right_wrist"):
        assert schema.observation[f"observation.images.{camera}"].shape == (480, 640, 3)
    for port in recorder.streams:
        if port.name not in required_inputs:
            continue
        topic = blueprint.remapping_map.get((recorder.name, port.name), port.name)
        publishers = _publishers(blueprint, topic, port.type)
        assert len(publishers) == 1, (port.name, publishers)
        if port.name in operator:
            assert publishers == [operator[port.name]]
            assert publishers[0] in laptop.module_names
            continue
        # Headset mapping, state, actions and camera evidence stay beside the
        # robot-side recorder.
        if port.name in {
            "arm_calibration_state",
            "arm_retarget_state",
            "webxr_pose_observed",
            "webxr_head_observed",
            "webxr_joy_observed",
            "left_cartesian_command",
            "right_cartesian_command",
        }:
            assert publishers == ["r1prowebxr"]
        assert publishers[0] in robot.module_names
    assert {feature.stream for feature in schema.action.values()} == {
        "coordinator_joint_command",
        "coordinator_joint_velocity",
    }
    refs = resolve_module_refs(blueprint)
    assert refs["ControlCoordinator", "_leader"] == "r1projoylo"
    assert refs["r1prowebxrjoystick", "_motion_limits"] == "ControlCoordinator"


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
