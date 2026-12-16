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

"""The operator gripper topic has exactly one actuator command path per policy."""

from dataclasses import replace
import gc
from pathlib import Path

import pytest

from dimos.agents.skills.contextual import ContextualSkills
from dimos.control._control_test_helpers import LocalTransport
from dimos.control.sonic.planner_module import SonicPlanner
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import config_defaults
from dimos.core.tf_module import TfModule
from dimos.core.transport import ZenohTransport, pZenohTransport
from dimos.hardware.end_effectors.unitree.dex1.module import Dex1
from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import (
    G1SonicRecorder,
    unitree_g1_sonic_wbc,
)
from dimos.robot.unitree.g1.body import G1Body
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator
from dimos.robot.unitree.g1.workspace_localizer import WorkspaceLocalizer
from dimos.sim2.sensors.camera.module import SimCameraModule
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame
from dimos.simulation.scenes.kitchen_living.table import REHEARSAL


@pytest.mark.parametrize(
    "policy,coordinated",
    [
        ("sonic", False),
        ("humanoid_gpt", False),
        ("holosoma_local", True),
        ("holosoma_global_mocap", True),
        ("holosoma_global_superodom", True),
    ],
)
def test_operator_grippers_reach_one_command_owner(policy: str, coordinated: bool) -> None:
    blueprint = unitree_g1_sonic_wbc.solidify(
        choices={"backend": "mujoco", "scene": "kitchen_living", "policy": policy}
    )
    coordinator = next(
        atom for atom in blueprint.blueprints if issubclass(atom.module, G1MotorCoordinator)
    )
    assert coordinator.name == "main/ControlCoordinator"
    contextual = [atom for atom in blueprint.blueprints if atom.module is ContextualSkills]
    assert len(contextual) == int(policy == "holosoma_global_mocap")
    measured = [
        a.module for a in blueprint.blueprints if a.module in (WorkspaceLocalizer, SimCameraModule)
    ]
    assert set(measured) == ({WorkspaceLocalizer, SimCameraModule} if contextual else set())
    planners = [a for a in blueprint.blueprints if a.module is SonicPlanner]
    assert len(planners) == int(policy == "holosoma_local")
    assert all(a.kwargs["cpu_simulation"] for a in planners)
    assert len(blueprint.blueprints) == 16 + len(contextual) + len(measured) + len(planners)
    remap = blueprint.remapping_map
    recorder = next(
        atom for atom in blueprint.blueprints if atom.module.__name__ == "G1SonicRecorder"
    )
    for port in ("camera_info", "left_wrist_camera_info", "right_wrist_camera_info"):
        expected = port if port == "camera_info" else f"main/{port}"
        assert remap.get((recorder.name, port), port) == expected
    for side in ("left", "right"):
        hand = next(
            atom
            for atom in blueprint.blueprints
            if atom.module == Dex1Sim and atom.kwargs["side"] == side
        )
        external = f"main/{side}_gripper_command"
        if coordinated:
            assert (
                remap[(recorder.name, f"{side}_dex1_position_command")]
                == remap[(hand.name, "position_command")]
            )
            assert remap[(coordinator.name, f"{side}_gripper_command")] == external
            assert remap[(hand.name, "gripper_command")] != external
            assert (
                remap[(coordinator.name, f"{side}_dex1_position_command")]
                == remap[(hand.name, "position_command")]
            )
            assert (
                remap[(coordinator.name, f"{side}_dex1_joint_state")]
                == remap[(hand.name, "joint_state")]
            )
        else:
            assert remap[(hand.name, "gripper_command")] == external


@pytest.mark.parametrize(
    "backend,policy",
    [
        ("real", "sonic"),
        ("real", "humanoid_gpt"),
        ("mujoco", "sonic"),
        ("mujoco", "humanoid_gpt"),
        ("mujoco", "holosoma_local"),
        ("mujoco", "holosoma_global_mocap"),
        ("mujoco", "holosoma_global_superodom"),
    ],
)
def test_recorder_taps_the_body_and_operator_streams_used_by_control(
    backend: str, policy: str
) -> None:
    choices = {"backend": backend, "policy": policy}
    if backend == "mujoco":
        choices["scene"] = "kitchen_living"
    bp = unitree_g1_sonic_wbc.solidify(choices=choices)
    coordinator = next(a for a in bp.blueprints if issubclass(a.module, G1MotorCoordinator))
    recorder = next(a for a in bp.blueprints if a.module.__name__ == "G1SonicRecorder")
    inputs = {p.name: p.type for p in recorder.streams if p.direction == "in"}
    control = {p.name: p.type for p in coordinator.streams}
    remap = bp.remapping_map
    for port, source in (
        ("joint_state", "g1_joint_state"),
        ("imu", "g1_imu"),
        ("cmd_vel", "twist_command"),
        ("motor_command", "g1_motor_command"),
    ):
        assert inputs[port] is control[source]
        assert remap.get((recorder.name, port), port) == remap.get(
            (coordinator.name, source), source
        )
        assert port in recorder.kwargs["poseless_streams"]

    assert recorder.kwargs["record_kitchen_actions"] == (policy == "holosoma_global_mocap")
    if policy == "holosoma_global_mocap":
        skills = next(a for a in bp.blueprints if a.module is ContextualSkills)
        assert recorder.kwargs["record_workspace"]
        assert inputs["workspace_estimate"] is control["workspace_estimate"]
        assert (
            remap[(recorder.name, "workspace_estimate")]
            == remap[(coordinator.name, "workspace_estimate")]
        )
        assert remap.get((recorder.name, "action_menu"), "action_menu") == remap.get(
            (skills.name, "action_menu"), "action_menu"
        )
        assert remap[(recorder.name, "comparison_odom")] == "main/comparison_odom"


@pytest.mark.parametrize("enabled", [False, True])
@pytest.mark.parametrize("localization", [False, True])
def test_recorder_can_select_privileged_evidence_and_raw_lidar_independently(
    enabled: bool, localization: bool
) -> None:
    recorder = G1SonicRecorder(record_kitchen_actions=enabled, record_lidar_inputs=localization)
    try:
        ports = recorder._data_ports()
        assert ("object_contacts" in ports) is enabled
        assert ("action_menu" in ports) is enabled
        assert ("lidar" in ports) is localization
        assert ("lidar_imu" in ports) is localization
        assert "estimated_odom" in ports
        assert "imu" in ports and "joint_state" in ports
    finally:
        recorder.stop()


@pytest.mark.parametrize("threshold", [700, 1800])
def test_control_worker_scopes_gc_to_its_lifetime(threshold: int) -> None:
    thresholds = gc.get_threshold()
    control = G1MotorCoordinator(instance_name="ControlCoordinator")
    assert control.dedicated_worker
    try:
        gc.set_threshold(threshold)
        try:
            control._start_main()
            expected = 7000 if threshold == 700 else threshold
            assert gc.get_threshold() == (expected, *thresholds[1:])
        finally:
            control.stop()
        assert gc.get_threshold() == (threshold, *thresholds[1:])
    finally:
        gc.set_threshold(*thresholds)


def test_recording_worker_restores_gc_on_stop(tmp_path: Path) -> None:
    thresholds = gc.get_threshold()
    recorder = G1SonicRecorder(db_path=tmp_path / "session.db", record_tf=False)
    assert recorder.dedicated_worker
    ports = recorder._data_ports()
    for name in ports:
        recorder.set_transport(name, LocalTransport())
    try:
        gc.set_threshold(700)
        try:
            recorder.start()
            assert gc.get_threshold() == (7000, *thresholds[1:])
        finally:
            recorder.stop()
        assert gc.get_threshold() == (700, *thresholds[1:])
    finally:
        gc.set_threshold(*thresholds)


@pytest.mark.parametrize("measured", [True, False])
def test_surveyed_control_is_distinct_from_the_explicit_oracle_comparison(measured: bool) -> None:
    choices = {"backend": "mujoco", "scene": "kitchen_living", "policy": "holosoma_global_mocap"}
    if not measured:
        choices["localization"] = "truth"
    bp = unitree_g1_sonic_wbc.solidify(choices=choices)
    atoms = {a.name: a for a in bp.blueprints}
    remap = bp.remapping_map
    control = atoms["main/ControlCoordinator"]
    task = next(t for t in control.kwargs["tasks"] if t.name == "holosoma_global_mocap")
    assert remap[(control.name, "g1_odom")] == "odom"
    assert task.params["root_source"] == ("workspace" if measured else "simulator_truth")
    assert bool(atoms["simmodule"].kwargs["object_contact_rates"]) is not measured
    assert bool(atoms["kitchenliving"].kwargs["object_pose_rate_hz"]) is not measured
    if measured:
        assert remap[("main/g1dex1bodysim", "odom")] == "main/comparison_odom"
        assert remap.get(("main/workspacelocalizer", "odom"), "odom") == "odom"
        assert "/overhead/simcameramodule" in atoms["main/camerarendermodule"].kwargs["cameras"]
        for source, target in [
            ("color_image", "workspace_color"),
            ("depth_image", "workspace_depth"),
            ("camera_info", "workspace_camera_info"),
        ]:
            assert (
                remap[("main/workspacelocalizer", target)]
                == remap[("overhead/simcameramodule", source)]
            )
        parsed = BlueprintConfigParser(bp).parse(
            [
                f"--kitchenliving.table-fixture={REHEARSAL}",
                f"--main-workspacelocalizer.table-fixture={REHEARSAL}",
            ],
            global_overrides={"transport": "zenoh"},
        )
        for name in ("kitchenliving", "main/workspacelocalizer"):
            assert Path(parsed.module_kwargs(name)["table_fixture"]) == REHEARSAL
        recorder = G1SonicRecorder(record_workspace=True, record_kitchen_actions=True)
        try:
            assert {
                "odom",
                "comparison_odom",
                "workspace_estimate",
                "action_menu",
            } <= recorder._data_ports().keys()
            assert "object_contacts" not in recorder._data_ports()
        finally:
            recorder.stop()
    else:
        assert "main/workspacelocalizer" not in atoms
        assert remap.get(("main/g1dex1bodysim", "odom"), "odom") == "odom"
        assert any(p.name == "object_contacts" and p.type is KitchenFrame for p in control.streams)


@pytest.mark.parametrize("stage", ["shadow", "supported_stand"])
def test_real_pelvis_has_only_the_measured_odometry_parent(stage: str) -> None:
    bp = unitree_g1_sonic_wbc.solidify(
        choices={"backend": "real", "policy": "holosoma_global_mocap", "commissioning": stage}
    )
    atoms = [
        replace(a, kwargs={**config_defaults(a.module), **a.kwargs}) for a in bp.active_blueprints
    ]
    TfModule.blueprint_checks(atoms)
    body = G1Body(**next(a.kwargs for a in atoms if a.module is G1Body))
    try:
        parents = {
            (a.name, parent)
            for a in atoms
            if issubclass(a.module, TfModule)
            for parent, child in a.module.edge_ids_of(a)
            if child == "base_link"
        }
        assert parents == {("odomtf", "workspace")}
        static = {(t.frame_id, t.child_frame_id) for t in body.static_transforms()}
        assert static <= body.tf_edge_ids
        assert all(child != "base_link" for _, child in static)
        assert any(parent == "base_link" for parent, _ in body.tf_edge_ids)
    finally:
        body.stop()


@pytest.mark.parametrize("stage", ["shadow", "supported_stand"])
def test_hardware_measurements_do_not_mix_with_head_camera_or_activate_hands(stage: str) -> None:
    choices = {
        "backend": "real",
        "policy": "holosoma_global_mocap",
        "workspace_camera": "realsense",
    }
    if stage != "shadow":
        choices["commissioning"] = stage
    bp = unitree_g1_sonic_wbc.solidify(choices=choices)
    atoms = {a.name: a for a in bp.blueprints}
    assert atoms["g1body"].kwargs["commissioning"] == stage
    assert atoms["g1body"].kwargs["feedback_rate_hz"] == 500.0
    assert not atoms["g1body"].kwargs["release_sport_mode"]
    assert not any(a.module in (SimCameraModule, ContextualSkills) for a in bp.blueprints)
    hands = [a for a in bp.blueprints if a.module is Dex1]
    assert len(hands) == 2 and all(a.kwargs["feedback_only"] for a in hands)
    overhead = "overhead/realsensecamera"
    assert atoms[overhead].kwargs["align_depth_to_color"]
    assert atoms[overhead].kwargs["require_metric_rgbd"]
    assert bp.remapping_map[("realsensecamera", "imu")] == "head_camera_imu"
    assert bp.remapping_map[(overhead, "imu")] != "imu"
    assert bp.remapping_map[(overhead, "color_image")] == "workspace_color"
    assert bp.remapping_map[(overhead, "depth_image")] == "workspace_depth"
    assert bp.remapping_map[(overhead, "camera_info")] == "workspace_camera_info"
    parsed = BlueprintConfigParser(bp).parse(
        [
            "--realsensecamera.serial-number=12345678",
            "--overhead-realsensecamera.serial-number=98765432",
            "--g1sonicrecorder.record-workspace-images=true",
            "--workspacelocalizer.table-fixture=/tmp/office/layout.json",
            "--workspacelocalizer.calibration-file=/tmp/office/registration/rig.json",
        ],
        global_overrides={"transport": "zenoh"},
    )
    assert parsed.module_kwargs("realsensecamera")["serial_number"] == "12345678"
    assert parsed.module_kwargs(overhead)["serial_number"] == "98765432"
    assert parsed.module_kwargs("g1sonicrecorder")["record_workspace_images"]
    localizer = parsed.module_kwargs("workspacelocalizer")
    assert str(localizer["table_fixture"]) == "/tmp/office/layout.json"
    assert str(localizer["calibration_file"]) == "/tmp/office/registration/rig.json"
    assert atoms["workspacelocalizer"].kwargs["allow_unregistered_capture"] == (stage == "shadow")


def test_premap_root_has_no_path_from_simulated_pose_or_overhead_camera() -> None:
    bp = unitree_g1_sonic_wbc.solidify(
        choices={
            "backend": "mujoco",
            "scene": "kitchen_living",
            "policy": "holosoma_global_mocap",
            "locomotion": "sonic",
            "localization": "premap",
            "recording": "on",
        }
    )
    atoms = {a.name: a for a in bp.blueprints}
    remap = bp.remapping_map
    assert "main/workspacelocalizer" not in atoms
    assert "overhead/simcameramodule" not in atoms
    assert "main/contextualskills" in atoms
    assert atoms["kitchenliving"].kwargs["retain_room"]
    assert not atoms["kitchenliving"].kwargs["load_markers"]
    assert not atoms["kitchenliving"].kwargs["object_pose_rate_hz"]
    assert not atoms["simmodule"].kwargs["object_contact_rates"]
    assert "torso_marker" not in atoms["main/g1dex1bodysim"].kwargs
    assert remap["main/g1dex1bodysim", "odom"] == "main/comparison_odom"
    assert remap["main/g1lio", "initial_world_odometry"] == "main/initial_world_odometry"
    assert (
        remap["main/g1lio", "pelvis_odometry"]
        == remap["main/ControlCoordinator", "g1_odom"]
        == "odom"
    )
    assert remap["main/pointlio", "lidar_raw"] == "lidar"
    assert remap["main/pointlio", "imu_raw"] == "main/lidar/imu"
    assert remap["main/pointlio", "odometry"] == remap["main/g1lio", "lidar_odometry"]
    for name in ("raytracingvoxelmap", "premapmodule"):
        assert remap[name, "lidar"] == remap["main/pointlio", "lidar"] == "main/lio_lidar"
        assert atoms[name].kwargs["world_frame"] == atoms["main/g1lio"].kwargs["odometry_frame"]
    params = atoms["main/ControlCoordinator"].kwargs["tasks"][0].params
    assert params["interactive_kitchen"] and params["learned_reference"]
    assert params["root_alignment_source"] == "premap"
    assert params["root_source"] == "pointlio"
    assert params["root_frame"] == atoms["main/g1lio"].kwargs["world_frame"] == "map"
    assert len(atoms["main/camerarendermodule"].kwargs["cameras"]) == 3
    head = "main/camera/simcameramodule"
    module = "main/onboardworkspace"
    assert atoms[head].kwargs["sensor"].depth
    assert atoms[module].kwargs["world_frame"] == "map"
    for port in ("depth_image", "camera_info"):
        assert remap.get((head, port), port) == remap.get((module, port), port) == port
    assert remap.get((module, "odom"), "odom") == "odom"
    assert remap["main/g1sonicrecorder", "workspace_depth"] == "depth_image"
    assert (
        remap[module, "workspace_estimate"]
        == remap["main/ControlCoordinator", "workspace_estimate"]
    )
    for port in ("imu", "joint_state", "left_motor_state", "right_motor_state"):
        assert remap[module, port] == f"main/{port}"


@pytest.mark.parametrize("stage", ["operator", "shadow"])
def test_onboard_holosoma_uses_one_real_sensor_path(stage: str) -> None:
    choices = {"backend": "real", "policy": "holosoma_global_superodom", "commissioning": stage}
    bp = unitree_g1_sonic_wbc.solidify(choices=choices)
    atoms = {a.name.lower(): a for a in bp.active_blueprints}
    assert "workspacelocalizer" not in atoms and "overhead/realsensecamera" not in atoms
    assert {"g1body", "mid360", "pointlio", "g1lio", "raytracingvoxelmap"} <= atoms.keys()
    assert atoms["g1body"].kwargs["feedback_rate_hz"] == 100.0
    control = atoms["controlcoordinator"].kwargs
    assert atoms["sonicplanner"].module.dedicated_worker
    assert not atoms["sonicplanner"].kwargs["cpu_simulation"]
    assert atoms["controlcoordinator"].module.dedicated_worker
    assert "locomotion_planner" in {r.name for r in atoms["controlcoordinator"].module_refs}
    assert control["feedback_clock"] == ("g1" if stage == "operator" else None)
    if stage == "operator":
        assert control["tick_rate"] * control["feedback_decimation"] == 100.0
    assert atoms["mid360"].kwargs["frequency"] == atoms["pointlio"].kwargs["scan_rate"]
    assert atoms["g1body"].kwargs["release_sport_mode"] is (stage == "operator")
    hands = [a for a in atoms.values() if a.module is Dex1]
    assert len(hands) == 2
    assert all(a.kwargs["feedback_only"] is (stage == "shadow") for a in hands)
    assert atoms["g1body"].kwargs["commissioning"] == stage
    params = atoms["controlcoordinator"].kwargs["tasks"][0].params
    assert params["learned_reference"] and params["backend"] == "tensorrt"
    assert params["root_alignment_source"] == "odometry"
    assert params["root_frame"] == atoms["g1lio"].kwargs["odometry_frame"]
    assert params["root_timeout"] == 0.5
    assert params["variant"] == "global_superodom"
    assert params["auto_dry_run"] and not params["auto_arm"]
    assert bp.remapping_map["g1lio", "pelvis_odometry"] == "odom"
    assert bp.remapping_map["g1lio", "lidar_odometry"] == bp.remapping_map["pointlio", "odometry"]


def test_operator_recorder_and_control_have_independent_queues_on_the_same_wires() -> None:
    bp = unitree_g1_sonic_wbc.solidify(
        choices={
            "backend": "real",
            "policy": "holosoma_global_superodom",
            "commissioning": "operator",
            "recording": "on",
        }
    )
    recorder = next(a for a in bp.active_blueprints if a.module is G1SonicRecorder)
    assert recorder.kwargs["record_motor_writes"]
    streams = {"motor_command", "policy_command_record", "joint_state", "imu"}
    assert set(recorder.kwargs["inline_streams"]) == streams | {"motor_write", "odom", "cmd_vel"}
    ports = {
        name: tr.cbor_encode()
        for (name, _), tr in bp.transport_map.items()
        if isinstance(tr, (ZenohTransport, pZenohTransport))
    }
    for name in streams:
        key = name if name == "policy_command_record" else f"g1_{name}"
        control_port = bp.remapping_map.get(("ControlCoordinator", key), key)
        recorder_port = bp.remapping_map.get((recorder.name, name), name)
        assert isinstance(control_port, str) and isinstance(recorder_port, str)
        live = ports[control_port]
        stored = ports[recorder_port]
        assert live["topic"] == stored["topic"]
        assert live["queue_capacity"] == 1
        assert stored["queue_capacity"] == 16
    for command, wire in (("g1_odom", "odom"), ("twist_command", "cmd_vel")):
        assert bp.remapping_map["ControlCoordinator", command] == wire
        assert bp.remapping_map[recorder.name, wire] == f"recording/{wire}"
        assert ports[f"recording/{wire}"]["topic"] == f"dimos/{wire}"
        assert ports[f"recording/{wire}"]["queue_capacity"] == 16
    assert ports["motor_write"]["topic"] == "dimos/g1/motor_write"
