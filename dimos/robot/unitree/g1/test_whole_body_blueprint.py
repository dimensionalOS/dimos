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

import gc
from pathlib import Path

import pytest

from dimos.agents.skills.contextual import ContextualSkills
from dimos.control._control_test_helpers import LocalTransport
from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import (
    G1SonicRecorder,
    unitree_g1_sonic_wbc,
)
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame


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
    assert len(blueprint.blueprints) == 16 + len(contextual)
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
        assert inputs["object_contacts"] is control["object_contacts"] is KitchenFrame
        assert remap.get((recorder.name, "object_contacts"), "object_contacts") == "object_contacts"
        assert remap.get((recorder.name, "action_menu"), "action_menu") == remap.get(
            (skills.name, "action_menu"), "action_menu"
        )
        assert recorder.kwargs["stream_remapping"]["object_contacts"] == "simulator_object_contacts"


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
