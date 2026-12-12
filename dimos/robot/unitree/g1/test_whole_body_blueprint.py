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

import pytest

from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import unitree_g1_sonic_wbc
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator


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
def test_operator_grippers_reach_one_command_owner(policy, coordinated):
    blueprint = unitree_g1_sonic_wbc.solidify(
        choices={"backend": "mujoco", "scene": "kitchen_living", "policy": policy}
    )
    coordinator = next(
        atom for atom in blueprint.blueprints if issubclass(atom.module, G1MotorCoordinator)
    )
    assert coordinator.name == "main/ControlCoordinator"
    assert len(blueprint.blueprints) == 16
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
