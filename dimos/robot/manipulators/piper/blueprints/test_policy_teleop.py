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

from __future__ import annotations

from typing import Any, get_type_hints

import pytest

from dimos.control.connection.connection_module import ConnectionModule
from dimos.control.connection.mock_joint_connection import MockJointConnection
from dimos.control.contract.limits import limits
from dimos.control.coordinator import ControlCoordinatorConfig
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import MetaBlueprint
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.imitation.policy.pi_http.module import PiHttpPolicyModule
from dimos.robot.manipulators.piper.blueprints.basic import PIPER_JOINTS
from dimos.robot.manipulators.piper.blueprints.policy_teleop import (
    demo_piper_policy_teleop_human,
    demo_piper_policy_teleop_policy,
    piper_policy_teleop,
)
from dimos.robot.manipulators.piper.blueprints.teleop import PiperKeyboardCoordinator
from dimos.robot.manipulators.piper.config import (
    PIPER_H_DATASET_HOME_GRIPPER_M,
    PIPER_H_DATASET_HOME_JOINTS,
)
from dimos.robot.manipulators.piper.connection import PiperConnection
from dimos.robot.urdf_manager import UrdfManager
from dimos.teleop.keyboard.keyboard_teleop_module import KeyboardTeleopModule


@pytest.mark.parametrize(
    ("blueprint", "alpha"),
    [
        (piper_policy_teleop, 0.5),
        (demo_piper_policy_teleop_human, 0.0),
        (demo_piper_policy_teleop_policy, 1.0),
    ],
)
def test_piper_policy_teleop_blends_keyboard_twist_with_pi_trajectory(
    blueprint: MetaBlueprint,
    alpha: float,
) -> None:
    solid = blueprint.solidify(choices={"arm": "mock"})
    parsed = BlueprintConfigParser(solid).parse(
        [
            "--policy.server-url=http://127.0.0.1:8765",
            "--wristcamera.hardware.usb-serial=CP0T963000Z7",
        ],
        environ={},
    )
    atoms = {atom.module: atom for atom in solid.active_blueprints}
    assert set(atoms) == {
        PiperKeyboardCoordinator,
        PiHttpPolicyModule,
        KeyboardTeleopModule,
        MockJointConnection,
        WebcamModule,
        UrdfManager,
    }

    tasks = atoms[PiperKeyboardCoordinator].kwargs["tasks"]
    assert [task.type for task in tasks] == ["eef_twist", "trajectory", "policy_teleop"]
    assert tasks[2].params["operator_tasks"] == [tasks[0].name]
    assert tasks[2].params["policy_tasks"] == [tasks[1].name]
    assert tasks[2].params["alpha"] == alpha
    assert tasks[2].joint_names == PIPER_JOINTS
    assert atoms[PiHttpPolicyModule].kwargs["joint_names"] == PIPER_JOINTS
    assert parsed.module_kwargs("policy")["server_url"] == "http://127.0.0.1:8765"
    assert parsed.module_kwargs("WristCamera")["hardware"]["usb_serial"] == "CP0T963000Z7"


@pytest.mark.parametrize(
    ("choices", "connection", "cli_args"),
    [
        ({}, PiperConnection, ["--piperconnection.can-port=can1"]),
        ({"arm": "mock"}, MockJointConnection, []),
    ],
)
def test_piper_h_arm_choice_matches_coordinator_limits_and_dataset_home(
    choices: dict[str, str],
    connection: type[ConnectionModule],
    cli_args: list[str],
) -> None:
    solid = piper_policy_teleop.solidify(choices=choices)
    parsed = BlueprintConfigParser(solid).parse(cli_args, environ={})
    coordinator = next(
        atom for atom in solid.active_blueprints if atom.module is PiperKeyboardCoordinator
    )
    (arm,) = [atom for atom in solid.active_blueprints if issubclass(atom.module, ConnectionModule)]
    declared = ControlCoordinatorConfig.model_validate(parsed.module_kwargs(coordinator.name))
    driver_cfg_cls: Any = get_type_hints(connection)["config"]
    driver = driver_cfg_cls.model_validate(parsed.module_kwargs(arm.name))

    assert arm.module is connection
    assert limits(driver) == limits(declared.connections[0])
    # Piper-H joint5 must allow the dataset home angle (~1.2568 rad > standard Piper's 1.2217 rad).
    joint5_limit = limits(driver)["arm/joint5/position"]
    assert joint5_limit.lo is not None and joint5_limit.hi is not None
    assert joint5_limit.lo <= PIPER_H_DATASET_HOME_JOINTS[4] <= joint5_limit.hi
    if connection is PiperConnection:
        assert driver.hold_on_stop is True
        assert driver.home_gripper == pytest.approx(PIPER_H_DATASET_HOME_GRIPPER_M)


def test_piper_policy_teleop_wires_camera_policy_keyboard_and_coordinator_streams() -> None:
    solid = piper_policy_teleop.solidify(choices={"arm": "mock"})
    streams = {
        atom.module: {
            (solid.remapping_map.get((atom.name, stream.name), stream.name), stream.direction)
            for stream in atom.streams
        }
        for atom in solid.active_blueprints
    }

    assert ("ee_twist_command", "out") in streams[KeyboardTeleopModule]
    assert ("ee_twist_command", "in") in streams[PiperKeyboardCoordinator]
    assert ("arm_position_command", "out") in streams[PiperKeyboardCoordinator]
    assert ("arm_position_command", "in") in streams[MockJointConnection]
    assert ("joint_state", "out") in streams[MockJointConnection]
    assert ("joint_state", "in") in streams[PiperKeyboardCoordinator]
    assert ("coordinator_joint_state", "out") in streams[PiperKeyboardCoordinator]
    assert ("coordinator_joint_state", "in") in streams[PiHttpPolicyModule]
    assert ("color_image", "out") in streams[WebcamModule]
    assert ("color_image", "in") in streams[PiHttpPolicyModule]
