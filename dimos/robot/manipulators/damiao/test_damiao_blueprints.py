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

"""Every retained entry uses one connection and one consistent deployed schema."""

from pathlib import Path
from typing import get_type_hints

import mujoco
import numpy as np
import pytest

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.contract.limits import movable_joints
from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.trajectory_task.trajectory_task import TrajectoryExecutionStatus
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.core.stream import Out
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.robot.all_blueprints import all_blueprints
from dimos.robot.manipulators.damiao._damiao_test_helpers import mock_connection_rig
from dimos.robot.manipulators.damiao.connection import (
    DamiaoConnection,
    zero_stiffness_joints,
)
from dimos.robot.manipulators.damiao.damiao_blueprint import robot_cameras
from dimos.robot.manipulators.damiao.mujoco_sim import DamiaoMujocoSim
from dimos.robot.manipulators.dual_makermods_metal.blueprints.basic import (
    dual_makermods_metal_planner_coordinator,
)
from dimos.robot.manipulators.dual_openyam.blueprints.basic import (
    coordinator_dual_openyam,
    dual_openyam_control,
    dual_openyam_planner_coordinator,
)
from dimos.robot.manipulators.dual_openyam.blueprints.leader_collection import (
    DUAL_OPENYAM_CAMERAS,
    dual_openyam_collection_camera,
    dual_openyam_leader_collection_profile,
)
from dimos.robot.manipulators.dual_openyam.blueprints.leader_teleop import (
    dual_openyam_leader_control,
)
from dimos.robot.manipulators.dual_openyam.blueprints.teleop import teleop_webxr_dual_openyam
from dimos.robot.manipulators.dual_openyam.config import DUAL_OPENYAM
from dimos.robot.manipulators.makermods_metal.blueprints.basic import coordinator_makermods_metal
from dimos.robot.manipulators.makermods_metal.blueprints.connection import (
    makermods_metal_connection_control,
)
from dimos.robot.manipulators.makermods_metal.blueprints.planning import (
    makermods_metal_planner_coordinator,
)
from dimos.robot.manipulators.makermods_metal.connection import MetalConnection
from dimos.robot.manipulators.openarm.blueprints.basic import (
    coordinator_openarm,
    openarm_planner_coordinator,
)
from dimos.robot.manipulators.openarm.blueprints.connection import openarm_connection_control
from dimos.robot.manipulators.openarm.blueprints.teleop import teleop_webxr_openarm
from dimos.robot.manipulators.openyam.blueprints.basic import (
    coordinator_openyam,
    openyam_control,
    openyam_planner_coordinator,
)
from dimos.robot.manipulators.openyam.blueprints.connection import openyam_connection_control
from dimos.robot.manipulators.openyam.blueprints.learning_collection import (
    OPENYAM_TEACH_JOINTS,
    openyam_teach_collection,
)
from dimos.robot.manipulators.openyam.blueprints.teleop import (
    keyboard_teleop_openyam,
    keyboard_teleop_openyam_planner,
    teleop_webxr_openyam,
)
from dimos.robot.manipulators.openyam.config import OPENYAM
from dimos.robot.manipulators.openyam.connection import OpenYamConnection
from dimos.simulation.engines.mujoco_arm_connection import MujocoArmConnection
from dimos.simulation.engines.mujoco_engine import MujocoEngine, RaycastLidarConfig
from dimos.simulation.engines.mujoco_sim_module import MujocoSimModule
from dimos.utils.testing.waiting import wait_until

CASES = [
    ("coordinator-makermods-metal", coordinator_makermods_metal.solidify()),
    ("makermods-metal-planner-coordinator", makermods_metal_planner_coordinator.solidify()),
    (
        "dual-makermods-metal-planner-coordinator",
        dual_makermods_metal_planner_coordinator.solidify(),
    ),
    ("coordinator-openyam", coordinator_openyam.solidify()),
    ("openyam-planner-coordinator", openyam_planner_coordinator.solidify()),
    ("keyboard-teleop-openyam", keyboard_teleop_openyam.solidify()),
    ("keyboard-teleop-openyam-planner", keyboard_teleop_openyam_planner.solidify()),
    ("teleop-webxr-openyam", teleop_webxr_openyam.solidify()),
    ("coordinator-dual-openyam", coordinator_dual_openyam.solidify()),
    ("dual-openyam-planner-coordinator", dual_openyam_planner_coordinator.solidify()),
    ("teleop-webxr-dual-openyam", teleop_webxr_dual_openyam.solidify()),
    ("coordinator-openarm", coordinator_openarm.solidify()),
    ("openarm-planner-coordinator", openarm_planner_coordinator.solidify()),
    ("teleop-webxr-openarm", teleop_webxr_openarm.solidify()),
    ("openyam-connection-control", openyam_connection_control.solidify()),
    ("openarm-connection-control", openarm_connection_control.solidify()),
    ("makermods-metal-connection-control", makermods_metal_connection_control.solidify()),
]


@pytest.mark.parametrize("name,blueprint", CASES, ids=[name for name, _ in CASES])
def test_retained_entry_routes_every_task_through_its_connection(name, blueprint, mocker):
    load = mocker.patch(
        "dimos.robot.assets.model.RobotModel.load", side_effect=AssertionError("must stay lazy")
    )
    assert name in all_blueprints
    connections = [
        atom for atom in blueprint.blueprints if issubclass(atom.module, DamiaoConnection)
    ]
    coordinators = [
        atom for atom in blueprint.blueprints if issubclass(atom.module, ControlCoordinator)
    ]
    assert len(connections) == len(coordinators) == 1
    connection, coordinator = connections[0], coordinators[0]
    assert connection.module.deployment == "python"
    assert connection.kwargs["source"] == "arm"
    assert coordinator.kwargs.get("hardware", []) == []
    [declaration] = coordinator.kwargs["connections"]
    driver = ConnectionConfig.model_validate(
        {
            key: value
            for key, value in connection.kwargs.items()
            if key in ConnectionConfig.model_fields
        }
    )
    assert declaration.model == driver.model
    assert declaration.joint_commands == driver.joint_commands
    joints = {f"arm/{name}" for name in connection.module.robot.joint_names}
    for task in coordinator.kwargs["tasks"]:
        assert set(task.joint_names) <= joints
    load.assert_not_called()


def test_mock_metal_shell_commands_drive_real_coordinator_connection_path(tmp_path, mocker):
    mocker.patch("dimos.protocol.rpc.zenohrpc.ZenohRPC.start")
    mocker.patch("dimos.protocol.rpc.zenohrpc.ZenohRPC.serve_module_rpc")
    clock = mocker.patch("dimos.control.tick_loop.time.perf_counter", return_value=100.0)
    atom = next(
        atom
        for atom in makermods_metal_connection_control.solidify().blueprints
        if issubclass(atom.module, ControlCoordinator)
    )
    coordinator = atom.module(publish_joint_state=False, **atom.kwargs)
    with mock_connection_rig(MetalConnection, coordinator, tmp_path=tmp_path) as rig:
        # joint7 is closed at 0 m and fully open at -0.05 m.
        assert coordinator.task_invoke("arm_gripper", "set_normalized", {"values": [0.6]})
        rig.tick()
        assert rig.positions == {
            **{f"arm/joint{i}": 0.0 for i in range(1, 7)},
            "arm/joint7": pytest.approx(-0.03),
        }
        request = JointTrajectory(
            joint_names=["arm/joint2"],
            points=[
                TrajectoryPoint(time_from_start=0.0, positions=[0.0]),
                TrajectoryPoint(time_from_start=0.5, positions=[-0.02]),
            ],
        )
        assert coordinator.execute_trajectory(request).status is TrajectoryExecutionStatus.ACCEPTED
        rig.tick()
        clock.return_value = 101.0
        rig.tick()
        assert rig.positions["arm/joint2"] == pytest.approx(-0.02)
        assert rig.positions["arm/joint7"] == pytest.approx(-0.03)


@pytest.mark.self_hosted
def test_simulation_runs_dual_openyam_in_mujoco(mocker):
    mocker.patch.object(global_config, "simulation", "mujoco")
    blueprint = dual_openyam_control().solidify()
    assert not any(issubclass(atom.module, DamiaoConnection) for atom in blueprint.blueprints)
    [connection] = [atom for atom in blueprint.blueprints if atom.module is MujocoArmConnection]
    [sim] = [atom for atom in blueprint.blueprints if issubclass(atom.module, MujocoSimModule)]
    # Alone in its worker, under the usual name: mujoco imported beside the
    # planner's open3d import can deadlock the process.
    assert sim.module.dedicated_worker
    assert sim.name == "mujocosimmodule"
    assert blueprint.remapping_map[(connection.name, "position_command")] == "arm_position_command"
    # The sim's actuators must drive the connection's joints in its order;
    # the connection itself only checks how many there are.
    spec = mujoco.MjSpec.from_file(str(sim.kwargs["robot_mjcf"]))
    spec.meshdir = str(sim.kwargs["robot_meshdir"])
    model = spec.compile()
    actuated = [model.joint(model.actuator_trnid[index, 0]).name for index in range(model.nu)]
    declaration = ConnectionConfig.model_validate(connection.kwargs)
    assert actuated == [joint.name for joint in movable_joints(declaration.model)]


@pytest.mark.self_hosted
def test_simulation_renders_the_collection_cameras_on_their_streams(mocker):
    mocker.patch.object(global_config, "simulation", "mujoco")
    cameras = autoconnect(*[dual_openyam_collection_camera(name) for name in DUAL_OPENYAM_CAMERAS])
    blueprint = autoconnect(dual_openyam_leader_control(), robot_cameras(cameras)).solidify()
    assert not any(atom.module is RealSenseCamera for atom in blueprint.blueprints)
    [sim] = [atom for atom in blueprint.blueprints if atom.module is DamiaoMujocoSim]
    # The recorder takes each camera from the stream the real D405 published on.
    profile = dual_openyam_leader_collection_profile()
    recorded = {spec.stream for spec in profile.observations.values() if spec.message_type is Image}
    assert recorded == {f"{name}_color_image" for name in sim.kwargs["cameras"]}
    ports = get_type_hints(DamiaoMujocoSim)
    assert all(ports[stream] == Out[Image] for stream in recorded)


@pytest.mark.self_hosted
def test_simulated_overhead_cloud_is_the_table_scene_in_the_world_frame(mocker):
    mocker.patch.object(global_config, "simulation", "mujoco")
    [atom] = [
        a for a in dual_openyam_control().solidify().blueprints if a.module is DamiaoMujocoSim
    ]
    sim = DamiaoMujocoSim(**atom.kwargs)
    config = sim.config
    # The rays MujocoSimModule casts for its cloud, here on the scene's first step.
    engine = MujocoEngine(
        config_path=Path(config.robot_mjcf),
        model=sim._compose_model(),
        headless=True,
        raycast_lidars=[
            RaycastLidarConfig(
                name=config.camera_name,
                width=config.mujoco_lidar_raycast_width,
                height=config.mujoco_lidar_raycast_height,
                min_range=config.mujoco_lidar_min_range,
            )
        ],
    )
    try:
        assert engine.connect()
        wait_until(lambda: engine.read_raycast_lidar(config.camera_name) is not None, timeout=10)
        points = engine.read_raycast_lidar(config.camera_name).points
    finally:
        engine.disconnect()
        sim.stop()
    table_top = -0.0346  # m, table.xml
    table = points[np.abs(points[:, 2] - table_top) < 0.01, 2]
    assert np.median(table) == pytest.approx(table_top, abs=0.001)
    # Each object's top, above its place in table.xml: a mirrored or flipped cloud has none there.
    for name, height in {"cup": 0.108, "bottle": 0.17, "rubiks_cube": 0.057}.items():
        x, y = engine.model.body(name).pos[:2]
        near = points[np.hypot(points[:, 0] - x, points[:, 1] - y) < 0.05]
        assert near[:, 2].max() == pytest.approx(table_top + height, abs=0.003)


def test_blueprint_composition_is_coordinator_connection_and_remaps():
    blueprint = openyam_control().solidify()
    [connection] = [
        atom for atom in blueprint.blueprints if issubclass(atom.module, DamiaoConnection)
    ]
    [coordinator] = [
        atom for atom in blueprint.blueprints if issubclass(atom.module, ControlCoordinator)
    ]
    assert connection.module is OpenYamConnection
    assert connection.kwargs["source"] == "arm"
    assert connection.kwargs["teach"] is False
    [declaration] = coordinator.kwargs["connections"]
    assert declaration.model == OpenYamConnection.robot.model
    driver = ConnectionConfig.model_validate(
        {
            key: value
            for key, value in connection.kwargs.items()
            if key in ConnectionConfig.model_fields
        }
    )
    assert declaration.model == driver.model
    assert declaration.joint_commands == driver.joint_commands
    assert coordinator.kwargs["zero_stiffness_joints"] == []
    assert blueprint.remapping_map == {
        (connection.name, "position_command"): "arm_position_command",
        ("ControlCoordinator", "arm_joint_state"): "joint_state",
    }


def test_teaching_blueprint_declares_zero_stiffness_only_when_teaching():
    blueprint = openyam_teach_collection.solidify()
    [coordinator] = [
        atom for atom in blueprint.blueprints if issubclass(atom.module, ControlCoordinator)
    ]
    [connection] = [
        atom for atom in blueprint.blueprints if issubclass(atom.module, DamiaoConnection)
    ]
    assert connection.kwargs["teach"] is True
    assert coordinator.kwargs["zero_stiffness_joints"] == OPENYAM_TEACH_JOINTS
    assert zero_stiffness_joints(OPENYAM, teach=False) == []
    assert zero_stiffness_joints(DUAL_OPENYAM, teach=True) == [
        *[f"arm/{name}" for name in DUAL_OPENYAM.arm_joint_names],
    ]
