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

"""Resolve SONIC manipulation without starting a device or loading an inference model."""

import asyncio
from dataclasses import replace
from pathlib import Path
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from pytest_mock import MockerFixture

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.sonic.sonic_pipeline import DEFAULT_ANGLES_DDS, SONIC_KD, SONIC_KP
from dimos.core.coordination.blueprints import config_defaults
from dimos.core.coordination.module_coordinator import resolve_module_refs
from dimos.core.tf_module import TfModule
from dimos.core.transport import ZenohTransport, pZenohTransport
from dimos.hardware.end_effectors.unitree.dex1 import module as driver
from dimos.hardware.hardware_module import HardwareModule
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import unitree_g1_sonic_wbc
from dimos.robot.unitree.g1.body import G1Body
from dimos.robot.unitree.g1.config import G1, G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1LowStateSnapshot
from dimos.robot.unitree.g1.packing_sensors import PickupCameraInfo
from dimos.robot.unitree.g1.test_pickup_worker import _MemoryRPC
from dimos.robot.unitree.g1.test_wholebody_connection import _wire
from dimos.robot.unitree.g1.whole_body_coordinator import (
    G1Dex1MotorCoordinator,
    G1MotorCoordinator,
)


def test_real_sonic_defaults_to_drive_and_the_surveyed_scene_keeps_its_full_routine() -> None:
    real = unitree_g1_sonic_wbc.solidify(choices={"backend": "real"})
    modules = {a.name: a for a in real.active_blueprints}
    assert modules["ControlCoordinator"].module is G1MotorCoordinator
    assert {"g1packingskills", "pickupworker", "g1packingsensors", "mid360"}.isdisjoint(modules)
    assert real.remapping_map["left_hand/dex1", "gripper_command"] == "left_gripper_command"

    sim = unitree_g1_sonic_wbc.solidify(choices={"backend": "mujoco", "scene": "packing"})
    skills = next(a for a in sim.active_blueprints if a.name == "main/g1packingskills")
    assert not skills.kwargs["bottle_only"]
    delivery = unitree_g1_sonic_wbc.solidify(choices={"backend": "real", "manipulation": "full"})
    atoms = {a.name: a for a in delivery.active_blueprints}
    assert not atoms["g1packingskills"].kwargs["bottle_only"]
    assert atoms["pickupworker"].module.dedicated_worker
    assert atoms["ControlCoordinator"].module is G1Dex1MotorCoordinator
    (task,) = atoms["ControlCoordinator"].kwargs["tasks"]
    assert not task.params["auto_arm"]
    assert not task.params["simulation"]
    assert {"g1packingsensors", "mid360", "left_wrist", "right_wrist"} <= set(atoms)


@pytest.mark.parametrize("simulation", [True, False])
def test_bottle_uses_the_same_skill_and_operator_paths_at_50_hz(simulation: bool) -> None:
    choices = {"backend": "mujoco", "scene": "packing"} if simulation else {"backend": "real"}
    bp = unitree_g1_sonic_wbc.solidify(choices={**choices, "manipulation": "bottle"})
    prefix = "main/" if simulation else ""
    atoms = {a.name.removeprefix(prefix): a for a in bp.active_blueprints}
    control, skills = atoms["ControlCoordinator"], atoms["g1packingskills"]
    assert skills.kwargs["bottle_only"]
    assert atoms["pickupworker"].module.dedicated_worker
    assert control.module is G1Dex1MotorCoordinator
    (task,) = control.kwargs["tasks"]
    assert task.type == "g1_sonic_wbc_dex1"
    assert task.params["simulation"] is simulation
    assert task.params["auto_dry_run"] is not simulation
    assert not task.params["auto_arm"]
    assert task.params["webxr_enabled"]
    assert task.params["walk_arm_guard"] is (not simulation)
    assert control.kwargs["feedback_clock"] == ("g1" if simulation else None)
    assert control.kwargs["tick_rate"] == task.params["tick_rate"] == 50
    if simulation:
        assert 500 / control.kwargs["feedback_decimation"] == 50
    else:
        assert control.kwargs["feedback_decimation"] == 1
    remap = bp.remapping_map
    assert remap[control.name, "twist_command"] == "cmd_vel"
    assert remap[control.name, "g1_odom"] == "odom"
    assert remap[control.name, "g1_motor_command"] == prefix + "motor_command"
    for side in ("left", "right"):
        hand = atoms[f"{side}_hand/dex1sim" if simulation else f"{side}_hand/dex1"]
        assert not hand.kwargs["feedback_only"]
        assert remap[hand.name, "gripper_command"] != f"{prefix}{side}_gripper_command"
        assert remap[hand.name, "position_command"] == f"{prefix}{side}_dex1_position_command"
        assert remap[hand.name, "motor_state"] == f"{prefix}{side}_motor_state"
    refs = resolve_module_refs(bp)
    assert refs[atoms["contextualskills"].name, "_provider"] == skills.name
    worker = atoms["pickupworker"]
    sensors = atoms["g1packingsensors"]
    assert refs[skills.name, "_pickup"] == worker.name
    for consumer in (skills, sensors):
        assert (refs.get((consumer.name, "_simulation")) == "simmodule") is simulation
    for endpoint, direction in ((sensors, "out"), (worker, "in")):
        camera = next(port for port in endpoint.streams if port.name == "pickup_camera")
        assert camera.direction == direction and camera.type is PickupCameraInfo
        assert remap.get((endpoint.name, camera.name), camera.name) == prefix + "pickup_camera"
    transport = bp.transport_map[prefix + "pickup_camera", PickupCameraInfo]
    assert isinstance(transport, pZenohTransport)
    assert transport.cbor_encode()["queue_capacity"] == 1


def test_bottle_hardware_uses_registered_head_and_raw_scans_with_separate_pelvis_imu() -> None:
    bp = unitree_g1_sonic_wbc.solidify(
        choices={"backend": "real", "manipulation": "bottle", "wrist_cameras": "off"}
    )
    atoms = {a.name: a for a in bp.active_blueprints}
    body, head, scan = atoms["g1body"], atoms["realsensecamera"], atoms["mid360"]
    assert body.kwargs["commissioning"] is None
    assert body.kwargs["release_sport_mode"]
    assert head.kwargs["align_depth_to_color"] and head.kwargs["require_metric_rgbd"]
    sensors = atoms["g1packingsensors"]
    assert not sensors.kwargs["simulation"]
    assert sensors.kwargs["optical_frame"] == f"{head.kwargs['frame_id']}_color_optical_frame"
    assert (scan.kwargs["host_ip"], scan.kwargs["lidar_ip"]) == (G1.lidar_host_ip, G1.lidar_ip)
    assert scan.kwargs["frequency"] == 25
    assert bp.remapping_map[scan.name, "imu"] == "lidar/imu"
    assert bp.remapping_map[head.name, "imu"] == "head_camera_imu"
    routes = {
        name: tr.cbor_encode()
        for (name, _), tr in bp.transport_map.items()
        if isinstance(tr, ZenohTransport)
    }
    for port in ("joint_state", "imu"):
        command_input = bp.remapping_map["ControlCoordinator", f"g1_{port}"]
        assert isinstance(command_input, str)
        live = routes[command_input]
        assert live["topic"] == routes[port]["topic"]
        assert live["queue_capacity"] == 1
        assert routes[port]["queue_capacity"] == 16

    frames = [
        replace(a, kwargs={**config_defaults(a.module), **a.kwargs})
        for a in bp.active_blueprints
        if issubclass(a.module, TfModule)
    ]
    HardwareModule.blueprint_checks(frames)
    TfModule.blueprint_checks(frames)
    parents = {
        (a.name, parent)
        for a in frames
        if issubclass(a.module, TfModule)
        for parent, child in a.module.edge_ids_of(a)
        if child == "base_link"
    }
    assert parents == {("odomtf", "workspace")}


def test_real_bottle_control_reaches_body_and_both_hand_writers(
    mocker: MockerFixture, tmp_path: Path
) -> None:
    """Clock the actual control path locally, with no network or Jetson runtime."""
    bp = unitree_g1_sonic_wbc.solidify(choices={"backend": "real", "manipulation": "bottle"})
    atoms = {a.name: a for a in bp.active_blueprints}
    control = atoms["ControlCoordinator"]
    (task,) = control.kwargs["tasks"]
    model = tmp_path / "model.onnx"
    model.touch()
    paths = dict.fromkeys(("encoder_onnx", "decoder_onnx", "planner_onnx"), model)
    task = replace(task, params={**task.params, **paths})
    sonic = "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task"
    mocker.patch(f"{sonic}.require_jetson_clocks")
    policy = mocker.patch(f"{sonic}.SonicPipeline").return_value
    policy.step.return_value = DEFAULT_ANGLES_DDS.copy()
    policy.planner_yaw_offset = 0.0
    policy.snapshot.return_value = {}
    mocker.patch.object(
        driver,
        "dds_",
        SimpleNamespace(
            MotorCmd_=SimpleNamespace, MotorCmds_=SimpleNamespace, MotorStates_=SimpleNamespace
        ),
    )
    channels = mocker.patch.object(driver, "channel")
    c = G1Dex1MotorCoordinator(**{**control.kwargs, "tasks": [task]}, rpc_transport=_MemoryRPC)
    body = G1Body(**atoms["g1body"].kwargs, rpc_transport=_MemoryRPC)
    sides = ("left", "right")
    hands = {
        side: driver.Dex1(**atoms[f"{side}_hand/dex1"].kwargs, rpc_transport=_MemoryRPC)
        for side in sides
    }
    writers = {side: Mock() for side in sides}
    channels.ChannelPublisher.side_effect = list(writers.values())
    commands: dict[str, list[JointState]] = {side: [] for side in sides}
    joints: list[JointState] = []
    for port in control.streams:
        c.set_transport(port.name, LocalTransport())
    body.set_transport("joint_state", c.inputs["g1_joint_state"].transport)
    body.set_transport("imu", c.inputs["g1_imu"].transport)
    body.joint_state.subscribe(joints.append)
    c.g1_motor_command.subscribe(body._on_motor_command)
    body_cmds: list[object] = []
    c.g1_motor_command.subscribe(body_cmds.append)
    sample = G1LowStateSnapshot(
        positions=DEFAULT_ANGLES_DDS.tolist(),
        velocities=[0.0] * 29,
        efforts=[0.0] * 29,
        quaternion=(1.0, 0.0, 0.0, 0.0),
        gyroscope=(0.0, 0.0, 0.0),
        accelerometer=(0.0, 0.0, 9.81),
    )

    def feedback() -> None:
        for side, hand in hands.items():
            hand._receive(SimpleNamespace(states=[SimpleNamespace(q=3.0, dq=0.0, tau_est=0.0)]))
            reading = hand.feedback(0.0)
            assert reading is not None
            c.inputs[f"{side}_dex1_joint_state"].transport.publish(reading[2])
        for _ in range(2):
            body._state_received_at = time.monotonic()
            body._publish_motor_state_and_imu(time.time(), "base_link", sample)

    try:
        for side, hand in hands.items():
            hand.connect()
            hand._connected = True
            c.outputs[f"{side}_dex1_position_command"].subscribe(commands[side].append)
        c.start()
        publisher = _wire(body, soft_start_seconds=0.0)
        body._connected = True
        feedback()
        deadline = time.monotonic() + 1.0
        while c.get_tick_count() < 1 and time.monotonic() < deadline:
            feedback()
            time.sleep(0.01)
        assert list(joints[-1].name) == G1_JOINT_NAMES
        assert c.get_tick_count() >= 1
        assert not publisher.frames and not any(commands.values())
        assert c.task_invoke(task.name, "activate", {"ramp_seconds": 0.0})
        c.inputs["left_gripper_command"].transport.publish(Float32(0.0))
        deadline = time.monotonic() + 1.0
        while (
            len(publisher.frames) < 2 or not all(len(m) >= 2 for m in commands.values())
        ) and time.monotonic() < deadline:
            feedback()
            time.sleep(0.01)
        assert len(publisher.frames) >= 2
        assert all(len(messages) >= 2 for messages in commands.values())
        q, _, kp, kd, _ = zip(*publisher.frames[-1], strict=True)
        assert q == pytest.approx(DEFAULT_ANGLES_DDS)
        assert kp == pytest.approx(SONIC_KP)
        assert kd == pytest.approx(SONIC_KD)
        for side, hand in hands.items():
            asyncio.run(hand.handle_position_command(commands[side][-1]))
            sent = writers[side].Write.call_args.args[0].cmds[0]
            assert sent.q == pytest.approx(2.94 if side == "left" else 3.06)
            assert (sent.kp, sent.kd) == (hand.config.kp, hand.config.kd)
            hand.set_estop(True)
            stop = writers[side].Write.call_args.args[0].cmds[0]
            assert (stop.kp, stop.kd, stop.tau) == (0.0, 0.0, 0.0)
        c.set_estop(True)
        time.sleep(0.03)
        frozen_body = len(body_cmds)
        frozen_hands = {side: len(messages) for side, messages in commands.items()}
        time.sleep(0.06)
        feedback()
        time.sleep(0.04)
        assert len(body_cmds) == frozen_body
        assert all(len(commands[side]) == frozen_hands[side] for side in sides)
    finally:
        c.stop()
        body._publisher = body._low_cmd = None
        body.stop()
        for hand in hands.values():
            hand.stop()
