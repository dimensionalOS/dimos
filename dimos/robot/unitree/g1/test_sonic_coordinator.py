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

from dataclasses import replace
from pathlib import Path
import platform
import runpy
from unittest.mock import PropertyMock

import pytest

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.sonic.sonic_pipeline import DEFAULT_ANGLES_DDS, SONIC_KD, SONIC_KP
from dimos.control.tick_loop import TickLoop
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.global_config import global_config
from dimos.hardware.hardware_module import Mount
from dimos.hardware.sensors.lidar.pointlio.module import PointLio
from dimos.imitation.collection.episode_monitor import EpisodeMonitorModule
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.protocol.encode.cbor import decode, encode
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.lio import G1Lio
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator, G1PositionCoordinator
from dimos.sim2.camera import SimCamera
from dimos.sim2.livox import LivoxSim
from dimos.sim2.sensors.camera.render_module import CameraRenderModule
from dimos.teleop.webxr.controller_types import Buttons


@pytest.mark.parametrize(
    "policy",
    [
        "sonic",
        "humanoid_gpt",
        "holosoma_local",
        "holosoma_global_mocap",
        "holosoma_global_superodom",
    ],
)
def test_pointlio_validation_reads_sensor_imu_and_preserves_control_source(
    monkeypatch, mocker, policy
):
    monkeypatch.setattr(global_config, "transport", "zenoh")
    mocker.patch(
        "dimos.sim2.scene.SpawnMounts.__getattr__",
        return_value=Mount("apartment/spawns/main", "main"),
    )
    mocker.patch(
        "dimos.utils.data._get_stored_data", side_effect=AssertionError("unexpected asset load")
    )
    bp = runpy.run_path(str(Path(__file__).parent / "blueprints/basic/unitree_g1_sonic_wbc.py"))[
        "unitree_g1_sonic_wbc"
    ].solidify(
        choices={
            "backend": "mujoco",
            "scene": "kitchen_living",
            "policy": policy,
            "localization": "pointlio_validation",
        }
    )
    estimator = next(a for a in bp.active_blueprints if a.module is PointLio)
    lidar = next(a for a in bp.active_blueprints if a.module is LivoxSim)
    adapter = next(a for a in bp.active_blueprints if a.module is G1Lio)
    control = next(a for a in bp.active_blueprints if a.name == "main/ControlCoordinator")
    ports = bp.remapping_map
    assert ports[(estimator.name, "lidar_raw")] == "lidar"
    assert ports[(estimator.name, "imu_raw")] == "main/lidar/imu"
    assert (
        ports.get(("main/g1sonicrecorder", "lidar"), "lidar")
        == ports[(estimator.name, "lidar_raw")]
    )
    assert ports[("main/g1sonicrecorder", "lidar_imu")] == ports[(estimator.name, "imu_raw")]
    assert ports[(control.name, "g1_imu")] == "main/imu"
    assert bp.transport_map[("main/imu", Imu)].topic.queue_capacity == 1
    assert ports[(adapter.name, "lidar_odometry")] == ports[(estimator.name, "odometry")]
    assert ports[(adapter.name, "joint_state")] == ports[(control.name, "g1_joint_state")]
    assert ports[(adapter.name, "initial_world_odometry")] == "odom"
    assert ports[(adapter.name, "pelvis_odometry")] == "main/estimated_odom"
    if policy.startswith("holosoma_"):
        assert ports[(control.name, "g1_odom")] == "odom"
    assert estimator.kwargs["sensor_frame_id"] == "lio_imu"
    assert estimator.kwargs["lidar_meas_cov"] == 100.0
    assert lidar.kwargs["rate_hz"] == estimator.kwargs["scan_rate"] == 20
    assert adapter.kwargs["sensor_frame"] == "main/lio_imu"
    assert adapter.kwargs["world_frame"] == "main/odom"
    assert adapter.kwargs["alignment_source"] == "simulator_truth_once"


@pytest.mark.parametrize("policy", ["holosoma_global_mocap", "holosoma_global_superodom"])
@pytest.mark.parametrize("locomotion", ["procedural", "sonic"])
def test_global_locomotion_choice_keeps_one_controller_and_the_same_inputs(
    monkeypatch, mocker, policy, locomotion
):
    monkeypatch.setattr(global_config, "transport", "zenoh")
    mocker.patch(
        "dimos.sim2.scene.SpawnMounts.__getattr__",
        return_value=Mount("apartment/spawns/main", "main"),
    )
    bp = runpy.run_path(str(Path(__file__).parent / "blueprints/basic/unitree_g1_sonic_wbc.py"))[
        "unitree_g1_sonic_wbc"
    ].solidify(
        choices={
            "backend": "mujoco",
            "scene": "kitchen_living",
            "policy": policy,
            "locomotion": locomotion,
        }
    )

    [control] = [atom for atom in bp.active_blueprints if atom.name == "main/ControlCoordinator"]
    [task] = control.kwargs["tasks"]
    assert task.name == policy
    assert task.type == "g1_holosoma"
    assert task.params["learned_reference"] is (locomotion == "sonic")
    assert task.params["interactive_kitchen"] is (policy == "holosoma_global_mocap")
    assert bp.remapping_map[(control.name, "twist_command")] == "cmd_vel"
    assert bp.remapping_map[(control.name, "g1_odom")] == "odom"


@pytest.mark.parametrize("policy", ["holosoma_global_mocap", "holosoma_global_superodom"])
def test_pointlio_control_consumes_estimate_while_recording_truth_separately(
    monkeypatch, mocker, policy
):
    monkeypatch.setattr(global_config, "transport", "zenoh")
    mocker.patch(
        "dimos.sim2.scene.SpawnMounts.__getattr__",
        return_value=Mount("apartment/spawns/main", "main"),
    )
    mocker.patch(
        "dimos.utils.data._get_stored_data", side_effect=AssertionError("unexpected asset load")
    )
    bp = runpy.run_path(str(Path(__file__).parent / "blueprints/basic/unitree_g1_sonic_wbc.py"))[
        "unitree_g1_sonic_wbc"
    ].solidify(
        choices={
            "backend": "mujoco",
            "scene": "kitchen_living",
            "policy": policy,
            "localization": "pointlio",
        }
    )
    control = next(a for a in bp.active_blueprints if a.name == "main/ControlCoordinator")
    ports = bp.remapping_map
    estimator = next(a for a in bp.active_blueprints if a.module is PointLio)
    assert estimator.kwargs["lidar_meas_cov"] == 100.0
    assert ports[(control.name, "g1_odom")] == "main/estimated_odom"
    imu = decode(encode(bp.transport_map[(ports[(control.name, "g1_imu")], Imu)]))
    assert imu.topic.pattern == "dimos/g1/imu"
    assert imu.topic.queue_capacity == 16
    assert bp.transport_map[("main/joint_state", JointState)].topic.queue_capacity == 1
    assert bp.transport_map[("main/motor_command", MotorCommandArray)].topic.queue_capacity == 1
    assert ports[("main/g1lio", "initial_world_odometry")] == "odom"
    assert ports[("main/g1sonicrecorder", "estimated_odom")] == "main/estimated_odom"
    assert ports.get(("main/g1sonicrecorder", "odom"), "odom") == "odom"
    params = control.kwargs["tasks"][0].params
    assert params["root_source"] == "pointlio"
    assert params["root_alignment_source"] == "simulator_truth_once"
    assert control.module.dedicated_worker


@pytest.fixture(params=["position", "motor"])
def coordinator(mocker, tmp_path, request):
    model = tmp_path / "model.onnx"
    model.touch()
    pipeline = mocker.patch(
        "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task.SonicPipeline"
    ).return_value
    pipeline.step.return_value = DEFAULT_ANGLES_DDS.copy()
    pipeline.snapshot.return_value = {}
    mocker.patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
    mocker.patch.object(TickLoop, "start")  # tick explicitly, with actual routing and arbitration
    declaration = G1WholeBodyConnectionConfig()
    motor = request.param == "motor"
    if motor:
        declaration.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    coordinator_type = G1MotorCoordinator if motor else G1PositionCoordinator
    command_port = "g1_motor_command" if motor else "g1_position_command"
    c = coordinator_type(
        tick_rate=50,
        reading_timeout_s=60,
        connections=[declaration],
        tasks=[
            TaskConfig(
                name="sonic",
                type="g1_sonic_wbc",
                joint_names=G1_JOINT_NAMES,
                auto_start=True,
                params={
                    "simulation": True,
                    "webxr_enabled": True,
                    "auto_arm": True,
                    "auto_dry_run": False,
                    "default_ramp_seconds": 0,
                    "encoder_onnx": model,
                    "decoder_onnx": model,
                    "planner_onnx": model,
                },
            )
        ],
    )
    for port in (
        command_port,
        "g1_joint_state",
        "g1_imu",
        "g1_fault",
        "body_tracking",
        "teleop_buttons",
        "twist_command",
        "joint_command",
        "coordinator_joint_state",
        "coordinator_joint_command",
    ):
        c.set_transport(port, LocalTransport())
    sent = []
    unsubscribe = getattr(c, command_port).subscribe(sent.append)
    try:
        c.start()
        c.g1_joint_state.transport.publish(
            JointState(
                name=G1_JOINT_NAMES, position=DEFAULT_ANGLES_DDS.tolist(), velocity=[0.0] * 29
            )
        )
        c.g1_imu.transport.publish(Imu(orientation=Quaternion(0, 0, 0, 1)))
        yield c, pipeline, sent
    finally:
        unsubscribe()
        c.stop()


def test_coordinator_routes_sonic_named_targets_and_never_holds_after_fault(coordinator):
    c, pipeline, sent = coordinator
    c._tick_loop._tick()
    c._tick_loop._tick()
    assert len(sent) == 2
    command = sent[-1]
    names = G1_JOINT_NAMES if isinstance(command, MotorCommandArray) else command.name
    positions = command.q if isinstance(command, MotorCommandArray) else command.position
    assert dict(zip(names, positions, strict=True)) == pytest.approx(
        dict(zip(G1_JOINT_NAMES, DEFAULT_ANGLES_DDS, strict=True))
    )
    pipeline.step.side_effect = RuntimeError("decoder failed")
    c._tick_loop._tick()
    c._tick_loop._tick()
    assert len(sent) == 2  # no fallback holds masking the failure from the motor deadman
    assert c.task_invoke("sonic", "status")["fault_reason"] == "decoder failed"
    with pytest.raises(RuntimeError, match="restart"):
        c.set_estop(False)


def test_coordinator_estop_cannot_be_cleared_to_resume_sonic(coordinator):
    c, _, sent = coordinator
    c._tick_loop._tick()
    before = len(sent)
    c.set_estop(True)
    c._tick_loop._tick()
    assert len(sent) == before
    with pytest.raises(RuntimeError, match="restart"):
        c.set_estop(False)


@pytest.mark.parametrize("coordinator", ["motor"], indirect=True)
def test_sonic_motor_route_carries_trained_gains_through_control_dry_run_and_disarm(coordinator):
    c, pipeline, sent = coordinator
    c._tick_loop._tick()
    c._tick_loop._tick()
    c.set_dry_run(True)
    pipeline.step.return_value = DEFAULT_ANGLES_DDS.copy() + 0.1
    c._tick_loop._tick()
    c.set_activated(False)
    c._tick_loop._tick()

    assert len(sent) == 4
    for command in sent:
        assert isinstance(command, MotorCommandArray)
        assert command.q == pytest.approx(DEFAULT_ANGLES_DDS.tolist())
        assert command.kp == list(SONIC_KP)
        assert command.kd == list(SONIC_KD)
        assert command.dq == command.tau == [0.0] * 29
    status = c.task_invoke("sonic", "status")
    assert status["control_state"] == "unarmed"
    assert status["command_interface"] == "motor"
    assert status["gain_owner"] == "policy"
    assert c.control_history_status()["frames"] > 0
    assert c.control_history_status()["reason"] is None


@pytest.mark.parametrize("simulation, backend", [("", "G1Body"), ("mujoco", "G1Dex1BodySim")])
def test_blueprint_uses_coordinator_and_the_same_connection_ports(
    monkeypatch, mocker, simulation, backend
):
    monkeypatch.setattr(global_config, "simulation", simulation)
    monkeypatch.setattr(global_config, "transport", "zenoh")
    monkeypatch.setattr(global_config, "scene_package", None)
    # A composition needs the spawn name, not the multi-gigabyte scene asset.
    mocker.patch("dimos.sim2.scene.SpawnMounts.__getattr__", return_value=Mount("main", "main"))
    mocker.patch(
        "dimos.utils.data._get_stored_data", side_effect=AssertionError("unexpected asset load")
    )
    bp = runpy.run_path(str(Path(__file__).parent / "blueprints/basic/unitree_g1_sonic_wbc.py"))[
        "unitree_g1_sonic_wbc"
    ]
    bp = bp.solidify()
    modules = {atom.module.__name__ for atom in bp.active_blueprints}
    assert {
        "G1MotorCoordinator",
        "HumanoidWebXRTeleopModule",
        "G1SonicRecorder",
        backend,
    } <= modules
    assert "G1Walker" not in modules
    assert "MovementManager" not in modules
    assert ("RayTracingVoxelMap" in modules) == bool(simulation)
    assert "G1SonicPolicyModule" not in modules
    atom = next(atom for atom in bp.active_blueprints if atom.module is G1MotorCoordinator)
    assert atom.kwargs["tasks"][0].params["cpu_simulation"] is (
        simulation == "mujoco" and platform.system() == "Darwin"
    )
    assert atom.kwargs["tasks"][0].params["webxr_enabled"] is True
    assert bp.remapping_map[(atom.name, "twist_command")] == "cmd_vel"
    prefix = "main/" if simulation else ""
    assert (
        bp.transport_map[(f"{prefix}joint_command", JointState)].channel
        == "dimos/g1/arm_reference/sensor_msgs.JointState"
    )
    assert bp.transport_map[(f"{prefix}motor_command", MotorCommandArray)].topic.queue_capacity == 1
    assert bp.remapping_map[(atom.name, "g1_motor_command")] == f"{prefix}motor_command"
    assert atom.kwargs["connections"][0].joint_commands == {
        name: PD_INTERFACES for name in G1_JOINT_NAMES
    }
    assert bp.transport_map[("cmd_vel", Twist)].topic.queue_capacity == 1


def test_webxr_button_stream_stops_coordinator_publication(coordinator):
    c, _, sent = coordinator
    c._tick_loop._tick()
    buttons = Buttons()
    buttons.left_primary = buttons.right_primary = True
    buttons.left_secondary = buttons.right_secondary = True
    c.teleop_buttons.transport.publish(buttons)
    assert c._estopped and c._tasks_estopped
    before = len(sent)
    c._tick_loop._tick()
    assert len(sent) == before
    assert c.task_invoke("sonic", "status")["fault_reason"] == "operator stop"


@pytest.mark.parametrize("policy", ["sonic", "humanoid_gpt"])
@pytest.mark.parametrize("backend", ["mujoco", "real"])
def test_policy_choices_preserve_drive_and_recording_controls(monkeypatch, mocker, policy, backend):
    monkeypatch.setattr(global_config, "transport", "zenoh")
    mocker.patch("dimos.sim2.scene.SpawnMounts.__getattr__", return_value=Mount("main", "main"))
    mocker.patch(
        "dimos.utils.data._get_stored_data", side_effect=AssertionError("unexpected asset load")
    )
    bp = runpy.run_path(str(Path(__file__).parent / "blueprints/basic/unitree_g1_sonic_wbc.py"))[
        "unitree_g1_sonic_wbc"
    ].solidify(choices={"backend": backend, "policy": policy})
    control = next(
        atom for atom in bp.active_blueprints if atom.name.endswith("ControlCoordinator")
    )
    headset = next(
        atom for atom in bp.active_blueprints if atom.module.__name__ == "HumanoidWebXRTeleopModule"
    )
    assert bp.remapping_map[(control.name, "twist_command")] == "cmd_vel"
    assert bp.remapping_map[(headset.name, "tele_cmd_vel")] == "cmd_vel"
    assert control.kwargs["tasks"][0].params.get("learned_reference", False) == (
        backend == "mujoco" and policy == "humanoid_gpt"
    )
    prefix = "main/" if backend == "mujoco" else ""
    for port, message in (("joint_state", JointState), ("imu", Imu)):
        deployed = decode(encode(bp.transport_map[(f"{prefix}{port}", message)]))
        assert deployed.topic.queue_capacity == 1
    recorder = next(atom for atom in bp.active_blueprints if atom.module is EpisodeMonitorModule)
    monitor = EpisodeMonitorModule(**recorder.kwargs)
    monitor.set_transport("status", LocalTransport())
    try:
        a = Buttons()
        a.right_primary = True
        monitor._on_buttons(a)
        monitor._on_buttons(Buttons())
        assert monitor.get_status().state == "recording"
        # A+X is a mode change, never an accidental recording save.
        a.left_primary = True
        monitor._on_buttons(a)
        monitor._on_buttons(Buttons())
        assert monitor.get_status().state == "recording"
        a.left_primary = False
        monitor._on_buttons(a)
        monitor._on_buttons(Buttons())
        assert monitor.get_status().state == "idle"
        assert monitor.get_status().episodes_saved == 1
    finally:
        monitor.stop()


def test_usb_wrist_images_have_distinct_recorded_topics_and_explicit_devices(monkeypatch, mocker):
    monkeypatch.setattr(global_config, "transport", "zenoh")
    mocker.patch("dimos.sim2.scene.SpawnMounts.__getattr__", return_value=Mount("main", "main"))
    mocker.patch(
        "dimos.utils.data._get_stored_data", side_effect=AssertionError("unexpected asset load")
    )
    bp = runpy.run_path(str(Path(__file__).parent / "blueprints/basic/unitree_g1_sonic_wbc.py"))[
        "unitree_g1_sonic_wbc"
    ].solidify(choices={"backend": "real", "wrist_cameras": "usb"})
    # Validate camera config without loading the body's multi-gigabyte USD asset.
    cameras = tuple(atom for atom in bp.active_blueprints if atom.name.endswith("_wrist"))
    assert len(cameras) == 2
    parser = BlueprintConfigParser(replace(bp, blueprints=cameras))
    defaults = parser.parse([], environ={})
    for side, device in (("left", "JR0001"), ("right", "JR0002")):
        assert defaults.module_configs[f"{side}_wrist"]["hardware"]["camera_index"] == (
            f"/dev/v4l/by-id/usb-{device}_{device}_{device}-video-index0"
        )
    parsed = parser.parse(
        [
            "--left-wrist.hardware.camera-index",
            "/dev/v4l/by-path/test-left-video-index0",
            "--right-wrist.hardware.camera-index",
            "/dev/v4l/by-path/test-right-video-index0",
        ],
        environ={},
    )
    recorder = next(
        atom for atom in bp.active_blueprints if atom.module.__name__ == "G1SonicRecorder"
    )
    # Image declarations include optional survey streams. Verify the actual
    # recording subscriptions for the ordinary hardware composition.
    module = recorder.module(**recorder.kwargs)
    try:
        active = module._data_ports()
        inputs = {
            port.name
            for port in recorder.streams
            if port.direction == "in" and port.type is Image and port.name in active
        }
    finally:
        module.stop()
    assert inputs == {"color_image", "left_wrist_image", "right_wrist_image"}
    for side in ("left", "right"):
        name = f"{side}_wrist"
        assert (
            parsed.module_configs[name]["hardware"]["camera_index"]
            == f"/dev/v4l/by-path/test-{side}-video-index0"
        )
        assert bp.remapping_map[(name, "color_image")] == f"{name}_image"
        assert bp.remapping_map[(name, "camera_info")] == f"{name}_camera_info"
        assert f"{name}_image" in recorder.kwargs["poseless_streams"]
        assert parsed.module_configs[name]["transform"] is None


@pytest.mark.parametrize(
    "policy",
    [
        "sonic",
        "humanoid_gpt",
        "holosoma_local",
        "holosoma_global_mocap",
        "holosoma_global_superodom",
    ],
)
@pytest.mark.parametrize(
    "scene, scene_module, world_frame",
    [("office_555", "Office555", "office_555"), ("kitchen_living", "KitchenLiving", "apartment")],
)
def test_sim_cameras_have_distinct_optical_frames_and_feed_all_recording_inputs(
    monkeypatch, mocker, policy, scene, scene_module, world_frame
):
    monkeypatch.setattr(global_config, "transport", "zenoh")
    mocker.patch(
        "dimos.utils.data._get_stored_data", side_effect=AssertionError("unexpected asset load")
    )
    bp = runpy.run_path(str(Path(__file__).parent / "blueprints/basic/unitree_g1_sonic_wbc.py"))[
        "unitree_g1_sonic_wbc"
    ].solidify(choices={"backend": "mujoco", "policy": policy, "scene": scene})
    assert scene_module in {atom.module.__name__ for atom in bp.active_blueprints}
    mapper = next(
        atom for atom in bp.active_blueprints if atom.module.__name__ == "RayTracingVoxelMap"
    )
    assert mapper.kwargs["world_frame"] == world_frame
    control = next(atom for atom in bp.active_blueprints if atom.name == "main/ControlCoordinator")
    assert control.kwargs["connections"][0].imu_frame == "main/base_link"
    assert bp.remapping_map[(control.name, "twist_command")] == "cmd_vel"
    assert control.kwargs["tasks"][0].params.get("learned_reference", False) == (
        policy in ("holosoma_local", "humanoid_gpt")
    )
    if policy.startswith("holosoma_"):
        assert control.module.__name__ == "G1Dex1MotorCoordinator"
        task = control.kwargs["tasks"][0]
        assert task.type == "g1_holosoma"
        assert task.params["variant"] == policy.removeprefix("holosoma_")
        assert task.params["pelvis_frame"] == "main/base_link"
        assert bp.remapping_map[(control.name, "g1_odom")] == "odom"
        body = next(
            atom for atom in bp.active_blueprints if atom.module.__name__ == "G1Dex1BodySim"
        )
        assert body.kwargs["plant"] == "model15"
        assert body.kwargs["kp"] is None  # model owns gains in every motor message
    cameras = tuple(atom for atom in bp.active_blueprints if atom.module is SimCamera)
    assert len(cameras) == 3
    assert all(atom.kwargs["shared_renderer"] for atom in cameras)
    renderers = [atom for atom in bp.active_blueprints if atom.module is CameraRenderModule]
    assert len(renderers) == 1
    requests = {
        name[1:] if name.startswith("/") else f"main/{name}"
        for name in renderers[0].kwargs["cameras"]
    }
    expected = {atom.name for atom in cameras}
    if scene == "kitchen_living" and policy == "holosoma_global_mocap":
        expected.add("overhead/simcameramodule")
    assert requests == expected
    assert requests <= {atom.name for atom in bp.active_blueprints}
    optical_frames = {SimCamera.frame_ids_of(atom)["camera_optical"] for atom in cameras}
    assert optical_frames == {
        f"main/{mount}/camera_optical"
        for mount in ("camera", "left_wrist_camera", "right_wrist_camera")
    }
    outputs = {bp.remapping_map.get((atom.name, "color_image"), "color_image") for atom in cameras}
    recorder = next(
        atom for atom in bp.active_blueprints if atom.module.__name__ == "G1SonicRecorder"
    )
    assert outputs == {
        bp.remapping_map.get((recorder.name, port), port)
        for port in ("color_image", "left_wrist_image", "right_wrist_image")
    }
    assert (
        len({bp.remapping_map.get((atom.name, "camera_info"), "camera_info") for atom in cameras})
        == 3
    )


def test_stationary_switch_choice_keeps_one_control_worker_and_all_cameras(monkeypatch, mocker):
    monkeypatch.setattr(global_config, "transport", "zenoh")
    mocker.patch("dimos.sim2.scene.SpawnMounts.__getattr__", return_value=Mount("main", "main"))
    mocker.patch(
        "dimos.utils.data._get_stored_data", side_effect=AssertionError("unexpected asset load")
    )
    meta = runpy.run_path(str(Path(__file__).parent / "blueprints/basic/unitree_g1_sonic_wbc.py"))[
        "unitree_g1_sonic_wbc"
    ]
    bp = meta.solidify(
        choices={"backend": "mujoco", "policy": "sonic", "switching": "stationary_hgpt"}
    )
    controls = [a for a in bp.active_blueprints if a.module is G1MotorCoordinator]
    assert len(controls) == 1
    control = controls[0]
    assert control.module.dedicated_worker
    assert [t.type for t in control.kwargs["tasks"]] == ["g1_sonic_wbc"]
    assert [t.type for t in control.kwargs["standby_tasks"]] == ["g1_humanoid_gpt"]
    assert bp.remapping_map[(control.name, "g1_support_state")] == "main/support_state"
    recorder = next(a for a in bp.active_blueprints if a.module.__name__ == "G1SonicRecorder")
    for port in ("policy_command_record", "support_state"):
        assert bp.remapping_map.get((recorder.name, port), port) == f"main/{port}"
        assert port in recorder.kwargs["poseless_streams"]
    assert (
        bp.remapping_map.get((control.name, "policy_command_record"))
        == "main/policy_command_record"
    )
    body = next(a for a in bp.active_blueprints if a.module.__name__ == "G1Dex1BodySim")
    assert body.kwargs["plant"] == "model15"
    assert body.kwargs["contact_rate_hz"] == 50
    cameras = [a for a in bp.active_blueprints if a.module is SimCamera]
    assert len(cameras) == 3
    assert all(a.kwargs["shared_renderer"] for a in cameras)
    assert len([a for a in bp.active_blueprints if a.module is CameraRenderModule]) == 1
    ordinary = meta.solidify(choices={"backend": "mujoco", "policy": "sonic"})
    default_control = next(a for a in ordinary.active_blueprints if a.module is G1MotorCoordinator)
    assert default_control.kwargs["standby_tasks"] == []


def test_teleop_control_command_handles_status_disarm_activate_and_estop(coordinator):
    import json

    from dimos.msgs.std_msgs.String import String

    c, _, _ = coordinator
    published: list[dict[str, object]] = []
    c.set_transport("teleop_status", LocalTransport())
    c.teleop_status.subscribe(lambda msg: published.append(json.loads(msg.data)))

    c._on_teleop_control_command(String(data='{"action":"status"}'))
    assert published and published[-1]["type"] == "teleop_status"
    assert published[-1]["control_state"] == "initializing"
    c._tick_loop._tick()
    c._on_teleop_control_command(String(data='{"action":"status"}'))
    assert published[-1]["control_state"] == "control"
    assert published[-1]["dry_run"] is False

    c._on_teleop_control_command(String(data='{"action":"disarm"}'))
    assert published[-1]["control_state"] == "unarmed"

    c._on_teleop_control_command(String(data='{"action":"activate"}'))
    assert published[-1]["dry_run"] is False
    assert published[-1]["control_state"] in ("initializing", "control")
    assert published[-1]["action_error"] is None

    c._on_teleop_control_command(String(data='{"action":"estop"}'))
    assert c._estopped is True
    assert published[-1]["estopped"] is True
