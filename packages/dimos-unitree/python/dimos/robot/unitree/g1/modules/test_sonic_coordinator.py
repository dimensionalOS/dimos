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

from pathlib import Path
import platform
import runpy
from unittest.mock import PropertyMock

import pytest

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.sonic.sonic_pipeline import DEFAULT_ANGLES_DDS
from dimos.control.tick_loop import TickLoop
from dimos.core.global_config import global_config
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.modules.sonic_coordinator import (
    G1SonicCoordinator,
    G1SonicMotorCoordinator,
)


@pytest.fixture
def coordinator(mocker, tmp_path, request):
    model = tmp_path / "model.onnx"
    model.touch()
    pipeline = mocker.patch(
        "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task.SonicPipeline"
    ).return_value
    pipeline.step.return_value = DEFAULT_ANGLES_DDS.copy()
    pipeline.snapshot.return_value = {}
    pipeline.has_upper_body_wire17 = False
    mocker.patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
    mocker.patch.object(TickLoop, "start")  # tick explicitly, with actual routing and arbitration
    motor = getattr(request, "param", False)
    kind = G1SonicMotorCoordinator if motor else G1SonicCoordinator
    channel = "g1_motor_command" if motor else "g1_position_command"
    connection = G1WholeBodyConnectionConfig()
    if motor:
        connection.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    c = kind(
        instance_name="ControlCoordinator",
        tick_rate=50,
        reading_timeout_s=60,
        connections=[connection],
        tasks=[
            TaskConfig(
                name="sonic",
                type="g1_sonic_wbc",
                joint_names=G1_JOINT_NAMES,
                auto_start=True,
                params={
                    "simulation": True,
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
        channel,
        "g1_joint_state",
        "g1_imu",
        "g1_fault",
        "twist_command",
        "joint_command",
        "coordinator_joint_state",
        "coordinator_joint_command",
    ):
        c.set_transport(port, LocalTransport())
    sent = []
    unsubscribe = getattr(c, channel).subscribe(sent.append)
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
    assert dict(zip(sent[-1].name, sent[-1].position, strict=True)) == pytest.approx(
        dict(zip(G1_JOINT_NAMES, DEFAULT_ANGLES_DDS, strict=True))
    )
    pipeline.step.side_effect = RuntimeError("decoder failed")
    c._tick_loop._tick()
    c._tick_loop._tick()
    assert len(sent) == 2  # no fallback holds masking the failure from the motor deadman
    assert c.task_invoke("sonic", "status")["fault_reason"] == "decoder failed"
    with pytest.raises(RuntimeError, match="restart"):
        c.set_estop(False)


@pytest.mark.parametrize("coordinator", [False, True], indirect=True)
def test_coordinator_estop_cannot_be_cleared_to_resume_sonic(coordinator):
    c, _, sent = coordinator
    c._tick_loop._tick()
    before = len(sent)
    c.set_estop(True)
    c._tick_loop._tick()
    assert len(sent) == before
    with pytest.raises(RuntimeError, match="restart"):
        c.set_estop(False)


@pytest.mark.parametrize("coordinator", [False, True], indirect=True)
def test_removing_the_sonic_task_stops_publication_of_fallback_holds(coordinator):
    c, _, sent = coordinator
    c._tick_loop._tick()
    c._tick_loop._tick()
    before = len(sent)
    task = c._sonic_task
    assert c.remove_task("sonic") is True
    assert c._sonic_task is None
    assert task.fault_reason is not None
    c._tick_loop._tick()
    c._tick_loop._tick()
    assert len(sent) == before  # the deadman is no longer fed by fallback holds
    assert c.remove_task("sonic") is False


@pytest.mark.parametrize(
    "simulation, backend", [("", "G1WholeBodyConnection"), ("mujoco", "MujocoG1Connection")]
)
def test_blueprint_uses_coordinator_and_the_same_connection_ports(
    monkeypatch, mocker, simulation, backend
):
    monkeypatch.setattr(global_config, "simulation", simulation)
    mocker.patch("os.cpu_count", return_value=8)
    monkeypatch.setattr("sys.platform", "linux")
    monkeypatch.setattr(global_config, "transport", "zenoh")
    monkeypatch.setattr(global_config, "scene_package", None)
    mocker.patch("dimos.utils.data.get_data", side_effect=AssertionError("unexpected asset load"))
    bp = runpy.run_path(
        str(Path(__file__).parents[1] / "blueprints/basic/unitree_g1_sonic_wbc.py")
    )["unitree_g1_sonic_wbc"]
    bp = bp.solidify()
    modules = {atom.module.__name__ for atom in bp.active_blueprints}
    kind = G1SonicCoordinator if simulation else G1SonicMotorCoordinator
    assert {kind.__name__, "MovementManager", backend} <= modules
    assert "G1SonicPolicyModule" not in modules
    atom = next(atom for atom in bp.active_blueprints if atom.module is kind)
    assert atom.kwargs["tasks"][0].params["cpu_simulation"] is (
        simulation == "mujoco" and platform.system() == "Darwin"
    )
    assert bp.remapping_map[("ControlCoordinator", "twist_command")] == "cmd_vel"
    assert (
        bp.transport_map[("joint_command", JointState)].channel
        == "dimos/g1/arm_reference/sensor_msgs.JointState"
    )
    if simulation:
        assert bp.transport_map[("g1_position_command", JointState)].topic.queue_capacity == 1
    else:
        assert bp.transport_map[("g1_motor_command", MotorCommandArray)].topic.queue_capacity == 1
        assert atom.kwargs["connections"][0].joint_commands == {
            name: PD_INTERFACES for name in G1_JOINT_NAMES
        }
        assert atom.kwargs["tasks"][0].params["walk_arm_guard"]
        body = next(atom for atom in bp.active_blueprints if atom.module.__name__ == backend)
        connection = G1WholeBodyConnectionConfig(**body.kwargs)
        assert connection.feedback_rate_hz == 100
        assert connection.publish_rate_hz == 500
        assert (connection.feedback_cpu, connection.writer_cpu) == (6, 7)
        assert atom.kwargs["control_cpu"] == (4, 5)
        assert body.kwargs["joint_commands"] == atom.kwargs["connections"][0].joint_commands
    assert bp.transport_map[("cmd_vel", Twist)].topic.queue_capacity == 1


@pytest.mark.parametrize("coordinator", [True], indirect=True)
def test_motor_coordinator_publishes_all_gains_and_clipped_effort_together(coordinator):
    from dimos.control.sonic.sonic_pipeline import SONIC_KD, SONIC_KP

    c, pipeline, sent = coordinator
    c._tick_loop._tick()
    target = DEFAULT_ANGLES_DDS.copy()
    target[10] = c._sonic_task._position_upper[10] + 0.1
    pipeline.step.return_value = target
    c._tick_loop._tick()
    assert len(sent) == 2
    cmd = sent[-1]
    assert cmd.q[10] == pytest.approx(c._sonic_task._position_upper[10])
    assert cmd.tau[10] == pytest.approx(0.1 * SONIC_KP[10])
    assert cmd.kp == pytest.approx(SONIC_KP)
    assert cmd.kd == pytest.approx(SONIC_KD)
    assert cmd.dq == pytest.approx([0.0] * 29)


def test_desktop_selectors_come_from_the_running_sonic_task(coordinator):
    c, _, _ = coordinator
    commands = c.describe_task("sonic")["commands"]
    assert commands["play_motion_clip"]["parameters"][0]["choices_from"] == "list_motion_clips"
    assert (
        commands["set_locomotion_mode"]["parameters"][0]["choices_from"] == "list_locomotion_modes"
    )
    assert {"stop_motion", "activate", "status"} <= commands.keys()
