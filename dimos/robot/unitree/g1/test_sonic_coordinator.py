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
from dimos.control.coordinator import TaskConfig
from dimos.control.sonic.sonic_pipeline import DEFAULT_ANGLES_DDS
from dimos.control.tick_loop import TickLoop
from dimos.core.global_config import global_config
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.sonic_coordinator import G1SonicCoordinator
from dimos.teleop.webxr.controller_types import Buttons


@pytest.fixture
def coordinator(mocker, tmp_path):
    model = tmp_path / "model.onnx"
    model.touch()
    pipeline = mocker.patch(
        "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task.SonicPipeline"
    ).return_value
    pipeline.step.return_value = DEFAULT_ANGLES_DDS.copy()
    pipeline.snapshot.return_value = {}
    mocker.patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
    mocker.patch.object(TickLoop, "start")  # tick explicitly, with actual routing and arbitration
    c = G1SonicCoordinator(
        tick_rate=50,
        reading_timeout_s=60,
        connections=[G1WholeBodyConnectionConfig()],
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
        "g1_position_command",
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
    unsubscribe = c.g1_position_command.subscribe(sent.append)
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


def test_coordinator_estop_cannot_be_cleared_to_resume_sonic(coordinator):
    c, _, sent = coordinator
    c._tick_loop._tick()
    before = len(sent)
    c.set_estop(True)
    c._tick_loop._tick()
    assert len(sent) == before
    with pytest.raises(RuntimeError, match="restart"):
        c.set_estop(False)


@pytest.mark.parametrize(
    "simulation, backend", [("", "G1WholeBodyConnection"), ("mujoco", "MujocoG1Connection")]
)
def test_blueprint_uses_coordinator_and_the_same_connection_ports(
    monkeypatch, mocker, simulation, backend
):
    monkeypatch.setattr(global_config, "simulation", simulation)
    monkeypatch.setattr(global_config, "transport", "zenoh")
    monkeypatch.setattr(global_config, "scene_package", None)
    mocker.patch("dimos.utils.data.get_data", side_effect=AssertionError("unexpected asset load"))
    bp = runpy.run_path(str(Path(__file__).parent / "blueprints/basic/unitree_g1_sonic_wbc.py"))[
        "unitree_g1_sonic_wbc"
    ]
    bp = bp.solidify()
    modules = {atom.module.__name__ for atom in bp.active_blueprints}
    assert {"G1SonicCoordinator", "MovementManager", backend} <= modules
    assert "G1SonicPolicyModule" not in modules
    atom = next(atom for atom in bp.active_blueprints if atom.module is G1SonicCoordinator)
    assert atom.kwargs["tasks"][0].params["cpu_simulation"] is (
        simulation == "mujoco" and platform.system() == "Darwin"
    )
    assert bp.remapping_map[("ControlCoordinator", "twist_command")] == "cmd_vel"
    assert (
        bp.transport_map[("joint_command", JointState)].channel
        == "dimos/g1/arm_reference/sensor_msgs.JointState"
    )
    assert bp.transport_map[("g1_position_command", JointState)].topic.queue_capacity == 1
    assert bp.transport_map[("cmd_vel", Twist)].topic.queue_capacity == 1


def test_webxr_button_stream_stops_coordinator_publication(coordinator):
    c, _, sent = coordinator
    c._tick_loop._tick()
    buttons = Buttons()
    buttons.left_primary = buttons.right_primary = True
    buttons.left_secondary = buttons.right_secondary = True
    c.teleop_buttons.transport.publish(buttons)
    before = len(sent)
    c._tick_loop._tick()
    assert len(sent) == before
    assert c.task_invoke("sonic", "status")["fault_reason"] == "operator stop"
