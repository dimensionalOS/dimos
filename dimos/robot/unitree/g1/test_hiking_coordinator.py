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

"""Exercise Hiking through the drive stream and serialized WebXR controller inputs."""

from collections.abc import Iterator
from dataclasses import dataclass, field
from typing import Any
from unittest.mock import PropertyMock

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.hiking.policy import HikingPolicy, Tensor, _Networks
from dimos.control.tick_loop import TickLoop
from dimos.imitation.collection.episode_monitor import EpisodeMonitorModule
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.whole_body_coordinator import G1HikingMotorCoordinator
from dimos.teleop.webxr.controller_types import Hand
from dimos.teleop.webxr.humanoid import HumanoidWebXRTeleopModule


def _encode(images: Tensor) -> Tensor:
    return np.full(128, images[0, -1].mean(), dtype=np.float32)


def _walk(features: Tensor) -> Tensor:
    # Observe the actual depth and velocity reaching the actor via the hip and waist targets.
    action = np.zeros(29, dtype=np.float32)
    action[11] = 0.1 * features[0, 69] * features[0, 768]
    action[8] = 0.1 * features[0, 71]
    return action


@dataclass
class _Rig:
    control: G1HikingMotorCoordinator
    policy: HikingPolicy
    sent: list[MotorCommandArray] = field(default_factory=list)
    now: float = 10.0

    def status(self) -> dict[str, Any]:
        status = self.control.task_invoke("hiking", "status")
        assert isinstance(status, dict)
        return status

    def feedback(self, age: float | None = 0.0, elapsed: float = 0.02) -> None:
        self.now += elapsed
        self.control.g1_joint_state.transport.publish(
            JointState(
                ts=self.now,
                name=G1_JOINT_NAMES,
                position=self.policy.default_q.tolist(),
                velocity=[0.0] * 29,
            )
        )
        self.control.g1_imu.transport.publish(Imu(ts=self.now, frame_id="pelvis"))
        if age is not None:
            self.control.depth_image.transport.publish(
                Image(
                    np.full((270, 480), 1250, dtype=np.uint16),
                    ImageFormat.DEPTH16,
                    "depth_camera",
                    self.now - age,
                )
            )

    def tick(self) -> None:
        loop = self.control._tick_loop
        assert loop is not None
        loop._tick()

    def drive(
        self, vx: float = 0.0, yaw: float = 0.0, *, vy: float = 0.0, age: float | None = 0.0
    ) -> None:
        self.feedback(age)
        self.control.twist_command.transport.publish(
            Twist(linear=[vx, vy, 0.0], angular=[0.0, 0.0, yaw])
        )
        self.tick()

    def check_output(self, vx: float = 0.0, yaw: float = 0.0) -> None:
        state = self.status()
        assert state["fault_reason"] is None
        assert state["command"] == pytest.approx([vx, 0, yaw])
        target = self.policy.default_q.copy()
        # 1250 mm -> 0.5 normalized depth. The waist yaw motor uses the opposite sign.
        target[[0, 12]] += 0.25 * 88 / self.policy.kp[[0, 12]] * [0.05 * vx, -0.1 * yaw]
        assert self.sent[-1].q == pytest.approx(target)
        assert self.sent[-1].kp == pytest.approx(self.policy.kp)
        assert self.sent[-1].kd == pytest.approx(self.policy.kd)


@pytest.fixture
def rig(mocker: MockerFixture, request: pytest.FixtureRequest) -> Iterator[_Rig]:
    stand = _Networks(_encode, lambda _: np.zeros(29, dtype=np.float32))
    policy = HikingPolicy(stand, _Networks(_encode, _walk))
    mocker.patch.object(HikingPolicy, "from_directory", return_value=policy)
    mocker.patch.object(TickLoop, "start")
    mocker.patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
    control = G1HikingMotorCoordinator(
        instance_name="ControlCoordinator",
        tick_rate=50,
        connections=[
            G1WholeBodyConnectionConfig(
                joint_commands={name: PD_INTERFACES for name in G1_JOINT_NAMES}
            )
        ],
        tasks=[
            TaskConfig(
                name="hiking",
                type="g1_hiking",
                joint_names=G1_JOINT_NAMES,
                auto_start=True,
                params={"simulation": False, "commissioning": request.param}
                if hasattr(request, "param")
                else {"simulation": True},
            )
        ],
    )
    rig = _Rig(control, policy)
    mocker.patch("time.perf_counter", side_effect=lambda: rig.now)
    mocker.patch("time.monotonic", side_effect=lambda: rig.now)
    for port in [*control.inputs, *control.outputs]:
        control.set_transport(port, LocalTransport())
    unsubscribe = control.g1_motor_command.subscribe(rig.sent.append)
    try:
        control.start()
        rig.feedback(age=None)
        rig.tick()
        yield rig
    finally:
        unsubscribe()
        control.stop()


def test_desktop_drive_release_and_expiry_with_fresh_feedback(rig: _Rig) -> None:
    assert rig.status()["reference_mode"] == "walk"
    rig.check_output()
    rig.drive(0.8, -1.0)
    rig.check_output(0.5, -0.5)
    rig.drive()
    rig.check_output()
    rig.drive(0.25, 0.2)
    rig.check_output(0.25, 0.2)
    for _ in range(7):
        rig.feedback()
        rig.tick()
    rig.check_output(0.25, 0.2)
    rig.feedback()
    rig.tick()
    rig.check_output()
    assert "expired" in rig.status()["reason"].lower()
    rig.drive(0.3)
    rig.check_output(0.3)


def test_generic_controls_hold_and_resume_require_fresh_drive(rig: _Rig) -> None:
    control = rig.control
    info = control.describe_task("hiking")
    assert info is not None
    assert {"set_mode", "stop_motion", "status"} <= info["commands"].keys()
    (mode,) = info["commands"]["set_mode"]["parameters"]
    assert mode["name"] == "mode" and set(mode["choices"]) == {"hold", "walk"}
    rig.drive(0.4)
    rig.check_output(0.4)
    assert control.task_invoke("hiking", "set_mode", {"mode": "hold"})
    rig.drive(0.4)
    assert rig.status()["reference_mode"] == "hold"
    rig.check_output()
    assert control.task_invoke("hiking", "set_mode", {"mode": "walk"})
    rig.feedback()
    rig.tick()
    rig.check_output()
    rig.drive()
    rig.drive(0.3)
    rig.check_output(0.3)
    control.task_invoke("hiking", "stop_motion")
    rig.feedback()
    rig.tick()
    rig.check_output()


@pytest.mark.parametrize(("vx", "vy"), [(-0.4, 0.0), (0.0, 0.25)])
def test_reverse_and_strafe_never_move_the_robot(rig: _Rig, vx: float, vy: float) -> None:
    rig.drive(0.3)
    rig.check_output(0.3)
    rig.drive(vx, vy=vy)
    rig.check_output()
    assert rig.status()["reason"]


@pytest.mark.parametrize("age", [None, 0.11, -0.05])
def test_missing_or_unsynchronized_depth_cannot_start_motion(rig: _Rig, age: float | None) -> None:
    before = len(rig.sent)
    rig.drive(0.3, age=age)
    assert len(rig.sent) == before + 1
    rig.check_output()
    assert not rig.status()["depth_ready"]
    assert rig.status()["reason"]


def test_camera_loss_requires_neutral_even_if_stick_is_held(rig: _Rig) -> None:
    rig.drive(0.4)
    for _ in range(4):
        rig.drive(0.4, age=None)
    rig.check_output(0.4)
    for _ in range(2):
        rig.drive(0.4, age=None)
    rig.check_output()
    assert not rig.status()["depth_ready"]
    rig.drive(0.4)
    assert rig.status()["depth_ready"]
    rig.check_output()
    rig.drive()
    rig.drive(0.4)
    rig.check_output(0.4)


def test_camera_loss_during_active_command_stops_before_input_expiry(rig: _Rig) -> None:
    rig.drive(0.4)
    rig.check_output(0.4)
    for _ in range(6):
        rig.feedback(age=None)
        rig.tick()
    rig.check_output()
    assert not rig.status()["depth_ready"]
    rig.drive(0.4)
    rig.check_output()


@pytest.fixture
def webxr(rig: _Rig) -> Iterator[HumanoidWebXRTeleopModule]:
    module = HumanoidWebXRTeleopModule(policy="hiking")
    for port in [*module.inputs, *module.outputs]:
        module.set_transport(port, LocalTransport())
    module.set_transport("tele_cmd_vel", rig.control.twist_command.transport)
    module.set_transport("teleop_buttons", rig.control.teleop_buttons.transport)
    try:
        yield module
    finally:
        module.stop()


def _frame(
    rig: _Rig,
    webxr: HumanoidWebXRTeleopModule,
    *,
    forward: float = 0.0,
    turn: float = 0.0,
    r3: bool = False,
    stop: bool = False,
    record: bool = False,
    left_grip: bool = False,
) -> None:
    rig.feedback()
    for side in ("left", "right"):
        joy = Joy(
            ts=rig.now,
            frame_id=side,
            axes=[
                -turn if side == "right" else 0,
                -forward if side == "left" else 0,
                0.75,
                int(left_grip and side == "left"),
            ],
            buttons=[
                0,
                0,
                0,
                int(r3 and side == "right"),
                int(stop or (record and side == "right")),
                int(stop),
            ],
        )
        assert webxr._dispatch_binary_message(joy.lcm_encode())
    webxr._publish_button_state(webxr._controllers[Hand.LEFT], webxr._controllers[Hand.RIGHT])
    rig.tick()


def test_webxr_drive_release_and_r3_edges(rig: _Rig, webxr: HumanoidWebXRTeleopModule) -> None:
    _frame(rig, webxr, forward=1, turn=0.5)
    rig.check_output(0.5, 0.3)
    _frame(rig, webxr)
    rig.check_output()
    _frame(rig, webxr, r3=True)
    _frame(rig, webxr, r3=True, forward=1)
    assert rig.status()["reference_mode"] == "hold"
    rig.check_output()
    _frame(rig, webxr)
    _frame(rig, webxr, r3=True)
    assert rig.status()["reference_mode"] == "walk"
    _frame(rig, webxr, forward=1, turn=-1)
    rig.check_output(0.5, -0.5)


def test_webxr_record_and_direct_grip_do_not_change_drive(
    rig: _Rig, webxr: HumanoidWebXRTeleopModule
) -> None:
    monitor = EpisodeMonitorModule(
        task="G1 hiking teleoperation",
        button_map={"toggle": "A", "discard": "Y"},
        reserved_button_chords=[["A", "B", "X", "Y"], ["A", "X"]],
    )
    monitor.set_transport("status", LocalTransport())
    monitor.set_transport("teleop_buttons", rig.control.teleop_buttons.transport)
    left: list[Float32] = []
    right: list[Float32] = []
    unsubscribe_left = webxr.left_gripper_command.subscribe(left.append)
    unsubscribe_right = webxr.right_gripper_command.subscribe(right.append)
    try:
        monitor.start()
        _frame(rig, webxr, forward=1, record=True, left_grip=True)
        _frame(rig, webxr, forward=1)
        assert monitor.get_status().state == "recording"
        assert [msg.data for msg in left] == [0.25]
        assert not right
        rig.check_output(0.5)
        _frame(rig, webxr, record=True)
        _frame(rig, webxr)
        assert monitor.get_status().episodes_saved == 1
        rig.check_output()
    finally:
        unsubscribe_left()
        unsubscribe_right()
        monitor.stop()


def test_webxr_four_button_stop_latches(rig: _Rig, webxr: HumanoidWebXRTeleopModule) -> None:
    _frame(rig, webxr, forward=1)
    rig.check_output(0.5)
    before = len(rig.sent)
    _frame(rig, webxr, stop=True)
    assert rig.control._estopped and rig.control._tasks_estopped
    _frame(rig, webxr, forward=1)
    assert len(rig.sent) == before
    assert not rig.control.task_invoke("hiking", "activate")
    with pytest.raises(RuntimeError, match="(?i)restart"):
        rig.control.set_estop(False)


def test_bad_future_camera_stamp_does_not_poison_later_frames(rig: _Rig) -> None:
    rig.drive(0.3)
    rig.check_output(0.3)
    rig.drive(0.3, age=-3600)
    rig.check_output()
    rig.drive()
    rig.drive(0.3)
    rig.check_output(0.3)
