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

"""Tests for ``A1ZConnection`` against a fake SDK, with no arm attached.

The fake stands in for the a1z SDK's ``ArmRobot`` where the module opens it
and records what the module does to it. Every port gets an in-process
transport, and the robot model is a small URDF written here, so nothing
touches a CAN bus.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.a1z import connection
from dimos.robot.manipulators.a1z.connection import A1ZConnection, A1ZError
from dimos.utils.testing.waiting import wait_until

PORT = "can9"
# Long enough that the deadman never halts mid-test.
DEADMAN_S = 5.0
KP = [80.0, 80.0, 80.0, 50.0, 20.0, 20.0]
KD = [3.0, 3.0, 3.0, 0.7, 0.4, 0.4]


class FakeMotor:
    def __init__(self, name: str, calls: list[tuple[Any, ...]]) -> None:
        self.name = name
        self.last_feedback: object | None = object()
        self._calls = calls

    def disable(self) -> None:
        self._calls.append(("disable", self.name))


class FakeArm:
    """An A1Z at rest, at the end of ``get_a1z_robot``, motors off.

    Every call is kept in ``calls``. ``state`` is what ``get_joint_state``
    returns: positions (rad), speeds (rad/s), torques (N·m) and motor codes.
    ``move_joints`` puts the arm at its target at once; ``gripper_open`` is
    the gripper's reported opening, 0 to 1.
    """

    def __init__(self) -> None:
        self.calls: list[tuple[Any, ...]] = []
        self.running = False
        self.estopped = False
        self.zero_gravity_mode = False
        self._gravity = 1.0
        self._gravity_torque_scale: Any = np.ones(6, dtype=float)
        self.state: dict[str, Any] = {
            "pos": np.zeros(6),
            "vel": np.zeros(6),
            "eff": np.zeros(6),
            "error_codes": np.ones(6, dtype=int),
        }
        self.gripper_open = 0.3
        arm = [FakeMotor(f"joint{joint_index}", self.calls) for joint_index in range(1, 7)]
        self._motor_chain = SimpleNamespace(_motor_a_list=arm[:3], _motor_b_list=arm[3:])
        self.gripper = SimpleNamespace(
            _motor=FakeMotor("gripper", self.calls), get_feedback_norm=lambda: self.gripper_open
        )
        self._bus = SimpleNamespace(shutdown=lambda: self.calls.append(("shutdown",)))

    @property
    def is_running(self) -> bool:
        return self.running

    @property
    def is_estopped(self) -> bool:
        return self.estopped

    @property
    def gravity_comp_factor(self) -> float:
        return self._gravity

    @gravity_comp_factor.setter
    def gravity_comp_factor(self, value: float) -> None:
        self._gravity = value
        self.calls.append(("gravity", value))

    def start(self, initial_kp: Any = None, initial_kd: Any = None) -> None:
        self.running, self.estopped = True, False
        self.calls.append(("start", list(initial_kp), list(initial_kd)))

    def stop(self) -> None:
        self.running = False
        self.calls.append(("stop",))

    def estop(self) -> None:
        self.estopped = True
        self.calls.append(("estop",))

    def release(self) -> None:
        self.estopped = False
        self.calls.append(("release",))

    def set_gravity_mode(self, enabled: bool) -> None:
        self.calls.append(("set_gravity_mode", bool(enabled)))

    def set_gripper_free_drive(self, enabled: bool) -> None:
        self.calls.append(("set_gripper_free_drive", bool(enabled)))

    def get_robot_info(self) -> dict[str, Any]:
        return {"default_kp": np.asarray(KP), "default_kd": np.asarray(KD)}

    def get_joint_state(self) -> dict[str, Any]:
        return {key: value.copy() for key, value in self.state.items()}

    def command_joint_state(self, state: dict[str, Any]) -> None:
        self.calls.append(("hold", list(state["pos"]), list(state["kp"]), self._gravity))

    def command_joint_pos(self, positions: Any) -> None:
        self.calls.append(("command_joint_pos", [float(p) for p in positions]))

    def move_joints(self, positions: Any, speed: float = 0.5) -> None:
        self.calls.append(("move_joints", [float(p) for p in positions], speed))
        self.state["pos"] = np.asarray(positions, dtype=float)

    def command_gripper(self, position: float) -> None:
        self.calls.append(("command_gripper", position))

    def sent(self, name: str) -> list[tuple[Any, ...]]:
        """The arguments of each call to ``name`` so far, oldest first."""
        return [call[1:] for call in self.calls if call[0] == name]


class LocalTransport:
    """An in-process transport: publishing calls every subscriber at once."""

    def __init__(self) -> None:
        self.sent: list[Any] = []
        self.subscribers: list[Callable[[Any], Any]] = []

    def broadcast(self, selfstream: Any, value: Any) -> None:
        self.sent.append(value)
        for cb in list(self.subscribers):
            cb(value)

    def publish(self, value: Any) -> None:
        self.broadcast(None, value)

    def subscribe(self, cb: Callable[[Any], Any], selfstream: Any = None) -> Callable[[], None]:
        self.subscribers.append(cb)
        return lambda: self.subscribers.remove(cb)

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass


def a1z_like_model(tmp_path: Path) -> RobotModel:
    """A stand-in for the A1Z's model: arm_joint1 to arm_joint6, each within
    2 rad of 0 at up to 3 rad/s, and a gripper opening from 0 to 0.1 m."""
    limit = '<limit lower="-2" upper="2" velocity="3" effort="20"/>'
    joints = [
        f'<joint name="arm_joint{i}" type="revolute"><parent link="link{i - 1}"/>'
        f'<child link="link{i}"/>{limit}</joint>'
        for i in range(1, 7)
    ]
    joints.append(
        '<joint name="gripper" type="prismatic"><parent link="link6"/><child link="jaw"/>'
        '<limit lower="0" upper="0.1" velocity="0" effort="0"/></joint>'
    )
    links = ['<link name="jaw"/>', *(f'<link name="link{i}"/>' for i in range(7))]
    path = tmp_path / "a1z.urdf"
    path.write_text(f'<robot name="a1z">{"".join(links)}{"".join(joints)}</robot>')
    return RobotModel.from_file(path)


class Rig:
    """One ``A1ZConnection`` on a fake SDK, with an in-process transport on every port."""

    def __init__(self, module: A1ZConnection, arm: FakeArm) -> None:
        self.module = module
        self.arm = arm
        self.ports = {name: LocalTransport() for name in {**module.inputs, **module.outputs}}
        for name, transport in self.ports.items():
            module.set_transport(name, transport)  # type: ignore[arg-type]

    def move(self, **positions: float) -> None:
        """Send targets in rad (m for the gripper) on ``position_command``, e.g. ``move(arm_joint1=0.2)``."""
        names = [f"arm/{joint}" for joint in positions]
        self.ports["position_command"].publish(
            JointState(name=names, position=list(positions.values()))
        )

    def readings(self) -> list[JointState]:
        return list(self.ports["joint_state"].sent)

    def last_error(self) -> str:
        return str(self.module.status().last_error)


@pytest.fixture
def rig(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Iterator[Callable[..., Rig]]:
    """Build an ``A1ZConnection`` with its gripper on a fake SDK, start it,
    and stop every one at the end of the test."""
    # One gravity ramp step, and quick samples.
    monkeypatch.setattr(connection, "_STARTUP_SAMPLE_PERIOD_S", 0.001)
    monkeypatch.setattr(connection, "_STARTUP_RAMP_DURATION_S", 0.0)
    made: list[Rig] = []

    def build(arm: FakeArm | None = None, **config: Any) -> Rig:
        fake = arm or FakeArm()
        monkeypatch.setattr(connection, "_open_sdk", lambda port, **_: fake)
        config.setdefault("deadman_timeout_s", DEADMAN_S)
        module = A1ZConnection(can_port=PORT, model=a1z_like_model(tmp_path), **config)
        made.append(Rig(module, fake))
        module.start()
        return made[-1]

    yield build
    for each in made:
        each.module.stop()


def test_start_holds_the_arm_where_it_is_before_gravity_comes_in(rig: Callable[..., Rig]) -> None:
    arm = FakeArm()
    arm.state["pos"] = np.array([0.1, 0.5, -0.5, 0.0, 0.0, 0.0])
    r = rig(arm, home=None)
    # Gravity off, the loop started with no stiffness and half damping, every
    # motor heard, then held where it is at full stiffness with gravity still off.
    assert arm.calls[:3] == [
        ("gravity", 0.0),
        ("start", [0.0] * 6, [k / 2 for k in KD]),
        ("hold", [0.1, 0.5, -0.5, 0.0, 0.0, 0.0], KP, 0.0),
    ]
    # Gravity stays off a few samples, then ramps in to the full factor.
    assert [args[0] for args in arm.sent("gravity")] == [0.0] * 6 + [1.0]
    assert arm.sent("move_joints") == []
    assert r.module.status().last_error is None


def test_joint_targets_go_out_in_radians_within_the_jump_guard(rig: Callable[..., Rig]) -> None:
    r = rig()
    r.move(arm_joint1=0.2, arm_joint6=-0.1)
    # A joint left out stays where it is.
    assert r.arm.sent("command_joint_pos")[-1] == ([0.2, 0.0, 0.0, 0.0, 0.0, -0.1],)
    # 3 rad/s for 0.1 s allows 0.3 rad from where joint 3 is (0).
    sent = len(r.arm.sent("command_joint_pos"))
    r.move(arm_joint3=0.4)
    assert "arm/arm_joint3 told 0.400 rad" in r.last_error()
    # The refused target halts: the arm is held where it is.
    assert r.arm.sent("command_joint_pos")[sent:] == [([0.0] * 6,)]


def test_joint_state_names_each_joint_with_its_position_speed_and_torque(
    rig: Callable[..., Rig],
) -> None:
    r = rig()
    r.arm.state["pos"] = np.array([1.5, 0.5, -0.5, 0.0, 0.0, 0.0])
    r.arm.state["vel"] = np.array([0.25, 0.0, 0.0, 0.0, 0.0, -0.5])
    r.arm.state["eff"] = np.array([2.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    def moved() -> list[JointState]:
        return [m for m in r.readings() if len(m.name) == 6 and m.position[0] > 1.0]

    wait_until(lambda: bool(moved()), timeout=2.0)
    msg = moved()[0]
    assert msg.name == [f"arm/arm_joint{i}" for i in range(1, 7)]
    assert msg.position == pytest.approx([1.5, 0.5, -0.5, 0, 0, 0])
    assert msg.velocity == pytest.approx([0.25, 0, 0, 0, 0, -0.5])
    assert msg.effort == pytest.approx([2.0, 0, 0, 0, 0, 0])


def test_the_gripper_goes_out_as_a_fraction_and_comes_in_in_metres(
    rig: Callable[..., Rig],
) -> None:
    r = rig()
    r.move(gripper=0.05)
    r.move(gripper=0.05)
    r.move(gripper=0.1)
    # Sent only when it changes; the gripper alone moves no arm joint.
    assert r.arm.sent("command_gripper") == [(0.5,), (1.0,)]
    assert r.arm.sent("command_joint_pos") == []
    wait_until(lambda: any(m.name == ["arm/gripper"] for m in r.readings()), timeout=2.0)
    gripper = next(m for m in r.readings() if m.name == ["arm/gripper"])
    assert gripper.position == pytest.approx([0.03])


def test_the_deadman_holds_the_arm_where_it_is(rig: Callable[..., Rig]) -> None:
    r = rig(deadman_timeout_s=0.05)
    r.move(arm_joint1=0.1)
    wait_until(lambda: r.module.status().deadman_fired, timeout=2.0)
    assert r.arm.sent("command_joint_pos") == [([0.1, 0.0, 0.0, 0.0, 0.0, 0.0],), ([0.0] * 6,)]


def test_an_arm_the_sdk_stopped_takes_no_command_until_its_errors_are_cleared(
    rig: Callable[..., Rig],
) -> None:
    r = rig()
    r.arm.estopped = True
    wait_until(lambda: "soft e-stop" in r.last_error(), timeout=2.0)
    r.move(arm_joint1=0.1)
    assert r.arm.sent("command_joint_pos") == []

    r.module.clear_errors()
    # Released, and held where it is.
    assert r.arm.calls[-2:] == [("release",), ("command_joint_pos", [0.0] * 6)]
    r.move(arm_joint1=0.1)
    assert r.arm.sent("command_joint_pos")[-1] == ([0.1, 0.0, 0.0, 0.0, 0.0, 0.0],)


def test_a_failed_start_takes_gravity_away_then_turns_the_motors_off(
    rig: Callable[..., Rig],
) -> None:
    arm = FakeArm()
    # Joint 3 is moving: the start refuses it.
    arm.state["vel"][2] = 0.75
    with pytest.raises(A1ZError, match="arm_joint3 moves at 0.750 rad/s"):
        rig(arm)
    after = arm.calls[arm.calls.index(("estop",)) - 1 :]
    disables = [("disable", f"joint{i}") for i in range(1, 7)] + [("disable", "gripper")]
    assert after == [("gravity", 0.0), ("estop",), ("stop",), *disables, *disables, ("shutdown",)]


def test_with_a_home_the_arm_goes_there_at_start_and_before_its_motors_turn_off(
    rig: Callable[..., Rig],
) -> None:
    home = (0.0, 0.5, -0.5, 0.0, 0.0, 0.0)
    r = rig(home=home)
    assert r.arm.sent("move_joints") == [(list(home), 0.5)]
    r.arm.state["pos"] = np.array([0.1, 0.4, -0.4, 0.0, 0.0, 0.0])
    r.module.stop()
    assert r.arm.sent("move_joints")[-1] == (list(home), 1.0)
    moved_home = r.arm.calls.index(("move_joints", list(home), 1.0))
    assert ("stop",) in r.arm.calls[moved_home:]
    assert r.arm.calls[-1] == ("shutdown",)


def test_a_home_outside_the_limits_is_refused_before_the_arm_is_touched(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    opened: list[str] = []
    monkeypatch.setattr(connection, "_open_sdk", lambda port, **_: opened.append(port))
    module = A1ZConnection(
        can_port=PORT, home=(10.0, 0.0, 0.0, 0.0, 0.0, 0.0), model=a1z_like_model(tmp_path)
    )
    Rig(module, FakeArm())
    try:
        with pytest.raises(ValueError, match="arm_joint1"):
            module.start()
        assert opened == []
    finally:
        module.stop()


def test_gravity_float_snaps_target_before_restoring_stiffness_and_blocks_writes(
    rig: Callable[..., Rig],
) -> None:
    harness = rig()
    assert harness.arm._gravity_torque_scale == pytest.approx([1.0, 1.0, 1.0, 2.8, 1.0, 1.0])
    harness.arm.calls.clear()
    assert harness.module.set_gravity_float(True) is True
    assert harness.arm.calls[0] == ("gravity", 1.0)
    assert any(
        call_entry[0] == "hold" and call_entry[2] == [0.0] * 6 for call_entry in harness.arm.calls
    )
    assert ("set_gripper_free_drive", True) in harness.arm.calls

    # Coordinator position writes are ignored while floating.
    harness.move(arm_joint1=0.2)
    assert harness.arm.sent("command_joint_pos") == []

    # Simulate operator hand-guiding the arm to a new pose, then exiting float mode.
    moved = [0.25, 0.3, -0.4, 0.1, -0.2, 0.05]
    harness.arm.state["pos"] = np.array(moved)
    harness.arm.calls.clear()
    assert harness.module.set_gravity_float(False) is False
    # Target MUST be held at current measured pose with kp softly ramped back in (no snap).
    holds = [call_entry for call_entry in harness.arm.calls if call_entry[0] == "hold"]
    assert len(holds) == 4
    assert all(call_entry[1] == pytest.approx(moved) for call_entry in holds)
    assert holds[0][2][0] < holds[-1][2][0]
    assert harness.arm.calls[0] == ("gravity", 1.0)
    assert harness.arm.calls[-1] == ("set_gripper_free_drive", False)

    # Stale pre-float coordinator hold (> 0.06 rad jump right after exit) is dropped, not snapped.
    harness.arm.calls.clear()
    harness.move(arm_joint5=0.15)
    assert harness.arm.sent("command_joint_pos") == []

    # Once a synced target arrives near the locked pose, normal streaming resumes.
    harness.move(arm_joint5=-0.19)
    assert len(harness.arm.sent("command_joint_pos")) == 1

    # Joint pushed past model limit (2.0 in test URDF) during float eases smoothly inside limits on exit.
    assert harness.module.set_gravity_float(True) is True
    harness.arm.state["pos"] = np.array([0.0, 0.5, -0.5, 2.2, 0.0, 0.0])
    harness.arm.calls.clear()
    assert harness.module.set_gravity_float(False) is False
    exit_holds = [call_entry for call_entry in harness.arm.calls if call_entry[0] == "hold"]
    assert len(exit_holds) > 4
    assert exit_holds[0][1][3] > 2.05
    assert exit_holds[-1][1][3] < 2.0


def test_gravity_float_ignores_stale_targets_beyond_half_second_until_synced(
    rig: Callable[..., Rig],
) -> None:
    import time

    harness = rig()
    assert harness.module.set_gravity_float(True) is True
    moved = [0.25, 0.3, -0.4, 0.1, -0.2, 0.05]
    harness.arm.state["pos"] = np.array(moved)
    assert harness.module.set_gravity_float(False) is False

    # Wait longer than the old 0.5 s window while the reader thread keeps publishing feedback.
    time.sleep(0.55)
    harness.arm.calls.clear()

    # Stale target within the jump limit (0.15 rad away < 0.3 rad reach) must still be ignored.
    harness.move(arm_joint1=0.1)
    assert harness.arm.sent("command_joint_pos") == []
    assert harness.module.status().last_error is None

    # Stale target beyond the jump limit (0.35 rad away) must also be ignored without write errors.
    harness.move(arm_joint5=0.15)
    assert harness.arm.sent("command_joint_pos") == []
    assert harness.module.status().last_error is None

    # Once a synced target arrives near the locked/measured pose, streaming resumes.
    harness.move(arm_joint1=0.26, arm_joint5=-0.19)
    assert harness.arm.sent("command_joint_pos") == [([0.26, 0.3, -0.4, 0.1, -0.19, 0.05],)]
    assert harness.module.status().last_error is None


def test_failed_gravity_float_request_keeps_commands_working_and_restores_state(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    harness = rig(float_gravity_scale=1.1)

    # Failure before mutating the SDK leaves float off, commands working, and retryable.
    original_get_joint_state = harness.arm.get_joint_state

    def failing_get_joint_state() -> dict[str, Any]:
        raise RuntimeError("can read error")

    monkeypatch.setattr(harness.arm, "get_joint_state", failing_get_joint_state)
    with pytest.raises(RuntimeError, match="can read error"):
        harness.module.set_gravity_float(True)
    monkeypatch.setattr(harness.arm, "get_joint_state", original_get_joint_state)

    harness.arm.calls.clear()
    harness.move(arm_joint1=0.1)
    assert harness.arm.sent("command_joint_pos") == [([0.1, 0.0, 0.0, 0.0, 0.0, 0.0],)]
    assert harness.module.set_gravity_float(True) is True
    assert harness.module.set_gravity_float(False) is False
    # Re-sync coordinator commands after exiting float before testing mid-transition failure.
    harness.move(arm_joint1=0.0)

    # Failure mid-transition (after kp=0 and zero_gravity_mode=True) rolls back to safe state.
    original_set_gripper_free_drive = harness.arm.set_gripper_free_drive

    def failing_gripper_free_drive(enabled: bool) -> None:
        if enabled:
            raise RuntimeError("gripper busy")
        original_set_gripper_free_drive(enabled)

    harness.arm.calls.clear()
    monkeypatch.setattr(harness.arm, "set_gripper_free_drive", failing_gripper_free_drive)
    with pytest.raises(RuntimeError, match="gripper busy"):
        harness.module.set_gravity_float(True)
    monkeypatch.setattr(harness.arm, "set_gripper_free_drive", original_set_gripper_free_drive)

    assert harness.arm.gravity_comp_factor == pytest.approx(1.0)
    assert harness.arm.zero_gravity_mode is False
    holds = [call_entry for call_entry in harness.arm.calls if call_entry[0] == "hold"]
    assert holds[-1][2] == pytest.approx(KP)

    # Normal commands still work and retrying float entry succeeds.
    harness.arm.calls.clear()
    harness.move(arm_joint1=0.15)
    assert harness.arm.sent("command_joint_pos") == [([0.15, 0.0, 0.0, 0.0, 0.0, 0.0],)]
    assert harness.module.set_gravity_float(True) is True


def test_current_positions_returns_measured_joint_map(
    rig: Callable[..., Rig], tmp_path: Path
) -> None:
    unstarted = A1ZConnection(can_port=PORT, model=a1z_like_model(tmp_path))
    try:
        assert unstarted.current_positions() == {}
    finally:
        unstarted.stop()

    harness = rig()
    expected = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6]
    harness.arm.state["pos"] = np.array(expected)
    wait_until(
        lambda: harness.module.current_positions().get("arm/arm_joint1/position")
        == pytest.approx(0.1),
        timeout=2.0,
    )
    assert harness.module.current_positions() == {
        f"arm/arm_joint{joint_index}/position": pytest.approx(angle)
        for joint_index, angle in enumerate(expected, start=1)
    }


def test_build_auto_configures_linux_can_only_when_needed(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import platform

    import dimos.cli.hardware.a1z as a1z_cli

    sys_net = tmp_path / "net"
    sys_usb = tmp_path / "usb"
    sys_net.mkdir()
    sys_usb.mkdir()
    configured: list[tuple[str, int]] = []
    monkeypatch.setattr(platform, "system", lambda: "Linux")
    monkeypatch.setattr(connection, "_SYS_CLASS_NET", sys_net)
    monkeypatch.setattr(a1z_cli, "_SYS_USB_DEVICES", sys_usb)
    monkeypatch.setattr(
        a1z_cli,
        "_configure_linux_can",
        lambda interface, bitrate: configured.append((interface, bitrate)),
    )

    # When interface is missing/down, build() configures it automatically.
    monkeypatch.setattr(connection, "_socketcan_problem", lambda port: "down")
    module = A1ZConnection(can_port="a1zcan", model=a1z_like_model(tmp_path))
    try:
        module.build()
        assert configured == [("a1zcan", 1_000_000)]

        # When interface is already UP, build() is a no-op.
        configured.clear()
        monkeypatch.setattr(connection, "_socketcan_problem", lambda port: None)
        module.build()
        assert configured == []
    finally:
        module.stop()


def test_build_dual_hhs_configures_target_port_without_touching_other_arm(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import platform

    import dimos.cli.hardware.a1z as a1z_cli

    sys_net = tmp_path / "net"
    sys_usb = tmp_path / "usb"
    driver_dir = tmp_path / "drivers" / "gs_usb"
    sys_net.mkdir()
    sys_usb.mkdir()
    driver_dir.mkdir(parents=True)

    def add_hhs_adapter(bus_id: str, port_name: str, *, is_up: bool) -> Path:
        usb_dev = sys_usb / bus_id
        usb_dev.mkdir()
        (usb_dev / "idVendor").write_text(f"{a1z_cli._USB_VENDOR_ID}\n")
        (usb_dev / "idProduct").write_text(f"{a1z_cli._USB_PRODUCT_ID}\n")
        usb_iface = sys_usb / f"{bus_id}:1.0"
        (usb_iface / "net" / port_name).mkdir(parents=True)
        (usb_iface / "driver").symlink_to(driver_dir)
        net_dir = sys_net / port_name
        net_dir.mkdir()
        (net_dir / "flags").write_text("0x1\n" if is_up else "0x0\n")
        (net_dir / "device").symlink_to(usb_iface)
        return usb_dev

    add_hhs_adapter("1-1", "a1z_left", is_up=True)
    right_usb = add_hhs_adapter("1-2", "a1z_right", is_up=False)

    ip_commands: list[list[str]] = []
    verified: list[tuple[str, Path]] = []
    discovered: list[tuple[str, int]] = []
    monkeypatch.setattr(platform, "system", lambda: "Linux")
    monkeypatch.setattr(connection, "_SYS_CLASS_NET", sys_net)
    monkeypatch.setattr(a1z_cli, "_SYS_USB_DEVICES", sys_usb)
    monkeypatch.setattr(a1z_cli, "_run_privileged", lambda cmd, **_: ip_commands.append(list(cmd)))
    monkeypatch.setattr(
        a1z_cli,
        "_verify_can_transmit",
        lambda iface, usb_dev: verified.append((iface, usb_dev)),
    )
    monkeypatch.setattr(
        a1z_cli,
        "_configure_linux_can",
        lambda iface, bitrate: discovered.append((iface, bitrate)),
    )

    # Configured port is DOWN while another HHS arm is UP: configure only a1z_right in place.
    right_mod = A1ZConnection(can_port="a1z_right", model=a1z_like_model(tmp_path))
    try:
        right_mod.build()
        assert discovered == []
        assert ip_commands == [
            ["ip", "link", "set", "a1z_right", "down"],
            ["ip", "link", "set", "a1z_right", "type", "can", "bitrate", "1000000"],
            ["ip", "link", "set", "a1z_right", "up"],
        ]
        assert verified == [("a1z_right", right_usb)]
    finally:
        right_mod.stop()

    # Missing port with 2 HHS adapters attached refuses discovery rather than hijacking a1z_left.
    ip_commands.clear()
    missing_mod = A1ZConnection(can_port="a1z_missing", model=a1z_like_model(tmp_path))
    try:
        with pytest.raises(RuntimeError, match="2 HHS adapters"):
            missing_mod.build()
        assert discovered == []
        assert ip_commands == []
    finally:
        missing_mod.stop()

    # Missing port with 1 remaining HHS adapter already UP as a1z_left refuses to disconnect it.
    (sys_usb / "1-2" / "idVendor").unlink()
    unplugged_mod = A1ZConnection(can_port="a1z_missing", model=a1z_like_model(tmp_path))
    try:
        with pytest.raises(RuntimeError, match="already UP as 'a1z_left'"):
            unplugged_mod.build()
        assert discovered == []
        assert ip_commands == []
    finally:
        unplugged_mod.stop()


def test_clear_errors_after_fault_during_float_resets_float_state(
    rig: Callable[..., Rig],
) -> None:
    harness = rig()
    assert harness.module.set_gravity_float(True) is True
    assert harness.arm.zero_gravity_mode is True

    # Control loop stops while floating: clear_errors() restarts stiff and resets float state.
    harness.arm.running = False
    wait_until(lambda: "control loop stopped" in harness.last_error(), timeout=2.0)
    harness.arm.calls.clear()
    harness.module.clear_errors()

    assert harness.arm.zero_gravity_mode is False
    assert ("set_gripper_free_drive", False) in harness.arm.calls
    assert harness.module._gravity_float is False
    assert harness.module._fault is None
    harness.arm.calls.clear()
    harness.move(arm_joint1=0.1)
    assert harness.arm.sent("command_joint_pos") == [([0.1, 0.0, 0.0, 0.0, 0.0, 0.0],)]
    assert harness.module.set_gravity_float(True) is True
    assert ("set_gripper_free_drive", True) in harness.arm.calls

    # Soft e-stop while floating: clear_errors() releases, restores default stiffness, and resets float.
    harness.arm.estopped = True
    wait_until(lambda: "soft e-stop" in harness.last_error(), timeout=2.0)
    harness.arm.calls.clear()
    harness.module.clear_errors()

    assert harness.arm.zero_gravity_mode is False
    assert ("release",) in harness.arm.calls
    assert ("set_gripper_free_drive", False) in harness.arm.calls
    holds = [call_entry for call_entry in harness.arm.calls if call_entry[0] == "hold"]
    assert holds[-1][2] == pytest.approx(KP)
    assert harness.module._gravity_float is False
    assert harness.module._fault is None
    harness.arm.calls.clear()
    harness.move(arm_joint1=0.15)
    assert harness.arm.sent("command_joint_pos") == [([0.15, 0.0, 0.0, 0.0, 0.0, 0.0],)]
    assert harness.module.set_gravity_float(True) is True
    assert ("set_gripper_free_drive", True) in harness.arm.calls


def test_exit_gravity_float_records_actual_read_positions_not_commanded_end_pos(
    rig: Callable[..., Rig],
) -> None:
    harness = rig()
    # Stop background reader so only _exit_gravity_float() updates _measured.
    harness.module._stop_reading.set()
    assert harness.module._reader is not None
    harness.module._reader.join(timeout=2.0)

    assert harness.module.set_gravity_float(True) is True
    actual = [0.0, 0.5, -0.5, 2.2, 0.0, 0.0]
    harness.arm.state["pos"] = np.array(actual)
    harness.arm.calls.clear()
    assert harness.module.set_gravity_float(False) is False

    exit_holds = [call_entry for call_entry in harness.arm.calls if call_entry[0] == "hold"]
    assert exit_holds[-1][1][3] < 2.0
    assert harness.module.current_positions()["arm/arm_joint4/position"] == pytest.approx(2.2)


def test_post_float_stale_holds_do_not_snap_back_and_allow_partial_and_gripper_commands(
    rig: Callable[..., Rig],
) -> None:
    harness = rig()
    pre_float = [0.1, -0.1, 0.05, 0.0, 0.05, -0.05]
    harness.arm.state["pos"] = np.array(pre_float)
    wait_until(
        lambda: harness.module.current_positions().get("arm/arm_joint1/position")
        == pytest.approx(0.1),
        timeout=2.0,
    )
    harness.move(
        arm_joint1=pre_float[0],
        arm_joint2=pre_float[1],
        arm_joint3=pre_float[2],
        arm_joint4=pre_float[3],
        arm_joint5=pre_float[4],
        arm_joint6=pre_float[5],
    )

    assert harness.module.set_gravity_float(True) is True
    moved = [0.45, 0.3, -0.4, 0.15, -0.2, -0.02]
    harness.arm.state["pos"] = np.array(moved)
    assert harness.module.set_gravity_float(False) is False

    # Idle post-float coordinator ticks carrying stale pre-float holds must stay at the new pose.
    harness.arm.calls.clear()
    harness.move(
        arm_joint1=pre_float[0],
        arm_joint2=pre_float[1],
        arm_joint3=pre_float[2],
        arm_joint4=pre_float[3],
        arm_joint5=pre_float[4],
        arm_joint6=pre_float[5],
    )
    assert harness.arm.sent("command_joint_pos") == [(pytest.approx(moved),)]
    assert harness.module.status().last_error is None

    # Partial-joint task + gripper command works immediately despite stale holds on untouched joints.
    harness.arm.calls.clear()
    harness.move(
        arm_joint1=pre_float[0],
        arm_joint2=pre_float[1],
        arm_joint3=pre_float[2],
        arm_joint4=pre_float[3],
        arm_joint5=-0.18,
        arm_joint6=pre_float[5],
        gripper=0.08,
    )
    assert harness.arm.sent("command_joint_pos") == [
        (pytest.approx([0.45, 0.3, -0.4, 0.15, -0.18, -0.02]),)
    ]
    assert harness.arm.sent("command_gripper") == [(pytest.approx(0.8),)]

    # Once joint 5 is synced, it can keep moving freely while untouched joints still hold moved pose.
    harness.arm.state["pos"][4] = -0.18
    wait_until(
        lambda: harness.module.current_positions().get("arm/arm_joint5/position")
        == pytest.approx(-0.18),
        timeout=2.0,
    )
    harness.arm.calls.clear()
    harness.move(
        arm_joint1=pre_float[0],
        arm_joint2=pre_float[1],
        arm_joint3=pre_float[2],
        arm_joint4=pre_float[3],
        arm_joint5=-0.10,
        arm_joint6=pre_float[5],
    )
    assert harness.arm.sent("command_joint_pos") == [
        (pytest.approx([0.45, 0.3, -0.4, 0.15, -0.10, -0.02]),)
    ]

    # Sudden >0.06 rad jump on an unsynced joint drops the arm command without blocking the gripper.
    harness.arm.calls.clear()
    harness.move(
        arm_joint1=0.8,
        arm_joint2=pre_float[1],
        arm_joint3=pre_float[2],
        arm_joint4=pre_float[3],
        arm_joint5=-0.10,
        arm_joint6=pre_float[5],
        gripper=0.02,
    )
    assert harness.arm.sent("command_joint_pos") == []
    assert harness.arm.sent("command_gripper") == [(pytest.approx(0.2),)]
    assert harness.module.status().last_error is None

    # Full-arm command starting near the current pose clears sync guard immediately.
    harness.arm.state["pos"][4] = -0.10
    wait_until(
        lambda: harness.module.current_positions().get("arm/arm_joint5/position")
        == pytest.approx(-0.10),
        timeout=2.0,
    )
    harness.arm.calls.clear()
    synced_target = [0.46, 0.31, -0.39, 0.14, -0.09, -0.01]
    harness.move(
        arm_joint1=synced_target[0],
        arm_joint2=synced_target[1],
        arm_joint3=synced_target[2],
        arm_joint4=synced_target[3],
        arm_joint5=synced_target[4],
        arm_joint6=synced_target[5],
    )
    assert harness.arm.sent("command_joint_pos") == [(pytest.approx(synced_target),)]
    assert harness.module._awaiting_command_sync is False

    # Normal streaming resumes after sync clears (0.15 rad step within 0.3 rad reach).
    harness.move(
        arm_joint1=0.60,
        arm_joint2=synced_target[1],
        arm_joint3=synced_target[2],
        arm_joint4=synced_target[3],
        arm_joint5=synced_target[4],
        arm_joint6=synced_target[5],
    )
    assert harness.arm.sent("command_joint_pos")[-1] == (
        pytest.approx([0.60, 0.31, -0.39, 0.14, -0.09, -0.01]),
    )


def test_post_float_gripper_holds_hand_moved_opening_until_fresh_target(
    rig: Callable[..., Rig],
) -> None:
    harness = rig()
    harness.move(gripper=0.02)
    assert harness.arm.sent("command_gripper") == [(pytest.approx(0.2),)]

    # Enter float, move gripper by hand from 0.02 m to 0.08 m, then exit float.
    assert harness.module.set_gravity_float(True) is True
    harness.arm.gripper_open = 0.8
    assert harness.module.set_gravity_float(False) is False

    # Stale pre-float gripper hold (0.02 m) holds the new 0.08 m opening instead of snapping back.
    harness.arm.calls.clear()
    harness.move(gripper=0.02)
    assert harness.arm.sent("command_gripper") == [(pytest.approx(0.8),)]

    # Even after arm joints sync, repeated stale gripper holds stay at 0.08 m with no extra writes.
    harness.arm.calls.clear()
    harness.move(
        arm_joint1=0.0,
        arm_joint2=0.0,
        arm_joint3=0.0,
        arm_joint4=0.0,
        arm_joint5=0.0,
        arm_joint6=0.0,
        gripper=0.02,
    )
    assert harness.module._awaiting_command_sync is False
    assert harness.module._awaiting_gripper_sync is True
    assert harness.arm.sent("command_gripper") == []

    # Re-floating before gripper syncs and moving gripper to 0.06 m still blocks stale 0.02 m.
    assert harness.module.set_gravity_float(True) is True
    harness.arm.gripper_open = 0.6
    assert harness.module.set_gravity_float(False) is False
    harness.arm.calls.clear()
    harness.move(gripper=0.02)
    assert harness.arm.sent("command_gripper") == [(pytest.approx(0.6),)]

    # Fresh gripper target releases gripper sync immediately and subsequent targets work normally.
    harness.arm.calls.clear()
    harness.move(gripper=0.05)
    assert harness.module._awaiting_gripper_sync is False
    assert harness.arm.sent("command_gripper") == [(pytest.approx(0.5),)]
    harness.move(gripper=0.02)
    assert harness.arm.sent("command_gripper")[-1] == (pytest.approx(0.2),)
