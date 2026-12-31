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

from collections.abc import Callable, Iterator
import json
import threading
import time
from types import SimpleNamespace
from typing import Any
from unittest.mock import DEFAULT, MagicMock

import numpy as np
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.protocol.tf.tf import TF
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES, G1_LIDAR_FRAME, G1_TF_MODEL
from dimos.robot.unitree.g1.modules import connection
from dimos.robot.unitree.g1.modules.connection import G1_BASE_JOINTS, G1Connection, LocoState
from dimos.robot.urdf_manager import UrdfManager
from dimos.utils.testing.waiting import wait_until

TTL = 0.3
# Long enough that the deadman never halts mid-test.
DEADMAN_S = 5.0
JOINTS = len(G1_JOINT_NAMES)
# The low state has more motor slots than the G1 has joints.
MOTOR_SLOTS = 35
FORWARD = Twist(linear=Vector3(0.4, 0.0, 0.0), angular=Vector3(0.0, 0.0, 0.1))


class FakeLocoClient:
    """The robot's locomotion service: takes FSM requests at once unless told to ignore them."""

    def __init__(self, state: LocoState) -> None:
        self.state = int(state)
        self.obeys = True
        # How many more FSM requests it drops, as it does mid-transition.
        self.busy = 0
        self.fsm_code = 0
        self.reply: Callable[[], tuple[int, str]] | None = None
        # Every velocity and FSM request, in the order they were sent.
        self.sent: list[tuple[str, float | int]] = []
        self.SetVelocity = MagicMock(return_value=0, side_effect=self._log_velocity)

    def _log_velocity(self, vx: float, vy: float, wz: float, duration: float) -> Any:
        self.sent.append(("velocity", vx))
        return DEFAULT

    def SetFsmId(self, fsm_id: int) -> int:
        self.sent.append(("fsm", fsm_id))
        if self.busy > 0:
            self.busy -= 1
        elif self.obeys:
            self.state = fsm_id
        return self.fsm_code

    def _Call(self, api_id: int, parameter: str) -> tuple[int, str]:
        if self.reply is not None:
            return self.reply()
        return 0, json.dumps({"data": self.state})

    def moving_calls(self) -> list[tuple[float, ...]]:
        return [
            call.args
            for call in self.SetVelocity.call_args_list
            if call.args[:3] != (0.0, 0.0, 0.0)
        ]


class FakeSwitcher:
    def __init__(self, active: str = "ai", code: int = 0, select_code: int = 0) -> None:
        self.active = active
        self.code = code
        self.select_code = select_code
        self.selected: list[str] = []

    def CheckMode(self) -> tuple[int, dict[str, str] | None]:
        if self.code != 0:
            return self.code, None
        return 0, {"name": self.active}

    def SelectMode(self, name: str) -> tuple[int, None]:
        self.selected.append(name)
        return self.select_code, None


class FakeLowState:
    """Hands out ``reads`` in order, raising any that is an exception, then repeats the last."""

    def __init__(self, *reads: SimpleNamespace | Exception | None) -> None:
        self.reads = list(reads) or [None]

    def Read(self, timeout: float) -> SimpleNamespace | None:
        time.sleep(timeout)
        read = self.reads.pop(0) if len(self.reads) > 1 else self.reads[0]
        if isinstance(read, Exception):
            raise read
        return read

    def Close(self) -> None:
        pass


class FakeTransport:
    def __init__(self) -> None:
        self.sent: list[Any] = []
        self.subscribers: list[Callable[[Any], None]] = []

    def subscribe(self, cb: Callable[[Any], None], stream: Any = None) -> Callable[[], None]:
        self.subscribers.append(cb)
        return lambda: self.subscribers.remove(cb)

    def publish(self, msg: Any) -> None:
        for cb in list(self.subscribers):
            cb(msg)

    def broadcast(self, stream: Any, msg: Any) -> None:
        self.sent.append(msg)

    def stop(self) -> None:
        self.subscribers.clear()


Connect = Callable[..., tuple[G1Connection, FakeLocoClient]]


@pytest.fixture
def connect(monkeypatch: pytest.MonkeyPatch) -> Iterator[Connect]:
    """Start a ``G1Connection`` on a fake robot in ``state``, and stop it at the end."""
    made: list[G1Connection] = []

    def build(
        state: LocoState,
        *,
        switcher: FakeSwitcher | None = None,
        lowstate: FakeLowState | None = None,
        **config: Any,
    ) -> tuple[G1Connection, FakeLocoClient]:
        loco = FakeLocoClient(state)
        sdk = connection._Sdk(switcher or FakeSwitcher(), loco, lowstate or FakeLowState(), 7001)
        monkeypatch.setattr(connection, "_open_sdk", lambda interface: sdk)
        config = {
            "command_ttl_s": TTL,
            "deadman_timeout_s": DEADMAN_S,
            "state_poll_hz": 100.0,
            "transition_timeout_s": 0.1,
            **config,
        }
        conn = G1Connection(**config)
        for name in ("cmd_vel", "velocity_command", "joint_state", "loco_state"):
            getattr(conn, name).transport = FakeTransport()
        made.append(conn)
        conn.start()
        return conn, loco

    yield build
    for conn in made:
        conn.stop()


def _drive(conn: G1Connection, twist: Twist) -> None:
    conn.cmd_vel.transport.publish(twist)


def _low_state() -> SimpleNamespace:
    motors = [
        SimpleNamespace(q=0.1 * slot, dq=-0.1 * slot, tau_est=float(slot))
        for slot in range(MOTOR_SLOTS)
    ]
    return SimpleNamespace(motor_state=motors)


def test_gantry_start_then_velocity_expires_on_the_robot(connect: Connect) -> None:
    conn, loco = connect(LocoState.ZERO_TORQUE)
    assert not conn.walk()
    assert conn.damp()
    _drive(conn, FORWARD)
    assert conn.ready()
    _drive(conn, FORWARD)
    assert loco.moving_calls() == []

    assert conn.walk()
    _drive(conn, FORWARD)
    assert loco.moving_calls() == [(0.4, 0.0, 0.1, TTL)]
    assert conn.get_state() == "WALKING"


def test_velocity_command_drives_the_walking_robot(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)
    conn.velocity_command.transport.publish(
        JointState(name=list(G1_BASE_JOINTS), velocity=[0.4, 0.0, 0.1])
    )
    assert loco.moving_calls() == [(0.4, 0.0, 0.1, TTL)]


@pytest.mark.parametrize(
    ("state", "step"),
    [
        (LocoState.ZERO_TORQUE, "ready"),
        (LocoState.WALKING, "ready"),
        (LocoState.DAMP, "walk"),
        (LocoState.ZERO_TORQUE, "walk"),
    ],
)
def test_steps_refuse_from_the_wrong_state(
    connect: Connect, mocker: MockerFixture, state: LocoState, step: str
) -> None:
    conn, loco = connect(state)
    set_fsm_id = mocker.patch.object(loco, "SetFsmId")
    assert not getattr(conn, step)()
    set_fsm_id.assert_not_called()


def test_step_the_robot_ignores_times_out(connect: Connect) -> None:
    conn, loco = connect(LocoState.DAMP)
    loco.obeys = False
    assert not conn.ready()
    assert conn.get_state() == "DAMP"


def test_step_ends_by_its_deadline_without_a_late_resend(
    connect: Connect, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_FSM_RESEND_S", 0.05)
    conn, loco = connect(LocoState.DAMP, transition_timeout_s=0.3)
    # A fake clock that only the step's own state queries move, 50 ms each.
    clock = [0.0]
    monkeypatch.setattr(connection, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    sent_at: list[float] = []
    mocker.patch.object(loco, "SetFsmId", side_effect=lambda fsm_id: sent_at.append(clock[0]) or 0)
    step_thread = threading.current_thread()

    def slow_reply() -> tuple[int, str]:
        if threading.current_thread() is step_thread:
            clock[0] += 0.05
        return 0, json.dumps({"data": loco.state})

    loco.reply = slow_reply
    started = clock[0]
    assert not conn.ready()
    returned = clock[0]
    assert returned - started < 0.6
    assert len(sent_at) > 1
    assert returned - sent_at[-1] >= 0.05


def test_step_is_sent_again_when_the_robot_was_busy(
    connect: Connect, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_FSM_RESEND_S", 0.02)
    conn, loco = connect(LocoState.DAMP, transition_timeout_s=2.0)
    loco.busy = 1
    assert conn.ready()
    assert conn.get_state() == "LOCKED_STAND"


def test_step_is_not_sent_again_after_a_remote_mode_change(
    connect: Connect, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_FSM_RESEND_S", 0.02)
    conn, loco = connect(LocoState.LOCKED_STAND, transition_timeout_s=0.2)

    def damped_on_the_remote(fsm_id: int) -> int:
        loco.state = int(LocoState.DAMP)
        return 0

    set_fsm_id = mocker.patch.object(loco, "SetFsmId", side_effect=damped_on_the_remote)
    assert not conn.walk()
    set_fsm_id.assert_called_once()
    assert conn.get_state() == "DAMP"


def test_step_reports_a_failed_request(connect: Connect) -> None:
    conn, loco = connect(LocoState.DAMP)
    loco.fsm_code = 3104
    assert not conn.ready()


def test_stopping_ends_a_step_in_progress(connect: Connect) -> None:
    conn, loco = connect(LocoState.DAMP, transition_timeout_s=5.0)
    loco.obeys = False
    results: list[bool] = []
    step = threading.Thread(target=lambda: results.append(conn.ready()))
    step.start()
    wait_until(lambda: ("fsm", LocoState.LOCKED_STAND) in loco.sent, timeout=2.0, interval=0.01)
    conn.stop()
    step.join(timeout=2.0)
    assert results == [False]


def test_damp_cancels_a_pending_step(
    connect: Connect, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_FSM_RESEND_S", 0.02)
    conn, loco = connect(LocoState.DAMP, transition_timeout_s=5.0)
    loco.obeys = False
    set_fsm_id = mocker.spy(loco, "SetFsmId")
    results: list[bool] = []
    step = threading.Thread(target=lambda: results.append(conn.ready()))
    step.start()
    wait_until(lambda: set_fsm_id.call_count > 0, timeout=2.0, interval=0.01)
    assert conn.damp()
    loco.obeys = True
    step.join(timeout=2.0)
    assert results == [False]
    assert conn.get_state() == "DAMP"


def test_an_older_step_answered_late_cannot_undo_damp(connect: Connect) -> None:
    conn, loco = connect(LocoState.LOCKED_STAND)
    query_held = threading.Event()
    release = threading.Event()
    results: list[bool] = []
    step = threading.Thread(target=lambda: results.append(conn.walk()))

    def walk_answered_late() -> tuple[int, str]:
        if threading.current_thread() is step:
            query_held.set()
            release.wait(timeout=5.0)
            return 0, json.dumps({"data": int(LocoState.LOCKED_STAND)})
        return 0, json.dumps({"data": loco.state})

    loco.reply = walk_answered_late
    step.start()
    try:
        wait_until(query_held.is_set, timeout=2.0, interval=0.01)
        assert conn.damp()
    finally:
        release.set()
        step.join(timeout=2.0)
    assert results == [False]
    assert [sent for sent in loco.sent if sent[0] == "fsm"] == [("fsm", LocoState.DAMP)]
    assert conn.get_state() == "DAMP"


def test_velocity_stays_closed_while_damp_waits(
    connect: Connect, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_FSM_RESEND_S", 0.02)
    conn, loco = connect(LocoState.WALKING, transition_timeout_s=5.0)
    # Drops damp requests until velocity has been sent, so the robot is still walking then.
    loco.busy = 10_000
    results: list[bool] = []
    step = threading.Thread(target=lambda: results.append(conn.damp()))
    step.start()
    try:
        wait_until(lambda: ("fsm", LocoState.DAMP) in loco.sent, timeout=2.0, interval=0.01)
        _drive(conn, FORWARD)
    finally:
        loco.busy = 0
        step.join(timeout=2.0)
    assert results == [True]
    assert loco.moving_calls() == []


def test_refused_step_leaves_a_pending_damp_running(
    connect: Connect, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_FSM_RESEND_S", 0.02)
    conn, loco = connect(LocoState.WALKING, transition_timeout_s=5.0)
    # Drops every request until ready() is refused, so no damp retry can land before it.
    loco.busy = 10_000
    set_fsm_id = mocker.spy(loco, "SetFsmId")
    results: list[bool] = []
    step = threading.Thread(target=lambda: results.append(conn.damp()))
    step.start()
    wait_until(lambda: set_fsm_id.call_count > 0, timeout=2.0, interval=0.01)
    assert not conn.ready()
    loco.busy = 0
    step.join(timeout=2.0)
    assert results == [True]
    assert conn.get_state() == "DAMP"


def test_velocity_is_dropped_as_soon_as_stop_starts(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)
    query_held = threading.Event()
    release = threading.Event()

    def held_query() -> tuple[int, str]:
        query_held.set()
        release.wait(timeout=5.0)
        return 0, json.dumps({"data": int(LocoState.WALKING)})

    loco.reply = held_query
    wait_until(query_held.is_set, timeout=2.0, interval=0.01)
    stopping = threading.Thread(target=conn.stop)
    stopping.start()
    try:
        wait_until(conn._stop_event.is_set, timeout=2.0, interval=0.01)
        _drive(conn, FORWARD)
    finally:
        release.set()
        stopping.join(timeout=5.0)
    assert loco.moving_calls() == []


def test_no_step_is_sent_after_stop(connect: Connect, mocker: MockerFixture) -> None:
    conn, loco = connect(LocoState.LOCKED_STAND)
    conn.stop()
    set_fsm_id = mocker.spy(loco, "SetFsmId")
    assert not conn.walk()
    set_fsm_id.assert_not_called()


def test_damp_stops_the_robot_first(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)
    _drive(conn, FORWARD)
    assert conn.damp()
    assert loco.sent == [("velocity", 0.4), ("velocity", 0.0), ("fsm", LocoState.DAMP)]


def test_refused_velocity_halts_and_shows_in_the_status(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)
    loco.SetVelocity.return_value = 3104
    _drive(conn, FORWARD)
    calls = [call.args for call in loco.SetVelocity.call_args_list]
    assert calls == [(0.4, 0.0, 0.1, TTL), (0.0, 0.0, 0.0, TTL)]
    assert "SetVelocity" in (conn.status().last_error or "")


def test_slow_turn_in_place_is_raised_to_the_floor(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)
    _drive(conn, Twist(linear=Vector3(0.0, 0.0, 0.0), angular=Vector3(0.0, 0.0, -0.3)))
    assert loco.moving_calls() == [(0.0, 0.0, -0.5, TTL)]


def test_turn_floor_above_the_model_limit_is_refused_at_start(connect: Connect) -> None:
    slow_turn = connection.G1_BASE_MODEL.with_joint_velocity_limits({"g1/base_turn": 0.5})
    with pytest.raises(ValueError, match="in_place_turn_floor"):
        connect(LocoState.WALKING, model=slow_turn, in_place_turn_floor=0.9)


def test_remote_mode_change_closes_the_gate(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)
    loco.state = int(LocoState.DAMP)
    conn._read_state()
    _drive(conn, FORWARD)
    assert loco.moving_calls() == []


def test_failed_state_query_closes_the_gate(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)

    def broken() -> tuple[int, str]:
        raise RuntimeError("DDS request timed out")

    loco.reply = broken
    assert conn._read_state() is None
    _drive(conn, FORWARD)
    loco.reply = lambda: (0, "{}")
    assert conn._read_state() is None
    _drive(conn, FORWARD)
    assert loco.moving_calls() == []


def test_unknown_state_halts_the_robot(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)
    _drive(conn, FORWARD)
    loco.reply = lambda: (3104, "")
    conn._read_state()
    _drive(conn, FORWARD)
    assert loco.sent == [("velocity", 0.4), ("velocity", 0.0)]


def test_stale_walking_state_closes_the_gate(connect: Connect, mocker: MockerFixture) -> None:
    conn, loco = connect(LocoState.WALKING, state_poll_hz=1.0)
    mocker.patch.object(conn, "_read_state")
    conn._state_at -= 1.0
    _drive(conn, FORWARD)
    assert loco.moving_calls() == []


def test_stopping_mid_walk_leaves_the_robot_still(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)
    _drive(conn, FORWARD)

    conn.stop()
    conn._on_twist(FORWARD)

    calls = [call.args for call in loco.SetVelocity.call_args_list]
    assert calls[0] == (0.4, 0.0, 0.1, TTL)
    assert calls[-1] == (0.0, 0.0, 0.0, TTL)
    assert loco.moving_calls() == [(0.4, 0.0, 0.1, TTL)]
    assert all(call[3] == TTL for call in calls)


def test_joint_state_carries_the_motor_readings(connect: Connect) -> None:
    conn, _ = connect(LocoState.DAMP, lowstate=FakeLowState(_low_state()))
    sent = conn.joint_state.transport.sent
    wait_until(lambda: len(sent) > 0, timeout=2.0, interval=0.01)
    assert sent[0].name == G1_JOINT_NAMES
    assert sent[0].position == pytest.approx([0.1 * slot for slot in range(JOINTS)])
    assert sent[0].velocity == pytest.approx([-0.1 * slot for slot in range(JOINTS)])
    assert sent[0].effort == pytest.approx([float(slot) for slot in range(JOINTS)])


def test_joint_state_survives_a_failed_read_and_a_bad_sample(connect: Connect) -> None:
    lowstate = FakeLowState(
        RuntimeError("DDS read failed"), SimpleNamespace(motor_state=[]), _low_state()
    )
    conn, _ = connect(LocoState.DAMP, lowstate=lowstate)
    sent = conn.joint_state.transport.sent
    wait_until(lambda: len(sent) > 0, timeout=2.0, interval=0.01)
    assert len(sent[0].position) == JOINTS


# rt/lowstate motor index of the waist yaw, and the Mid-360's pitch on its mount in g1.urdf.
WAIST_YAW_MOTOR = 12
MID360_PITCH = 0.04014257279586953
LIDAR_Z = 1.3


@pytest.mark.self_hosted
def test_joint_state_and_the_lidar_pose_put_base_link_upright_under_the_lidar() -> None:
    waist_yaw = 0.4
    low_state = _low_state()
    for motor in low_state.motor_state:
        motor.q = 0.0
    low_state.motor_state[WAIST_YAW_MOTOR].q = waist_yaw
    state = connection._joint_state(low_state)
    manager = UrdfManager(model=G1_TF_MODEL, root_frame=G1_LIDAR_FRAME)
    try:
        edges = manager.joint_transforms(state)
    finally:
        manager.dispose()
    # The lidar as Point-LIO reports it on a level torso: pitched on its mount and upside down.
    lidar = Rotation.from_euler("y", MID360_PITCH) * Rotation.from_euler("x", np.pi)
    tf = TF()
    tf.receive_transform(
        Transform(
            translation=Vector3(0.0, 0.0, LIDAR_Z),
            rotation=Quaternion(*lidar.as_quat()),
            frame_id="world",
            child_frame_id=G1_LIDAR_FRAME,
            ts=state.ts,
        ),
        *edges,
    )

    base = tf.get("world", "base_link", time_point=state.ts, time_tolerance=0.001)

    assert base is not None
    # The torso holds the lidar, so turning the waist swings the pelvis the other way under it.
    np.testing.assert_allclose(
        Rotation.from_quat(base.rotation.to_tuple()).as_euler("xyz"), [0, 0, -waist_yaw], atol=1e-9
    )
    np.testing.assert_allclose(base.translation.z, LIDAR_Z - 0.41618 - 0.044, atol=1e-6)


def test_loco_state_is_published_once_per_change(connect: Connect) -> None:
    conn, loco = connect(LocoState.DAMP)
    conn._read_state()
    loco.state = int(LocoState.WALKING)
    conn._read_state()
    conn._read_state()
    assert [msg.data for msg in conn.loco_state.transport.sent] == [1, 200]


def test_a_state_subscriber_that_reads_the_state_and_fails_leaves_polling_running(
    connect: Connect,
) -> None:
    conn, loco = connect(LocoState.DAMP)
    seen: list[str] = []

    def subscriber(stream: Any, msg: Any) -> None:
        seen.append(conn.get_state())
        raise RuntimeError("subscriber failed")

    conn.loco_state.transport.broadcast = subscriber
    loco.state = int(LocoState.LOCKED_STAND)
    wait_until(lambda: "LOCKED_STAND" in seen, timeout=2.0, interval=0.01)
    loco.state = int(LocoState.WALKING)
    wait_until(lambda: "WALKING" in seen, timeout=2.0, interval=0.01)


@pytest.mark.parametrize(("active", "selected"), [("", ["ai"]), ("normal", [])])
def test_motion_mode_is_selected_only_when_none_is_active(
    connect: Connect, active: str, selected: list[str]
) -> None:
    switcher = FakeSwitcher(active)
    connect(LocoState.DAMP, switcher=switcher)
    assert switcher.selected == selected


@pytest.mark.parametrize(
    "switcher", [FakeSwitcher("", code=3104), FakeSwitcher("", select_code=3104)]
)
def test_a_failed_motion_mode_fails_the_start(connect: Connect, switcher: FakeSwitcher) -> None:
    with pytest.raises(RuntimeError, match="Mode"):
        connect(LocoState.DAMP, switcher=switcher)


def test_a_missing_sdk_names_the_extra_before_launch(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(connection, "find_spec", lambda name: None)
    with pytest.raises(ImportError, match="--extra dds"):
        G1Connection.check_dependencies()
