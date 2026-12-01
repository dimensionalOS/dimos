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
import time
from typing import Any
from unittest.mock import MagicMock

import pytest

from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1 import connection
from dimos.robot.unitree.g1.connection import G1_BASE_JOINTS, G1Connection, LocoState

TTL = 0.3
# Long enough that the deadman never halts mid-test.
DEADMAN_S = 5.0
FORWARD = Twist(linear=Vector3(0.4, 0.0, 0.0), angular=Vector3(0.0, 0.0, 0.1))


class FakeLocoClient:
    """The robot's locomotion service: takes FSM requests at once unless told to ignore them."""

    def __init__(self, state: LocoState) -> None:
        self.state = int(state)
        self.obeys = True
        self.reply: Callable[[], tuple[int, str]] | None = None
        self.SetVelocity = MagicMock(return_value=0)

    def SetFsmId(self, fsm_id: int) -> int:
        if self.obeys:
            self.state = fsm_id
        return 0

    def _Call(self, api_id: int, parameter: str) -> tuple[int, str]:
        if self.reply is not None:
            return self.reply()
        return 0, json.dumps({"data": self.state})

    def moving_calls(self) -> list[tuple[Any, ...]]:
        return [c.args for c in self.SetVelocity.call_args_list if c.args[:3] != (0.0, 0.0, 0.0)]


class FakeSwitcher:
    def CheckMode(self) -> tuple[int, dict[str, str]]:
        return 0, {"name": "ai"}


class FakeLowState:
    def Read(self, timeout: float) -> None:
        time.sleep(timeout)

    def Close(self) -> None:
        pass


class FakeTransport:
    def __init__(self) -> None:
        self.subscribers: list[Callable[[Any], None]] = []

    def subscribe(self, cb: Callable[[Any], None], stream: Any = None) -> Callable[[], None]:
        self.subscribers.append(cb)
        return lambda: self.subscribers.remove(cb)

    def publish(self, msg: Any) -> None:
        for cb in list(self.subscribers):
            cb(msg)

    def broadcast(self, stream: Any, msg: Any) -> None:
        pass

    def stop(self) -> None:
        self.subscribers.clear()


Connect = Callable[..., tuple[G1Connection, FakeLocoClient]]


@pytest.fixture
def connect(monkeypatch: pytest.MonkeyPatch) -> Iterator[Connect]:
    """Start a ``G1Connection`` on a fake robot in ``state``, and stop it at the end."""
    made: list[G1Connection] = []

    def build(state: LocoState, **config: Any) -> tuple[G1Connection, FakeLocoClient]:
        loco = FakeLocoClient(state)
        monkeypatch.setattr(
            connection, "_open_sdk", lambda interface: (FakeSwitcher(), loco, FakeLowState())
        )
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
def test_steps_refuse_from_the_wrong_state(connect: Connect, state: LocoState, step: str) -> None:
    conn, loco = connect(state)
    loco.SetFsmId = MagicMock()  # type: ignore[method-assign]
    assert not getattr(conn, step)()
    loco.SetFsmId.assert_not_called()


def test_step_the_robot_ignores_times_out(connect: Connect) -> None:
    conn, loco = connect(LocoState.DAMP)
    loco.obeys = False
    assert not conn.ready()
    assert conn.get_state() == "DAMP"


def test_slow_turn_in_place_is_raised_to_the_floor(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)
    _drive(conn, Twist(linear=Vector3(0.0, 0.0, 0.0), angular=Vector3(0.0, 0.0, -0.3)))
    assert loco.moving_calls() == [(0.0, 0.0, -0.9, TTL)]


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


def test_stale_walking_state_closes_the_gate(connect: Connect) -> None:
    # Polled once a second, so nothing refreshes the state during the test.
    conn, loco = connect(LocoState.WALKING, state_poll_hz=1.0)
    conn._state_at -= 1.0
    _drive(conn, FORWARD)
    assert loco.moving_calls() == []


def test_stopping_mid_walk_leaves_the_robot_still(connect: Connect) -> None:
    conn, loco = connect(LocoState.WALKING)
    _drive(conn, FORWARD)

    conn.stop()
    conn._on_twist(FORWARD)

    calls = [c.args for c in loco.SetVelocity.call_args_list]
    assert calls[0] == (0.4, 0.0, 0.1, TTL)
    assert calls[-1] == (0.0, 0.0, 0.0, TTL)
    assert loco.moving_calls() == [(0.4, 0.0, 0.1, TTL)]
    assert all(call[3] == TTL for call in calls)
