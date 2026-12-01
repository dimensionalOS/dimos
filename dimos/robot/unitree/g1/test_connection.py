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
from pytest_mock import MockerFixture

from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.unitree.g1.connection import G1Connection, LocoState

TTL = 0.3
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


@pytest.fixture
def conn() -> Iterator[G1Connection]:
    module = G1Connection(
        command_ttl_s=TTL, state_poll_hz=100.0, state_max_age_s=0.5, transition_timeout_s=0.1
    )
    module.loco_state = MagicMock()
    yield module
    module.stop()


def _attach(conn: G1Connection, state: LocoState) -> FakeLocoClient:
    loco = FakeLocoClient(state)
    conn._loco = loco
    return loco


def test_gantry_start_then_velocity_expires_on_the_robot(conn: G1Connection) -> None:
    loco = _attach(conn, LocoState.ZERO_TORQUE)
    assert not conn.walk()
    assert conn.damp()
    conn._on_cmd_vel(FORWARD)
    assert conn.ready()
    conn._on_cmd_vel(FORWARD)
    assert loco.moving_calls() == []

    assert conn.walk()
    conn._on_cmd_vel(FORWARD)
    assert loco.moving_calls() == [(0.4, 0.0, 0.1, TTL)]
    assert conn.get_state() == "WALKING"


@pytest.mark.parametrize(
    ("state", "step"),
    [
        (LocoState.ZERO_TORQUE, "ready"),
        (LocoState.WALKING, "ready"),
        (LocoState.DAMP, "walk"),
        (LocoState.ZERO_TORQUE, "walk"),
    ],
)
def test_steps_refuse_from_the_wrong_state(conn: G1Connection, state: LocoState, step: str) -> None:
    loco = _attach(conn, state)
    loco.SetFsmId = MagicMock()  # type: ignore[method-assign]
    assert not getattr(conn, step)()
    loco.SetFsmId.assert_not_called()


def test_step_the_robot_ignores_times_out(conn: G1Connection) -> None:
    loco = _attach(conn, LocoState.DAMP)
    loco.obeys = False
    assert not conn.ready()
    assert conn.get_state() == "DAMP"


def test_slow_turn_in_place_is_raised_to_the_floor(conn: G1Connection) -> None:
    loco = _attach(conn, LocoState.WALKING)
    conn._read_state()
    conn._on_cmd_vel(Twist(linear=Vector3(0.0, 0.0, 0.0), angular=Vector3(0.0, 0.0, -0.3)))
    assert loco.moving_calls() == [(0.0, 0.0, -0.9, TTL)]


def test_remote_mode_change_closes_the_gate(conn: G1Connection) -> None:
    loco = _attach(conn, LocoState.WALKING)
    conn._read_state()
    loco.state = int(LocoState.DAMP)
    conn._read_state()
    conn._on_cmd_vel(FORWARD)
    assert loco.moving_calls() == []


def test_failed_state_query_closes_the_gate(conn: G1Connection) -> None:
    loco = _attach(conn, LocoState.WALKING)
    conn._read_state()

    def broken() -> tuple[int, str]:
        raise RuntimeError("DDS request timed out")

    loco.reply = broken
    assert conn._read_state() is None
    conn._on_cmd_vel(FORWARD)
    loco.reply = lambda: (0, "{}")
    assert conn._read_state() is None
    conn._on_cmd_vel(FORWARD)
    assert loco.moving_calls() == []


def test_stale_walking_state_closes_the_gate(conn: G1Connection) -> None:
    loco = _attach(conn, LocoState.WALKING)
    conn._read_state()
    conn._state_at -= 1.0
    conn._on_cmd_vel(FORWARD)
    assert loco.moving_calls() == []


def test_stopping_mid_walk_leaves_the_robot_still(mocker: MockerFixture) -> None:
    conn = G1Connection(command_ttl_s=TTL, state_poll_hz=100.0)
    for name in ("cmd_vel", "joint_state", "loco_state"):
        getattr(conn, name).transport = FakeTransport()
    loco = FakeLocoClient(LocoState.WALKING)
    mocker.patch.object(conn, "_connect", return_value=(FakeSwitcher(), loco, FakeLowState()))
    conn.start()
    conn.cmd_vel.transport.publish(FORWARD)

    conn.stop()
    conn._on_cmd_vel(FORWARD)

    calls = [c.args for c in loco.SetVelocity.call_args_list]
    assert calls[0] == (0.4, 0.0, 0.1, TTL)
    assert calls[-1] == (0.0, 0.0, 0.0, TTL)
    assert loco.moving_calls() == [(0.4, 0.0, 0.1, TTL)]
    assert all(call[3] == TTL for call in calls)
