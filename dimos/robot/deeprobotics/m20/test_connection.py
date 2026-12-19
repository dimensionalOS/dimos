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
from concurrent.futures import Future
from dataclasses import dataclass, fields
import json
import math
import socket
import struct
from threading import Event, Thread, current_thread
import time
from typing import Any
from unittest.mock import MagicMock

import pytest
from pytest_mock import MockerFixture

from dimos.core.introspection.module.info import extract_rpc_info
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.sensor_msgs.BatteryState import BatteryState as LCMBatteryState
from dimos.msgs.sensor_msgs.BatteryState import BatteryState
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.std_msgs.UInt32 import UInt32
from dimos.robot.deeprobotics.m20 import connection as m20_connection
from dimos.robot.deeprobotics.m20.connection import M20Connection, dock_failure
from dimos.robot.deeprobotics.m20.constants import (
    CHARGE_CHARGING,
    CHARGE_COMMAND_START,
    CHARGE_COMMAND_STOP,
    CHARGE_ENTERING,
    CHARGE_ERROR,
    CHARGE_EXITING,
    CHARGE_IDLE,
    CHARGE_ON_DOCK,
    GAIT_BASIC,
    GAIT_STAIR_AGILE,
    MOTION_RL_CONTROL,
    MOTION_SIT,
    MOTION_STAND,
    USAGE_MODE_NAVIGATION,
)

INPUTS = ("requested_cmd_vel", "command_ready", "motion_state", "gait_state", "odometry")
OUTPUTS = ("cmd_vel", "motion_state_cmd", "gait_cmd", "odom", "goal", "battery")

MAGIC = bytes.fromhex("eb91eb90")
HEADER = struct.Struct("<4sHHB7s")
JSON_ENCODING = 1
REPORT_TYPE = 1002
MOTION_STATUS_REPORT = 4
ERROR_LIST_REPORT = 3
BATTERY_STATUS_REPORT = 5
BASIC_STATUS_REPORT = 6
CHARGE_MESSAGE = (2, 24)
LIGHT_MESSAGE = (1101, 2)
HEARTBEAT_MESSAGE = (100, 100)


# BatteryStatus of a Type 1002 Command 5 report, as an M20 sends it from its dock.
BATTERY_STATUS: dict[str, Any] = {
    "VoltageLeft": 83,
    "VoltageRight": 81,
    "BatteryLevelLeft": 82,
    "BatteryLevelRight": 98,
    "battery_temperatureLeft": 34.29999923706055,
    "battery_temperatureRight": 35.79999923706055,
    "chargeLeft": True,
    "chargeRight": True,
    "serialLeft": "",
    "serialRight": "",
}


class FakeTransport:
    def __init__(self) -> None:
        self.subscribers: list[Callable[[Any], None]] = []
        self.sent: list[Any] = []

    def subscribe(self, cb: Callable[[Any], None], stream: Any = None) -> Callable[[], None]:
        self.subscribers.append(cb)
        return lambda: self.subscribers.remove(cb)

    def publish(self, msg: Any) -> None:
        for cb in list(self.subscribers):
            cb(msg)

    def broadcast(self, stream: Any, msg: Any) -> None:
        self.sent.append(msg)
        self.publish(msg)

    def stop(self) -> None:
        self.subscribers.clear()


class FakeBasicServer:
    """Loopback basic_server that reports to whoever sends it heartbeats."""

    def __init__(self) -> None:
        self.charge = CHARGE_IDLE
        self.usage_mode = USAGE_MODE_NAVIGATION
        self.errors: list[int] = []
        self.battery: dict[str, Any] = dict(BATTERY_STATUS)
        self.lights = {"Front": 0, "Back": 0}
        self.received: list[dict[str, Any]] = []
        self.requests: list[dict[str, Any]] = []
        self.raw: list[bytes] = []
        self.reporting = True
        self._stop = Event()
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind(("127.0.0.1", 0))
        self._socket.settimeout(0.02)
        self.port = int(self._socket.getsockname()[1])
        self._listener = socket.create_server(("127.0.0.1", 0))
        self._listener.settimeout(0.02)
        self.tcp_port = int(self._listener.getsockname()[1])
        self._threads = [
            Thread(target=self._run, daemon=True),
            Thread(target=self._serve_requests, daemon=True),
        ]
        for thread in self._threads:
            thread.start()

    def close(self) -> None:
        self._stop.set()
        for thread in self._threads:
            thread.join()
        self._socket.close()
        self._listener.close()

    def charge_commands(self) -> list[int]:
        return [
            frame["Items"]["Charge"]
            for frame in list(self.received)
            if (frame["Type"], frame["Command"]) == CHARGE_MESSAGE
        ]

    def _run(self) -> None:
        peer = None
        while not self._stop.is_set():
            try:
                data, peer = self._socket.recvfrom(0xFFFF)
                self.raw.append(data)
                self.received.append(json.loads(data[HEADER.size :])["PatrolDevice"])
            except TimeoutError:
                pass
            if peer is None or not self.reporting:
                continue
            for frame in (
                b"garbage",
                MAGIC + b"\0" * 12 + b"{not json",
                MAGIC + b"\0" * 12 + b"[" * 20_000,
                self._report(MOTION_STATUS_REPORT, {"MotionStatus": {"Height": 0.5}}),
                self._report(
                    BATTERY_STATUS_REPORT,
                    {"BatteryStatus": self.battery, "Led": {"Fill": dict(self.lights)}},
                ),
                self._report(
                    BASIC_STATUS_REPORT,
                    {
                        "BasicStatus": {
                            "MotionState": MOTION_RL_CONTROL,
                            "Charge": self.charge,
                            "ControlUsageMode": self.usage_mode,
                        }
                    },
                ),
                self._report(ERROR_LIST_REPORT, {"ErrorList": [{"errorCode": []}]}),
                self._report(
                    ERROR_LIST_REPORT,
                    {"ErrorList": [{"errorCode": code} for code in [0, *self.errors]]},
                ),
            ):
                self._socket.sendto(frame, peer)

    def _serve_requests(self) -> None:
        while not self._stop.is_set():
            try:
                client, _address = self._listener.accept()
            except TimeoutError:
                continue
            with client:
                _magic, length, message_id, _encoding, _reserved = HEADER.unpack(
                    client.recv(HEADER.size, socket.MSG_WAITALL)
                )
                request = json.loads(client.recv(length, socket.MSG_WAITALL))["PatrolDevice"]
                self.requests.append(request)
                if (request["Type"], request["Command"]) == LIGHT_MESSAGE:
                    self.lights = dict(request["Items"])
                body = json.dumps({"PatrolDevice": {**request, "Items": {"ErrorCode": 0}}}).encode()
                client.sendall(
                    HEADER.pack(MAGIC, len(body), message_id, JSON_ENCODING, b"\0" * 7) + body
                )

    @staticmethod
    def _report(command: int, items: dict[str, Any]) -> bytes:
        body = json.dumps(
            {"PatrolDevice": {"Type": REPORT_TYPE, "Command": command, "Items": items}}
        ).encode()
        return HEADER.pack(MAGIC, len(body), 1, JSON_ENCODING, b"\0" * 7) + body


@dataclass
class Mocks:
    cmd_vel: MagicMock
    goal: MagicMock
    motion_state_cmd: MagicMock
    gait_cmd: MagicMock
    battery: MagicMock
    stand: MagicMock


@pytest.fixture
def server() -> Iterator[FakeBasicServer]:
    fake = FakeBasicServer()
    try:
        yield fake
    finally:
        fake.close()


@pytest.fixture
def mocks() -> Mocks:
    return Mocks(**{field.name: MagicMock() for field in fields(Mocks)})


@pytest.fixture
def connection(
    server: FakeBasicServer, mocks: Mocks, mocker: MockerFixture
) -> Iterator[M20Connection]:
    module = M20Connection(
        basic_server_host="127.0.0.1",
        basic_server_tcp_port=server.tcp_port,
        basic_server_udp_port=server.port,
        dock_settle_s=0.05,
        dock_start_timeout_s=0.4,
        dock_timeout_s=1.5,
        undock_timeout_s=3.0,
    )
    for name in ("cmd_vel", "goal", "motion_state_cmd", "gait_cmd", "battery"):
        mocker.patch.object(module, name, getattr(mocks, name))
    mocks.stand.return_value = True
    mocker.patch.object(module, "_stand", mocks.stand)
    module._motion_state = MOTION_RL_CONTROL
    module._basic_server.start()
    try:
        yield module
    finally:
        module.stop()


@pytest.fixture
def started(
    server: FakeBasicServer, mocker: MockerFixture
) -> Iterator[Callable[..., M20Connection]]:
    """Start M20Connections on fake streams with the given methods stubbed, and stop the ones a test left running."""
    built: list[M20Connection] = []

    def start(stubs: dict[str, Callable[..., Any]] | None = None, **config: Any) -> M20Connection:
        conn = M20Connection(
            basic_server_host="127.0.0.1",
            basic_server_udp_port=server.port,
            **config,
        )
        for name in INPUTS + OUTPUTS:
            getattr(conn, name).transport = FakeTransport()
        for name, stub in ({"standup": lambda: True} if stubs is None else stubs).items():
            mocker.patch.object(conn, name, side_effect=stub)
        conn.start()
        built.append(conn)
        return conn

    yield start
    for conn in built:
        if not conn._stopping.is_set():
            conn.stop()


def _transport(stream: In[Any] | Out[Any]) -> FakeTransport:
    transport = stream.transport
    assert isinstance(transport, FakeTransport)
    return transport


def _wait_until(condition: Callable[[], bool], timeout_s: float = 3.0) -> None:
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "condition not met in time"
        time.sleep(0.01)


def _wait_for_status(module: M20Connection, status: int) -> None:
    _wait_until(lambda: module._fresh_charge_status() == status)


def _in_background(call: Callable[[], None]) -> Future[None]:
    future: Future[None] = Future()

    def run() -> None:
        try:
            call()
        except Exception as error:
            future.set_exception(error)
        else:
            future.set_result(None)

    Thread(target=run, daemon=True).start()
    return future


def _failure(future: Future[None]) -> str:
    with pytest.raises(RuntimeError) as error:
        future.result(timeout=3.0)
    return str(error.value)


@pytest.mark.parametrize(
    "status,entered,elapsed_s,expected",
    [
        (CHARGE_CHARGING, True, 150.0, None),
        (CHARGE_ERROR, True, 1.0, "the robot reported a charging error"),
        (CHARGE_EXITING, True, 1.0, "the robot gave up and is backing off the dock"),
        (CHARGE_IDLE, True, 1.0, "the robot stopped docking and returned to idle"),
        (CHARGE_IDLE, False, 1.0, None),
        (CHARGE_IDLE, False, 5.0, "the robot did not accept the dock command"),
        (CHARGE_ENTERING, True, 149.0, None),
        (CHARGE_ENTERING, True, 150.0, "timed out after 150 s"),
        (CHARGE_ON_DOCK, True, 149.0, None),
        (CHARGE_ON_DOCK, True, 150.0, "the robot is on the dock but not charging"),
    ],
)
def test_dock_failure(status: int, entered: bool, elapsed_s: float, expected: str | None) -> None:
    assert (
        dock_failure(status, entered, elapsed_s, start_timeout_s=5.0, dock_timeout_s=150.0)
        == expected
    )


def test_reports_update_the_status_past_malformed_frames(
    connection: M20Connection, server: FakeBasicServer
) -> None:
    server.charge = CHARGE_CHARGING
    _wait_for_status(connection, CHARGE_CHARGING)
    assert connection.charge_status() == "charging, battery 90%"

    server.errors = [0x8506]
    _wait_until(lambda: connection._basic_server.charge_error == 0x8506)
    assert (
        connection.charge_status() == "charging, battery 90%, error 0x8506 no current from the dock"
    )

    server.errors = []
    _wait_until(lambda: connection._basic_server.charge_error is None)
    assert connection.charge_status() == "charging, battery 90%"


def test_charge_status_is_unknown_when_reports_go_stale(
    connection: M20Connection, server: FakeBasicServer
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)
    server.reporting = False
    connection.config.report_max_age_s = 0.05
    _wait_until(lambda: connection.charge_status() == "unknown")


def test_battery_reports_publish_one_state_for_both_packs(
    started: Callable[..., M20Connection],
) -> None:
    conn = started()
    sent = _transport(conn.battery).sent
    _wait_until(lambda: len(sent) > 0)

    state = sent[0]
    assert isinstance(state, BatteryState)
    assert state.percentage == pytest.approx(0.90)
    assert state.voltage == pytest.approx(82.0)
    assert state.temperature == pytest.approx(35.8, abs=0.01)


@pytest.mark.parametrize(
    ("charge", "power_supply_status"),
    [
        (CHARGE_CHARGING, LCMBatteryState.POWER_SUPPLY_STATUS_CHARGING),
        (CHARGE_ON_DOCK, LCMBatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING),
        (CHARGE_IDLE, LCMBatteryState.POWER_SUPPLY_STATUS_DISCHARGING),
    ],
)
def test_battery_state_carries_the_charge_state(
    started: Callable[..., M20Connection],
    server: FakeBasicServer,
    charge: int,
    power_supply_status: int,
) -> None:
    server.charge = charge
    conn = started()
    _wait_for_status(conn, charge)
    sent = _transport(conn.battery).sent
    _wait_until(lambda: any(state.power_supply_status == power_supply_status for state in sent))


def test_a_pack_at_zero_volts_is_left_out(
    started: Callable[..., M20Connection], server: FakeBasicServer
) -> None:
    server.battery["VoltageLeft"] = 0
    conn = started()
    _wait_for_status(conn, CHARGE_IDLE)

    state = _transport(conn.battery).sent[0]
    assert state.percentage == pytest.approx(0.98)
    assert state.voltage == pytest.approx(81.0)
    assert conn.charge_status() == "idle, battery 98%"


@pytest.mark.parametrize(
    "battery",
    [{"VoltageLeft": 0, "VoltageRight": 0}, {"BatteryLevelLeft": "82"}],
)
def test_a_report_without_a_usable_pack_is_dropped(
    started: Callable[..., M20Connection], server: FakeBasicServer, battery: dict[str, Any]
) -> None:
    server.battery.update(battery)
    conn = started()
    _wait_for_status(conn, CHARGE_IDLE)

    assert _transport(conn.battery).sent == []
    assert conn.charge_status() == "idle"


def test_set_lights_sends_the_flashlight_request_and_waits_for_the_report(
    connection: M20Connection, server: FakeBasicServer
) -> None:
    assert connection.set_lights(True, False)
    assert [
        (request["Type"], request["Command"], request["Items"]) for request in server.requests
    ] == [(*LIGHT_MESSAGE, {"Front": 1, "Back": 0})]


def test_dock_cancels_nav_then_sends_the_vendor_command_and_returns_once_charging(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)

    docked = _in_background(connection.dock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START])

    mocks.goal.publish.assert_called_once()
    goal = mocks.goal.publish.call_args.args[0]
    assert math.isnan(goal.x) and math.isnan(goal.y) and math.isnan(goal.z)
    mocks.cmd_vel.publish.assert_not_called()

    apdu = next(frame for frame in server.raw if b'"Command":24' in frame)
    magic, length, _message_id, encoding, _reserved = HEADER.unpack(apdu[: HEADER.size])
    assert (magic, encoding, length) == (MAGIC, JSON_ENCODING, len(apdu) - HEADER.size)

    server.charge = CHARGE_ENTERING
    _wait_for_status(connection, CHARGE_ENTERING)
    assert not docked.done()
    server.charge = CHARGE_CHARGING

    assert docked.result(timeout=3.0) is None
    assert connection._charge_job is None


@pytest.mark.parametrize(
    "prepare,status,reason",
    [
        (
            lambda module, server: setattr(server, "charge", CHARGE_CHARGING),
            CHARGE_CHARGING,
            "charge status is charging",
        ),
        (
            lambda module, server: setattr(module, "_motion_state", MOTION_SIT),
            CHARGE_IDLE,
            "not standing",
        ),
    ],
)
def test_dock_refuses_from_a_bad_state(
    connection: M20Connection,
    server: FakeBasicServer,
    mocks: Mocks,
    prepare: Callable[[M20Connection, FakeBasicServer], None],
    status: int,
    reason: str,
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)
    prepare(connection, server)
    _wait_for_status(connection, status)

    with pytest.raises(RuntimeError, match=reason):
        connection.dock()

    assert server.charge_commands() == []
    mocks.goal.publish.assert_not_called()


def test_dock_refuses_without_status_reports(
    server: FakeBasicServer, mocker: MockerFixture
) -> None:
    server.reporting = False
    module = M20Connection(basic_server_host="127.0.0.1", basic_server_udp_port=server.port)
    mocker.patch.object(module, "cmd_vel")
    module._basic_server.start()
    try:
        with pytest.raises(RuntimeError, match="not reporting"):
            module.dock()
    finally:
        module.stop()
    assert server.charge_commands() == []


def test_dock_failure_names_the_vendor_error_even_after_it_clears(
    connection: M20Connection,
    server: FakeBasicServer,
    mocks: Mocks,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)
    docked = _in_background(connection.dock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START])
    server.charge = CHARGE_ENTERING
    _wait_for_status(connection, CHARGE_ENTERING)

    # The watcher reads the error after its status, so a second round with the error up means it has read it.
    watcher_kept_the_error = Event()
    rounds_with_the_error = 0
    fresh_charge_status = connection._fresh_charge_status

    def counting_charge_status() -> int | None:
        nonlocal rounds_with_the_error
        status = fresh_charge_status()
        if current_thread().name == "m20-dock" and connection._basic_server.charge_error == 0x8503:
            rounds_with_the_error += 1
            if rounds_with_the_error == 2:
                watcher_kept_the_error.set()
        return status

    monkeypatch.setattr(connection, "_fresh_charge_status", counting_charge_status)
    server.errors = [0x8503]
    assert watcher_kept_the_error.wait(timeout=3.0)
    server.errors = []
    server.charge = CHARGE_IDLE

    assert _failure(docked) == (
        "Docking failed: the robot stopped docking and returned to idle "
        "(0x8503 no location, reflectors not found). The robot is standing ready to navigate."
    )
    assert server.charge_commands() == [CHARGE_COMMAND_START]
    mocks.stand.assert_called_once()


def test_reports_from_another_sender_are_ignored(
    connection: M20Connection, server: FakeBasicServer
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)
    link = connection._basic_server
    seen: list[int] = []
    notify = link._on_report

    def record() -> None:
        if link.charge is not None:
            seen.append(link.charge.status)
        notify()

    link._on_report = record
    assert link._udp is not None
    forged = FakeBasicServer._report(
        BASIC_STATUS_REPORT,
        {"BasicStatus": {"MotionState": MOTION_RL_CONTROL, "Charge": CHARGE_CHARGING}},
    )
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
        other.sendto(forged, ("127.0.0.1", link._udp.getsockname()[1]))
    # The robot's own reports queue behind the forged one, so it has been handled by now.
    server.charge = CHARGE_ENTERING
    _wait_for_status(connection, CHARGE_ENTERING)

    assert CHARGE_CHARGING not in seen


def test_dock_failure_leaves_a_sitting_robot_sitting(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)
    docked = _in_background(connection.dock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START])
    server.charge = CHARGE_ERROR
    _wait_for_status(connection, CHARGE_ERROR)
    connection._on_motion_state(Int32(MOTION_SIT))
    server.charge = CHARGE_IDLE

    assert _failure(docked).endswith("Call standup() before navigating.")
    mocks.stand.assert_not_called()


def test_gait_is_resent_when_the_robot_drops_it(connection: M20Connection, mocks: Mocks) -> None:
    connection.config.gait_timeout_s = 0.1
    sends: list[int] = []

    def publish(msg: UInt32) -> None:
        sends.append(msg.data)
        if len(sends) == 2:
            connection._on_gait_state(msg)

    mocks.gait_cmd.publish.side_effect = publish

    assert connection._set_gait_and_wait(GAIT_STAIR_AGILE) is True
    assert sends == [GAIT_STAIR_AGILE, GAIT_STAIR_AGILE]


@pytest.mark.parametrize("attempts", [1, 3])
def test_gait_is_sent_as_many_times_as_configured(
    connection: M20Connection, mocks: Mocks, attempts: int
) -> None:
    connection.config.gait_timeout_s = 0.05
    connection.config.gait_command_attempts = attempts

    assert connection._set_gait_and_wait(GAIT_STAIR_AGILE) is False
    assert mocks.gait_cmd.publish.call_count == attempts


def test_dock_rides_through_a_gap_in_the_reports(
    connection: M20Connection, server: FakeBasicServer
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)
    docked = _in_background(connection.dock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START])
    server.charge = CHARGE_ENTERING
    _wait_for_status(connection, CHARGE_ENTERING)

    connection.config.report_max_age_s = 0.05
    server.reporting = False
    _wait_until(lambda: connection.charge_status() == "unknown")
    assert not docked.done()
    server.charge = CHARGE_CHARGING
    server.reporting = True

    assert docked.result(timeout=3.0) is None
    assert server.charge_commands() == [CHARGE_COMMAND_START]


def test_dock_timeout_sends_stop(connection: M20Connection, server: FakeBasicServer) -> None:
    _wait_for_status(connection, CHARGE_IDLE)
    docked = _in_background(connection.dock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START])
    server.charge = CHARGE_ENTERING
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START, CHARGE_COMMAND_STOP])
    server.charge = CHARGE_IDLE

    assert "timed out" in _failure(docked)


def test_undock_leaves_the_dock_and_stands(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    server.charge = CHARGE_CHARGING
    _wait_for_status(connection, CHARGE_CHARGING)

    undocked = _in_background(connection.undock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_STOP])
    server.charge = CHARGE_EXITING
    _wait_for_status(connection, CHARGE_EXITING)
    assert not undocked.done()
    mocks.stand.assert_not_called()
    server.charge = CHARGE_IDLE

    assert undocked.result(timeout=3.0) is None
    mocks.stand.assert_called_once()


def test_undock_cancels_a_running_dock(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)
    docked = _in_background(connection.dock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START])
    server.charge = CHARGE_ENTERING
    _wait_for_status(connection, CHARGE_ENTERING)

    undocked = _in_background(connection.undock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START, CHARGE_COMMAND_STOP])
    server.charge = CHARGE_IDLE

    assert _failure(docked) == "Docking cancelled by undock."
    assert undocked.result(timeout=3.0) is None
    mocks.stand.assert_called_once()


def test_stop_during_the_settle_cancels_without_commanding_the_robot(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    connection.config.dock_settle_s = 5.0
    _wait_for_status(connection, CHARGE_IDLE)
    docked = _in_background(connection.dock)
    _wait_until(lambda: connection._charge_job is not None)

    connection.stop_movement()

    assert _failure(docked) == "Docking cancelled before it started."
    assert connection._charge_job is None
    assert server.charge_commands() == []
    mocks.stand.assert_not_called()

    thread = connection._charge_thread
    assert thread is not None
    _wait_until(lambda: not thread.is_alive())
    connection.config.dock_settle_s = 0.05
    _in_background(connection.dock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START])


def test_undock_racing_the_dock_start_stops_after_it(
    connection: M20Connection, server: FakeBasicServer, mocker: MockerFixture
) -> None:
    send = connection._basic_server.send_charge
    undocks: list[Future[None]] = []

    def undock_while_starting(command: int) -> bool:
        if command == CHARGE_COMMAND_START:
            # The undock queues on the lock the dock holds here; where it lands doesn't change the outcome.
            undock_running = Event()

            def undock() -> None:
                undock_running.set()
                connection.undock()

            undocks.append(_in_background(undock))
            assert undock_running.wait(timeout=3.0)
        return send(command)

    mocker.patch.object(connection._basic_server, "send_charge", side_effect=undock_while_starting)
    _wait_for_status(connection, CHARGE_IDLE)
    docked = _in_background(connection.dock)

    assert _failure(docked) == "Docking cancelled by undock."
    assert undocks[0].result(timeout=3.0) is None
    assert server.charge_commands() == [CHARGE_COMMAND_START, CHARGE_COMMAND_STOP]


def test_stop_movement_cancels_a_running_dock(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)
    docked = _in_background(connection.dock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START])
    server.charge = CHARGE_ENTERING
    _wait_for_status(connection, CHARGE_ENTERING)

    connection.stop_movement()
    undock = connection._charge_job
    assert undock is not None and undock.task == "undock"
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START, CHARGE_COMMAND_STOP])
    server.charge = CHARGE_IDLE

    assert _failure(docked) == "Docking cancelled by undock."
    assert undock.done.wait(timeout=3.0) and undock.failure is None
    mocks.cmd_vel.publish.assert_not_called()


def test_undock_returns_at_once_when_not_on_the_dock(
    connection: M20Connection, server: FakeBasicServer
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)

    connection.undock()

    assert server.charge_commands() == []


def test_undock_stays_off_when_the_vendor_reports_an_exit_timeout(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    server.charge = CHARGE_CHARGING
    _wait_for_status(connection, CHARGE_CHARGING)
    undocked = _in_background(connection.undock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_STOP])
    server.errors = [0x8510]
    server.charge = CHARGE_IDLE

    assert _failure(undocked) == "Undocking failed: 0x8510 dock exit timeout."
    mocks.stand.assert_not_called()


def test_undock_ignores_an_idle_report_from_before_its_command(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks, mocker: MockerFixture
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)
    connection.config.report_max_age_s = 60.0
    connection.config.dock_start_timeout_s = 60.0
    connection.config.undock_timeout_s = 60.0
    docked = _in_background(connection.dock)
    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_START])
    server.reporting = False
    # A heartbeat answered without reports means any earlier report burst has landed.
    heartbeats = len(server.received)
    _wait_until(lambda: len(server.received) > heartbeats)
    undock_waiting = Event()

    def seconds_until(*deadlines: float) -> float | None:
        if current_thread().name == "m20-undock":
            undock_waiting.set()
        return real_seconds_until(*deadlines)

    real_seconds_until = m20_connection._seconds_until
    mocker.patch.object(m20_connection, "_seconds_until", side_effect=seconds_until)

    undocked = _in_background(connection.undock)
    assert undock_waiting.wait(timeout=3.0)
    assert not undocked.done()
    server.reporting = True

    assert undocked.result(timeout=3.0) is None
    assert _failure(docked) == "Docking cancelled by undock."
    assert server.charge_commands() == [CHARGE_COMMAND_START, CHARGE_COMMAND_STOP]
    mocks.stand.assert_called_once()


@pytest.mark.parametrize("name", ["dock", "undock"])
def test_dock_and_undock_are_rpcs_without_parameters(name: str) -> None:
    method = getattr(M20Connection, name)

    assert getattr(method, "__rpc__", False)
    assert extract_rpc_info(method).params == []


def test_commands_are_refused_on_the_dock(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    server.charge = CHARGE_CHARGING
    _wait_for_status(connection, CHARGE_CHARGING)

    assert connection.move(Twist.zero()) is False
    connection.stop_movement()
    assert connection.liedown() is False
    assert connection.standup() is False
    assert connection.set_navigation_terrain("flat") is False

    mocks.cmd_vel.publish.assert_not_called()
    mocks.motion_state_cmd.publish.assert_not_called()
    mocks.gait_cmd.publish.assert_not_called()
    mocks.stand.assert_not_called()


def test_stop_does_not_sit_the_robot_on_the_dock(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    server.charge = CHARGE_CHARGING
    connection.config.auto_stand = True
    _wait_for_status(connection, CHARGE_CHARGING)

    connection.stop()

    mocks.motion_state_cmd.publish.assert_not_called()
    mocks.cmd_vel.publish.assert_not_called()


def test_requested_velocity_reaches_the_robot_off_the_dock(
    started: Callable[..., M20Connection],
) -> None:
    conn = started()
    _wait_for_status(conn, CHARGE_IDLE)
    twist = Twist(linear=Vector3(0.3, 0.0, 0.0), angular=Vector3(0.0, 0.0, 0.1))

    _transport(conn.requested_cmd_vel).publish(twist)

    assert _transport(conn.cmd_vel).sent == [twist]
    assert _transport(conn.goal).sent == []


def test_requested_velocity_is_dropped_on_the_dock_and_cancels_the_goal_once(
    started: Callable[..., M20Connection], server: FakeBasicServer
) -> None:
    server.charge = CHARGE_CHARGING
    conn = started()
    _wait_for_status(conn, CHARGE_CHARGING)

    for _ in range(5):
        _transport(conn.requested_cmd_vel).publish(Twist(linear=Vector3(0.3, 0.0, 0.0)))

    assert _transport(conn.cmd_vel).sent == []
    (goal,) = _transport(conn.goal).sent
    assert math.isnan(goal.x)


def test_requested_velocity_cancels_the_goal_again_after_moving_off_the_dock(
    started: Callable[..., M20Connection], server: FakeBasicServer
) -> None:
    server.charge = CHARGE_CHARGING
    conn = started()
    _wait_for_status(conn, CHARGE_CHARGING)
    velocity = Twist(linear=Vector3(0.3, 0.0, 0.0))
    _transport(conn.requested_cmd_vel).publish(velocity)
    server.charge = CHARGE_IDLE
    _wait_for_status(conn, CHARGE_IDLE)
    _transport(conn.requested_cmd_vel).publish(velocity)
    server.charge = CHARGE_CHARGING
    _wait_for_status(conn, CHARGE_CHARGING)

    for _ in range(3):
        _transport(conn.requested_cmd_vel).publish(velocity)

    assert _transport(conn.cmd_vel).sent == [velocity]
    assert len(_transport(conn.goal).sent) == 2


def test_an_idle_report_rearms_the_goal_cancel_without_any_velocity(
    started: Callable[..., M20Connection], server: FakeBasicServer
) -> None:
    server.charge = CHARGE_CHARGING
    conn = started()
    _wait_for_status(conn, CHARGE_CHARGING)
    velocity = Twist(linear=Vector3(0.3, 0.0, 0.0))
    _transport(conn.requested_cmd_vel).publish(velocity)
    server.charge = CHARGE_IDLE
    _wait_for_status(conn, CHARGE_IDLE)
    # Reports are handled in order, so a later report means the idle one was fully handled.
    idle_report = conn._basic_server.charge
    assert idle_report is not None
    _wait_until(
        lambda: (report := conn._basic_server.charge) is not None
        and report.received_at > idle_report.received_at
    )
    server.charge = CHARGE_CHARGING
    _wait_for_status(conn, CHARGE_CHARGING)

    _transport(conn.requested_cmd_vel).publish(velocity)

    assert _transport(conn.cmd_vel).sent == []
    assert len(_transport(conn.goal).sent) == 2


def test_the_dock_guards_hold_when_reports_go_stale(
    connection: M20Connection,
    server: FakeBasicServer,
    mocks: Mocks,
) -> None:
    server.charge = CHARGE_CHARGING
    connection.config.auto_stand = True
    _wait_for_status(connection, CHARGE_CHARGING)
    server.reporting = False
    connection.config.report_max_age_s = 0.05
    _wait_until(lambda: connection.charge_status() == "unknown")

    assert connection.move(Twist.zero()) is False
    connection.stop()

    mocks.motion_state_cmd.publish.assert_not_called()
    mocks.cmd_vel.publish.assert_not_called()


def test_auto_stand_undocks_when_on_the_dock(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    server.charge = CHARGE_CHARGING
    _wait_for_status(connection, CHARGE_CHARGING)

    stood = _in_background(connection._auto_stand)

    _wait_until(lambda: server.charge_commands() == [CHARGE_COMMAND_STOP])
    mocks.stand.assert_not_called()
    server.charge = CHARGE_IDLE
    assert stood.result(timeout=3.0) is None
    mocks.stand.assert_called_once()


def test_auto_stand_stands_when_idle(
    connection: M20Connection, server: FakeBasicServer, mocks: Mocks
) -> None:
    _wait_for_status(connection, CHARGE_IDLE)

    connection._auto_stand()

    mocks.stand.assert_called_once()
    assert server.charge_commands() == []


def test_auto_stand_stands_without_status(server: FakeBasicServer, mocker: MockerFixture) -> None:
    server.reporting = False
    module = M20Connection(
        basic_server_host="127.0.0.1", basic_server_udp_port=server.port, charge_status_wait_s=0
    )
    mocker.patch.object(module, "cmd_vel")
    stand = mocker.patch.object(module, "_stand")
    try:
        module._auto_stand()
    finally:
        module.stop()

    stand.assert_called_once()


def test_heartbeat_sends_a_type_100_apdu_to_the_udp_port(
    started: Callable[..., M20Connection], server: FakeBasicServer
) -> None:
    started()
    _wait_until(lambda: len(server.raw) > 0)
    datagram = server.raw[0]
    magic, length, _message_id, encoding, _reserved = HEADER.unpack_from(datagram)
    payload = datagram[HEADER.size :]
    device = json.loads(payload)["PatrolDevice"]
    assert (magic, length, encoding) == (MAGIC, len(payload), JSON_ENCODING)
    assert (device["Type"], device["Command"]) == HEARTBEAT_MESSAGE


@pytest.mark.parametrize("robot_sits", [True, False])
def test_stop_lies_the_robot_down_it_stood_up_and_waits_for_sit(
    started: Callable[..., M20Connection], mocker: MockerFixture, robot_sits: bool
) -> None:
    conn = started(auto_stand=True, sit_timeout_s=0)
    motion_state = _transport(conn.motion_state)

    def sit() -> bool:
        if robot_sits:
            motion_state.publish(Int32(MOTION_SIT))
        return True

    liedown = mocker.patch.object(conn, "liedown", side_effect=sit)
    stop_movement = mocker.patch.object(conn, "stop_movement")
    warning = mocker.patch.object(m20_connection.logger, "warning")
    conn.stop()
    liedown.assert_called_once()
    stop_movement.assert_not_called()
    assert warning.called is not robot_sits


def test_stop_only_zeroes_velocity_without_auto_stand(
    started: Callable[..., M20Connection], mocker: MockerFixture
) -> None:
    conn = started()
    liedown = mocker.patch.object(conn, "liedown")
    stop_movement = mocker.patch.object(conn, "stop_movement")
    conn.stop()
    stop_movement.assert_called_once()
    liedown.assert_not_called()


def test_a_stop_during_standup_leaves_sit_as_the_last_posture_command(
    started: Callable[..., M20Connection],
) -> None:
    conn = started({}, auto_stand=True)
    sent = _transport(conn.motion_state_cmd).sent
    _transport(conn.motion_state_cmd).subscribe(
        lambda msg: _transport(conn.motion_state).publish(msg) if msg.data == MOTION_SIT else None
    )
    _wait_until(lambda: [msg.data for msg in sent] == [MOTION_STAND])
    conn.stop()
    assert [msg.data for msg in sent] == [MOTION_STAND, MOTION_SIT]
    assert conn._auto_stand_thread is not None and not conn._auto_stand_thread.is_alive()


class FakeRobot:
    """Answers posture and gait commands, and resets the gait to Basic late_resets times after a stand."""

    def __init__(self, conn: M20Connection, mocks: Mocks, late_resets: int) -> None:
        self.conn = conn
        self.late_resets = late_resets
        self.gaits: list[int] = []
        self.modes = 0
        self.pending_reset = False
        mocks.motion_state_cmd.publish.side_effect = conn._on_motion_state
        mocks.gait_cmd.publish.side_effect = self._gait

    def mode(self, _mode: int) -> bool:
        self.modes += 1
        return True

    def _gait(self, msg: UInt32) -> None:
        self.gaits.append(msg.data)
        self.conn._on_gait_state(msg)
        if msg.data != GAIT_BASIC and self.late_resets > 0:
            self.late_resets -= 1
            self.pending_reset = True

    def holds(self, condition: Callable[[], bool], duration_s: float) -> bool:
        """The late reset lands inside the hold window, after the stand."""
        if self.pending_reset:
            self.pending_reset = False
            self.conn._on_gait_state(UInt32(GAIT_BASIC))
        return M20Connection._holds(self.conn, condition, duration_s)


@pytest.mark.parametrize("late_resets,stood", [(0, True), (2, True), (3, False)])
def test_stand_resends_navigation_after_the_late_gait_reset(
    connection: M20Connection,
    mocks: Mocks,
    mocker: MockerFixture,
    late_resets: int,
    stood: bool,
) -> None:
    connection.config.vendor_gait_wait_s = 0.3
    connection.config.gait_timeout_s = 0.3
    connection.config.control_ready_timeout_s = 0.1
    # the fake bridge says ready once, so it must not age out during the stand
    connection.config.command_ready_max_age_s = math.inf
    connection._on_command_ready(Bool(True))
    connection._motion_state = MOTION_SIT
    robot = FakeRobot(connection, mocks, late_resets)
    mocker.patch.object(connection._basic_server, "set_usage_mode", side_effect=robot.mode)
    mocker.patch.object(connection, "_holds", side_effect=robot.holds)

    assert M20Connection._stand(connection) is stood

    assert robot.modes == min(late_resets + 1, 3)
    assert robot.gaits == [GAIT_BASIC, GAIT_STAIR_AGILE] * robot.modes
