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
from contextlib import contextmanager
import json
import math
import socket
from threading import Condition, Event, Thread, get_ident
from typing import Any

import pytest

from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.sensor_msgs.BatteryState import BatteryState as LCMBatteryState
from dimos.msgs.sensor_msgs.BatteryState import BatteryState
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.std_msgs.UInt32 import UInt32
from dimos.packages.m20.modules.vendor.connection import M20Connection, MonotonicClock, dock_failure
from dimos.packages.m20.modules.vendor.constants import (
    BASIC_SERVER_BASIC_STATUS_COMMAND,
    BASIC_SERVER_BATTERY_STATUS_COMMAND,
    BASIC_SERVER_CHARGE_COMMAND,
    BASIC_SERVER_CHARGE_TYPE,
    BASIC_SERVER_ERROR_LIST_COMMAND,
    BASIC_SERVER_HEADER,
    BASIC_SERVER_HEARTBEAT_COMMAND,
    BASIC_SERVER_HEARTBEAT_TYPE,
    BASIC_SERVER_JSON_ENCODING,
    BASIC_SERVER_LIGHT_COMMAND,
    BASIC_SERVER_MAGIC,
    BASIC_SERVER_MODE_COMMAND,
    BASIC_SERVER_MODE_TYPE,
    BASIC_SERVER_REPORT_TYPE,
    CHARGE_CHARGING,
    CHARGE_COMMAND_START,
    CHARGE_COMMAND_STOP,
    CHARGE_ENTERING,
    CHARGE_ERROR,
    CHARGE_EXITING,
    CHARGE_IDLE,
    CHARGE_ON_DOCK,
    GAIT_BASIC,
    GAIT_FLAT_AGILE,
    GAIT_STAIR_AGILE,
    MOTION_RL_CONTROL,
    MOTION_SIT,
    MOTION_STAND,
    USAGE_MODE_NAVIGATION,
)

INPUTS = ("requested_cmd_vel", "command_ready", "motion_state", "gait_state", "odometry")
OUTPUTS = ("cmd_vel", "motion_state_cmd", "gait_cmd", "odom", "goal", "battery")
MOTION_STATUS_REPORT = 4

# The module's defaults, except no pause before docking and a command path that never goes stale.
CONFIG: dict[str, Any] = {"dock_settle_s": 0.0, "command_ready_max_age_s": math.inf}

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
        self._grew = Condition()

    def subscribe(self, cb: Callable[[Any], None], stream: Any = None) -> Callable[[], None]:
        self.subscribers.append(cb)
        return lambda: self.subscribers.remove(cb)

    def publish(self, msg: Any) -> None:
        for cb in list(self.subscribers):
            cb(msg)

    def broadcast(self, stream: Any, msg: Any) -> None:
        with self._grew:
            self.sent.append(msg)
            self._grew.notify_all()
        self.publish(msg)

    def wait_for_sent(self, count: int) -> list[Any]:
        with self._grew:
            self._grew.wait_for(lambda: len(self.sent) >= count)
            return list(self.sent)

    def stop(self) -> None:
        self.subscribers.clear()


class FakeClock(MonotonicClock):
    """Monotonic time that moves only on advance(), and can wait until the module's threads are all idle."""

    def __init__(self) -> None:
        self.time = 100.0
        self._books = Condition()
        # wakeups of the module's state condition so far, and the count each thread had seen when it last woke
        self._generation = 0
        self._seen: dict[int, int] = {}
        self._parked: set[int] = set()
        self._condition: Condition | None = None
        self._holding = False

    def now(self) -> float:
        return self.time

    def notify_all(self, condition: Condition) -> None:
        self._condition = condition
        if self._holding:
            return
        with self._books:
            self._generation += 1
            self._parked.clear()
            self._books.notify_all()
        condition.notify_all()

    def wait(self, condition: Condition, timeout: float) -> None:
        self._condition = condition
        me = get_ident()
        with self._books:
            # A wakeup since this thread last woke may have changed what it read, so it looks again first.
            park = timeout > 0 and self._seen.get(me) == self._generation
            if park:
                self._parked.add(me)
                self._books.notify_all()
        if park:
            # untimed: fake time only moves with advance(), which wakes the module
            condition.wait()
        with self._books:
            self._parked.discard(me)
            self._seen[me] = self._generation

    def advance(self, seconds: float) -> None:
        if self._condition is None:
            # the module has not waited yet, and every first wait looks again before parking
            self.time += seconds
            return
        with self._condition:
            self.time += seconds
            self.notify_all(self._condition)

    @contextmanager
    def held(self) -> Iterator[None]:
        """Keep the module's waiting threads asleep, then wake them once, so they see only the final state."""
        self._holding = True
        try:
            yield
        finally:
            self._holding = False
            assert self._condition is not None
            with self._condition:
                self.notify_all(self._condition)

    def settle(self, threads: int) -> None:
        """Wait until exactly `threads` module threads wait on state they have fully read."""
        with self._books:
            self._books.wait_for(lambda: len(self._parked) == threads)


class FakeBasicServer:
    """basic_server on loopback: keeps the datagrams sent to it and answers requests with success."""

    def __init__(self) -> None:
        self.lights = {"Front": 0, "Back": 0}
        self.raw: list[bytes] = []
        self.received: list[dict[str, Any]] = []
        self.requests: list[dict[str, Any]] = []
        self.peer: tuple[str, int] | None = None
        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._udp.bind(("127.0.0.1", 0))
        self.port = int(self._udp.getsockname()[1])
        self._listener = socket.create_server(("127.0.0.1", 0))
        self.tcp_port = int(self._listener.getsockname()[1])
        self._closing = False
        self._thread = Thread(target=self._serve_requests, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._closing = True
        socket.create_connection(("127.0.0.1", self.tcp_port)).close()
        self._thread.join()
        self._listener.close()
        self._udp.close()

    def next_datagram(self) -> bytes:
        count = len(self.raw)
        while len(self.raw) == count:
            self._receive(blocking=True)
        return self.raw[count]

    def charge_commands(self, wait_for: int = 0) -> list[int]:
        """The Charge commands received, waiting until there are at least wait_for."""
        while self._receive(blocking=False):
            pass
        while len(commands := self._charge_commands()) < wait_for:
            self._receive(blocking=True)
        return commands

    def mode_requests(self) -> int:
        return sum(
            (request["Type"], request["Command"])
            == (BASIC_SERVER_MODE_TYPE, BASIC_SERVER_MODE_COMMAND)
            for request in self.requests
        )

    def send(self, frame: bytes) -> None:
        assert self.peer is not None
        self._udp.sendto(frame, self.peer)

    def _charge_commands(self) -> list[int]:
        return [
            frame["Items"]["Charge"]
            for frame in self.received
            if (frame["Type"], frame["Command"])
            == (BASIC_SERVER_CHARGE_TYPE, BASIC_SERVER_CHARGE_COMMAND)
        ]

    def _receive(self, blocking: bool) -> bool:
        try:
            data, self.peer = self._udp.recvfrom(0xFFFF, 0 if blocking else socket.MSG_DONTWAIT)
        except BlockingIOError:
            return False
        self.raw.append(data)
        self.received.append(json.loads(data[BASIC_SERVER_HEADER.size :])["PatrolDevice"])
        return True

    def _serve_requests(self) -> None:
        while True:
            client, _address = self._listener.accept()
            with client:
                if self._closing:
                    return
                _magic, length, message_id, _encoding, _reserved = BASIC_SERVER_HEADER.unpack(
                    client.recv(BASIC_SERVER_HEADER.size, socket.MSG_WAITALL)
                )
                request = json.loads(client.recv(length, socket.MSG_WAITALL))["PatrolDevice"]
                self.requests.append(request)
                if (request["Type"], request["Command"]) == (
                    BASIC_SERVER_MODE_TYPE,
                    BASIC_SERVER_LIGHT_COMMAND,
                ):
                    self.lights = dict(request["Items"])
                body = json.dumps({"PatrolDevice": {**request, "Items": {"ErrorCode": 0}}}).encode()
                client.sendall(_apdu(body, message_id))


def _apdu(body: bytes, message_id: int = 1) -> bytes:
    return (
        BASIC_SERVER_HEADER.pack(
            BASIC_SERVER_MAGIC, len(body), message_id, BASIC_SERVER_JSON_ENCODING, b"\0" * 7
        )
        + body
    )


def _report(command: int, items: dict[str, Any]) -> bytes:
    body = {"PatrolDevice": {"Type": BASIC_SERVER_REPORT_TYPE, "Command": command, "Items": items}}
    return _apdu(json.dumps(body).encode())


class Robot:
    """An M20Connection on fake streams and a fake clock, and a scripted M20 answering it."""

    def __init__(self, server: FakeBasicServer, **config: Any) -> None:
        self.server = server
        self.clock = FakeClock()
        self.conn = M20Connection(
            clock=self.clock,
            **{
                "basic_server_host": "127.0.0.1",
                "basic_server_tcp_port": server.tcp_port,
                "basic_server_udp_port": server.port,
                **CONFIG,
                **config,
            },
        )
        for name in INPUTS + OUTPUTS:
            getattr(self.conn, name).transport = FakeTransport()
        self.charge = CHARGE_IDLE
        self.errors: list[int] = []
        self.battery: dict[str, Any] = dict(BATTERY_STATUS)
        # the posture commands this robot carries out, and how many gait commands it ignores first
        self.obeys = {MOTION_STAND, MOTION_RL_CONTROL, MOTION_SIT}
        self.ignored_gaits = 0
        self.stopped = False
        self.stream("motion_state_cmd").subscribe(self._posture)
        self.stream("gait_cmd").subscribe(self._gait)

    def start(self, motion: int | None = MOTION_RL_CONTROL) -> "Robot":
        self.conn.start()
        self.publish("command_ready", Bool(True))
        if motion is not None:
            self.publish("motion_state", Int32(motion))
            self.publish("gait_state", UInt32(GAIT_STAIR_AGILE))
        return self

    def stop(self) -> None:
        self.stopped = True
        self.conn.stop()

    def stream(self, name: str) -> FakeTransport:
        transport = getattr(self.conn, name).transport
        assert isinstance(transport, FakeTransport)
        return transport

    def sent(self, name: str) -> list[Any]:
        return [getattr(msg, "data", msg) for msg in self.stream(name).sent]

    def publish(self, name: str, msg: Any) -> None:
        self.stream(name).publish(msg)

    def report(self, battery_usable: bool = True) -> None:
        """One round of the robot's status reports over UDP, malformed frames among them.

        The battery goes last, so its publish means the whole round was handled.
        """
        basic_status = {
            "MotionState": MOTION_RL_CONTROL,
            "Charge": self.charge,
            "ControlUsageMode": USAGE_MODE_NAVIGATION,
        }
        if self.server.peer is None:
            # the server learns the module's address from its heartbeat
            self.server.next_datagram()
        published = len(self.stream("battery").sent)
        for frame in (
            b"garbage",
            BASIC_SERVER_MAGIC + b"\0" * 12 + b"{not json",
            BASIC_SERVER_MAGIC + b"\0" * 12 + b"[" * 20_000,
            _report(MOTION_STATUS_REPORT, {"MotionStatus": {"Height": 0.5}}),
            _report(BASIC_SERVER_ERROR_LIST_COMMAND, {"ErrorList": [{"errorCode": []}]}),
            _report(BASIC_SERVER_BASIC_STATUS_COMMAND, {"BasicStatus": basic_status}),
            # after the status, so a watcher must also wake for an error-only report
            _report(
                BASIC_SERVER_ERROR_LIST_COMMAND,
                {"ErrorList": [{"errorCode": code} for code in [0, *self.errors]]},
            ),
            _report(
                BASIC_SERVER_BATTERY_STATUS_COMMAND,
                {"BatteryStatus": self.battery, "Led": {"Fill": dict(self.server.lights)}},
            ),
        ):
            self.server.send(frame)
        if battery_usable:
            self.stream("battery").wait_for_sent(published + 1)

    def leave_dock(self) -> None:
        """Report idle twice with time passing, then wait for the stand that follows."""
        self.charge = CHARGE_IDLE
        for _ in range(2):
            self.clock.advance(0.5)
            self.report()
            self.clock.settle(1)

    def finish_stand(self) -> None:
        """Let the stand's final gait hold run out once the stand is waiting in it."""
        self.clock.settle(1)
        self.clock.advance(self.conn.config.vendor_gait_wait_s)

    def _posture(self, msg: Int32) -> None:
        if msg.data in self.obeys:
            self.publish("motion_state", msg)
            if msg.data == MOTION_RL_CONTROL:
                self.publish("gait_state", UInt32(GAIT_BASIC))

    def _gait(self, msg: UInt32) -> None:
        if self.ignored_gaits > 0:
            self.ignored_gaits -= 1
        else:
            self.publish("gait_state", msg)


@pytest.fixture
def server() -> Iterator[FakeBasicServer]:
    fake = FakeBasicServer()
    try:
        yield fake
    finally:
        fake.close()


@pytest.fixture
def make(server: FakeBasicServer) -> Iterator[Callable[..., Robot]]:
    """Build Robots with the given config, and stop the ones a test left running."""
    built: list[Robot] = []

    def build(**config: Any) -> Robot:
        robot = Robot(server, **config)
        built.append(robot)
        return robot

    yield build
    for robot in built:
        if not robot.stopped:
            robot.stop()


@pytest.fixture
def robot(make: Callable[..., Robot]) -> Robot:
    """A started Robot standing ready to walk, its status reported idle."""
    started = make().start()
    started.report()
    return started


def _in_background(call: Callable[[], Any]) -> Future[Any]:
    future: Future[Any] = Future()

    def run() -> None:
        try:
            result = call()
        except Exception as error:
            future.set_exception(error)
        else:
            future.set_result(result)

    Thread(target=run, daemon=True).start()
    return future


def _failure(future: Future[Any]) -> str:
    with pytest.raises(RuntimeError) as error:
        future.result()
    return str(error.value)


def _dock_until_entering(robot: Robot) -> Future[None]:
    """Dock, and have the robot report entering the dock."""
    docked = _in_background(robot.conn.dock)
    assert robot.server.charge_commands(wait_for=1) == [CHARGE_COMMAND_START]
    robot.clock.settle(1)
    robot.charge = CHARGE_ENTERING
    robot.report()
    robot.clock.settle(1)
    return docked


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


def test_reports_update_the_status_past_malformed_frames(robot: Robot) -> None:
    robot.charge = CHARGE_CHARGING
    robot.report()
    assert robot.conn.charge_status() == "charging, battery 90%"

    robot.errors = [0x8506]
    robot.report()
    assert (
        robot.conn.charge_status() == "charging, battery 90%, error 0x8506 no current from the dock"
    )

    robot.errors = []
    robot.report()
    assert robot.conn.charge_status() == "charging, battery 90%"


def test_charge_status_is_unknown_when_reports_go_stale(robot: Robot) -> None:
    assert robot.conn.charge_status() == "idle, battery 90%"
    robot.clock.advance(robot.conn.config.report_max_age_s + 1.0)
    assert robot.conn.charge_status() == "unknown"


def test_reports_from_another_sender_are_ignored(make: Callable[..., Robot]) -> None:
    robot = make().start()
    robot.server.next_datagram()
    peer = robot.server.peer
    assert peer is not None
    forged_battery = dict(BATTERY_STATUS, BatteryLevelLeft=10, BatteryLevelRight=10)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
        for frame in (
            _report(
                BASIC_SERVER_BASIC_STATUS_COMMAND, {"BasicStatus": {"Charge": CHARGE_CHARGING}}
            ),
            _report(BASIC_SERVER_BATTERY_STATUS_COMMAND, {"BatteryStatus": forged_battery}),
        ):
            other.sendto(frame, peer)
    # The robot's own report queues behind the forged ones, so they were handled before it.
    robot.server.send(
        _report(BASIC_SERVER_BATTERY_STATUS_COMMAND, {"BatteryStatus": BATTERY_STATUS})
    )

    state = robot.stream("battery").wait_for_sent(1)[0]
    assert state.percentage == pytest.approx(0.90)
    assert robot.conn.charge_status() == "unknown, battery 90%"


def test_battery_reports_publish_one_state_for_both_packs(robot: Robot) -> None:
    (state,) = robot.sent("battery")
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
    robot: Robot, charge: int, power_supply_status: int
) -> None:
    robot.charge = charge
    robot.report()
    assert robot.sent("battery")[-1].power_supply_status == power_supply_status


def test_a_pack_at_zero_volts_is_left_out(make: Callable[..., Robot]) -> None:
    robot = make().start()
    robot.battery["VoltageLeft"] = 0
    robot.report()

    (state,) = robot.sent("battery")
    assert state.percentage == pytest.approx(0.98)
    assert state.voltage == pytest.approx(81.0)
    assert robot.conn.charge_status() == "idle, battery 98%"


@pytest.mark.parametrize(
    "battery",
    [{"VoltageLeft": 0, "VoltageRight": 0}, {"BatteryLevelLeft": "82"}],
)
def test_a_report_without_a_usable_pack_is_dropped(
    make: Callable[..., Robot], battery: dict[str, Any]
) -> None:
    robot = make().start()
    robot.battery.update(battery)
    robot.report(battery_usable=False)
    # a level the first round never had, so a wrongly accepted first round can't pass for the second
    robot.battery = {**BATTERY_STATUS, "BatteryLevelLeft": 70, "BatteryLevelRight": 80}
    robot.report()

    (state,) = robot.sent("battery")
    assert state.percentage == pytest.approx(0.75)


def test_set_lights_sends_the_flashlight_request_and_waits_for_the_report(robot: Robot) -> None:
    switched = _in_background(lambda: robot.conn.set_lights(True, False))
    robot.clock.settle(1)
    robot.clock.advance(0.5)
    robot.report()

    assert switched.result() is True
    assert [
        (request["Type"], request["Command"], request["Items"]) for request in robot.server.requests
    ] == [(BASIC_SERVER_MODE_TYPE, BASIC_SERVER_LIGHT_COMMAND, {"Front": 1, "Back": 0})]


def test_set_lights_fails_without_a_report_of_the_new_state(robot: Robot) -> None:
    switched = _in_background(lambda: robot.conn.set_lights(True, False))
    robot.clock.settle(1)
    robot.clock.advance(robot.conn.config.light_confirm_s)

    assert switched.result() is False


def test_dock_cancels_nav_then_sends_the_vendor_command_and_returns_once_charging(
    robot: Robot,
) -> None:
    docked = _dock_until_entering(robot)

    (goal,) = robot.sent("goal")
    assert math.isnan(goal.x) and math.isnan(goal.y) and math.isnan(goal.z)
    assert robot.sent("cmd_vel") == []
    apdu = next(frame for frame in robot.server.raw if b'"Command":24' in frame)
    magic, length, _message_id, encoding, _reserved = BASIC_SERVER_HEADER.unpack(
        apdu[: BASIC_SERVER_HEADER.size]
    )
    assert (magic, encoding, length) == (
        BASIC_SERVER_MAGIC,
        BASIC_SERVER_JSON_ENCODING,
        len(apdu) - BASIC_SERVER_HEADER.size,
    )
    assert not docked.done()

    robot.charge = CHARGE_CHARGING
    robot.report()
    assert docked.result() is None


@pytest.mark.parametrize(
    "charge,motion,reason",
    [
        (CHARGE_CHARGING, MOTION_RL_CONTROL, "charge status is charging"),
        (CHARGE_IDLE, MOTION_SIT, "not standing"),
    ],
)
def test_dock_refuses_from_a_bad_state(
    make: Callable[..., Robot], charge: int, motion: int, reason: str
) -> None:
    robot = make().start(motion=motion)
    robot.charge = charge
    robot.report()

    with pytest.raises(RuntimeError, match=reason):
        robot.conn.dock()

    assert robot.server.charge_commands() == []
    assert robot.sent("goal") == []


def test_dock_refuses_without_status_reports(make: Callable[..., Robot]) -> None:
    robot = make().start()
    with pytest.raises(RuntimeError, match="not reporting"):
        robot.conn.dock()
    assert robot.server.charge_commands() == []


def test_dock_failure_names_the_vendor_error_even_after_it_clears(robot: Robot) -> None:
    docked = _in_background(robot.conn.dock)
    robot.server.charge_commands(wait_for=1)
    robot.clock.settle(1)
    robot.charge = CHARGE_ENTERING
    robot.errors = [0x8503]
    robot.report()
    robot.clock.settle(1)
    robot.charge = CHARGE_IDLE
    robot.errors = []
    robot.report()
    robot.finish_stand()

    assert _failure(docked) == (
        "Docking failed: the robot stopped docking and returned to idle "
        "(0x8503 no location, reflectors not found). The robot is standing ready to navigate."
    )
    assert robot.server.charge_commands() == [CHARGE_COMMAND_START]
    assert robot.sent("gait_cmd") == [GAIT_BASIC, GAIT_STAIR_AGILE]


def test_dock_failure_leaves_a_sitting_robot_sitting(robot: Robot) -> None:
    docked = _in_background(robot.conn.dock)
    robot.server.charge_commands(wait_for=1)
    robot.clock.settle(1)
    robot.charge = CHARGE_ERROR
    robot.report()
    robot.clock.settle(1)
    robot.publish("motion_state", Int32(MOTION_SIT))
    robot.charge = CHARGE_IDLE
    robot.report()

    assert _failure(docked).endswith("Call standup() before navigating.")
    assert robot.sent("gait_cmd") == []
    assert robot.server.mode_requests() == 0


def test_dock_rides_through_a_gap_in_the_reports(robot: Robot) -> None:
    docked = _dock_until_entering(robot)
    robot.clock.advance(robot.conn.config.report_max_age_s + 1.0)
    robot.clock.settle(1)
    assert robot.conn.charge_status() == "unknown"
    assert not docked.done()

    robot.charge = CHARGE_CHARGING
    robot.report()

    assert docked.result() is None
    assert robot.server.charge_commands() == [CHARGE_COMMAND_START]


def test_dock_fails_when_the_reports_stop_for_too_long(robot: Robot) -> None:
    docked = _dock_until_entering(robot)
    robot.clock.advance(robot.conn.config.report_max_age_s + 1.0)
    robot.clock.settle(1)
    robot.clock.advance(robot.conn.config.dock_report_gap_s)
    assert robot.server.charge_commands(wait_for=2) == [CHARGE_COMMAND_START, CHARGE_COMMAND_STOP]
    robot.clock.settle(1)
    robot.clock.advance(robot.conn.config.undock_timeout_s)

    assert _failure(docked) == (
        "Docking failed: the robot stopped reporting its charge status. "
        "The robot did not return to idle, so navigation mode was not restored."
    )


def test_dock_waits_for_the_start_timeout_when_it_is_longer_than_the_dock_timeout(
    make: Callable[..., Robot],
) -> None:
    robot = make(dock_timeout_s=1.0, dock_start_timeout_s=5.0, report_max_age_s=100.0).start()
    robot.report()
    docked = _in_background(robot.conn.dock)
    robot.server.charge_commands(wait_for=1)
    robot.clock.settle(1)
    # past the dock timeout but not the start timeout: the watcher waits instead of spinning
    robot.clock.advance(2.0)
    robot.clock.settle(1)
    assert not docked.done()

    robot.clock.advance(3.0)
    robot.finish_stand()

    assert _failure(docked) == (
        "Docking failed: the robot did not accept the dock command. "
        "The robot is standing ready to navigate."
    )


def test_dock_timeout_sends_stop(make: Callable[..., Robot]) -> None:
    robot = make(report_max_age_s=1000.0).start()
    robot.report()
    docked = _dock_until_entering(robot)
    robot.clock.advance(robot.conn.config.dock_timeout_s)
    assert robot.server.charge_commands(wait_for=2) == [CHARGE_COMMAND_START, CHARGE_COMMAND_STOP]
    robot.clock.settle(1)
    robot.clock.advance(robot.conn.config.undock_timeout_s)

    assert _failure(docked) == (
        "Docking failed: timed out after 60 s. "
        "The robot did not return to idle, so navigation mode was not restored."
    )


def test_gait_is_resent_when_the_robot_drops_it(robot: Robot) -> None:
    robot.ignored_gaits = 1
    switched = _in_background(lambda: robot.conn.set_navigation_terrain("flat"))
    robot.clock.settle(1)
    robot.clock.advance(robot.conn.config.gait_timeout_s)

    assert switched.result() is True
    assert robot.sent("gait_cmd") == [GAIT_FLAT_AGILE, GAIT_FLAT_AGILE]


@pytest.mark.parametrize("attempts", [1, 3])
def test_gait_is_sent_as_many_times_as_configured(
    make: Callable[..., Robot], attempts: int
) -> None:
    robot = make(gait_command_attempts=attempts).start()
    robot.ignored_gaits = attempts
    switched = _in_background(lambda: robot.conn.set_navigation_terrain("flat"))
    for _ in range(attempts):
        robot.clock.settle(1)
        robot.clock.advance(robot.conn.config.gait_timeout_s)

    assert switched.result() is False
    assert robot.sent("gait_cmd") == [GAIT_FLAT_AGILE] * attempts


def test_terrain_chosen_while_sitting_is_used_by_the_next_standup(
    make: Callable[..., Robot],
) -> None:
    robot = make().start(motion=MOTION_SIT)
    assert robot.conn.set_navigation_terrain("flat") is True
    assert robot.sent("gait_cmd") == []

    stood = _in_background(robot.conn.standup)
    robot.finish_stand()

    assert stood.result() is True
    assert robot.sent("motion_state_cmd") == [MOTION_STAND, MOTION_RL_CONTROL]
    assert robot.sent("gait_cmd") == [GAIT_BASIC, GAIT_FLAT_AGILE]


def test_move_reports_ready_only_while_command_ready_is_fresh(make: Callable[..., Robot]) -> None:
    robot = make(command_ready_max_age_s=0.5).start()
    twist = Twist(linear=Vector3(0.3, 0.0, 0.0))

    assert robot.conn.move(twist) is True
    robot.clock.advance(0.6)
    assert robot.conn.move(twist) is False
    assert robot.sent("cmd_vel") == [twist, twist]


def test_undock_leaves_the_dock_and_stands(robot: Robot) -> None:
    robot.charge = CHARGE_CHARGING
    robot.report()

    undocked = _in_background(robot.conn.undock)
    assert robot.server.charge_commands(wait_for=1) == [CHARGE_COMMAND_STOP]
    robot.clock.settle(1)
    robot.clock.advance(0.5)
    robot.charge = CHARGE_EXITING
    robot.report()
    robot.clock.settle(1)
    assert not undocked.done()
    assert robot.sent("gait_cmd") == []

    robot.charge = CHARGE_IDLE
    robot.clock.advance(0.5)
    robot.report()
    robot.clock.settle(1)
    # one idle report isn't enough: the error list sent with it may not have landed
    assert not undocked.done()
    robot.clock.advance(0.5)
    robot.report()
    robot.finish_stand()

    assert undocked.result() is None
    assert robot.sent("gait_cmd") == [GAIT_BASIC, GAIT_STAIR_AGILE]


def test_undock_cancels_a_running_dock(robot: Robot) -> None:
    docked = _dock_until_entering(robot)

    undocked = _in_background(robot.conn.undock)
    assert robot.server.charge_commands(wait_for=2) == [CHARGE_COMMAND_START, CHARGE_COMMAND_STOP]
    assert _failure(docked) == "Docking cancelled by undock."
    robot.clock.settle(1)
    robot.leave_dock()
    robot.finish_stand()

    assert undocked.result() is None
    assert robot.sent("gait_cmd") == [GAIT_BASIC, GAIT_STAIR_AGILE]


def test_undock_ignores_an_idle_report_from_before_its_command(robot: Robot) -> None:
    docked = _in_background(robot.conn.dock)
    robot.server.charge_commands(wait_for=1)
    robot.clock.settle(1)

    undocked = _in_background(robot.conn.undock)
    assert robot.server.charge_commands(wait_for=2) == [CHARGE_COMMAND_START, CHARGE_COMMAND_STOP]
    assert _failure(docked) == "Docking cancelled by undock."
    robot.clock.settle(1)
    assert not undocked.done()
    robot.leave_dock()
    robot.finish_stand()

    assert undocked.result() is None


def test_stop_during_the_settle_cancels_without_commanding_the_robot(
    make: Callable[..., Robot],
) -> None:
    robot = make(dock_settle_s=5.0).start()
    robot.report()
    docked = _in_background(robot.conn.dock)
    robot.clock.settle(1)

    robot.conn.stop_movement()

    assert _failure(docked) == "Docking cancelled before it started."
    assert robot.server.charge_commands() == []
    # the dock is gone, so velocity flows again
    twist = Twist(linear=Vector3(0.3, 0.0, 0.0))
    assert robot.conn.move(twist) is True
    assert robot.sent("cmd_vel") == [twist]


def test_stop_movement_cancels_a_running_dock(robot: Robot) -> None:
    docked = _dock_until_entering(robot)

    robot.conn.stop_movement()

    assert robot.server.charge_commands(wait_for=2) == [CHARGE_COMMAND_START, CHARGE_COMMAND_STOP]
    assert _failure(docked) == "Docking cancelled by undock."
    robot.clock.settle(1)
    robot.leave_dock()
    # the undock succeeded: it went on to stand the robot up
    assert robot.sent("gait_cmd") == [GAIT_BASIC, GAIT_STAIR_AGILE]
    assert robot.sent("cmd_vel") == []


def test_undock_returns_at_once_when_not_on_the_dock(robot: Robot) -> None:
    robot.conn.undock()
    assert robot.server.charge_commands() == []


def test_undock_stays_off_when_the_vendor_reports_an_exit_timeout(robot: Robot) -> None:
    robot.charge = CHARGE_CHARGING
    robot.report()
    undocked = _in_background(robot.conn.undock)
    robot.server.charge_commands(wait_for=1)
    robot.clock.settle(1)
    robot.clock.advance(0.5)
    robot.errors = [0x8510]
    robot.charge = CHARGE_IDLE
    robot.report()

    assert _failure(undocked) == "Undocking failed: 0x8510 dock exit timeout."
    assert robot.sent("gait_cmd") == []


def test_undock_ignores_a_fault_active_before_it_began(robot: Robot) -> None:
    robot.charge = CHARGE_CHARGING
    robot.errors = [0x8509]
    robot.report()
    undocked = _in_background(robot.conn.undock)
    robot.server.charge_commands(wait_for=1)
    robot.clock.settle(1)
    robot.charge = CHARGE_IDLE
    robot.clock.advance(0.5)
    robot.report()
    robot.clock.settle(1)
    assert not undocked.done()

    robot.errors = []
    robot.clock.advance(0.5)
    robot.report()
    robot.finish_stand()

    assert undocked.result() is None


def test_undock_fails_when_an_old_fault_comes_back(robot: Robot) -> None:
    robot.charge = CHARGE_CHARGING
    robot.errors = [0x8509]
    robot.report()
    undocked = _in_background(robot.conn.undock)
    robot.server.charge_commands(wait_for=1)
    robot.clock.settle(1)
    robot.charge = CHARGE_EXITING
    robot.errors = []
    robot.clock.advance(0.5)
    robot.report()
    robot.clock.settle(1)

    robot.errors = [0x8509]
    robot.clock.advance(0.5)
    robot.report()

    assert _failure(undocked) == "Undocking failed: 0x8509 dock entry timeout."


def test_undock_fails_when_an_old_fault_clears_and_returns_between_its_checks(
    robot: Robot,
) -> None:
    robot.charge = CHARGE_CHARGING
    robot.errors = [0x8509]
    robot.report()
    undocked = _in_background(robot.conn.undock)
    robot.server.charge_commands(wait_for=1)
    robot.clock.settle(1)
    robot.clock.advance(0.5)
    robot.clock.settle(1)
    # the watcher sleeps through both, so it never sees the fault cleared
    with robot.clock.held():
        robot.charge = CHARGE_EXITING
        robot.errors = []
        robot.report()
        robot.errors = [0x8509]
        robot.report()

    assert _failure(undocked) == "Undocking failed: 0x8509 dock entry timeout."


def test_a_goal_started_after_undock_is_not_cancelled(robot: Robot) -> None:
    velocity = Twist(linear=Vector3(0.3, 0.0, 0.0))
    robot.charge = CHARGE_CHARGING
    robot.report()
    robot.publish("requested_cmd_vel", velocity)
    undocked = _in_background(robot.conn.undock)
    robot.server.charge_commands(wait_for=1)
    # velocity dropped during the undock belongs to a goal that must not outlive it
    robot.publish("requested_cmd_vel", velocity)
    robot.clock.settle(1)
    robot.leave_dock()
    robot.finish_stand()
    assert undocked.result() is None
    assert len(robot.sent("goal")) == 2

    # the operator's new goal drives velocity and reports keep coming: no further cancel
    robot.publish("requested_cmd_vel", velocity)
    robot.report()
    robot.publish("requested_cmd_vel", velocity)

    assert robot.sent("cmd_vel") == [velocity, velocity]
    assert len(robot.sent("goal")) == 2


def test_velocity_sent_while_the_late_cancel_goes_out_is_dropped(robot: Robot) -> None:
    velocity = Twist(linear=Vector3(0.3, 0.0, 0.0))
    robot.charge = CHARGE_CHARGING
    robot.report()
    robot.publish("requested_cmd_vel", velocity)
    undocked = _in_background(robot.conn.undock)
    robot.server.charge_commands(wait_for=1)
    robot.publish("requested_cmd_vel", velocity)

    # the planner sends more of the old goal's velocity from its own thread as the late cancel goes out
    waiting = Event()
    charge_busy = robot.conn._charge_busy

    def noted_charge_busy() -> bool:
        waiting.set()
        return charge_busy()

    late_sends: list[Thread] = []
    # the sender's own result, so a handler that raised can't pass for one that dropped the velocity
    outcome: Future[None] = Future()

    def send_late_velocity(_goal: Any) -> None:
        if len(robot.sent("goal")) != 2:
            return
        robot.conn._charge_busy = noted_charge_busy  # type: ignore[method-assign]

        def send() -> None:
            try:
                robot.publish("requested_cmd_vel", velocity)
                outcome.set_result(None)
            except BaseException as error:
                outcome.set_exception(error)
            finally:
                # also set when the handler drops it without reaching the lock, so nothing hangs
                waiting.set()

        sender = Thread(target=send)
        late_sends.append(sender)
        sender.start()
        # it has read the job as running and now waits for the lock the cancel holds
        waiting.wait()

    robot.stream("goal").subscribe(send_late_velocity)
    robot.clock.settle(1)
    robot.leave_dock()
    robot.finish_stand()

    assert undocked.result() is None
    for sender in late_sends:
        sender.join()
    assert len(late_sends) == 1
    outcome.result()
    assert robot.sent("cmd_vel") == []


def test_undock_fails_when_the_robot_stays_on_the_dock(robot: Robot) -> None:
    robot.charge = CHARGE_CHARGING
    robot.report()
    undocked = _in_background(robot.conn.undock)
    robot.server.charge_commands(wait_for=1)
    robot.clock.settle(1)
    robot.clock.advance(robot.conn.config.undock_timeout_s)

    assert _failure(undocked) == "Undocking failed: not off the dock after 45 s."
    assert robot.sent("gait_cmd") == []


def test_commands_are_refused_on_the_dock(robot: Robot) -> None:
    robot.charge = CHARGE_CHARGING
    robot.report()

    assert robot.conn.move(Twist.zero()) is False
    robot.conn.stop_movement()
    assert robot.conn.liedown() is False
    assert robot.conn.standup() is False
    assert robot.conn.set_navigation_terrain("flat") is False

    assert robot.sent("cmd_vel") == []
    assert robot.sent("motion_state_cmd") == []
    assert robot.sent("gait_cmd") == []


def test_requested_velocity_reaches_the_robot_off_the_dock(robot: Robot) -> None:
    twist = Twist(linear=Vector3(0.3, 0.0, 0.0), angular=Vector3(0.0, 0.0, 0.1))

    robot.publish("requested_cmd_vel", twist)

    assert robot.sent("cmd_vel") == [twist]
    assert robot.sent("goal") == []


def test_requested_velocity_is_dropped_on_the_dock_and_cancels_the_goal_once(
    robot: Robot,
) -> None:
    robot.charge = CHARGE_CHARGING
    robot.report()

    for _ in range(5):
        robot.publish("requested_cmd_vel", Twist(linear=Vector3(0.3, 0.0, 0.0)))

    assert robot.sent("cmd_vel") == []
    (goal,) = robot.sent("goal")
    assert math.isnan(goal.x)


def test_requested_velocity_cancels_the_goal_again_after_moving_off_the_dock(
    robot: Robot,
) -> None:
    velocity = Twist(linear=Vector3(0.3, 0.0, 0.0))
    robot.charge = CHARGE_CHARGING
    robot.report()
    robot.publish("requested_cmd_vel", velocity)
    robot.charge = CHARGE_IDLE
    robot.report()
    robot.publish("requested_cmd_vel", velocity)
    robot.charge = CHARGE_CHARGING
    robot.report()

    for _ in range(3):
        robot.publish("requested_cmd_vel", velocity)

    assert robot.sent("cmd_vel") == [velocity]
    assert len(robot.sent("goal")) == 2


def test_an_idle_report_rearms_the_goal_cancel_without_any_velocity(robot: Robot) -> None:
    velocity = Twist(linear=Vector3(0.3, 0.0, 0.0))
    robot.charge = CHARGE_CHARGING
    robot.report()
    robot.publish("requested_cmd_vel", velocity)
    robot.charge = CHARGE_IDLE
    robot.report()
    robot.charge = CHARGE_CHARGING
    robot.report()

    robot.publish("requested_cmd_vel", velocity)

    assert robot.sent("cmd_vel") == []
    assert len(robot.sent("goal")) == 2


def test_a_goal_sent_after_the_first_cancel_is_cancelled_when_the_dock_is_left(
    robot: Robot,
) -> None:
    velocity = Twist(linear=Vector3(0.3, 0.0, 0.0))
    robot.charge = CHARGE_CHARGING
    robot.report()
    robot.publish("requested_cmd_vel", velocity)
    # a goal sent after that cancel drives velocity that is dropped too
    robot.publish("requested_cmd_vel", velocity)
    assert len(robot.sent("goal")) == 1

    robot.charge = CHARGE_IDLE
    robot.report()

    assert len(robot.sent("goal")) == 2
    robot.publish("requested_cmd_vel", velocity)
    assert robot.sent("cmd_vel") == [velocity]
    assert len(robot.sent("goal")) == 2


def test_stop_does_not_sit_the_robot_on_the_dock(make: Callable[..., Robot]) -> None:
    robot = make(auto_stand=True)
    robot.charge = CHARGE_CHARGING
    robot.start(motion=None)
    robot.report()
    # on the dock, auto_stand starts by leaving it
    robot.server.charge_commands(wait_for=1)
    robot.clock.settle(1)

    robot.stop()

    assert robot.sent("motion_state_cmd") == []
    assert robot.sent("cmd_vel") == []


def test_the_dock_guards_hold_when_reports_go_stale(robot: Robot) -> None:
    robot.charge = CHARGE_CHARGING
    robot.report()
    robot.clock.advance(robot.conn.config.report_max_age_s + 1.0)
    assert robot.conn.charge_status() == "unknown"

    assert robot.conn.move(Twist.zero()) is False
    robot.stop()

    assert robot.sent("motion_state_cmd") == []
    assert robot.sent("cmd_vel") == []
    assert robot.server.charge_commands() == []


def test_auto_stand_undocks_when_on_the_dock(make: Callable[..., Robot]) -> None:
    robot = make(auto_stand=True)
    robot.charge = CHARGE_CHARGING
    robot.start(motion=None)
    robot.report()

    assert robot.server.charge_commands(wait_for=1) == [CHARGE_COMMAND_STOP]
    robot.clock.settle(1)
    assert robot.sent("motion_state_cmd") == []
    robot.leave_dock()

    assert robot.sent("motion_state_cmd") == [MOTION_STAND, MOTION_RL_CONTROL]
    assert robot.sent("gait_cmd") == [GAIT_BASIC, GAIT_STAIR_AGILE]


def test_auto_stand_stands_when_idle(make: Callable[..., Robot]) -> None:
    robot = make(auto_stand=True)
    robot.start(motion=None)
    robot.report()
    robot.clock.settle(1)

    assert robot.sent("motion_state_cmd") == [MOTION_STAND, MOTION_RL_CONTROL]
    assert robot.sent("gait_cmd") == [GAIT_BASIC, GAIT_STAIR_AGILE]
    assert robot.server.charge_commands() == []


def test_auto_stand_stands_without_status(make: Callable[..., Robot]) -> None:
    robot = make(auto_stand=True).start(motion=None)
    robot.clock.settle(1)
    assert robot.sent("motion_state_cmd") == []

    robot.clock.advance(robot.conn.config.charge_status_wait_s)
    robot.clock.settle(1)

    assert robot.sent("motion_state_cmd") == [MOTION_STAND, MOTION_RL_CONTROL]


def test_start_succeeds_while_the_robot_is_unreachable(make: Callable[..., Robot]) -> None:
    robot = make(basic_server_host="robot.invalid").start()
    assert robot.conn.charge_status() == "unknown"
    robot.stop()


def test_heartbeat_sends_a_type_100_apdu_to_the_udp_port(make: Callable[..., Robot]) -> None:
    robot = make().start()
    datagram = robot.server.next_datagram()
    magic, length, _message_id, encoding, _reserved = BASIC_SERVER_HEADER.unpack_from(datagram)
    payload = datagram[BASIC_SERVER_HEADER.size :]
    device = json.loads(payload)["PatrolDevice"]
    assert (magic, length, encoding) == (
        BASIC_SERVER_MAGIC,
        len(payload),
        BASIC_SERVER_JSON_ENCODING,
    )
    assert (device["Type"], device["Command"]) == (
        BASIC_SERVER_HEARTBEAT_TYPE,
        BASIC_SERVER_HEARTBEAT_COMMAND,
    )


@pytest.mark.parametrize("robot_sits", [True, False])
def test_stop_lies_the_robot_down_it_stood_up_and_waits_for_sit(
    make: Callable[..., Robot], robot_sits: bool
) -> None:
    robot = make(auto_stand=True)
    robot.start(motion=None)
    robot.report()
    robot.finish_stand()
    if not robot_sits:
        robot.obeys.discard(MOTION_SIT)

    stopped = _in_background(robot.stop)
    if not robot_sits:
        robot.clock.settle(1)
        assert not stopped.done()
        robot.clock.advance(robot.conn.config.sit_timeout_s)

    assert stopped.result() is None
    assert robot.sent("motion_state_cmd") == [MOTION_STAND, MOTION_RL_CONTROL, MOTION_SIT]
    assert robot.sent("cmd_vel") == [Twist.zero()]


def test_stop_only_zeroes_velocity_without_auto_stand(robot: Robot) -> None:
    robot.stop()
    assert robot.sent("cmd_vel") == [Twist.zero()]
    assert robot.sent("motion_state_cmd") == []


def test_a_stop_during_standup_leaves_sit_as_the_last_posture_command(
    make: Callable[..., Robot],
) -> None:
    robot = make(auto_stand=True)
    robot.obeys.discard(MOTION_STAND)
    robot.start(motion=None)
    robot.report()
    robot.clock.settle(1)

    robot.stop()

    assert robot.sent("motion_state_cmd") == [MOTION_STAND, MOTION_SIT]


@pytest.mark.parametrize("late_resets,stood", [(0, True), (2, True), (3, False)])
def test_stand_resends_navigation_after_the_late_gait_reset(
    make: Callable[..., Robot], late_resets: int, stood: bool
) -> None:
    robot = make().start(motion=MOTION_SIT)
    standing = _in_background(robot.conn.standup)
    for _ in range(late_resets):
        robot.clock.settle(1)
        # basic_server's late reset to Basic lands while the stand watches the gait hold
        robot.publish("gait_state", UInt32(GAIT_BASIC))
    if stood:
        robot.finish_stand()

    assert standing.result() is stood
    modes = min(late_resets + 1, 3)
    assert robot.server.mode_requests() == modes
    assert robot.sent("gait_cmd") == [GAIT_BASIC, GAIT_STAIR_AGILE] * modes
