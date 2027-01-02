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

"""The service's launch line and its client agree with M20Controller; a run's client comes and goes, the service stays."""

from collections.abc import Callable, Iterator
from contextlib import ExitStack
import json
import threading
from typing import Any, get_type_hints
import uuid

import pytest

from dimos.core.global_config import global_config
from dimos.core.transport import ZenohTransport
from dimos.hardware.sensors.imu.yesense.module import YesenseImu
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.robot.deeprobotics.m20.controller import service
from dimos.robot.deeprobotics.m20.controller.module import (
    CHARGE_CHARGING,
    M20Controller,
    M20ControllerConfig,
)
from dimos.robot.deeprobotics.m20.controller.service import (
    M20_IMU,
    SERVICE_PREFIX,
    M20ControllerClient,
    launch_line,
    ports,
)


def test_the_launch_line_puts_every_port_under_the_service_prefix() -> None:
    blob = json.loads(launch_line(M20ControllerConfig(policy=True)))
    inputs, outputs = ports()
    assert set(blob["topics"]) == set(inputs) | set(outputs)
    assert blob["topics"]["cmd_vel"] == SERVICE_PREFIX + "cmd_vel/geometry_msgs.Twist"
    assert blob["config"]["policy"] is True
    assert "navigation_terrain" not in blob["config"]


@pytest.mark.parametrize("argv", [[], ["--imu"]])
def test_each_service_waits_for_the_router_at_start(
    argv: list[str], monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """The services start with AOS, often before the Host's router: their sessions wait for it instead of failing."""
    for name, value in global_config.model_dump().items():
        monkeypatch.setattr(global_config, name, value)
    service.main(argv)
    session = json.loads(capsys.readouterr().out)["session"]
    assert session["connect_timeout_ms"] == service.longest_router_wait() * 1000
    assert service.longest_router_wait() >= 3600


def test_the_client_has_the_controllers_ports() -> None:
    def streams(cls: type) -> dict[str, object]:
        return {
            k: v
            for k, v in get_type_hints(cls).items()
            if k not in ("config",) and hasattr(v, "__origin__")
        }

    assert streams(M20ControllerClient).keys() >= {
        "cmd_vel",
        "joint_state",
        "controller_report",
        "usage_mode",
    }
    client, controller = streams(M20ControllerClient), streams(M20Controller)
    assert {name: str(hint) for name, hint in client.items() if name in controller} == {
        name: str(hint) for name, hint in controller.items() if name in client
    }


def _wait_matched(transport: ZenohTransport[Any]) -> None:
    """Block until a subscriber on transport's key is declared, so the next publish is not lost."""
    transport.start()
    matched = threading.Event()
    # the stubs type matching_status as a bool; it is a MatchingStatus
    probe: Any = transport.zenoh.session.declare_publisher(transport.channel)

    def on_status(status: Any) -> None:
        if status.matching:
            matched.set()

    listener = probe.declare_matching_listener(on_status)
    on_status(probe.matching_status)
    matched.wait()
    listener.undeclare()
    probe.undeclare()


class _Inbox:
    """What one transport receives, with an event per predicate waited on."""

    def __init__(self, transport: ZenohTransport[Any]) -> None:
        self.messages: list[Any] = []
        self._waits: list[tuple[Callable[[Any], bool], threading.Event]] = []
        self._lock = threading.Lock()
        self.stop = transport.subscribe(self._on)

    def _on(self, msg: Any) -> None:
        with self._lock:
            self.messages.append(msg)
            for predicate, event in self._waits:
                if predicate(msg):
                    event.set()

    def mark(self) -> int:
        with self._lock:
            return len(self.messages)

    def wait_for(self, predicate: Callable[[Any], bool], since: int = 0) -> None:
        """Until a message from index `since` on matches."""
        event = threading.Event()
        with self._lock:
            self._waits.append((predicate, event))
            if any(predicate(message) for message in self.messages[since:]):
                event.set()
        event.wait()


class _FakeService:
    """The m20-controller service's topics in this process: what the run sends it, and its outputs to publish."""

    def __init__(self) -> None:
        inputs, outputs = ports()
        self.transports: dict[str, ZenohTransport[Any]] = {
            name: ZenohTransport(service.SERVICE_PREFIX + name, message_type)
            for name, message_type in {**inputs, **outputs}.items()
        }
        self.inbox = {name: _Inbox(self.transports[name]) for name in inputs}

    def publish(self, port: str, msg: Any) -> None:
        _wait_matched(self.transports[port])
        self.transports[port].publish(msg)

    def close(self) -> None:
        for inbox in self.inbox.values():
            inbox.stop()
        for transport in self.transports.values():
            transport.stop()


@pytest.fixture
def cleanup() -> Iterator[ExitStack]:
    """Everything a test opens, closed even when it fails partway."""
    with ExitStack() as stack:
        yield stack


@pytest.fixture
def fake_service(monkeypatch: pytest.MonkeyPatch, cleanup: ExitStack) -> _FakeService:
    monkeypatch.setattr(service, "SERVICE_PREFIX", f"test/m20_service_{uuid.uuid4().hex}/")
    fake = _FakeService()
    cleanup.callback(fake.close)
    return fake


def _run_transports(cleanup: ExitStack) -> dict[str, ZenohTransport[Any]]:
    """One run's topics for the client's ports (a run's domain, its own keys)."""
    inputs, outputs = ports(M20ControllerClient)
    run = f"test/m20_run_{uuid.uuid4().hex}/"
    transports: dict[str, ZenohTransport[Any]] = {
        name: ZenohTransport(run + name, message_type)
        for name, message_type in {**inputs, **outputs}.items()
    }
    for transport in transports.values():
        cleanup.callback(transport.stop)
    return transports


def _start_client(run: dict[str, ZenohTransport[Any]], cleanup: ExitStack) -> M20ControllerClient:
    client = M20ControllerClient()
    cleanup.callback(client.stop)
    for name, transport in run.items():
        client.set_transport(name, transport)
    client.start()
    return client


def _inbox(transport: ZenohTransport[Any], cleanup: ExitStack) -> _Inbox:
    inbox = _Inbox(transport)
    cleanup.callback(inbox.stop)
    return inbox


def test_a_run_stopping_leaves_the_controller_holding_and_the_next_run_reconnects(
    fake_service: _FakeService, cleanup: ExitStack
) -> None:
    joints = JointState(name=["fl_hipx"], position=[0.1])
    walking = Twist(Vector3(0.3, 0.0, 0.0), Vector3(0.0, 0.0, 0.0))
    commands = fake_service.inbox["cmd_vel"]

    # run 1: its velocity reaches the service, the service's joint state reaches it
    run1 = _run_transports(cleanup)
    client1 = _start_client(run1, cleanup)
    joint_state1 = _inbox(run1["joint_state"], cleanup)
    _wait_matched(run1["cmd_vel"])
    run1["cmd_vel"].publish(walking)
    commands.wait_for(lambda twist: twist.linear.x == 0.3)
    fake_service.publish("joint_state", joints)
    joint_state1.wait_for(lambda state: state.name == ["fl_hipx"])

    # run 1 stops: a zero velocity, and nothing that would lie the robot down, undock it or stop its charge
    client1.stop()
    # the zero velocity is the client's last send on its session, so anything it sent before has arrived
    commands.wait_for(lambda twist: twist.linear.x == 0.0)
    for port in ("motion_cmd", "gait_cmd", "usage_mode", "dock_cmd"):
        assert fake_service.inbox[port].messages == []

    # run 2: a new client on new run topics, on the same service, which is still charging; it asks for the on-change outputs
    asked = fake_service.inbox["state_request"].mark()
    run2 = _run_transports(cleanup)
    _start_client(run2, cleanup)
    fake_service.inbox["state_request"].wait_for(lambda request: True, since=asked)
    joint_state2 = _inbox(run2["joint_state"], cleanup)
    report2 = _inbox(run2["controller_report"], cleanup)
    fake_service.publish(
        "controller_report",
        String(json.dumps({"state": "Lying", "charger_state": CHARGE_CHARGING})),
    )
    report2.wait_for(lambda report: json.loads(report.data)["charger_state"] == CHARGE_CHARGING)
    fake_service.publish("joint_state", joints)
    joint_state2.wait_for(lambda state: state.name == ["fl_hipx"])
    sent = commands.mark()
    _wait_matched(run2["cmd_vel"])
    run2["cmd_vel"].publish(walking)
    commands.wait_for(lambda twist: twist.linear.x == 0.3, since=sent)


def test_the_imu_service_feeds_the_controller_and_a_run_never_does() -> None:
    """The controller's imu / imu_rpy keys are the m20-imu service's outputs; the client has no IMU input to bridge."""
    imu_inputs, imu_outputs = ports(YesenseImu)
    imu_topics = json.loads(launch_line(M20_IMU, YesenseImu))["topics"]
    controller_topics = json.loads(launch_line(M20ControllerConfig()))["topics"]
    assert not imu_inputs
    for port in ("imu", "imu_rpy"):
        assert port in imu_outputs
        assert imu_topics[port] == controller_topics[port]
    assert not {"imu", "imu_rpy"} & ports(M20ControllerClient)[0].keys()


def test_a_reader_joining_the_run_gets_the_on_change_outputs_again(
    fake_service: _FakeService, cleanup: ExitStack
) -> None:
    """A reader that starts listening to dock_state after the client started (the dock detector) makes the client ask again."""
    requests = fake_service.inbox["state_request"]
    run = _run_transports(cleanup)
    _start_client(run, cleanup)
    # the client's own request at start first, so the one counted next can only be the reader's
    requests.wait_for(lambda request: True)
    asked = requests.mark()
    dock_state = _inbox(run["dock_state"], cleanup)
    requests.wait_for(lambda request: True, since=asked)
    fake_service.publish("dock_state", String(json.dumps({"obstacle": None})))
    dock_state.wait_for(lambda state: json.loads(state.data) == {"obstacle": None})
