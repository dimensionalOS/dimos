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
import json
import threading
from typing import Any, get_type_hints
import uuid

import pytest
from pytest_mock import MockerFixture

from dimos.core.transport import ZenohTransport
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
    assert {
        k: str(v) for k, v in streams(M20ControllerClient).items() if k in streams(M20Controller)
    } == {k: str(v) for k, v in streams(M20Controller).items() if k in streams(M20ControllerClient)}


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
            if any(predicate(m) for m in self.messages[since:]):
                event.set()
        event.wait()


class _FakeService:
    """The m20-controller service's topics in this process: what the run sends it, and its outputs to publish."""

    def __init__(self) -> None:
        inputs, outputs = ports()
        self.transports: dict[str, ZenohTransport[Any]] = {
            name: ZenohTransport(service.SERVICE_PREFIX + name, t)
            for name, t in {**inputs, **outputs}.items()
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
def fake_service(monkeypatch: pytest.MonkeyPatch) -> Iterator[_FakeService]:
    monkeypatch.setattr(service, "SERVICE_PREFIX", f"test/m20_service_{uuid.uuid4().hex}/")
    fake = _FakeService()
    yield fake
    fake.close()


def _run_transports() -> dict[str, ZenohTransport[Any]]:
    """One run's topics for the client's ports (a run's domain, its own keys)."""
    inputs, outputs = ports()
    run = f"test/m20_run_{uuid.uuid4().hex}/"
    return {name: ZenohTransport(run + name, t) for name, t in {**inputs, **outputs}.items()}


def _start_client(run: dict[str, ZenohTransport[Any]]) -> M20ControllerClient:
    client = M20ControllerClient()
    for name, transport in run.items():
        client.set_transport(name, transport)
    client.start()
    return client


def test_a_run_stopping_leaves_the_controller_holding_and_the_next_run_reconnects(
    fake_service: _FakeService, mocker: MockerFixture
) -> None:
    joints = JointState(name=["fl_hipx"], position=[0.1])
    walking = Twist(Vector3(0.3, 0.0, 0.0), Vector3(0.0, 0.0, 0.0))

    # run 1: its velocity reaches the service, the service's joint state reaches it
    run1 = _run_transports()
    client1 = _start_client(run1)
    joint_state1 = _Inbox(run1["joint_state"])
    _wait_matched(run1["cmd_vel"])
    run1["cmd_vel"].publish(walking)
    fake_service.inbox["cmd_vel"].wait_for(lambda m: m.linear.x == 0.3)
    fake_service.publish("joint_state", joints)
    joint_state1.wait_for(lambda m: m.name == ["fl_hipx"])

    # run 1 stops: a zero velocity, and nothing that would lie the robot down, undock it or stop its charge
    client1.stop()
    fake_service.inbox["cmd_vel"].wait_for(lambda m: m.linear.x == 0.0)
    for port in ("motion_cmd", "gait_cmd", "usage_mode", "dock_cmd"):
        assert fake_service.inbox[port].messages == []
    joint_state1.stop()

    # run 2: a new client on new run topics, on the same service, which is still charging
    reported = threading.Event()
    on_report = M20ControllerClient._on_controller_report

    def heard(self: M20ControllerClient, msg: String) -> None:
        on_report(self, msg)
        reported.set()

    mocker.patch.object(M20ControllerClient, "_on_controller_report", heard)
    run2 = _run_transports()
    client2 = _start_client(run2)
    joint_state2 = _Inbox(run2["joint_state"])
    fake_service.publish(
        "controller_report",
        String(json.dumps({"state": "Lying", "charger_state": CHARGE_CHARGING})),
    )
    reported.wait()
    assert client2.status()["charger_state"] == CHARGE_CHARGING
    fake_service.publish("joint_state", joints)
    joint_state2.wait_for(lambda m: m.name == ["fl_hipx"])
    sent = fake_service.inbox["cmd_vel"].mark()
    _wait_matched(run2["cmd_vel"])
    run2["cmd_vel"].publish(walking)
    fake_service.inbox["cmd_vel"].wait_for(lambda m: m.linear.x == 0.3, since=sent)
    joint_state2.stop()
    client2.stop()
    for transport in (*run1.values(), *run2.values()):
        transport.stop()
