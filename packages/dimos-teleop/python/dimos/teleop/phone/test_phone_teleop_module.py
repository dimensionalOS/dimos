# Copyright 2026-2027 Dimensional Inc.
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

"""A phone that holds the button and then goes away must not keep the robot moving."""

from collections.abc import Callable, Iterator
import threading
import time
from unittest.mock import Mock

from fastapi.testclient import TestClient
import pytest
from pytest_mock import MockerFixture

from dimos.core.transport import ZenohTransport
from dimos.msgs.geometry_msgs.TwistStamped import TwistStamped
from dimos.msgs.std_msgs.Bool import Bool
from dimos.teleop.phone import phone_teleop_module
from dimos.teleop.phone.phone_teleop_module import PhoneTeleopModule
from dimos.utils.testing.waiting import wait_until

INPUT_TIMEOUT_S = 0.2


@pytest.fixture(autouse=True)
def clock(mocker: MockerFixture) -> Mock:
    # Advance sensor age explicitly. The control loop still runs on real time.
    clock = mocker.patch.object(phone_teleop_module, "time", wraps=time)
    clock.monotonic.return_value = 10.0
    return clock


@pytest.fixture
def module() -> Iterator[PhoneTeleopModule]:
    module = PhoneTeleopModule(input_timeout_s=INPUT_TIMEOUT_S)
    module._start_control_loop()
    try:
        yield module
    finally:
        module.stop()


@pytest.fixture
def published(module: PhoneTeleopModule, mocker: MockerFixture) -> list[TwistStamped]:
    twists: list[TwistStamped] = []
    mocker.patch.object(module, "_publish_msg", side_effect=twists.append)
    return twists


def _hold_and_tilt(send_bytes: Callable[[bytes], None], published: list[TwistStamped]) -> bytes:
    """Engage level, then pitch the phone forward until the module drives."""
    send_bytes(TwistStamped(linear=[0.0, 0.0, 0.0]).lcm_encode())
    send_bytes(Bool(True).lcm_encode())
    wait_until(lambda: len(published) > 0, timeout=2.0, interval=0.01)
    tilted = TwistStamped(linear=[0.0, -15.0, 0.0]).lcm_encode()
    send_bytes(tilted)
    wait_until(lambda: published[-1].linear.x > 0.0, timeout=2.0, interval=0.01)
    return tilted


@pytest.mark.parametrize(
    "disconnect, reason",
    [
        (False, f"no input for {INPUT_TIMEOUT_S} s"),
        (True, "the phone disconnected"),
    ],
    ids=["silent", "disconnected"],
)
def test_a_phone_that_goes_away_stops_the_robot(
    module: PhoneTeleopModule,
    published: list[TwistStamped],
    mocker: MockerFixture,
    clock: Mock,
    disconnect: bool,
    reason: str,
) -> None:
    warning = mocker.patch.object(phone_teleop_module.logger, "warning")

    with (
        TestClient(module._web_server.app) as client,
        client.websocket_connect("/ws") as phone,
    ):
        _hold_and_tilt(phone.send_bytes, published)
        if disconnect:
            phone.close()
        else:
            clock.monotonic.return_value += INPUT_TIMEOUT_S + 0.01
        wait_until(lambda: published[-1].is_zero(), timeout=2.0, interval=0.01)

    driving = next(index for index, twist in enumerate(published) if not twist.is_zero())
    wait_until(lambda: sum(twist.is_zero() for twist in published[driving:]) == 2, timeout=2.0)
    warning.assert_called_once_with("Phone teleop stops the robot", reason=reason)


def test_repeated_sensor_packets_and_button_presses_do_not_keep_driving(
    module: PhoneTeleopModule, published: list[TwistStamped], clock: Mock
) -> None:
    phone = phone_teleop_module._PhoneInput()
    pressed = Bool(True).lcm_encode()
    tilted = TwistStamped(ts=2.0, linear=[0.0, -15.0, 0.0]).lcm_encode()
    module._on_sensors_bytes(phone, TwistStamped(ts=1.0).lcm_encode())
    module._on_button_bytes(phone, pressed)
    wait_until(lambda: len(published) > 0, timeout=2.0)
    module._on_sensors_bytes(phone, tilted)
    wait_until(lambda: published[-1].linear.x > 0.0, timeout=2.0)

    clock.monotonic.return_value += INPUT_TIMEOUT_S * 0.75
    module._on_sensors_bytes(phone, tilted)
    module._on_button_bytes(phone, pressed)
    # A new sample after the deadline must stop the phone even before the next tick.
    with module._lock:
        clock.monotonic.return_value += INPUT_TIMEOUT_S * 0.75
        module._on_sensors_bytes(phone, TwistStamped(ts=3.0).lcm_encode())
        assert module._driver is None
    wait_until(lambda: published[-1].is_zero(), timeout=2.0)


def test_a_sample_just_before_expiry_keeps_the_phone_engaged(
    module: PhoneTeleopModule, published: list[TwistStamped], clock: Mock
) -> None:
    phone = phone_teleop_module._PhoneInput()
    with module._lock:
        module._on_sensors_bytes(phone, TwistStamped(ts=1.0).lcm_encode())
        module._on_button_bytes(phone, Bool(True).lcm_encode())
        module._control_tick()
        clock.monotonic.return_value += INPUT_TIMEOUT_S * 0.9
        module._control_tick()
        module._on_sensors_bytes(phone, TwistStamped(ts=2.0, linear=[0, -15, 0]).lcm_encode())
        clock.monotonic.return_value += INPUT_TIMEOUT_S * 0.2
        module._stop_tick()
        module._control_tick()
        assert published[-1].linear.x == 0.5
        assert module._driver is phone


def test_a_delayed_first_press_can_engage_with_the_next_fresh_sample(
    module: PhoneTeleopModule, clock: Mock
) -> None:
    phone = phone_teleop_module._PhoneInput()
    pressed = Bool(True).lcm_encode()
    module._on_sensors_bytes(phone, TwistStamped(ts=1.0).lcm_encode())
    clock.monotonic.return_value = 11.0
    module._on_button_bytes(phone, pressed)
    assert module._driver is None

    module._on_sensors_bytes(phone, TwistStamped(ts=2.0).lcm_encode())
    module._on_button_bytes(phone, pressed)
    assert module._driver is phone


def test_a_timeout_requires_a_new_press_before_driving(
    module: PhoneTeleopModule, published: list[TwistStamped], clock: Mock
) -> None:
    with TestClient(module._web_server.app) as client, client.websocket_connect("/ws") as phone:
        _hold_and_tilt(phone.send_bytes, published)
        driver = module._driver
        assert driver is not None
        clock.monotonic.return_value = 11.0
        wait_until(lambda: published[-1].is_zero(), timeout=2.0)

        # The same press must not make the resumed tilt the new neutral position.
        phone.send_bytes(TwistStamped(ts=1.0, linear=[0.0, -15.0, 0.0]).lcm_encode())
        phone.send_bytes(Bool(True).lcm_encode())
        phone.send_bytes(TwistStamped(ts=2.0).lcm_encode())
        wait_until(lambda: driver.sensors is not None and driver.sensors.ts == 2.0, timeout=2.0)
        assert module._driver is None

        phone.send_bytes(Bool(False).lcm_encode())
        wait_until(lambda: not module._stops_remaining, timeout=2.0)
        published.clear()
        _hold_and_tilt(phone.send_bytes, published)


def test_another_tab_cannot_change_or_disconnect_the_driver(
    module: PhoneTeleopModule, published: list[TwistStamped]
) -> None:
    with TestClient(module._web_server.app) as client, client.websocket_connect("/ws") as phone:
        _hold_and_tilt(phone.send_bytes, published)
        driving = len(published)
        with client.websocket_connect("/ws") as other:
            other.send_bytes(TwistStamped(linear=[0.0, 30.0, 0.0]).lcm_encode())
            other.send_bytes(Bool(False).lcm_encode())
        # Observe a control tick before the driver can overwrite the other tab's tilt.
        after_disconnect = len(published)
        wait_until(lambda: len(published) > after_disconnect, timeout=2.0, interval=0.01)
        assert published[-1].linear.x == 0.5
        phone.send_bytes(TwistStamped(linear=[0.0, -30.0, 0.0]).lcm_encode())
        phone.send_bytes(Bool(True).lcm_encode())
        wait_until(lambda: published[-1].linear.x == 1.0, timeout=2.0, interval=0.01)
        assert all(twist.linear.x > 0.0 for twist in published[driving:])
        phone.send_bytes(Bool(False).lcm_encode())
        wait_until(lambda: published[-1].is_zero(), timeout=2.0, interval=0.01)
        assert published[-1].is_zero()


@pytest.mark.parametrize("failure", ["zenoh_error", "zenoh_drop", "error"])
def test_timeout_retries_a_failed_stop(
    module: PhoneTeleopModule, clock: Mock, mocker: MockerFixture, failure: str
) -> None:
    received: list[TwistStamped] = []
    failed = False

    def send(command: TwistStamped) -> None:
        nonlocal failed
        if command.is_zero() and received and not received[-1].is_zero() and not failed:
            failed = True
            if failure == "zenoh_drop":
                return
            raise OSError("transient failure")
        received.append(command)

    if failure.startswith("zenoh"):
        pool = mocker.Mock()
        publisher = pool.acquire.return_value.declare_publisher.return_value
        publisher.put.side_effect = lambda data: send(TwistStamped.lcm_decode(data))
        module.twist_output.transport = ZenohTransport(
            "twist_output", TwistStamped, session_pool=pool
        )
    else:
        mocker.patch.object(module, "_publish_msg", side_effect=send)
    with TestClient(module._web_server.app) as client, client.websocket_connect("/ws") as phone:
        _hold_and_tilt(phone.send_bytes, received)
        clock.monotonic.return_value += INPUT_TIMEOUT_S + 0.01
        wait_until(lambda: received[-1].is_zero(), timeout=2.0)
        assert failed
        assert module._control_loop_thread is not None and module._control_loop_thread.is_alive()


def test_a_failed_zenoh_drive_disengages_until_a_new_press(
    module: PhoneTeleopModule, mocker: MockerFixture
) -> None:
    pool = mocker.Mock()
    publisher = pool.acquire.return_value.declare_publisher.return_value
    module.twist_output.transport = ZenohTransport("twist_output", TwistStamped, session_pool=pool)
    phone = phone_teleop_module._PhoneInput()
    pressed = Bool(True).lcm_encode()

    with module._lock:
        module._on_sensors_bytes(phone, TwistStamped(ts=1.0).lcm_encode())
        module._on_button_bytes(phone, pressed)
        module._control_tick()
        publisher.reset_mock()
        publisher.put.side_effect = [OSError("drive failed"), OSError("stop failed"), None, None]
        module._on_sensors_bytes(phone, TwistStamped(ts=2.0, linear=[0, -15, 0]).lcm_encode())
        module._control_tick()
        assert module._driver is None
        module._on_sensors_bytes(phone, TwistStamped(ts=3.0).lcm_encode())
        module._on_button_bytes(phone, pressed)
        for _ in range(3):
            module._stop_tick()
        assert module._driver is None
        drive, stop, retry, repeat = [
            TwistStamped.lcm_decode(call.args[0]) for call in publisher.put.call_args_list
        ]
        assert drive.linear.x > 0.0
        assert stop.is_zero() and retry.is_zero() and repeat.is_zero()


def test_a_press_during_stop_retries_keeps_its_neutral_pose(
    module: PhoneTeleopModule, mocker: MockerFixture
) -> None:
    phone = phone_teleop_module._PhoneInput()
    send = mocker.patch.object(module, "_publish_msg")
    with module._lock:
        module._on_sensors_bytes(phone, TwistStamped(ts=1.0).lcm_encode())
        module._on_button_bytes(phone, Bool(True).lcm_encode())
        module._control_tick()
        send.side_effect = OSError("stop failed")
        module._on_button_bytes(phone, Bool(False).lcm_encode())
        module._stop_tick()
        module._on_sensors_bytes(phone, TwistStamped(ts=2.0).lcm_encode())
        module._on_button_bytes(phone, Bool(True).lcm_encode())
        module._on_sensors_bytes(phone, TwistStamped(ts=3.0, linear=[0, -15, 0]).lcm_encode())
        send.side_effect = None
        module._stop_tick()
        module._stop_tick()
        module._control_tick()
        assert send.call_args.args[0].linear.x == 0.5
        module._on_sensors_bytes(phone, TwistStamped(ts=4.0).lcm_encode())
        module._control_tick()
        assert send.call_args.args[0].is_zero()


@pytest.mark.parametrize("disconnect_first", [False, True])
def test_shutdown_retries_a_failed_stop(mocker: MockerFixture, disconnect_first: bool) -> None:
    module = PhoneTeleopModule()
    received: list[TwistStamped] = []
    failed = False

    def send(command: TwistStamped) -> None:
        nonlocal failed
        if command.is_zero() and received and not received[-1].is_zero() and not failed:
            failed = True
            if disconnect_first:
                # Hold the first failed send until shutdown owns the retries.
                assert module._stop_event.wait(5)
            raise OSError("transient failure")
        received.append(command)

    mocker.patch.object(module, "_publish_msg", side_effect=send)
    module._start_control_loop()
    try:
        with TestClient(module._web_server.app) as client, client.websocket_connect("/ws") as phone:
            _hold_and_tilt(phone.send_bytes, received)
            # Only shutdown may retry a stop from here on.
            with module._lock:
                mocker.patch.object(module, "_control_tick")
                assert module._is_engaged and not failed
            if disconnect_first:
                phone.close()
                wait_until(lambda: failed, timeout=5.0)
                assert module._stops_remaining == 2
            module._stop_control_loop()
    finally:
        module.stop()
    assert failed
    assert received[-1].is_zero()
    assert module._stops_remaining == 0


@pytest.mark.parametrize("release_button", [True, False])
def test_stop_overtakes_a_stalled_encoder(
    module: PhoneTeleopModule, mocker: MockerFixture, clock: Mock, release_button: bool
) -> None:
    received: list[TwistStamped] = []
    pool = mocker.Mock()
    publisher = pool.acquire.return_value.declare_publisher.return_value
    publisher.put.side_effect = lambda data: received.append(TwistStamped.lcm_decode(data))
    transport = ZenohTransport("twist_output", TwistStamped, session_pool=pool)
    module.twist_output.transport = transport
    entered = threading.Event()
    resume = threading.Event()
    encode = transport.zenoh.encode

    def stall(command: TwistStamped, topic: str) -> bytes:
        if command.linear.x == 1.0:
            entered.set()
            assert resume.wait(5)
        return encode(command, topic)

    mocker.patch.object(transport.zenoh, "encode", side_effect=stall)
    with TestClient(module._web_server.app) as client, client.websocket_connect("/ws") as phone:
        _hold_and_tilt(phone.send_bytes, received)
        phone.send_bytes(TwistStamped(linear=[0, -30, 0]).lcm_encode())
        try:
            assert entered.wait(5)
            # The next drive tick can only start once the stalled send has returned.
            next_tick = mocker.spy(module, "_control_tick")
            if release_button:
                phone.send_bytes(Bool(False).lcm_encode())
            else:
                clock.monotonic.return_value += INPUT_TIMEOUT_S + 0.01
            wait_until(lambda: received[-1].is_zero(), timeout=2.0)
        finally:
            resume.set()
        wait_until(lambda: next_tick.called, timeout=2.0)
        assert all(command.linear.x != 1.0 for command in received)
