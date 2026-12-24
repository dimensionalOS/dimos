# Copyright 2025-2026 Dimensional Inc.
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

from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
import gc
import threading
import time
from types import SimpleNamespace
from typing import Any
from unittest.mock import MagicMock, Mock, patch
import weakref

import pytest
from pytest_mock import MockerFixture
from reactivex.scheduler import ThreadPoolScheduler

from dimos.core import stream as stream_module
from dimos.core.coordination.python_worker import Actor
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out, RemoteOut, Transport
from dimos.core.testing import MockRobotClient
from dimos.core.transport import LCMTransport, ZenohTransport, pLCMTransport
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.protocol.encode.cbor import decode, encode
from dimos.utils import callback_guard
from dimos.utils.callback_guard import CALLBACK_RAISED
from dimos.utils.testing.waiting import wait_until


class OdometryPublisher(Module):
    odometry: Out[PoseStamped]

    @rpc
    def publish(self, odom: PoseStamped) -> None:
        self.odometry.publish(odom)


class SubscriberBase(Module):
    sub1_msgs: list[PoseStamped]
    sub2_msgs: list[PoseStamped]

    def __init__(self, **kwargs: Any) -> None:
        self.sub1_msgs = []
        self.sub2_msgs = []
        self._sub1_received = threading.Event()
        self._sub2_received = threading.Event()
        super().__init__(**kwargs)

    def _sub1_callback(self, msg) -> None:
        self.sub1_msgs.append(msg)
        self._sub1_received.set()

    def _sub2_callback(self, msg) -> None:
        self.sub2_msgs.append(msg)
        self._sub2_received.set()

    @rpc
    def sub1(self) -> None: ...

    @rpc
    def sub2(self) -> None: ...

    @rpc
    def wait_for_sub1_msg(self, timeout: float = 10) -> bool:
        return self._sub1_received.wait(timeout)

    @rpc
    def wait_for_sub2_msg(self, timeout: float = 10) -> bool:
        return self._sub2_received.wait(timeout)

    @rpc
    def active_subscribers(self):
        return self.odom.transport.active_subscribers

    @rpc
    def sub1_msgs_len(self) -> int:
        return len(self.sub1_msgs)

    @rpc
    def sub2_msgs_len(self) -> int:
        return len(self.sub2_msgs)


class ClassicSubscriber(SubscriberBase):
    odom: In[PoseStamped]
    unsub: Callable[[], None] | None = None
    unsub2: Callable[[], None] | None = None

    @rpc
    def sub1(self) -> None:
        self.unsub = self.odom.subscribe(self._sub1_callback)

    @rpc
    def sub2(self) -> None:
        self.unsub2 = self.odom.subscribe(self._sub2_callback)

    @rpc
    def unsub_all(self) -> None:
        if self.unsub:
            self.unsub()
            self.unsub = None
        if self.unsub2:
            self.unsub2()
            self.unsub2 = None


class RXPYSubscriber(SubscriberBase):
    odom: In[PoseStamped]
    unsub: Callable[[], None] | None = None
    unsub2: Callable[[], None] | None = None

    hot: Callable[[], None] | None = None

    @rpc
    def sub1(self) -> None:
        self.unsub = self.odom.observable().subscribe(self._sub1_callback)

    @rpc
    def sub2(self) -> None:
        self.unsub2 = self.odom.observable().subscribe(self._sub2_callback)

    @rpc
    def unsub_all(self) -> None:
        if self.unsub:
            self.unsub.dispose()
            self.unsub = None
        if self.unsub2:
            self.unsub2.dispose()
            self.unsub2 = None

    @rpc
    def get_next(self):
        return self.odom.get_next()

    @rpc
    def start_hot_getter(self) -> None:
        self.hot = self.odom.hot_latest()

    @rpc
    def stop_hot_getter(self) -> None:
        self.hot.dispose()

    @rpc
    def get_hot(self):
        return self.hot()


class SpyLCMTransport(LCMTransport):
    active_subscribers: int = 0

    def __init__(self, topic: str, type: type, **kwargs) -> None:
        super().__init__(topic, type, **kwargs)
        self._subscriber_map = {}  # Maps unsubscribe functions to track active subs

    def subscribe(self, selfstream: In, callback: Callable) -> Callable[[], None]:
        # Call parent subscribe to get the unsubscribe function
        unsubscribe_fn = super().subscribe(selfstream, callback)

        # Increment counter
        self.active_subscribers += 1

        def wrapped_unsubscribe() -> None:
            # Create wrapper that decrements counter when called
            if wrapped_unsubscribe in self._subscriber_map:
                self.active_subscribers -= 1
                del self._subscriber_map[wrapped_unsubscribe]
            unsubscribe_fn()

        # Track this subscription
        self._subscriber_map[wrapped_unsubscribe] = True

        return wrapped_unsubscribe


@pytest.mark.self_hosted
@pytest.mark.parametrize("subscriber_class", [ClassicSubscriber, RXPYSubscriber])
def test_subscription(dimos, subscriber_class) -> None:
    robot = dimos.deploy(MockRobotClient)

    robot.lidar.transport = SpyLCMTransport("/lidar", PointCloud2)
    robot.odometry.transport = SpyLCMTransport("/odom", PoseStamped)
    robot.mov.transport = pLCMTransport("/mov")

    subscriber = dimos.deploy(subscriber_class)

    subscriber.odom.connect(robot.odometry)

    robot.start()
    subscriber.sub1()
    assert subscriber.wait_for_sub1_msg(), "no odometry reached sub1 within its wait"

    assert subscriber.sub1_msgs_len() > 0
    assert subscriber.sub2_msgs_len() == 0
    assert subscriber.active_subscribers() == 1

    subscriber.sub2()
    assert subscriber.wait_for_sub2_msg(), "no odometry reached sub2 within its wait"

    subscriber.unsub_all()

    assert subscriber.active_subscribers() == 0
    assert subscriber.sub1_msgs_len() != 0
    assert subscriber.sub2_msgs_len() != 0

    total_msg_n = subscriber.sub1_msgs_len() + subscriber.sub2_msgs_len()

    time.sleep(0.5)

    # ensuring no new messages have passed through
    assert total_msg_n == subscriber.sub1_msgs_len() + subscriber.sub2_msgs_len()

    robot.stop()
    subscriber.stop_rpc_client()
    robot.stop_rpc_client()


@pytest.fixture
def odometry_publisher(dimos):
    publisher = dimos.deploy(OdometryPublisher)
    with SpyLCMTransport("/test_get_next/odom", PoseStamped) as transport:
        publisher.odometry.transport = transport
        publisher.start()
        yield publisher


def test_get_next(dimos, odometry_publisher) -> None:
    subscriber = dimos.deploy(RXPYSubscriber)
    subscriber.odom.connect(odometry_publisher.odometry)

    # The replay thread imports open3d between odometry samples, which exceeded
    # get_next's timeout on a loaded runner. Publish only what we test.
    with ThreadPoolExecutor(max_workers=1) as executor:
        for x in (1.0, 2.0):
            expected = PoseStamped(position=[x, 0.0, 0.0], ts=x, frame_id="world")
            received = executor.submit(subscriber.get_next)
            wait_until(lambda: subscriber.active_subscribers() == 1, timeout=5.0)
            assert not received.done()

            odometry_publisher.publish(expected)

            odom = received.result(timeout=5.0)
            assert isinstance(odom, PoseStamped)
            assert odom == expected
            assert odom.ts == expected.ts
            assert odom.frame_id == expected.frame_id
            wait_until(lambda: subscriber.active_subscribers() == 0, timeout=5.0)


@pytest.mark.self_hosted
def test_hot_getter(dimos) -> None:
    robot = dimos.deploy(MockRobotClient)

    robot.lidar.transport = SpyLCMTransport("/lidar", PointCloud2)
    robot.odometry.transport = SpyLCMTransport("/odom", PoseStamped)
    robot.mov.transport = pLCMTransport("/mov")

    subscriber = dimos.deploy(RXPYSubscriber)
    subscriber.odom.connect(robot.odometry)

    robot.start()

    # we are robust to multiple calls
    subscriber.start_hot_getter()
    time.sleep(0.2)
    odom = subscriber.get_hot()
    subscriber.stop_hot_getter()

    assert isinstance(odom, PoseStamped)
    time.sleep(0.3)

    # there are no subs
    assert subscriber.active_subscribers() == 0

    # we can restart though
    subscriber.start_hot_getter()
    time.sleep(0.3)

    next_odom = subscriber.get_hot()
    assert isinstance(next_odom, PoseStamped)
    assert next_odom != odom
    subscriber.stop_hot_getter()

    robot.stop()
    subscriber.stop_rpc_client()
    robot.stop_rpc_client()


def test_out_publish_reaches_subscribers_after_one_unsubscribes_mid_publish() -> None:
    out: Out[int] = Out(int, "numbers")
    received: list[int] = []

    def unsubscribe_on_first(_: int) -> None:
        unsubscribe()

    unsubscribe = out.subscribe(unsubscribe_on_first)
    out.subscribe(received.append)

    out.publish(1)
    out.publish(2)

    assert received == [1, 2]


@pytest.mark.parametrize("subscribe_first", [True, False])
def test_local_input_receives_until_unsubscribed_or_stopped(subscribe_first: bool) -> None:
    source: Out[int] = Out(int, "numbers")
    sink: In[int] = In(int, "numbers")
    received: list[int] = []
    with patch.object(stream_module, "logger") as stream_logger:
        if subscribe_first:
            unsubscribe = sink.subscribe(received.append)
            stream_logger.warning.assert_called_once()
            sink.connect(source)
        else:
            sink.connect(source)
            unsubscribe = sink.subscribe(received.append)
            stream_logger.warning.assert_not_called()
    source.publish(1)
    unsubscribe()
    sink.subscribe(received.append)
    source.publish(2)
    sink.stop()
    source.publish(3)
    assert received == [1, 2]


@pytest.mark.parametrize("configure_first", [True, False])
def test_connected_output_forwards_to_input_transport(configure_first: bool) -> None:
    source: Out[int] = Out(int, "numbers")
    sink: In[int] = In(int, "numbers")
    transport = Mock(spec=Transport)
    if configure_first:
        sink.transport = transport
    sink.connect(source)
    if not configure_first:
        sink.transport = transport
    source.publish(1)
    sink.stop()
    source.publish(2)
    transport.publish.assert_called_once_with(1)


@pytest.mark.parametrize("route", ["direct", "set_transport", "connect_stream"])
def test_a_callback_subscribed_before_the_transport_hears_what_it_delivers(
    route: str,
) -> None:
    sink: In[int] = In(int, "numbers")
    transport = Mock(spec=Transport)
    received: list[int] = []
    unsubscribe = sink.subscribe(received.append)

    owner = SimpleNamespace(numbers=sink)
    if route == "connect_stream":
        Module.connect_stream(owner, "numbers", Mock(spec=RemoteOut, transport=transport))
    elif route == "set_transport":
        Module.set_transport(owner, "numbers", transport)
    else:
        sink.transport = transport

    transport.subscribe.assert_called_once()
    deliver, stream = transport.subscribe.call_args.args
    deliver(1)
    assert received == [1] and stream is sink
    unsubscribe()
    transport.subscribe.return_value.assert_called_once_with()


@pytest.mark.parametrize("remote", [False, True])
def test_reentrant_bind_leaves_the_active_subscription_intact(remote: bool) -> None:
    sink: In[int] = In(int, "numbers")
    active, other = Mock(spec=Transport), Mock(spec=Transport)
    received: list[int] = []
    undo = Mock()

    def subscribe(deliver: Callable[[int], None], stream: In[int]) -> Callable[[], None]:
        with pytest.raises(RuntimeError, match="binding"):
            if remote:
                output = Mock(spec=RemoteOut, transport=other)
                Module.connect_stream(Mock(spec=Module, numbers=stream), "numbers", output)
            else:
                stream.transport = other
        deliver(1)
        return undo

    unsubscribe = sink.subscribe(received.append)
    active.subscribe.side_effect = subscribe
    sink.transport = active
    other.subscribe.assert_not_called()
    undo.assert_not_called()
    deliver = active.subscribe.call_args.args[0]
    deliver(2)
    unsubscribe()
    deliver(3)
    assert received == [1, 2]
    undo.assert_called_once_with()


def test_first_subscription_uses_the_last_connected_remote_output() -> None:
    sink: In[int] = In(int, "numbers")
    owner = SimpleNamespace(numbers=sink)
    first = Mock(spec=Transport)
    second = Mock(spec=Transport)
    Module.connect_stream(owner, "numbers", Mock(spec=RemoteOut, transport=first))
    Module.connect_stream(owner, "numbers", Mock(spec=RemoteOut, transport=second))
    received: list[int] = []
    sink.subscribe(received.append)
    first.subscribe.assert_not_called()
    second.subscribe.call_args.args[0](42)
    assert received == [42]


@pytest.mark.parametrize("subscribe_first", [True, False])
def test_remote_output_requires_a_transport_to_subscribe(subscribe_first: bool) -> None:
    sink: In[int] = In(int, "numbers")
    owner = SimpleNamespace(numbers=sink)
    output = Mock(spec=RemoteOut, transport=None)
    if subscribe_first:
        sink.subscribe(Mock())
        with pytest.raises(AttributeError, match="transport"):
            Module.connect_stream(owner, "numbers", output)
        assert sink.connection is None
    else:
        Module.connect_stream(owner, "numbers", output)
        with pytest.raises(AttributeError, match="transport"):
            sink.subscribe(Mock())


@pytest.mark.parametrize("stop_input", [False, True], ids=["unsubscribe", "stop"])
def test_ending_a_subscription_during_remote_binding_blocks_the_next_message(
    stop_input: bool,
) -> None:
    sink: In[int] = In(int, "numbers")
    received: list[int] = []
    undo = Mock()

    def receive(number: int) -> None:
        received.append(number)
        if stop_input:
            sink.stop()
        else:
            unsubscribe()

    def subscribe(deliver: Callable[[int], None], stream: In[int]) -> Callable[[], None]:
        assert stream is sink
        deliver(1)
        deliver(2)
        return undo

    unsubscribe = sink.subscribe(receive)
    transport = Mock(spec=Transport)
    transport.subscribe.side_effect = subscribe
    output = Mock(spec=RemoteOut, transport=transport)
    Module.connect_stream(Mock(spec=Module, numbers=sink), "numbers", output)

    assert received == [1]
    undo.assert_called_once_with()
    if stop_input:
        transport.stop.assert_called_once_with()
        assert sink.connection is None and sink.transport is None
    else:
        transport.stop.assert_not_called()
        assert sink.connection is output and sink.transport is transport


def test_failed_transport_assignment_keeps_local_callbacks_for_retry() -> None:
    source: Out[int] = Out(int, "numbers")
    sink: In[int] = In(int, "numbers")
    sink.connect(source)
    received: list[int] = []
    sink.subscribe(received.append)
    sink.subscribe(lambda number: received.append(-number))
    rejected, undo = Mock(spec=Transport), Mock()
    rejected.subscribe.side_effect = [undo, RuntimeError("second subscription")]

    with pytest.raises(RuntimeError, match="second subscription"):
        Module.connect_stream(
            SimpleNamespace(numbers=sink), "numbers", Mock(spec=RemoteOut, transport=rejected)
        )
    undo.assert_called_once_with()
    assert sink.connection is None
    assert sink.transport is None
    source.publish(1)
    assert received == [1, -1]

    accepted = Mock(spec=Transport)
    sink.transport = accepted
    for attempt in rejected.subscribe.call_args_list:
        attempt.args[0](2)
    source.publish(2)
    accepted.publish.assert_called_once_with(2)
    for call in accepted.subscribe.call_args_list:
        call.args[0](3)
    assert received == [1, -1, 3, -3]


@pytest.mark.parametrize("stop", [False, True], ids=["unsubscribe", "stop"])
def test_ended_local_subscription_is_released_before_transport_assignment(stop: bool) -> None:
    sink: In[int] = In(int, "numbers")
    callback = Mock()
    observer = weakref.ref(callback)
    unsubscribe = sink.subscribe(callback)
    if stop:
        sink.stop()
    else:
        unsubscribe()
    del callback
    gc.collect()
    assert observer() is None

    transport = Mock(spec=Transport)
    sink.transport = transport
    transport.subscribe.assert_not_called()


@pytest.mark.parametrize("fail_unsubscribe", [False, True])
def test_stop_from_migrated_callback_releases_all_registrations(
    fail_unsubscribe: bool, callback_records: list[dict[str, Any]]
) -> None:
    class Listener(list[int]):
        pass

    listeners: list[Callable[[int], None]] = []

    def register(deliver: Callable[[int], None], _stream: In[int]) -> Callable[[], None]:
        listeners.append(deliver)

        def unregister() -> None:
            listeners.remove(deliver)
            if fail_unsubscribe and listeners:
                raise RuntimeError("unsubscribe failed")

        return unregister

    stop_errors: list[str] = []

    def stop(_number: int) -> None:
        try:
            sink.stop()
        except RuntimeError as exc:
            stop_errors.append(str(exc))
            raise

    sink: In[int] = In(int, "numbers")
    receiver = weakref.ref(sink)
    next_listener = Listener()
    owner = weakref.ref(next_listener)
    sink.subscribe(stop)
    sink.subscribe(next_listener.append)
    transport = Mock(spec=Transport, subscribe=register)
    sink.transport = transport

    first, second = listeners
    del next_listener
    gc.collect()
    active_listener = owner()
    assert active_listener is not None
    first(1)
    second(1)  # The provider already took a snapshot before stop.
    expected_failures = int(fail_unsubscribe)
    assert stop_errors == ["unsubscribe failed"] * expected_failures
    assert (sink.callbacks.calls, sink.callbacks.failures) == (1, expected_failures)
    assert [record["event"] for record in callback_records] == [CALLBACK_RAISED] * expected_failures
    assert active_listener == []
    assert not listeners
    transport.stop.assert_called_once_with()
    del active_listener, sink
    gc.collect()
    assert owner() is None
    assert receiver() is None
    first(2)
    second(2)


def test_stopping_input_during_output_publish_skips_pending_forward() -> None:
    source: Out[int] = Out(int, "numbers")
    transport = Mock(spec=Transport)
    sink: In[int] = In(int, "numbers", transport=transport)
    source.subscribe(lambda _message: sink.stop())
    sink.connect(source)

    source.publish(1)

    transport.publish.assert_not_called()


def test_stopping_input_after_remote_binding_skips_next_local_listener() -> None:
    source: Out[int] = Out(int, "numbers")
    sink: In[int] = In(int, "numbers")
    sink.connect(source)
    remote = Mock(spec=RemoteOut, transport=Mock(spec=Transport))
    next_listener = Mock()

    def connect_remote_and_stop(_number: int) -> None:
        Module.connect_stream(Mock(spec=Module, numbers=sink), "numbers", remote)
        sink.stop()

    sink.subscribe(connect_remote_and_stop)
    sink.subscribe(next_listener)
    source.publish(1)

    remote.transport.stop.assert_called_once_with()
    next_listener.assert_not_called()


class LoopbackTransport(Transport[int]):
    """Hands what is broadcast to its subscribers, on the thread of the caller."""

    def __init__(self) -> None:
        self.callbacks: list[Callable[[int], Any]] = []

    def broadcast(self, selfstream: Any, value: int) -> None:
        for callback in self.callbacks:
            callback(value)

    def subscribe(self, callback: Callable[[int], Any], selfstream: Any = None) -> Any:
        self.callbacks.append(callback)
        return lambda: self.callbacks.remove(callback)

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass


@pytest.fixture
def callback_records(monkeypatch: pytest.MonkeyPatch) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    logger = SimpleNamespace(
        error=lambda event, **fields: records.append({"event": event, **fields})
    )
    monkeypatch.setattr(callback_guard, "logger", logger)
    return records


def _raise(msg: int) -> None:
    raise ValueError(f"No {msg}")


def _raise_too(msg: int) -> None:
    raise KeyError(msg)


def test_out_publish_survives_subscribers_that_raise(
    callback_records: list[dict[str, Any]],
) -> None:
    out: Out[int] = Out(int, "numbers")
    received: list[int] = []
    out.subscribe(_raise)
    out.subscribe(_raise_too)
    out.subscribe(received.append)

    out.publish(1)
    out.publish(2)

    assert received == [1, 2]
    assert (out.callbacks.calls, out.callbacks.failures) == (6, 4)
    # Each subscriber has its record, also the one that fails second every time.
    record = {
        "event": CALLBACK_RAISED,
        "module": None,
        "stream": "numbers",
        "failures": 1,
        "exc_info": True,
    }
    assert callback_records == [
        record | {"callback": "_raise"},
        record | {"callback": "_raise_too"},
    ]


@pytest.mark.parametrize("local", [False, True], ids=["transport", "local"])
def test_in_logs_a_subscriber_that_raises_and_calls_the_next_one(
    callback_records: list[dict[str, Any]], local: bool
) -> None:
    owner = SimpleNamespace(config=SimpleNamespace(instance_name="left/camera"))
    source: Out[int] | LoopbackTransport
    if local:
        source = Out(int, "numbers")
        numbers: In[int] = In(int, "numbers", owner)
        numbers.connect(source)
    else:
        source = LoopbackTransport()
        numbers = In(int, "numbers", owner, source)
    received: list[int] = []
    try:
        numbers.subscribe(_raise)
        numbers.subscribe(received.append)
        source.publish(1)
        source.publish(2)
    finally:
        numbers.stop()

    assert received == [1, 2]
    assert (numbers.callbacks.calls, numbers.callbacks.failures) == (4, 2)
    assert [
        (record["module"], record["stream"], record["failures"]) for record in callback_records
    ] == [("left/camera", "numbers", 1)]


def test_subscribers_of_one_observable_count_a_call_each(
    callback_records: list[dict[str, Any]], monkeypatch: pytest.MonkeyPatch
) -> None:
    scheduler = ThreadPoolScheduler(max_workers=2)
    monkeypatch.setattr("dimos.utils.threadpool.scheduler", scheduler)
    out: Out[int] = Out(int, "numbers")
    numbers = out.observable()
    subscriptions = [numbers.subscribe(_raise), numbers.subscribe(_raise_too)]
    try:
        out.publish(1)
        wait_until(lambda: len(callback_records) == 2, timeout=5)
    finally:
        for subscription in subscriptions:
            subscription.dispose()
        scheduler.executor.shutdown(wait=True)

    assert (out.callbacks.calls, out.callbacks.failures) == (2, 2)
    assert [
        (record["stream"], record["failures"], "callback" in record) for record in callback_records
    ] == [("numbers", 1, False)] * 2


def test_module_stream_crosses_processes_as_a_remote_handle() -> None:
    owner = SimpleNamespace(ref=Actor(None, None, worker_id=1, module_id=2))
    out = Out(PoseStamped, "odom", owner=owner)
    remote = decode(encode(out))
    assert type(remote) is RemoteOut
    assert remote.type is PoseStamped and remote.name == "odom"
    assert (remote.owner._worker_id, remote.owner._module_id) == (1, 2)
    assert remote.transport is None

    # encode() turns whatever a hook raises into a TypeError that names the path.
    with pytest.raises(TypeError, match=r"In at value: .*owner ref"):
        encode(In(PoseStamped, "odom"))


def test_a_cancelled_drive_skips_the_next_listener_on_a_connected_input(
    request: pytest.FixtureRequest,
) -> None:
    source: Out[int] = Out(int, "speed")
    sink: In[int] = In(int, "speed")
    sink.connect(source)
    request.addfinalizer(sink.stop)
    blocked, resume, stopped = threading.Event(), threading.Event(), threading.Event()
    received: list[int] = []

    def stall(speed: int) -> None:
        if speed:
            blocked.set()
            assert resume.wait(10)

    sink.subscribe(stall)
    sink.subscribe(received.append)
    with ThreadPoolExecutor(max_workers=2) as pool:
        drive = pool.submit(source.publish, 1, cancelled=stopped.is_set)
        try:
            assert blocked.wait(5)
            stopped.set()
            pool.submit(source.publish, 0, cancelled=lambda: False).result(timeout=5)
        finally:
            resume.set()
        drive.result(timeout=5)

    assert received == [0]
    assert (source.callbacks.calls, source.callbacks.failures) == (2, 0)
    assert (sink.callbacks.calls, sink.callbacks.failures) == (3, 0)


def test_a_cancelled_drive_waiting_for_the_transport_is_skipped() -> None:
    transport = LoopbackTransport()
    stream = Out(int, "speed", transport=transport)
    sent: list[int] = []
    waiting, stopped = threading.Event(), threading.Event()

    def cancelled() -> bool:
        # The first check is before taking the transport lock.
        result = stopped.is_set()
        waiting.set()
        return result

    unsubscribe = transport.subscribe(sent.append)
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            with stream._send_lock:
                drive = pool.submit(stream.publish, 1, cancelled=cancelled)
                assert waiting.wait(timeout=5.0)
                stopped.set()
                stream.publish(0, cancelled=lambda: False)
            drive.result(timeout=5.0)
    finally:
        unsubscribe()
    assert sent == [0]


def test_cancellation_during_transport_startup_skips_the_drive(mocker: MockerFixture) -> None:
    stopped = threading.Event()
    drive = Twist(linear=[1.0, 0.0, 0.0])
    lcm = LCMTransport[Twist]("speed", Twist)
    mocker.patch.object(lcm, "start", side_effect=stopped.set)
    send = mocker.patch.object(lcm.lcm, "publish_bytes")
    Out(Twist, "speed", transport=lcm).publish(drive, cancelled=stopped.is_set)
    assert stopped.is_set()
    send.assert_not_called()

    stopped.clear()
    pool = mocker.Mock()
    publisher = mocker.Mock()

    def declare(*args: object, **kwargs: object) -> MagicMock:
        stopped.set()
        return publisher

    pool.acquire.return_value.declare_publisher.side_effect = declare
    zenoh = ZenohTransport("speed", Twist, session_pool=pool)
    try:
        Out(Twist, "speed", transport=zenoh).publish(drive, cancelled=stopped.is_set)
        assert stopped.is_set()
        publisher.put.assert_not_called()
    finally:
        zenoh.stop()


@pytest.mark.parametrize(
    ("via_input", "teardown"),
    [
        pytest.param(False, False, id="direct"),
        pytest.param(True, False, id="via-input"),
        pytest.param(True, True, id="input-teardown"),
    ],
)
def test_a_blocked_lcm_encoder_cannot_delay_or_overtake_a_stop(
    mocker: MockerFixture, request: pytest.FixtureRequest, via_input: bool, teardown: bool
) -> None:
    transport = LCMTransport[Twist]("speed", Twist)
    stream: Out[Twist] = Out(Twist, "speed", transport=None if via_input else transport)
    if via_input:
        sink = In(Twist, "speed", transport=transport)
        sink.connect(stream)
        stop_owner = sink.stop
    else:
        stop_owner = stream.stop
    request.addfinalizer(stop_owner)
    encoding, resume, stopped = threading.Event(), threading.Event(), threading.Event()
    drive = Twist(linear=[1.0, 0.0, 0.0])
    stop = Twist()
    encode = Twist.lcm_encode

    def pause(command: Twist) -> bytes:
        if command is drive:
            encoding.set()
            assert resume.wait(10)
        return encode(command)

    mocker.patch.object(Twist, "lcm_encode", autospec=True, side_effect=pause)
    start = mocker.patch.object(transport.lcm, "start")
    send = mocker.patch.object(transport.lcm, "publish_bytes")
    if teardown:
        transport.start()
        start.reset_mock()
    with ThreadPoolExecutor(max_workers=2) as pool:
        pending = pool.submit(stream.publish, drive, cancelled=stopped.is_set)
        try:
            assert encoding.wait(5)
            if teardown:
                pool.submit(stop_owner).result(timeout=5)
            else:
                stopped.set()
                pool.submit(stream.publish, stop, cancelled=lambda: False).result(timeout=5)
                send.assert_called_once_with(transport.topic, encode(stop))
        finally:
            resume.set()
        pending.result(timeout=5)
    expected_calls = 0 if teardown else 1
    assert start.call_count == expected_calls
    assert send.call_count == expected_calls
    assert stream.callbacks.failures == 0
