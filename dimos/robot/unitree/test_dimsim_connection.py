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

from contextlib import ExitStack
import functools
import threading
import time
from typing import Any
import uuid

import numpy as np
import pytest

from dimos.core.global_config import GlobalConfig, TransportBackend, global_config
from dimos.core.transport import ZenohTransport
from dimos.core.transport_factory import make_transport
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.unitree import dimsim_connection
from dimos.robot.unitree.dimsim_connection import DimSimConnection
from dimos.robot.unitree.go2.connection import GO2Connection
from dimos.simulation.dimsim.config import DimSimConfig

HEADED = DimSimConfig(headless=False)


def _publisher(stack: ExitStack, key: str, *, matched: bool = True) -> Any:
    """A raw publisher on `key`, by default once a subscriber has linked: zenoh drops earlier puts."""
    transport: ZenohTransport[Any] = ZenohTransport(key)
    transport.start()
    stack.callback(transport.stop)
    publisher = transport.zenoh.session.declare_publisher(key)
    stack.callback(publisher.undeclare)
    if matched:
        _wait_matching(publisher, True)
    return publisher


def _wait_matching(publisher: Any, matching: bool) -> None:
    changed = threading.Event()
    listener = publisher.declare_matching_listener(
        lambda status: status.matching == matching and changed.set()
    )
    try:
        assert publisher.matching_status.matching == matching or changed.wait()
    finally:
        listener.undeclare()


@pytest.fixture
def simulator(mocker: Any) -> Any:
    return mocker.patch.object(dimsim_connection, "DimSimProcess").return_value


@pytest.mark.parametrize("backend", ["lcm", "zenoh"])
@pytest.mark.parametrize("sensors", [True, False])
def test_sim_reaches_the_module_outputs_and_commands_reach_the_sim(
    backend: TransportBackend, sensors: bool, simulator: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(global_config, "transport", backend)
    monkeypatch.setattr(global_config, "robot_ip", None)
    monkeypatch.setattr(global_config, "zenoh_connect", "")
    cfg = GlobalConfig(transport=backend, simulation="dimsim", robot_ip="")
    module = GO2Connection(
        g=cfg,
        dimsim=HEADED,
        camera=sensors,
        lidar=sensors,
        frame_id_prefix="test_robot",
        publish_tf=sensors,
    )
    connection = module.connection
    assert isinstance(connection, DimSimConnection)
    prefix = f"/dt_{uuid.uuid4().hex[:8]}"
    got: dict[str, Any] = {}
    commands: list[Twist] = []
    changed = threading.Condition()

    def collect(name: str, msg: Any) -> None:
        with changed:
            got[name] = msg
            changed.notify_all()

    def collect_command(msg: Twist) -> None:
        with changed:
            commands.append(msg)
            changed.notify_all()

    with ExitStack() as stack:
        # The public topics are named away from the simulator's own.
        for name, kind in [
            ("color_image", Image),
            ("lidar", PointCloud2),
            ("odom", PoseStamped),
            ("tf", TFMessage),
            ("camera_info", CameraInfo),
            ("cmd_vel", Twist),
            ("velocity_command", JointState),
        ]:
            public = make_transport(f"{prefix}/{name}", kind, g=cfg)
            public.start()
            stack.callback(public.stop)
            module.set_transport(name, public)
            if name not in ("cmd_vel", "velocity_command"):
                stack.callback(public.subscribe(functools.partial(collect, name)))
        messages: dict[str, Any] = {
            "/color_image": Image.from_numpy(
                np.full((8, 8, 3), 30, dtype=np.uint8), ts=42, frame_id="camera_optical"
            ),
            "/lidar": PointCloud2.from_numpy(
                np.array([[1, 2, 3]], dtype=np.float32), timestamp=42, frame_id="world"
            ),
            "/odom": PoseStamped(ts=42, frame_id="world", position=[1, 2, 0.5]),
        }
        wire: ZenohTransport[Twist] = ZenohTransport(f"{connection.zenoh_key}/cmd_vel", Twist)
        wire.start()
        stack.callback(wire.stop)
        stack.callback(wire.subscribe(collect_command))
        stack.callback(module.stop)
        module.start()
        # With sensors off the module reads only odom, so there is no camera or lidar subscriber to wait for.
        sources = {
            topic: _publisher(
                stack,
                f"{connection.zenoh_key}{topic}/{type(msg).msg_name}",
                matched=sensors or topic == "/odom",
            )
            for topic, msg in messages.items()
        }
        # Odom goes last: zenoh keeps one session's puts in order, so the rest has arrived by then.
        for topic, msg in messages.items():
            sources[topic].put(msg.lcm_encode())

        expected = {"odom", "color_image", "lidar", "tf", "camera_info"} if sensors else {"odom"}
        with changed:
            assert changed.wait_for(lambda: expected <= got.keys())
            assert tuple(got["odom"].position) == pytest.approx((1, 2, 0.5))
            assert got["odom"].frame_id == "world"
            if sensors:
                assert got["color_image"].frame_id == "test_robot/camera_optical"
                assert got["lidar"].frame_id == "world"
                np.testing.assert_array_equal(got["lidar"].points_f32(), [[1, 2, 3]])
                assert got["camera_info"].frame_id == "test_robot/camera_optical"
                assert {t.child_frame_id for t in got["tf"].transforms} == {
                    f"test_robot/{n}" for n in ("base_link", "camera_link", "camera_optical")
                }
            else:
                assert got.keys() == {"odom"}

        module.cmd_vel.transport.publish(Twist(linear=[0.3, 0, 0]))
        with changed:
            assert changed.wait_for(lambda: bool(commands))
            assert commands[0].linear.x == pytest.approx(0.3)
        module.stop_movement()
        with changed:
            assert changed.wait_for(lambda: tuple(commands[-1].linear) == (0, 0, 0))
        module.stop()
        assert not connection.move(Twist())
        # Stopped, the module no longer listens to the sim.
        _wait_matching(sources["/odom"], False)


def test_timed_move_refreshes_until_expiry_or_replacement(simulator: Any, mocker: Any) -> None:
    conn = DimSimConnection(HEADED)
    conn.start()
    try:
        sent: list[float] = []
        mocker.patch.object(
            conn._cmd_transport, "publish", side_effect=lambda cmd: sent.append(cmd.linear.x)
        )
        timers = mocker.patch.object(threading, "Timer")
        timer = timers.return_value
        timer.finished.wait.side_effect = [False, True]

        assert conn.move(Twist(linear=[0.3, 0, 0]), duration=1.5)
        assert sent == [0.3, 0.3]
        assert timers.call_args.args[0] == 1.5
        assert 0 < timer.finished.wait.call_args.args[0] < 0.5
        timers.call_args.args[1]()
        assert sent == [0.3, 0.3, 0.0]

        timer.finished.wait.side_effect = lambda _: conn.move(Twist(linear=[-0.2, 0, 0]))
        assert conn.move(Twist(linear=[0.1, 0, 0]), duration=0.05)
        timers.call_args.args[1]()  # The old deadline was dispatched just before cancellation.
        assert sent[-2:] == [0.1, -0.2]
    finally:
        conn.stop()


def test_each_connection_has_its_own_keys(simulator: Any) -> None:
    first, second = DimSimConnection(HEADED), DimSimConnection(HEADED)
    got: list[str] = []
    arrived = threading.Condition()

    def receive(name: str) -> None:
        with arrived:
            got.append(name)
            arrived.notify_all()

    with ExitStack() as stack:
        stack.callback(first.stop)
        stack.callback(second.stop)
        stack.callback(first.odom_stream().subscribe(lambda _: receive("first")).dispose)
        stack.callback(second.odom_stream().subscribe(lambda _: receive("second")).dispose)
        first.start()
        second.start()
        odom = PoseStamped(frame_id="world").lcm_encode()
        key = f"/odom/{PoseStamped.msg_name}"
        to_first = _publisher(stack, first.zenoh_key + key)
        to_second = _publisher(stack, second.zenoh_key + key)
        # One session delivers in order, so a leak of the first put lands before the second put does.
        for publisher, name in ((to_first, "first"), (to_second, "second")):
            publisher.put(odom)
            with arrived:
                assert arrived.wait_for(lambda name=name: name in got)
        assert got == ["first", "second"]


def test_headless_start_waits_for_the_first_odom(simulator: Any, mocker: Any) -> None:
    conn = DimSimConnection(DimSimConfig(headless=True, first_odom_timeout=0))

    with pytest.raises(TimeoutError, match="no /odom arrived"):
        conn.start()

    simulator.stop.assert_called_once()
    assert not conn.move(Twist())

    simulator.start.side_effect = lambda cancel: conn._odom.on_next(PoseStamped(frame_id="world"))
    conn.start()
    try:
        assert conn.move(Twist())
    finally:
        conn.stop()


def test_stop_cuts_the_first_odom_wait_short(simulator: Any) -> None:
    conn = DimSimConnection(DimSimConfig(headless=True))
    launched = threading.Event()
    simulator.start.side_effect = lambda cancel: launched.set()
    starting = threading.Thread(target=conn.start)
    starting.start()
    try:
        assert launched.wait(5)
        began = time.monotonic()
        conn.stop()
        starting.join(5)

        assert not starting.is_alive()
        assert time.monotonic() - began < 2
        assert not conn.move(Twist())
    finally:
        conn.stop()
        starting.join(5)


def test_stop_does_not_wait_for_a_start_still_installing(simulator: Any) -> None:
    entered, release = threading.Event(), threading.Event()

    def installing(cancel: threading.Event) -> None:
        # Stands in for ensure_deno / ensure_playwright_chromium, which ignore stop().
        entered.set()
        assert release.wait(5)

    simulator.start.side_effect = installing
    conn = DimSimConnection(HEADED)
    starting = threading.Thread(target=conn.start)
    starting.start()
    try:
        assert entered.wait(5)
        began = time.monotonic()
        conn.stop()
        assert time.monotonic() - began < 1
        assert not conn.move(Twist())

        release.set()
        starting.join(5)
        assert not starting.is_alive()
        # The start saw the stop: it closed what it opened and left moves off.
        assert not conn.move(Twist())
        assert conn._resources is None
    finally:
        release.set()
        starting.join(5)
        conn.stop()


def test_a_start_right_after_a_stop_keeps_its_simulator(simulator: Any) -> None:
    running = threading.Event()
    simulator.start.side_effect = lambda cancel: running.set()
    stopping, release = threading.Event(), threading.Event()

    def slow_stop() -> None:
        # The simulator takes a while to terminate: until the test releases it.
        stopping.set()
        assert release.wait(5)
        running.clear()

    simulator.stop.side_effect = slow_stop
    conn = DimSimConnection(HEADED)
    conn.start()
    stop = threading.Thread(target=conn.stop)
    restart = threading.Thread(target=conn.start)
    try:
        stop.start()
        assert stopping.wait(5)
        restart.start()
        # The restart waits for the stop instead of launching under it.
        restart.join(0.2)
        assert restart.is_alive()
        assert simulator.start.call_count == 1

        release.set()
        stop.join(5)
        restart.join(5)
        assert not stop.is_alive() and not restart.is_alive()
        # The old stop finished before the new start, so it did not end the new run.
        assert simulator.start.call_count == 2
        assert running.is_set()
        assert conn.move(Twist())
    finally:
        release.set()
        stop.join(5)
        restart.join(5)
        simulator.stop.side_effect = None
        conn.stop()


def test_a_failed_start_can_be_retried(simulator: Any, mocker: Any) -> None:
    mocker.patch.object(dimsim_connection, "ZenohTransport")
    conn = DimSimConnection(HEADED)
    simulator.start.side_effect = RuntimeError("failed")
    with pytest.raises(RuntimeError, match="failed"):
        conn.start()
    assert not conn.move(Twist())
    simulator.start.side_effect = None
    for method, moves in ((conn.start, True), (conn.stop, False)):
        threads = [threading.Thread(target=method) for _ in range(4)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
            assert not thread.is_alive()
        assert conn.move(Twist()) == moves
    assert simulator.start.call_count == 2
