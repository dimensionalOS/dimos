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

from io import BytesIO
import sys
from threading import Event
import time
from types import ModuleType
from typing import Any, ForwardRef, TypeAlias

import pytest
from reactivex.disposable import Disposable

from dimos.core import stream as ports
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleBase
from dimos.core.stream import IO, In, Out
from dimos.core.testing import MockRobotClient
from dimos.core.transport import LCMTransport, pLCMTransport
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.protocol.encode.cbor import decode, encode


class Navigation(Module):
    mov: Out[Vector3]
    lidar: In[PointCloud2]
    target_position: In[Vector3]
    odometry: In[PoseStamped]

    odom_msg_count = 0
    lidar_msg_count = 0

    @rpc
    def navigate_to(self, target: Vector3) -> bool: ...

    @rpc
    def start(self) -> None:
        def _odom(msg) -> None:
            self.odom_msg_count += 1
            print("RCV:", msg)
            self.mov.publish(msg.position)

        unsub = self.odometry.subscribe(_odom)
        self.register_disposable(Disposable(unsub))

        def _lidar(msg) -> None:
            self.lidar_msg_count += 1
            print("RCV:", msg)

        unsub = self.lidar.subscribe(_lidar)
        self.register_disposable(Disposable(unsub))


@pytest.fixture
def navigation():
    nav = Navigation()
    try:
        yield nav
    finally:
        nav.stop()


def test_mock_robot_publishes_after_restart(mocker):
    robot = MockRobotClient()
    mocker.patch.object(robot.mov, "subscribe")
    pose = Event()
    robot.odometry.subscribe(lambda _: pose.set())

    for _ in range(2):
        pose.clear()
        with robot:
            assert pose.wait(timeout=5.0)


@pytest.mark.parametrize("port", [In, Out, IO])
def test_stream_declaration_requires_a_message_type(port: type) -> None:
    with pytest.raises(TypeError, match=rf"Broken\.frames.*{port.__name__}\["):
        type("Broken", (Module,), {"__annotations__": {"frames": port}})


@pytest.mark.parametrize("reference", ['"Out"', "ports.Out"])
def test_bare_stream_with_an_unresolved_peer(reference: str) -> None:
    annotations = {"peer": "Later", "frames": reference}
    with pytest.raises(TypeError, match=r"Broken\.frames.*Out\["):
        type("Broken", (Module,), {"__module__": __name__, "__annotations__": annotations})


def test_streams_imported_only_for_type_checking(monkeypatch: pytest.MonkeyPatch) -> None:
    # Postponed annotations retain these names even when the imports never run.
    any_type = Any
    for name in ("In", "Out", "IO", "Any"):
        monkeypatch.delitem(globals(), name)

    class Relay(Module):
        source: "In[int]"
        result: "Out[Any]"
        channel: "IO[bytes]"

    assert Relay.source is Relay.result is Relay.channel is None
    streams = Relay.blueprint().blueprints[0].streams
    assert [(port.name, port.direction, port.type) for port in streams] == [
        ("source", "in", int),
        ("result", "out", any_type),
        ("channel", "inout", bytes),
    ]

    class Broken(Module):
        frames: "Out"
        other: "Unresolved"

    with pytest.raises(TypeError, match=r"Broken\.frames.*Out\["):
        Broken.blueprint()


def test_forward_reference_to_user_defined_io(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delitem(globals(), "IO")

    class Writer(Module):
        frames: Out[int]
        _io: "IO"

    class IO:
        pass

    monkeypatch.setitem(globals(), "IO", IO)
    (port,) = Writer.blueprint().blueprints[0].streams
    assert (port.name, port.direction, port.type) == ("frames", "out", int)


def test_type_only_io_preserves_existing_state(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delitem(globals(), "IO")
    monkeypatch.setattr(ModuleBase, "__init__", lambda self, config_args: None)

    class Reader(Module):
        handle: "IO[bytes]"
        channel: "IO[bytes]"
        bound: "ports.IO[bytes]"

        def __init__(self) -> None:
            self.handle = self.bound = BytesIO()
            super().__init__()

    reader = Reader()
    assert isinstance(reader.handle, BytesIO)
    assert isinstance(reader.channel, ports.IO)
    assert isinstance(reader.bound, ports.IO)


def test_stream_placeholder_does_not_shadow_import(monkeypatch: pytest.MonkeyPatch) -> None:
    image = ModuleType("image")
    monkeypatch.setitem(globals(), "image", image)
    monkeypatch.setattr(ModuleBase, "__init__", lambda self, config_args: None)

    class Writer(Module):
        image: "Out[image.Image]"

    assert Writer.image is None
    with pytest.raises(AttributeError, match="Image"):
        Writer.blueprint()
    with pytest.raises(AttributeError, match="Image"):
        Writer()
    monkeypatch.setitem(vars(image), "Image", bytes)
    (port,) = Writer.blueprint().blueprints[0].streams
    assert (port.name, port.direction, port.type) == ("image", "out", bytes)
    output = Writer().image
    assert isinstance(output, Out)
    assert output.type is bytes


def test_inherited_stream_with_missing_payload_names() -> None:
    class Writer(Module):
        Output = Out
        frames: "Output[dict[Key, Value]]"
        peer: "Unresolved"

    class Child(Writer):
        pass

    assert Writer.frames is Child.frames is None
    with pytest.raises(NameError, match="Key"):
        Child.blueprint()
    with pytest.raises(NameError, match="Key"):
        Child.io()


def test_unresolved_stream_message_type(monkeypatch: pytest.MonkeyPatch) -> None:
    class Writer(Module):
        frames: Out["Frame"]
        count: Out[int]

    class PostponedWriter(Writer):
        frames: 'Out["Frame"]'

    for writer in (Writer, PostponedWriter):
        with pytest.raises(NameError, match="Frame"):
            writer.blueprint()

    class Frame:
        pass

    monkeypatch.setitem(globals(), "Frame", Frame)
    for writer in (Writer, PostponedWriter):
        streams = writer.blueprint().blueprints[0].streams
        assert [(port.name, port.type) for port in streams] == [("frames", Frame), ("count", int)]


@pytest.mark.parametrize("alias", [Out, "Out", ForwardRef("Out")])
@pytest.mark.parametrize("peer", ["int", "DefinedLater"])
def test_class_local_bare_stream_shadows_global(
    monkeypatch: pytest.MonkeyPatch, peer: str, alias: type | str | ForwardRef
) -> None:
    monkeypatch.setitem(globals(), "Port", In[int])
    with pytest.raises(TypeError, match=r"Broken\.frames.*Out\["):

        class Broken(Module):
            Port = alias
            frames: "Port"
            other: peer


@pytest.mark.parametrize("peer", ["int", "DefinedLater", "local.Missing"])
def test_bare_stream_from_a_lazy_export(peer: str) -> None:
    exports = ModuleType("exports")
    exports.__getattr__ = {"Output": Out}.__getitem__
    with pytest.raises(TypeError, match=r"Broken\.frames.*Out\["):

        class Broken(Module):
            local = exports
            other: peer
            frames: "local.Output"


if sys.version_info >= (3, 12):

    @pytest.mark.parametrize("other", ["int", "Unresolved"])
    def test_inherited_stream_keeps_declaring_type_parameter(other: str) -> None:
        # Keep the class syntax parseable on Python 3.10 and 3.11.
        namespace = {"__name__": __name__, "Module": Module, "other": other}
        exec(
            "class Writer[Payload](Module):\n"
            "    metadata: other\n"
            "    frames: 'Out[Payload]'\n"
            "class Child(Writer[int]): pass",
            namespace,
        )
        writer = namespace["Writer"]
        (payload,) = writer.__type_params__
        for declaration in (writer, namespace["Child"]):
            (port,) = declaration.blueprint().blueprints[0].streams
            assert (port.name, port.direction, port.type) == ("frames", "out", payload)


if sys.version_info >= (3, 14):

    def test_stream_with_a_deferred_peer() -> None:
        class Writer(Module):
            peer: Later
            frames: Out[int]

        class Later:
            pass

        (port,) = Writer.blueprint().blueprints[0].streams
        assert (port.name, port.type) == ("frames", int)


class DelayedWriter(Module):
    Output = Out
    peer: "DelayedPeer"
    frames: "Output[int]"


class DelayedPeer:
    pass


def test_class_local_typed_streams_shadow_globals_in_subclasses(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setitem(globals(), "Port", In)
    monkeypatch.setitem(globals(), "OutputRef", In)

    class Writer(DelayedWriter):
        local = ports
        data: "local.In[DelayedPeer]"
        Port: TypeAlias = "Out[int]"
        values: "Port"
        OutputRef = ForwardRef("Out[int]")
        forwarded: "OutputRef"

    class Child(Writer):
        pass

    assert Writer.data is Child.data is Child.frames is None
    assert Writer.values is Child.values is Writer.forwarded is Child.forwarded is None


@pytest.mark.parametrize("peer", ["int", "DefinedLater"])
def test_inherited_stream_alias_uses_declaring_module(
    monkeypatch: pytest.MonkeyPatch, peer: str
) -> None:
    parent = ModuleType("port_declarations")
    monkeypatch.setitem(sys.modules, parent.__name__, parent)
    monkeypatch.setitem(vars(parent), "Port", Out)
    monkeypatch.setitem(globals(), "Port", In[int])

    class Declarations:
        __module__ = parent.__name__
        frames: "Port"
        data: "Port[str]"

    with pytest.raises(TypeError, match=r"Broken\.frames.*Out\["):

        class Broken(Declarations, Module):
            other: peer

    class Writer(Declarations, Module):
        frames: "Port"
        other: peer

    assert Writer.frames is Writer.data is None
    streams = Writer.blueprint().blueprints[0].streams
    assert [(port.name, port.direction, port.type) for port in streams] == [
        ("frames", "in", int),
        ("data", "out", str),
    ]


def test_classmethods(navigation) -> None:
    # Test class property access
    class_rpcs = Navigation.rpcs
    # Test instance property access
    instance_rpcs = navigation.rpcs

    # Assertions
    assert isinstance(class_rpcs, dict), "Class rpcs should be a dictionary"
    assert isinstance(instance_rpcs, dict), "Instance rpcs should be a dictionary"
    assert class_rpcs == instance_rpcs, "Class and instance rpcs should be identical"

    # Check that we have the expected RPC methods
    assert "navigate_to" in class_rpcs, "navigate_to should be in rpcs"
    assert "start" in class_rpcs, "start should be in rpcs"
    assert "get_stream_descriptors" in class_rpcs

    # Check that the values are callable
    assert callable(class_rpcs["navigate_to"]), "navigate_to should be callable"
    assert callable(class_rpcs["start"]), "start should be callable"

    # Check that they have the __rpc__ attribute
    assert hasattr(class_rpcs["navigate_to"], "__rpc__"), (
        "navigate_to should have __rpc__ attribute"
    )
    assert hasattr(class_rpcs["start"], "__rpc__"), "start should have __rpc__ attribute"


def test_rpc_signatures_keep_plain_and_message_types(navigation: Navigation) -> None:
    infos = {info.name: info for info in navigation.get_rpc_signatures()}

    navigate_to = infos["navigate_to"]
    assert [(param.name, param.annotation) for param in navigate_to.params] == [("target", Vector3)]
    assert navigate_to.return_annotation is bool
    assert infos["start"].return_annotation is None
    # Any becomes object.
    assert infos["peek_stream"].return_annotation is object
    # The second hint cannot be resolved, and the first still is.
    assert [param.annotation for param in infos["set_module_ref"].params] == [str, object]
    assert decode(encode(navigate_to)) == navigate_to


@pytest.mark.self_hosted
def test_basic_deployment(dimos) -> None:
    robot = dimos.deploy(MockRobotClient)

    print("\n")
    print("lidar stream", robot.lidar)
    print("odom stream", robot.odometry)

    nav = dimos.deploy(Navigation)

    # this one encodes proper LCM messages
    robot.lidar.transport = LCMTransport("/lidar", PointCloud2)

    # odometry & mov on the untyped (CBOR) LCM transport
    robot.odometry.transport = pLCMTransport("/odom")
    nav.mov.transport = pLCMTransport("/mov")

    nav.lidar.connect(robot.lidar)
    nav.odometry.connect(robot.odometry)
    robot.mov.connect(nav.mov)

    robot.start()
    nav.start()

    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        if robot.mov_msg_count >= 8 and nav.odom_msg_count >= 8 and nav.lidar_msg_count >= 8:
            break
        time.sleep(0.1)

    assert robot.mov_msg_count >= 8
    assert nav.odom_msg_count >= 8
    assert nav.lidar_msg_count >= 8
