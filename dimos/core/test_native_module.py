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

"""Tests for NativeModule: blueprint wiring, topic collection, CLI arg generation.

Every test launches the real native_echo.py subprocess via ModuleCoordinator.build(blueprint).
The echo script writes received CLI args to a temp file for assertions.
"""

import contextlib
import importlib
from io import BytesIO
import json
from pathlib import Path
import pickle
import tarfile
import time
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock, patch

from pydantic import ValidationError
import pytest

from dimos.core import native_module as native_module_mod
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig, TransportBackend
from dimos.core.module import Module
from dimos.core.native_module import LogFormat, NativeModule, NativeModuleConfig, native_rpc
from dimos.core.stream import IO, In, Out
from dimos.core.tf_module import TfModuleConfig, native_tf_module
from dimos.core.transport import LCMTransport, ZenohTransport
from dimos.core.transport_factory import make_transport, rpc_backend, transport_topic
from dimos.experimental.memory.rust_recorder import RustRecorderConfig
from dimos.hardware.sensors.camera.v4l2 import module as v4l2
from dimos.mapping.dim_slam import dim_slam
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.perception.depth2depth_cloud import module as depth2depth_cloud
from dimos.protocol.pubsub.impl.zenohpubsub import QOS_NEVER_DROP, Topic as ZenohTopic
from dimos.protocol.service import zenohservice
from dimos.protocol.service.zenohservice import ZenohConfig

_ECHO = str(Path(__file__).parent / "demos" / "native_echo.py")


@pytest.fixture
def args_file(tmp_path: Path) -> str:
    """Temp file path where native_echo.py writes the CLI args it received."""
    return str(tmp_path / "native_echo_args.json")


def parse_cli_args(raw: list[str]) -> dict[str, str]:
    """Parse --key value pairs out of a native module arg list."""
    result = {}
    i = 0
    while i < len(raw):
        if raw[i].startswith("--") and i + 1 < len(raw):
            result[raw[i][2:]] = raw[i + 1]
            i += 2
        else:
            i += 1
    return result


def read_json_file(path: str) -> dict[str, str]:
    """Read and parse --key value pairs from the echo output file."""
    return parse_cli_args(json.loads(Path(path).read_text()))


class StubNativeConfig(NativeModuleConfig):
    executable: str = _ECHO
    output_file: str | None = None
    die_after: float | None = None
    some_param: float = 1.5


class StubFrameIdConfig(NativeModuleConfig):
    executable: str = _ECHO
    stdin_config: bool = True
    base_fields: frozenset[str] = frozenset({"frame_id"})
    some_param: float = 1.5


class StubNativeModule(NativeModule):
    config: StubNativeConfig
    pointcloud: Out[PointCloud2]
    imu: Out[Imu]
    cmd_vel: In[Twist]


class StubBuildModule(NativeModule):
    pass


class StubRpcModule(NativeModule):
    @native_rpc
    def set_gain(self, gain: float) -> bool: ...


class StubIoModule(NativeModule):
    config: StubNativeConfig
    cmd_vel: In[Twist]
    tf: IO[TFMessage]


class StubConsumer(Module):
    pointcloud: In[PointCloud2]
    imu: In[Imu]

    @rpc
    def start(self) -> None:
        super().start()


class StubProducer(Module):
    cmd_vel: Out[Twist]

    @rpc
    def start(self) -> None:
        super().start()


_WATCHDOG_POLL_INTERVAL = 0.1
_WATCHDOG_MAX_POLLS = 30
_THREAD_DRAIN_DELAY = 0.5


def test_process_crash_triggers_stop() -> None:
    """When the native process dies unexpectedly, the watchdog calls stop()."""
    module = StubNativeModule(die_after=0.2)
    transport = LCMTransport("/pc", PointCloud2)
    module.pointcloud.transport = transport
    try:
        module.start()

        assert module._process is not None
        pid = module._process.pid

        # Wait for the process to die and the watchdog to call stop()
        for _ in range(_WATCHDOG_MAX_POLLS):
            time.sleep(_WATCHDOG_POLL_INTERVAL)
            if module._process is None:
                break

        assert module._process is None, f"Watchdog did not clean up after process {pid} died"

        # Wait for background threads (run_forever, _lcm_loop, _watch_process) to finish
        # after the watchdog-triggered stop(). Without this, monitor_threads catches them.
        time.sleep(_THREAD_DRAIN_DELAY)
    finally:
        module.stop()
        try:
            transport.stop()
        except Exception:
            pass


def test_manual(dimos_cluster: ModuleCoordinator, args_file: str) -> None:
    native_module = dimos_cluster.deploy(
        StubNativeModule,
        some_param=2.5,
        output_file=args_file,
    )

    native_module.set_transport("pointcloud", LCMTransport("/my/custom/lidar", PointCloud2))
    native_module.set_transport("cmd_vel", LCMTransport("/cmd_vel", Twist))
    native_module.start()
    time.sleep(1)
    native_module.stop()

    assert read_json_file(args_file) == {
        "cmd_vel": "/cmd_vel#geometry_msgs.Twist",
        "pointcloud": "/my/custom/lidar#sensor_msgs.PointCloud2",
        "output_file": args_file,
        "some_param": "2.5",
    }


def test_io_port_topic_reaches_the_native_process() -> None:
    """An IO port is both a subscriber and a publisher, so it needs its topic."""
    module = StubIoModule(executable=_ECHO)
    transports = [LCMTransport("/cmd_vel", Twist), LCMTransport("/tf", TFMessage)]
    try:
        module.set_transport("cmd_vel", transports[0])
        module.set_transport("tf", transports[1])

        assert module._collect_topics() == {
            "cmd_vel": "/cmd_vel#geometry_msgs.Twist",
            "tf": "/tf#tf2_msgs.TFMessage",
        }
    finally:
        module.stop()
        for transport in transports:
            with contextlib.suppress(Exception):
                transport.stop()


def test_tf_topic_comes_from_the_declared_port_only() -> None:
    """No tf port declared means no tf topic, rather than a silently injected one."""
    module = StubNativeModule(executable=_ECHO)
    transport = LCMTransport("/cmd_vel", Twist)
    try:
        module.set_transport("cmd_vel", transport)

        assert module._collect_topics() == {"cmd_vel": "/cmd_vel#geometry_msgs.Twist"}
    finally:
        module.stop()
        with contextlib.suppress(Exception):
            transport.stop()


def test_io_port_publisher_qos_reaches_the_native_process() -> None:
    module = StubIoModule(executable=_ECHO)
    transport = ZenohTransport(ZenohTopic("/tf", TFMessage, qos=QOS_NEVER_DROP))
    try:
        module.set_transport("tf", transport)

        assert module._collect_output_qos() == {
            transport.channel: {"reliability": "reliable", "congestion_control": "block"},
        }
    finally:
        module.stop()
        with contextlib.suppress(Exception):
            transport.stop()


def test_autoconnect(args_file: str) -> None:
    """autoconnect passes correct topic args to the native subprocess."""
    blueprint = (
        autoconnect(
            StubNativeModule.blueprint(
                some_param=2.5,
                output_file=args_file,
            ),
            StubConsumer.blueprint(),
            StubProducer.blueprint(),
        )
        .solidify()
        .transports(
            {
                ("pointcloud", PointCloud2): make_transport("/my/custom/lidar", PointCloud2),
            },
        )
    )

    coordinator = ModuleCoordinator.build(blueprint.global_config(viewer="none"))
    try:
        # Validate blueprint wiring: all modules deployed
        native = coordinator.get_instance(StubNativeModule)
        consumer = coordinator.get_instance(StubConsumer)
        producer = coordinator.get_instance(StubProducer)
        assert native is not None
        assert consumer is not None
        assert producer is not None

        # Out→In topics match between connected modules
        assert native.pointcloud.transport.topic == consumer.pointcloud.transport.topic
        assert native.imu.transport.topic == consumer.imu.transport.topic
        assert producer.cmd_vel.transport.topic == native.cmd_vel.transport.topic

        # Custom transport was applied
        assert native.pointcloud.transport.topic.topic == transport_topic("/my/custom/lidar")

        # Wait for the native subprocess to write the output file
        for _ in range(50):
            if Path(args_file).exists():
                break
            time.sleep(_WATCHDOG_POLL_INTERVAL)
    finally:
        coordinator.stop()

    # A native module is handed each stream's wire channel, which the two
    # backends spell differently -- ask the factory rather than pinning one.
    assert read_json_file(args_file) == {
        "cmd_vel": make_transport("/cmd_vel", Twist).channel,
        "pointcloud": make_transport("/my/custom/lidar", PointCloud2).channel,
        "imu": make_transport("/imu", Imu).channel,
        "output_file": args_file,
        "some_param": "2.5",
    }


def run_build(tmp_path: Path, mocker, *, build_native: bool) -> Path:
    """Builds a module whose executable already exists. Returns the build sentinel path."""
    sentinel = tmp_path / "build_ran"
    exe = tmp_path / "already_built"
    exe.touch()
    mocker.patch("dimos.core.native_module._native_source_root", return_value=tmp_path)
    module = StubBuildModule(
        source_dir=".",
        executable=exe.name,
        build_command=f"touch {sentinel}",
        g=GlobalConfig(build_native=build_native),
    )
    try:
        module.build()
    finally:
        module.stop()
    return sentinel


def test_existing_executable_skips_build(tmp_path: Path, mocker) -> None:
    assert not run_build(tmp_path, mocker, build_native=False).exists()


def test_build_native_forces_build(tmp_path: Path, mocker) -> None:
    assert run_build(tmp_path, mocker, build_native=True).exists()


def make_prebuilt(native_dir: Path, name: str) -> Path:
    exe = native_dir / name / "bin" / name
    exe.parent.mkdir(parents=True)
    exe.touch()
    return exe


def test_prebuilt_binary_needs_no_checkout_and_no_build(tmp_path: Path, mocker, monkeypatch):
    monkeypatch.setenv("DIMOS_NATIVE_DIR", str(tmp_path))
    exe = make_prebuilt(tmp_path, "native")
    sentinel = tmp_path / "build_ran"
    mocker.patch(
        "dimos.core.native_module._native_source_root", side_effect=AssertionError("checkout")
    )
    module = StubBuildModule(
        source_dir="rust",
        executable="result/bin/native",
        build_command=f"touch {sentinel}",
        g=GlobalConfig(build_native=True),
    )
    try:
        module.build()
        assert module._executable == str(exe)
        assert module._cwd == str(exe.parent)
    finally:
        module.stop()
    assert not sentinel.exists()


def test_missing_prebuilt_binary_names_the_module(tmp_path: Path, monkeypatch):
    monkeypatch.setenv("DIMOS_NATIVE_DIR", str(tmp_path))
    sentinel = tmp_path / "build_ran"
    module = StubBuildModule(
        source_dir="rust", executable="result/bin/native", build_command=f"touch {sentinel}"
    )
    try:
        with pytest.raises(FileNotFoundError, match="'native' has no prebuilt binary"):
            module.build()
    finally:
        module.stop()
    assert not sentinel.exists()


def test_external_binary_ignores_the_prebuilt_directory(tmp_path: Path, monkeypatch):
    monkeypatch.setenv("DIMOS_NATIVE_DIR", str(tmp_path))
    config = NativeModuleConfig(executable="/provided/bin/native")
    assert config.resolve_paths() == ("/provided/bin", "/provided/bin/native")


@pytest.mark.parametrize(
    ("release", "depth", "camera"),
    # r38 (JetPack 7.0 and 7.1) matches neither hardware build, so it runs the defaults.
    [(36, "#tensorrt", "#l4t-r36"), (38, "", ""), (39, "", "#l4t-r39")],
)
def test_install_runs_the_shipped_variant_of_a_module(
    tmp_path: Path, monkeypatch, release, depth, camera
):
    # Each of these asks for another build on some machines. Here the machine is a Jetson.
    monkeypatch.delenv("DIMOS_NATIVE_DIR", raising=False)
    monkeypatch.setattr(dim_slam, "sdk_variant", lambda: "thor")
    monkeypatch.setattr(depth2depth_cloud, "l4t_release", lambda: release)
    monkeypatch.setattr(v4l2, "l4t_release", lambda: release)
    configs = {
        "dim_slam": lambda: dim_slam.DimSlamConfig(camera_mode="stereo"),
        "depth2depth_cloud": depth2depth_cloud.Depth2DepthCloudConfig,
        "v4l2_camera": v4l2.V4L2CameraConfig,
    }
    assert [make().build_command for make in configs.values()] == [
        "nix build -L path:.#thor",
        f"nix build -L path:.{depth}",
        f"nix build -L path:.{camera}",
    ]

    monkeypatch.setenv("DIMOS_NATIVE_DIR", str(tmp_path))
    for name, make in configs.items():
        exe = make_prebuilt(tmp_path, name)
        config = make()
        assert config.build_command == "nix build -L path:."
        assert config.resolve_paths() == (str(exe.parent), str(exe))


def _offline(monkeypatch, transport: TransportBackend) -> None:
    """Global config and RPC set so a module can be built and serialized without a network."""

    def unexpected_open(*args, **kwargs):
        raise AssertionError("Serializing native configuration must not open a Zenoh session")

    monkeypatch.setattr(zenohservice.zenoh, "open", unexpected_open)
    monkeypatch.setattr(native_module_mod.global_config, "transport", transport)
    monkeypatch.setattr(native_module_mod.global_config, "robot_ip", "192.0.2.10")
    monkeypatch.setattr(native_module_mod.global_config, "robot_ips", None)
    monkeypatch.setattr(native_module_mod.global_config, "zenoh_interface", "")
    monkeypatch.setattr(native_module_mod.global_config, "zenoh_scouting", False)
    monkeypatch.setattr(native_module_mod.global_config, "zenoh_mode", "peer")
    monkeypatch.setattr(native_module_mod.global_config, "zenoh_connect", "")
    # Construction starts RPC even without ports. Serialization needs neither
    # a live RPC server nor a session retained in the process-default pool.
    backend = rpc_backend()
    monkeypatch.setattr(backend, "start", Mock())
    monkeypatch.setattr(backend, "serve_module_rpc", Mock())
    monkeypatch.setattr(backend, "stop", Mock())


def _launch(
    monkeypatch,
    transport: TransportBackend,
    module_cls: type[NativeModule] = StubBuildModule,
    **config_kwargs: Any,
) -> dict[str, Any]:
    """The launch line the native subprocess would get, without spawning it."""
    _offline(monkeypatch, transport)
    module = module_cls(executable=_ECHO, stdin_config=True, **config_kwargs)
    try:
        return json.loads(module._stdin_blob({}))
    finally:
        module.stop()


def test_the_launch_line_carries_the_session(monkeypatch) -> None:
    session = _launch(monkeypatch, "zenoh")["session"]
    assert session["mode"] == "peer"
    assert session["connect"] == ["tcp/192.0.2.10:7447"]


def test_the_launch_line_says_where_each_rpc_is_served(monkeypatch) -> None:
    rpc = _launch(monkeypatch, "lcm", StubRpcModule, instance_name="gain")["rpc"]

    def address(name: str) -> dict[str, str]:
        return {"name": name, "request": f"/rpc/{name}/req", "response": f"/rpc/{name}/res"}

    assert rpc == {
        "calls": {"set_gain": address("gain/set_gain")},
        "start": address("gain/start"),
        "stop": address("gain/stop"),
        "register": {"channel": None, "kind": "module", "name": "gain"},
    }


def test_zenoh_rpcs_are_served_at_a_key(monkeypatch) -> None:
    rpc = _launch(monkeypatch, "zenoh", StubRpcModule, instance_name="gain")["rpc"]
    assert rpc["calls"]["set_gain"] == {
        "name": "gain/set_gain",
        "key": "dimos/rpc/gain/set_gain",
        "error_encoding": "dimos/rpc-exception",
    }


class StubLifecycleModule(NativeModule):
    native_lifecycle = True


def test_a_native_lifecycle_reaches_the_launch_line(monkeypatch) -> None:
    rpc = _launch(monkeypatch, "lcm", StubLifecycleModule, instance_name="gain")["rpc"]
    assert rpc["start"]["name"] == "gain/start"
    assert rpc["stop"]["name"] == "gain/stop"


def _recording_rpc() -> Any:
    """The real rpc backend, also recording every name a module serves on it."""

    class Recording(rpc_backend()):  # type: ignore[misc]
        served: list[str]

        def serve_rpc(self, f: Any, name: str) -> Any:
            self.served = [*getattr(self, "served", []), name]
            return super().serve_rpc(f, name)

    return Recording


def test_python_leaves_start_and_stop_to_a_process_that_serves_rpcs() -> None:
    module = StubRpcModule(executable=_ECHO, instance_name="gain", rpc_transport=_recording_rpc())
    plain = StubBuildModule(executable=_ECHO, instance_name="plain", rpc_transport=_recording_rpc())
    try:
        assert not {"gain/start", "gain/stop", "gain/set_gain"} & set(module.rpc.served)
        assert {"plain/start", "plain/stop"} <= set(plain.rpc.served)
    finally:
        module.stop()
        plain.stop()


def test_native_rpcs_need_the_stdin_line() -> None:
    module = StubRpcModule(executable=_ECHO)
    try:
        with pytest.raises(ValueError, match="stdin_config"):
            module.start()
    finally:
        module.stop()


class StubLifecycleEchoModule(NativeModule):
    config: StubNativeConfig
    native_lifecycle = True


def test_start_raises_when_the_process_exits_before_registering() -> None:
    module = StubLifecycleEchoModule(stdin_config=True, die_after=0)
    try:
        with pytest.raises(RuntimeError, match="exited before it registered"):
            module.start()
    finally:
        module.stop()


def test_start_raises_when_the_process_never_registers() -> None:
    # The stub never registers, so even a zero wait times out; nothing depends on machine speed.
    module = StubLifecycleEchoModule(stdin_config=True, rpc_timeouts={"start": 0})
    try:
        with pytest.raises(TimeoutError, match="did not register"):
            module.start()
    finally:
        module.stop()


class StubTfConfig(NativeModuleConfig, TfModuleConfig):
    executable: str = _ECHO
    some_param: float = 1.5


@native_tf_module
class StubTfModule(NativeModule):
    config: StubTfConfig


def test_a_decorated_module_is_still_found_by_its_name() -> None:
    """Workers get a module class by pickling it, which looks it up by module and name."""
    assert pickle.loads(pickle.dumps(StubTfModule)) is StubTfModule


def test_a_decorator_refuses_a_config_without_the_fields_it_needs() -> None:
    class PlainConfig(NativeModuleConfig):
        executable: str = _ECHO

    class Plain(NativeModule):
        config: PlainConfig

    with pytest.raises(TypeError, match="TfModuleConfig"):
        native_tf_module(Plain)


def test_a_plain_launch_has_no_traits_and_no_tf_section(monkeypatch) -> None:
    launch = _launch(monkeypatch, "lcm")
    assert launch["traits"] == []
    assert "tf" not in launch


def test_a_tf_launch_carries_frames_and_edges_beside_the_config(monkeypatch) -> None:
    launch = _launch(
        monkeypatch,
        "lcm",
        StubTfModule,
        instance_name="go2/odom",
        tf_frames_local={"body": "base_link"},
        tf_frames_global={"world": "world"},
        tf_edges=[("world", "body")],
    )
    assert launch["traits"] == ["tf"]
    assert launch["tf"] == {
        "frames": {"world": "world", "body": "go2/base_link"},
        "edges": [["world", "go2/base_link"]],
        "skip_tf_checks": False,
    }
    # The Rust config struct never sees them.
    assert launch["config"] == {"some_param": 1.5}


class _ExitedProcess:
    """A spawned process that keeps what was written to its stdin and has already exited."""

    pid = 0
    stdout = None
    stderr = None

    def __init__(self) -> None:
        self.written = b""
        self.stdin = self

    def write(self, data: bytes) -> None:
        self.written += data

    def close(self) -> None:
        pass

    def poll(self) -> int:
        return 0

    def wait(self, timeout: float | None = None) -> int:
        return 0


def test_a_tf_module_gets_the_launch_line_without_stdin_config(monkeypatch, mocker) -> None:
    _offline(monkeypatch, "lcm")
    mocker.patch.object(Module, "start")
    spawned = _ExitedProcess()
    mocker.patch("dimos.core.native_module.subprocess.Popen", return_value=spawned)
    module = StubTfModule(
        executable=_ECHO,
        stdin_config=False,
        tf_frames_local={"body": "base_link"},
        tf_edges=[("world", "body")],
        tf_frames_global={"world": "world"},
    )
    mocker.patch.object(module, "_prepare_native")
    module._executable = _ECHO
    try:
        module.start()
        launch = json.loads(spawned.written)
        assert launch["traits"] == ["tf"]
        assert launch["tf"]["edges"] == [["world", "base_link"]]
    finally:
        module.stop()


_CAMERA_USD = """#usda 1.0
(defaultPrim = "camera")
def Xform "camera" {
    def Xform "camera_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Xform "optical" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
            double3 xformOp:translate = (0.02, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
    }
    def PhysicsFixedJoint "optical_joint" {
        rel physics:body0 = </camera/camera_link>
        rel physics:body1 = </camera/camera_link/optical>
        point3f physics:localPos0 = (0.02, 0, 0)
    }
}
"""


def test_a_hardware_launch_carries_its_usd(monkeypatch, mocker) -> None:
    pytest.importorskip("pxr")
    from dimos.hardware.hardware_module import (
        HardwareModule,
        HardwareModuleConfig,
        native_hardware_module,
    )
    from dimos.robot.assets.model import UsdModel

    class CameraConfig(NativeModuleConfig, HardwareModuleConfig):
        executable: str = _ECHO
        usd: UsdModel = UsdModel.from_layer(_CAMERA_USD)
        some_param: float = 1.5

    @native_hardware_module
    class Camera(NativeModule):
        config: CameraConfig

    class BackwardsCamera(HardwareModule, NativeModule):
        config: CameraConfig

    # Any rate but the default proves the module's own rate reaches the launch line.
    rate = HardwareModuleConfig.model_fields["static_tf_rate_hz"].default * 2
    launch = _launch(monkeypatch, "lcm", Camera, instance_name="go2/camera", static_tf_rate_hz=rate)
    # Mixing HardwareModule in by hand, in either order, launches the same.
    backwards = _launch(
        monkeypatch, "lcm", BackwardsCamera, instance_name="go2/camera", static_tf_rate_hz=rate
    )
    assert backwards == launch
    assert launch["traits"] == ["tf", "hardware"]
    assert launch["config"] == {"some_param": 1.5}
    hardware = launch["hardware"]
    assert hardware["usd"] == _CAMERA_USD
    assert hardware["namespace"] == "go2"
    assert hardware["static_tf_rate_hz"] == rate
    assert hardware["tf_frames_local"] == [] and hardware["mounts"] == []
    # Each USD frame path is a role, under the namespace on tf.
    assert launch["tf"]["frames"]["camera/camera_link/optical"] == "go2/camera/camera_link/optical"

    # The process publishes tf_static and answers file requests, so the Python wrapper does neither.
    mocker.patch.object(Module, "start")
    camera = Camera(executable=_ECHO, instance_name="go2/camera")
    try:
        publish = mocker.patch.object(camera, "publish_static_tf")
        provide = mocker.patch.object(camera, "provide_hardware_files")
        HardwareModule.start(camera)
        publish.assert_not_called()
        provide.assert_not_called()
    finally:
        camera.stop()


def test_lcm_sends_no_session_settings(monkeypatch) -> None:
    assert _launch(monkeypatch, "lcm")["session"] == {}


def test_a_pinned_mode_reaches_the_launch_line(monkeypatch) -> None:
    """A blueprint can give one native a different role, keeping the rest derived."""
    session = _launch(monkeypatch, "zenoh", session=ZenohConfig(mode="client"))["session"]
    assert session["mode"] == "client"
    assert session["connect"] == ["tcp/192.0.2.10:7447"]


def test_a_native_can_be_opened_as_the_router(monkeypatch) -> None:
    pinned = ZenohConfig(mode="router", listen=["tcp/127.0.0.1:17450"], connect=[])
    session = _launch(monkeypatch, "zenoh", session=pinned)["session"]
    assert session["mode"] == "router"
    assert session["listen"] == ["tcp/127.0.0.1:17450"]
    assert session["connect"] == []


def test_a_pinned_session_is_not_a_module_config_field(monkeypatch) -> None:
    """Native config structs reject unknown keys, so it stays out of config."""
    assert _launch(monkeypatch, "zenoh", session=ZenohConfig())["config"] is None


def test_a_session_for_another_transport_is_rejected(monkeypatch) -> None:
    """A module pinned as a zenoh router must not start silently under LCM."""
    with pytest.raises(ValueError, match="but the transport is lcm"):
        _launch(monkeypatch, "lcm", session=ZenohConfig(mode="client"))


def test_a_session_without_the_stdin_line_is_rejected() -> None:
    """The session reaches the module on that line or not at all."""
    with pytest.raises(ValidationError, match="stdin_config off"):
        NativeModuleConfig(executable=_ECHO, session=ZenohConfig(), stdin_config=False)


def test_base_field_not_sent_without_opt_in() -> None:
    """Native config structs reject unknown keys, so a base field stays Python-side."""
    config = StubNativeConfig(frame_id="odom")
    assert "frame_id" not in config.to_config_dict()
    assert "frame_id" not in parse_cli_args(config.to_cli_args())


def test_base_field_sent_when_opted_in() -> None:
    config = StubFrameIdConfig(frame_id="odom")
    assert config.to_config_dict()["frame_id"] == "odom"
    assert parse_cli_args(config.to_cli_args())["frame_id"] == "odom"


def test_framework_fields_never_sent() -> None:
    """Opting one base field in must not carry the subprocess plumbing with it."""
    config = StubFrameIdConfig(frame_id="odom", extra_args=["--x"])
    plumbing = set(NativeModuleConfig.model_fields) - {"frame_id"}
    assert not plumbing & set(config.to_config_dict())
    assert not plumbing & set(parse_cli_args(config.to_cli_args()))


def _capture_logs(
    log_format: LogFormat,
    payload: bytes,
    default_level: str = "info",
) -> list[tuple[str, str, dict]]:
    calls: list[tuple[str, str, dict]] = []

    class FakeLogger:
        def __getattr__(self, name: str):
            def _record(message: str, **kwargs: object) -> None:
                calls.append((name, message, kwargs))

            return _record

    fixture = SimpleNamespace(
        config=SimpleNamespace(log_format=log_format),
        _module_label="test",
    )
    with patch.object(native_module_mod, "logger", FakeLogger()):
        NativeModule._read_log_stream(
            fixture,  # type: ignore[arg-type]
            BytesIO(payload),
            default_level,
            pid=123,
        )
    return calls


def test_text_mode_uses_stream_default_level() -> None:
    calls = _capture_logs(LogFormat.TEXT, b"hello\n", "info")
    assert calls == [("info", "hello", {"module": "test", "pid": 123})]


def test_empty_lines_skipped() -> None:
    calls = _capture_logs(LogFormat.TEXT, b"\n\nhello\n\n", "info")
    assert len(calls) == 1
    assert calls[0][1] == "hello"


def test_json_mode_honors_level_field() -> None:
    calls = _capture_logs(
        LogFormat.JSON,
        b'{"level": "error", "message": "boom"}\n',
        "info",
    )
    assert len(calls) == 1
    assert calls[0][0] == "error"
    assert calls[0][1] == "boom"


def test_json_mode_level_alias_is_case_insensitive() -> None:
    calls = _capture_logs(
        LogFormat.JSON,
        b'{"level": "WARN", "message": "watch out"}\n',
        "info",
    )
    assert calls[0][0] == "warning"


@pytest.fixture
def log_module():
    module = NativeModule(executable=_ECHO)
    yield module
    module.dispose()


@pytest.mark.parametrize(
    ("target", "message"),
    [
        ("dimos_module::tf", "No transform found between frames"),
        (
            "dimos_voxel_ray_tracing::module",
            "No transform within tolerance of the cloud stamp, dropped a cloud.",
        ),
    ],
)
def test_native_tf_warnings_are_info_only_during_startup(log_module, mocker, target, message):
    logger = mocker.patch.object(native_module_mod, "logger")
    times = iter([100.0, 100.0, 109.999, 110.0])
    mocker.patch.object(native_module_mod.time, "monotonic", side_effect=lambda: next(times, 110.0))
    record = {
        "level": "WARN",
        "target": target,
        "fields": {"message": message, "parent": "odom", "child": "base_link"},
    }
    with BytesIO((json.dumps(record).encode() + b"\n") * 3) as stream:
        log_module._read_log_stream(stream, "warning", pid=123)

    fields = {
        "module": "NativeModule(native_echo.py)",
        "pid": 123,
        "target": target,
        "parent": "odom",
        "child": "base_link",
    }
    assert logger.method_calls == [
        mocker.call.info(message, **fields),
        mocker.call.info(message, **fields),
        mocker.call.warning(message, **fields),
    ]


@pytest.mark.parametrize(
    ("target", "message", "level", "expected"),
    [
        ("dimos_module::tf", "Invalid transform rotation", "WARN", "warning"),
        ("another_module", "No transform found between frames", "WARN", "warning"),
        ("dimos_module::tf", "No transform found between frames", "ERROR", "error"),
    ],
)
def test_native_startup_preserves_other_diagnostics(
    log_module, mocker, target, message, level, expected
):
    logger = mocker.patch.object(native_module_mod, "logger")
    mocker.patch.object(native_module_mod.time, "monotonic", return_value=100.0)
    record = {"level": level, "target": target, "message": message}
    with BytesIO(json.dumps(record).encode() + b"\n") as stream:
        log_module._read_log_stream(stream, "warning", pid=123)

    assert logger.method_calls == [
        getattr(mocker.call, expected)(
            message, module="NativeModule(native_echo.py)", pid=123, target=target
        )
    ]


def test_json_mode_reads_tracing_subscriber_fields_message() -> None:
    calls = _capture_logs(
        LogFormat.JSON,
        b'{"level": "INFO", "fields": {"message": "started", "device": "/dev/foo"}}\n',
        "info",
    )
    assert len(calls) == 1
    method, message, kwargs = calls[0]
    assert method == "info"
    assert message == "started"
    assert kwargs["device"] == "/dev/foo"


def test_json_mode_unrecognized_level_falls_back_to_stream_default() -> None:
    calls = _capture_logs(
        LogFormat.JSON,
        b'{"level": "weird", "message": "hi"}\n',
        "warning",
    )
    assert calls[0][0] == "warning"


def test_json_mode_missing_level_falls_back_to_stream_default() -> None:
    calls = _capture_logs(
        LogFormat.JSON,
        b'{"message": "no level here"}\n',
        "warning",
    )
    assert calls[0][0] == "warning"
    assert calls[0][1] == "no level here"


def _spawn_env(extra_env: dict[str, str] | None = None) -> dict[str, str]:
    fixture = SimpleNamespace(config=SimpleNamespace(extra_env=extra_env or {}))
    return NativeModule._spawn_env(fixture)  # type: ignore[arg-type]


@pytest.mark.parametrize(("dimos_level", "rust_level"), [("DEBUG", "debug"), ("INFO", "info")])
def test_derived_rust_log_keeps_zenoh_quiet(monkeypatch, dimos_level: str, rust_level: str) -> None:
    monkeypatch.delenv("RUST_LOG", raising=False)
    monkeypatch.setenv("DIMOS_LOG_LEVEL", dimos_level)
    assert _spawn_env()["RUST_LOG"] == (
        f"{rust_level},zenoh=warn,zenoh_shm::watchdog::periodic_task=error"
        ",zenoh::net::routing::hat::peer=error"
    )


def test_rust_log_always_follows_dimos_log_level(monkeypatch) -> None:
    monkeypatch.setenv("RUST_LOG", "trace,zenoh=debug")
    monkeypatch.setenv("DIMOS_LOG_LEVEL", "WARNING")
    env = _spawn_env({"RUST_LOG": "trace"})
    assert env["RUST_LOG"] == (
        "warn,zenoh=warn,zenoh_shm::watchdog::periodic_task=error"
        ",zenoh::net::routing::hat::peer=error"
    )


def test_json_mode_malformed_falls_back_to_plain_text() -> None:
    calls = _capture_logs(
        LogFormat.JSON,
        b"not json at all\n",
        "info",
    )
    assert calls[0][0] == "info"
    assert calls[0][1] == "not json at all"


@pytest.mark.parametrize(
    "module_path,class_name,executable",
    [
        (
            "dimos.hardware.sensors.lidar.livox.module",
            "Mid360",
            "dimos/hardware/sensors/lidar/livox/rust/result/bin/mid360_native",
        ),
        (
            "dimos.hardware.sensors.lidar.pointlio.module",
            "PointLio",
            "dimos/hardware/sensors/lidar/pointlio/rust/result/bin/pointlio_native",
        ),
        (
            "dimos.hardware.sensors.lidar.virtual_mid360.module",
            "VirtualMid360",
            "dimos/hardware/sensors/lidar/virtual_mid360/result/bin/virtual_mid360",
        ),
        (
            "dimos.mapping.ray_tracing.module",
            "RayTracingVoxelMap",
            "dimos/mapping/ray_tracing/rust/result/bin/voxel_ray_tracing",
        ),
        (
            "dimos.navigation.global_planner.mls_planner.mls_planner_native",
            "MLSPlannerNative",
            "dimos/navigation/global_planner/mls_planner/rust/result/bin/mls_planner",
        ),
        (
            "dimos.hardware.sensors.camera.v4l2.module",
            "V4L2Camera",
            "dimos/hardware/sensors/camera/v4l2/rust/result/bin/v4l2_camera",
        ),
        (
            "dimos.simulation.habitat.connection",
            "HabitatConnection",
            "target/habitat/habitat-native",
        ),
    ],
)
def test_builtin_build_outputs_use_shared_checkout(
    module_path, class_name, executable, tmp_path, mocker
):
    mocker.patch("dimos.core.native_module._native_source_root", return_value=tmp_path)
    module_class = getattr(importlib.import_module(module_path), class_name)
    options = (
        {"setup_network": False, "pcap": "capture.pcap", "host_ip": "192.168.1.5"}
        if class_name == "VirtualMid360"
        else {}
    )
    module = module_class(**options)
    try:
        (tmp_path / module.config.source_dir).mkdir(parents=True)
        module.config.model_validate(module.config.model_dump())
        mocker.patch.object(module, "_maybe_build")
        module._prepare_native()
        assert Path(module._cwd).is_relative_to(tmp_path)
        assert Path(module._executable).resolve() == tmp_path / executable
        if class_name == "HabitatConnection":
            scene = Path(module._cwd) / module.config.scene_dataset_config
            assert scene.resolve().is_relative_to(tmp_path / "target/habitat/data")
    finally:
        module.stop()
    external = module_class(
        **options,
        source_dir=None,
        build_command=None,
        executable="/provided/bin/native",
    )
    try:
        assert external._cwd == "/provided/bin"
        assert external.config.executable == "/provided/bin/native"
    finally:
        external.stop()


@pytest.mark.parametrize(
    "kwargs",
    [
        {"build_command": "cargo build"},
        {"source_dir": "/installed/package/rust"},
        {"source_dir": "../outside"},
        {"source_dir": "rust", "executable": "/installed/target/native"},
        {"source_dir": "rust", "cwd": "/installed/package/rust"},
        {"source_dir": "rust", "executable": "../../outside/native"},
    ],
)
def test_source_build_rejects_nonportable_paths(kwargs):
    with pytest.raises(ValueError):
        NativeModuleConfig(**{"executable": "result/bin/native", **kwargs})


def test_external_binary_does_not_fetch_checkout(mocker):
    root = mocker.patch("dimos.core.native_module._native_source_root")
    config = NativeModuleConfig(executable="/provided/bin/native")
    assert config.resolve_paths() == ("/provided/bin", "/provided/bin/native")
    root.assert_not_called()


def test_source_config_is_lazy_and_subclass_location_independent(tmp_path, mocker):
    root = mocker.patch("dimos.core.native_module._native_source_root", return_value=tmp_path)

    class RobotRecorderConfig(RustRecorderConfig):
        pass

    config = RobotRecorderConfig()
    (tmp_path / config.source_dir).mkdir(parents=True)
    root.assert_not_called()
    cwd, executable = config.resolve_paths()
    assert cwd == str(tmp_path / "dimos/experimental/memory/rust")
    assert executable == str(
        tmp_path / "dimos/experimental/memory/rust/result/bin/dimos-memory-recorder"
    )
    assert "source_dir" not in config.to_config_dict()


def test_installed_sources_are_writable_reused_and_versioned(tmp_path, monkeypatch):
    package = tmp_path / "site-packages"
    (package / "dimos").mkdir(parents=True)
    cache = tmp_path / "cache"
    monkeypatch.setattr(native_module_mod, "DIMOS_PROJECT_ROOT", package)
    monkeypatch.setattr(native_module_mod, "CACHE_DIR", cache)
    config = NativeModuleConfig(source_dir="examples/demo", executable="bin/example")

    script = tmp_path / "build.sh"
    bundle = package / "dimos/native_sources.tar"
    for revision in ("first", "second"):
        script.write_text(revision)
        script.chmod(0o755)
        with tarfile.open(bundle, "w") as archive:
            archive.add(script, "examples/demo/build.sh")
        cwd, executable = config.resolve_paths()
        source = Path(cwd)
        assert source.is_relative_to(cache)
        assert (source / "build.sh").read_text() == revision
        assert (source / "build.sh").stat().st_mode & 0o100
        assert not Path(executable).exists()
        Path(executable).parent.mkdir()
        Path(executable).touch()
        assert config.resolve_paths() == (cwd, executable)
        assert Path(executable).is_file()
    assert not (package / "examples").exists()


def test_incomplete_installation_refuses_unavailable_native_sources(tmp_path, monkeypatch):
    (tmp_path / "dimos").mkdir()
    monkeypatch.setattr(native_module_mod, "DIMOS_PROJECT_ROOT", tmp_path)
    monkeypatch.setattr(native_module_mod, "CACHE_DIR", tmp_path / "cache")
    config = NativeModuleConfig(source_dir="missing/module", executable="result/bin/missing")
    with pytest.raises(FileNotFoundError, match="Native build sources are missing"):
        config.resolve_paths()

    with tarfile.open(tmp_path / "dimos/native_sources.tar", "w") as archive:
        archive.addfile(tarfile.TarInfo("present/Cargo.toml"))
    with pytest.raises(FileNotFoundError, match="missing/module"):
        config.resolve_paths()


def test_external_binary_paths_are_anchored_at_initialization(tmp_path, monkeypatch, mocker):
    monkeypatch.chdir(tmp_path)
    root = mocker.patch("dimos.core.native_module._native_source_root")
    module = StubBuildModule(executable="bin/native")
    try:
        monkeypatch.chdir(tmp_path.parent)
        assert module._cwd == str(tmp_path / "bin")
        assert module._executable == str(tmp_path / "bin/native")
        root.assert_not_called()
    finally:
        module.stop()


@pytest.mark.parametrize("factory", [NativeModuleConfig, StubBuildModule])
def test_legacy_cwd_has_migration_error(factory):
    with pytest.raises(ValueError, match="cwd was removed"):
        factory(executable="/provided/native", cwd="/tmp")


def test_source_preparation_is_lazy_and_reused(tmp_path, mocker):
    root = mocker.patch("dimos.core.native_module._native_source_root", return_value=tmp_path)
    (tmp_path / "rust").mkdir()
    module = StubBuildModule(source_dir="rust", executable="bin/native")
    try:
        root.assert_not_called()
        build = mocker.patch.object(module, "_maybe_build")
        module.build()
        module._prepare_native()
        build.assert_called_once_with()
        root.assert_called_once_with()
        assert module._cwd == str(tmp_path / "rust")
        assert module._executable == str(tmp_path / "rust/bin/native")
        module.build()
        assert build.call_count == 2
    finally:
        module.stop()


@pytest.mark.parametrize("build_first", [False, True])
def test_start_prepares_sources_once_before_spawn(tmp_path, mocker, build_first):
    mocker.patch("dimos.core.native_module._native_source_root", return_value=tmp_path)
    mocker.patch.object(Module, "start")
    spawn = mocker.patch(
        "dimos.core.native_module.subprocess.Popen", side_effect=RuntimeError("spawn boundary")
    )
    (tmp_path / "rust").mkdir()
    module = StubBuildModule(source_dir="rust", executable="bin/native")
    try:
        build = mocker.patch.object(module, "_maybe_build")
        if build_first:
            module.build()
        with pytest.raises(RuntimeError, match="spawn boundary"):
            module.start()
        build.assert_called_once_with()
        assert spawn.call_args.args[0][0] == str(tmp_path / "rust/bin/native")
        assert spawn.call_args.kwargs["cwd"] == str(tmp_path / "rust")
    finally:
        module.stop()
