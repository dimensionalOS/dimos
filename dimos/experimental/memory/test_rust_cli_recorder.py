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

from io import BytesIO
import json
from pathlib import Path
import signal
import subprocess
import threading
from types import SimpleNamespace
from typing import Any

import pytest
from pytest_mock import MockerFixture

from dimos.core import native_module
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.transport import LCMTransport, ZenohTransport
from dimos.core.transport_factory import rpc_backend
from dimos.experimental.memory import rust_cli_recorder
from dimos.experimental.memory.rust_cli_recorder import RustRecordingPlan, RustRecordingSession
from dimos.experimental.memory.rust_recorder import RustRecorder, RustStreamSpec
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.Image import Image
from dimos.protocol.pubsub.impl.zenohpubsub import Topic as ZenohTopic
from dimos.protocol.service.zenohservice import ZENOH_LOG_DIRECTIVES


def _lcm(channel: str, payload_type: type[Any] = PoseStamped) -> LCMTransport[Any]:
    return LCMTransport(channel, payload_type)


def _zenoh(channel: str, payload_type: type[Any] = PoseStamped) -> ZenohTransport[Any]:
    return ZenohTransport(ZenohTopic(channel, payload_type))


@pytest.fixture(autouse=True)
def recording_config(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(global_config, "record", "sqlite")
    monkeypatch.setattr(global_config, "record_engine", "rust")
    monkeypatch.setattr(global_config, "record_topics", "*")
    monkeypatch.setattr(global_config, "record_encoding_threads", None)
    monkeypatch.setattr(global_config, "replay", False)
    monkeypatch.setattr(global_config, "build_native", False)
    monkeypatch.setattr(rust_cli_recorder, "recording_dir", lambda: tmp_path)


def test_plan_uses_actual_lcm_channels_and_memory_codecs(tmp_path: Path) -> None:
    odom = _lcm("/wire/odom")
    camera = _lcm("/wire/camera", Image)
    plan = rust_cli_recorder.make_plan(
        {
            ("odom", PoseStamped): odom,
            ("color_image", Image): camera,
        }
    )

    assert plan.backend == "lcm"
    assert plan.topics == {"stream_0": odom.channel, "stream_1": camera.channel}
    assert [(stream.name, stream.codec) for stream in plan.streams] == [
        ("odom", "lcm"),
        ("color_image", "jpeg"),
    ]
    assert plan.path == tmp_path / "memory.db"


def test_plan_uses_mcap_artifact_for_zenoh(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(global_config, "record", "mcap")

    plan = rust_cli_recorder.make_plan({("odom", PoseStamped): _zenoh("dimos/odom/PoseStamped")})

    assert plan.backend == "zenoh"
    assert plan.path == tmp_path / "memory.mcap"


def test_plan_rejects_unsupported_transport_before_creating_artifact(
    tmp_path: Path,
) -> None:
    with pytest.raises(ValueError, match=r"unsupported selections: odom \(SimpleNamespace\)"):
        rust_cli_recorder.make_plan({("odom", PoseStamped): SimpleNamespace(channel="/wire/odom")})

    assert list(tmp_path.iterdir()) == []


def test_plan_skips_non_lcm_payload_and_requires_one_recordable_stream() -> None:
    with pytest.raises(ValueError, match="selected no Rust-recordable streams"):
        rust_cli_recorder.make_plan({("values", dict): _lcm("/values")})


def test_plan_rejects_mixed_transport_sessions() -> None:
    with pytest.raises(ValueError, match="mixed LCM and Zenoh"):
        rust_cli_recorder.make_plan(
            {
                ("odom", PoseStamped): _lcm("/odom"),
                ("camera", Image): _zenoh("dimos/camera/Image"),
            }
        )


def test_sqlite_artifact_registration_matches_the_native_plan(tmp_path: Path) -> None:
    plan = rust_cli_recorder.make_plan(
        {("odom", PoseStamped): _lcm("/odom"), ("camera", Image): _lcm("/camera")}
    )

    rust_cli_recorder._prepare_artifact(plan)

    with SqliteStore(path=str(tmp_path / "memory.db"), must_exist=True) as store:
        assert store.list_streams() == ["camera", "odom"]


class _CapturedInput:
    def __init__(self) -> None:
        self.data = bytearray()
        self.closed = False

    def write(self, data: bytes) -> int:
        self.data.extend(data)
        return len(data)

    def close(self) -> None:
        self.closed = True


_VALID_READY_STDERR = (
    b'{"level":"INFO","target":"dimos_memory_recorder",'
    b'"fields":{"message":"memory recorder ready","streams":1}}\n'
)


class _FakeProcess:
    def __init__(
        self,
        stdout: bytes = b"",
        *,
        stderr: bytes = _VALID_READY_STDERR,
        returncode: int | None = None,
        ignore_term: bool = False,
    ) -> None:
        self.stdin = _CapturedInput()
        self.stdout = BytesIO(stdout)
        self.stderr = BytesIO(stderr)
        self.pid = 1234
        self.returncode = returncode
        self.ignore_term = ignore_term
        self.signals: list[int] = []
        self.killed = False
        self._exited = threading.Event()
        if returncode is not None:
            self._exited.set()

    def poll(self) -> int | None:
        return self.returncode

    def wait(self, timeout: float | None = None) -> int:
        if timeout is None:
            self._exited.wait()
        elif not self._exited.wait(timeout):
            raise subprocess.TimeoutExpired("rust-recorder", timeout)
        assert self.returncode is not None
        return self.returncode

    def send_signal(self, signum: int) -> None:
        self.signals.append(signum)
        if not self.ignore_term:
            self.exit(0)

    def kill(self) -> None:
        self.killed = True
        self.exit(-signal.SIGKILL)

    def exit(self, returncode: int) -> None:
        self.returncode = returncode
        self._exited.set()


def _plan(tmp_path: Path) -> RustRecordingPlan:
    return RustRecordingPlan(
        backend="lcm",
        topics={"stream_0": "/odom"},
        streams=[
            RustStreamSpec(
                port="stream_0",
                name="odom",
                payload_type="dimos.msgs.geometry_msgs.PoseStamped.PoseStamped",
                codec="lcm",
            )
        ],
        payload_types={"odom": PoseStamped},
        path=tmp_path / "memory.db",
    )


def _start_fake_session(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    process: _FakeProcess,
) -> RustRecordingSession:
    monkeypatch.setattr(rust_cli_recorder, "prepare_rust_recorder", lambda: tmp_path / "recorder")
    monkeypatch.setattr(
        "dimos.experimental.memory.rust_cli_recorder.subprocess.Popen",
        lambda *args, **kwargs: process,
    )
    session = RustRecordingSession(_plan(tmp_path))
    session.start()
    return session


@pytest.mark.parametrize("encoding_threads", [None, 8])
def test_launch_config_uses_default_or_configured_threads(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    encoding_threads: int | None,
) -> None:
    monkeypatch.setattr(global_config, "record_encoding_threads", encoding_threads)
    process = _FakeProcess()
    session = _start_fake_session(tmp_path, monkeypatch, process)

    launch = json.loads(process.stdin.data)
    assert launch["config"]["encoding_threads"] == (encoding_threads or 4)
    assert launch["topics"] == {"stream_0": "/odom"}
    assert process.stdin.closed
    session.stop()
    assert process.signals == [signal.SIGTERM]


def test_process_exit_before_ready_fails_startup(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    process = _FakeProcess(
        stderr=b'failed to create capture.mcap\n{"level":"ERROR","fields":{"message":"cause:\\nPermission denied"}}\n',
        returncode=3,
    )
    monkeypatch.setattr(rust_cli_recorder, "prepare_rust_recorder", lambda: tmp_path / "recorder")
    monkeypatch.setattr(
        "dimos.experimental.memory.rust_cli_recorder.subprocess.Popen",
        lambda *args, **kwargs: process,
    )

    with pytest.raises(RuntimeError, match="startup failed: process exited with status 3") as exc:
        RustRecordingSession(_plan(tmp_path)).start()
    assert "failed to create capture.mcap" in str(exc.value).splitlines()[0]
    assert "Permission denied" in str(exc.value).splitlines()[0]


def test_readiness_timeout_fails_startup(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    process = _FakeProcess(stderr=b"")
    monkeypatch.setattr(rust_cli_recorder, "_READY_TIMEOUT", 0.01)
    monkeypatch.setattr(rust_cli_recorder, "prepare_rust_recorder", lambda: tmp_path / "recorder")
    monkeypatch.setattr(
        "dimos.experimental.memory.rust_cli_recorder.subprocess.Popen",
        lambda *args, **kwargs: process,
    )

    with pytest.raises(RuntimeError, match="did not report ready"):
        RustRecordingSession(_plan(tmp_path)).start()

    assert process.signals == [signal.SIGTERM]


@pytest.mark.parametrize(
    "stdout,stderr,match",
    [
        (_VALID_READY_STDERR, b"", "did not report ready"),
        (
            b"",
            b'{"level":"INFO","target":"other","fields":{"message":"memory recorder ready","streams":1}}\n',
            "did not report ready",
        ),
        (
            b"",
            b'{"level":"WARN","target":"dimos_memory_recorder","fields":{"message":"memory recorder ready","streams":1}}\n',
            "did not report ready",
        ),
        (
            b"",
            b'{"level":"INFO","target":"dimos_memory_recorder","fields":{"message":"memory recorder ready","streams":0}}\n',
            "reported 0 ready streams for 1 planned",
        ),
        (b"", _VALID_READY_STDERR, "recording artifact was not created"),
    ],
)
def test_unrelated_or_incomplete_ready_event_fails_startup(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    stdout: bytes,
    stderr: bytes,
    match: str,
) -> None:
    monkeypatch.setattr(global_config, "record", "mcap")
    monkeypatch.setattr(rust_cli_recorder, "_READY_TIMEOUT", 0.01)
    monkeypatch.setattr(rust_cli_recorder, "prepare_rust_recorder", lambda: tmp_path / "recorder")
    process = _FakeProcess(stdout=stdout, stderr=stderr)
    monkeypatch.setattr(
        "dimos.experimental.memory.rust_cli_recorder.subprocess.Popen",
        lambda *args, **kwargs: process,
    )
    plan = RustRecordingPlan(
        backend="lcm",
        topics={"stream_0": "/odom"},
        streams=_plan(tmp_path).streams,
        payload_types={"odom": PoseStamped},
        path=tmp_path / "memory.mcap",
    )

    session = RustRecordingSession(plan)
    try:
        with pytest.raises(RuntimeError, match=match):
            session.start()
        assert process.signals == [signal.SIGTERM]
    finally:
        session.stop()


def test_unexpected_runtime_exit_is_logged_without_raising(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    process = _FakeProcess()
    error = mocker.patch.object(rust_cli_recorder.logger, "error")
    session = _start_fake_session(tmp_path, monkeypatch, process)

    process.exit(9)
    session._threads[-1].join(timeout=1)
    session.stop()

    error.assert_called_once_with("Experimental Rust recorder exited", status=9)


def test_stop_kills_process_that_does_not_flush(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    process = _FakeProcess(ignore_term=True)
    monkeypatch.setattr(rust_cli_recorder, "DEFAULT_THREAD_JOIN_TIMEOUT", 0.01)
    session = _start_fake_session(tmp_path, monkeypatch, process)

    session.stop()

    assert process.signals == [signal.SIGTERM]
    assert process.killed


def test_custom_lcm_url_reaches_recorder_child(tmp_path, monkeypatch, mocker):
    monkeypatch.setenv("LCM_DEFAULT_URL", "udpm://239.255.76.68:7667?ttl=0")
    url = "udpm://239.255.76.69:7667?ttl=0"
    transport = LCMTransport("/odom", PoseStamped, url=url)
    process = _FakeProcess()
    mocker.patch.object(
        rust_cli_recorder, "prepare_rust_recorder", return_value=tmp_path / "recorder"
    )
    popen = mocker.patch.object(rust_cli_recorder.subprocess, "Popen", return_value=process)
    session = RustRecordingSession(rust_cli_recorder.make_plan({("odom", PoseStamped): transport}))
    try:
        session.start()
        assert popen.call_args.kwargs["env"]["LCM_DEFAULT_URL"] == url
        assert "cwd" not in popen.call_args.kwargs
    finally:
        session.stop()
        transport.stop()


def test_conflicting_lcm_urls_are_rejected():
    first = LCMTransport("/first", PoseStamped, url="udpm://239.255.76.68:7667?ttl=0")
    second = LCMTransport("/second", PoseStamped, url="udpm://239.255.76.69:7667?ttl=0")
    try:
        with pytest.raises(ValueError, match="conflicting LCM URLs"):
            rust_cli_recorder.make_plan(
                {("first", PoseStamped): first, ("second", PoseStamped): second}
            )
    finally:
        first.stop()
        second.stop()


def test_external_lcm_connection_is_rejected():
    transport = _lcm("/odom")
    transport.lcm.config.lcm = transport.lcm.l
    try:
        with pytest.raises(ValueError, match="external LCM connection"):
            rust_cli_recorder.make_plan({("odom", PoseStamped): transport})
    finally:
        transport.stop()


def test_build_failure_reports_build_output_at_error_level(tmp_path, mocker):
    mocker.patch.object(
        rust_cli_recorder.RustRecorderConfig,
        "resolve_paths",
        return_value=(str(tmp_path), str(tmp_path / "recorder")),
    )
    process = mocker.Mock()
    lines = [f"build line {index:02d}" for index in range(25)]
    lines.append("error: experimental Nix feature 'flakes' is disabled")
    process.stdout = [f"{line}\n".encode() for line in lines]
    process.wait.return_value = 1
    popen = mocker.patch.object(rust_cli_recorder.subprocess, "Popen", return_value=process)
    error = mocker.patch.object(native_module.logger, "error")

    with pytest.raises(RuntimeError, match="Rust recorder build failed") as exc:
        rust_cli_recorder.prepare_rust_recorder()

    assert "experimental Nix feature 'flakes' is disabled" in str(exc.value)
    assert "exit 1" in str(exc.value)
    summary, command, preceding, *context = str(exc.value).splitlines()
    assert summary.endswith(lines[-1])
    assert command == f"Command: {popen.call_args.args[0]}"
    assert preceding == "Preceding build output:"
    assert context == lines[-20:-1]
    error.assert_called_once_with(str(exc.value), module="Rust recorder")


@pytest.mark.parametrize(
    "level,directives",
    [
        ("ERROR", f"error,{ZENOH_LOG_DIRECTIVES},dimos_memory_recorder=info"),
        ("WARNING", f"warn,{ZENOH_LOG_DIRECTIVES},dimos_memory_recorder=info"),
        ("DEBUG", f"debug,{ZENOH_LOG_DIRECTIVES}"),
    ],
)
def test_launch_keeps_readiness_enabled_at_restrictive_log_levels(
    tmp_path, monkeypatch, mocker, level, directives
):
    monkeypatch.setenv("DIMOS_LOG_LEVEL", level)
    mocker.patch.object(
        rust_cli_recorder, "prepare_rust_recorder", return_value=tmp_path / "recorder"
    )
    process = _FakeProcess()
    popen = mocker.patch.object(rust_cli_recorder.subprocess, "Popen", return_value=process)
    session = RustRecordingSession(_plan(tmp_path))
    try:
        session.start()
        assert popen.call_args.kwargs["env"]["RUST_LOG"] == directives
    finally:
        session.stop()


def test_preparation_failure_does_not_create_artifact(tmp_path, mocker):
    mocker.patch.object(
        rust_cli_recorder, "prepare_rust_recorder", side_effect=RuntimeError("build failed")
    )
    with pytest.raises(RuntimeError, match="build failed"):
        RustRecordingSession(_plan(tmp_path)).start()
    assert not (tmp_path / "memory.db").exists()


def test_prepare_reuses_executable_in_matching_source_cache(tmp_path, mocker):
    executable = tmp_path / "dimos/experimental/memory/rust/result/bin/dimos-memory-recorder"
    executable.parent.mkdir(parents=True)
    executable.touch()
    mocker.patch("dimos.core.native_module.get_project_root", return_value=tmp_path)
    build = mocker.patch.object(rust_cli_recorder.subprocess, "Popen")
    executable.chmod(0o755)
    (executable.parents[1] / "recorder-source").mkdir()
    assert rust_cli_recorder.prepare_rust_recorder() == executable
    build.assert_not_called()


def test_prepare_uses_the_prebuilt_recorder_and_never_builds(tmp_path, mocker, monkeypatch):
    monkeypatch.setenv("DIMOS_NATIVE_DIR", str(tmp_path))
    monkeypatch.setattr(global_config, "build_native", True)
    mocker.patch(
        "dimos.core.native_module.get_project_root", side_effect=AssertionError("checkout")
    )
    backend = rpc_backend()
    mocker.patch.object(backend, "start")
    mocker.patch.object(backend, "serve_module_rpc")
    mocker.patch.object(backend, "stop")
    build = mocker.patch.object(rust_cli_recorder.subprocess, "Popen")
    with pytest.raises(FileNotFoundError, match="'dimos-memory-recorder' has no prebuilt binary"):
        rust_cli_recorder.prepare_rust_recorder()
    executable = tmp_path / "dimos-memory-recorder/bin/dimos-memory-recorder"
    executable.parent.mkdir(parents=True)
    executable.touch()
    assert rust_cli_recorder.prepare_rust_recorder(build_native=True) == executable
    mocker.patch.object(RustRecorder, "_launch_serving_process")
    recorder = RustRecorder(g=GlobalConfig(build_native=True))
    try:
        recorder.build()
        assert recorder._executable == str(executable)
        assert recorder._cwd == str(executable.parent)
    finally:
        recorder.stop()
    build.assert_not_called()


def test_prepare_builds_in_matching_source_cache(tmp_path, mocker, monkeypatch):
    monkeypatch.delenv("DIMOS_NATIVE_DIR", raising=False)
    rust_dir = tmp_path / "dimos/experimental/memory/rust"
    (rust_dir / "Cargo.lock").parent.mkdir(parents=True)
    (rust_dir / "Cargo.lock").write_text("locked-v1")
    executable = rust_dir / "result/bin/dimos-memory-recorder"
    executable.parent.mkdir(parents=True)
    executable.touch(mode=0o755)
    mocker.patch("dimos.core.native_module.get_project_root", return_value=tmp_path)
    process = mocker.Mock()
    process.stdout = []
    process.returncode = 0
    process.wait.return_value = 0

    def build(*args, **kwargs):
        executable.parent.mkdir(parents=True, exist_ok=True)
        executable.touch(mode=0o755)
        source_copy = executable.parents[1] / "recorder-source"
        source_copy.mkdir(exist_ok=True)
        (source_copy / "Cargo.lock").write_text((rust_dir / "Cargo.lock").read_text())
        return process

    popen = mocker.patch.object(rust_cli_recorder.subprocess, "Popen", side_effect=build)
    assert rust_cli_recorder.prepare_rust_recorder() == executable
    assert popen.call_count == 1
    assert popen.call_args.kwargs["cwd"] == str(rust_dir)
    assert popen.call_args.args[0] == "nix build -L path:."
    assert rust_cli_recorder.prepare_rust_recorder() == executable
    assert popen.call_count == 1
    (rust_dir / "Cargo.lock").write_text("locked-v2")
    assert rust_cli_recorder.prepare_rust_recorder() == executable
    assert popen.call_count == 2
