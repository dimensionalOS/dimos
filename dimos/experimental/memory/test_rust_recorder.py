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

from __future__ import annotations

from pathlib import Path
import shutil
import socket
from typing import Any, TypeVar

import pytest

from dimos.core.global_config import GlobalConfig
from dimos.core.stream import In
from dimos.experimental.memory import rust_recorder
from dimos.experimental.memory.rust_cli_recorder import prepare_rust_recorder
from dimos.experimental.memory.rust_recorder import (
    RustMcapStoreConfig,
    RustRecorder,
    RustRecorderConfig,
    RustSqliteStoreConfig,
    RustStreamSpec,
    _source_digest,
)
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.type.recording import OnExisting
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.Image import Image
from dimos.utils.data import get_project_root


class SampleRustRecorder(RustRecorder):
    color_image: In[Image]
    odometry: In[PoseStamped]


class Unsupported:
    pass


class UnsupportedRustRecorder(RustRecorder):
    values: In[Unsupported]


class FakeTransport:
    def __init__(self, channel: str) -> None:
        self.channel = channel

    def stop(self) -> None:
        pass


TRecorder = TypeVar("TRecorder", bound=RustRecorder)


@pytest.fixture
def make_recorder() -> Any:
    recorders: list[RustRecorder] = []

    def make(recorder_type: type[TRecorder], **kwargs: Any) -> TRecorder:
        recorder = recorder_type(**kwargs)
        recorders.append(recorder)
        return recorder

    yield make
    for recorder in recorders:
        recorder.stop()


def connect(recorder: RustRecorder, **channels: str) -> None:
    for name, channel in channels.items():
        getattr(recorder, name).transport = FakeTransport(channel)  # type: ignore[assignment]


def test_specs_use_native_defaults_remapping_and_configured_workers(
    tmp_path: Path, make_recorder: Any
) -> None:
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(tmp_path / "recording.db")),
        record_tf=False,
        encoding_threads=7,
        stream_remapping={"odometry": "pose"},
        stream_codecs={"color_image": "lz4+lcm"},
    )
    connect(recorder, color_image="/camera", odometry="/odom")

    specs = recorder._stream_specs()
    recorder.config.streams = specs
    config = recorder.config.to_config_dict()

    assert config["encoding_threads"] == 7
    assert config["store"] == {
        "kind": "sqlite",
        "path": str(tmp_path / "recording.db"),
    }
    assert config["streams"] == [
        {
            "port": "color_image",
            "name": "color_image",
            "payload_type": "dimos.msgs.sensor_msgs.Image.Image",
            "codec": "lz4+lcm",
        },
        {
            "port": "odometry",
            "name": "pose",
            "payload_type": "dimos.msgs.geometry_msgs.PoseStamped.PoseStamped",
            "codec": "lcm",
        },
    ]
    assert set(config) == {"encoding_threads", "store", "streams"}


def test_json_options_cross_the_native_boundary_only_when_configured() -> None:
    schema = {"type": "object", "properties": {"sent": {"type": "number"}}}
    config = RustRecorderConfig(
        streams=[
            RustStreamSpec(
                port="events",
                name="events",
                payload_type="dimos.msgs.std_msgs.String.String",
                codec="json",
                timestamp_field="sent",
                json_schema=schema,
            )
        ]
    )

    assert config.to_config_dict()["streams"] == [
        {
            "port": "events",
            "name": "events",
            "payload_type": "dimos.msgs.std_msgs.String.String",
            "codec": "json",
            "timestamp_field": "sent",
            "json_schema": schema,
        }
    ]


@pytest.mark.parametrize("codec", ["lcm", "jpeg", "lz4+lcm", "json"])
def test_unconfigured_json_options_are_omitted_from_native_streams(codec: str) -> None:
    config = RustRecorderConfig(
        streams=[
            RustStreamSpec(port="samples", name="samples", payload_type="test.Raw", codec=codec)
        ]
    )

    assert config.to_config_dict()["streams"] == [
        {"port": "samples", "name": "samples", "payload_type": "test.Raw", "codec": codec}
    ]


def test_store_preparation_creates_a_python_readable_registry(
    tmp_path: Path, make_recorder: Any
) -> None:
    path = tmp_path / "recording.db"
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(path)),
        record_tf=False,
    )
    connect(recorder, color_image="/camera", odometry="/odom")
    specs = recorder._stream_specs()

    assert [spec.codec for spec in specs] == ["jpeg", "lcm"]

    recorder._prepare_store(specs)

    with SqliteStore(path=str(path), must_exist=True) as store:
        assert store.list_streams() == ["color_image", "odometry"]
        assert store.stream("color_image").count() == 0
        assert store.stream("odometry").count() == 0


def test_append_replaces_only_the_recorded_streams(tmp_path: Path, make_recorder: Any) -> None:
    path = tmp_path / "recording.db"
    with SqliteStore(path=str(path)) as store:
        store.stream("keep", PoseStamped).append(PoseStamped(), ts=1.0)
        store.stream("odometry", PoseStamped).append(PoseStamped(), ts=2.0)

    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(path)),
        record_tf=False,
        on_existing=OnExisting.APPEND,
    )
    connect(recorder, odometry="/odom")
    recorder._prepare_store(recorder._stream_specs())

    with SqliteStore(path=str(path), must_exist=True) as store:
        assert store.stream("keep").count() == 1
        assert store.stream("odometry").count() == 0


def test_unsupported_python_payload_fails_before_native_process_starts(
    tmp_path: Path, make_recorder: Any
) -> None:
    recorder = make_recorder(
        UnsupportedRustRecorder,
        store=RustSqliteStoreConfig(path=str(tmp_path / "recording.db")),
        record_tf=False,
    )
    connect(recorder, values="/values")

    with pytest.raises(TypeError, match="only supports LCM-backed messages"):
        recorder._stream_specs()


@pytest.mark.parametrize("encoding_threads", [0, -1])
def test_encoding_threads_must_be_positive(encoding_threads: int) -> None:
    with pytest.raises(ValueError, match="encoding_threads"):
        RustRecorderConfig(encoding_threads=encoding_threads)


def test_relative_store_path_is_resolved_from_the_write_root(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(rust_recorder, "WRITE_ROOT", tmp_path)

    assert RustRecorderConfig().store.path == str(tmp_path / "recording.db")
    assert RustMcapStoreConfig(path="runs/a.mcap").path == str(tmp_path / "runs/a.mcap")
    assert RustSqliteStoreConfig(path="/abs/a.db").path == "/abs/a.db"


def test_native_recorder_is_built_and_run_from_the_nix_package() -> None:
    config = RustRecorderConfig()

    assert config.source_dir == "dimos/experimental/memory/rust"
    assert config.build_command == "nix build -L path:."
    assert config.executable == "result/bin/dimos-memory-recorder"


def test_invalid_codec_fails_during_preflight(tmp_path: Path, make_recorder: Any) -> None:
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(tmp_path / "recording.db")),
        record_tf=False,
        stream_codecs={"odometry": "pickle"},
    )
    connect(recorder, odometry="/odom")

    with pytest.raises(ValueError, match="Unsupported native codec"):
        recorder._stream_specs()


def test_jpeg_requires_an_image_stream(tmp_path: Path, make_recorder: Any) -> None:
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(tmp_path / "recording.db")),
        record_tf=False,
        stream_codecs={"odometry": "jpeg"},
    )
    connect(recorder, odometry="/odom")

    with pytest.raises(TypeError, match="JPEG codec requires Image"):
        recorder._stream_specs()


_needs_recorder = pytest.mark.skipif(
    not (
        get_project_root() / "dimos/experimental/memory/rust/result/bin/dimos-memory-recorder"
    ).exists(),
    reason="the Rust recorder is not built; run nix build in dimos/experimental/memory/rust",
)


@_needs_recorder
def test_unconnected_recorder_never_touches_the_store(tmp_path: Path, make_recorder: Any) -> None:
    path = tmp_path / "recording.db"
    recorder = make_recorder(SampleRustRecorder, store=RustSqliteStoreConfig(path=str(path)))

    recorder.build()
    recorder.start()
    recorder.stop()

    assert not path.exists()


def test_mcap_store_uses_python_codec_defaults_and_does_not_precreate_the_artifact(
    tmp_path: Path, make_recorder: Any
) -> None:
    path = tmp_path / "recording.mcap"
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustMcapStoreConfig(path=str(path)),
        record_tf=False,
    )
    connect(recorder, color_image="/camera", odometry="/odom")

    specs = recorder._stream_specs()
    recorder._prepare_store(specs)

    assert [spec.codec for spec in specs] == ["jpeg", "lcm"]
    assert not path.exists()
    recorder.config.streams = specs
    assert recorder.config.to_config_dict()["store"] == {
        "kind": "mcap",
        "path": str(path),
        "attachments": [],
    }


def test_mcap_accepts_storage_codecs_and_rejects_append(tmp_path: Path, make_recorder: Any) -> None:
    path = tmp_path / "recording.mcap"
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustMcapStoreConfig(path=str(path)),
        record_tf=False,
        stream_codecs={"color_image": "jpeg"},
    )
    connect(recorder, color_image="/camera")

    assert [spec.codec for spec in recorder._stream_specs()] == ["jpeg"]

    append_recorder = make_recorder(
        SampleRustRecorder,
        store=RustMcapStoreConfig(path=str(path)),
        record_tf=False,
        on_existing=OnExisting.APPEND,
    )
    connect(append_recorder, odometry="/odom")
    with pytest.raises(ValueError, match="MCAP append is unsupported"):
        append_recorder._prepare_store(append_recorder._stream_specs())


def test_recorder_launches_without_duplicate_topic_cli_args(
    tmp_path: Path, make_recorder: Any
) -> None:
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(tmp_path / "recording.db")),
    )

    assert recorder._argv({"odometry": "/odom"}) == [recorder._executable]


def test_recorder_rejects_native_cli_arguments() -> None:
    with pytest.raises(ValueError, match="stdin-only"):
        RustRecorderConfig(extra_args=["--diagnostic"])


def test_duplicate_remapped_stream_names_fail_before_launch(
    tmp_path: Path, make_recorder: Any
) -> None:
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(tmp_path / "recording.db")),
        record_tf=False,
        stream_remapping={"color_image": "samples", "odometry": "samples"},
    )
    connect(recorder, color_image="/camera", odometry="/odom")

    with pytest.raises(ValueError, match="Duplicate recorded stream names"):
        recorder._stream_specs()


@_needs_recorder
def test_replay_leaves_the_recording_alone(tmp_path, make_recorder):
    path = tmp_path / "replay.db"
    path.write_bytes(b"recorded")
    recorder = make_recorder(
        SampleRustRecorder,
        g=GlobalConfig(replay=True),
        store=RustSqliteStoreConfig(path=str(path)),
    )
    connect(recorder, color_image="/color", odometry="/odom")
    recorder.build()
    recorder.start()
    recorder.stop()
    assert path.read_bytes() == b"recorded"


@pytest.mark.parametrize("launch", ["cli", "module"])
def test_managed_recorder_checks_sources_before_reusing_a_package(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, make_recorder: Any, launch: str
) -> None:
    source = tmp_path / "checkout"
    source.mkdir()
    (source / "Cargo.lock").write_text("locked input")
    package = tmp_path / "package"
    executable = package / "bin/dimos-memory-recorder"
    executable.parent.mkdir(parents=True)
    executable.touch(mode=0o755)
    (source / "result").symlink_to(package, target_is_directory=True)
    managed = source / "result/bin/dimos-memory-recorder"
    monkeypatch.setattr(
        RustRecorderConfig, "resolve_paths", lambda self: (str(source), str(managed))
    )
    monkeypatch.setenv("PATH", str(tmp_path / "no-nix"))
    monkeypatch.setattr(RustRecorder, "_launch_serving_process", lambda self: None)
    recorder = make_recorder(RustRecorder)

    def prepare() -> Path:
        if launch == "cli":
            return prepare_rust_recorder()
        recorder.build()
        return Path(recorder._argv({})[0])

    # A managed executable from before the source check carries no provenance.
    with pytest.raises(RuntimeError, match="exit 127"):
        prepare()
    shutil.copytree(source, package / "recorder-source", ignore=shutil.ignore_patterns("result"))
    (source / "result-tests").symlink_to(package, target_is_directory=True)
    pinned = prepare()
    assert pinned == executable
    (source / "result").unlink()
    (source / "result").symlink_to(tmp_path / "replacement", target_is_directory=True)
    assert pinned.is_file()
    (source / "result").unlink()
    (source / "result").symlink_to(package, target_is_directory=True)
    executable.chmod(0o644)
    with pytest.raises(RuntimeError, match="exit 127"):
        prepare()
    executable.chmod(0o755)
    with pytest.raises(RuntimeError, match="exit 127"):
        prepare_rust_recorder(build_native=True)

    # A newly added input and an edited lockfile each invalidate the same package.
    added = source / "build.rs"
    added.write_text("fn main() {}")
    with pytest.raises(RuntimeError, match="exit 127"):
        prepare()
    added.unlink()
    (source / "Cargo.lock").write_text("edited input")
    with pytest.raises(RuntimeError, match="exit 127"):
        prepare()


def test_recorder_source_uses_only_owner_execute_permission(tmp_path):
    source = tmp_path / "lib.rs"
    source.touch()
    source.chmod(0o444)
    regular = _source_digest(tmp_path)
    source.chmod(0o654)
    assert _source_digest(tmp_path) == regular
    source.chmod(0o744)
    assert _source_digest(tmp_path) != regular


def test_recorder_source_includes_empty_directories(tmp_path):
    empty_tree = _source_digest(tmp_path)
    directory = tmp_path / "assets"
    directory.mkdir()
    with_directory = _source_digest(tmp_path)
    assert with_directory != empty_tree
    directory.chmod(0o700)
    assert _source_digest(tmp_path) == with_directory


def test_recorder_source_keeps_the_literal_symlink_target(tmp_path):
    link = tmp_path / "input"
    link.symlink_to("./absent")
    original = _source_digest(tmp_path)
    link.unlink()
    link.symlink_to("absent")
    assert _source_digest(tmp_path) != original


def test_recorder_source_refuses_special_files(tmp_path, monkeypatch):
    # A relative socket path also works in long checkout or temporary directories.
    monkeypatch.chdir(tmp_path)
    with socket.socket(socket.AF_UNIX) as special:
        special.bind("input.sock")
        with pytest.raises(RuntimeError, match="input.sock"):
            _source_digest(tmp_path)


def test_recorder_source_refuses_an_unreadable_directory(tmp_path, mocker):
    mocker.patch("os.scandir", side_effect=PermissionError)
    with pytest.raises(PermissionError):
        _source_digest(tmp_path)
