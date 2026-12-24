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

from collections.abc import Callable
from pathlib import Path
import sqlite3
from typing import Any, TypeVar

import pytest
from pytest_mock import MockerFixture

from dimos.core.global_config import GlobalConfig
from dimos.core.stream import In
from dimos.experimental.memory import rust_recorder
from dimos.experimental.memory.rust_recorder import (
    RustMcapStoreConfig,
    RustRecorder,
    RustRecorderConfig,
    RustSqliteStoreConfig,
    RustStreamSpec,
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


def test_store_preparation_leaves_selected_streams_unregistered(
    tmp_path: Path, make_recorder: Any
) -> None:
    path = tmp_path / "recording.db"
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(path)),
        record_tf=False,
    )
    connect(recorder, color_image="/camera", odometry="/odom")

    recorder._prepare_store(recorder._stream_specs())

    with SqliteStore(path=str(path), must_exist=True) as store:
        assert store.list_streams() == []


def test_sqlite_file_that_cannot_be_opened_fails_before_capture(
    tmp_path: Path, make_recorder: Any
) -> None:
    path = tmp_path / "recording.db"
    path.symlink_to(tmp_path / "missing" / "recording.db")
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(path)),
        record_tf=False,
    )
    connect(recorder, odometry="/odom")

    with pytest.raises(sqlite3.OperationalError, match="unable to open"):
        recorder._prepare_store(recorder._stream_specs())


def test_colliding_sqlite_tables_fail_before_artifact_changes(
    tmp_path: Path, make_recorder: Any
) -> None:
    path = tmp_path / "recording.db"
    path.write_bytes(b"existing recording")
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(path)),
        on_existing=OnExisting.OVERWRITE,
        record_tf=False,
        stream_remapping={"color_image": "pose_rtree_node", "odometry": "pose"},
    )
    connect(recorder, color_image="/camera", odometry="/odom")

    with pytest.raises(sqlite3.OperationalError, match="pose_rtree_node"):
        recorder._prepare_store(recorder._stream_specs())

    assert path.read_bytes() == b"existing recording"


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
        assert store.list_streams() == ["keep"]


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


# The gateway catalog reads defaults with model_construct(), which skips validators.
@pytest.mark.parametrize("make_config", [RustRecorderConfig, RustRecorderConfig.model_construct])
def test_native_recorder_is_built_and_run_from_the_nix_package(
    make_config: Callable[[], RustRecorderConfig], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delenv("DIMOS_NATIVE_DIR", raising=False)
    config = make_config()

    assert config.source_dir == "packages/dimos-core/crates/dimos-memory-recorder"
    assert config.build_command == (
        "nix build -L -f ../../../../native/rust dimos-memory-recorder -o result-streams"
    )
    assert config.executable == "result-streams/bin/dimos-memory-recorder"


def test_cached_recorder_requires_upgrade_before_overwrite(
    tmp_path: Path, make_recorder: Any, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delenv("DIMOS_NATIVE_DIR", raising=False)
    mocker.patch("dimos.core.native_module.get_project_root", return_value=tmp_path)
    mocker.patch("dimos.core.native_module.shutil.which", return_value=None)
    launch = mocker.patch.object(RustRecorder, "_launch_serving_process")
    path = tmp_path / "recording.db"
    path.write_bytes(b"existing recording")
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(path)),
        on_existing=OnExisting.OVERWRITE,
    )
    connect(recorder, odometry="/odom")
    old = tmp_path / recorder.config.source_dir / "result/bin/dimos-memory-recorder"
    old.parent.mkdir(parents=True)
    old.touch()

    with pytest.raises(FileNotFoundError, match="Nix"):
        recorder.build()

    launch.assert_not_called()
    assert path.read_bytes() == b"existing recording"
    assert old.exists()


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


@pytest.mark.parametrize(
    "name",
    ["odom/path", "odom\n", "sqlite_events", "Sqlite_Events", "SQLite", "_streams", "_STREAMS"],
)
def test_invalid_sqlite_name_fails_before_artifact_changes(
    tmp_path: Path, make_recorder: Any, mocker: MockerFixture, name: str
) -> None:
    path = tmp_path / "recording.db"
    path.write_bytes(b"existing recording")
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(path)),
        on_existing=OnExisting.OVERWRITE,
        record_tf=False,
        stream_remapping={"odometry": name},
    )
    connect(recorder, odometry="/odom")
    build = mocker.patch("dimos.core.native_module.NativeModule.build")

    with pytest.raises(ValueError, match="Invalid stream name"):
        recorder.build()

    assert path.read_bytes() == b"existing recording"
    build.assert_not_called()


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


# bin/native-modules builds the test binary under result.
_RECORDER_DIR = "packages/dimos-core/crates/dimos-memory-recorder"
_RECORDER = "result/bin/dimos-memory-recorder"
_needs_recorder = pytest.mark.skipif(
    not (get_project_root() / _RECORDER_DIR / _RECORDER).is_file(),
    reason=f"build {_RECORDER} in {_RECORDER_DIR} as described in the recorder README",
)


@_needs_recorder
def test_unconnected_recorder_never_touches_the_store(tmp_path: Path, make_recorder: Any) -> None:
    path = tmp_path / "recording.db"
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(path)),
        executable=_RECORDER,
        build_command=None,
    )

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
        stream_remapping={"odometry": "odom/path"},
    )
    connect(recorder, color_image="/camera", odometry="/odom")

    specs = recorder._stream_specs()
    recorder._prepare_store(specs)

    assert [spec.codec for spec in specs] == ["jpeg", "lcm"]
    assert [spec.name for spec in specs] == ["color_image", "odom/path"]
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


@pytest.mark.parametrize("name", ["samples", "SAMPLES"])
def test_duplicate_remapped_stream_names_fail_before_launch(
    tmp_path: Path, make_recorder: Any, name: str
) -> None:
    recorder = make_recorder(
        SampleRustRecorder,
        store=RustSqliteStoreConfig(path=str(tmp_path / "recording.db")),
        record_tf=False,
        stream_remapping={"color_image": "samples", "odometry": name},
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
        executable=_RECORDER,
        build_command=None,
    )
    connect(recorder, color_image="/color", odometry="/odom")
    recorder.build()
    recorder.start()
    recorder.stop()
    assert path.read_bytes() == b"recorded"
