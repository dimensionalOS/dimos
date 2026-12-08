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
from typing import Any, TypeVar

import pytest

from dimos.core.global_config import GlobalConfig, parse_periods
from dimos.core.module import Module
from dimos.core.stream import In
from dimos.experimental.memory import rust_recorder
from dimos.experimental.memory.rust_recorder import (
    RustEventConfig,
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
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage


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
    assert config["mode"] == {"kind": "continuous"}
    assert set(config) == {"encoding_threads", "store", "streams", "mode"}


def test_stream_periods_override_type_periods_over_the_default_period(tmp_path: Path) -> None:
    streams = [
        RustStreamSpec(
            port=name,
            name=name,
            payload_type=f"{payload_type.__module__}.{payload_type.__qualname__}",
            codec="lcm",
        )
        for name, payload_type in [
            ("color_image", Image),
            ("lidar", PointCloud2),
            ("global_map", PointCloud2),
            ("local_map", PointCloud2),
            ("odom", PoseStamped),
            ("tf", TFMessage),
            ("clip_that", String),
        ]
    ]
    events = RustEventConfig(
        default_period=5.0,
        type_periods=parse_periods("Image=2, PoseSt*=0.5"),
        stream_periods=parse_periods("global_*=30,lidar=0"),
    )

    artifact = tmp_path / "run" / "memory.mcap"
    native = events.resolve(streams, artifact).model_dump()

    assert native["periods"] == {
        "color_image": 2.0,
        "lidar": 0.0,
        "global_map": 30.0,
        "local_map": 5.0,
        "odom": 0.5,
        "tf": 0.0,
        "clip_that": 5.0,
    }
    assert native["window"] == {"kind": "disk", "dir": str(tmp_path / "run" / "window")}
    assert set(native) == {
        "kind",
        "window",
        "pre_s",
        "post_s",
        "segment_s",
        "sync_s",
        "max_window_mib",
        "trigger",
        "periods",
    }
    ram = events.model_copy(update={"ram_window": True}).resolve(streams, artifact)
    assert ram.model_dump()["window"] == {"kind": "ram"}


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


def test_unconnected_recorder_does_not_spawn_or_touch_the_store(
    tmp_path: Path, make_recorder: Any
) -> None:
    path = tmp_path / "recording.db"
    recorder = make_recorder(SampleRustRecorder, store=RustSqliteStoreConfig(path=str(path)))

    recorder.start()

    assert recorder._process is None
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


def test_replay_never_prepares_native_sources_or_process(tmp_path, make_recorder, mocker):
    fetch = mocker.patch(
        "dimos.core.native_module.get_project_root", side_effect=AssertionError("fetch")
    )
    spawn = mocker.patch(
        "dimos.core.native_module.subprocess.Popen", side_effect=AssertionError("spawn")
    )
    start = mocker.patch.object(Module, "start")
    path = tmp_path / "replay.db"
    recorder = make_recorder(
        SampleRustRecorder,
        g=GlobalConfig(replay=True),
        store=RustSqliteStoreConfig(path=str(path)),
    )
    recorder.build()
    recorder.start()
    fetch.assert_not_called()
    spawn.assert_not_called()
    start.assert_called_once_with(recorder)
    assert not path.exists()
