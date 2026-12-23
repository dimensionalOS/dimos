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


from contextlib import contextmanager
import json
from pathlib import Path

import h5py
from mcap.writer import Writer as McapWriter
import numpy as np
import pytest

from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.collection.profile import CollectionProfile
from dimos.imitation.dataprep.build import inspect_recording, run_dataprep
from dimos.imitation.dataprep.schema import (
    EpisodeExtractor,
    FeatureSpec,
    OutputConfig,
    QualityConfig,
    RecordingSchema,
    SyncConfig,
)
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String


@contextmanager
def _raw_writer(path, types):
    if path.suffix == ".db":
        with SqliteStore(path=str(path)) as store:
            streams = {
                name: store.stream(name, kind, codec="json" if kind is String else "lcm")
                for name, kind in types.items()
            }

            def append(name, message):
                ts = message.ts
                value = String(message.to_json()) if isinstance(message, EpisodeStatus) else message
                streams[name].append(value, ts=ts)

            yield append
    else:
        with path.open("wb") as file:
            writer = McapWriter(file)
            writer.start()
            channels = {
                name: writer.register_channel(
                    topic=name,
                    message_encoding="json" if kind is String else "lcm",
                    schema_id=0,
                    metadata={
                        "dimos.payload_type": f"{kind.__module__}.{kind.__qualname__}",
                        "dimos.observation_time": "publish_time",
                    },
                )
                for name, kind in types.items()
            }

            def append(name, message):
                stamp = round(message.ts * 1_000_000_000)
                writer.add_message(
                    channel_id=channels[name],
                    log_time=stamp,
                    publish_time=stamp,
                    data=message.to_json().encode("utf-8")
                    if isinstance(message, EpisodeStatus)
                    else message.lcm_encode(),
                )

            try:
                yield append
            finally:
                writer.finish()


@pytest.mark.parametrize(
    ("ranges", "populated", "source_ids"),
    [
        ([(10, 11), (20, 21)], [(20, 21)], ("ep_000001",)),
        ([(10, 11), (20, 21)], [(10, 11)], ("ep_000000",)),
        ([(10, 11), (20, 21), (30, 32)], [(20, 21), (30, 32)], ("ep_000001", "ep_000002")),
    ],
)
def test_written_episode_joins_source_quality_report(
    tmp_path: Path,
    ranges: list[tuple[float, float]],
    populated: list[tuple[int, int]],
    source_ids: tuple[str, ...],
) -> None:
    schema = RecordingSchema(
        payload="recording.db",
        episodes=EpisodeExtractor(extractor="ranges", ranges=ranges),
        observation={
            "state": FeatureSpec(
                stream="js", field="position", dtype="float32", shape=(1,), names=["joint"]
            )
        },
        sync=SyncConfig(anchor="state", rate_hz=1, tolerance_ms=20),
    )
    # Only the populated ranges contain data; omitted ranges fail validation.
    with _raw_writer(tmp_path / schema.payload, {"js": JointState}) as append:
        for start, end in populated:
            for ts in range(start, end + 1):
                append("js", JointState(ts=ts, name=["joint"], position=[ts]))
    config = schema.dataprep_config(
        tmp_path, OutputConfig(format="hdf5", path=tmp_path / "data.h5")
    )

    result = run_dataprep(config)
    meta = json.loads(result.with_suffix(".dimos_meta.json").read_text())
    expected_ids = [f"ep_{index:06d}" for index in range(len(populated))]
    assert [(row["id"], row["source_episode_id"]) for row in meta["episodes"]] == list(
        zip(expected_ids, source_ids, strict=True)
    )
    reports = {report["episode_id"]: report for report in meta["quality_reports"]}
    expected_frames = dict(
        zip(source_ids, (end - start + 1 for start, end in populated), strict=True)
    )
    assert {
        episode_id: (report["valid"], report["emitted_frames"])
        for episode_id, report in reports.items()
    } == {
        f"ep_{index:06d}": (
            f"ep_{index:06d}" in expected_frames,
            expected_frames.get(f"ep_{index:06d}", 0),
        )
        for index in range(len(ranges))
    }
    with h5py.File(result, "r") as dataset:
        assert list(dataset["episodes"]) == [
            f"episode_{index:06d}" for index in range(len(populated))
        ]
        for index, (row, (start, end)) in enumerate(zip(meta["episodes"], populated, strict=True)):
            report = reports[row["source_episode_id"]]
            group = dataset[f"episodes/episode_{index:06d}"]
            assert report["valid"]
            assert group.attrs["start_ts"] == row["start_ts"] == start
            assert group.attrs["length"] == report["emitted_frames"] == end - start + 1
            np.testing.assert_array_equal(
                group["observation/state"][:], [[ts] for ts in range(start, end + 1)]
            )

    info = inspect_recording(config.source, config=config)
    assert info["status_stream"] is None
    assert info["saved_episodes"] == len(ranges)
    assert info["quality"] == meta["quality_reports"]


@pytest.mark.parametrize(
    ("quality", "accepted"),
    [
        (QualityConfig(mode="strict", min_source_rate_ratio=0), False),
        (QualityConfig(mode="fill", min_source_rate_ratio=0), True),
        (QualityConfig(min_source_rate_ratio=0, max_camera_gap_ms=float("inf")), True),
    ],
)
def test_single_frame_range_omits_unmeasurable_gap(
    tmp_path: Path, quality: QualityConfig, accepted: bool
) -> None:
    schema = RecordingSchema(
        payload="recording.db",
        episodes=EpisodeExtractor(extractor="ranges", ranges=[(1, 1.1), (2, 2.1)]),
        observation={
            "camera": FeatureSpec(
                stream="rgb",
                field="data",
                dtype="video",
                shape=(8, 8, 3),
                names=["height", "width", "channels"],
            )
        },
        sync=SyncConfig(anchor="camera", rate_hz=16, tolerance_ms=20),
        quality=quality,
    )
    with _raw_writer(tmp_path / schema.payload, {"rgb": Image}) as append:
        for ts in (1.0, 2.0, 2.0625):
            append("rgb", Image(ts=ts, format=ImageFormat.RGB, data=np.zeros((8, 8, 3), np.uint8)))
    config = schema.dataprep_config(
        tmp_path, OutputConfig(format="hdf5", path=tmp_path / "data.h5")
    )
    info = inspect_recording(config.source, config=config)
    json.dumps(info, allow_nan=False)
    single, pair = info["quality"]
    assert single["max_gaps_ms"] == {}
    assert single["valid"] is accepted
    assert pair["max_gaps_ms"] == {"camera": 62.5}
    result = run_dataprep(config)
    meta = json.loads(result.with_suffix(".dimos_meta.json").read_text())
    assert meta["quality_reports"] == info["quality"]
    with h5py.File(result, "r") as dataset:
        assert dataset.attrs["num_frames"] == (3 if accepted else 2)


@pytest.mark.parametrize("with_default_status", [True, False])
def test_inspect_recording_configured_and_explicit_status_stream(
    tmp_path: Path, with_default_status: bool
) -> None:
    schema = RecordingSchema(
        payload="recording.db", episodes=EpisodeExtractor(status_stream="marks")
    )
    config = schema.dataprep_config(tmp_path, OutputConfig(path=tmp_path / "dataset"))
    start = EpisodeStatus(
        ts=1, state="recording", last_event="start", episodes_saved=0, episodes_discarded=0
    )
    types = {"marks": String} | ({"status": String} if with_default_status else {})
    with _raw_writer(tmp_path / schema.payload, types) as append:
        if with_default_status:
            append("status", start)
        append("marks", start)
        append("marks", start.model_copy(update={"ts": 2, "state": "idle", "last_event": "save"}))

    info = inspect_recording(config.source, config=config)
    assert set(info["streams"]) == ({"marks", "status"} if with_default_status else {"marks"})
    assert info["status_stream"] == "marks"
    assert info["saved_episodes"] == 1
    assert info["incomplete_episodes"] == []
    override = inspect_recording(config.source, status_stream="status", config=config)
    assert override["status_stream"] == ("status" if with_default_status else None)
    assert override["saved_episodes"] == 0
    default = inspect_recording(config.source)
    assert default["status_stream"] == override["status_stream"]
    assert len(default["incomplete_episodes"]) == int(with_default_status)
    assert override["incomplete_episodes"] == default["incomplete_episodes"]
    assert config.recording_schema.episodes.status_stream == "marks"


@pytest.mark.parametrize("format", ["mcap", "db"])
@pytest.mark.parametrize("camera_count", [1, 2, 4])
def test_moved_recording_directory_prepares_saved_episodes(format, camera_count, tmp_path):
    cameras = {
        f"camera_{index}": FeatureSpec(
            stream=f"view_{index}",
            message_type=Image,
            field="data",
            dtype="video",
            shape=(8, 8, 3),
            names=["height", "width", "channels"],
        )
        for index in range(camera_count)
    }
    joints = FeatureSpec(
        stream="measured",
        message_type=JointState,
        field="position",
        dtype="float32",
        shape=(2,),
        names=["right", "left"],
    )
    profile = CollectionProfile(
        metadata={"name": "external-robot", "robot_type": "custom"},
        observations={**cameras, "state": joints},
        actions={"action": joints},
    )
    directory = tmp_path / "original"
    directory.mkdir()
    schema = profile.to_schema()
    schema.payload = f"recording.{format}"
    (directory / "schema.json").write_text(schema.model_dump_json())
    types = {**profile.input_types(), "status": String}
    with _raw_writer(directory / schema.payload, types) as append:
        for start, event in [(10.0, "save"), (20.0, "discard"), (30.0, None)]:
            append(
                "status",
                EpisodeStatus(
                    task_label="pick",
                    ts=start,
                    state="recording",
                    last_event="start",
                    episodes_saved=0,
                    episodes_discarded=0,
                ),
            )
            for index in range(3):
                ts = start + index / 30
                append(
                    "measured",
                    JointState(ts=ts, name=["left", "right"], position=[index, index + 10]),
                )
                for camera in cameras.values():
                    append(
                        camera.stream,
                        Image(
                            ts=ts, format=ImageFormat.RGB, data=np.zeros((8, 8, 3), dtype=np.uint8)
                        ),
                    )
            if event is not None:
                append(
                    "status",
                    EpisodeStatus(
                        task_label="pick",
                        ts=ts,
                        state="idle",
                        last_event=event,
                        episodes_saved=1,
                        episodes_discarded=0,
                    ),
                )
    moved = tmp_path / "moved"
    directory.rename(moved)
    restored = RecordingSchema.read(moved)
    config = restored.dataprep_config(
        moved, OutputConfig(format="hdf5", path=tmp_path / "dataset.h5")
    )
    result = run_dataprep(config)
    with h5py.File(result, "r") as dataset:
        assert list(dataset["episodes"]) == ["episode_000000"]
        np.testing.assert_array_equal(
            dataset["episodes"]["episode_000000"]["observation"]["state"][:],
            [[10, 0], [11, 1], [12, 2]],
        )
    assert config.source == str(moved / f"recording.{format}")
    assert restored.observation == schema.observation


@pytest.mark.parametrize("format", ["mcap", "db"])
def test_sparse_actions_inspect_and_convert_with_recording_history(format, tmp_path):
    schema = RecordingSchema(
        name="held-positions",
        robot_type="custom",
        payload=f"recording.{format}",
        observation={
            "state": FeatureSpec(
                stream="measured",
                field="position",
                dtype="float32",
                shape=(3,),
                names=["left", "right", "gripper"],
            )
        },
        action={
            "action": FeatureSpec(
                stream="commands",
                field="position",
                dtype="float32",
                shape=(3,),
                names=["left", "right", "gripper"],
                source_kind="joint_position_updates",
            )
        },
        sync=SyncConfig(anchor="state", rate_hz=1, tolerance_ms=20),
    )
    (tmp_path / "schema.json").write_text(schema.model_dump_json())
    source = tmp_path / schema.payload
    with _raw_writer(
        source,
        {
            "measured": JointState,
            "commands": JointState,
            "status": String,
        },
    ) as append:
        # Deliberately insert updates out of timestamp order.
        append("commands", JointState(ts=2, name=["gripper"], position=[0]))
        append("commands", JointState(ts=1, name=["right", "left"], position=[2, 1]))
        append("commands", JointState(ts=11, name=["gripper"], position=[1]))
        for index, start in enumerate([10, 20]):
            append(
                "status",
                EpisodeStatus(
                    ts=start,
                    state="recording",
                    last_event="start",
                    episodes_saved=index,
                    episodes_discarded=0,
                    task_label="fold",
                ),
            )
            for ts in [start, start + 1]:
                append(
                    "measured",
                    JointState(
                        ts=ts,
                        name=["left", "right", "gripper"],
                        position=[0, 0, 0],
                    ),
                )
            append(
                "status",
                EpisodeStatus(
                    ts=start + 1,
                    state="idle",
                    last_event="save",
                    episodes_saved=index + 1,
                    episodes_discarded=0,
                    task_label="fold",
                ),
            )
    restored = RecordingSchema.read(tmp_path)
    config = restored.dataprep_config(
        tmp_path,
        OutputConfig(format="hdf5", path=tmp_path / "dataset.h5"),
    )

    info = inspect_recording(source, config=config)
    result = run_dataprep(config)

    assert [
        (report["valid"], report["emitted_frames"], report["filled_frames"])
        for report in info["quality"]
    ] == [(True, 2, 0), (True, 2, 0)]
    with h5py.File(result, "r") as dataset:
        np.testing.assert_array_equal(
            dataset["episodes/episode_000000/action/action"],
            [[1, 2, 0], [1, 2, 1]],
        )
        np.testing.assert_array_equal(
            dataset["episodes/episode_000001/action/action"],
            [[1, 2, 1], [1, 2, 1]],
        )
