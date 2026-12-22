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

"""DataPrep interoperability with self-describing native MCAP recordings."""

from __future__ import annotations

from collections.abc import Iterator
from fractions import Fraction
from pathlib import Path
from typing import Any, Literal
import weakref

import h5py
from mcap.writer import IndexType, Writer as McapWriter
import numpy as np
import pytest

from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.dataprep.build import _open_recording, inspect_recording, run_dataprep
from dimos.imitation.dataprep.core import _TickTimestamp, extract_episodes, iter_episode_samples
from dimos.imitation.dataprep.schema import (
    DataPrepConfig,
    Episode,
    EpisodeExtractor,
    FeatureSpec,
    OutputConfig,
    RecordingSchema,
    Sample,
    SyncConfig,
)
from dimos.memory.codecs.jpeg import JpegCodec
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.codecs.lz4 import Lz4Codec
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String


def _register_channel(
    writer: McapWriter,
    name: str,
    payload_type: type[Any],
    message_encoding: str = "lcm",
) -> int:
    return writer.register_channel(
        topic=name,
        message_encoding=message_encoding,
        schema_id=0,
        metadata={
            "dimos.payload_type": f"{payload_type.__module__}.{payload_type.__qualname__}",
            "dimos.observation_time": "publish_time",
        },
    )


def _write_message(
    writer: McapWriter, channel_id: int, ts: float, message: Any, *, scaled: bool = False
) -> None:
    # Round to integer nanoseconds without first rounding the scaled epoch to a float.
    timestamp_ns = round(ts * 1_000_000_000) if scaled else round(Fraction(ts) * 1_000_000_000)
    writer.add_message(
        channel_id=channel_id,
        log_time=timestamp_ns,
        publish_time=timestamp_ns,
        data=message.to_json().encode("utf-8")
        if isinstance(message, EpisodeStatus)
        else (message if isinstance(message, bytes) else message.lcm_encode()),
    )


def _write_collection(path: Path, start_ts: float = 10.0, *, scaled: bool = False) -> None:
    with path.open("wb") as output:
        writer = McapWriter(output)
        writer.start(profile="dimos", library="test")
        channels = {
            "color_image": _register_channel(writer, "color_image", Image, "jpeg"),
            "coordinator_joint_state": _register_channel(
                writer, "coordinator_joint_state", JointState
            ),
            "coordinator_joint_command": _register_channel(
                writer, "coordinator_joint_command", JointState
            ),
            "status": _register_channel(writer, "status", String, "json"),
        }
        _write_message(
            writer,
            channels["status"],
            start_ts,
            EpisodeStatus(
                ts=start_ts,
                state="recording",
                last_event="start",
                episodes_saved=0,
                episodes_discarded=0,
                task_label="pick",
            ),
            scaled=scaled,
        )
        for index in range(3):
            ts = start_ts + index / 30.0
            _write_message(
                writer,
                channels["color_image"],
                ts,
                JpegCodec().encode(
                    Image(
                        ts=ts,
                        frame_id="wrist_camera_link",
                        format=ImageFormat.RGB,
                        data=np.full((8, 8, 3), index, dtype=np.uint8),
                    )
                ),
                scaled=scaled,
            )
            _write_message(
                writer,
                channels["coordinator_joint_state"],
                ts,
                JointState(
                    ts=ts,
                    frame_id="coordinator",
                    name=["shoulder", "wrist"],
                    position=[float(index), float(index + 1)],
                    velocity=[0.0, 0.0],
                    effort=[0.0, 0.0],
                ),
                scaled=scaled,
            )
            _write_message(
                writer,
                channels["coordinator_joint_command"],
                ts,
                JointState(
                    ts=ts,
                    frame_id="coordinator",
                    name=["shoulder", "wrist"],
                    position=[float(index) + 0.25, float(index) + 1.25],
                    velocity=[],
                    effort=[],
                ),
                scaled=scaled,
            )
        end_ts = start_ts + 2 / 30.0
        _write_message(
            writer,
            channels["status"],
            end_ts,
            EpisodeStatus(
                ts=end_ts,
                state="idle",
                last_event="save",
                episodes_saved=1,
                episodes_discarded=0,
                task_label="pick",
            ),
            scaled=scaled,
        )
        writer.finish()


def _config(source: Path, output: Path) -> DataPrepConfig:
    names = ["shoulder", "wrist"]
    return DataPrepConfig(
        recording_schema=RecordingSchema(
            observation={
                "observation.images.wrist": FeatureSpec(
                    stream="color_image",
                    field="data",
                    dtype="video",
                    shape=(8, 8, 3),
                    names=["height", "width", "channels"],
                ),
                "observation.state": FeatureSpec(
                    stream="coordinator_joint_state",
                    field="position",
                    dtype="float32",
                    shape=(2,),
                    names=names,
                ),
            },
            action={
                "action": FeatureSpec(
                    stream="coordinator_joint_command",
                    field="position",
                    dtype="float32",
                    shape=(2,),
                    names=names,
                )
            },
            sync=SyncConfig(
                anchor="observation.images.wrist",
                rate_hz=30.0,
                tolerance_ms=20.0,
            ),
        ),
        source=str(source),
        output=OutputConfig(format="hdf5", path=output),
    )


# Scaling epoch seconds by 1e9 shifts .75 forward or .25 backward; preserve both encodings.
@pytest.mark.parametrize(
    ("start_ts", "scaled"),
    [
        (10.0, False),
        (1_780_000_000.75, False),
        (1_780_000_000.25 - 2 / 30.0, False),
        (1_780_000_000.75, True),
        (1_780_000_000.25 - 2 / 30.0, True),
        (1_780_000_000.25, True),
    ],
    ids=[
        "small-direct",
        "epoch-75-direct",
        "epoch-end25-direct",
        "epoch-75-scaled",
        "epoch-end25-scaled",
        "epoch-25-scaled",
    ],
)
def test_mcap_recording_inspects_and_produces_valid_samples(
    tmp_path: Path, start_ts: float, scaled: bool
) -> None:
    source = tmp_path / "session.mcap"
    output = tmp_path / "dataset"
    output.mkdir()
    _write_collection(source, start_ts, scaled=scaled)
    config = _config(source, output)
    received: list[Sample] = []

    def writer(samples: Iterator[Sample], selected_output: OutputConfig) -> Path:
        received.extend(samples)
        return selected_output.path

    info = inspect_recording(source, config=config)
    dataset_path = run_dataprep(config, writer=writer)

    assert info["streams"] == {
        "coordinator_joint_command": 3,
        "color_image": 3,
        "coordinator_joint_state": 3,
        "status": 2,
    }
    assert info["saved_episodes"] == 1
    assert info["quality"][0]["valid"] is True
    assert dataset_path == output
    assert [sample.observation["observation.state"][0] for sample in received] == [0.0, 1.0, 2.0]
    np.testing.assert_array_equal(received[0].observation["observation.state"], [0.0, 1.0])
    np.testing.assert_array_equal(received[0].action["action"], [0.25, 1.25])


@pytest.mark.parametrize("encoding", ["lcm", "lz4+lcm"])
def test_recording_metadata_decodes_typed_messages(tmp_path: Path, encoding: str) -> None:
    path = tmp_path / "recording.mcap"
    message = JointState(ts=12.5, name=["arm/joint1"], position=[0.25])
    codec = LcmCodec(JointState)
    payload = Lz4Codec(codec).encode(message) if encoding == "lz4+lcm" else codec.encode(message)
    with path.open("wb") as file:
        writer = McapWriter(file)
        writer.start()
        channel = _register_channel(writer, "measured", JointState, encoding)
        _write_message(writer, channel, 11.5, payload)
        writer.finish()

    with _open_recording(path) as store:
        observation = store.stream("measured").first()
        assert observation.ts == 11.5
        assert observation.data.lcm_encode() == message.lcm_encode()


def test_missing_message_package_reports_the_recorded_type(tmp_path: Path) -> None:
    path = tmp_path / "recording.mcap"
    with path.open("wb") as file:
        writer = McapWriter(file)
        writer.start()
        channel = writer.register_channel(
            topic="custom_state",
            message_encoding="lcm",
            schema_id=0,
            metadata={"dimos.payload_type": "missing_recording_package.State"},
        )
        _write_message(writer, channel, 1.0, b"unused")
        writer.finish()

    with pytest.raises(ImportError, match="custom_state.*missing_recording_package.State"):
        _open_recording(path)


def test_sample_emission_does_not_keep_every_decoded_camera_frame(tmp_path, mocker):
    recording = tmp_path / "session.mcap"
    _write_collection(recording)
    config = _config(recording, tmp_path / "dataset")
    config.recording_schema.observation["camera_alias"] = config.recording_schema.observation[
        "observation.images.wrist"
    ]
    decoded = []
    decode = JpegCodec.decode

    def track_decode(codec, payload):
        image = decode(codec, payload)
        decoded.append(weakref.ref(image.data))
        return image

    mocker.patch.object(JpegCodec, "decode", autospec=True, side_effect=track_decode)
    with _open_recording(recording) as store:
        episode = extract_episodes(store, config.recording_schema.episodes)[0]
        samples = iter_episode_samples(
            store,
            episode,
            {**config.recording_schema.observation, **config.recording_schema.action},
            config.recording_schema.sync,
            config.recording_schema.quality,
            obs_keys=set(config.recording_schema.observation),
            action_keys=set(config.recording_schema.action),
        )
        first = next(samples)

        assert sum(reference() is not None for reference in decoded) <= 2
        np.testing.assert_array_equal(
            first.observation["observation.images.wrist"], np.zeros((8, 8, 3), dtype=np.uint8)
        )
        np.testing.assert_array_equal(
            first.observation["camera_alias"], first.observation["observation.images.wrist"]
        )
        samples.close()


def _write_command_recording(
    path: Path,
    states: list[tuple[int, int, float]],
    commands: list[tuple[int, int, float]],
    statuses: list[tuple[int, int, float, Literal["start", "save", "discard", "init"]]],
    *,
    indexed: bool = True,
    publish_clock: bool = True,
) -> None:
    def register(writer: McapWriter, topic: str, kind: type[Any], encoding: str = "lcm") -> int:
        if publish_clock:
            return _register_channel(writer, topic, kind, encoding)
        meta = {"dimos.payload_type": f"{kind.__module__}.{kind.__qualname__}"}
        return writer.register_channel(topic, encoding, 0, metadata=meta)

    with path.open("wb") as output:
        writer = McapWriter(output, index_types=IndexType.ALL if indexed else IndexType.NONE)
        writer.start(profile="dimos", library="test")
        status_ch = register(writer, "status", String, "json")
        state_ch = register(writer, "measured", JointState)
        cmd_ch = register(writer, "commands", JointState)
        rows = [
            (
                log_ns,
                pub_ns,
                status_ch,
                EpisodeStatus(
                    ts=ev_ts,
                    state="recording" if event == "start" else "idle",
                    last_event=event,
                    episodes_saved=int(event == "save"),
                    episodes_discarded=0,
                    task_label="pick",
                )
                .to_json()
                .encode("utf-8"),
            )
            for log_ns, pub_ns, ev_ts, event in statuses
        ]
        for ch, entries in ((state_ch, states), (cmd_ch, commands)):
            for log_ns, pub_ns, position in entries:
                msg = JointState(ts=pub_ns / 1_000_000_000, name=["joint"], position=[position])
                rows.append((log_ns, pub_ns, ch, msg.lcm_encode()))
        for log_ns, pub_ns, ch, payload in sorted(rows, key=lambda row: row[0]):
            writer.add_message(ch, log_ns, payload, pub_ns)
        writer.finish()


def _command_config(source: Path, output: Path, *, rate_hz: float = 1.0) -> DataPrepConfig:
    spec: dict[str, Any] = dict(field="position", dtype="float32", shape=(1,), names=["joint"])
    return DataPrepConfig(
        recording_schema=RecordingSchema(
            episodes=EpisodeExtractor(status_stream="status"),
            observation={"state": FeatureSpec(stream="measured", **spec)},
            action={
                "action": FeatureSpec(
                    stream="commands", source_kind="joint_position_updates", **spec
                )
            },
            sync=SyncConfig(anchor="state", rate_hz=rate_hz, tolerance_ms=10.0),
        ),
        source=str(source),
        output=OutputConfig(format="hdf5", path=output),
    )


@pytest.mark.parametrize(
    ("indexed", "publish_clock", "start_ts", "scaled"),
    [
        (True, True, 1_780_000_000.25, False),
        (False, True, 1_780_000_000.25, False),
        (True, False, 1_780_000_000.25, False),
        (True, True, 1_780_000_000.75, True),
    ],
    ids=["indexed-publish", "unindexed-publish", "indexed-log", "scaled-75-publish"],
)
def test_unseeded_plus_one_ns_command_does_not_initialize_epoch_action(
    tmp_path: Path, indexed: bool, publish_clock: bool, start_ts: float, scaled: bool
) -> None:
    start_ns = (
        round(start_ts * 1_000_000_000) if scaled else round(Fraction(start_ts) * 1_000_000_000)
    )
    source = tmp_path / "unseeded.mcap"
    command = (
        (start_ns - 1, start_ns + 1, 2.0) if publish_clock else (start_ns + 1, start_ns - 1, 2.0)
    )
    _write_command_recording(
        source,
        states=[(start_ns, start_ns, 0.0)],
        commands=[command],
        statuses=[
            (start_ns, start_ns, start_ts, "start"),
            (start_ns + 1_000_000_000, start_ns + 1_000_000_000, start_ts + 1.0, "save"),
        ],
        indexed=indexed,
        publish_clock=publish_clock,
    )
    config = _command_config(source, tmp_path / "dataset.h5")

    info = inspect_recording(source, config=config)

    assert info["quality"][0]["valid"] is False
    assert "missing configured joints" in info["quality"][0]["rejection_reasons"][0]
    with pytest.raises(RuntimeError, match="failed dataset validation"):
        run_dataprep(config)


@pytest.mark.parametrize(
    ("indexed", "start_ts", "scaled", "anchor"),
    [
        (True, 1_780_000_000.25, False, "state"),
        (False, 1_780_000_000.25, False, "state"),
        (False, 1_780_000_000.75, True, "action"),
        (True, 1_780_000_000.25, True, "action"),
    ],
    ids=[
        "indexed-direct-25",
        "unindexed-direct-25",
        "unindexed-scaled-75-action",
        "indexed-scaled-25-action",
    ],
)
def test_epoch_held_actions_keep_prior_seed_ties_and_exact_bounds(
    tmp_path: Path, indexed: bool, start_ts: float, scaled: bool, anchor: str
) -> None:
    start_ns = (
        round(start_ts * 1_000_000_000) if scaled else round(Fraction(start_ts) * 1_000_000_000)
    )
    mid_ns, end_ns = start_ns + 500_000_000, start_ns + 1_000_000_000
    source = tmp_path / "held.mcap"
    _write_command_recording(
        source,
        states=[
            (start_ns, start_ns, 0.0),
            (mid_ns, mid_ns, 1.0),
            (end_ns, end_ns, 2.0),
            # Late-arriving stale state 1 ns before save must not displace exact end_ns match.
            (end_ns + 5, end_ns - 1, 99.0),
        ],
        commands=[
            # Out-of-publish-order seeds within the same float ULP: B-1 beats B-2.
            (start_ns + 1, start_ns - 1, 10.0),
            (start_ns + 2, start_ns - 2, 5.0),
            # +1 ns after first frame must not displace seed, then applies at mid_ns.
            (start_ns + 3, start_ns + 1, 20.0),
            # +1 ns after mid_ns must not displace 20.0 at the second fixed-rate slot.
            (mid_ns + 1, mid_ns + 1, 25.0),
            # Exact-tick tie at end_ns preserves log order: 31.0 beats 30.0.
            (end_ns + 1, end_ns, 30.0),
            (end_ns + 2, end_ns, 31.0),
            # +1 ns past save rounds to end_ts in float and must not displace 31.0.
            (end_ns + 3, end_ns + 1, 99.0),
        ],
        statuses=[
            (start_ns, start_ns, start_ts, "start"),
            (end_ns, end_ns, start_ts + 1.0, "save"),
            # Appending an unfinished episode must not affect earlier episode labels.
            (end_ns + 1_000_000_000, end_ns + 1_000_000_000, start_ts + 2.0, "start"),
        ],
        indexed=indexed,
    )
    config = _command_config(source, tmp_path / "dataset.h5", rate_hz=2.0)
    config.recording_schema.sync.anchor = anchor
    info = inspect_recording(source, config=config)
    dataset_path = run_dataprep(config)

    assert len(info["incomplete_episodes"]) == 1
    assert info["quality"][0]["valid"] is True
    assert info["quality"][0]["max_alignment_error_ms"] == 0.0
    with h5py.File(dataset_path, "r") as dataset:
        states = dataset["episodes/episode_000000/observation/state"][:, 0].tolist()
        actions = dataset["episodes/episode_000000/action/action"][:, 0].tolist()
    assert states == [0.0, 1.0, 2.0]
    assert actions == [10.0, 20.0, 31.0]


@pytest.mark.parametrize("indexed", [True, False], ids=["indexed", "unindexed"])
def test_epoch_snapshot_alignment_uses_exact_mcap_ticks(tmp_path: Path, indexed: bool) -> None:
    start_ts, start_ns = 1_780_000_000.25, 1_780_000_000_250_000_000
    statuses: list[tuple[int, int, float, Literal["start", "save", "discard", "init"]]] = [
        (start_ns, start_ns, start_ts, "start"),
        (start_ns + 1_000_000_000, start_ns + 1_000_000_000, start_ts + 1.0, "save"),
    ]
    exact_src = tmp_path / "exact.mcap"
    # Indexed checks stale-first + duplicate exact; unindexed checks exact-first + late stale.
    exact_commands = (
        [
            (start_ns + 2, start_ns, 11.0),
            (start_ns + 3, start_ns + 1, 13.0),
            (start_ns + 4, start_ns + 1, 14.0),
        ]
        if indexed
        else [(start_ns + 2, start_ns + 1, 13.0), (start_ns + 3, start_ns, 11.0)]
    )
    _write_command_recording(
        exact_src,
        states=[(start_ns + 1, start_ns + 1, 4.0)],
        commands=exact_commands,
        statuses=statuses,
        indexed=indexed,
    )
    cfg = _command_config(exact_src, tmp_path / "exact.h5")
    cfg.recording_schema.action["action"].source_kind = "snapshot"
    cfg.recording_schema.sync.tolerance_ms = 0.0
    info = inspect_recording(exact_src, config=cfg)
    with h5py.File(run_dataprep(cfg), "r") as dataset:
        assert dataset["episodes/episode_000000/action/action"][:, 0].tolist() == [13.0]
    assert info["quality"][0]["max_alignment_error_ms"] == 0.0

    # At zero tolerance, a +1 ns snapshot is rejected in strict mode and filled in fill mode.
    miss_src = tmp_path / "miss.mcap"
    _write_command_recording(
        miss_src,
        states=[(start_ns + 1, start_ns + 1, 4.0)],
        commands=[(start_ns, start_ns, 10.0), (start_ns + 2, start_ns + 2, 11.0)],
        statuses=statuses,
        indexed=indexed,
    )
    strict_cfg = _command_config(miss_src, tmp_path / "strict.h5")
    strict_cfg.recording_schema.action["action"].source_kind = "snapshot"
    strict_cfg.recording_schema.sync.tolerance_ms = 0.0
    assert inspect_recording(miss_src, config=strict_cfg)["quality"][0]["valid"] is False
    with pytest.raises(RuntimeError, match="failed dataset validation"):
        run_dataprep(strict_cfg)

    fill_cfg = _command_config(miss_src, tmp_path / "fill.h5")
    fill_cfg.recording_schema.action["action"].source_kind = "snapshot"
    fill_cfg.recording_schema.sync.tolerance_ms = 0.0
    fill_cfg.recording_schema.quality.mode = "fill"
    fill_info = inspect_recording(miss_src, config=fill_cfg)
    with h5py.File(run_dataprep(fill_cfg), "r") as dataset:
        group = dataset["episodes/episode_000000"]
        assert group["action/action"][:, 0].tolist() == [10.0]
        assert group["complementary_info/is_filled"][:, 0].tolist() == [True]
    assert fill_info["quality"][0]["max_alignment_error_ms"] == pytest.approx(1e-6)


@pytest.mark.parametrize(
    ("rate_hz", "states", "commands", "expected", "expected_error_ms"),
    [
        # 30 Hz slot 1 is +33_333_333.333 ns (earlier wins); slot 2 is +66_666_666.667 ns (later wins).
        (
            30.0,
            [(0, 0, 0.0), (33_333_333, 33_333_333, 1.0), (66_666_667, 66_666_667, 2.0)],
            [
                (0, 0, 10.0),
                (33_333_333, 33_333_333, 20.0),
                (33_333_334, 33_333_334, 21.0),
                (66_666_666, 66_666_666, 30.0),
                (66_666_667, 66_666_667, 31.0),
            ],
            [10.0, 20.0, 31.0],
            1e-6 / 3.0,
        ),
        # 1024 Hz slot 1 is +976_562.5 ns: exact midpoint prefers the earlier neighbor even if logged later.
        (
            1024.0,
            [(0, 0, 0.0), (976_563, 976_563, 1.0)],
            [(0, 0, 10.0), (976_563, 976_563, 41.0), (976_564, 976_562, 40.0)],
            [10.0, 40.0],
            5e-7,
        ),
    ],
    ids=["30hz-thirds", "1024hz-midpoint-tie"],
)
def test_fractional_fixed_rate_slots_preserve_sub_ns_distance_and_ties(
    tmp_path: Path,
    rate_hz: float,
    states: list[tuple[int, int, float]],
    commands: list[tuple[int, int, float]],
    expected: list[float],
    expected_error_ms: float,
) -> None:
    start_ts, start_ns = 1_780_000_000.25, 1_780_000_000_250_000_000
    source = tmp_path / "fractional.mcap"
    _write_command_recording(
        source,
        states=[(start_ns + log_o, start_ns + pub_o, val) for log_o, pub_o, val in states],
        commands=[(start_ns + log_o, start_ns + pub_o, val) for log_o, pub_o, val in commands],
        statuses=[
            (start_ns, start_ns, start_ts, "start"),
            (start_ns + 1_000_000_000, start_ns + 1_000_000_000, start_ts + 1.0, "save"),
        ],
    )
    cfg = _command_config(source, tmp_path / "dataset.h5", rate_hz=rate_hz)
    cfg.recording_schema.action["action"].source_kind = "snapshot"
    info = inspect_recording(source, config=cfg)
    with h5py.File(run_dataprep(cfg), "r") as dataset:
        assert dataset["episodes/episode_000000/action/action"][:, 0].tolist() == expected
    assert info["quality"][0]["max_alignment_error_ms"] == pytest.approx(expected_error_ms)


def test_explicit_range_includes_matching_decimal_endpoints(tmp_path: Path) -> None:
    source = tmp_path / "decimal.mcap"
    rows = [
        (ns, ns, float(index)) for index, ns in enumerate((100_000_000, 200_000_000, 300_000_000))
    ]
    _write_command_recording(source, states=rows, commands=rows, statuses=[])
    cfg = _command_config(source, tmp_path / "dataset.h5", rate_hz=10.0)
    cfg.recording_schema.episodes = EpisodeExtractor(extractor="ranges", ranges=[(0.1, 0.3)])

    with h5py.File(run_dataprep(cfg), "r") as dataset:
        group = dataset["episodes/episode_000000"]
        assert group["observation/state"][:, 0].tolist() == [0.0, 1.0, 2.0]
        assert group["action/action"][:, 0].tolist() == [0.0, 1.0, 2.0]


@pytest.mark.parametrize(("at_decimal", "expected"), [(True, 3.0), (False, 2.0)])
def test_explicit_held_anchor_uses_observed_decimal_tick(
    tmp_path: Path, at_decimal: bool, expected: float
) -> None:
    start, tick = 1_780_000_000.3, 1_780_000_000_300_000_000
    # Adjacent ticks bracket the binary float but share its public timestamp.
    prior = int(Fraction(start) * 1_000_000_000)
    observed = tick if at_decimal else prior + 1
    commands = [(prior, 2.0), (prior + 1, 9.0), (tick, 3.0), (tick + 1, 4.0)]
    source = tmp_path / "held.mcap"
    _write_command_recording(
        source,
        states=[(observed, observed, 3.0)],
        commands=[(ns, ns, value) for ns, value in commands],
        statuses=[],
    )
    cfg = _command_config(source, tmp_path / "dataset.h5")
    cfg.recording_schema.episodes = EpisodeExtractor(extractor="ranges", ranges=[(start, start)])
    cfg.recording_schema.sync.anchor = "action"

    with h5py.File(run_dataprep(cfg), "r") as dataset:
        assert dataset["episodes/episode_000000/action/action"][:, 0].tolist() == [expected]


def test_explicit_sub_ns_ranges_preserve_fractional_origin_and_bounds(tmp_path: Path) -> None:
    one_s = 1_000_000_000
    frac_start = 1.00000000025

    # Outside-range exclusion remains strict at sub-ns bounds.
    only_one = tmp_path / "one_row.mcap"
    _write_command_recording(
        only_one, states=[(one_s, one_s, 4.0)], commands=[(one_s, one_s, 7.0)], statuses=[]
    )
    for span in ((frac_start, 2.0), (0.0, 0.99999999975)):
        cfg = _command_config(only_one, tmp_path / "empty.h5")
        cfg.recording_schema.episodes = EpisodeExtractor(extractor="ranges", ranges=[span])
        with pytest.raises(RuntimeError, match="failed dataset validation"):
            run_dataprep(cfg)

    # Fractional range with held anchor: future +0.75 ns command never initializes or displaces seed,
    # while later 30 Hz slots preserve the fractional offset and snapshot distance.
    for indexed in (True, False):
        unseeded = tmp_path / f"unseeded_{indexed}.mcap"
        _write_command_recording(
            unseeded,
            states=[(one_s + 1, one_s + 1, 4.0)],
            commands=[(one_s + 1, one_s + 1, 9.0)],
            statuses=[],
            indexed=indexed,
        )
        cfg = _command_config(unseeded, tmp_path / f"unseeded_{indexed}.h5")
        cfg.recording_schema.episodes = EpisodeExtractor(
            extractor="ranges", ranges=[(frac_start, 2.0)]
        )
        cfg.recording_schema.sync.anchor = "action"
        with pytest.raises(RuntimeError, match="missing configured joints"):
            run_dataprep(cfg)

    seeded = tmp_path / "seeded.mcap"
    slot1_late = one_s + 33_333_334
    _write_command_recording(
        seeded,
        states=[(one_s + 1, one_s + 1, 4.0), (slot1_late, slot1_late, 5.0)],
        commands=[(one_s, one_s, 7.0), (one_s + 1, one_s + 1, 9.0), (slot1_late, slot1_late, 11.0)],
        statuses=[],
    )
    held_cfg = _command_config(seeded, tmp_path / "held.h5", rate_hz=30.0)
    held_cfg.recording_schema.episodes = EpisodeExtractor(
        extractor="ranges", ranges=[(frac_start, 2.0)]
    )
    held_cfg.recording_schema.sync.anchor = "action"
    with h5py.File(run_dataprep(held_cfg), "r") as dataset:
        group = dataset["episodes/episode_000000"]
        assert float(group.attrs["start_ts"]) == frac_start
        assert group["observation/state"][:, 0].tolist() == [4.0, 5.0]
        assert group["action/action"][:, 0].tolist() == [7.0, 9.0]

    # Exact 0 ms tolerance sees the 0.75 ns miss at frac_start: strict rejects, fill trims slot 0.
    held_cfg.recording_schema.sync.tolerance_ms = 0.0
    with pytest.raises(RuntimeError, match="failed dataset validation"):
        run_dataprep(held_cfg)
    held_cfg.recording_schema.quality.mode = "fill"
    with h5py.File(run_dataprep(held_cfg), "r") as dataset:
        group = dataset["episodes/episode_000000"]
        assert group["observation/state"][:, 0].tolist() == [4.0]
        assert group["action/action"][:, 0].tolist() == [9.0]
        assert group["complementary_info/is_filled"][:, 0].tolist() == [True]

    # Switching anchor to the measured snapshot puts the target at one_s + 1, admitting 9.0.
    state_cfg = _command_config(seeded, tmp_path / "state_anchor.h5", rate_hz=1.0)
    state_cfg.recording_schema.episodes = EpisodeExtractor(
        extractor="ranges", ranges=[(frac_start, 2.0)]
    )
    with h5py.File(run_dataprep(state_cfg), "r") as dataset:
        group = dataset["episodes/episode_000000"]
        assert group["observation/state"][:, 0].tolist() == [4.0]
        assert group["action/action"][:, 0].tolist() == [9.0]


def test_delayed_status_publish_time_does_not_shift_episode_bounds(tmp_path: Path) -> None:
    start_ts, start_ns = 1_780_000_000.25, 1_780_000_000_250_000_000
    end_ns = start_ns + 1_000_000_000
    source = tmp_path / "delayed_status.mcap"
    _write_command_recording(
        source,
        states=[
            (start_ns, start_ns, 1.0),
            (end_ns, end_ns, 2.0),
            (end_ns + 10_000_000, end_ns + 10_000_000, 99.0),
        ],
        commands=[
            (start_ns, start_ns, 7.0),
            (end_ns, end_ns, 8.0),
            (end_ns + 120, end_ns + 120, 99.0),
        ],
        statuses=[
            (start_ns + 50_000_000, start_ns + 50_000_000, start_ts, "start"),
            (end_ns + 50_000_000, end_ns + 50_000_000, start_ts + 1.0, "save"),
        ],
    )
    cfg = _command_config(source, tmp_path / "delayed.h5")
    with h5py.File(run_dataprep(cfg), "r") as dataset:
        group = dataset["episodes/episode_000000"]
        assert group["observation/state"][:, 0].tolist() == [1.0, 2.0]
        assert group["action/action"][:, 0].tolist() == [7.0, 8.0]


def test_epoch_timestamps_order_ticks_that_share_one_float() -> None:
    tick = 1_780_000_000_250_000_000
    before, start, after = (_TickTimestamp(tick + offset) for offset in (-1, 0, 1))
    times = [start, after, before]

    assert float(before) == float(after)
    assert max(times) - min(times) == 2e-9
    assert [ts.tick_ns for ts in sorted(times) if ts >= start] == [tick, tick + 1]


def test_extracted_episode_copies_keep_exact_ticks_and_follow_new_bounds(tmp_path: Path) -> None:
    start_ts, start_ns = 1_780_000_000.25, 1_780_000_000_250_000_000
    rows = [
        (start_ns + second * 10**9, start_ns + second * 10**9, float(second)) for second in range(4)
    ]
    # One tick early, this row has the same public float as the episode start.
    early = (start_ns - 1, start_ns - 1, 9.0)
    source = tmp_path / "copies.mcap"
    _write_command_recording(
        source,
        states=[early, *rows],
        commands=rows,
        statuses=[
            (start_ns, start_ns, start_ts, "start"),
            (rows[-1][0], rows[-1][0], start_ts + 3.0, "save"),
        ],
    )
    schema = _command_config(source, tmp_path / "dataset.h5").recording_schema
    streams = {**schema.observation, **schema.action}
    with _open_recording(source) as store:

        def states(selected: Episode) -> list[float]:
            samples = iter_episode_samples(store, selected, streams, schema.sync, schema.quality)
            return [float(sample.observation["state"][0]) for sample in samples]

        [episode] = extract_episodes(store, schema.episodes)
        copied = episode.model_copy(deep=True)
        assert copied == episode
        assert states(copied) == states(episode) == [0.0, 1.0, 2.0, 3.0]
        inner = episode.model_copy(update={"start_ts": start_ts + 1.0, "end_ts": start_ts + 2.0})
        assert states(inner) == [1.0, 2.0]

    # The same session in SQLite has float times and no ticks to compare the episode with.
    with SqliteStore(path=str(tmp_path / "copies.db")) as other:
        for name in ("measured", "commands"):
            for tick, _, value in rows:
                message = JointState(ts=1.0, name=["joint"], position=[value])
                other.stream(name, JointState).append(message, ts=tick / 10**9)
        samples = iter_episode_samples(other, episode, streams, schema.sync, schema.quality)
        actions = [float(sample.observation["action"][0]) for sample in samples]
        assert actions == [0.0, 1.0, 2.0, 3.0]
