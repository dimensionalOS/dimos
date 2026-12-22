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

from collections.abc import Callable
from contextlib import closing
from pathlib import Path
import re
import sqlite3
import struct
import sys
from types import ModuleType
from unittest.mock import patch

from mcap.data_stream import RecordBuilder
from mcap.reader import NonSeekingReader
from mcap.writer import CompressionType, IndexType, Writer
import pytest
from typer.testing import CliRunner

from dimos.memory.cli import summary
from dimos.memory.cli.app import mem_app
from dimos.memory.errors import InvalidDatasetError
from dimos.memory.store.mcap import InvalidMcapError, McapStore, read_summary
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.utils.human import human_bytes


def _summary_output(path: str, *options: str) -> str:
    result = CliRunner().invoke(mem_app, ["summary", path, *options])
    assert result.exit_code == 0, result.output
    # Rich colours the output when CI forces a terminal.
    return re.sub(r"\x1b\[[0-9;]*m", "", result.output)


def _summary_rows(path: str, *options: str) -> dict[str, dict[str, str]]:
    """Run ``mem summary`` and return each table row as column name -> cell."""
    lines = _summary_output(path, *options).splitlines()
    header, *rows = (
        [cell.strip() for cell in re.split("[┃│]", line)[1:-1]]
        for line in lines
        if re.search("[┃│]", line)
    )
    return {row[0]: dict(zip(header, row, strict=True)) for row in rows}


def _write_db(path: Path) -> None:
    with SqliteStore(path=str(path)) as store:
        imu = store.stream("imu", Imu)
        imu.append(Imu(ts=1.0), ts=1.0, pose=(1, 2, 3))
        imu.append(Imu(ts=2.0), ts=2.0)


def _write_mcap(
    path: Path,
    reports: tuple[str, ...] = (),
    *,
    compression: CompressionType = CompressionType.ZSTD,
) -> None:
    with path.open("wb") as output:
        writer = Writer(output, compression=compression)
        writer.start(profile="dimos")
        imu = writer.register_channel(
            topic="imu",
            message_encoding="lcm",
            schema_id=0,
            metadata={"dimos.payload_type": "dimos.msgs.sensor_msgs.Imu.Imu"},
        )
        for ts in (1, 2):
            writer.add_message(
                channel_id=imu,
                log_time=ts * 10**9,
                publish_time=ts * 10**9,
                data=Imu(ts=float(ts)).lcm_encode(),
            )
        for dropped in reports:
            writer.add_metadata("dimos.recorder", {"dropped": dropped})
        writer.finish()


@pytest.mark.parametrize(
    ("reports", "expected"),
    [
        ((), None),
        (("0",), 0),
        (("4",), 4),
        (("-1",), None),
        ((str(2**64),), None),
        (("1", "2"), None),
    ],
)
def test_recorder_drops(tmp_path: Path, reports: tuple[str, ...], expected: int | None) -> None:
    path = tmp_path / "memory.mcap"
    _write_mcap(path, reports)
    with McapStore(path=str(path)) as store:
        assert store.recorder_drops == expected


def test_truncated_recorder_count(tmp_path: Path) -> None:
    path = tmp_path / "memory.mcap"
    _write_mcap(path, ("4",))
    # The length now promises two digits, but only one is present in the record.
    data = bytearray(path.read_bytes())
    data[data.index(b"dropped") + len(b"dropped")] = 2
    path.write_bytes(data)
    with McapStore(path=str(path)) as store:
        assert store.recorder_drops is None


def test_unseekable_recorder_count(tmp_path: Path) -> None:
    path = tmp_path / "memory.mcap"
    _write_mcap(path, ("4",))
    index = read_summary(str(path))[0].metadata_indexes[0]
    data = bytearray(path.read_bytes())
    # Set the high bit of the unsigned metadata offset, beyond the signed seek range.
    start = data.index(struct.pack("<QQ", index.offset, index.length))
    data[start + 7] |= 0x80
    path.write_bytes(data)
    with McapStore(path=str(path)) as store:
        assert store.recorder_drops is None
        assert store.stream("imu").count() == 2


def _timing_rows(path: Path) -> dict[str, list[str]]:
    before = path.read_bytes()
    table = summary._timing_table(path)
    assert path.read_bytes() == before
    assert list(path.parent.iterdir()) == [path]
    return {
        str(name): list(map(str, cells))
        for name, *cells in zip(*(column.cells for column in table.columns), strict=True)
    }


def test_timing_same_rate_different_pauses(tmp_path: Path) -> None:
    path = tmp_path / "run #1.db"
    with SqliteStore(path=path) as store:
        for name, times in (("even", (10, 11, 12, 13, 14)), ("late", (10, 13.5, 12.5, 10.5, 14))):
            stream = store.stream(name, int)
            for ts in times:
                stream.append(1, ts=ts)
        store.stream("origin", int).append(1, ts=8.5)
        store.stream("empty", int)
        repeated = store.stream("same", int)
        repeated.append(1, ts=11)
        repeated.append(2, ts=11)

    rows = _timing_rows(path)
    assert rows["even"] == ["ts", "5", "1.0", "1", "1.5", "2.5"]
    assert rows["late"] == ["ts", "5", "1.0", "2", "2", "4"]
    assert rows["empty"][-3:] == rows["origin"][-3:] == ["—"] * 3
    assert rows["same"][-3:] == ["0", "2.5", "2.5"]


@pytest.mark.parametrize("indexed", [True, False])
def test_timing_mcap_clocks(tmp_path: Path, indexed: bool) -> None:
    path = tmp_path / "mixed.mcap"
    epoch = 1_800_000_000_000_000_000
    with path.open("wb") as output:
        writer = Writer(
            output,
            index_types=IndexType.ALL if indexed else IndexType.NONE,
            repeat_channels=indexed,
            repeat_schemas=False,  # The index can omit schemas declared in the data.
            use_statistics=indexed,
            use_summary_offsets=indexed,
        )
        writer.start(profile="dimos")
        imu = writer.register_channel(
            "imu",
            "lcm",
            0,
            {"dimos.observation_time": "publish_time", "lcm_type": "sensor_msgs.Imu"},
        )
        raw = writer.register_channel("/events/raw", "raw", 0)
        for log, ts in enumerate((8, 6, 9), start=10):
            writer.add_message(imu, epoch + log, b"not an encoded Imu", epoch + ts)
        for log in (7, 4):
            writer.add_message(raw, epoch + log, b"raw", 0)
        pose = writer.register_schema("pose", "raw", b"position")
        for topic, clock in (("/arm/left_pose", "log_time"), ("/arm_left/pose", "publish_time")):
            channel = writer.register_channel(topic, "raw", pose, {"dimos.observation_time": clock})
            writer.add_message(channel, epoch + 8, b"sample", epoch + 8)
        writer.finish()

    rows = _timing_rows(path)
    assert rows["imu"][0] == "publish_time"
    assert rows["imu"][-3:] == ["0.000000002", "0.000000002", "0.000000004"]
    assert rows["events_raw"][0] == "log_time"
    assert rows["events_raw"][-3:] == ["0.000000003", "0", "0.000000003"]
    assert rows["arm__left_pose"][:2] == ["log_time", "1"]
    assert rows["arm_left__pose"][:2] == ["publish_time", "1"]


@pytest.mark.parametrize(
    "damage",
    [
        "summary_clock",
        "summary_id",
        "message_id",
        "summary_schema",
        "summary_schema_id",
        "short_message",
    ],
)
def test_timing_rejects_damage_with_correct_count(tmp_path: Path, damage: str) -> None:
    path = tmp_path / "damaged.mcap"
    clock_key = "dimos.observation_time"
    with path.open("wb") as output:
        writer = Writer(output, compression=CompressionType.NONE, enable_crcs=False)
        writer.start()
        schema = writer.register_schema("pose", "raw", b"position")
        metadata = {clock_key: "publish_time"}
        channel = writer.register_channel("odom", "raw", schema, metadata)
        if damage == "message_id":
            other_channel = writer.register_channel("odom", "raw", schema, metadata)
            writer.add_message(other_channel, 9 * 10**9, b"sample", 0)
        for publish, log in enumerate((10, 11, 20), start=1):
            writer.add_message(channel, log * 10**9, b"sample", publish * 10**9)
        finish: Callable[[], None] = writer.finish
        finish()

    data = bytearray(path.read_bytes())
    if damage == "summary_clock":
        # Only the summary would report a 9 s gap instead of 1 s.
        assert data.count(clock_key.encode()) == 2
        data[data.rindex(clock_key.encode())] ^= 1
    elif damage == "summary_id":
        # The topic and clock still match, but the summary names a different channel ID.
        definition = struct.pack("<HHI4s", channel, schema, 4, b"odom")
        assert data.count(definition) == 2
        data[data.rindex(definition)] += 1
    elif damage == "message_id":
        # Moving a sample between IDs of one topic preserves even the per-topic count.
        middle = struct.pack("<HIQQ", channel, 0, 11 * 10**9, 2 * 10**9) + b"sample"
        struct.pack_into("<H", data, data.index(middle), other_channel)
    elif damage == "summary_schema":
        # Keep the schema ID and change only the indexed definition.
        assert data.count(b"position") == 2
        data[data.rindex(b"position")] ^= 1
    elif damage == "summary_schema_id":
        # Change only the indexed schema ID, leaving both channel records intact.
        assert _timing_rows(path)["odom"][-3:] == ["1", "0", "1"]
        definition = struct.pack("<HI4s", schema, 4, b"pose")
        assert data.count(definition) == 2
        data[data.rindex(definition)] += 1
    else:
        # The last message asks for one more byte than remains in the chunk.
        body = struct.pack("<HIQQ", channel, 0, 20 * 10**9, 3 * 10**9) + b"sample"
        length_offset = data.index(struct.pack("<Q", len(body)) + body)
        data[length_offset] += 1
    path.write_bytes(data)
    with pytest.raises(InvalidMcapError) as error:
        summary._timing_table(path)
    assert str(path) in str(error.value)


@pytest.mark.parametrize(
    ("compression", "cause"),
    [(CompressionType.ZSTD, "ZstdError"), (CompressionType.LZ4, "RuntimeError")],
)
def test_timing_damaged_chunk(tmp_path: Path, compression: CompressionType, cause: str) -> None:
    path = tmp_path / "damaged.mcap"
    _write_mcap(path, compression=compression)
    chunk = read_summary(str(path))[0].chunk_indexes[0]
    # Damage only the first byte of the compressed frame, leaving the index intact.
    data = bytearray(path.read_bytes())
    data[chunk.chunk_start_offset + chunk.chunk_length - chunk.compressed_size] ^= 1
    path.write_bytes(data)
    with pytest.raises(InvalidMcapError) as error:
        summary._timing_table(path)
    assert str(path) in str(error.value)
    assert type(error.value.__cause__).__name__ == cause


def test_timing_rejects_skipped_message_without_crc(tmp_path: Path) -> None:
    path = tmp_path / "skipped.mcap"
    with path.open("wb") as output:
        writer = Writer(output, use_chunking=False, enable_crcs=False, enable_data_crcs=False)
        writer.start()
        odom = writer.register_channel("odom", "raw", 0)
        for second in (1, 2, 3):
            writer.add_message(odom, second * 10**9, b"", 0)
        finish_recording: Callable[[], None] = writer.finish
        finish_recording()

    # An unknown opcode silently skips the middle sample, doubling the apparent gap.
    with path.open("rb") as source:
        messages = [message for _, _, message in NonSeekingReader(source).iter_messages()]
    middle = RecordBuilder()
    messages[1].write(middle)
    middle_record_bytes: Callable[[], bytes] = middle.end
    data = bytearray(path.read_bytes())
    data[data.index(middle_record_bytes())] ^= 0x80
    path.write_bytes(data)
    with pytest.raises(InvalidMcapError, match="scanned 2, expected 3") as error:
        summary._timing_table(path)
    assert str(path) in str(error.value)


@pytest.mark.parametrize("failure", [ValueError("invalid length"), OverflowError(), MemoryError()])
def test_timing_invalid_length(tmp_path: Path, failure: Exception) -> None:
    path = tmp_path / "damaged.mcap"
    _write_mcap(path)
    # Simulate the reader's length failures without requesting a large allocation.
    with (
        patch("mcap.stream_reader.get_chunk_data_stream", side_effect=failure),
        pytest.raises(InvalidMcapError, match="Cannot read timing") as error,
    ):
        summary._timing_table(path)
    assert error.value.__cause__ is failure
    assert (str(failure) or type(failure).__name__) in str(error.value)


def test_timing_rejects_unmapped_messages(tmp_path: Path) -> None:
    path = tmp_path / "incomplete.mcap"
    with path.open("wb") as output:
        writer = Writer(output, repeat_channels=False)
        writer.start()
        writer.add_message(writer.register_channel("events", "raw", 0), 1, b"", 1)
        writer.finish()
    with pytest.raises(InvalidDatasetError, match="events"):
        summary._timing_table(path)


def test_timing_rejects_conflicting_channels(tmp_path: Path) -> None:
    path = tmp_path / "conflict.mcap"
    with path.open("wb") as output:
        writer = Writer(output)
        writer.start()
        for clock in ("publish_time", "log_time"):
            channel = writer.register_channel("odom", "raw", 0, {"dimos.observation_time": clock})
            writer.add_message(channel, 1, b"", 1)
        finish_recording: Callable[[], None] = writer.finish
        finish_recording()
    with pytest.raises(InvalidDatasetError, match="conflicting channel definitions"):
        summary._timing_table(path)


def test_timing_rejects_non_text_stream_name(tmp_path: Path) -> None:
    path = tmp_path / "names.db"
    _write_db(path)
    with closing(sqlite3.connect(path)) as conn, conn:
        conn.execute("INSERT INTO _streams (name, config) VALUES (NULL, '{}')")
    with pytest.raises(InvalidDatasetError, match="stream name"):
        summary._timing_table(path)


def test_timing_requires_closed_local_file(tmp_path: Path) -> None:
    path = tmp_path / "active.db"
    with pytest.raises(InvalidDatasetError, match="local"):
        summary._timing_table(path)
    with SqliteStore(path=path) as store:
        store.stream("imu", int).append(1, ts=1)
        with pytest.raises(InvalidDatasetError, match="WAL"):
            summary._timing_table(path)


@pytest.mark.parametrize(
    ("name", "write", "poses"),
    [("memory.db", _write_db, "1"), ("recording.mcap", _write_mcap, "—")],
    ids=["db", "mcap"],
)
def test_summary_table(tmp_path, name, write, poses):
    path = tmp_path / name
    write(path)

    row = _summary_rows(str(path))["imu"]

    assert row["Type"] == "sensor_msgs.Imu"
    assert row["Items"] == "2"
    assert row["Hz"] == "1.0"
    assert row["Poses"] == poses
    assert row["Size"] == human_bytes(2 * len(Imu(ts=1.0).lcm_encode()))


def test_summary_recorder_drops_and_timing(tmp_path: Path) -> None:
    path = tmp_path / "recording.mcap"
    _write_mcap(path, ("4",))
    assert "Recorder dropped 4 messages" in _summary_output(str(path))

    timing = _summary_rows(str(path), "--timing")["imu"]
    assert timing["Clock"] == "log_time"
    assert timing["Gap (s)"] == "1"


def test_summary_skips_a_stream_whose_type_is_not_installed(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # A type of another package, as LatLon of dimos-contracts is for an install of core alone.
    fix = type("Fix", (), {"__module__": "another_package"})
    package = ModuleType("another_package")
    package.__dict__["Fix"] = fix
    monkeypatch.setitem(sys.modules, "another_package", package)
    path = tmp_path / "memory.db"
    _write_db(path)
    with SqliteStore(path=str(path)) as store:
        store.stream("gps", fix).append(fix(), ts=1.0)
    monkeypatch.delitem(sys.modules, "another_package")

    result = CliRunner().invoke(mem_app, ["summary", str(path)])

    assert result.exit_code == 0, result.output
    assert "sensor_msgs.Imu" in result.output
    assert "skip gps: payload type unavailable (No module named 'another_package')" in result.output
