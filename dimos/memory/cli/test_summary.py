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
from pathlib import Path
import re

from mcap.writer import Writer
import pytest
from typer.testing import CliRunner

from dimos.memory.cli.app import mem_app
from dimos.memory.codecs.lcm import LcmCodec
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.utils.human import human_bytes


def _summary(path: Path, *options: str) -> str:
    result = CliRunner().invoke(mem_app, ["summary", str(path), *options])
    assert result.exit_code == 0, result.output
    # Rich colours the output when CI forces a terminal.
    return re.sub(r"\x1b\[[0-9;]*m", "", result.output)


def _summary_rows(output: str) -> dict[str, dict[str, str]]:
    """Return each table row as column name -> cell."""
    header, *rows = (
        [cell.strip() for cell in re.split("[┃│]", line)[1:-1]]
        for line in output.splitlines()
        if re.search("[┃│]", line)
    )
    return {row[0]: dict(zip(header, row, strict=True)) for row in rows}


def _write_db(path: Path) -> None:
    with SqliteStore(path=str(path)) as store:
        imu = store.stream("imu", Imu)
        imu.append(Imu(ts=1.0), ts=1.0, pose=(1, 2, 3))
        imu.append(Imu(ts=2.0), ts=2.0)


def _write_mcap(path: Path, reports: tuple[str, ...] = ()) -> None:
    with path.open("wb") as output:
        writer = Writer(output)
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
    ("name", "write", "poses"),
    [("memory.db", _write_db, "1"), ("recording.mcap", _write_mcap, "—")],
    ids=["db", "mcap"],
)
def test_summary_table(
    tmp_path: Path,
    name: str,
    write: Callable[[Path], None],
    poses: str,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # Rich wraps the header and truncates the type name at 80 columns.
    monkeypatch.setenv("COLUMNS", "120")
    path = tmp_path / name
    write(path)

    output = _summary(path)
    assert "Recorder dropped" not in output
    row = _summary_rows(output)["imu"]

    assert row["Type"] == "sensor_msgs.Imu"
    assert row["Items"] == "2"
    assert row["Hz"] == "1.0"
    assert row["Poses"] == poses
    assert row["Size"] == human_bytes(2 * len(Imu(ts=1.0).lcm_encode()))
    assert "Gap (s)" not in row


@pytest.mark.parametrize("dropped", [0, 4])
def test_summary_reports_recorder_drops(tmp_path: Path, dropped: int) -> None:
    path = tmp_path / "memory.mcap"
    _write_mcap(path, (str(dropped),))

    output = _summary(path)
    assert f"Recorder dropped {dropped} messages" in output.splitlines()


@pytest.mark.parametrize("reports", [("-1",), (str(2**64),), ("1", "2")])
def test_summary_ignores_invalid_drop_reports(tmp_path: Path, reports: tuple[str, ...]) -> None:
    path = tmp_path / "memory.mcap"
    _write_mcap(path, reports)

    output = _summary(path)
    assert "Recorder dropped" not in output
    assert "imu" in output


def test_summary_ignores_a_truncated_drop_count(tmp_path: Path) -> None:
    path = tmp_path / "memory.mcap"
    _write_mcap(path, ("4",))
    # Make the value's length prefix promise two digits when the record has only one.
    data = bytearray(path.read_bytes())
    data[data.index(b"dropped") + len(b"dropped")] = 2
    path.write_bytes(data)

    assert "Recorder dropped" not in _summary(path)


def _timing(path: Path, monkeypatch: pytest.MonkeyPatch) -> dict[str, dict[str, str]]:
    def fail_decode(codec: LcmCodec, data: bytes) -> None:
        pytest.fail("timing decoded a payload")

    monkeypatch.setattr(LcmCodec, "decode", fail_decode)
    before = path.read_bytes()
    rows = _summary_rows(_summary(path, "--timing"))
    assert path.read_bytes() == before
    assert list(path.parent.iterdir()) == [path]
    return rows


def _gap(row: dict[str, str]) -> tuple[str, str, str]:
    return row["Gap (s)"], row["Start (s)"], row["End (s)"]


@pytest.mark.parametrize(
    ("times", "expected"),
    [
        ([10, 11, 12, 13, 14], ("1", "1.5", "2.5")),
        ([12.5, 10, 13.5, 10.5, 14], ("2", "2", "4")),
    ],
)
def test_timing_same_rate_different_pauses(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    times: list[float],
    expected: tuple[str, str, str],
) -> None:
    path = tmp_path / "run #1.db"
    with SqliteStore(path=path) as store:
        imu = store.stream("imu", Imu, eager_blobs=True)
        for ts in times:
            imu.append(Imu(ts=ts), ts=ts)
        store.stream("origin", int).append(1, ts=8.5)
        store.stream("empty", int)
        repeated = store.stream("same", int)
        repeated.append(1, ts=11.0)
        repeated.append(2, ts=11.0)

    rows = _timing(path, monkeypatch)
    assert rows["imu"]["Clock"] == "ts"
    assert rows["imu"]["Hz"] == "1.0"
    assert _gap(rows["imu"]) == expected
    assert _gap(rows["origin"]) == _gap(rows["empty"]) == ("—", "—", "—")
    assert _gap(rows["same"]) == ("0", "2.5", "2.5")


def test_timing_uses_each_mcap_clock(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path = tmp_path / "mixed.mcap"
    with path.open("wb") as output:
        writer = Writer(output)
        writer.start(profile="dimos")
        imu = writer.register_channel(
            topic="imu",
            message_encoding="lcm",
            schema_id=0,
            metadata={
                "dimos.payload_type": "dimos.msgs.sensor_msgs.Imu.Imu",
                "dimos.observation_time": "publish_time",
            },
        )
        raw = writer.register_channel(topic="/events/raw", message_encoding="raw", schema_id=0)
        for log, ts in enumerate((8, 6, 9), start=10):
            writer.add_message(imu, log * 10**9, Imu(ts=ts).lcm_encode(), ts * 10**9)
        for log in (7, 4):
            writer.add_message(raw, log * 10**9, b"raw", 0)
        writer.finish()

    rows = _timing(path, monkeypatch)
    assert rows["imu"]["Clock"] == "publish_time"
    assert _gap(rows["imu"]) == ("2", "2", "4")
    assert rows["events_raw"]["Clock"] == "log_time"
    assert _gap(rows["events_raw"]) == ("3", "0", "3")


@pytest.mark.parametrize(
    ("repeat_channels", "port"), [(False, "wrist"), (True, "arm_imu")], ids=["omitted", "ambiguous"]
)
def test_timing_rejects_unmapped_mcap_messages(
    tmp_path: Path, repeat_channels: bool, port: str
) -> None:
    path = tmp_path / "incomplete.mcap"
    topic = "dimos/arm/imu/sensor_msgs.Imu"
    with path.open("wb") as output:
        writer = Writer(output, repeat_channels=repeat_channels)
        writer.start(profile="dimos")
        # Without repeated channels the summary has no topics. Otherwise both arm
        # ports fold to arm_imu and the readable body stream would get a false origin.
        for ts, name in enumerate((topic, f"dimos/{port}/sensor_msgs.Imu", "body"), start=1):
            channel = writer.register_channel(name, "lcm", 0)
            writer.add_message(channel, ts * 10**9, Imu(ts=ts).lcm_encode(), ts * 10**9)
        writer.finish()

    result = CliRunner().invoke(mem_app, ["summary", str(path), "--timing"])
    assert result.exit_code == 2, result.output
    assert "Cannot report timing" in result.output
    assert topic in result.output
    assert "Gap (s)" not in result.output


def test_timing_accepts_empty_mcap(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path = tmp_path / "empty.mcap"
    with path.open("wb") as output:
        writer = Writer(output)
        writer.start(profile="dimos")
        writer.finish()

    assert _timing(path, monkeypatch) == {}


def test_timing_rejects_outstanding_wal(tmp_path: Path) -> None:
    path = tmp_path / "active.db"
    with SqliteStore(path=path) as store:
        store.stream("imu", int).append(1, ts=1.0)
        result = CliRunner().invoke(mem_app, ["summary", str(path), "--timing"])
    assert result.exit_code == 2
    assert "WAL" in result.output


def test_timing_requires_local_file(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr("dimos.memory.cli.dataset.resolve_dataset", pytest.fail)
    result = CliRunner().invoke(mem_app, ["summary", "missing.db", "--timing"])
    assert result.exit_code == 2
    assert "local" in result.output
