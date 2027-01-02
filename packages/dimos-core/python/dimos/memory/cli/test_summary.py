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

from pathlib import Path
import re
import sys
from types import ModuleType

from mcap.writer import Writer
import pytest
from typer import unstyle
from typer.testing import CliRunner

from dimos.memory.cli.app import mem_app
from dimos.memory.cli.dataset import RECORDING_FORMATS, open_store
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.type.timing import RECEPTION_TS_TAG, RecordingTiming, StreamTiming
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.utils.human import human_bytes


def _summary_rows(path: str) -> dict[str, dict[str, str]]:
    """Run ``mem summary`` and return each table row as column name -> cell."""
    result = CliRunner().invoke(mem_app, ["summary", path])
    assert result.exit_code == 0, result.output
    return _table_rows(result.output)


def _table_rows(output: str) -> dict[str, dict[str, str]]:
    # Rich colours the output when CI forces a terminal.
    lines = re.sub(r"\x1b\[[0-9;]*m", "", output).splitlines()
    header, *rows = (
        [cell.strip() for cell in re.split("[┃│]", line)[1:-1]]
        for line in lines
        if re.search("[┃│]", line)
    )
    return {row[0]: dict(zip(header, row, strict=True)) for row in rows}


def _write_db(path: Path) -> None:
    with SqliteStore(path=str(path)) as store:
        imu = store.stream("imu", Imu)
        imu.append(Imu(ts=1.0), ts=1.0, pose=(1, 2, 3), tags={RECEPTION_TS_TAG: 1.0})
        imu.append(Imu(ts=2.0), ts=2.0, tags={RECEPTION_TS_TAG: 2.0})


def _write_mcap(path: Path) -> None:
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
        writer.finish()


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


@pytest.mark.parametrize("suffix", RECORDING_FORMATS)
def test_every_format_reports_the_same_timing(tmp_path: Path, suffix: str) -> None:
    path = tmp_path / f"recording{suffix}"
    {".db": _write_db, ".mcap": _write_mcap}[suffix](path)

    with open_store(path) as store:
        timing = store.timing()

    assert timing == RecordingTiming(
        streams={"imu": StreamTiming(largest_gap=1.0, span=(1.0, 2.0))}, recorder_drops=None
    )


@pytest.mark.parametrize("drops", ["0", "4", None])
def test_timing_adds_columns_to_the_summary(tmp_path: Path, drops: str | None) -> None:
    path = tmp_path / "timing.mcap"
    with path.open("wb") as output:
        writer = Writer(output)
        writer.start()
        source_time = {"dimos.observation_time": "publish_time"}
        lidar = writer.register_channel("rt/lidar", "raw", 0, metadata=source_time)
        camera = writer.register_channel("camera", "raw", 0)
        writer.register_channel("idle", "raw", 0)
        epoch = 1_800_000_000 * 10**9
        for arrival, stamp in enumerate((0, 8, 5)):
            log_time = epoch + arrival * 10**9
            writer.add_message(lidar, log_time, b"", epoch + stamp * 10**6)
        writer.add_message(camera, epoch + 10**9 // 2, b"", epoch)
        if drops is not None:
            writer.add_metadata("dimos.recorder", {"dropped": drops})
        writer.finish()
    plain = _summary_rows(str(path))

    result = CliRunner().invoke(mem_app, ["summary", str(path), "--timing"])

    assert result.exit_code == 0, result.output
    rows = _table_rows(result.output)
    added = {name: list(row.values())[-3:] for name, row in rows.items()}
    assert added == {
        "lidar": ["0.005s", "0.000s", "0.000s"],
        "camera": ["—", "0.500s", "1.500s"],
        "idle": ["—", "—", "—"],
        "total": ["", "", ""],
    }
    assert {name: dict(list(row.items())[:-3]) for name, row in rows.items()} == plain
    assert f"Recorder queue drops: {drops or 'unrecorded'}" in result.output


def test_timing_keeps_stream_names_whole_in_a_terminal(tmp_path: Path) -> None:
    path = tmp_path / "memory.db"
    name = "realsense_depth_camera_info"
    with SqliteStore(path=str(path)) as store:
        for ts in (1.0, 2.0):
            store.stream(name, Imu).append(Imu(ts=ts), ts=ts, tags={RECEPTION_TS_TAG: ts})
    terminal = {"COLUMNS": "120", "FORCE_COLOR": "1", "TERM": "xterm-256color"}

    result = CliRunner().invoke(mem_app, ["summary", str(path), "--timing"], env=terminal)

    row = next(line for line in unstyle(result.output).splitlines() if name in line)
    cells = [cell.strip() for cell in row.strip("│").split("│")]
    assert cells[-3:] == ["1.000s", "0.000s", "0.000s"]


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
