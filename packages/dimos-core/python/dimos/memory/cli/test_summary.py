# Copyright 2026-2027 Dimensional Inc.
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
from typer.testing import CliRunner

from dimos.memory.cli.app import mem_app
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.utils.human import human_bytes


def _summary_rows(path: str) -> dict[str, dict[str, str]]:
    """Run ``mem summary`` and return each table row as column name -> cell."""
    result = CliRunner().invoke(mem_app, ["summary", path])
    assert result.exit_code == 0, result.output
    # Rich colours the output when CI forces a terminal.
    lines = re.sub(r"\x1b\[[0-9;]*m", "", result.output).splitlines()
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
