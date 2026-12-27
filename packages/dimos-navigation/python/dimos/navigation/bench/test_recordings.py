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


from dataclasses import asdict
import json
from pathlib import Path
import subprocess

import numpy as np
import pytest
from typer.testing import CliRunner

from dimos.navigation.bench.cli import app
from dimos.navigation.bench.recording_report import Route, direction, measure, write
from dimos.navigation.bench.recordings import checkout


def test_close_is_measured_along_the_whole_segment_and_strictly_under_15_cm() -> None:
    path = np.array([[0, 0], [0, 0], [3, 0]], dtype=float)
    cells = np.array([[1, 0.15, 5, 6], [2.4, -0.12, 10, 9]])

    assert measure(path, path[-1], cells) == Route("close", 0.12, cells[1].tolist(), 0)
    assert measure(path, path[-1], cells[:1]).outcome == "clear"
    assert measure(path, path[-1], cells[:0]).outcome == "no evidence"
    path[1, 0] = np.nan
    with pytest.raises(ValueError, match="Non-finite"):
        measure(path, path[-1], cells)


def test_refusing_or_relocating_a_goal_never_earns_a_safety_gain() -> None:
    path = np.array([[0, 0], [2, 0]], dtype=float)
    cells = np.array([[1, 0.1, 7, 8]])
    close = measure(path, path[-1], cells)
    for short in (path[:0], path * 0.2):
        missed = measure(short, path[-1], cells)
        assert direction(close, missed) == "lost"
        assert direction(missed, close) == "gained"
        assert direction(missed, missed) == ""


def test_a_tie_still_reports_both_directions_and_separates_lost_goals(tmp_path: Path) -> None:
    close, clear, missing = Route("close"), Route("clear"), Route("no route")
    rows = [
        dict(recording="hall", base=asdict(a), new=asdict(b), change=direction(a, b))
        for a, b in ((close, clear), (clear, close), (close, missing), (clear, clear))
    ]
    page = tmp_path / "report.html"
    title = write(page, ("main", "<test>"), rows, [], {"hall": 2})

    assert title == "No difference | 1 to 1 close in 3 paired routes"
    assert "&lt;test&gt;" in page.read_text()
    total = json.loads(page.with_suffix(".json").read_text())["total"]
    assert total["worse"] == total["better"] == total["lost"] == 1


def test_a_failed_comparison_leaves_the_dirty_checkout_in_place(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    subprocess.run(["git", "init", "-q", "-b", "main"], check=True)
    path = tmp_path / "planner"
    path.write_text("old")
    subprocess.run(["git", "add", "planner"], check=True)
    subprocess.run(
        [
            "git",
            "-c",
            "user.name=Test",
            "-c",
            "user.email=test@example.org",
            "commit",
            "-qm",
            "test",
        ],
        check=True,
    )
    path.write_text("new")
    folder = tmp_path / "baseline"
    with checkout(None, tmp_path / "unused") as (root, label):
        assert (root / "planner").read_text() == "new"
        assert "dirty" in label
        with pytest.raises(ValueError, match="replay"):
            with checkout("main", folder) as (base, _):
                assert (base / "planner").read_text() == "old"
                raise ValueError("replay")
    assert not folder.exists()
    assert path.read_text() == "new"


def test_recordings_needs_local_files_but_no_simulator(tmp_path: Path, uninstall) -> None:
    uninstall("dimos-simulation", "dimos.simulation.scenes.procedural")
    result = CliRunner().invoke(app, ["recordings", str(tmp_path), "--no-open"])
    assert result.exit_code == 2
    assert "Expected local Go2 .db files" in result.output
