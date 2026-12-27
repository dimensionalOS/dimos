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


from collections import Counter
from dataclasses import asdict
from io import BytesIO
import json
from pathlib import Path
import re
import subprocess
from zlib import crc32

import numpy as np
import pytest
from typer.testing import CliRunner

from dimos.navigation.bench.cli import app
from dimos.navigation.bench.recording_report import (
    Route,
    direction,
    headline,
    measure,
    places,
    score,
    write,
)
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
        dict(
            recording="hall",
            base=asdict(a),
            new=asdict(b),
            change=direction(a, b),
            shifts=["worse", "better", ""],
        )
        for a, b in ((close, clear), (clear, close), (close, missing), (clear, clear))
    ]
    page = tmp_path / "report.html"
    cards = [
        dict(**row, rank=0, scan=i, time=2, ahead=4, maps=["", ""], times=[(2, i, 4)])
        for i, row in enumerate(rows)
        if row["change"]
    ]
    title = write(page, ("main", "<test>"), rows, cards, {"hall": 2})

    assert title == "1 route now passes within 15 cm of something solid at 1 place."
    assert "&lt;test&gt;" in page.read_text()
    assert "4, 0, 0" in page.read_text()
    assert "0, 4, 0" in page.read_text()
    visible = re.sub("<[^>]*>", " ", page.read_text().lower().split("<header")[-1])
    assert not re.search(r"\b(baseline|off target|paired|columns)\b", visible)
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
    nested = tmp_path / "nested"
    nested.mkdir()
    monkeypatch.chdir(nested)
    folder = tmp_path / "baseline"
    with checkout(None, tmp_path / "unused") as (root, label):
        assert (root / "planner").read_text() == "new"
        assert "dirty" in label
        with pytest.raises(KeyboardInterrupt):
            with checkout("main", folder) as (base, _):
                assert (base / "planner").read_text() == "old"
                assert not (base / ".git").exists()
                assert str(base) not in subprocess.check_output(
                    ["git", "worktree", "list"], text=True
                )
                raise KeyboardInterrupt
    assert not base.exists()
    assert path.read_text() == "new"


def test_recordings_needs_local_files_but_no_simulator(tmp_path: Path, uninstall) -> None:
    uninstall("dimos-simulation", "dimos.simulation.scenes.procedural")
    result = CliRunner().invoke(app, ["recordings", str(tmp_path), "--no-open"])
    assert result.exit_code == 2
    assert "Expected local Go2 .db files" in result.output


def test_new_near_misses_and_lost_destinations_take_priority() -> None:
    spots = Counter(worse=3, lost=1)
    changes = Counter(worse=52, better=138, lost=47, gained=77)
    assert headline(changes, spots, True).startswith("52 routes now pass")
    changes["worse"] = 0
    assert headline(changes, spots, True).startswith(
        "No new near misses. 47 trips can no longer reach"
    )
    changes["lost"] = 0
    assert "Safer" in headline(changes, spots, True)
    assert "No difference" not in headline(Counter(gained=1), spots, True)
    assert "No difference" not in headline(Counter(), spots, True)
    assert headline(Counter(), spots, False) == "No difference."


def test_each_place_stays_near_the_worst_example_in_its_recording() -> None:
    def miss(x: float, gap: float, scan: int, recording: str = "hall") -> dict:
        return dict(
            change="worse",
            recording=recording,
            scan=scan,
            time=scan / 10,
            ahead=4,
            new=dict(column=[x, 0, 9, 10], clearance=gap),
            goal=[0, 0],
        )

    rows = [
        miss(0.5, 0.08, 15),
        miss(0, 0.01, 25),
        miss(0.8, 0.12, 35),
        miss(0.2, 0.06, 20, "shop"),
    ]
    groups = places(rows)
    assert groups == places(list(reversed(rows)))
    assert [g["scan"] for g in groups] == [25, 20, 35]
    assert groups[0]["times"] == [(1.5, 15, 4), (2.5, 25, 4)]


def test_group_failed_trips_by_destination_not_by_obstacle() -> None:
    rows = [
        dict(
            change="lost",
            recording="hall",
            scan=i,
            time=1.0,
            ahead=8,
            new=dict(error=error),
            goal=[x, 1],
        )
        for i, (x, error) in enumerate([(0, 1.2), (0.1, None), (2, 1), (2.2, 2)])
    ]
    assert [g["scan"] for g in places(rows)] == [1, 3]


def test_map_shift_leaves_the_unshifted_map_intact() -> None:
    from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
    from dimos.navigation.bench.recording_worker import SHIFTS, shifted

    grid = OccupancyGrid(grid=np.array([[100, 0]], dtype=np.int8), resolution=0.05)
    for dx, dy in SHIFTS:
        moved = shifted(grid, dx, dy)
        np.testing.assert_array_equal(grid.grid, moved.grid)
        assert (moved.origin.x, moved.origin.y) == (dx, dy)
        assert (grid.origin.x, grid.origin.y) == (0, 0)


def test_lidar_stream_rejects_truncated_or_changed_input() -> None:
    from dimos.navigation.bench.recording_worker import read_scan

    points = np.arange(6, dtype=np.float32).reshape(-1, 3)
    data = points.nbytes.to_bytes(4, "little") + points.tobytes()
    np.testing.assert_array_equal(read_scan(BytesIO(data), crc32(points), 1), points)
    for invalid in (b"", data[:-1], data[:-1] + b"x"):
        with pytest.raises(ValueError, match="scan 2"):
            read_scan(BytesIO(invalid), crc32(points), 2)


def test_identical_counts_can_hide_a_changed_map_or_route(tmp_path: Path) -> None:
    goals = np.full((1, 4, 2), np.nan)
    goals[0, 0] = [2, 0]
    np.savez(tmp_path / "frames", goals=goals, ts=[1.0], poses=np.zeros((1, 7)))
    np.savez(tmp_path / "evidence", **{"0": [[1, 0.1, 5, 5]]})
    left, right = tmp_path / "before", tmp_path / "after"
    left.mkdir()
    right.mkdir()
    route = [[0, 0], [1, 1], [2, 0]]
    straight = [[0, 0], [2, 0]]
    grid = dict(grid=[[0]], origin=[0, 0], resolution=0.05)
    np.savez(left / "0", **grid, **{"0": route}, shift1_0=straight, shift2_0=route, shift3_0=route)
    for cell, height, changed in [(0, 1, False), (1, 1, True), (0, 2, True)]:
        grid["grid"] = [[cell]]
        np.savez(right / "0", **grid, **{"0": [[0, 0], [1, height], [2, 0]]})
        (case,) = score(tmp_path, left, right)
        assert case["changed"] is changed
        assert case["change"] == ""
        assert case["shifts"] == ["worse", "", ""]
