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
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import asdict
from io import BytesIO
import json
from pathlib import Path
import re
import subprocess
from zlib import crc32

import numpy as np
import pytest
from pytest_mock import MockerFixture
from typer.testing import CliRunner

from dimos.navigation.bench import recordings
from dimos.navigation.bench.cli import app
from dimos.navigation.bench.recording_data import HORIZONS
from dimos.navigation.bench.recording_report import (
    Route,
    changes,
    counts,
    headline,
    illustrate,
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


def test_partial_and_newly_available_paths_still_count_as_near_misses() -> None:
    path = np.array([[0, 0], [2, 0]], dtype=float)
    cells = np.array([[1, 0.1, 7, 8]])
    close = measure(path, path[-1], cells)
    missing = measure(path[:0], path[-1], cells)
    clear = measure(path, path[-1], np.array([[1, 1.1, 7, 8]]))
    short = measure(path * 0.6, path[-1], cells)
    assert short.clearance == pytest.approx(0.1)
    assert changes(clear, short) == ["worse", "lost"]
    assert changes(missing, close) == ["worse", "gained"]
    assert changes(missing, short) == ["worse"]
    assert changes(close, missing) == ["lost"]
    assert changes(close, close) == []


def test_a_tie_still_reports_both_directions_and_separates_lost_goals(tmp_path: Path) -> None:
    close, clear, missing = Route("close", error=0), Route("clear", error=0), Route("no route")
    rows = [
        dict(
            recording="hall",
            base=asdict(old),
            new=asdict(new),
            changes=changes(old, new),
            newly_close_to_unreached=False,
            shifts=[["worse"]],
        )
        for old, new in ((close, clear), (clear, close), (close, missing), (clear, clear))
    ]
    page = tmp_path / "report.html"
    cards = [
        dict(
            **row,
            change=row["changes"][0],
            rank=0,
            scan=index,
            time=2,
            ahead=4,
            maps=["", ""],
            times=[(2, index, 4)],
        )
        for index, row in enumerate(rows)
        if row["changes"]
    ]
    title = write(
        page,
        ("main", "<test>"),
        rows,
        cards,
        {"hall": 2},
        untested=["a<b>.py"],
        skipped=["still.db"],
    )

    assert title == "Checked 3 of 4 routes. 1 new near miss within 15 cm at 1 place."
    assert "&lt;test&gt;" in page.read_text()
    assert "4 new near misses" in page.read_text()
    assert "a&lt;b&gt;.py" in page.read_text()
    assert "still.db" in page.read_text()
    assert 'data-type="text">Recording' in page.read_text()
    assert "map_file" in page.read_text()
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
    with pytest.raises(ValueError, match="changed"):
        with checkout(None, tmp_path / "unused"):
            path.write_text("changed again")
    assert path.read_text() == "changed again"


def test_write_preserves_html_on_json_failure_and_replaces_both_files_privately(
    tmp_path: Path,
) -> None:
    page = tmp_path / "report.html"
    page.write_text("previous")
    page.chmod(0o644)
    sidecar = page.with_suffix(".json")
    sidecar.mkdir()
    with pytest.raises(OSError):
        write(page, ("old", "new"), [], [], {})
    assert page.read_text() == "previous"
    sidecar.rmdir()
    write(page, ("old", "new"), [], [], {})
    assert page.stat().st_mode & 0o077 == 0
    assert page.with_suffix(".json").stat().st_mode & 0o077 == 0


def test_recordings_needs_local_files_but_no_simulator(tmp_path: Path, uninstall) -> None:
    uninstall("dimos-simulation", "dimos.simulation.scenes.procedural")
    result = CliRunner().invoke(app, ["recordings", str(tmp_path), "--no-open"])
    assert result.exit_code == 2
    assert "Expected local Go2 .db files" in result.output


def test_coverage_never_hides_a_near_miss_or_claims_an_empty_check_is_clean() -> None:
    spots = Counter(worse=3, lost=1)
    total = Counter(cases=1000, checked=499, lost=47)
    for checked in (0, 499):
        total["checked"] = checked
        assert (
            headline(total, spots, True)
            == f"Checked {checked} of 1,000 routes. Too few routes to judge."
        )
    total["worse"] = 52
    assert "52 new near misses" in headline(total, spots, True)
    total["checked"] = 500
    total["worse"] = 0
    assert "47 trips can no longer reach" in headline(total, spots, True)
    total["lost"] = 0
    assert "No difference" not in headline(total, spots, True)
    assert "No difference in the maps and routes tested" in headline(total, spots, False)


def test_each_place_stays_near_the_worst_example_in_its_recording() -> None:
    def miss(x: float, gap: float, scan: int, recording: str = "hall") -> dict:
        return dict(
            changes=["worse"],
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
    assert [group["scan"] for group in groups] == [25, 20, 35]
    assert groups[0]["times"] == [(1.5, 15, 4), (2.5, 25, 4)]


def test_group_failed_trips_by_destination_not_by_obstacle() -> None:
    rows = [
        dict(
            changes=["lost"],
            recording="hall",
            scan=index,
            time=1.0,
            ahead=8,
            new=dict(error=error),
            goal=[x, 1],
        )
        for index, (x, error) in enumerate([(0, 1.2), (0.1, None), (2, 1), (2.2, 2)])
    ]
    assert [place["scan"] for place in places(rows)] == [1, 3]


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
    goals = np.full((1, len(HORIZONS), 2), np.nan)
    goals[0, 0] = [2, 0]
    np.savez(tmp_path / "frames", goals=goals, ts=[1.0], poses=np.zeros((1, 7)))
    np.savez(tmp_path / "evidence", **{"0": [[1, 0.1, 5, 5]]})
    left, right = tmp_path / "before", tmp_path / "after"
    left.mkdir()
    right.mkdir()
    route = [[0, 0], [1, 1], [2, 0]]
    straight = [[0, 0], [2, 0]]
    grid = dict(grid=[[0]], origin=[0, 0], resolution=0.05)
    np.savez(left / "0", **grid, **{"0": route}, shift1_0=straight)
    for cell, height, changed in [(0, 1, False), (1, 1, True), (0, 2, True)]:
        grid["grid"] = [[cell]]
        np.savez(right / "0", **grid, **{"0": [[0, 0], [1, height], [2, 0]]})
        (case,) = score(tmp_path, left, right)
        assert case["changed"] is changed
        assert case["change"] == ""
        assert case["shifts"] == [["worse"]]

    # Only the candidate is still waiting for its first costmap.
    np.savez(right / "0", **{"0": np.empty((0, 2))})
    (case,) = score(tmp_path, left, right)
    assert case["changed"] and case["changes"] == ["lost"]


def test_one_trip_can_have_both_a_new_near_miss_and_a_lost_goal(tmp_path: Path) -> None:
    goals = np.full((1, len(HORIZONS), 2), np.nan)
    goals[0, :2] = [[2, 0], [3, 0]]
    np.savez(tmp_path / "frames", goals=goals, ts=[1.0], poses=np.zeros((1, 7)))
    left, right = tmp_path / "before", tmp_path / "after"
    left.mkdir()
    right.mkdir()
    clear = [[0, 0], [1, 1], [2, 0]]
    missing = np.empty((0, 2))
    grid = dict(grid=[[0]], origin=[0, 0], resolution=0.05)
    np.savez(left / "0", **grid, **{"0": clear, "1": missing}, shift1_0=clear, shift1_1=missing)
    np.savez(right / "0", **grid, **{"0": [[0, 0], [1.2, 0]], "1": [[0, 0], [3, 0]]})
    np.savez(tmp_path / "evidence", **{"0": [[1, 0.1, 5, 5]]})
    cases = score(tmp_path, left, right)
    assert [case["changes"] for case in cases] == [["worse", "lost"], ["worse", "gained"]]
    total = counts(cases)
    assert total["worse"] == total["checked"] == 2
    assert total["unreached"] == total["lost"] == total["gained"] == 1
    assert {place["change"]: len(place["times"]) for place in places(cases)} == {
        "worse": 2,
        "lost": 1,
        "gained": 1,
    }

    np.savez(tmp_path / "evidence", **{"0": np.empty((0, 4))})
    total = counts(score(tmp_path, left, right))
    assert total["checked"] == total["worse"] == 0
    assert total["no_evidence"] == 2
    assert "No new near misses" not in headline(total, Counter(), True)


def test_a_killed_worker_identifies_the_side_and_signal(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from dimos.navigation.bench import recordings

    worker = tmp_path / "killed.py"
    worker.write_text("import os, signal\nos.kill(os.getpid(), signal.SIGKILL)\n")
    monkeypatch.setattr(recordings, "WORKER", worker)
    monkeypatch.setattr(recordings, "stream_scans", lambda _, pipe: pipe.write(bytes(1 << 20)))
    with pytest.raises(ValueError, match="small.db: after worker failed with signal SIGKILL"):
        recordings.run_worker(tmp_path / "small.db", tmp_path, tmp_path, -1, tmp_path, {}, False)


def test_invalid_git_inputs_fail_without_tracebacks(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("GIT_CEILING_DIRECTORIES", str(tmp_path.parent))
    (tmp_path / "sample.db").touch()
    args = ["recordings", str(tmp_path), "--no-open"]
    outside = CliRunner().invoke(app, args)
    assert outside.exit_code == 1
    assert "inside a local dimOS Git checkout" in outside.output
    subprocess.run(["git", "init", "-q", "-b", "other"], check=True)
    missing = CliRunner().invoke(app, args)
    assert missing.exit_code == 1
    assert "Cannot find 'main' locally" in missing.output


def test_untracked_files_are_also_checked_for_imports(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from dimos.navigation.bench.recordings import changed_files

    monkeypatch.chdir(tmp_path)
    subprocess.run(["git", "init", "-q", "-b", "main"], check=True)
    src = tmp_path / "planner.py"
    src.write_text("old")
    subprocess.run(["git", "add", "planner.py"], check=True)
    subprocess.run(
        [
            "git",
            "-c",
            "user.name=Test",
            "-c",
            "user.email=test@example.org",
            "commit",
            "-qm",
            "base",
        ],
        check=True,
    )
    src.write_text("new")
    (tmp_path / "extra file.py").write_text("test")
    assert changed_files("main", None) == {"planner.py", "extra file.py"}
    assert changed_files("main", "HEAD") == set()


@pytest.mark.parametrize(
    ("module", "name"),
    [
        ("dimos.msgs.geometry_msgs.PoseStamped", "PoseStamped"),
        # What older Go2 recordings contain.
        ("dimos.robot.unitree.type.odometry", "Odometry"),
    ],
)
def test_empty_odometry_is_skippable(tmp_path: Path, module: str, name: str) -> None:
    from dimos.memory.store.sqlite import SqliteStore
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
    from dimos.navigation.bench.recording_data import NoDestinationsError, prepare

    odometry = getattr(pytest.importorskip(module), name)
    path = tmp_path / "empty.db"
    with SqliteStore(path=path) as store:
        store.stream("lidar", PointCloud2)
        store.stream("odom", odometry)
    with pytest.raises(NoDestinationsError, match="empty.db.*odom"):
        prepare(path, tmp_path / "inputs")


@pytest.mark.parametrize(
    ("own", "turned", "marked"),
    [
        (None, (0, 0, 1, 0), True),
        ((0, 0, 0, 0, 0, 1, 0), (0, 0, 1, 0), True),
        ((0, 0, 0, -0.5, -0.5, 0.5, 0.5), (0, 0, 1, 0), True),
        (None, (0, 0, 0, 0), False),
    ],
    ids=["no pose", "the robot's", "the camera's", "placeholder odometry"],
)
def test_ring_uses_where_the_robot_was_for_the_picture(
    tmp_path: Path, own: tuple[float, ...] | None, turned: tuple[float, ...], marked: bool
) -> None:
    pytest.importorskip("dimos.registry.unitree", reason="Go2 camera calibration is not installed")
    from dimos.memory.store.sqlite import SqliteStore
    from dimos.msgs.geometry_msgs.Pose import Pose
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
    from dimos.msgs.sensor_msgs.Image import Image

    path = tmp_path / "turn.db"
    with SqliteStore(path=path) as store:
        photo = Image.from_numpy(np.zeros((315, 560, 3), dtype=np.uint8))
        pose = None if own is None else Pose(*own)
        store.stream("color_image", Image).append(photo, ts=1.1, pose=pose)
        odom = store.stream("odom", PoseStamped)
        odom.append(PoseStamped(position=[0, 0, 0.3], orientation=[0, 0, 0, 1], ts=1.0), ts=1.0)
        odom.append(PoseStamped(position=[0, 0, 0.3], orientation=turned, ts=1.1), ts=1.1)
    # The spot is behind the robot during the scan, but straight ahead in the picture.
    row = dict(
        scan=1,
        time=0,
        ts=1.0,
        ahead=1,
        start=[0, 0],
        goal=[1, 0],
        orientation=[0, 0, 0, 1],
        changes=["worse"],
        new=dict(outcome="close", clearance=0.1, column=[-1, 0, 5, 5]),
    )
    before = tmp_path / "before"
    before.mkdir()
    np.savez(before / "0", **{"0": np.empty((0, 2))})  # No costmap yet.
    np.savez(tmp_path / "0", grid=[[0]], origin=[0, 0], resolution=0.05, **{"0": [[0, 0], [-1, 0]]})
    (card,) = illustrate(path, [row], before, tmp_path)
    assert card["lag"] == 100 and card["marked"] == marked
    assert len(card["maps"]) == 2


def test_replay_a_synthetic_recording_in_a_real_worker(tmp_path: Path) -> None:
    from importlib.util import find_spec
    import os

    pytest.importorskip("dimos.registry.unitree", reason="dimos-unitree is not installed")
    pytest.importorskip("gtsam")  # no Python 3.10 wheel on Linux
    if find_spec("unitree_webrtc_connect") is None or find_spec("sounddevice") is None:
        pytest.skip("Go2 WebRTC dependencies are missing")

    from dimos.memory.store.sqlite import SqliteStore
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
    from dimos.navigation.bench.recording_data import prepare
    from dimos.navigation.bench.recordings import run_worker
    from dimos.navigation.go2.replanning_a_star import min_cost_astar_ext

    # Flat floor, two walls, and a straight recorded walk between them.
    floor = [[x / 20, y / 20, 0] for x in range(-20, 101) for y in range(-25, 26)]
    walls = [[x / 20, y, 0.3] for x in range(-20, 101) for y in (-1.25, 1.25)]
    points = np.array(floor + walls, dtype=np.float32)
    path = tmp_path / "hall.db"
    with SqliteStore(path=path) as store:
        lidar = store.stream("lidar", PointCloud2)
        odom = store.stream("odom", PoseStamped)
        for step in range(40):
            ts = 100.0 + step / 10
            # Zero positions give the mapper no keyframes until after the first trip.
            pose = (
                PoseStamped(0, 0, 0, ts=ts) if step < 5 else PoseStamped(step / 10, 0, 0.3, ts=ts)
            )
            odom.append(pose, ts=ts)
            lidar.append(PointCloud2.from_numpy(points, timestamp=ts), ts=ts)

    data = tmp_path / "hall"
    assert prepare(path, data) == 0
    root = Path(__file__).resolve().parents[6]
    # Use the installed search extension. No second checkout or build is needed here.
    native = Path(min_cost_astar_ext.__file__).resolve().parents[4]
    paths = [native, *sorted((root / "packages").glob("*/python"))]
    env = dict(
        os.environ,
        PYTHONPATH=os.pathsep.join(map(str, paths)),
        CUDA_VISIBLE_DEVICES="",
        LCM_DEFAULT_URL="memq://",
    )
    out = tmp_path / "result"
    run_worker(path, data, out, -1, root, env, True)
    cases = score(data, out / "hall", out / "hall")
    assert cases[0]["scan"] == 5 and cases[0]["base"]["outcome"] == "no route"
    assert any(row["new"]["clearance"] is not None for row in cases)
    assert all(not row["changed"] for row in cases)
    assert not list(tmp_path.glob("hall.db-*"))
    imported = json.loads((out / "hall" / "imports.json").read_text())
    assert any(name.endswith("/global_planner.py") for name in imported)


def test_each_side_is_replayed_with_its_own_sources(tmp_path: Path, mocker: MockerFixture) -> None:
    @contextmanager
    def checkout(revision: str | None, folder: Path) -> Iterator[tuple[Path, str]]:
        yield folder, revision or "working tree"

    def replay(
        path: Path, data: Path, output: Path, cpu: int, root: Path, env: str, noise: bool
    ) -> None:
        (output / path.stem).mkdir(parents=True)
        (output / path.stem / "imports.json").write_text("[]")
        (output / path.stem / "sources").write_text(f"{root.name} {env}")

    def score(data: Path, old: Path, current: Path) -> list[str]:
        return [(old / "sources").read_text(), (current / "sources").read_text()]

    mocker.patch.object(recordings, "changed_files", return_value=set())
    mocker.patch.object(recordings, "prepare", return_value=0)
    mocker.patch.object(recordings, "checkout", checkout)
    mocker.patch.object(
        recordings, "environment", side_effect=lambda root, _: f"env of {root.name}"
    )
    mocker.patch.object(recordings, "run_worker", replay)
    mocker.patch.object(recordings, "score", score)
    mocker.patch.object(recordings, "illustrate", return_value=[])
    write = mocker.patch.object(recordings, "write")

    recordings.compare([tmp_path / "hall.db"], "main", None, tmp_path / "report.html")

    _, labels, rows, *_ = write.call_args.args
    assert labels == ("main", "working tree")
    assert rows == ["base env of base", "new env of new"]
