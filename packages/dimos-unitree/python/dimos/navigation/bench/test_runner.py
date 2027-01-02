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

import _thread
from dataclasses import asdict, replace
import json
import os
from pathlib import Path
import shutil
import socket
import stat
import subprocess
import sys
import time
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray
import pytest
from typer.testing import CliRunner

from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.navigation.bench import runner
from dimos.navigation.bench.cli import app
from dimos.navigation.bench.driver import ROBOT_FILE, TERMINAL_FILE
from dimos.navigation.bench.ground_truth import Difficulty
from dimos.navigation.bench.playback import Puppet, find_episode, frames
from dimos.navigation.bench.report import load, load_side, write
from dimos.navigation.bench.runner import (
    RECORDING_FILE,
    REPLAY_FILE,
    RESULTS_FILE,
    RUN_FILE,
    SCORE_FILE,
    SUITE_FILE,
    LowDiskError,
    Progress,
    RunConfig,
    UnscorableRunError,
    _provenance,
    _require_whole,
    _snapshot,
    _until_verdict,
    rescore,
    run,
)
from dimos.navigation.bench.scorer import Commands, Poses, Recording, score
from dimos.navigation.bench.snapshot import BACKGROUND, SNAPSHOT_PX, snapshot_path
from dimos.navigation.bench.suite import (
    HIDDEN_POLE,
    Case,
    Level,
    Manifest,
    Rules,
    Split,
    freeze_probe,
)
from dimos.simulation.go2_legged.policy import OnnxGo2Policy
from dimos.simulation.go2_sim.world import GO2, SHAPE
from dimos.simulation.scenes.procedural import Params, block, office
from dimos.simulation.sim_world.world import display_xml
from dimos.utils.data import published_data_dir

T0 = 1000.0

FAKE_BLUEPRINT = """
import json, signal, subprocess, sys, time
from pathlib import Path
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PointStamped import PointStamped
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.std_msgs.Bool import Bool

args = dict(a.split("=", 1) for a in sys.argv if a.startswith("--") and "=" in a)
out = Path(args["--episodedriver.out-dir"])
case_id = args["--episodedriver.case-id"]
manifest = json.loads(Path(args["--episodedriver.manifest"]).read_text())
case = next(c for c in manifest["cases"] if c["id"] == case_id)
arrive = case["tag"] != "stay_put"
if case["tag"] == "hangs":
    signal.pause()
if case["tag"] == "empty_terminal":
    (out / "terminal.json").write_text("")
    signal.pause()
if case["tag"] == "no_terminal":
    child = subprocess.Popen(["sleep", "300"])
    (out / "child.pid").write_text(str(child.pid))
    sys.exit(1)
recording = Path(args["--fake-recordings"]) / f"{case_id}-{time.time_ns()}" / "memory.db"
recording.parent.mkdir(parents=True)
store = SqliteStore(path=str(recording))
store.start()
t0 = time.time()
x, y, z = case["goal"]
poses = store.stream("ground_truth", PoseStamped)
for i in range(20):
    px = x if arrive else x - 3.0
    poses.append(PoseStamped(px, y, z + 0.3, 0, 0, 0, 1, ts=t0 + i, frame_id="odom"), ts=t0 + i)
store.stream("goal", PointStamped).append(PointStamped(x, y, z, ts=t0, frame_id="odom"), ts=t0)
if arrive:
    store.stream("goal_reached", Bool).append(Bool(True), ts=t0 + 5)
store.stop()
(recording.parent / "rerun.rrd").write_bytes(b"rrd")
print(f"Recording to {recording}", flush=True)
reason = case["tag"] if case["tag"] == "driver_error" else "arrived" if arrive else "timeout"
terminal = {"reason": reason, "t0": t0, "body": BODY, "route_length": case["route_length"]}
partial = out / "terminal.json.partial"
partial.write_text(json.dumps(terminal))
print("args", *[a for a in sys.argv[1:] if not a.startswith("--episodedriver.")], flush=True)
partial.replace(out / "terminal.json")
signal.pause()
""".replace("BODY", json.dumps(asdict(SHAPE)))


def _go2_model(directory: Path) -> Path:
    path = directory / "robot.xml"
    path.write_text(display_xml(GO2))
    return path


@pytest.fixture(autouse=True)
def _private_state(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setattr("dimos.navigation.bench.runner.SLOTS_DIR", tmp_path / "slots")
    monkeypatch.setattr("dimos.navigation.bench.runner.RUNS_INDEX", tmp_path / "runs")
    monkeypatch.setattr("dimos.navigation.bench.playback.RUNS_INDEX", tmp_path / "runs")


def _case(case_id: str, tag: str, split: Split, params: Params) -> Case:
    scene = office(1, **params)
    return Case(
        family="office",
        seed=1,
        params=params,
        start=(1.0, 1.0, 0.0),
        goal=(4.0, 1.0, float(scene.params["z0"])),
        tag=tag,
        id=case_id,
        split=split,
        difficulty=Difficulty(0.5, 0, 1.0, 0),
        route_length=3.0,
        scene_digest=scene.digest(),
    )


@pytest.fixture
def suite(tmp_path: Path) -> Path:
    cases = [
        _case("mined-s1-aaaaaa", "mined", "dev", {}),
        _case("narrow_door-s1-bbbbbb", "narrow_door", "dev", {"door_width": 0.5}),
        _case("stay_put-s1-cccccc", "stay_put", "dev", {}),
    ]
    path = tmp_path / "suite.json"
    Manifest("test", Rules(), 0, cases).save(path)
    return path


def _alive(pid: int) -> bool:
    state = subprocess.run(["ps", "-o", "stat=", "-p", str(pid)], capture_output=True, text=True)
    return bool(state.stdout.strip()) and not state.stdout.strip().startswith("Z")


def _git(root: Path, *args: str) -> str:
    identity = ("-c", "user.name=t", "-c", "user.email=t@t", "-c", "commit.gpgsign=false")
    done = subprocess.run(
        ["git", "-C", str(root), *identity, *args], capture_output=True, text=True, check=True
    )
    return done.stdout.strip()


@pytest.fixture
def checkout(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> Path:
    root = tmp_path / "checkout"
    root.mkdir()
    _git(root, "init", "-q")
    _git(root, "commit", "-q", "--allow-empty", "--no-verify", "-m", "first")
    monkeypatch.setattr("dimos.navigation.bench.runner.DIMOS_PROJECT_ROOT", root)
    return root


def test_provenance_names_the_commit_and_notices_uncommitted_changes(
    checkout: Path, tmp_path: Path
) -> None:
    commit = _git(checkout, "rev-parse", "HEAD")
    assert _provenance(checkout) == {"commit": commit, "dirty": False}
    (checkout / "changed").write_text("x")
    assert _provenance(checkout) == {"commit": commit, "dirty": True}
    assert _provenance(tmp_path) == {"commit": None, "dirty": None}
    (tmp_path / ".git").mkdir()
    assert _provenance(tmp_path) == {"commit": None, "dirty": None}


def test_run_checks_drift_only_for_selected_cases(tmp_path: Path) -> None:
    # Frozen here, so each case carries every fingerprint this checkout compares.
    manifest = freeze_probe(replace(HIDDEN_POLE, seeds=(3,), levels=(0.02, 0.04), control=None))
    selected, other = manifest.cases
    # A pole of another width stands in for a generator that drifted since the freeze.
    drifted: Params = {"pole_width": 0.08}
    stale = replace(other, params=drifted)
    held_out = replace(selected, id=f"{selected.id}-held-out", split="held_out", params=drifted)
    cases = [selected, stale, held_out]
    suite = tmp_path / "suite.json"
    replace(manifest, cases=cases).save(suite)
    script = tmp_path / "fake.py"
    script.write_text(FAKE_BLUEPRINT)
    config = RunConfig(
        suite=suite,
        cases=(selected.id,),
        out_dir=tmp_path / "run",
        procs=1,
        min_free_gb=0,
        command=(sys.executable, str(script)),
        overrides=(f"--fake-recordings={tmp_path / 'recordings'}",),
    )
    dest = run(config)
    result = json.loads((dest / RESULTS_FILE).read_text())
    assert (result["case_id"], result["outcome"]) == (selected.id, "success")
    assert Manifest.load(dest / SUITE_FILE).cases == cases

    refused = tmp_path / "refused"
    with pytest.raises(RuntimeError, match=stale.id):
        run(replace(config, split=stale.split, cases=(stale.id,), out_dir=refused))
    assert not refused.exists()


def test_run_scores_every_episode_and_rescores_the_same(
    suite: Path, checkout: Path, tmp_path: Path
) -> None:
    (tmp_path / "fake.py").write_text(FAKE_BLUEPRINT)
    reports: list[Progress] = []
    run_dir = run(
        RunConfig(
            suite=suite,
            blueprint="fake",
            procs=3,
            out_dir=tmp_path / "run",
            min_free_gb=0,
            overrides=(
                f"--fake-recordings={tmp_path / 'recordings'}",
                "--set-x=1",
                "--fake.policy=/overridden/policy.bin",
                "--fake.policy=/some/policy.bin",
            ),
            command=(sys.executable, str(tmp_path / "fake.py")),
        ),
        reports.append,
    )
    results = (run_dir / RESULTS_FILE).read_text()
    rows = {r["case_id"]: r for r in map(json.loads, results.splitlines())}
    assert len(rows) == 3 and all(r["error"] is None for r in rows.values())
    assert rows["mined-s1-aaaaaa"]["outcome"] == "success"
    assert rows["stay_put-s1-cccccc"]["outcome"] == "timeout"
    assert reports[-1].done == reports[-1].total == 3 and not reports[-1].running
    assert ("stay_put-s1-cccccc", "timeout") in [r.finished for r in reports]
    episode = run_dir / "narrow_door-s1-bbbbbb"
    assert (episode / RECORDING_FILE).exists() and (episode / SCORE_FILE).exists()
    assert (episode / "rerun.rrd").read_bytes() == b"rrd"
    log = (episode / "run.log").read_text()
    assert "--set-x=1" in log and "simgo2world" not in log
    assert not any((tmp_path / "recordings").iterdir())
    meta = json.loads((run_dir / RUN_FILE).read_text())
    assert meta["finished"] is True
    assert meta["policy"] == "/some/policy.bin"
    assert (meta["commit"], meta["dirty"]) == (_git(checkout, "rev-parse", "HEAD"), False)
    assert (meta["procs"], meta["machine"]) == (3, socket.gethostname())
    assert (tmp_path / "runs").read_text().strip() == str(run_dir.resolve())
    suite.unlink()
    assert set(rescore(run_dir).read_text().splitlines()) == set(results.splitlines())
    assert find_episode("narrow_door") == episode


def test_keeping_failures_drops_the_recordings_of_successes_and_rescores_the_same(
    suite: Path, tmp_path: Path
) -> None:
    (tmp_path / "fake.py").write_text(FAKE_BLUEPRINT)
    run_dir = run(
        RunConfig(
            suite=suite,
            blueprint="fake",
            procs=3,
            out_dir=tmp_path / "run",
            min_free_gb=0,
            overrides=(f"--fake-recordings={tmp_path / 'recordings'}",),
            keep="failures",
            command=(sys.executable, str(tmp_path / "fake.py")),
        )
    )
    results = (run_dir / RESULTS_FILE).read_text()
    rows = {r["case_id"]: r for r in map(json.loads, results.splitlines())}
    assert rows["mined-s1-aaaaaa"]["outcome"] == "success"
    assert rows["stay_put-s1-cccccc"]["outcome"] == "timeout"
    success, failure = run_dir / "mined-s1-aaaaaa", run_dir / "stay_put-s1-cccccc"
    assert {f.name for f in success.iterdir()} == {"terminal.json", SCORE_FILE, "run.log"}
    assert (failure / RECORDING_FILE).exists()
    assert (failure / REPLAY_FILE).read_bytes() == b"rrd"
    assert set(rescore(run_dir).read_text().splitlines()) == set(results.splitlines())
    (success / SCORE_FILE).unlink()
    rescored = {r["case_id"]: r for r in map(json.loads, rescore(run_dir).read_text().splitlines())}
    lost = rescored["mined-s1-aaaaaa"]
    assert (lost["outcome"], lost["error"]) == (None, "no recording")
    assert rescored["stay_put-s1-cccccc"] == rows["stay_put-s1-cccccc"]


def test_an_interrupted_run_keeps_finished_episodes_and_drops_the_rest(tmp_path: Path) -> None:
    cases = [
        _case("mined-s1-aaaaaa", "mined", "dev", {}),
        _case("hangs-s1-bbbbbb", "hangs", "dev", {}),
        _case("hangs-s1-cccccc", "hangs", "dev", {}),
    ]
    Manifest("test", Rules(), 0, cases).save(tmp_path / "suite.json")
    (tmp_path / "fake.py").write_text(FAKE_BLUEPRINT)
    interrupted: list[bool] = []

    def interrupt_once_both_hang(progress: Progress) -> None:
        if len(progress.running) == 2 and not interrupted:
            interrupted.append(True)
            _thread.interrupt_main()

    config = RunConfig(
        suite=tmp_path / "suite.json",
        blueprint="fake",
        procs=2,
        out_dir=tmp_path / "run",
        min_free_gb=0,
        overrides=(f"--fake-recordings={tmp_path / 'recordings'}",),
        command=(sys.executable, str(tmp_path / "fake.py")),
    )
    with pytest.raises(KeyboardInterrupt):
        run(config, interrupt_once_both_hang)
    results = tmp_path / "run" / RESULTS_FILE
    written = results.read_text()
    assert [json.loads(row)["case_id"] for row in written.splitlines()] == ["mined-s1-aaaaaa"]
    assert {d.name for d in (tmp_path / "run").iterdir() if d.is_dir()} == {"mined-s1-aaaaaa"}
    assert rescore(tmp_path / "run").read_text() == written
    meta = json.loads((tmp_path / "run" / RUN_FILE).read_text())
    assert meta["finished"] is False and meta["time"] >= meta["started"]
    time.sleep(1.0)
    assert results.read_text() == written


def test_a_run_starts_no_episode_once_free_disk_is_under_the_floor(
    suite: Path, tmp_path: Path
) -> None:
    config = RunConfig(suite=suite, out_dir=tmp_path / "run", min_free_gb=1e12)
    with pytest.raises(LowDiskError):
        run(config)
    assert not [d for d in (tmp_path / "run").iterdir() if d.is_dir()]
    assert json.loads((tmp_path / "run" / RUN_FILE).read_text())["finished"] is False


def test_harness_failures_are_errors_that_survive_a_rescore(tmp_path: Path) -> None:
    cases = [
        _case("mined-s1-aaaaaa", "mined", "dev", {}),
        _case("driver_error-s1-bbbbbb", "driver_error", "dev", {}),
        _case("no_terminal-s1-cccccc", "no_terminal", "dev", {}),
        _case("empty_terminal-s1-dddddd", "empty_terminal", "dev", {}),
    ]
    Manifest("test", Rules(), 0, cases).save(tmp_path / "suite.json")
    (tmp_path / "fake.py").write_text(FAKE_BLUEPRINT)
    run_dir = run(
        RunConfig(
            suite=tmp_path / "suite.json",
            blueprint="fake",
            procs=2,
            out_dir=tmp_path / "run",
            min_free_gb=0,
            overrides=(f"--fake-recordings={tmp_path / 'recordings'}",),
            command=(sys.executable, str(tmp_path / "fake.py")),
        )
    )
    results = (run_dir / RESULTS_FILE).read_text()
    rows = {r["case_id"]: r for r in map(json.loads, results.splitlines())}
    assert rows["mined-s1-aaaaaa"]["outcome"] == "success"
    failed = rows["driver_error-s1-bbbbbb"]
    assert (failed["outcome"], failed["error"]) == (None, "driver_error")
    lost = rows["no_terminal-s1-cccccc"]
    assert (lost["outcome"], lost["error"]) == (None, "no terminal record")
    cut = rows["empty_terminal-s1-dddddd"]
    assert (cut["outcome"], cut["error"]) == (None, "no terminal record")
    orphan = int((run_dir / "no_terminal-s1-cccccc" / "child.pid").read_text())
    deadline = time.monotonic() + 5.0
    while _alive(orphan) and time.monotonic() < deadline:
        time.sleep(0.05)
    assert not _alive(orphan)
    assert set(rescore(run_dir).read_text().splitlines()) == set(results.splitlines())


def test_rescoring_refuses_recordings_it_cannot_score_and_keeps_the_results(tmp_path: Path) -> None:
    recorded, pruned, unstarted = (
        _case(f"mined-s1-{suffix}", "mined", "dev", {}) for suffix in ("aaaaaa", "bbbbbb", "cccccc")
    )
    Manifest("test", Rules(), 0, [recorded, pruned, unstarted]).save(tmp_path / SUITE_FILE)
    (tmp_path / "charts").mkdir()  # nav-bench report --out charts/summary.html
    (tmp_path / "z-extra").mkdir()
    (tmp_path / "z-extra" / RECORDING_FILE).touch()
    for case in (recorded, pruned):
        (tmp_path / case.id).mkdir()
        terminal = json.dumps({"reason": "arrived", "t0": 1.0})
        (tmp_path / case.id / TERMINAL_FILE).write_text(terminal)
    (tmp_path / recorded.id / RECORDING_FILE).touch()
    (tmp_path / pruned.id / SCORE_FILE).write_text(json.dumps({"outcome": "success"}))
    (tmp_path / RESULTS_FILE).write_text("kept\n")
    with pytest.raises(UnscorableRunError, match=recorded.id):
        rescore(tmp_path)
    assert (tmp_path / RESULTS_FILE).read_text() == "kept\n"
    (tmp_path / recorded.id / RECORDING_FILE).unlink()
    (tmp_path / recorded.id / SCORE_FILE).write_text(json.dumps({"outcome": "stuck"}))
    cli = CliRunner().invoke(app, ["score", str(tmp_path)])
    assert cli.exit_code == 0, cli.output
    saved = (tmp_path / RESULTS_FILE).read_text()
    assert [json.loads(line)["outcome"] for line in saved.splitlines()] == ["stuck", "success"]

    # Missing a recorded episode (partially or completely) must refuse and keep prior bytes.
    moved_b = (tmp_path / pruned.id).rename(tmp_path / "moved-b")
    assert CliRunner().invoke(app, ["score", str(tmp_path)]).exit_code == 1
    assert (tmp_path / RESULTS_FILE).read_text() == saved
    moved_a = (tmp_path / recorded.id).rename(tmp_path / "moved-a")
    with pytest.raises(UnscorableRunError, match=recorded.id):
        rescore(tmp_path)
    assert (tmp_path / RESULTS_FILE).read_text() == saved
    moved_b.rename(tmp_path / pruned.id)
    moved_a.rename(tmp_path / recorded.id)

    # A mid-rescore error leaves the prior summary intact and leaves no temp file behind.
    (tmp_path / pruned.id / SCORE_FILE).write_text("{corrupt")
    with pytest.raises(ValueError):
        rescore(tmp_path)
    assert (tmp_path / RESULTS_FILE).read_text() == saved
    assert not list(tmp_path.glob(f".{RESULTS_FILE}.*"))


@pytest.fixture
def recorded_scores(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> tuple[Path, Path, Path]:
    cases = [_case(f"mined-s1-{suffix}", "mined", "dev", {}) for suffix in ("aa", "bb", "cc")]
    Manifest("test", Rules(), 0, cases).save(tmp_path / SUITE_FILE)
    meta = {
        "split": "dev",
        "blueprint": "fake",
        "policy": None,
        "overrides": [],
        "episodes": len(cases),
        "finished": False,
        "time": None,
    }
    (tmp_path / RUN_FILE).write_text(json.dumps(meta))
    results = tmp_path / RESULTS_FILE
    outcomes = ("fall", "success", "timeout")
    results.write_text(
        "".join(
            json.dumps({"case_id": case.id, "outcome": outcome}) + "\n"
            for case, outcome in zip(cases, outcomes, strict=True)
        )
    )
    os.utime(results, (600.0, 600.0))

    # Use synthetic successful recordings for two caches, followed by a pruned episode.
    goal_x, goal_y, goal_z = cases[0].goal
    times = T0 + np.arange(20)
    xyz = np.tile([goal_x, goal_y, goal_z + SHAPE.base_height], (len(times), 1))
    recording = Recording(
        end=float(times[-1]),
        pose=Poses(times, xyz, np.zeros_like(xyz)),
        goals=[(T0, cases[0].goal)],
        arrivals=[T0 + 5],
    )
    monkeypatch.setattr(Recording, "from_store", staticmethod(lambda path: recording))
    first, second, pruned = (tmp_path / case.id / SCORE_FILE for case in cases)
    for path, outcome in zip((first, second, pruned), outcomes, strict=True):
        path.parent.mkdir()
        terminal = {
            "case_id": path.parent.name,
            "reason": "arrived",
            "route_length": 3.0,
            "body": asdict(SHAPE),
        }
        (path.parent / TERMINAL_FILE).write_text(json.dumps(terminal))
        if path != pruned:
            (path.parent / RECORDING_FILE).touch()
        path.write_text(json.dumps({"outcome": outcome}))
    return first, second, pruned


def _saved_files(*paths: Path) -> dict[Path, tuple[bytes, int]]:
    return {path: (path.read_bytes(), path.stat().st_mtime_ns) for path in paths if path.exists()}


def test_conflicting_case_definitions_preserve_scores_and_report(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, recorded_scores: tuple[Path, Path, Path]
) -> None:
    # A headless checkout has no viewer, and that check comes first.
    monkeypatch.setattr("dimos.navigation.bench.cli.require_viewer", lambda: None)
    suite = tmp_path / SUITE_FILE
    manifest = Manifest.load(suite)
    case = manifest.cases[1]
    conflict = replace(case, split="held_out", goal=(3.0, case.goal[1], case.goal[2]))
    replace(manifest, cases=[*manifest.cases, conflict]).save(suite)
    page = tmp_path / "report.html"
    page.write_text("previous report")
    original = _saved_files(*recorded_scores, tmp_path / RESULTS_FILE, page)

    cli = CliRunner()
    score_result = cli.invoke(app, ["score", str(tmp_path)])
    assert _saved_files(*original) == original
    assert score_result.exit_code == 1 and "results kept" in score_result.output
    assert case.id in score_result.output
    # The replay path reads the suite before constructing the model.
    episode = tmp_path / case.id
    (episode / ROBOT_FILE).touch()
    for args in (
        ["report", str(tmp_path)],
        ["run", "--suite", str(suite), "--case", "absent"],
        ["replay", str(episode)],
    ):
        refused = cli.invoke(app, args)
        assert refused.exit_code == 2 and case.id in refused.output
    assert _saved_files(*original) == original

    # Repeated identical definitions still describe one episode.
    replace(manifest, cases=[*manifest.cases, case]).save(suite)
    assert Manifest.load(suite) == manifest
    rescore(tmp_path)
    assert [row.outcome for row in load(tmp_path).rows] == ["success", "success", "timeout"]


@pytest.mark.parametrize("source", ["pruned", "recorded", "alias"])
def test_rescore_refuses_another_cases_episode_and_retries(
    tmp_path: Path, recorded_scores: tuple[Path, Path, Path], source: str
) -> None:
    _, success, timeout = recorded_scores
    if source != "recorded":
        (success.parent / RECORDING_FILE).unlink()
    saved = timeout.parent.rename(tmp_path / "saved")
    if source == "alias":
        # With no legacy case ID, only the directory identity exposes the duplicate.
        (success.parent / TERMINAL_FILE).write_text('{"reason": "arrived"}')
        timeout.parent.symlink_to(success.parent, target_is_directory=True)
    else:
        shutil.copytree(success.parent, timeout.parent)
    results = tmp_path / RESULTS_FILE
    original = _saved_files(*recorded_scores, results)
    refused = CliRunner().invoke(app, ["score", str(tmp_path)])
    assert refused.exit_code == 1 and "results kept" in refused.output
    assert success.parent.name in refused.output and timeout.parent.name in refused.output
    assert _saved_files(*recorded_scores, results) == original

    timeout.parent.rename(tmp_path / "wrong")
    saved.rename(timeout.parent)
    rescore(tmp_path)
    assert [row.outcome for row in load(tmp_path).rows] == ["success", "success", "timeout"]


@pytest.mark.parametrize("recorded", [True, False])
def test_rescore_refuses_a_link_to_the_same_case_in_another_run(
    tmp_path: Path, recorded_scores: tuple[Path, Path, Path], recorded: bool
) -> None:
    first, _, pruned = recorded_scores
    episode = first.parent if recorded else pruned.parent
    retry = tmp_path / "retry"
    retry.mkdir()
    shutil.copy2(tmp_path / SUITE_FILE, retry / SUITE_FILE)
    (retry / episode.name).symlink_to(episode, target_is_directory=True)
    results = retry / RESULTS_FILE
    results.write_text(json.dumps({"case_id": episode.name, "outcome": "stuck"}) + "\n")
    original = _saved_files(results, tmp_path / RESULTS_FILE, *recorded_scores)

    with pytest.raises(UnscorableRunError, match=episode.name):
        rescore(retry)
    assert _saved_files(*original) == original


def test_rescore_stays_with_the_selected_run_when_latest_moves(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, recorded_scores: tuple[Path, Path, Path]
) -> None:
    later = tmp_path / "later"
    for score_file in recorded_scores:
        shutil.copytree(score_file.parent, later / score_file.parent.name)
    for name in (SUITE_FILE, RUN_FILE, RESULTS_FILE):
        shutil.copy2(tmp_path / name, later / name)
    original = _saved_files(later / RESULTS_FILE, *later.glob(f"*/{SCORE_FILE}"))
    latest = tmp_path / "latest"
    latest.symlink_to(tmp_path, target_is_directory=True)
    read = Recording.from_store

    def switch(path: Path) -> Recording:
        latest.unlink()
        latest.symlink_to(later, target_is_directory=True)
        return read(path)

    monkeypatch.setattr(Recording, "from_store", staticmethod(switch))
    results = rescore(latest)
    assert latest.samefile(later) and _saved_files(*original) == original
    assert results.samefile(tmp_path / RESULTS_FILE)
    assert [row.outcome for row in load(tmp_path).rows] == ["success", "success", "timeout"]


@pytest.mark.parametrize("recorded", [False, True])
@pytest.mark.parametrize("failure", [PermissionError, OSError])
def test_rescore_refuses_terminal_read_failure_and_retries(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    recorded_scores: tuple[Path, Path, Path],
    recorded: bool,
    failure: type[OSError],
) -> None:
    first, second, pruned = recorded_scores
    if not recorded:
        (second.parent / RECORDING_FILE).unlink()
    blocked = second.parent / TERMINAL_FILE
    results = tmp_path / RESULTS_FILE
    original = _saved_files(*recorded_scores, results)
    before = load(tmp_path)
    real_read = Path.read_text
    reads: list[Path] = []
    deny = True

    def read(path: Path, *args: Any, **kwargs: Any) -> str:
        if path.name == TERMINAL_FILE:
            reads.append(path)
            if path == blocked and deny:
                raise failure("terminal unavailable")
        return real_read(path, *args, **kwargs)

    monkeypatch.setattr(Path, "read_text", read)
    failed = CliRunner().invoke(app, ["score", str(tmp_path)])
    assert failed.exit_code == 1 and "results kept" in failed.output
    assert second.parent.name in failed.output and "terminal unavailable" in failed.output
    assert _saved_files(*recorded_scores, results) == original
    assert load(tmp_path) == before
    assert [row.outcome for row in before.rows] == ["fall", "success", "timeout"]

    deny = False
    reads.clear()
    retry = CliRunner().invoke(app, ["score", str(tmp_path)])
    assert retry.exit_code == 0, retry.output
    assert reads == [path.parent / TERMINAL_FILE for path in recorded_scores]
    assert [row.outcome for row in load(tmp_path).rows] == ["success", "success", "timeout"]
    assert json.loads(first.read_text())["outcome"] == "success"
    assert _saved_files(pruned)[pruned] == original[pruned]

    # Genuinely missing evidence still produces an invalid episode.
    blocked.unlink()
    rescore(tmp_path)
    (invalid,) = load(tmp_path).invalid
    assert (invalid.case.id, invalid.error) == (second.parent.name, "no terminal record")


@pytest.mark.parametrize("source", ["pruned", "summary", "recording"])
def test_rescore_refuses_stat_error_and_retries(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    recorded_scores: tuple[Path, Path, Path],
    source: str,
) -> None:
    first, second, pruned = recorded_scores
    results = tmp_path / RESULTS_FILE
    recording = second.parent / RECORDING_FILE
    if source == "pruned":
        recording.unlink()  # The second success now depends entirely on its intact cache.
    if source == "summary":
        moved = pruned.parent.rename(tmp_path / "moved")
        pruned = moved / SCORE_FILE
    blocked = {"pruned": second, "summary": results, "recording": recording}[source]
    original = _saved_files(first, second, pruned, results)
    real_stat = Path.stat
    injected = False

    def fail_once(path: Path, *args: Any, **kwargs: Any) -> os.stat_result:
        nonlocal injected
        if path == blocked and not injected:
            injected = True
            raise OSError("metadata unavailable")
        return real_stat(path, *args, **kwargs)

    with monkeypatch.context() as mp:
        mp.setattr(Path, "stat", fail_once)
        refused = CliRunner().invoke(app, ["score", str(tmp_path)])
    assert injected and refused.exit_code == 1
    assert "metadata unavailable" in refused.output and str(blocked) in refused.output
    assert _saved_files(first, second, pruned, results) == original
    assert [row.outcome for row in load(tmp_path).rows] == ["fall", "success", "timeout"]
    if source == "summary":
        with pytest.raises(UnscorableRunError, match=recorded_scores[2].parent.name):
            rescore(tmp_path)
        assert _saved_files(first, second, pruned, results) == original
        pruned.parent.rename(recorded_scores[2].parent)

    rescore(tmp_path)
    assert [row.outcome for row in load(tmp_path).rows] == ["success", "success", "timeout"]
    assert results.stat().st_mtime_ns == original[results][1]
    if source == "pruned":
        assert _saved_files(second)[second] == original[second]
        second.unlink()
        rescore(tmp_path)
        (invalid,) = load(tmp_path).invalid
        assert (invalid.case.id, invalid.error) == (second.parent.name, "no recording")


@pytest.mark.parametrize("summary", [False, True])
@pytest.mark.parametrize("existing", [False, True])
def test_rescore_interrupt_after_rename_restores_scores_and_summary(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    recorded_scores: tuple[Path, Path, Path],
    summary: bool,
    existing: bool,
) -> None:
    results = tmp_path / RESULTS_FILE
    target = results if summary else recorded_scores[1]
    if not existing:
        target.unlink()
    outputs = [*recorded_scores, results]
    if results.exists():
        side = load_side("before", [tmp_path])
        page = write(side, tmp_path / "charts" / "report.html", side)
        outputs.extend([page, page.with_suffix(".html.json")])
    original = _saved_files(*outputs)
    real_replace = Path.replace

    def interrupt(src: Path, dst: Path) -> Path:
        replaced = real_replace(src, dst)
        if src.suffix == ".tmp" and dst == target:
            assert dst.read_bytes() != original.get(dst, (b"", 0))[0]
            raise KeyboardInterrupt
        return replaced

    with monkeypatch.context() as mp:
        mp.setattr(Path, "replace", interrupt)
        with pytest.raises(KeyboardInterrupt):
            rescore(tmp_path)
    assert _saved_files(*outputs) == original
    assert not list(tmp_path.rglob("*.bak")) and not list(tmp_path.rglob("*.tmp"))
    rescore(tmp_path)
    rows = load(tmp_path).rows
    outcomes = [row.outcome for row in rows]
    assert outcomes == ["success", "success", "timeout"]
    assert [json.loads(path.read_text())["outcome"] for path in recorded_scores] == outcomes


@pytest.mark.parametrize("metrics", [{"spl": "bad"}, {"final_xy": [1]}, {"signatures": [[]]}])
def test_rescore_refuses_malformed_pruned_metrics_and_retries(
    tmp_path: Path, recorded_scores: tuple[Path, Path, Path], metrics: dict[str, Any]
) -> None:
    pruned = recorded_scores[-1]
    pruned.write_text(json.dumps({"outcome": "success", **metrics}))
    original = _saved_files(tmp_path / RESULTS_FILE, *recorded_scores)
    with pytest.raises(UnscorableRunError, match=pruned.name):
        rescore(tmp_path)
    assert _saved_files(*original) == original
    assert [row.outcome for row in load(tmp_path).rows] == ["fall", "success", "timeout"]

    pruned.write_text(json.dumps({"outcome": "success", "spl": 0.95}))
    rescore(tmp_path)
    assert load(tmp_path).rows[-1].spl == 0.95


def test_failed_rescore_preserves_earlier_recorded_scores_and_recovers(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, recorded_scores: tuple[Path, Path, Path]
) -> None:
    first, second, pruned = recorded_scores
    results = tmp_path / RESULTS_FILE

    for path in (first, second, results):
        path.chmod(0o640)
    original = _saved_files(first, second, results)
    pruned.write_text("{corrupt")
    with pytest.raises(json.JSONDecodeError):
        rescore(tmp_path)
    assert _saved_files(first, second, results) == original
    pruned.write_text(json.dumps({"outcome": "timeout"}))

    real_replace, real_unlink = Path.replace, Path.unlink
    cleanup_errors: list[Path] = []
    for fail_at in (results, second):
        cleanup_errors.clear()

        def fail_replace(src: Path, dst: Path, target: Path = fail_at) -> Path:
            if dst == target:
                assert json.loads(first.read_text())["outcome"] == "success"
                assert results.read_bytes() == original[results][0]
                raise OSError("late replace failure")
            return real_replace(src, dst)

        def fail_cleanup(path: Path, missing_ok: bool = False) -> None:
            if path.parent == second.parent and path.suffix == ".tmp":
                cleanup_errors.append(path)
                raise PermissionError("cleanup failed")
            real_unlink(path, missing_ok=missing_ok)

        with monkeypatch.context() as mp:
            mp.setattr(Path, "replace", fail_replace)
            if fail_at == second:
                mp.setattr(Path, "unlink", fail_cleanup)
            with pytest.raises(OSError, match="late replace failure"):
                rescore(tmp_path)
        assert _saved_files(first, second, results) == original
        assert bool(cleanup_errors) == (fail_at == second)
        assert not list(tmp_path.glob(f".{RESULTS_FILE}.*"))
        assert not list(first.parent.glob(f".{SCORE_FILE}.*"))

    # A leftover staging file must not block retry or move an interrupted run's stop time.
    ok = CliRunner().invoke(app, ["score", str(tmp_path)])
    assert ok.exit_code == 0, ok.output
    rows = [json.loads(line) for line in results.read_text().splitlines()]
    assert [row["case_id"] for row in rows] == [path.parent.name for path in recorded_scores]
    assert [row["outcome"] for row in rows] == ["success", "success", "timeout"]
    assert all(json.loads(path.read_text())["outcome"] == "success" for path in (first, second))
    assert all(stat.S_IMODE(path.stat().st_mode) == 0o640 for path in (first, second, results))
    assert results.stat().st_mtime_ns == original[results][1]


def test_rescore_retains_original_if_restoration_itself_fails(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    first, new, last, results = (tmp_path / name for name in ("a", "b", "c", RESULTS_FILE))
    for path in (first, last, results):
        path.write_text("old")
    real_replace = Path.replace

    def fail_replace(src: Path, dst: Path) -> Path:
        if dst == results or (dst == last and src.suffix == ".bak"):
            raise OSError("unwritable")
        return real_replace(src, dst)

    monkeypatch.setattr(Path, "replace", fail_replace)
    with pytest.raises(OSError, match="rollback incomplete") as failure:
        runner._write_rescore([(first, "new"), (new, "new"), (last, "new")], results, "new")
    (backup,) = tmp_path.glob(".c.*.bak")
    assert str(backup) in str(failure.value)
    assert first.read_text() == results.read_text() == backup.read_text() == "old"
    assert not new.exists()


@pytest.mark.parametrize("after", [False, True])
@pytest.mark.parametrize("existing", [False, True])
def test_interrupt_during_backup_restore_keeps_every_original(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    recorded_scores: tuple[Path, Path, Path],
    after: bool,
    existing: bool,
) -> None:
    first, second, pruned = recorded_scores
    if not existing:
        first.unlink()
    results = tmp_path / RESULTS_FILE
    original = _saved_files(*recorded_scores, results)
    real_replace = Path.replace
    interrupted: list[Path] = []

    def interrupt(src: Path, dst: Path) -> Path:
        if src.suffix == ".tmp" and dst == results:
            assert json.loads(first.read_text())["outcome"] == "success"
            raise OSError("summary rename failed")
        if src.suffix == ".bak" and dst == second:
            interrupted.append(src)
            if after:
                real_replace(src, dst)
            raise KeyboardInterrupt
        return real_replace(src, dst)

    with monkeypatch.context() as mp:
        mp.setattr(Path, "replace", interrupt)
        refused = CliRunner().invoke(app, ["score", str(tmp_path)])
    assert refused.exit_code == 1
    (backup,) = interrupted
    assert "summary rename failed" in refused.output
    assert _saved_files(first, pruned, results) == {
        path: saved for path, saved in original.items() if path != second
    }
    if not after:
        assert str(second) in refused.output and str(backup) in refused.output
        assert _saved_files(backup)[backup] == original[second]
        backup.replace(second)
    assert _saved_files(*recorded_scores, results) == original
    assert not list(tmp_path.rglob("*.bak")) and not list(tmp_path.rglob("*.tmp"))
    rescore(tmp_path)
    assert [row.outcome for row in load(tmp_path).rows] == ["success", "success", "timeout"]
    assert json.loads(first.read_text())["outcome"] == "success"
    assert results.stat().st_mtime_ns == original[results][1]


def test_a_stuck_verdict_is_scored_at_the_drivers_end_and_not_the_shutdown_tail() -> None:
    rules, goal, t_end = Rules(), (20.0, 0.0, 0.0), 30.0
    t = np.arange(0.0, t_end + 0.5 + 1e-9, 0.05)
    x = np.where(t <= 20.0, 0.5 * t, 10.0 + 0.029 * (t - 20.0)) + np.where(
        t > t_end + 0.2, 0.05, 0.0
    )
    xyz = np.column_stack([x, np.zeros_like(t), np.full_like(t, SHAPE.base_height)])
    recording = Recording(
        end=float(t[-1]),
        pose=Poses(t, xyz, np.zeros_like(xyz)),
        goals=[(0.0, goal)],
        commands=Commands(t, np.tile([0.5, 0.0, 0.0], (len(t), 1))),
        arrivals=[],
        contacts=[],
    )
    assert score(recording, rules, goal, SHAPE, 20.0).outcome == "timeout"
    cut = _until_verdict(recording, {"reason": "stuck", "t_end": t_end})
    assert score(cut, rules, goal, SHAPE, 20.0).outcome == "stuck"
    assert _until_verdict(recording, {"reason": "arrived", "t_end": t_end}) is recording


def test_a_recording_that_lost_ground_truth_is_refused() -> None:
    terminal: dict[str, object] = {"reason": "arrived", "t0": T0, "t_end": T0 + 10.0}
    t = T0 + np.arange(-2.0, 12.0, 0.02)

    def recording(keep: NDArray[np.bool_]) -> Recording:
        return Recording(
            end=float(t[keep][-1]),
            pose=Poses(t[keep], np.zeros((keep.sum(), 3)), np.zeros((keep.sum(), 3))),
        )

    _require_whole(recording(np.ones_like(t, dtype=bool)), terminal)
    with pytest.raises(ValueError, match=r"missing 2\.0 s"):
        _require_whole(recording((t < T0 + 4.0) | (t > T0 + 6.0)), terminal)
    with pytest.raises(ValueError, match=r"missing 3\.0 s"):
        _require_whole(recording(t < T0 + 7.0), terminal)
    _require_whole(recording(t < T0 + 7.0), {"reason": "arrived", "t0": T0})


@pytest.mark.self_hosted
def test_playback_poses_the_puppet_from_a_recording(tmp_path: Path) -> None:
    joints = list(OnnxGo2Policy.joint_names)
    store = SqliteStore(path=str(tmp_path / "memory.db"))
    store.start()
    for k in range(3):
        t = T0 + 0.02 * k
        pose = PoseStamped(1.0 + k, 2.0, 0.3, 0.0, 0.0, 0.0, 1.0, ts=t, frame_id="odom")
        store.stream("ground_truth", PoseStamped).append(pose, ts=t)
        state = JointState(ts=t + 0.001, name=joints, position=[0.1 * k] * len(joints))
        store.stream("joint_state", JointState).append(state, ts=t + 0.001)
    store.stop()
    recorded = frames(tmp_path / "memory.db")
    assert [f.position[0] for f in recorded] == [1.0, 2.0, 3.0]
    robot = _go2_model(tmp_path)
    assert str(published_data_dir()) not in robot.read_text()
    puppet = Puppet(office(1), robot)
    puppet.pose(recorded[-1])
    assert puppet.trunk_position() == pytest.approx([3.0, 2.0, 0.3])
    assert puppet.data.qpos[7:] == pytest.approx([0.2] * len(joints))


def test_the_dimos_entry_point_imports_without_mujoco(tmp_path: Path) -> None:
    (tmp_path / "mujoco").mkdir()
    (tmp_path / "mujoco" / "__init__.py").write_text('raise ImportError("no mujoco here")\n')
    env = {**os.environ, "PYTHONPATH": f"{tmp_path}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"}
    probe = subprocess.run(
        [sys.executable, "-c", "import dimos.cli.dimos"], env=env, capture_output=True, text=True
    )
    assert probe.returncode == 0, probe.stderr[-2000:]


def _block_run(tmp_path: Path) -> tuple[Path, Case]:
    case = replace(
        _case("block-s1-aaaaaa", "block", "dev", {}),
        family="block",
        params={"block_height": 0.2},
        level=Level("block_height", 0.2),
    )
    Manifest("test", Rules(), 0, [case]).save(tmp_path / SUITE_FILE)
    return tmp_path, case


def test_no_snapshot_is_saved_and_nothing_raised_when_no_backend_renders(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    run_dir, case = _block_run(tmp_path)
    monkeypatch.setattr("dimos.navigation.bench.runner.GL_BACKENDS", ("missing",))
    _snapshot(run_dir, case, run_dir / "absent.xml")
    robot = run_dir / "robot.xml"
    robot.write_text("<mujoco/>\n")
    _snapshot(run_dir, case, robot)
    assert sorted(p.name for p in run_dir.iterdir()) == ["robot.xml", SUITE_FILE]


@pytest.mark.self_hosted
def test_the_snapshot_shows_the_goal_and_the_feature_on_a_plain_background(tmp_path: Path) -> None:
    run_dir, case = _block_run(tmp_path)
    scene = block(1, block_height=0.2)
    case = replace(case, feature=(scene.params["block_x"], scene.params["block_y"]))
    Manifest("test", Rules(), 0, [case]).save(run_dir / SUITE_FILE)
    _snapshot(run_dir, case, _go2_model(tmp_path))
    if not snapshot_path(run_dir, case).exists():
        pytest.skip("no GL backend renders here")
    image = cv2.imread(str(snapshot_path(run_dir, case))).astype(int)
    assert image.shape[:2] == SNAPSHOT_PX[::-1]
    blue, green, red = image[:, :, 0], image[:, :, 1], image[:, :, 2]
    assert (green > 2 * np.maximum(red, blue)).sum() > 20
    assert (red > 2 * np.maximum(green, blue)).sum() > 10
    assert (image[0, 0] == BACKGROUND).all() and (image[-1, -1] == BACKGROUND).all()
