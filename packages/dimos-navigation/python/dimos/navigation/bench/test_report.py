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

import base64
from collections import Counter
from dataclasses import replace
import html
import json
import os
from pathlib import Path
import shlex
from typing import Any

import pytest
from typer.testing import CliRunner

pytest.importorskip("dimos.registry.simulation", reason="dimos-simulation is not installed")

from dimos.navigation.bench.cli import app
from dimos.navigation.bench.ground_truth import Difficulty
from dimos.navigation.bench.report import (
    CURVE_PX,
    CURVE_ROW_PX,
    Side,
    by_level,
    by_signature,
    by_stressor,
    compare,
    encountered,
    load,
    load_side,
    render,
    thumbnail,
    to_json,
    write,
)
from dimos.navigation.bench.snapshot import snapshot_path
from dimos.navigation.bench.suite import Case, Level, Manifest, Rules
from dimos.simulation.scenes.procedural import Family, generate


def _case(
    case_id: str, tag: str, clearance: float, level: Level | None = None, seed: int = 1
) -> Case:
    return Case(
        family="office",
        seed=seed,
        params={},
        start=(1.0, 1.0, 0.0),
        goal=(4.0, 1.0, 0.0),
        tag=tag,
        id=case_id,
        split="dev",
        difficulty=Difficulty(clearance, 1, 1.0, 0),
        route_length=3.0,
        scene_digest="",
        level=level,
    )


def _result(case: Case, outcome: str | None, **metrics: object) -> str:
    base = {"signature": None, "spl": None, "arrived_s": None, "final_xy": (4.0, 1.0)}
    return json.dumps(
        {
            "case_id": case.id,
            "tag": case.tag,
            "outcome": outcome,
            "error": None if outcome else "no recording",
            "terminal": "arrived",
            "metrics": {**base, **metrics} if outcome else {},
        }
    )


def _run(
    run: Path,
    cases: list[Case],
    results: list[str],
    suite: str = "test",
    *,
    sampling_seed: int = 0,
    rules: Rules = Rules(),
    **meta: object,
) -> None:
    run.mkdir()
    Manifest(suite, rules, sampling_seed, cases).save(run / "suite.json")
    base = {
        "split": "dev",
        "commit": "same-build",
        "dirty": False,
        "blueprint": "fake",
        "policy": None,
        "overrides": ["--set-x=1"],
        "episodes": len(cases),
        "finished": True,
        "started": 0.0,
        "time": 90.0,
    }
    (run / "run.json").write_text(json.dumps({**base, **meta}))
    (run / "results.jsonl").write_text("\n".join(results))


def test_replay_commands_name_the_episode_of_the_reports_own_run(tmp_path: Path) -> None:
    case = _case("mined-s1-a", "mined", 0.8)
    older, newer = tmp_path / "older run", tmp_path / "newer run"
    for run in (older, newer):
        _run(run, [case], [_result(case, "success")])
    for run in (older, newer):
        command = f"dimos nav-bench replay {shlex.quote(str(run.resolve() / case.id))}"
        assert command in html.unescape(render([load(run)]))


def test_an_interrupted_run_keeps_the_stop_time_it_recorded(tmp_path: Path) -> None:
    case = _case("mined-s1-a", "mined", 0.8)
    stopped, killed = tmp_path / "stopped", tmp_path / "killed"
    _run(stopped, [case], [_result(case, "success")], finished=False, time=90.0)
    _run(killed, [case], [_result(case, "success")], finished=False, time=None)
    for run in (stopped, killed):
        os.utime(run / "results.jsonl", (600.0, 600.0))
    assert load(stopped).run.time == 90.0
    assert load(killed).run.time == 600.0


def test_a_run_carries_its_commit_and_one_recorded_before_that_has_none(tmp_path: Path) -> None:
    case = _case("mined-s1-a", "mined", 0.8)
    old, new = tmp_path / "old", tmp_path / "new"
    _run(old, [case], [_result(case, "success")], commit=None, dirty=None)
    _run(new, [case], [_result(case, "success")], commit="abc123", dirty=True)
    assert (load(old).run.commit, load(old).run.dirty) == (None, None)
    assert (load(new).run.commit, load(new).run.dirty) == ("abc123", True)
    assert render([load(old)]) and render([load(new)])


def test_report_tallies_outcomes_by_stressor_and_signature(tmp_path: Path) -> None:
    cases = [
        _case("mined-s1-a", "mined", 0.8),
        _case("narrow_door-s1-b", "narrow_door", 0.3),
        _case("narrow_door-s2-c", "narrow_door", 0.5),
    ]
    run = tmp_path / "run"
    success = _result(cases[0], "success", spl=0.9, arrived_s=12.0)
    stalled = _result(cases[1], "stalled", signature="local_refused", final_xy=(2.0, 1.5))
    invalid = _result(cases[2], None)
    _run(run, cases, [success, stalled, invalid, stalled, invalid])
    report = load(run)
    assert report.outcomes == ["success", "stalled"]
    assert by_stressor(report)["narrow_door"] == {"stalled": 1}
    assert by_signature(report) == {"local_refused": {"narrow_door": 1}}
    assert report.rows[1].final_xy == (2.0, 1.5)
    assert [(row.case.id, row.error) for row in report.invalid] == [
        ("narrow_door-s2-c", "no recording")
    ]
    page = render([report])
    assert "1 of 2 episodes succeeded, median SPL of successes 0.90" in page
    assert "3 of 3, finished, 1 invalid and not counted" in page
    assert "<summary>Invalid episodes (1)</summary>" in page and "<td>no recording</td>" in page
    assert "<dd>1.5 min</dd>" in page and "<dd>test</dd>" in page
    assert "<td>stalled</td>" in page
    assert f"dimos nav-bench replay {run.resolve() / 'narrow_door-s1-b'}" in page
    assert page.count("<circle") == 2 and '<tfoot><tr><td>all</td><td class="n">2</td>' in page
    assert by_level(report) == [] and "Success against" not in page
    assert (
        encountered(report) is None
        and "excluded from curve" not in page
        and "nearest to feature" not in page
    )
    assert "<summary>Episodes (2)</summary>" in page and "Outcomes by stressor" in page
    assert "<summary>What the outcomes mean</summary>" in page
    assert "<dt>stalled</dt><dd>No arrival, and no motion was commanded for the last 10 s." in page
    write(load_side("run", [run]), run / "report.html")
    assert (run / "report.html").read_text() == page


def test_conflicting_results_in_one_run_are_not_a_tie_between_runs(tmp_path: Path) -> None:
    case = _case("door-s1-a", "door", 0.5)
    run = tmp_path / "run"
    _run(run, [case], [_result(case, "success"), _result(case, None)])
    with pytest.raises(ValueError, match=f"conflicting results for case {case.id}"):
        load_side("runs", [run])


def test_report_gives_the_success_rate_per_level(tmp_path: Path) -> None:
    wins = {0.2: 0, 0.3: 1, 0.4: 2}
    cases, results = [], []
    for value, won in wins.items():
        for k in range(2):
            case = _case(f"gap-s{k}-{value}", "gap", 0.5, Level("goal_clearance", value))
            cases.append(case)
            results.append(
                _result(case, "success")
                if k < won
                else _result(case, "stalled", signature="local_refused")
            )
    run = tmp_path / "run"
    _run(run, cases, results)
    report = load(run)
    levels = by_level(report)
    assert [(row.value, row.n, row.rate) for row in levels] == [
        (0.2, 2, 0.0),
        (0.3, 2, 0.5),
        (0.4, 2, 1.0),
    ]
    assert levels[0].signatures == {"local_refused": 2} and levels[2].signatures == {}
    page = render([report])
    assert "3 of 6 episodes succeeded<" in page
    assert "<h3>Success against goal clearance</h3>" in page and page.count("<rect") == 3
    assert "local_refused 2</td>" in page
    assert ">1/2</text>" in page
    assert "Outcomes by stressor" not in page and "Outcomes against difficulty" not in page


def test_report_counts_near_falls_and_lists_verdict_mismatches(tmp_path: Path) -> None:
    level = Level("door_width", 0.6)
    cases = [_case(f"door-s{k}-a", "door", 0.5, level, seed=k) for k in range(4)]
    results = [
        _result(cases[0], "success"),
        _result(cases[1], "success", trunk_floor_s=0.06),
        _result(
            cases[2],
            "fall",
            trunk_floor_s=2.0,
            contacts={"leg clutter": 3, "foot collided with wall": 1},
        ),
        _result(cases[3], "stuck", mismatch=True),
    ]
    run = tmp_path / "run"
    _run(run, cases, results)
    report = load(run)
    assert [row.case.id for row in report.unexplained] == ["door-s2-a", "door-s3-a"]
    assert by_level(report)[0].unexplained == 2
    assert by_level(report)[0].near_falls == 1
    assert by_level(report)[0].contacts == {
        "leg collided with object": 1,
        "foot collided with wall": 1,
    }
    assert [row.case.id for row in report.mismatches] == ["door-s3-a"]
    assert render([report])


def test_every_signature_of_an_episode_is_counted(tmp_path: Path) -> None:
    level = Level("door_width", 0.6)
    cases = [_case(f"door-s{k}-a", "door", 0.5, level, seed=k) for k in range(3)]
    both = ["commanded_no_progress", "pushing"]
    results = [
        _result(cases[0], "stuck", signature=both[0], signatures=both),
        _result(cases[1], "stuck", signature=both[0], signatures=both[:1]),
        _result(cases[2], "stalled", signature="local_refused"),
    ]
    run = tmp_path / "run"
    _run(run, cases, results)
    report = load(run)
    counted = {"commanded_no_progress": 2, "pushing": 1, "local_refused": 1}
    assert by_level(report)[0].signatures == counted
    assert {name: sum(tags.values()) for name, tags in by_signature(report).items()} == counted
    assert report.unexplained == [] and render([report])


def test_labels_of_levels_too_close_to_read_go_on_a_second_line(tmp_path: Path) -> None:
    cases = [
        _case(f"leg-s1-{value}", "leg", 0.5, Level("leg_width", value))
        for value in (0.01, 0.02, 0.03, 0.6)
    ]
    run = tmp_path / "run"
    _run(run, cases, [_result(case, "success") for case in cases])
    page = render([load(run)])
    first, second = CURVE_PX[1] + 10, CURVE_PX[1] + 10 + CURVE_ROW_PX
    for label, y in (("0.01", first), ("0.02", second), ("0.03", first), ("0.60", first)):
        assert f'y="{y}" text-anchor="middle">{label}</text>' in page
    assert f'<svg width="{CURVE_PX[0]}" height="{CURVE_PX[1] + 48 + CURVE_ROW_PX}"' in page


def test_report_leaves_out_cases_whose_control_never_met_the_feature(tmp_path: Path) -> None:
    nearest = {1: (0.05, True), 2: (0.40, False), 3: (0.10, None)}
    cases, results = [], []
    for seed, (feature_m, met) in nearest.items():
        control = _case(f"leg-s{seed}-ctl", "leg", 0.5, Level("leg_width", 0.0, control=True), seed)
        cases.append(control)
        flag = {} if met is None else {"feature_met": met}
        results.append(_result(control, "success", feature_m=feature_m, **flag))
        for value in (0.02, 0.08):
            case = _case(f"leg-s{seed}-{value}", "leg", 0.5, Level("leg_width", value), seed)
            cases.append(case)
            hit = value == 0.02
            results.append(
                _result(
                    case,
                    "reached_with_collision" if hit else "success",
                    feature_m=0.6,
                    collisions=2 * hit,
                )
            )
    run = tmp_path / "run"
    _run(run, cases, results)
    report = load(run)
    assert encountered(report) == {1, 3}
    levels = by_level(report)
    assert [(row.value, row.n, row.successes, row.not_encountered) for row in levels] == [
        (0.02, 2, 0, 1),
        (0.08, 2, 2, 1),
    ]
    assert [(row.left_out, row.left_out_collisions) for row in levels] == [
        ({"reached_with_collision": 1}, 1),
        ({"success": 1}, 0),
    ]
    page = render([report])
    assert "Feature encountered in 2 of 3 control runs" in page
    assert '<th class="n">excluded from curve</th>' in page and ">0/2</text>" in page
    assert '<td class="n">0.40</td>' in page


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize(
    ("state", "changes"),
    [
        ("met", {}),
        ("missed", {}),
        ("invalid", {}),
        ("unknown", {}),
        ("met", {"commit": "other-build"}),
        ("met", {"commit": None}),
        ("met", {"dirty": True}),
        ("met", {"dirty": None}),
        ("met", {"policy": "other.bin"}),
        ("met", {"blueprint": "other"}),
        ("met", {"overrides": ["--set-x=2"]}),
        ("met", {"rules": Rules(timeout_base_s=40.0)}),
    ],
)
def test_narrow_retry_uses_only_its_latest_matching_control(
    tmp_path: Path, reverse: bool, state: str, changes: dict[str, Any]
) -> None:
    control = _case("pole-ctl", "pole_width", 0.5, Level("pole_width", 0.0, control=True))
    level = _case("pole-level", "pole_width", 0.5, Level("pole_width", 0.04))
    original, retry, check = (tmp_path / name for name in ("original", "retry", "check"))
    eligible = state == "met" and not changes
    _run(
        original,
        [control, level],
        [_result(control, "success", feature_met=not eligible), _result(level, "fall")],
    )
    _run(retry, [level], [_result(level, "success")], "retry", started=1.0)
    met = None if state == "unknown" else state == "met"
    result = _result(control, None if state == "invalid" else "success", feature_met=met)
    _run(check, [control], [result], "check", sampling_seed=0, started=2.0, **changes)
    order = [check, retry, original] if reverse else [original, retry, check]
    side = load_side("runs", order)
    reports = {report.suite: report for report in side.reports}
    assert set(reports) == {"retry", "check"}
    page = html.unescape(render([reports["retry"]]))
    assert ("<h3>Success against pole width</h3>" in page) == eligible
    assert (">1/1</text>" in page) == eligible
    if changes:
        assert str(retry.resolve() / level.id) in page and "no matching result" in page
        # The control and treatment still pair by ID and scene across sides.
        assert len(compare(load_side("base", [original]), side).pairs) == 2

        # A second seed admits this level without resolving the first seed's encounter.
        matched = tmp_path / "matched"
        other = replace(control, id="other-ctl", seed=2)
        treatment = replace(level, id="other-level", seed=2)
        _run(
            matched,
            [other, treatment],
            [_result(other, "success", feature_met=True), _result(treatment, "fall")],
            "retry",
        )
        mixed = load_side("runs", [*order, matched])
        section = render([next(report for report in mixed.reports if report.suite == "retry")])
        assert ">0/1</text>" in section and "no matching result" in section
        assert '<th class="n">excluded from curve</th>' in section
        assert '<td class="n">success 1</td>' in section and "not encountered" not in section
    else:
        assert f"{state} ({check.resolve() / control.id})" in page
    if state == "unknown":
        both = render(side.reports)
        assert '<td class="n">1 unknown</td>' in both
        assert "Feature encounter unknown for 1 control run" in both
        assert "Feature encountered in 0 of 1 control runs" not in both
    assert "control runs" not in page
    assert (side.cases, side.replaced) == (2, 2)


@pytest.mark.parametrize("missing", [False, True])
@pytest.mark.parametrize("reverse", [False, True])
def test_report_globs_do_not_pool_sampled_controls(
    tmp_path: Path, missing: bool, reverse: bool
) -> None:
    control = _case("a-control", "pole_width", 0.5, Level("pole_width", 0.0, control=True))
    treatment = _case("a-level", "pole_width", 0.5, Level("pole_width", 0.04))
    other = replace(control, id="b-control", start=(2.0, 1.0, 0.0))
    new, base = tmp_path / "new", tmp_path / "base"
    for group in (new, base):
        group.mkdir()
        (group / "manifest.json").write_text("{}")
    old, selected, check = new / "old", new / "selected", new / "check"
    _run(old, [treatment], [_result(treatment, "fall")], "pole_width", commit="old-head")
    results = [_result(treatment, "success")]
    if not missing:
        results.append(_result(control, "success", feature_met=False))
    _run(
        selected,
        [control, treatment],
        results,
        "pole_width",
        episodes=len(results),
        started=30.0,
        commit="winner-head",
        policy="winner-policy",
    )
    _run(check, [other], [_result(other, "success", feature_met=True)], "renamed", sampling_seed=7)
    assert by_level(load(selected)) == []
    alias = new / "alias"
    alias.symlink_to(selected, target_is_directory=True)
    _run(
        base / "reference",
        [control, treatment],
        [_result(control, "success", feature_met=True), _result(treatment, "fall")],
    )
    runs = [str(new), str(new / "*"), str(alias), str(selected)]
    baseline = [str(base), str(base / "*")]
    if reverse:
        runs.reverse()
        baseline.reverse()
    args = ["report", *runs, "--baseline", baseline[0], "--baseline", baseline[1]]
    cli = CliRunner().invoke(app, args)
    assert cli.exit_code == 0, cli.output
    page = html.unescape((new / "report.html").read_text())
    section = page.split('<h2 id="pole_width">')[1].split("<h2")[0]
    assert "<h3>Success against pole width</h3>" not in section
    assert ">1/1</text>" not in section
    assert "<dt>commit</dt><dd>winner-head</dd>" in section
    assert "<dt>policy</dt><dd>winner-policy</dd>" in section
    assert str(selected.resolve() / treatment.id) in section
    if missing:
        assert "no matching result" in section and "control runs" not in section
    else:
        assert "Feature encountered in 0 of 1 control runs" in section
    # Pairing compares valid attempts by ID and scene, independently of curve eligibility.
    numbers = json.loads((new / "report.html.json").read_text())
    assert len(numbers["new"]["runs"]) == 3 and len(numbers["base"]["runs"]) == 1
    assert (numbers["new"]["replaced"], numbers["base"]["replaced"]) == (1, 0)
    assert numbers["summary"]["cases"] == (1 if missing else 2)
    assert numbers["left_out"]["new"] == {"only on this side": 1}
    assert numbers["left_out"]["base"] == ({"only on this side": 1} if missing else {})
    (changed,) = numbers["changed"]
    assert changed["case"] == treatment.id
    assert changed["new"]["episode"] == str(selected.resolve() / treatment.id)


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("changed", [False, True])
@pytest.mark.parametrize("narrow", [False, True])
def test_control_retry_must_match_the_frozen_control_scene(
    tmp_path: Path, reverse: bool, changed: bool, narrow: bool
) -> None:
    control = replace(
        _case("pole-ctl", "pole_width", 0.5, Level("pole_width", 0.0, control=True)),
        scene_digest="original-control",
    )
    level = replace(
        _case("pole-level", "pole_width", 0.5, Level("pole_width", 0.04)),
        scene_digest="treatment",
    )
    door = _case("door", "door_width", 0.5, Level("door_width", 0.6))
    original, check, doors = (tmp_path / name for name in ("original", "check", "doors"))
    # An older positive must not rescue a later incompatible control with the very same ID.
    _run(
        original,
        [control, level],
        [_result(control, "success", feature_met=True), _result(level, "success")],
        "pole_width",
    )
    _run(doors, [door], [_result(door, "success")], "door_width")
    base = load_side("base", [original, doors])
    winner = replace(control, scene_digest="other-control") if changed else control
    _run(check, [winner], [_result(winner, "success", feature_met=True)], "check", started=2.0)
    paths = [original, doors, check]
    if narrow:
        # Without a local declaration the two manifests must agree on one frozen control.
        retry = tmp_path / "retry"
        _run(retry, [level], [_result(level, "success")], "pole_width", started=1.0)
        paths.append(retry)
    side = load_side("new", reversed(paths) if reverse else paths)
    reports = {report.suite: report for report in side.reports}
    page = html.unescape(render([reports["pole_width"]]))
    assert (">1/1</text>" in page) == (not changed)
    assert ("no matching result" in page) == changed
    assert (f"met ({check.resolve() / control.id})" in page) == (not changed)
    assert ">1/1</text>" in render([reports["door_width"]])

    # The treatment itself is still a valid pair. Only the changed control is excluded.
    numbers = to_json(compare(base, side))
    assert numbers["scene_differs"] == ([control.id] if changed else [])
    excluded = {"scene differs": 1} if changed else {}
    assert numbers["left_out"] == {"base": excluded, "new": excluded}
    summary = numbers["summary"]
    assert isinstance(summary, dict) and summary["cases"] == (2 if changed else 3)


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("changed", [False, True])
def test_treatment_only_retry_requires_the_same_frozen_scene(
    tmp_path: Path, reverse: bool, changed: bool
) -> None:
    control = replace(
        _case("pole-ctl", "pole_width", 0.5, Level("pole_width", 0.0, control=True)),
        scene_digest="control",
    )
    level = replace(
        _case("pole-level", "pole_width", 0.5, Level("pole_width", 0.04)),
        scene_digest="original-level",
    )
    door = _case("door", "door_width", 0.5, Level("door_width", 0.6))
    original, retry, doors = (tmp_path / name for name in ("original", "retry", "doors"))
    _run(
        original,
        [control, level],
        [_result(control, "success", feature_met=True), _result(level, "fall")],
    )
    _run(doors, [door], [_result(door, "success")], "door_width")
    winner = replace(level, scene_digest="other-level") if changed else level
    _run(retry, [winner], [_result(winner, "success")], "retry", started=1.0)
    paths = [original, retry, doors]
    side = load_side("new", reversed(paths) if reverse else paths)
    reports = {report.suite: report for report in side.reports}
    page = html.unescape(render([reports["retry"]]))
    assert str(retry.resolve() / level.id) in page
    assert (f"met ({original.resolve() / control.id})" in page) == (not changed)
    assert ("no matching result" in page) == changed
    assert (">1/1</text>" in page) == (not changed)
    assert ">1/1</text>" in render([reports["door_width"]])

    numbers = to_json(compare(load_side("base", [original, doors]), side))
    assert numbers["scene_differs"] == ([level.id] if changed else [])
    excluded = {"scene differs": 1} if changed else {}
    assert numbers["left_out"] == {"base": excluded, "new": excluded}
    summary = numbers["summary"]
    assert isinstance(summary, dict) and summary["cases"] == (2 if changed else 3)


def test_control_declared_but_never_run_excludes_only_its_probe(tmp_path: Path) -> None:
    control = _case("a-control", "custom", 0.5, Level("width", 0.0, control=True))
    treatment = _case("a-level", "custom", 0.5, Level("width", 0.04))
    door = _case("door", "door_width", 0.5, Level("door_width", 0.6))
    _run(tmp_path / "partial", [control, treatment], [_result(treatment, "success")], episodes=1)
    _run(tmp_path / "door", [door], [_result(door, "success")], "door_width")
    reports = {report.suite: report for report in load_side("runs", [tmp_path]).reports}
    assert encountered(reports["test"]) == set() and by_level(reports["test"]) == []
    assert "no matching result" in render([reports["test"]])
    assert encountered(reports["door_width"]) is None
    assert ">1/1</text>" in render([reports["door_width"]])


@pytest.mark.parametrize("other_start", [1.0, 2.0])
def test_missing_control_cannot_be_replaced_by_a_different_id(
    tmp_path: Path, other_start: float
) -> None:
    control = _case("expected", "pole_width", 0.5, Level("pole_width", 0.0, control=True))
    level = _case("level", "pole_width", 0.5, Level("pole_width", 0.04))
    other = replace(control, id="other", start=(other_start, 1.0, 0.0))
    _run(tmp_path / "a", [control, level], [_result(level, "success")], episodes=1)
    _run(tmp_path / "b", [other], [_result(other, "success", feature_met=True)])
    (report,) = load_side("runs", [tmp_path]).reports
    assert by_level(report) == []
    assert "no matching result" in render([report])


def test_mixed_sources_count_control_runs_and_allow_a_moving_leg_target(tmp_path: Path) -> None:
    control = replace(
        _case("leg-control", "leg_width", 0.5, Level("leg_width", 0.0, control=True)),
        family="table",
        feature=(2.0, 1.0),
    )
    leg = replace(
        control, id="leg", level=Level("leg_width", 0.04), feature=(2.02, 1.0), goal=(4.0, 1.1, 0.0)
    )
    other = replace(control, id="other", start=(1.2, 1.0, 0.0))
    _run(
        tmp_path / "first",
        [control, leg],
        [_result(control, "success", feature_met=True), _result(leg, "success")],
        commit="first-build",
    )
    _run(
        tmp_path / "second",
        [other],
        [_result(other, "success", feature_met=True)],
        started=10.0,
        commit="second-build",
    )
    (report,) = load_side("runs", [tmp_path]).reports
    page = render([report])
    assert "3 latest attempts from 2 runs" in page and "3 of 1" not in page
    assert "first-build" in page and "second-build" in page
    assert "Feature encountered in 2 of 2 control runs" in page
    assert ">1/1</text>" in page


def test_one_report_covers_every_suite_run_under_the_directory(tmp_path: Path) -> None:
    plain = _case("door-s1-a", "door", 0.5, Level("door_width", 0.6))
    _run(tmp_path / "door_width", [plain], [_result(plain, "success")], "door_width")
    control = _case("leg-s1-ctl", "leg", 0.5, Level("leg_width", 0.0, control=True))
    leg = _case("leg-s1-b", "leg", 0.5, Level("leg_width", 0.02))
    _run(
        tmp_path / "leg_width",
        [control, leg],
        [
            _result(control, "success", feature_m=0.05, feature_met=True),
            _result(leg, "stuck", feature_m=0.3, feature_met=False),
        ],
        "leg_width",
    )
    (tmp_path / "leg_width.json").write_text("{}")
    page = write(load_side("runs", [tmp_path]), tmp_path / "report.html").read_text()
    assert "Navigation Sim Results" in page
    assert '<a href="#door_width">door_width</a>' in page
    assert (
        '<td class="n">2 of 2</td><td class="n">1</td><td class="n"></td><td class="n">1 of 1</td>'
        in page
    )
    assert page.index('<h2 id="door_width">') < page.index('<h2 id="leg_width">')
    assert "<h3>Success against door width</h3>" in page
    assert "<h3>Success against leg width</h3>" in page
    assert page.count("<summary>Episodes") == 2 and page.count("<script>") == 1

    missed = replace(control, id="leg-s2-ctl", seed=2)
    unknown = replace(control, id="leg-s3-ctl", seed=3)
    _run(
        tmp_path / "more",
        [missed, unknown],
        [_result(missed, "success", feature_met=False), _result(unknown, "success")],
        "leg_width",
    )
    mixed = render(load_side("runs", [tmp_path]).reports)
    assert '<td class="n">1 of 2 measured, 1 unknown</td>' in mixed
    assert "Feature encountered in 1 of 2 measured control runs (1 unknown)" in mixed


def test_a_case_run_again_keeps_the_attempt_that_started_last(tmp_path: Path) -> None:
    boxes = _case("boxes-s1-a", "clutter_count", 0.5, Level("clutter_count", 10.0))
    other = replace(boxes, id="boxes-s2-b", seed=2)
    cases = [boxes, other]
    first, again = tmp_path / "z-first", tmp_path / "a-again"
    _run(first, cases, [_result(boxes, "stuck"), _result(other, None)], boxes.tag, started=100.0)
    _run(again, cases, [_result(other, "success"), _result(boxes, "fall")], "smoke", started=200.0)
    older = tmp_path / "older"
    _run(older, [boxes], [_result(boxes, "success")], boxes.tag, started=50.0, time=900.0)
    side = load_side("runs", [tmp_path])
    (report,) = side.reports
    assert [(row.case.id, row.outcome) for row in report.rows] == [
        (boxes.id, "fall"),
        (other.id, "success"),
    ]
    assert report.invalid == [] and report.run_dir == again
    assert report.run.started == 200.0 and report.run.episodes == 2
    base = load_side("base", [first])
    comparison = compare(base, side)
    page = render([report], comparison)
    assert "<dt>episodes</dt><dd>2 of 2, finished" in page
    assert "<dt>suite</dt><dd>smoke</dd>" in page
    assert ">clutter count</text>" in page and ">10</text>" in page
    assert '<th class="n">clutter count</th>' in page
    assert 'data-probe="clutter_count" hidden><td>10</td>' in page
    assert 'data-sort="10.0">10</td>' in page
    assert (side.cases, side.replaced) == (2, 3)
    assert '<td>superseded attempts</td><td class="text">0</td><td class="text">3</td>' in page
    new = to_json(comparison)["new"]
    assert isinstance(new, dict) and new["replaced"] == 3

    # A differently named suite can rerun a case, regardless of folder name or input order.
    smoke_dir = tmp_path / "a-smoke"
    _run(smoke_dir, [other], [_result(other, None)], "check", started=300.0)
    side = load_side("runs", [tmp_path])
    assert (side.cases, side.replaced) == (2, 4)
    reports = {report.suite: report for report in side.reports}
    assert [row.case.id for row in reports["check"].invalid] == [other.id]
    assert [(row.case.id, row.outcome) for row in reports["smoke"].rows] == [(boxes.id, "fall")]

    # Renaming folders or changing input order must not flip pass/fail or leave empty suites.
    before = to_json(compare(base, side))
    renamed = smoke_dir.rename(tmp_path / "z-smoke")
    after = to_json(compare(base, load_side("runs", [renamed, again, first, older])))
    assert (after["summary"], after["left_out"]) == (before["summary"], before["left_out"])

    _run(
        tmp_path / "b-full",
        cases,
        [_result(boxes, "success"), _result(other, "fall")],
        "full",
        started=400.0,
    )
    superseded = load_side("runs", [tmp_path])
    assert [report.suite for report in superseded.reports] == ["full"]
    assert [(row.case.id, row.outcome) for row in superseded.reports[0].rows] == [
        (boxes.id, "success"),
        (other.id, "fall"),
    ]
    assert (superseded.cases, superseded.replaced) == (2, 6) and render(superseded.reports)


@pytest.mark.parametrize(
    ("tag", "variable"),
    [
        ("hidden_clutter", "hidden_clutter"),
        ("hidden_clutter", "clutter_count"),
        ("corridor_turn", "corridor_width"),
        ("corridor_width", "clutter_count"),
    ],
)
def test_renamed_retries_do_not_share_a_curve_across_probes_or_variables(
    tmp_path: Path, tag: str, variable: str
) -> None:
    corridor = _case("corridor-1", "corridor_width", 0.5, Level("corridor_width", 1.0))
    other = _case("hidden-1", tag, 0.5, Level(variable, 1.0))
    originals = []
    for case, outcome in ((corridor, "success"), (other, "fall")):
        original = tmp_path / case.id
        originals.append(original)
        prior = "success" if tag == corridor.tag else outcome
        _run(original, [case], [_result(case, prior)], case.tag)
        _run(tmp_path / f"retry-{case.id}", [case], [_result(case, outcome)], "smoke", started=1.0)

    side = load_side("runs", [tmp_path])
    (report,) = side.reports
    assert (report.suite, side.cases, side.replaced) == ("smoke", 2, 2)
    assert by_stressor(report)[corridor.tag]["success"] == 1
    assert by_stressor(report)[tag]["fall"] == 1
    assert by_level(report) == []
    page = write(side, tmp_path / "report.html", load_side("base", originals)).read_text()
    assert "1 of 2 episodes succeeded" in page and "Success against" not in page
    assert "corridor width 1.00 m" in page and ">1/2</text>" not in page
    if variable == "clutter_count":
        assert "clutter count 1</td>" in page
    numbers = json.loads((tmp_path / "report.html.json").read_text())
    assert numbers["summary"]["cases"] == 2
    if tag == corridor.tag:
        (changed,) = numbers["changed"]
        assert (changed["variable"], changed["level"]) == (variable, 1.0)
        assert numbers["probes"][0]["comparable"] is False
        assert numbers["probes"][0]["levels"] == [] and 'class="level"' not in page
        assert 'class="bar"' not in page and 'data-sort="1.0">clutter count 1</td>' in page
    else:
        assert all(probe["comparable"] is True for probe in numbers["probes"])
        assert [probe["levels"][0]["cases"] for probe in numbers["probes"]] == [1, 1]
        assert 'class="bar"' in page


def test_scoring_limits_follow_the_retained_runs_and_baseline(tmp_path: Path) -> None:
    # Six flips would be significant if the scoring rules matched.
    repeated = [
        _case(f"door-{seed}", "door", 0.5, Level("door_width", 0.6), seed) for seed in range(6)
    ]
    retained = replace(repeated[0], id="retained", seed=6)
    failures = [_result(case, "stalled") for case in repeated]
    successes = [_result(case, "success") for case in repeated]
    original, retry = tmp_path / "original", tmp_path / "retry"
    _run(original, [*repeated, retained], [*failures, _result(retained, "stalled")])
    _run(retry, repeated, successes, started=1.0, rules=Rules(stalled_s=5.0))
    side = load_side("mixed", [tmp_path])
    (report,) = side.reports
    assert by_level(report) == [] and (side.cases, side.replaced) == (7, 6)
    standalone = render(side.reports)
    assert "last 5 s." in standalone and "last 10 s." in standalone
    base = load_side("base", [original])
    out = tmp_path / "report.html"
    sidecar = tmp_path / "report.html.json"
    for new in (side, load_side("retry", [retry])):
        page = html.unescape(write(new, out, base).read_text())
        numbers = json.loads(sidecar.read_text())
        assert any("Scoring rules differ" in warning for warning in numbers["warnings"])
        (probe,) = numbers["probes"]
        assert not probe["comparable"] and probe["levels"] == []
        assert probe["p"] is None and probe["verdict"] == "not comparable"
        assert probe["became_success"] == len(numbers["changed"]) == 6
        assert numbers["summary"]["probes_better"] == 0
        assert numbers["summary"]["cases"] == new.cases
        assert "not comparable" in page and 'class="chip better"' not in page
        assert 'class="bar"' not in page and ">0.031<" not in page
        glossary = page.split("<summary>What the outcomes mean</summary>")[1].split("</details>")[0]
        for path, seconds in ((original, 10), (retry, 5)):
            limits = glossary.split(f"<code>{path.resolve()}</code>")[1].split("</dl>")[0]
            assert f"last {seconds} s." in limits
    assert "last 10 s." not in render([load(retry)])

    # A completely superseded run must not trigger the warning.
    old = tmp_path / "old"
    _run(old, repeated, failures)
    matched_base = tmp_path / "matched-base"
    _run(matched_base, repeated, failures, rules=Rules(stalled_s=5.0))
    page = write(load_side("new", [old, retry]), out, load_side("base", [matched_base])).read_text()
    matched = json.loads(sidecar.read_text())
    assert not any("Scoring rules differ" in warning for warning in matched["warnings"])
    assert matched["summary"]["probes_better"] == 1 and 'class="chip better"' in page
    assert matched["probes"][0]["p"] == 0.03125


def test_load_side_refuses_tied_start_times_for_a_repeated_case(tmp_path: Path) -> None:
    repeated = _case("door-s1-a", "door", 0.5)
    other = _case("door-s2-b", "door", 0.5)
    first, second = tmp_path / "a-pass", tmp_path / "z-fail"
    _run(first, [repeated], [_result(repeated, "success")], "doors", started=100.0, time=150.0)
    _run(
        second,
        [repeated, other],
        [_result(repeated, "fall"), _result(other, "success")],
        "smoke",
        started=100.0,
        time=250.0,
    )
    with pytest.raises(ValueError, match=repeated.id):
        load_side("runs", [tmp_path])
    cli = CliRunner().invoke(app, ["report", str(first), str(second)])
    assert cli.exit_code == 2 and repeated.id in cli.output

    # A strictly newer attempt resolves the tie on the repeated case.
    newer = tmp_path / "m-newer"
    _run(newer, [repeated], [_result(repeated, "stuck")], "doors", started=200.0)
    side = load_side("runs", [second, first, newer])
    assert {row.case.id: row.outcome for report in side.reports for row in report.rows} == {
        repeated.id: "stuck",
        other.id: "success",
    }
    assert (side.cases, side.replaced) == (2, 2)


@pytest.mark.parametrize(("tag", "label"), [("door", "0.60 m"), ("clutter_count", "0.6")])
def test_a_baseline_comparison_is_written_with_its_numbers(
    tmp_path: Path, tag: str, label: str
) -> None:
    # A legacy tag can use the variable's unit. A conflicting tag cannot turn 0.6 into a count.
    cases = [
        _case("door-s1-a", tag, 0.5, Level("door_width", 0.0, control=True)),
        _case("door-s1-b", tag, 0.5, Level("door_width", 0.6)),
        _case("door-s2-b", tag, 0.5, Level("door_width", 0.6), seed=2),
    ]
    base_outcomes, new_outcomes = ("success", "stuck", "fall"), ("success", "success", None)
    base_group = tmp_path / "base_group"
    base_group.mkdir()
    base_dir = base_group / "base"
    _run(
        base_dir,
        cases,
        [_result(case, outcome) for case, outcome in zip(cases, base_outcomes, strict=True)],
    )
    _run(tmp_path / "new", cases, [_result(c, o) for c, o in zip(cases, new_outcomes, strict=True)])
    alias = base_group / "latest"
    alias.symlink_to(base_dir, target_is_directory=True)
    alternate = base_group / "BASE"
    if not alternate.is_dir():  # On case-sensitive volumes, exercise a second symlink hop.
        alternate.symlink_to(alias, target_is_directory=True)
    base = load_side("main", [alias, base_group, base_dir, alternate])
    assert [run.run_dir for run in base.runs] == [base_dir]
    new = load_side("pr", [tmp_path / "new"])
    out = write(new, tmp_path / "page" / "report.html", base)
    page = out.read_text()
    assert f'data-probe="{tag}" hidden><td>{label}</td>' in page
    assert f'data-sort="0.6">{label}</td>' in page
    if tag == "clutter_count":
        assert '<th class="n">door width</th>' in page and '<td class="n">0.6</td>' in page
    numbers = json.loads((tmp_path / "page" / "report.html.json").read_text())
    assert out.exists() and numbers == json.loads(json.dumps(to_json(compare(base, new))))
    assert len(numbers["base"]["runs"]) == 1
    assert numbers["base"]["replaced"] == 0
    assert numbers["summary"]["cases"] == 2 and numbers["left_out"]["new"] == {"invalid": 1}
    assert [c["case"] for c in numbers["changed"]] == ["door-s1-b"]


def _probe_case(family: Family, seed: int, param: str, value: float) -> Case:
    return replace(
        _case(f"{family}-s{seed}-{value}", family, 0.5, Level(param, value), seed),
        family=family,
        params={param: value},
        start=(2.0, 3.0, 0.5),
        goal=(6.0, 4.0, 0.0),
        scene_digest=generate(family, seed, **{param: value}).digest(),
    )


def test_thumbnail_is_the_lowest_seed_room_at_the_middle_level(tmp_path: Path) -> None:
    cases = [
        replace(_probe_case("table", seed, "leg_width", value), feature=(4.0, 3.5))
        for seed in (2, 1)
        for value in (0.02, 0.06, 0.2)
    ]
    run = tmp_path / "run"
    _run(run, cases, [_result(case, "success") for case in cases])
    picture = thumbnail(load(run))
    assert picture is not None
    scene = generate("table", 1, leg_width=0.06)
    assert Counter((s.kind, s.raised) for s in picture.shapes) == {
        ("wall", False): 4,
        ("clutter", False): 4,
        ("clutter", True): 1,
    }
    assert picture.shapes[-1].raised
    assert (picture.start, picture.goal, picture.feature) == (
        (2.0, 3.0, 0.5),
        (6.0, 4.0),
        (4.0, 3.5),
    )
    low, high = scene.bounds()
    assert picture.bounds == (low[0], low[1], high[0], high[1])
    legs = [s.rect for s in picture.shapes if s.kind == "clutter" and not s.raised]
    x, y = scene.params["table_x"], scene.params["table_y"]
    assert min(legs)[:2] == pytest.approx((x, y)) and all(
        abs(r[2] - r[0] - 0.06) < 1e-9 for r in legs
    )
    assert picture.image is None and render([load(run)])
    saved = snapshot_path(run, cases[4])
    saved.write_bytes(b"png")
    snapshot_path(run, cases[0]).write_bytes(b"another room")
    shown = thumbnail(load(run))
    assert shown is not None and shown.image == base64.b64encode(b"png").decode()
    assert shown.bounds == picture.bounds and render([load(run)])


def test_a_door_lintel_is_raised_and_the_wall_beside_it_is_not(tmp_path: Path) -> None:
    case = _probe_case("doorway", 1, "door_width", 0.6)
    run = tmp_path / "run"
    _run(run, [case], [_result(case, "success")])
    picture = thumbnail(load(run))
    assert picture is not None and picture.feature is None
    (lintel,) = [s.rect for s in picture.shapes if s.raised]
    (door,) = generate("doorway", 1, door_width=0.6).doors
    assert abs(lintel[1] - door.start) < 1e-9 and abs(lintel[3] - lintel[1] - 0.6) < 1e-9
    assert Counter(s.kind for s in picture.shapes) == {"wall": 7}


def test_no_thumbnail_for_a_scene_that_is_not_the_one_that_ran(tmp_path: Path) -> None:
    probe = _probe_case("block", 1, "block_height", 0.2)
    drifted = replace(probe, scene_digest="older")
    unknown = replace(probe, params={"removed": 1.0})
    plain = _case("mined-s1-a", "mined", 0.8)
    for name, case in (("drifted", drifted), ("unknown", unknown), ("plain", plain)):
        _run(tmp_path / name, [case], [_result(case, "success")])
        report = load(tmp_path / name)
        assert thumbnail(report) is None and render([report])


def _control_retry(original: Path, later: Path, other: Path) -> Case:
    control = _case("pole-ctl", "pole_width", 0.5, Level("pole_width", 0.0, control=True))
    level = _case("pole-level", "pole_width", 0.5, Level("pole_width", 0.04))
    _run(
        original,
        [control, level],
        [_result(control, "success", feature_met=True), _result(level, "success")],
    )
    _run(later, [control], [_result(control, "success", feature_met=False)], started=1.0)
    # A different outcome puts the winning control's path in the comparison on either side.
    _run(other, [control], [_result(control, "fall", feature_met=False)])
    return control


def _assert_latest_control(
    page: Path, side: str, original: Path, later: Path, control: Case
) -> None:
    sidecar = page.with_suffix(".html.json")
    numbers = json.loads(sidecar.read_text())
    history = [run["path"] for run in numbers[side]["runs"]]
    assert history == [str(original.resolve(strict=True)), str(later.resolve(strict=True))]
    assert numbers[side]["replaced"] == 1
    (changed,) = numbers["changed"]
    assert changed["case"] == control.id
    episode = later.resolve(strict=True) / control.id
    assert changed[side]["episode"] == str(episode)
    content = html.unescape(page.read_text())
    assert all(f"<code>{path}</code>" in content for path in history)
    if side == "new":
        assert ">1/1</text>" not in content
        assert f"missed ({episode})" in content


@pytest.mark.parametrize(
    ("pattern", "side"),
    [
        ("", "new"),
        ("*", "new"),
        ("*/", "new"),
        ("*/run", "new"),
        ("*/", "base"),
        ("*/run", "base"),
    ],
)
def test_report_cannot_skip_a_later_control_on_stat_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, pattern: str, side: str
) -> None:
    root = tmp_path / "runs"
    root.mkdir()
    (root / ".hidden").mkdir()  # '*' must not select this unrelated directory.
    original, later = root / "original", root / "later"
    if pattern == "*/run":
        (root / "empty").mkdir()  # No run under this sibling.
        (root / "manifest.json").touch()
        original.mkdir()
        later.mkdir()
        original, later = original / "run", later / "run"
    other = tmp_path / "other"
    control = _control_retry(original, later, other)
    blocked = later if pattern else later / "results.jsonl"
    injected = False

    real_stat = Path.stat

    def fail_once(path: Path, *args: Any, **kwargs: Any) -> os.stat_result:
        nonlocal injected
        if path == blocked and not injected:
            injected = True
            raise OSError("metadata unavailable")
        return real_stat(path, *args, **kwargs)

    page = tmp_path / "report.html"
    sidecar = tmp_path / "report.html.json"
    page.write_bytes(b"previous html")
    sidecar.write_bytes(b"previous json")
    selected = os.path.join(str(root), pattern) if pattern else str(root)
    new, base = (selected, str(other)) if side == "new" else (str(other), selected)
    args = ["report", new, "--baseline", base, "--out", str(page)]
    with monkeypatch.context() as mp:
        mp.setattr(Path, "stat", fail_once)
        refused = CliRunner().invoke(app, args)
    assert injected and refused.exit_code == 2 and "metadata unavailable" in refused.output
    assert page.read_bytes() == b"previous html"
    assert sidecar.read_bytes() == b"previous json"
    retry = CliRunner().invoke(app, args)
    assert retry.exit_code == 0, retry.output
    _assert_latest_control(page, side, original, later, control)


def _seed_reports(*directories: Path) -> dict[Path, bytes]:
    saved: dict[Path, bytes] = {}
    for directory in directories:
        for name in ("report.html", "report.html.json"):
            path = directory / name
            saved[path] = f"prior {len(saved)}".encode()
            path.write_bytes(saved[path])
    return saved


def _retry_after_link_error(
    monkeypatch: pytest.MonkeyPatch, alias: Path, args: list[str], page: Path
) -> None:
    saved = _seed_reports(page.parent, page.parent.parent)
    readlink = os.readlink
    injected = False

    def fail_once(path: str | bytes, **kwargs: Any) -> str | bytes:
        nonlocal injected
        if not injected and Path(os.path.abspath(os.fsdecode(path))) == alias:
            injected = True
            raise OSError("link metadata unavailable")
        return readlink(path, **kwargs)

    with monkeypatch.context() as mp:
        mp.setattr(os, "readlink", fail_once)
        refused = CliRunner().invoke(app, args)
    assert injected and refused.exit_code == 2 and "link metadata unavailable" in refused.output
    assert {path: path.read_bytes() for path in saved} == saved
    retry = CliRunner().invoke(app, args)
    assert retry.exit_code == 0, retry.output
    assert {path for path, data in saved.items() if path.read_bytes() != data} == {
        page,
        page.with_suffix(".html.json"),
    }


@pytest.mark.parametrize(
    ("inputs", "parent"),
    [
        (["runs/*/"], "runs"),
        (["runs/*/", "latest"], "runs"),
        (["latest", "runs/*/"], "Runs"),
        (["runs/*/", "latest"], "Runs"),
        (["runs/original", "Runs/later"], "Runs"),
    ],
)
def test_report_defaults_to_the_common_physical_directory(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, inputs: list[str], parent: str
) -> None:
    root = tmp_path.resolve(strict=True)
    monkeypatch.chdir(root)
    runs, target = root / "runs", root / parent
    runs.mkdir()
    target.mkdir(exist_ok=True)  # On case-sensitive volumes, Runs and runs are distinct.
    shared = runs.samefile(target)
    original, later = runs / "original", target / "later"
    control = _control_retry(original, later, root / "other")
    (original / control.id).mkdir()
    (later / control.id).mkdir()
    alias = root / "latest"
    alias.symlink_to(later, target_is_directory=True)
    assert alias.samefile(later)
    saved = _seed_reports(runs, root) if shared else _seed_reports(runs, target, root)

    args = ["report", *inputs, "--new-label", "trial", "--baseline", "other"]
    result = CliRunner().invoke(app, args)
    assert result.exit_code == 0, result.output
    page = (runs if shared else root) / "report.html"
    sidecar = page.with_suffix(".html.json")
    assert {path for path, data in saved.items() if path.read_bytes() != data} == {page, sidecar}
    winner = Path(json.loads(sidecar.read_text())["changed"][0]["new"]["episode"])
    assert winner.samefile(later / control.id)
    _assert_latest_control(page, "new", original, winner.parent, control)


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize(
    ("others", "folder"),
    [(["late"], "late"), (["early"], ""), (["batch/early"], ""), (["late", "batch/early"], "")],
)
def test_report_matches_ancestors_at_different_depths(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, reverse: bool, others: list[str], folder: str
) -> None:
    # Model two mount points without requiring a second mount or writing a report.
    runs = tmp_path / "runs"
    alias = tmp_path / "volume" / "data" / "runs"
    alias.parent.mkdir(parents=True)
    for name in ("late", "early", "batch/early"):
        (runs / name).mkdir(parents=True)
    stat = Path.stat

    def mounted_stat(path: Path, *args: Any, **kwargs: Any) -> os.stat_result:
        if path.is_relative_to(alias):
            path = runs / path.relative_to(alias)
        return stat(path, *args, **kwargs)

    roots = [runs / "late", *(alias / name for name in others)]
    if reverse:
        roots.reverse()
    expected = (alias if reverse else runs) / folder
    with monkeypatch.context() as mp:
        mp.setattr(Path, "stat", mounted_stat)
        assert Side("trial", [], [], roots).default_output == expected / "report.html"


@pytest.mark.parametrize("discovered", [False, True])
def test_report_checks_run_alias_before_choosing_default_output(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, discovered: bool
) -> None:
    root = tmp_path.resolve(strict=True)
    monkeypatch.chdir(root)
    runs = root / "runs"
    runs.mkdir()
    original = runs / "original"
    if discovered:
        # The group remains the destination even when a suite is stored elsewhere.
        later, alias = root / "later", runs / "latest"
        args = ["report", "runs", "--baseline", "other"]
    else:
        # The glob already selected both runs. The duplicate still affects the common path.
        later, alias = runs / "later", root / "latest"
        args = ["report", "runs/*/", "latest", "--new-label", "trial", "--baseline", "other"]
    control = _control_retry(original, later, root / "other")
    alias.symlink_to(later, target_is_directory=True)
    page = runs / "report.html"
    _retry_after_link_error(monkeypatch, alias, args, page)
    _assert_latest_control(page, "new", original, later, control)
    numbers = json.loads(page.with_suffix(".html.json").read_text())
    assert numbers["new"]["label"] == ("runs" if discovered else "trial")


@pytest.mark.parametrize("side", ["new", "base"])
def test_report_refuses_to_attribute_a_retry_to_the_wrong_episode(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, side: str
) -> None:
    root = tmp_path.resolve(strict=True)
    first, second = root / "A", root / "B"
    first.mkdir()
    second.mkdir()
    original, later, other = first / "run", second / "run", root / "other"
    control = _control_retry(original, later, other)
    alias = first / "current"
    alias.symlink_to(later, target_is_directory=True)
    via = alias / ".." / "run"  # Following the link reaches B/run. Dropping it gives A/run.
    assert via.samefile(later)
    page = root / "reports" / "report.html"
    page.parent.mkdir()
    if side == "new":
        args = ["report", str(original), str(via), "--baseline", str(other)]
    else:
        args = ["report", str(other), "--baseline", str(original), "--baseline", str(via)]
    args.extend(["--new-label", "trial", "--baseline-label", "control", "--out", str(page)])
    _retry_after_link_error(monkeypatch, alias, args, page)
    _assert_latest_control(page, side, original, later, control)


def test_report_filters_files_on_both_sides(tmp_path: Path) -> None:
    case = _case("door-s1-a", "door", 0.5, Level("door_width", 0.6))
    base_group = tmp_path / "baseline"
    base_group.mkdir()
    _run(base_group / "base", [case], [_result(case, "success")])
    _run(tmp_path / "new", [case], [_result(case, "success")])
    (base_group / "manifest.json").write_text("{}")
    (tmp_path / "new.json").write_text("{}")
    args = ["report", str(tmp_path / "new*"), "--baseline", str(base_group / "*")]
    cli = CliRunner().invoke(app, args)
    assert cli.exit_code == 0, cli.output
    assert (tmp_path / "new" / "report.html").is_file()
    assert (tmp_path / "new" / "report.html.json").is_file()
    for pos, pattern in ((1, tmp_path / "*.json"), (3, base_group / "*.json")):
        invalid = args.copy()
        invalid[pos] = str(pattern)
        extra = (
            [*args, "--baseline", str(pattern)]
            if pos == 3
            else [*args[:2], str(pattern), *args[2:]]
        )
        for bad_args in (invalid, extra):
            refused = CliRunner().invoke(app, bad_args)
            assert refused.exit_code == 2 and "no run directory matches" in refused.output
