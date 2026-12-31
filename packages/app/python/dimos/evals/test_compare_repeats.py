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

"""``dimos evals compare`` with several runs before and after a change.

The recordings are those of ``test_compare``.
"""

from __future__ import annotations

from collections import Counter
from collections.abc import Callable
from contextlib import closing
import json
import math
from pathlib import Path
import random
import sqlite3
from typing import Any

from click.testing import Result
import numpy as np
import pytest
from typer.testing import CliRunner

from dimos.cli.dimos import main as app
from dimos.evals.compare import (
    JOINTS,
    _judge,
    _Side,
    _usual_start,
    compare_repeats,
    compare_runs,
    save_answer,
)
from dimos.evals.scorers import hung_tool, lifted
from dimos.evals.test_compare import (  # noqa: F401
    Recorded,
    _cube,
    _door,
    _edit,
    _save,
    _wrench,
    evaluate,
    lift,
    photos,
    record,
)
from dimos.evals.types import OperatorAnswer
from dimos.evals.vqa.suite import source_record
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage

UNCERTAIN = "? Cannot tell yet: better by more than chance, but the setup could not be compared."


def invoke(*args: Path | str) -> Result:
    return CliRunner().invoke(app, ["evals", "compare", *map(str, args)])


def _saved_report(before: list[Path], after: list[Path]) -> str:
    result = invoke(*before, "vs", *after)
    assert result.exit_code == 0, result.stderr or result.exception
    (path,) = after[-1].parent.glob("compare/*.json")
    saved = json.loads(path.read_text())
    report = result.stdout.rstrip().replace(str(Path.home()), "~")
    assert saved["report"] == report
    lines = report.splitlines()
    assert saved["answer"] == (" ".join(lines[:2]) if lines[0].startswith("BEFORE") else lines[0])
    return result.stdout


@pytest.fixture
def runs(evaluate, record) -> Callable[[str], list[Path]]:
    """A run for each word, with the cases a, b, c... as its letters: passed, missed, with help,
    not told (?), or stopped before it (.). A - was not selected. Passes that need a second look
    came from elsewhere (e), late (l), from a place that nobody saw (n), or as the robot stood
    still (s), or its joints were not recorded (u). It can also stand still and miss (i)."""
    grades = dict(
        p=1.0, m=0.0, h=OperatorAnswer.WITH_HELP, e=1.0, l=1.0, n=1.0, s=1.0, u=1.0, i=0.0
    )
    still = record(_cube(0.0), joints=lambda now: [0.5])
    recordings = {
        "p": record(_cube(0.1)),
        "m": record(_cube(0.0)),
        "e": record(_cube(0.1, 0.47)),
        "l": record(_cube(0.1), moves_at=7.5),
        "n": record(_cube(0.1), seen=lambda body, now: now > 4.5),
        "s": still,
        "u": record(_cube(0.1), joints=lambda now: None),
        "i": still,
    }

    def make(words: str) -> list[Path]:
        made = []
        for word in words.split():
            ends = {case: end for case, end in zip("abc", word, strict=False) if end != "-"}
            cases = {}
            for case, end in ends.items():
                grade = grades.get(end, OperatorAnswer.UNKNOWN)
                path = recordings.get(end, recordings["p"])
                cases[case] = (lambda outcome, grade=grade: grade), path
            made.append(run := evaluate(True, **cases))
            rows = (run / "results.jsonl").read_text().splitlines(keepends=True)
            done = [row for row, end in zip(rows, ends.values(), strict=True) if end != "."]
            (run / "results.jsonl").write_text("".join(done))
        return made

    return make


def test_several_runs_tell_a_change_from_chance(runs) -> None:
    before, after = runs("mmp mmp mmp"), runs("ppp ppp ppm")
    lines = compare_repeats(before, after).splitlines()
    assert lines[:3] == [
        "Safe to keep the change? Better by more than chance. 3 of 9 passed before, 8 of 9 after.",
        "As large a gain comes up in only 1 of 20 ways to sort these runs into before and after.",
        "Check c first: 3 of 3 passed before, 2 of 3 after.",
    ]
    assert lines[3].startswith("Changed: nothing") and len(lines) == 4
    lines = compare_repeats(after, before).splitlines()
    assert lines[0].startswith("BEFORE is newer.") and "? Worse by more" in lines[1]
    assert lines[2].startswith("As large a loss comes up in only 1 of 20 ways")
    assert lines[3] == "Check a first: 3 of 3 passed before, 0 of 3 after."

    # Two of each are never enough, and it takes more than one bad run among three.
    said = compare_repeats(before[:2], after)
    assert "? Cannot tell yet. 2 of 6 passed" in said and "at least three runs" in said
    said = compare_repeats(runs("mmm ppp ppp"), runs("ppp ppp ppp"))
    assert "? Nothing broke. 6 of 9 passed before, 9 of 9 after.\nThis can be chance." in said
    _save(after[1], offset=5)
    said = compare_repeats(before, after)
    assert f"After the change, {after[0].name} and {after[1].name} differ too: offset " in said
    assert "Before the change, " not in said


@pytest.mark.parametrize("crash", [False, True], ids=["stopped", "crashed"])
def test_a_third_run_needs_a_completed_trial(runs, evaluate, crash: bool) -> None:
    misses, passes = runs("m " * 9), runs("p p")
    third = evaluate(a=(lift, None)) if crash else runs(".")[0]
    for group in ([third, *passes], [*passes, third]):
        for before, after in ((misses, group), (group, misses)):
            said = compare_repeats(before, after)
            assert "at least three runs" in said and "by more than chance" not in said


@pytest.mark.parametrize("third", ["p.", "p?", "error"])
def test_each_case_needs_three_completed_trials(runs, evaluate, record, third: str) -> None:
    before, after = runs("pm " * 9), runs("pp pp")
    if third == "error":
        after.append(evaluate(a=(lift, record(_cube(0.08))), b=(lift, None)))
    else:
        after.extend(runs(third))
    for one, other in ((before, after), (after, before)):
        said = compare_repeats(one, other)
        assert "at least three runs" in said and "by more than chance" not in said


def test_only_cases_that_every_run_has_are_compared(runs) -> None:
    # Without the hard one, they aren't better.
    said = compare_repeats(runs("mp " * 5), runs("mp -p -p -p -p"))
    assert "? Nothing broke. 5 of 5 passed before, 5 of 5 after.\nThis can be chance." in said
    assert said.endswith("Not in every run, so not compared: a.")
    # After a fix, only the case that broke is run again.
    said = compare_repeats(runs("mpp mmm mmm"), runs("p p p"))
    assert "? Better by more than chance. 0 of 3 passed before, 3 of 3 after." in said
    assert said.endswith("Not in every run, so not compared: b and c.")
    assert "the runs have no case in common" in compare_repeats(runs("m m m"), runs("-p -p -p"))


@pytest.mark.parametrize(
    ("before", "after", "left"),
    [
        ("m m m", "p p p ?", "case-6, not measured, the operator couldn't tell (a)"),
        ("mm mm mm", "pp pp pp ..", "case-6, not run (a and b)"),
        ("m m m ?", "p p p", "case-3, not measured, the operator couldn't tell (a)"),
        ("m m m", "p p p l", "case-6, cube moved 141.4 mm, seen 1.5 s after the robot stopped (a)"),
        ("m m m", "p p p n", "case-6, cube not seen before the robot moved (a)"),
        ("m m m", "p p p s", "case-6, no joint of the robot moved and cube moved 100.0 mm (a)"),
        (
            "m m m",
            "p p p u",
            f"case-6, robot joints were not recorded for over a second ({JOINTS}) (a)",
        ),
        ("m m m e", "p p p", "case-3, cube started 20.0 mm from the usual place (a)"),
        ("p p p ?", "m m m", "case-3, not measured, the operator couldn't tell (a)"),
        ("p p p", "m m m ?", "case-6, not measured, the operator couldn't tell (a)"),
    ],
)
def test_what_is_left_out_counts_against_a_verdict(
    runs, before: str, after: str, left: str
) -> None:
    said = compare_repeats(runs(before), runs(after))
    assert "? Cannot tell yet. " in said and said.endswith(f"\nLeft out: {left}.")
    assert "\nThis can be chance, counting what was left out against it. To find out" in said


def test_enough_runs_outweigh_what_is_left_out(runs) -> None:
    before = runs("m m m m m")
    lines = compare_repeats(before, runs("p p p p p ?")).splitlines()
    assert lines[0].endswith("? Better by more than chance. 0 of 5 passed before, 5 of 5 after.")
    assert "only 6 of 462 ways" in lines[1] and lines[1].endswith(
        "before and after, counting what was left out against it."
    )
    assert "? Cannot tell yet. 0 of 5 passed before, 0 of 3" in compare_repeats(
        before,
        runs("h " * 3),  # with help is no pass
    )


def test_no_verdict_comes_from_what_is_left_out() -> None:
    """Whatever the missing results were, and whatever the reason that they are missing."""
    draw = random.Random(0)
    runs = [Path(str(number)) for number in range(8)]
    verdicts: Counter[str] = Counter()
    for _ in range(300):
        chances = [chance for chance in draw.choices((0.05, 0.95), k=2) for _ in range(4)]
        truth = [
            {run: draw.random() < chance for run, chance in zip(runs, chances, strict=True)}
            for _ in range(3)
        ]
        seen = [
            {run: None if draw.random() < 0.1 else good for run, good in case.items()}
            for case in truth
        ]
        verdict, _ = _judge(seen, runs[:4])
        assert verdict in ("", _judge(truth, runs[:4])[0])
        verdicts[verdict] += 1
    assert min(verdicts["better"], verdicts["worse"]) > 20


def test_an_unknown_operator_answer_does_not_hide_the_start(evaluate, record) -> None:
    # The second case has the same seven measured starts regardless of the last answer.
    def run(offset_mm: float, passed: bool, answer: OperatorAnswer = OperatorAnswer.NO) -> Path:
        placed = record(_cube(0.0, 0.45 + offset_mm / 1000))
        return evaluate(
            first=(lift, record(_cube(0.1 if passed else 0.0))),
            second=(lambda outcome: answer, placed),
        )

    before = [run(offset, False) for offset in (0.0, 0.8, 0.8)]
    after = [run(offset, True) for offset in (0.8, 2.4, 2.4)]
    for answer in (OperatorAnswer.UNKNOWN, OperatorAnswer.NO, OperatorAnswer.WITHOUT_HELP):
        said = compare_repeats(before, [*after, run(1.6, True, answer)])
        assert "This can be chance" in said and "1.6 mm from the usual place" in said


def test_the_names_of_the_runs_do_not_choose_the_usual_place() -> None:
    """The two in the middle have three starts each within 1 mm, but not the same three."""
    sides = [_Side("missed", "missed") for _ in range(4)]
    for number, side in enumerate(sides):
        side.start["cube"] = Transform(translation=Vector3(0.00075 * number, 0.0, 0.0))
    assert _usual_start(sides)[0]["cube"] is _usual_start(sides[::-1])[0]["cube"]
    for number, side in enumerate(sides):
        half = math.radians(0.75 * number) / 2
        side.start["cube"] = Transform(
            rotation=Quaternion(0.0, 0.0, math.sin(half), math.cos(half))
        )
    assert _usual_start(sides)[0]["cube"] is _usual_start(sides[::-1])[0]["cube"]


def test_nobody_knows_the_setup_if_the_robot_never_moved_before(runs) -> None:
    said = compare_repeats(runs("i i i"), runs("p p p"))
    assert "? Cannot tell yet: better by more than chance, but the setup could not be" in said
    why = "The setup could not be compared: no joint of the robot moved before the change (a)."
    assert said.endswith(f"\n{why}")
    assert UNCERTAIN in compare_repeats(runs("i i m"), runs("p p p"))
    # Stopping one run before the second case cannot supply its missing start.
    said = compare_repeats(runs("mi mi mi mi mi m."), runs("mp mp mp mp mp"))
    assert "? Cannot tell yet: better by more than chance, but" in said


def test_lift_needs_two_readings_and_a_single_grade(
    evaluate: Callable[..., Path], record: Callable[..., Path]
) -> None:
    missing = record({})
    single = record(_cube(0.1), seen=lambda body, now: now == 5.0)
    both = record(_cube(0.1) | {"cup": _cube(0.0)["cube"]})
    cup = lifted("cup", by_m=0.05)
    run = evaluate(
        missing=(lift, missing),
        single=(lift, single),
        combined=(lambda outcome: min(lift(outcome), cup(outcome)), both),
    )
    rows = list(map(json.loads, (run / "results.jsonl").read_text().splitlines()))
    assert [row["graded_bodies"] for row in rows] == [["cube"], ["cube"], ["cube", "cup"]]
    assert all(not row["error"] and row["score"] == 0.0 and row.get("lift") is None for row in rows)


@pytest.mark.parametrize("gap", ["lazy", "eager", "nonfinite", "hidden"])
@pytest.mark.parametrize("jitter_mm", [0.0, 0.01, 1.0])
def test_a_missing_peak_is_not_a_zero_peak(evaluate, record, gap: str, jitter_mm: float) -> None:
    peak = math.nan if gap == "nonfinite" else 1.0
    path = record(
        _cube(0.1),
        eager_blobs=gap == "eager",
        way=lambda now: peak if now == 5 else (now == 2) * jitter_mm / 100,
        seen=lambda body, now: gap != "hidden" or now != 5,
    )
    if gap in ("lazy", "eager"):
        with closing(sqlite3.connect(path)) as db, db:
            assert db.execute("DELETE FROM body_poses_blob WHERE id=51").rowcount == 1
    row = json.loads((evaluate(cube=(lift, path)) / "results.jsonl").read_text())
    assert (row["score"], row["passed"], row["error"]) == (0.0, False, "")
    assert row.get("lift") is None


@pytest.mark.parametrize(
    "sample",
    [
        b"broken",
        TFMessage(
            Transform(Vector3(0.0, 0.0, 2.0), child_frame_id="cube"),
            Transform(child_frame_id="cube"),
        ).lcm_encode(),
        None,
    ],
    ids=["unreadable", "ambiguous", "malformed-tags"],
)
def test_a_bad_intermediate_pose_does_not_change_the_lift_grade(
    evaluate: Callable[..., Path], record: Callable[..., Path], sample: bytes | None
) -> None:
    # Keep the damaged row outside the first and last 256 poses read for grading.
    path = record(_cube(0.06), seconds=60)
    with closing(sqlite3.connect(path)) as store, store:
        if sample is None:
            store.execute("UPDATE body_poses SET tags = x'ff' WHERE id = 300")
        else:
            store.execute("UPDATE body_poses_blob SET data = ? WHERE id = 300", (sample,))
    row = json.loads((evaluate(cube=(lift, path)) / "results.jsonl").read_text())
    assert row["passed"] and row["score"] == 1.0 and not row["error"]
    assert row.get("lift") is None


@pytest.fixture
def lifts(evaluate, record) -> tuple[list[Path], list[Path]]:
    still = record({"cube": _cube(0.0)["cube"][:1] * 2}, joints=lambda now: [0.5])
    lifted = record(_cube(0.08))
    return [evaluate(a=(lift, still)) for _ in range(4)], [
        evaluate(a=(lift, lifted)) for _ in range(5)
    ]


@pytest.mark.parametrize("extra", ["plate", "unknown-plate", "lost", "outlier"])
def test_a_lift_needs_a_matching_baseline(lifts, evaluate, record, extra: str) -> None:
    before, after = lifts
    if extra == "lost":
        run = evaluate(a=(lift, record(_cube(0.0), seen=lambda body, now: now < 6)))
    elif extra == "outlier":
        run = evaluate(a=(lift, record(_cube(0.0, 0.47))))
    else:
        plate = record({"plate": _cube(0.0)["cube"][:1] * 2})
        grade = lift if extra == "plate" else lambda outcome: OperatorAnswer.UNKNOWN
        run = evaluate(a=(grade, plate))
    said = _saved_report([*before, run], after)
    assert UNCERTAIN in said
    assert "0 of 4 passed before, 5 of 5 after" in said and f"Left out: {run.name}," in said


@pytest.mark.parametrize(
    ("damage", "codec"),
    [("truncated", "lcm"), ("missing", "lcm"), ("truncated", "pickle"), ("truncated", "lz4+lcm")],
)
def test_an_unknown_answer_only_supplies_a_readable_start(
    lifts, evaluate, record, damage: str, codec: str
) -> None:
    before, after = lifts
    path = record(_cube(0.0), pose_codec=codec)
    before.append(evaluate(a=(lambda outcome: OperatorAnswer.UNKNOWN, path)))
    # The excluded run cannot supply the starts of the four counted misses.
    intact = _saved_report(before, after)
    assert UNCERTAIN in intact and "cannot be read" not in intact
    # Leave the index intact but truncate or displace one pose blob.
    with closing(sqlite3.connect(path)) as db, db:
        change = "data=substr(data,1,12)" if damage == "truncated" else "id=-id"
        assert db.execute(f"UPDATE body_poses_blob SET {change} WHERE id=35").rowcount == 1
    said = _saved_report(before, after)
    assert UNCERTAIN in said
    assert "not measured, the operator couldn't tell, its recording cannot be read" in said


@pytest.mark.parametrize("misses", ["m", "m m m"], ids=["pair", "group"])
def test_a_lift_with_an_unusable_clock_keeps_its_grade(evaluate, record, runs, misses: str) -> None:
    before = runs(misses)
    path = record(_cube(0.08))
    with closing(sqlite3.connect(path)) as db, db:
        # SQLite stores this NumPy scalar as bytes, even in a REAL column.
        db.execute("UPDATE body_poses SET ts = ? WHERE id = 35", (np.float32(3.4),))
    passed = evaluate(a=(lift, path))
    row = json.loads((passed / "results.jsonl").read_text())
    assert (row["score"], row["passed"], row["lift"]["peak_ts"]) == (1.0, True, None)
    said = _saved_report(before, [passed])
    assert "? Cannot tell yet" in said and "recording cannot be read" in said


@pytest.mark.parametrize("eager", [False, True], ids=["lazy", "eager"])
@pytest.mark.parametrize("stream", ["body_poses", JOINTS])
@pytest.mark.parametrize("grade", [0.0, 1.0, OperatorAnswer.NO, OperatorAnswer.WITHOUT_HELP])
def test_a_missing_payload_never_counts(
    evaluate, record, eager: bool, stream: str, grade: float | OperatorAnswer
) -> None:
    path = record(_cube(0.0), eager_blobs=eager)
    bad = evaluate(a=(lambda outcome: grade, path))
    with closing(sqlite3.connect(path)) as db, db:
        assert db.execute(f"DELETE FROM {stream}_blob WHERE id=42").rowcount == 1
    good = evaluate(a=(lift, record(_cube(0.08))))
    for one, other in ((bad, good), (good, bad)):
        assert "could not be measured: 1" in compare_runs(one, other)
        report = compare_repeats([one], [other])
        assert "No case has results that count on both sides" in report
        assert f"Left out: {bad.name}," in report and "recording cannot be read" in report


@pytest.mark.parametrize(
    ("stream", "payload"),
    [
        ("body_poses", TFMessage(Transform(Vector3(0, 0, math.nan), child_frame_id="cube"))),
        (
            "body_poses",
            TFMessage(Transform(child_frame_id="cube"), Transform(child_frame_id="cube")),
        ),
        (JOINTS, JointState(name=["arm/joint1", "arm/joint2"], position=[0.0])),
        (JOINTS, JointState(name=["arm/joint1"], position=[math.inf])),
        (JOINTS, JointState(name=["arm/joint1"], position=[-math.inf])),
    ],
)
def test_a_decodable_but_invalid_sample_is_not_a_start(
    evaluate, record, stream: str, payload: TFMessage | JointState
) -> None:
    path = record(_cube(0.0))
    bad = evaluate(a=(lambda outcome: OperatorAnswer.NO, path))
    with closing(sqlite3.connect(path)) as db, db:
        update = f"UPDATE {stream}_blob SET data=? WHERE id=38"
        assert db.execute(update, (payload.lcm_encode(),)).rowcount == 1
    good = evaluate(a=(lift, record(_cube(0.08))))
    assert "recording cannot be read" in compare_runs(bad, good)
    assert f"Left out: {bad.name}," in compare_repeats([good], [bad])


@pytest.mark.parametrize("damage", ["duplicate", "invalid", "late", "gone"])
def test_a_bad_tray_reading_counts_only_if_graded(evaluate, record, damage: str) -> None:
    tray = {"tray": _cube(0.09, 0.7)["cube"]}
    up, down = (record(_cube(rise) | tray) for rise in (0.08, 0.0))
    if damage == "duplicate":
        path = record(_cube(0.0) | tray, duplicate=("tray", 3.6))
    elif damage == "invalid":
        path = record(_cube(0.0) | {"tray": _cube(math.nan)["cube"]})
    elif damage == "late":
        path = record(_cube(0.0) | tray, seen=lambda body, now: body == "cube" or now >= 5)
    else:
        path = record(_cube(0.0))
    before = [evaluate(pick=(lift, up)) for _ in range(3)]
    misses = [path] * 3 if damage in ("invalid", "gone") else [down, down, path]
    after = [evaluate(pick=(lift, run)) for run in misses]
    assert "broke: 1" in compare_runs(before[0], after[-1])
    report = _saved_report(before, after)
    assert "? Worse by more than chance. 3 of 3 passed before, 0 of 3 after." in report
    assert "Left out" not in report
    if damage != "duplicate":
        assert "tray" in report and "not measured" in report
    assert "? Better by more than chance. 0 of 3 passed before, 3 of 3 after." in compare_repeats(
        after, before
    )
    assert "fixed: 1" in compare_runs(after[-1], before[0])
    _edit(after[-1], graded_bodies=["cube", "tray"])
    if damage == "duplicate":
        assert "broke: 1" in compare_runs(before[0], after[-1])
        assert "? Worse by more than chance." in compare_repeats(before, after)
        # One disagreeing copy, even well before motion, invalidates the graded reading.
        tray_pose = Transform(child_frame_id="tray", ts=1.0)
        conflict = Transform(Vector3(0, 0, 1e-8), child_frame_id="tray", ts=1.0)
        with closing(sqlite3.connect(path)) as db, db:
            db.execute(
                "UPDATE body_poses_blob SET data=? WHERE id=11",
                (TFMessage(tray_pose, tray_pose, conflict).lcm_encode(),),
            )
    assert "could not be measured: 1" in compare_runs(before[0], after[-1])
    assert "at least three runs" in compare_repeats(before, after)


@pytest.mark.parametrize("grade", ["operator", "text", "timeout"])
def test_a_miss_before_any_body_lookup_counts(evaluate, record, grade: str) -> None:
    operator = grade == "operator"
    up = record(_cube(0.08) | {"tray": _cube(0.0, 0.7)["cube"]})
    down = record(_cube(0.0) | {"tray": _cube(math.nan, 0.7)["cube"]})

    def yes(outcome: Any) -> OperatorAnswer | float:
        return OperatorAnswer.WITHOUT_HELP if operator else 1.0

    def no(outcome: Any) -> OperatorAnswer | float:
        return OperatorAnswer.NO if operator else 0.0

    before = [evaluate(a=(lift if grade == "timeout" else yes, up)) for _ in range(3)]
    after = [evaluate(a=(no, down)) for _ in range(3)]
    if grade == "timeout":
        for run in after:
            _edit(run, ended_by="timeout")
    pair = compare_runs(before[0], after[0])
    report = _saved_report(before, after)
    assert "broke: 1" in pair and "tray" in pair
    assert "? Worse by more than chance. 3 of 3 passed before, 0 of 3 after." in report
    assert "tray" in report
    if grade == "timeout":
        assert f"{after[0].name} graded no objects" in pair
        assert report.count("graded no objects") == 1
        path = after[-1] / "results.jsonl"
        row = json.loads(path.read_text())
        del row["graded_bodies"]
        path.write_text(json.dumps(row))
        legacy = compare_runs(before[0], after[-1])
        assert "graded no objects" not in legacy and "could not be measured: 1" in legacy


@pytest.mark.parametrize("stream", ["body_poses", JOINTS])
def test_a_single_early_gap_has_good_readings_on_both_sides(evaluate, record, stream: str) -> None:
    up = record(_cube(0.08))
    down = record(_cube(0.0), joints=lambda t: [min(max(t - 4, 0), 2), 0.0])
    before = [evaluate(a=(lift, up)) for _ in range(3)]
    after = [evaluate(a=(lift, down)) for _ in range(3)]
    pose = TFMessage(Transform(Vector3(0, 0, math.nan), child_frame_id="cube"))
    joint = JointState(name=["arm/joint1", "arm/joint2"], position=[0.0])
    payload = (joint if stream == JOINTS else pose).lcm_encode()
    with closing(sqlite3.connect(down)) as db, db:
        update = f"UPDATE {stream}_blob SET data=? WHERE id=?"
        original = db.execute(f"SELECT data FROM {stream}_blob WHERE id=11").fetchone()[0]
        assert db.execute(update, (payload, 11)).rowcount == 1
        db.commit()
        assert "broke: 1" in compare_runs(before[0], after[0])
        assert "? Worse by more than chance." in _saved_report(before, after)
        db.execute(update, (original, 11))
        assert db.execute(update, (payload, 40)).rowcount == 1
    assert "could not be measured: 1" in compare_runs(before[0], after[0])


@pytest.mark.parametrize("eager", [False, True], ids=["lazy", "eager"])
@pytest.mark.parametrize(
    ("stream", "damage"),
    [
        ("body_poses", "timestamp"),
        (JOINTS, "timestamp"),
        ("body_poses", "overflow"),
        (JOINTS, "overflow"),
        (JOINTS, "missing"),
        (JOINTS, "truncated"),
        (JOINTS, "invalid"),
    ],
)
def test_a_damaged_recording_does_not_erase_motion(
    evaluate, record, runs, stream: str, damage: str, eager: bool
) -> None:
    path = record(_cube(0.0), eager_blobs=eager)
    moving = evaluate(a=(lambda outcome: 0.0, path))
    before = [*runs("i " * 4), moving]
    still = record({"cube": _cube(0.0)["cube"][:1] * 2}, joints=lambda now: [0.5])
    after = [evaluate(a=(lambda outcome: 1.0, still)) for _ in range(5)]
    with closing(sqlite3.connect(path)) as db, db:
        if damage == "timestamp":
            db.execute(f"UPDATE {stream} SET ts=x'ff' WHERE id=34")
        elif damage == "overflow":
            db.execute(f"UPDATE {stream} SET ts=-1e308 WHERE id=34")
            db.execute(f"UPDATE {stream} SET ts=1e308 WHERE id=35")
        elif damage == "missing":
            db.execute(f"DELETE FROM {stream}_blob WHERE id=34")
        else:
            invalid = JointState(name=["arm/joint1", "arm/joint2"], position=[0.0])
            data = invalid.lcm_encode() if damage == "invalid" else b"broken"
            db.execute(f"UPDATE {stream}_blob SET data=? WHERE id=34", (data,))
    for one, other in ((before, after), (after, before)):
        report = compare_repeats(one, other)
        assert "No case has results that count on both sides" in report
        assert f"Left out: {moving.name}," in report and "recording cannot be read" in report


def test_lifts_without_joint_readings_keep_their_scores(evaluate, record) -> None:
    miss, passed = (record(_cube(rise), joints=lambda now: None) for rise in (0.0, 0.08))
    before, after = ([evaluate(a=(lift, path)) for _ in range(3)] for path in (miss, passed))
    report = _saved_report(before, after)
    assert f"{UNCERTAIN} 0 of 3 passed before, 3 of 3 after." in report
    assert "Left out" not in report


def test_a_robot_that_did_nothing_missed(runs) -> None:
    lines = compare_repeats(runs("p p p"), runs("i i i")).splitlines()
    assert UNCERTAIN.replace("better", "worse") in lines[0]
    assert lines[0].endswith("3 of 3 passed before, 0 of 3 after.")
    did_nothing = (
        "No joint of the robot moved in these misses: case-3 (a), case-4 (a) and case-5 (a)."
    )
    assert lines[2] == did_nothing and lines[4].endswith(
        "no joint of the robot moved after the change (a)."
    )


def test_the_setup_moved_between_the_two_sides(runs) -> None:
    before = runs("m m m")
    said = compare_repeats(before, runs("e e e"))
    assert "? Cannot tell yet: better by more than chance, but the setup could not be" in said
    assert said.endswith("The setup could not be compared: cube started in different places (a).")
    said = compare_repeats(runs("p p p"), runs("e e e"))
    assert "? Nothing broke, but the setup could not be compared. 3 of 3 passed" in said


@pytest.mark.parametrize("setup", ["bridge", "rotation", "two objects", "within tolerance"])
def test_every_counted_pair_needs_the_same_start(evaluate, record, setup: str) -> None:
    def run(score: float, x: float, y: float) -> Path:
        bodies = _cube(0.0, x / 1000) | {"tray": _cube(0.0, y / 1000)["cube"]}
        if setup == "rotation":
            bodies = _door(x - 450, 5)
        return evaluate(a=(lambda outcome: score, record(bodies)))

    before = [run(0.0, 450, 800) for _ in range(4)]
    if setup == "two objects":
        offsets = [(450.9, 801.8), (451.8, 800.9), (451.8, 801.8)]
        after = [run(1.0, x, y) for x, y in offsets]
    else:
        end = 450.95 if setup == "within tolerance" else 451.8
        after = [run(1.0, end, 800) for _ in range(6)] + [run(0.0, 450.9, 800)]
    shifted = setup != "within tolerance"
    assert ("the setup changed" in compare_runs(before[0], after[0])) == shifted
    for report in (_saved_report(before, after), compare_repeats(after, before)):
        assert "by more than chance" in report
        assert ("the setup could not be compared" in report) == shifted
        assert ("? Cannot tell yet" in report) == shifted


def test_a_verdict_needs_a_setup_that_can_be_compared(evaluate, record, runs) -> None:
    def placed_by_hand(passed: bool, number: int, **robot: Any) -> Path:
        where = record(_cube(0.1, 0.45 + 0.01 * number), **robot)
        return evaluate(cube=(lambda outcome: float(passed), where))

    before, after = (
        [placed_by_hand(good, 3 * good + index) for index in range(3)] for good in (0, 1)
    )
    doubt = "etter by more than chance, but the setup could not be compared. 0 of 3 passed before"
    said = compare_repeats(before, after)
    assert f"? Cannot tell yet: b{doubt}" in said
    why = "The setup could not be compared: cube started in different places (cube)."
    assert said.endswith(f"\n{why}")
    assert "? Cannot tell yet: worse by more than chance, but" in compare_repeats(after, before)
    # The robot did nothing here, so it was not its pass.
    idle = placed_by_hand(True, 7, joints=lambda now: [0.5])
    said = compare_repeats(before, [*after, idle])
    assert "3 of 3 after" in said and f"{idle.name}, no joint of the robot moved" in said
    # Another benchmark names no recordings. A question about an old recording has no setup.
    for recording, answer in (("", f"Cannot tell yet: b{doubt}"), (None, "Better by more than")):
        for run in before + after:
            _edit(run, recording=recording)
        assert f"? {answer}" in compare_repeats(before, after)

    # Each lift has a measured start, but the runs have no object in common.
    cube = record(_cube(0.0))
    tray = record({"tray": _cube(0.09, 0.65)["cube"]})
    before = [evaluate(a=(lift, cube)) for _ in range(3)]
    after = [evaluate(a=(lifted("tray", by_m=0.05), tray)) for _ in range(4)]
    for one, other in ((before, after), (after, before)):
        assert "could not be measured: 1" in compare_runs(one[0], other[0])
    assert UNCERTAIN in compare_repeats(before, after)
    assert UNCERTAIN.replace("better", "worse") in compare_repeats(after, before)


def test_the_robot_need_not_move_to_answer_a_question(evaluate, record) -> None:
    still = record({"cube": _cube(0.0)["cube"][:1] * 2}, joints=lambda now: [0.5])
    wrong, right = ((lambda outcome, score=score: score, still) for score in (0.0, 1.0))
    said = compare_repeats(*([evaluate(a=answer) for _ in range(3)] for answer in (wrong, right)))
    assert "but the setup could not be compared. 0 of 3 passed before, 3 of 3 after." in said
    assert "Left out" not in said and "in these misses" not in said


def test_an_unanswered_question_does_not_need_a_robot_start(evaluate, record, monkeypatch) -> None:
    def unanswered(outcome: Any) -> float:
        raise TimeoutError("unanswered")

    monkeypatch.setattr(Recorded, "has_robot", False)
    old = record({})
    before = [evaluate(a=(lambda outcome: 0.0, old), b=(unanswered, old)) for _ in range(3)]
    right = (lambda outcome: 1.0, old)
    after = [evaluate(a=right, b=right) for _ in range(3)]
    for one, other, verdict in ((before, after, "Better"), (after, before, "Worse")):
        report = compare_repeats(one, other)
        assert f"? {verdict} by more than chance." in report
        assert "no results that count on both sides (b)" in report
        assert "setup could not be compared" not in report


@pytest.mark.parametrize("extra", ["stopped", "startup", "missing", "gap"])
def test_a_gap_is_not_motion(evaluate, record, runs, extra: str) -> None:
    cube = {"cube": _cube(0.0)["cube"][:1] * 2}
    quiet = record(cube, joints=lambda now: [0.5])
    before = [evaluate(a=(lambda outcome: OperatorAnswer.NO, quiet)) for _ in range(5)]
    after = [evaluate(a=(lambda outcome: OperatorAnswer.WITHOUT_HELP, quiet)) for _ in range(5)]
    if extra == "stopped":
        before.extend(runs("."))
    elif extra == "startup":
        before.append(evaluate(a=(lambda outcome: OperatorAnswer.NO, None)))
    else:
        path = record(cube, joints=lambda now: [0.5] if extra == "gap" and now < 3 else None)
        before.append(evaluate(a=(lambda outcome: 0.0, path)))
    said = _saved_report(before, after)
    misses = 5 if extra in ("stopped", "startup") else 6
    assert f"{UNCERTAIN} 0 of {misses} passed before, 5 of 5 after." in said
    assert "in these misses" not in said
    # Even without a tracker, measured joint motion rules out credit for a stationary pass.
    moving = evaluate(a=(lambda outcome: 0.0, record({})))
    assert "No case has results that count on both sides" in compare_repeats(
        [*before, moving], after
    )


@pytest.mark.parametrize(
    ("joints", "counts"),
    [("reset", "No case has results that count on both sides"), ("missing", "5 of 5 after")],
)
def test_joint_motion_does_not_need_a_shared_clock(
    evaluate, record, joints: str, counts: str
) -> None:
    if joints == "reset":
        miss = record(_cube(0.0), joint_stamp=lambda now: now + 0.6 * (now < 6.5))
    else:
        miss = record(_cube(0.0), joints=lambda now: None)
    still = record({"cube": _cube(0.0)["cube"][:1] * 2}, joints=lambda now: [0.5])
    before = [evaluate(a=(lambda outcome: 0.0, miss)) for _ in range(5)]
    after = [evaluate(a=(lambda outcome: 1.0, still)) for _ in range(5)]
    assert counts in _saved_report(before, after).splitlines()[0]


@pytest.mark.parametrize(("trays", "extra"), [(3, ""), (4, ""), (5, "stopped"), (5, "startup")])
def test_a_recurring_tray_matters_even_without_a_majority(
    evaluate, record, runs, trays: int, extra: str
) -> None:
    path = record(_cube(0.0) | {"tray": _cube(0.0, 0.8)["cube"]})
    before = [evaluate(a=(lift, path)) for _ in range(trays)]
    after = runs("p p p p")
    if extra == "stopped":
        before.extend(runs("."))
    elif extra == "startup":
        after.append(evaluate(a=(lift, None)))
    said = _saved_report(before, after)
    assert UNCERTAIN in said and "few runs show where tray started" in said


@pytest.mark.parametrize("starts", [0, 1])
def test_a_tray_does_not_show_where_the_cube_started(evaluate, record, starts: int) -> None:
    def run(index: int) -> Path:
        answer = OperatorAnswer.NO if index < 3 else OperatorAnswer.WITHOUT_HELP
        bodies = _cube(0.0 if index < 3 else 0.06) | {"tray": _cube(0.0, 0.8)["cube"][:1] * 2}
        path = record(bodies, seen=lambda body, now: body == "tray" or index < starts or now >= 5)
        return evaluate(a=(lambda outcome: answer, path))

    cases = [run(index) for index in range(6)]
    said = _saved_report(cases[:3], cases[3:])
    assert f"{UNCERTAIN} 0 of 3 passed before, 3 of 3 after." in said
    assert "few runs show where cube started" in said
    assert "started in different places" not in said


def test_an_inconsistent_tray_does_not_hide_a_moved_cube(evaluate, record) -> None:
    def place(rise: float, tray: float, cube: float = 0.45) -> Path:
        bodies = {"tray": _cube(0.0, tray)["cube"][:1] * 2} | _cube(rise, cube)
        return evaluate(a=(lift, record(bodies)))

    before = [place(0.0, 0.6) for _ in range(3)]
    after = [place(0.08, 0.66), place(0.08, 0.66), place(0.08, 0.66, 0.47)]
    said = _saved_report(before, after)
    assert "0 of 3 passed before, 2 of 2 after." in said and "This can be chance" in said
    assert "tray started in different places" in said
    assert "cube started 20.0 mm from the usual place" in said


def test_the_usual_place_is_that_of_most_runs(evaluate, record, runs) -> None:
    def make(rise: float, where: float, **seen: Any) -> Path:
        tray = {"tray": _cube(0.0, 0.8)["cube"]}
        return evaluate(a=(lift, record(_cube(rise, where) | tray, **seen)))

    # One run has a tray too, which is no reason to leave out the others.
    said = compare_repeats([make(0.0, 0.45), *runs("m m")], runs("p p p"))
    assert UNCERTAIN in said and "Left out" not in said and "tray" in said
    # One that only saw the tray at its start does not hide that the cube was moved.
    partly = make(0.0, 0.45, seen=lambda body, now: body == "tray" or now > 4.5)
    before = [partly, *(make(0.0, 0.45) for _ in range(3))]
    said = compare_repeats(before, [make(0.1, 0.47) for _ in range(3)])
    assert "cube started in different places" in said
    late = [
        make(rise, 0.45, seen=lambda body, now: body == "tray" or now > 4.5) for rise in [0.1] * 4
    ]
    assert "few runs show where cube started" in compare_repeats(before, late)
    # Both sides have a place of their own for an object that the other does not have.
    box = record({"box": _cube(0.1)["cube"]})
    others = [evaluate(a=(lambda outcome: 1.0, box)) for _ in range(3)]
    cube = record(_cube(0.0))
    said = compare_repeats([evaluate(a=(lambda outcome: 0.0, cube)) for _ in range(3)], others)
    assert "? Cannot tell yet: better by more than chance, but the setup could" in said
    # The place of the last one is unknown, so it cannot be told that three are most.
    unsure = evaluate(a=(lambda outcome: OperatorAnswer.UNKNOWN, record(_cube(0.1, 0.47))))
    after = [make(0.1, 0.47), make(0.1, 0.47), unsure]
    said = compare_repeats([make(0.0, 0.45) for _ in range(3)], after)
    assert "cube started in different places" in said
    # It borders on others here, and the order of the runs does not choose between them.
    near = [[make(rise, 0.45 + 0.0006 * step) for step in range(4)] for rise in (0.0, 0.1)]
    said = compare_repeats(*near)
    assert "from the usual place" in said and said == compare_repeats(
        *(side[::-1] for side in near)
    )
    # If two places are as usual, there is no usual place.
    before = [make(0.1 * (where > 0.46), where) for where in (0.45, 0.47) for _ in range(3)]
    after = [make(0.1 * (where < 0.46), where) for where in (0.45, 0.47) for _ in range(3)]
    for order in (before, before[::-1]):
        said = compare_repeats(order, after)
        assert (
            "? Cannot tell yet: the setup could not be compared. 3 of 6 passed before, 3 of 6 after.\nThis can be"
            in said
        )


def test_twenty_runs_of_each_are_sorted_at_random(monkeypatch) -> None:
    monkeypatch.setattr("dimos.evals.compare.SPLITS", 1000)
    before = [Path(str(number)) for number in range(20)]
    for passes, verdict in ((18, "better"), (15, "better"), (9, "")):
        passed = {run: number < 8 for number, run in enumerate(before)}
        passed |= {Path(str(20 + number)): number < passes for number in range(20)}
        judged, why = _judge([passed], before)
        assert judged == verdict and ("of 1,000 random ways" in why) == bool(verdict)
        other = [run for run in passed if run not in before]
        assert _judge([passed], other)[1] == why.replace("gain", "loss")
        assert _judge([dict(reversed(passed.items()))], before)[1] == why


@pytest.mark.parametrize("count", [3, 5])
def test_a_missing_stand_does_not_hide_a_regression(evaluate, record, count: int) -> None:
    hung = record(_wrench())
    blind = record(_wrench(), seen=lambda body, now: body != "stand_root")
    up, down = record(_cube(0.08)), record(_cube(0.0))
    before = [evaluate(hang=(hung_tool, hung), pick=(lift, up)) for _ in range(count)]
    stands = [hung] * (count - 1) + [blind]
    after = [evaluate(hang=(hung_tool, path), pick=(lift, down)) for path in stands]
    said = compare_repeats(before, after)
    assert "? Worse by more than chance." in said
    assert f"Check pick first: {count} of {count} passed before, 0 of {count} after." in said
    assert f"Left out: {after[-1].name}, not measured, no reading of stand_root (hang)." in said

    after[0] = evaluate(hang=(lifted("stand_root", by_m=0.05), hung), pick=(lift, down))
    said = compare_repeats(before, after)
    assert "? Worse by more than chance." in said and f"{after[0].name} graded stand_root" in said
    assert f"{after[-1].name} graded" not in said


@pytest.mark.parametrize("count", [1, 3], ids=["pair", "repeats"])
@pytest.mark.parametrize("missing", [False, True])
def test_a_short_circuit_keeps_both_results(
    evaluate, record, count: int, tmp_path: Path, missing: bool
) -> None:
    tray = lifted("tray", by_m=0.05)

    def run(rise: float) -> Path:
        objects = _cube(rise)
        if rise or not missing:
            objects["tray"] = _cube(0.09, 0.7)["cube"]
        path = record(objects)
        return evaluate(
            pick=(lambda result: lift(result) and tray(result), path), other=(lift, path)
        )

    before, after = ([run(rise) for _ in range(count)] for rise in (0.08, 0.0))
    # Two benchmarks gave their runs the same folder name.
    (tmp_path / "later").mkdir()
    after[-1] = after[-1].rename(tmp_path / "later" / before[-1].name)
    both = f"{', '.join(map(str, before))} graded cube and tray"
    cube = f"{', '.join(map(str, after))} graded cube"
    loss, gain = _saved_report(before, after), _saved_report(after, before)
    assert ("broke: 2" if count == 1 else "Worse by more than chance. 6 of 6") in loss
    assert ("fixed: 2" if count == 1 else "Better by more than chance. 0 of 6") in gain
    assert loss.count(f"For pick, {both}, while {cube}.") == 1
    assert gain.count(f"For pick, {cube}, while {both}.") == 1


@pytest.mark.parametrize("count", [1, 3], ids=["pair", "repeats"])
def test_only_different_targets_for_the_same_body_rule_out_a_case(
    evaluate, record, count: int
) -> None:
    path = record(_cube(0.03) | {"cup": _cube(0.08, 0.6)["cube"]})
    easier = lifted("cube", by_m=0.02)
    before = [evaluate(a=(lift, path)) for _ in range(count)]
    after = [evaluate(a=(easier, path)) for _ in range(count)]
    for one, other in ((before, after), (after, before)):
        said = compare_runs(one[0], other[0]) if count == 1 else compare_repeats(one, other)
        assert "Cannot tell" in said and "lift target" in said
        assert not any(word in said.lower() for word in ("fixed", "broke", "better", "worse"))
    cup = lifted("cup", by_m=0.06)
    before = [evaluate(a=(easier, path), b=(lift, path)) for _ in range(count)]
    after = [evaluate(a=(lift, path), b=(cup, path)) for _ in range(count)]
    report = _saved_report(before, after)
    first = report.splitlines()[0]
    assert "Left out a" in first and "lift target" in first and "Nothing broke" not in first
    assert "For b," in report
    assert ("fixed: 1" if count == 1 else "Better by more than chance. 0 of 3") in report
    reverse = compare_runs(after[0], before[0]) if count == 1 else compare_repeats(after, before)
    assert "Left out a" in reverse.splitlines()[0]
    assert ("broke: 1" if count == 1 else "Worse by more than chance. 3 of 3") in reverse


def test_only_roundoff_in_a_lift_target_is_immaterial(evaluate, record) -> None:
    up, down = record(_cube(0.08)), record(_cube(0.0))
    before = [evaluate(a=(lift, up)) for _ in range(3)]
    rise = 0.97 - 0.92
    for target, same in ((rise, True), (0.05 + 1e-11, False)):
        after = [evaluate(a=(lifted("cube", by_m=target), down)) for _ in range(3)]
        pair, repeats = compare_runs(before[0], after[0]), compare_repeats(before, after)
        assert ("broke: 1" in pair) == same and ("? Worse by more than chance." in repeats) == same
        assert ("Left out a" in repeats.splitlines()[0]) != same

    # The same lift reaches the lower target exactly and misses the higher one.
    path = record(_cube(rise))
    before = [evaluate(a=(lift, path)) for _ in range(3)]
    after = [evaluate(a=(lifted("cube", by_m=rise), path)) for _ in range(3)]
    why = "Cannot tell. Left out a because lift targets differ for cube."
    for one, other in ((before, after), (after, before)):
        assert why in compare_runs(one[0], other[0])
        assert why in compare_repeats(one, other)


def test_a_different_suite_preempts_results_and_settings(runs) -> None:
    before, after = runs("m m m ? m m"), runs("p " * 6)
    for index, run in enumerate(before + after):
        _save(run, suite="history" if index == 4 else "math", seed=int(index > 0))
    (before[2] / "manifest.json").unlink()
    _save(before[3])
    for report in (
        _saved_report(before, after),
        compare_repeats(after, before[::-1]),
        compare_runs(before[4], after[0]),
        compare_runs(after[0], before[4]),
    ):
        assert "Cannot tell" in report and "different suites" in report
        assert "math" in report and "history" in report
        assert not any(
            word in report.lower() for word in ("broke", "fixed", "better", "worse", "passed")
        )


def test_replacing_labels_changes_the_suite_even_at_the_same_path(runs, tmp_path: Path) -> None:
    dataset = tmp_path / "questions"
    dataset.mkdir()
    (dataset / "cases.jsonl").write_text('{"id":"a","question":"Empty?"}\n')
    labels = dataset / "labels.jsonl"
    labels.write_text('{"id":"a","answer":"yes"}\n')
    source = source_record(dataset)
    before, after = runs("m m m"), runs("p p p")
    for run in before + after:
        (run / "manifest.json").write_text(json.dumps({"source": source, "agent": None}))
    # An older run has no hashes. It cannot establish or disprove a match for its neighbors.
    legacy = {"kind": "vqa_dataset", "path": str(dataset.resolve())}
    older = {"source": legacy, "agent": {"kwargs": None}}
    (before[0] / "manifest.json").write_text(json.dumps(older))
    assert "? Better by more than chance." in compare_repeats(before, after)
    assert "fixed: 1" in compare_runs(before[1], after[0])
    labels.write_text('{"id":"a","answer":"no"}\n')
    (before[1] / "manifest.json").write_text(json.dumps({"source": source_record(dataset)}))
    for report in (_saved_report(before, after), compare_runs(before[1], after[0])):
        assert "Cannot tell" in report and "different suites" in report
        assert "fixed" not in report and "better" not in report.lower()


def test_moving_vqa_requires_the_whole_dataset_to_match(runs) -> None:
    before, after = runs("p p p"), runs("m m m")
    files = {"cases.jsonl": "q", "labels.jsonl": "a", "assets/photo": "p"}

    def save(run: Path, folder: str, hashes: dict[str, str]) -> None:
        source = {"kind": "vqa_dataset", "path": folder, "fingerprints": hashes}
        (run / "manifest.json").write_text(json.dumps({"source": source}))

    for run in before + after:
        save(run, "old" if run in before else "new", files | {"assets/.DS_Store": run.name})
    assert "broke: 1" in compare_runs(before[0], after[0])
    assert "? Worse by more than chance." in _saved_report(before, after)
    for changed in (
        {},
        {"other": "q"},
        {"cases.jsonl": "q"},
        *(files | {key: "x"} for key in files),
    ):
        save(after[0], "new", changed)
        assert "different suites" in compare_runs(before[0], after[0])
        assert "different suites" in compare_repeats(before, after)


@pytest.mark.parametrize("agent", [{"kwargs": None}, ["bad"]])
def test_a_shared_name_cannot_hide_a_different_suite_kind(runs, agent: Any) -> None:
    one, two, three = runs("m p p")
    _save(one, suite="alpha")
    source = {"kind": "vqa_dataset", "path": "alpha"}
    (two / "manifest.json").write_text(json.dumps({"source": source, "agent": agent}))
    for args in ((one, two), (one, "vs", two, three)):
        result = invoke(*args)
        assert result.exit_code == 0 and "different suites" in result.stdout
        assert "Cannot tell" in result.stdout and "Changed: nothing" not in result.stdout


@pytest.mark.parametrize(
    "contents",
    [
        "{",
        "null",
        '{"source":[]}',
        '{"source":{"kind":[]}}',
        '{"source":{"kind":"vqa_dataset","path":"a","fingerprints":[]}}',
        '{"code":[]}',
        '{"code":["bad"]}',
        '{"agent":[]}',
        '{"agent":["bad"]}',
        '{"agent":{"kwargs":[]}}',
        '{"agent":{"kwargs":["bad"]}}',
        '{"selection":[]}',
        '{"selection":["bad"]}',
        '{"selection":{"case_ids":"abc"}}',
        '{"selection":{"case_ids":["a",1]}}',
    ],
)
def test_a_corrupt_manifest_is_not_a_missing_manifest(runs, contents: str) -> None:
    one, two, three = runs("m p p")
    (two / "manifest.json").write_text(contents)
    for args in ((one, two), (one, "vs", two, three)):
        result = invoke(*args)
        assert result.exit_code == 2 and "manifest.json" in result.stderr


@pytest.mark.parametrize("missing", [1, 2, 3, 4])
def test_settings_across_a_missing_manifest(runs, missing: int) -> None:
    before, after = runs("m m m"), runs("p p p")
    for index, run in enumerate(before + after):
        if index == missing:
            (run / "manifest.json").rename(run / "missing.json")
        else:
            _save(run, grip_force=10 if index < missing else 30)
    said = _saved_report(before, after)
    assert "grip_force 10 -> 30" in said and "Changed: nothing" not in said


def test_an_interior_dirty_manifest_warns_even_with_identical_settings(runs) -> None:
    before, after = runs("m m m"), runs("p p p")
    _save(before[1], dirty=True)
    said = _saved_report(before, after)
    assert said.count("Code had uncommitted changes, which are not compared.") == 1
    assert "Only the setup" not in said
    assert "? Better by more than chance. 0 of 3 passed before, 3 of 3 after." in said


@pytest.mark.parametrize("dirty", [(3,), (1, 3, 4)])
def test_dirty_code_across_a_gap_and_an_earlier_difference_warns_once(runs, dirty) -> None:
    before, after = runs("m " * 5), runs("p " * 5)
    _save(before[0], offset=5)
    (before[2] / "manifest.json").rename(before[2] / "missing.json")
    for index in dirty:
        _save(before[index], dirty=True)
    said = _saved_report(before, after)
    assert "offset 5 -> None" in said and f"No manifest.json in {before[2].name}." in said
    assert said.count("Code had uncommitted changes, which are not compared.") == 1
    assert "Changed: nothing" not in said


def test_a_stopped_run_can_still_show_when_it_began(runs) -> None:
    older = runs("m " * 6)
    newer = runs("p " * 6 + ".")
    said = _saved_report(newer, older)
    assert said.startswith("BEFORE is newer.") and "? Worse by more than chance." in said


@pytest.mark.parametrize(
    ("end", "why"), [(".", "not run"), ("p", "not measured, an error stopped it: write failed")]
)
def test_an_interrupted_trajectory_is_not_a_result(runs, end: str, why: str) -> None:
    before, after = runs(f"m m m {end}"), runs("p p p")
    stopped = before[-1]
    if end == "p":
        _edit(stopped, error="write failed", passed=False, score=0.0)
    (stopped / "a/trajectory.json").write_text('{"steps":[')
    assert f"Left out: {stopped.name}, {why} (a)." in _saved_report(before, after)
    (stopped / "results.jsonl").write_text("{\n")
    bad = invoke(*before, "vs", *after)
    assert bad.exit_code == 2 and "results.jsonl" in bad.stderr


@pytest.mark.parametrize("name", ["vs", "./vs"])
def test_vs_can_name_either_folder_in_a_pair(runs, monkeypatch, name: str) -> None:
    one, two = runs("m p")
    monkeypatch.chdir(one.parent)
    folder = one.rename("vs")
    for left, right in ((name, two), (two, name)):
        pair = invoke(left, right)
        assert pair.exit_code == 0, pair.stderr
        assert pair.stdout.rstrip() == compare_runs(Path(left), Path(right))
    assert "put vs between" in invoke(folder, "vs", two, "vs", two).stderr


def test_saved_run_lists_keep_path_and_group_boundaries(tmp_path: Path) -> None:
    a, b, c, d, e = (tmp_path / name for name in "abcde")
    joined = Path(f"{b} {c}")
    groups = [([a, b, c], [d, e]), ([a, joined], [d, e]), ([a, c, b], [d, e])]
    groups += [([a], [b, c, d, e]), ([a], [joined, d, e])]
    for index, (before, after) in enumerate(groups):
        save_answer(before, after, str(index))
    saved = [json.loads(path.read_text()) for path in tmp_path.glob("compare/*.json")]
    assert sorted(item["answer"] for item in saved) == ["0", "1", "2", "3", "4"]


def test_cli_compares_several_runs(runs) -> None:
    before, after = runs("m m m"), runs("p p p")
    assert invoke(before[0], "vs", after[0]).stdout.rstrip() == compare_runs(before[0], after[0])
    said = invoke(*before, "vs", *after).stdout.rstrip()
    assert said == compare_repeats(before, after)
    assert invoke(*before, after[0], "vs", *after[1:]).exit_code == 0  # is another question
    saved = [json.loads(path.read_text()) for path in after[0].parent.glob("compare/*.json")]
    assert len(saved) == 3
    names = {"before": [run.name for run in before], "after": [run.name for run in after]}
    assert [names] == [{key: one[key] for key in names} for one in saved if one["report"] == said]
    one, two, three = before
    for wrong in (before, ["vs", *after], [one, "vs"], [one, "vs", two, "vs", three]):
        assert "put vs between" in invoke(*wrong).stderr
    assert "a run was named twice" in invoke(*before, "vs", *before).stderr
