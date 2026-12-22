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

"""``dimos evals compare`` on run folders made by the real runner, graded by dimOS's own scorers.

Every recording here is written by hand through ``SqliteStore``: the robot rests until 4 s and moves
until 6 s, and objects go from their first pose to their second at 5 s, unless a test says otherwise.
"""

from __future__ import annotations

from collections import Counter
from collections.abc import Callable, Mapping, Sequence
from contextlib import closing
from functools import partial
from io import StringIO
import json
import math
from pathlib import Path
import random
import shutil
import sqlite3
from typing import Any

import cv2
import numpy as np
import pytest
from typer.testing import CliRunner

from dimos.cli.dimos import main as app
from dimos.evals.agents.base import EvalSubject
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.compare import (
    CHANCE,
    JOINTS,
    _judge,
    _Side,
    _usual_start,
    compare_repeats,
    compare_runs,
)
from dimos.evals.environments.base import Environment, EnvironmentConfig
from dimos.evals.environments.lib.recorded_poses import bodies_asked_for
from dimos.evals.runner import EvalRunner
from dimos.evals.scorers import human, hung_tool, lifted, opened_door
from dimos.evals.types import EvalCase, OperatorAnswer, Outcome, RunningEnvironment, Trajectory
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage

Pose = tuple[tuple[float, float, float], tuple[float, float, float, float]]
Bodies = dict[str, tuple[Pose, Pose]]  # body -> where it starts and where it ends
Grade = Callable[[Outcome], float]

LEVEL = (0.0, 0.0, 0.0, 1.0)
ACROSS = (0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5))


class RecordedConfig(EnvironmentConfig):
    attach: bool = False


class Recorded(Environment):
    """Hands out a finished recording, or fails to start without one."""

    has_robot = True

    config: RecordedConfig

    def __init__(self, path: Path | None, **config: Any) -> None:
        super().__init__(**config)
        self._path = path

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningEnvironment:
        if self._path is None:
            raise TimeoutError("no recording")
        return RunningEnvironment(mcp_url="", streams=(), artifacts={"recording": self._path})


class Idle(EvalSubject):
    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        trajectory = TrajectoryBuilder(inputs, name="idle", model="none")
        trajectory.step(message="done", request=run_dir / "r", response=run_dir / "s")
        return trajectory.build("answer")


@pytest.fixture(autouse=True)
def photos(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """Where the command saves photos, away from the state of whoever runs the tests."""
    monkeypatch.setattr("dimos.evals.compare.STATE_DIR", tmp_path / "state")
    return tmp_path / "state" / "evals" / "compare"


def _save(
    run: Path,
    *,
    code: str = "a" * 40,
    dirty: bool = False,
    module: str = "station.pick",
    suite: str = "",
    **settings: Any,
) -> None:
    """Say what the run saved about its agent and code, whatever the state of this checkout."""
    manifest = json.loads((run / "manifest.json").read_text())
    manifest["agent"] = {"module": module, "kwargs": settings}
    manifest["code"] = {"git_sha": code, "dirty": dirty}
    manifest["source"] = {"kind": "module", "value": suite}
    (run / "manifest.json").write_text(json.dumps(manifest))


@pytest.fixture
def evaluate(tmp_path: Path, monkeypatch) -> Callable[..., Path]:
    """Run cases with the real runner and return the run folder."""

    # _save supplies fixed provenance. Do not run git status for every fixture.
    monkeypatch.setattr("dimos.evals.runner._git_record", dict)

    def run(
        timed: bool = False, attach: bool = False, /, **cases: tuple[Grade, Path | None]
    ) -> Path:
        runner = EvalRunner(out_dir=tmp_path / "evals")
        suite = [
            EvalCase(id=name, inputs="", environment=Recorded(path, attach=attach), grade=grade)
            for name, (grade, path) in cases.items()
        ]
        runner.run(suite, Idle())
        _save(runner.run_dir)
        for trajectory in runner.run_dir.glob("*/trajectory.json"):
            if not timed:  # most tests compare runs in any order
                trajectory.unlink()
        order = len(list(runner.run_dir.parent.glob("case-*")))
        return runner.run_dir.rename(runner.run_dir.with_name(f"case-{order}"))

    return run


@pytest.fixture
def pick(evaluate, record) -> Callable[..., Path]:
    """Run one pick that ends with the cube ``rise_m`` higher. 50 mm is a pass."""

    def run(rise_m: float, start_x: float = 0.45, **how: Any) -> Path:
        return evaluate(cube=(lift, record(_cube(rise_m, start_x), **how)))

    return run


@pytest.fixture
def record(tmp_path: Path) -> Callable[..., Path]:
    """Write a recording by hand and return its path."""

    def write(
        bodies: Bodies,
        *,
        drop_m: float = 0.0,
        creep_m_s: float = 0.0,
        seen: Callable[[str, float], bool | None] | None = None,  # None if no tracker runs
        moves_at: float = 5.0,
        seconds: int = 8,
        joints: Callable[[float], list[float] | None] | None = None,
        speeds: Callable[[float], list[float]] = lambda now: [],  # a real xArm7 reports none
        way: Callable[[float], float] | None = None,
        stamp: Callable[[float], float] = float,
        joint_stamp: Callable[[float], float] | None = None,  # if the simulator has its own clock
        cameras: Mapping[str, tuple[int, ImageFormat]] | None = None,
    ) -> Path:
        path = tmp_path / "recordings" / str(len(list(tmp_path.glob("recordings/*")))) / "memory.db"
        with SqliteStore(path=path) as store:
            states = store.stream("coordinator_joint_state", JointState)
            poses = store.stream("body_poses", TFMessage)
            for tick in range(seconds * 10):
                now = tick / 10
                angle, speed = _turns(now), 0.5 if 4.0 < now < 6.0 else 0.0
                state = JointState(name=["arm/joint1"], position=[angle], velocity=[speed])
                values = joints(now) if joints else None
                if values:
                    names = [f"arm/joint{number}" for number in range(1, len(values) + 1)]
                    state = JointState(name=names, position=values, velocity=speeds(now))
                if values or not joints:
                    states.append(state, ts=(joint_stamp or stamp)(now))
                # Objects spawn drop_m too high and land within the first 0.2 s.
                fall = drop_m * max(0.0, 1.0 - now / 0.2) - creep_m_s * max(0.0, now - 6.0)
                transforms, there = [], None
                for body, ends in bodies.items():
                    share = way(now) if way else float(now >= moves_at)  # how far it has got
                    turn = ends[share >= 1][1]
                    spot = [
                        begin + share * (end - begin)
                        for begin, end in zip(ends[0][0], ends[1][0], strict=True)
                    ]
                    spot[2] += fall
                    there = seen(body, now) if seen else True
                    if there:
                        transforms.append(
                            Transform(
                                translation=Vector3(*spot),
                                rotation=Quaternion(*turn),
                                frame_id="world",
                                child_frame_id=body,
                                ts=stamp(now),
                            )
                        )
                if there is not None:
                    poses.append(TFMessage(*transforms), ts=stamp(now))
                for camera, (shade, kind) in (cameras or {}).items():
                    # Each picture is one color: red tells the run, and green the time.
                    color = (shade, 3 * tick, 200) if kind == ImageFormat.RGB else 3 * tick
                    shape = (24, 32, 3) if kind == ImageFormat.RGB else (24, 32)
                    picture = Image(np.full(shape, color, np.uint8), kind)
                    # As a JPEG, a grey picture would come back in color.
                    codec = "jpeg" if kind == ImageFormat.RGB else "lz4+lcm"
                    store.stream(camera, Image, codec=codec).append(picture, ts=stamp(now))
        return path

    return write


def _wrench(off_m: float = 0.0, *, hung: bool = True) -> Bodies:
    """A frame ``off_m`` out of the stand's slot, and a wrench that ends on its hook or on the table."""
    stand, frame = ((0.5, 0.0, 0.9), LEVEL), ((0.45625 + off_m, 0.045, 0.96445), LEVEL)
    table, hook = ((0.35, -0.2, 0.91), ACROSS), ((0.45625 + off_m, 0.045, 1.0507), ACROSS)
    return {
        "stand_root": (stand, stand),
        "frame_root": (frame, frame),
        "tool_hole1_root": (table, hook if hung else table),
    }


def _door(start_deg: float, end_deg: float) -> Bodies:
    def at(degrees: float) -> Pose:
        half = math.radians(degrees) / 2
        return (0.6, 0.1, 1.1), (0.0, 0.0, math.sin(half), math.cos(half))

    return {"Door_frame": (at(0.0), at(0.0)), "Door_door": (at(start_deg), at(end_deg))}


def _cube(rise_m: float, start_x: float = 0.45) -> Bodies:
    return {"cube": (((start_x, 0.0, 0.92), LEVEL), ((start_x + 0.1, 0.0, 0.92 + rise_m), LEVEL))}


lift = lifted("cube", by_m=0.05)


def told(before: Path, after: Path) -> list[str]:
    """The lines of the report."""
    return [line.strip() for line in compare_runs(before, after).splitlines()]


def _edit(run: Path, **fields: Any) -> None:
    """Change the only result of a run."""
    results = run / "results.jsonl"
    results.write_text(json.dumps(json.loads(results.read_text()) | fields))


def _turns(now: float) -> float:
    """The joint of the stand-in robot, which moves from 4 to 6 s."""
    return min(max(now - 4.0, 0.0), 2.0) * 0.5


def test_a_better_result_from_a_moved_setup_is_not_credited(evaluate, record) -> None:
    before = evaluate(wrench=(hung_tool, record(_wrench(0.018), moves_at=7.5)))
    lines = told(before, evaluate(wrench=(hung_tool, record(_wrench()))))
    assert lines[0].endswith("Cannot tell yet: 1 passed this time, but the setup changed.")
    assert lines[3:7] == [
        "PASSED, CAUSE UNKNOWN",
        "wrench",
        "SETUP CHANGED BETWEEN RUNS",
        "Before: missed. frame_root started 18.0 mm from where it started in the later run",
    ]
    assert lines[-2:] == [
        "Next:   find out what moved frame_root. Leave the motion alone for now.",
        "Do not credit your change for this pass: the start was different.",
    ]


def test_the_same_start_points_at_the_motion_and_admits_chance(evaluate, record) -> None:
    """The first readings differ by 5 mm, because objects were still landing. The starts do not."""
    before = evaluate(wrench=(hung_tool, record(_wrench(), drop_m=0.005)))
    lines = told(before, evaluate(wrench=(hung_tool, record(_wrench(0.0004, hung=False)))))
    assert lines[0] == f"Safe to keep the change? Not yet: 1 broke. {CHANCE}."
    assert lines[5] == "OBJECTS STARTED IN THE SAME PLACE"
    assert "within 1 mm and 1 degree" in lines[6]
    assert lines[7] == "Before: passed"
    assert lines[-2] == "Next:   check the motion or policy."
    assert "cannot rule out chance" in lines[-1]
    # Two millimetres are another start.
    moved = evaluate(wrench=(hung_tool, record(_wrench(0.002, hung=False))))
    assert "SETUP CHANGED BETWEEN RUNS" in told(before, moved)


def test_a_lost_reading_is_never_a_miss(evaluate, record) -> None:
    passed = evaluate(wrench=(hung_tool, record(_wrench())))
    lost = evaluate(
        wrench=(hung_tool, record(_wrench(), seen=lambda body, now: body != "frame_root"))
    )
    assert json.loads((lost / "results.jsonl").read_text())["score"] == 0.0
    lines = told(passed, lost)
    assert lines[1] == "could not be measured: 1"
    assert "After:  not measured, no reading of frame_root" in lines
    assert lines[-1].endswith("a run without a reading is not a miss.")
    lines = told(lost, passed)
    assert lines[1] == "could not be measured: 1"
    assert lines[-1] == "Next:   check tracking or the recording, then run it again."


def test_a_door_that_started_ajar_is_named_with_its_angle(evaluate, record) -> None:
    before = evaluate(door=(opened_door, record(_door(0.0, 9.0))))
    lines = told(before, evaluate(door=(opened_door, record(_door(12.0, 20.0)))))
    assert lines[1] == "passed, cause unknown: 1"
    assert any(line.startswith("Before: missed. Door_door started 12.0 degrees") for line in lines)

    # Quaternion rounding at rest must not look like motion.
    place = 0.45, 0.0, 0.92
    turned = 0.4495244095051939, -0.7297926574333284, -0.5102822195488831, -0.0703031921584841
    again = turned[0], math.nextafter(turned[1], 0.0), *turned[2:]
    still = {"cube": ((place, turned), (place, again))}
    before, after = (evaluate(cube=(lift, record(still, moves_at=7.5))) for _ in range(2))
    assert told(before, after)[1] == "still fails: 1"


def test_what_the_first_line_counts_is_told_before_what_was_fixed(evaluate, record) -> None:
    good, bad, moved = _cube(0.1), _cube(0.0), _cube(0.1, start_x=0.474)
    before = {"fix": bad, "same": good, "far": _cube(0.01), "luck": bad, "lost": good}
    after = {
        "fix": good,
        "same": good,
        "far": _cube(0.0499, start_x=0.474),
        "luck": moved,
        "lost": None,
    }
    broken = {"moved": _cube(0.0, start_x=0.474), "slip": bad}
    earlier, later = (
        {name: (lift, bodies and record(bodies)) for name, bodies in run.items()}
        for run in (before | dict.fromkeys(broken, good), after | broken)
    )
    lines = told(evaluate(**earlier), evaluate(**later))
    assert lines[0].endswith(f"Not yet: 2 broke, but the setup changed in 1. {CHANCE}.")
    assert lines[1] == (
        "broke: 2 | could not be measured: 1 | passed, cause unknown: 1 | still fails: 1 | "
        "fixed: 1 | passed both times: 1"
    )
    headers = "BROKE|COULD NOT BE MEASURED|PASSED, CAUSE UNKNOWN|STILL FAILS|FIXED".split("|")
    assert [line for line in lines if line in headers] == headers
    assert "same" not in lines
    assert any(line.startswith("After:  missed (score 0.99). cube started") for line in lines)

    # A changed start on the improvement does not explain an unrelated regression.
    mixed = [evaluate(slip=run["slip"], luck=run["luck"]) for run in (earlier, later)]
    assert told(*mixed)[0].endswith(f"Not yet: 1 broke. {CHANCE}.")
    for name in broken:
        del earlier[name], later[name]
    assert told(evaluate(**earlier), evaluate(**later))[0].endswith(
        "Cannot tell yet: 1 could not be measured and 1 passed this time, "
        "but the setup changed in 1."
    )


def test_a_gone_recording_cannot_confirm_a_miss_or_a_fix(evaluate, record) -> None:
    missed, passed = record(_wrench(0.018)), record(_wrench())
    before, after = evaluate(wrench=(hung_tool, missed)), evaluate(wrench=(hung_tool, passed))

    passed.unlink()
    lines = told(before, after)
    assert lines[1] == "passed, cause unknown: 1"
    assert f"Later run: its recording is gone: {passed}" in lines

    def recorded_by_another_dimos() -> None:
        with closing(sqlite3.connect(missed)) as store, store:
            store.execute("UPDATE _streams SET config = replace(config, 'dimos.', 'old.')")

    says = "Before: not measured, it scored 0 and its recording"
    for spoil, problem in (
        (recorded_by_another_dimos, "cannot be read"),
        (lambda: missed.write_bytes(b"no recording" * 100), "cannot be read"),
        (missed.unlink, "is gone"),
    ):
        spoil()
        _edit(before, graded_bodies=["wrench"])
        assert f"{says} {problem}: {missed}" in told(before, after)
        _edit(before, graded_bodies=[])  # an unrelated scorer
        assert told(after, before)[1] == "broke: 1"

    # The pass before the change is on record, so a real miss after it still broke something.
    broken = evaluate(wrench=(hung_tool, record(_wrench(0.018))))
    assert told(after, broken)[1] == "broke: 1"


def test_errors_and_cases_that_ran_once_are_not_misses(evaluate, record) -> None:
    good = record(_wrench())
    before = evaluate(wrench=(hung_tool, good), door=(opened_door, record(_door(0.0, 25.0))))
    after = evaluate(wrench=(hung_tool, None))
    _edit(after, error="preflight: no fresh\ncolor_image")
    lines = told(before, after)
    assert lines[0].endswith("Cannot tell yet: 2 could not be measured.")
    assert "After:  not measured, an error stopped it: preflight: no fresh color_image" in lines
    assert "After:  not run" in lines
    assert "Before: not run" in told(after, before)

    # Another suite, or the same one with its cases renamed, says nothing about this change.
    lines = told(before, evaluate(hang=(hung_tool, good)))
    assert "no case in common" in lines[0]
    assert len(lines) == 2


def test_a_recording_that_covers_other_cases_does_not_show_a_start(evaluate, record) -> None:
    """An attached simulator keeps one recording for every case run on it."""
    attached = partial(evaluate, False, True)
    before, after = (attached(cube=(lift, record(_cube(rise)))) for rise in (0.06, 0.0))
    lines = told(before, after)
    assert lines[1] == "broke: 1"
    assert "Later run: its recording covers more than this case (attach=True)" in lines

    # A later case may lose the part. One that was never seen gave no result at all.
    lost = record(_cube(0.06), seen=lambda body, now: now < 5.5)
    before = attached(cube=(lift, lost), other=(lift, lost))
    after = evaluate(cube=(lift, record(_cube(0.0))), other=(lift, record(_cube(0.06))))
    assert told(before, after)[1] == "broke: 1 | passed both times: 1"
    never = record({})
    unseen = attached(cube=(lift, never), other=(lift, never))
    assert "not measured, no reading of cube" in compare_runs(before, unseen)


def test_a_moved_table_does_not_fill_the_report_with_names(evaluate, record) -> None:
    def table(shift_m: float) -> Path:
        cups = {f"cup{number}": (0.45 + shift_m, 0.1 * number, 0.92) for number in range(9)}
        still = {cup: ((place, (0.0, 0.0, 0.0, 1.0)),) * 2 for cup, place in cups.items()}
        return evaluate(task=(lambda outcome: float(not shift_m), record(still)))

    report = compare_runs(table(0.0), table(0.01))
    assert "cup5 started 10.0 mm and 3 more from where they started in the earlier run" in report


@pytest.mark.parametrize("field", ["agent_duration_s", "settled_s"])
def test_a_recording_shorter_than_the_run_shows_no_result(evaluate, record, field) -> None:
    before, after = (
        evaluate(wrench=(hung_tool, record(_wrench(offset)))) for offset in (0.018, 0.0)
    )
    _edit(after, **{field: 10.0})
    assert "After:  not measured, the recording is 2.1 s shorter than the run" in told(
        before, after
    )


def test_a_part_raised_before_the_robot_moved_is_not_its_lift(pick) -> None:
    """The score counts from the first reading, so it also counts a part that a person put up."""
    lines = told(pick(0.0), pick(0.1, moves_at=2.0))
    assert lines[1] == "could not be measured: 1"
    assert any("cube rose 100.0 mm before the robot moved" in line for line in lines)
    # Half a millimetre is noise, and a part that is down again did not need it.
    trembles = pick(0.1, way=lambda now: 0.005 * (now >= 2.0) + 0.995 * (now >= 5.0))
    assert told(pick(0.0), trembles)[1] == "fixed: 1"
    down_again = pick(0.1, way=lambda now: float(2.0 <= now < 5.0))
    assert told(pick(0.1), down_again)[1] == "broke: 1"
    nudged = pick(0.0, way=lambda now: 0.25 * (now >= 3.8) + 0.75 * (now >= 5.0))
    brief_gap = pick(0.1, seen=lambda body, now: not 3.5 < now < 4.5)
    assert "cube started 25.0 mm from where it started" in compare_runs(brief_gap, nudged)


@pytest.mark.parametrize(
    ("seconds", "joints"),
    [
        (8, lambda now: [_turns(now)] if not 1 < now < 3 else None),
        (8, lambda now: [_turns(now)] if now > 1.5 else None),
        (8, lambda now: [_turns(now)] if now < 6.5 else None),
        (8, lambda now: [_turns(now), math.nan if 1 <= now < 4 else 0.0]),
        (1, lambda now: None),
    ],
    ids=["with-a-gap", "from-later-on", "not-to-the-end", "but-a-finger", "at-all"],
)
def test_without_its_joints_nobody_knows_what_the_robot_did(pick, seconds, joints) -> None:
    after = pick(
        0.1, start_x=0.48, moves_at=7.5 if seconds > 1 else 0.5, seconds=seconds, joints=joints
    )
    lines = told(pick(0.0), after)
    assert lines[0].endswith("1 passed this time, but the setup could not be checked.")
    assert "CANNOT TELL WHETHER THE SETUP CHANGED" in lines
    assert lines[6].startswith("Later run: robot joints were not recorded for over a second")
    assert lines[-1].startswith("Next:   check the joint driver or the recorder,")
    assert not any("after the robot stopped" in line for line in lines)


@pytest.mark.parametrize(
    ("was_m", "is_m", "says"),
    [
        (0.1, 0.0, "Not yet: 1 broke, but no joint of the robot moved."),
        (0.0, 0.0, "Nothing broke, but 1 still missed: no joint of the robot moved. One run"),
        (0.0, 0.1, "Cannot tell yet: 1 passed this time, but no joint of the robot moved."),
    ],
)
def test_a_robot_that_never_moved_is_said_first(pick, was_m, is_m, says) -> None:
    still = {
        "joints": lambda now: [0.5, 0.0 if now else math.nan]
    }  # the gripper reports a bit later
    idle = pick(is_m, moves_at=0.5, **still)
    lines = told(pick(was_m), idle)
    assert says in lines[0]
    assert lines[5] == "NO JOINT OF THE ROBOT MOVED"
    assert "Next:   check the emergency stop, that the arm is enabled" in "\n".join(lines)
    assert ("Do not credit the robot for that pass." in lines) == (is_m > 0)
    # Something moved, but not after a stop that never was.
    assert (f"Later run: cube moved {100 * math.hypot(1, 10 * is_m):.1f} mm") in lines
    if is_m:
        assert told(idle, pick(0.0))[1] == "could not be measured: 1"
        assert told(idle, pick(0.1, moves_at=0.5, **still))[1] == "passed, cause unknown: 1"


def test_a_pass_after_a_robot_that_did_nothing_is_not_credited(pick, evaluate, record) -> None:
    lines = told(pick(0.0, joints=lambda now: [0.5]), pick(0.1))
    assert lines[0].endswith(
        "1 passed this time, but no joint of the robot moved in the earlier run."
    )
    assert lines[-2:] == [
        "Next:   repeat the earlier run, where the robot did nothing.",
        "Do not credit your change for this pass until then.",
    ]
    # It takes no tracked object to see that.
    idle = evaluate(cube=(lambda outcome: 0.0, record({}, joints=lambda now: [0.5])))
    assert "1 broke, but no joint of the robot moved." in told(pick(0.1), idle)[0]
    rests = {"cube": (_cube(0.0)["cube"][0],) * 2}
    held = [
        evaluate(cube=(lambda outcome: 1.0, record(rests, drop_m=0.005, joints=lambda now: [0.5])))
        for _ in range(2)
    ]
    assert told(*held)[1] == "passed both times: 1"
    # That was not the robot's pass, unless the task takes no motion at all, as a question does.
    assert told(held[0], pick(0.0))[1] == "could not be measured: 1"
    assert told(held[0], idle)[1] == "broke: 1"
    vertical = {"cube": (rests["cube"][0], ((0.45, 0.0, 1.02), LEVEL))}
    raised = evaluate(cube=(lift, record(vertical, moves_at=0.5, joints=lambda now: [0.0])))
    assert told(held[0], raised)[1] == "passed, cause unknown: 1"


def test_a_hand_may_put_a_part_in_place_slowly(pick) -> None:
    """It takes four seconds, so from one reading to the next the part goes less than 4 mm."""
    slowly = pick(0.1, seconds=12, way=lambda now: min(max(now - 7.2, 0.0) / 4, 1.0))
    assert told(pick(0.0, seconds=12), slowly)[1] == "passed, cause unknown: 1"
    gap = pick(0.1, moves_at=7.5, joints=lambda now: [math.nan if now == 7.4 else _turns(now)])
    assert told(pick(0), gap)[1] == "passed, cause unknown: 1"


def test_a_second_pass_from_another_start_is_pointed_out(evaluate, record) -> None:
    """A door that was already open passes too, so nobody knows whether the robot still can."""
    before = evaluate(cube=(lift, record(_cube(0.1))), peg=(lift, record(_cube(0.1))))
    moved, blind = record(_cube(0.1, start_x=0.474)), record(_cube(0.1), joints=lambda now: None)
    lines = told(before, evaluate(cube=(lift, moved), peg=(lift, blind)))
    assert (
        "Nothing broke, but 2 could not be compared: the setup changed in 1 and the setup could "
        "not be checked in 1. One run"
    ) in lines[0]
    assert "After:  passed. cube started 24.0 mm from where it started in the earlier run" in lines
    # Where neither run can tell, that is how the suite is, and no news.
    again = evaluate(cube=(lift, record(_cube(0.1), joints=lambda now: None)))
    assert told(evaluate(cube=(lift, blind)), again)[1] == "passed both times: 1"


def test_a_part_the_score_does_not_use_may_not_be_the_reason(evaluate, record) -> None:
    def bench(rise_m: float, spare_x: float) -> tuple[Grade, Path]:
        spare = ((spare_x, 0.3, 0.92), LEVEL)
        return lift, record(_cube(rise_m) | {"spare": (spare, spare)})

    before, after = evaluate(cube=bench(0.1, 0.2)), evaluate(cube=bench(0.0, 0.245))
    _edit(after, graded_bodies=[])
    lines = told(before, after)
    assert "Not yet: 1 broke, but the setup changed." in lines[0]
    assert lines[-1].endswith("The score only uses cube, so check the motion or policy too.")
    # Nor does a second pass become news.
    again = evaluate(cube=bench(0.1, 0.245))
    assert told(evaluate(cube=bench(0.1, 0.2)), again)[1] == "passed both times: 1"
    _edit(before, graded_bodies=[])
    assert told(before, after)[-1].endswith("Leave the motion alone for now.")


def test_a_spare_part_seen_late_does_not_hide_a_measured_miss(evaluate, record) -> None:
    def bench(rise_m: float, first_seen: float) -> Path:
        still = _cube(0.0)["cube"][0]
        seen = lambda body, now: body == "cube" or now >= first_seen  # noqa: E731
        return evaluate(cube=(lift, record(_cube(rise_m) | {"spare": (still, still)}, seen=seen)))

    lines = told(bench(0.1, 0.0), bench(0.0, 5.0))
    assert "Not yet: 1 broke, but the setup could not be checked." in lines[0]
    assert "Later run: no reading of spare in the second before the robot moved" in lines

    def answer(score: float) -> Path:
        path = record(_cube(0.0), seen=lambda body, now: now >= 5.0)
        return evaluate(question=(lambda outcome: score, path))

    # A scorer that uses no object at all needs none.
    assert "Not yet: 1 broke, but" in told(answer(1.0), answer(0.0))[0]


def test_photos_stay_in_their_folder(evaluate, record, photos, monkeypatch) -> None:
    """Also those of a run from elsewhere, and if one of them cannot be saved."""
    camera = {"scene": (40, ImageFormat.RGB)}
    ends = [record(_cube(rise), cameras=camera) for rise in (0.1, 0.0)]
    before, after = (evaluate(first=(lift, end), second=(lift, end)) for end in ends)
    for run in (before, after):
        rows = (run / "results.jsonl").read_text()
        (run / "results.jsonl").write_text(rows.replace('"second"', r'"../..\\C:second"'))
    save, saved = cv2.imwrite, []
    monkeypatch.setattr(
        "cv2.imwrite", lambda *args: saved.append(args) or (len(saved) > 1 and save(*args))
    )
    report = compare_runs(before, after)
    (photo,) = photos.rglob("*.png")
    assert photo.name == "003_.._.._C_second.png" and photo.parent.parent == photos
    assert "Next:   see in the photos if the camera or the light changed." in report
    assert "            If not, check the motion or policy.\n" in report
    assert (
        f"one for each case (../..\\C:second)\n            {photo.parent} (../..\\C:second)\n"
        in report
    )
    assert f"could not be saved in {photo.parent} (first)" in report


def test_a_photo_that_cannot_be_saved_does_not_cost_the_report(pick, photos, monkeypatch) -> None:
    cameras = {"scene": (40, ImageFormat.RGB)}
    before, after = pick(0.1, cameras=cameras), pick(0.0, cameras=cameras)
    monkeypatch.setattr("cv2.imwrite", lambda *args: False)
    assert "Photos: could not be saved in" in compare_runs(before, after)
    shutil.rmtree(photos)
    photos.touch()
    assert "broke: 1" in compare_runs(before, after)


def test_cli_compares_and_explains_a_bad_folder(evaluate, record, tmp_path: Path) -> None:
    older, newer = (evaluate(True, cube=(lift, record(_cube(0.1)))) for _ in range(2))
    assert "BEFORE is the newer run." not in compare_runs(older, newer)
    # Without a time in both, only names that dimOS gave can tell.
    for run in (older, newer):
        next(run.glob("*/trajectory.json")).unlink()
        assert "BEFORE is the newer run." not in compare_runs(newer, older)
    late, early = (
        Path(shutil.copytree(older, tmp_path / f"run-20261221-{at}0000-x")) for at in (11, 10)
    )
    assert compare_runs(late, early).startswith("BEFORE is the newer run.")
    before, after = (Path(shutil.copytree(older, tmp_path / f"run-{at}")) for at in ("old", "new"))
    assert "BEFORE is the newer run." not in compare_runs(before, after)
    # Another benchmark keeps the time where its results say.
    for run, hour in ((before, 12), (after, 11)):
        steps = [{"timestamp": f"2026-12-21T{hour}:00:00"}]
        (run / "said.json").write_text(json.dumps({"steps": steps}))
        _edit(run, trajectory="said.json")
    assert compare_runs(before, after).startswith("BEFORE is the newer run.")

    # The same folder twice is a slip of the hand, not a run that broke nothing.
    results = newer / "results.jsonl"
    broken = "{\n" + results.read_text()  # not the last row, so it was not cut off
    for folder, text in ((older, None), *((newer, text) for text in ("{}", "{", "", broken))):
        if text is not None:
            results.write_text(text)
        result = CliRunner().invoke(app, ["evals", "compare", str(older), str(folder)])
        assert result.exit_code == 2, result.output
        assert "results.jsonl" in result.output


def test_answers_about_runs_of_the_same_name_are_all_kept(
    evaluate, record, monkeypatch, tmp_path: Path
) -> None:
    """Another benchmark can give every run the same name, in a directory of its own."""
    monkeypatch.setenv("HOME", str(tmp_path))
    run = evaluate(cube=(lift, record(_cube(0.1))))
    places = ("one", "two", "later")
    one, two, later = (shutil.copytree(run, tmp_path / place / "robolab") for place in places)
    for before in (run, one, two, two):  # the same two runs again replace their answer
        result = CliRunner().invoke(app, ["evals", "compare", str(before), str(later)])
        assert result.exit_code == 0, result.output
    answers = [json.loads(path.read_text()) for path in (tmp_path / "later/compare").iterdir()]
    told_apart = {answer["folders"][0]: (answer["before"], answer["after"]) for answer in answers}
    assert len(answers) == 3 and told_apart == {
        f"~/{run.relative_to(tmp_path)}": ([run.name], ["robolab"]),
        "~/one/robolab": (["~/one/robolab"], ["~/later/robolab"]),
        "~/two/robolab": (["~/two/robolab"], ["~/later/robolab"]),
    }


def test_cli_saves_its_answer_next_to_the_later_run(
    evaluate, record, monkeypatch, tmp_path: Path
) -> None:
    monkeypatch.setenv("HOME", str(tmp_path))
    cameras = {"scene": (40, ImageFormat.RGB)}
    older, newer = (
        evaluate(True, cube=(lift, record(_cube(rise), cameras=cameras))) for rise in (0, 0.1)
    )
    folder = newer.parent / "compare"
    monkeypatch.chdir(newer)
    result = CliRunner().invoke(app, ["evals", "compare", str(older), "."])
    report = result.output.rstrip("\n")
    saved = {"before": [older.name], "after": [newer.name], "answer": report.splitlines()[0]}
    (path,) = folder.iterdir()
    assert "Photos: the start, BEFORE on the left and AFTER on the right" in report
    assert str(tmp_path) in report
    folders = [f"~/{run.relative_to(tmp_path)}" for run in (older, newer)]
    saved |= {"folders": folders, "report": report.replace(str(tmp_path), "~")}
    assert json.loads(path.read_text()) == saved

    def fill_the_disk(path: Path, text: str) -> None:
        path.write_bytes(text[:9].encode())
        raise OSError("No space left on device")

    with monkeypatch.context() as full:
        full.setattr(Path, "write_text", fill_the_disk)
        result = CliRunner().invoke(app, ["evals", "compare", str(older), str(newer)])
    assert "not saved" in result.stderr and json.loads(path.read_text()) == saved
    folder.joinpath(f"{path.stem}.tmp").unlink()
    # Who reads only the answer has to know that the runs may be swapped.
    result = CliRunner().invoke(app, ["evals", "compare", str(newer), str(older)])
    assert result.exit_code == 0 and result.output.startswith("BEFORE is the newer run.")
    (path,) = folder.glob(f"{newer.name}_{older.name}_*.json")
    assert json.loads(path.read_text())["answer"] == " ".join(result.stdout.splitlines()[:2])

    shutil.rmtree(folder)
    folder.write_text("in the way")
    result = CliRunner().invoke(app, ["evals", "compare", str(older), str(newer)])
    assert result.exit_code == 0 and result.stdout.rstrip("\n") == report
    assert "not saved" in result.stderr and len(result.stderr.splitlines()) == 1


def test_questions_about_an_old_recording_have_no_setup(evaluate, record, monkeypatch) -> None:
    monkeypatch.setattr(Recorded, "has_robot", False)
    old = record({})
    right = evaluate(question=(lambda outcome: 1.0, old))
    wrong = evaluate(question=(lambda outcome: 0.0, old))
    for runs, count in ((right, wrong), "broke: 1"), ((wrong, right), "fixed: 1"):
        report = compare_runs(*runs)
        assert report.splitlines()[1] == count
        assert "agent or its model" in report
        assert not any(
            word in report for word in ("START", "SETUP", "by eye", "motion", "recording")
        )


def test_a_zero_without_the_recording_it_needs_is_not_a_miss(evaluate, record) -> None:
    before, after = (evaluate(wrench=(hung_tool, record(_wrench(off_m)))) for off_m in (0.0, 0.018))
    _edit(after, recording="")
    assert told(before, after)[1] == "could not be measured: 1"
    _edit(after, graded_bodies=[])  # its scorer read no pose, so it did not need one
    assert told(before, after)[1] == "broke: 1"
    # Older results do not say what the scorer read. Their misses count, or none ever would.
    for run, unsaid in ((before, {"graded_bodies"}), (after, {"graded_bodies", "recording"})):
        row = json.loads((run / "results.jsonl").read_text())
        row = {key: row[key] for key in row.keys() - unsaid}
        (run / "results.jsonl").write_text(json.dumps(row))
    assert told(before, after)[1] == "broke: 1"


def test_results_find_the_recording_after_a_container_mount(pick, tmp_path: Path) -> None:
    """A --docker worker writes under /state, which the host sees at another path."""
    run = pick(0.1)
    host = tmp_path / "host"
    host.mkdir()
    for name in ("evals", "recordings"):
        (tmp_path / name).rename(host / name)
    row = json.loads((host / "evals" / run.name / "results.jsonl").read_text())
    assert (host / "evals" / run.name / row["recording"]).is_file()
    assert row["graded_bodies"] == ["cube"]
    assert bodies_asked_for.get(None) is None  # a scorer called outside a run is not noted


def test_a_pass_that_came_after_the_robot_stopped_is_not_credited(evaluate, record) -> None:
    """The robot leaves the wrench on the table and stops at 6 s. At 7.5 s it is on its hook."""

    def jolted(now: float) -> list[float]:
        return [_turns(now) + 0.004 * (7.5 <= now < 7.7)] * 2  # by whoever put it there

    missed = evaluate(wrench=(hung_tool, record(_wrench(hung=False))))
    pushed = evaluate(wrench=(hung_tool, record(_wrench(), moves_at=7.5, joints=jolted)))
    lines = told(missed, pushed)
    assert lines[0].endswith(
        "Cannot tell yet: 1 passed this time, but something moved after the robot stopped."
    )
    assert lines[5] == "SOMETHING MOVED AFTER THE ROBOT STOPPED"
    says = "tool_hole1_root moved 301.8 mm, seen 1.5 s after the robot stopped"
    assert f"Later run: {says}" in lines
    assert lines[-1] == "Do not credit the robot for that pass."
    # A pass both times is no better, and a miss after such a pass broke nothing for certain.
    passed = evaluate(wrench=(hung_tool, record(_wrench())))
    assert told(passed, pushed)[1] == "passed, cause unknown: 1"
    lines = told(pushed, missed)
    assert lines[1] == "could not be measured: 1"
    assert lines[-1] == "Do not credit the robot for that pass."
    lines = told(pushed, passed)
    assert lines[1] == "passed, cause unknown: 1"
    assert f"Earlier run: {says}" in lines
    assert lines[-1] == "Do not credit the robot for the earlier pass."
    blind = evaluate(wrench=(lambda outcome: 0.0, record({})))
    lines = told(blind, pushed)
    assert "SOMETHING MOVED AFTER THE ROBOT STOPPED" in lines
    assert "Earlier run: no object positions recorded (body_poses)" in lines
    _edit(pushed, graded_bodies=["stand_root"])  # what the score does not use may move
    assert told(missed, pushed)[1] == "fixed: 1"


@pytest.mark.parametrize(
    "how",
    [
        {"moves_at": 6.5},
        {"creep_m_s": 0.002, "seconds": 30},
        {"way": lambda now: (now >= 5.0) - 0.05 * (7.1 < now < 7.5) - 0.005 * (now >= 7.5)},
        {"moves_at": 7.5, "joints": lambda now: [2 * _turns(now), 0.8 * (4.5 < now < 7.5)]},
        {"moves_at": 7.5, "joints": lambda now: [_turns(now) + 0.05 * (now >= 7.5)] * 2},
        {
            "moves_at": 7.2,
            "joints": lambda now: [_turns(now), 0.8 * (now > 4.5) + 0.03 * (now > 6.8)],
        },
        {"joints": lambda now: [0.06 * _turns(now)]},
        {
            "moves_at": 4.5,
            "seconds": 12,
            "joints": lambda now: [0.015 * now + 0.006 * (now >= 4.0)],
        },
        {  # as an arm creeps to where it holds the part
            "seconds": 12,
            "way": lambda now: (now >= 5.0) * min(1.0, 0.85 + 0.05 * max(0.0, now - 6.0)),
            "joints": lambda now: [_turns(now) + 0.01 * min(3.0, max(0.0, now - 6.0))] * 2,
        },
    ],
)
def test_a_part_that_the_robot_moved_is_its_doing(pick, how) -> None:
    lines = told(pick(0.0), pick(0.1, **how))
    assert lines[1] == "fixed: 1"
    assert not any("after the robot stopped" in line for line in lines)


@pytest.mark.parametrize(
    ("hidden", "credited"),
    [((6.4, 9.0), False), ((4.5, 9.0), False), ((4.5, 5.8), True)],
    ids=["by-a-quick-hand", "as-the-robot-stops", "by-the-robot-itself"],
)
def test_a_part_that_moved_while_it_was_hidden(pick, hidden, credited) -> None:
    """A hand that pushes a part in also hides it from the tracker. So does the robot's own arm."""

    def seen(body: str, now: float) -> bool:
        return not hidden[0] <= now < hidden[1]

    after = pick(0.1, seconds=12, moves_at=5.0 if credited else 8.0, seen=seen)
    lines = told(pick(0.0, seconds=12), after)
    assert lines[1] == ("fixed: 1" if credited else "passed, cause unknown: 1")
    says = "Later run: cube moved 141.4 mm, seen 3.0 s after the robot stopped"
    assert (says in lines) is not credited


def test_tracking_lost_during_the_last_small_step(pick) -> None:
    # At 10 Hz each step is only 0.004 rad, yet the joint is moving at twice the rest speed.
    def run(last_seen: float) -> Path:
        def progress(now: float) -> float:
            return min(1.0, max(0.0, (now - 4.0) / 3.8))

        return pick(
            0.051,
            way=progress,
            joints=lambda now: [0.152 * progress(now)],
            speeds=lambda now: [0.04 if 4.0 < now <= 7.8 else 0.0],
            seen=lambda body, now: now <= last_seen,
        )

    lines = told(run(7.9), run(7.7))
    assert lines[1] == "could not be measured: 1"
    why = "the last reading of cube came before the robot stopped moving"
    assert f"After:  not measured, {why}" in lines


def test_a_part_that_slips_after_the_robot_stopped_is_told_with_the_miss(pick) -> None:
    """The part swings in the grip as the arm stops, and slips out at 7.5 s. The gripper snaps."""

    def snaps_shut(now: float) -> list[float]:
        # Without the weight of the part, the arm springs up a little.
        return [2 * _turns(now) + 0.004 * (now >= 7.5), 0.8 * (now > 4.5) + 0.03 * (now >= 7.5)]

    def swings(now: float) -> float:
        return float(now >= 7.5) or 0.05 * (round(10 * now) % 20 > 9) * (now > 6)

    lines = told(pick(0.1), pick(0.0, way=swings, joints=snaps_shut))
    assert "Not yet: 1 broke." in lines[0]
    assert "Later run: cube moved 100.0 mm, seen 1.5 s after the robot stopped" in lines
    assert lines[-1] == "Next:   find out why: it may have slipped, dropped or been pushed."


@pytest.mark.parametrize(
    ("rise", "how", "why"),
    [
        (
            0.1,
            dict(seen=lambda body, now: now <= 5.4 or None),
            "tracking of cube stopped 2.5 s before the end",
        ),
        (
            0,
            dict(way=lambda now: 0 if now <= 7.4 else math.nan),
            "tracking of cube stopped 0.5 s before the end",
        ),
        (
            0.1,
            dict(
                seen=lambda body, now: now <= 7.8,
                joints=lambda now: [_turns(now), 0.8 * (now > 4.5) + 0.03 * (now >= 7.9)],
            ),
            "the last reading of cube came before the robot stopped moving",
        ),
        (
            0.1,
            dict(seen=lambda body, now: now <= 7.6 or None, joints=lambda now: [0.3 * now]),
            "the last reading of cube came before the robot stopped moving",
        ),
    ],
)
def test_a_result_read_before_the_robot_stopped_is_not_measured(pick, rise, how, why) -> None:
    lines = told(pick(0.1), pick(rise, **how))
    assert lines[1] == "could not be measured: 1"
    assert f"After:  not measured, {why}" in lines


@pytest.mark.parametrize(("was", "now", "cutoff"), [(0.1, 0, 1), (0, 0.1, 0)])
def test_without_a_reading_just_before_it_moved_no_start_is_known(pick, was, now, cutoff) -> None:
    after = pick(now, moves_at=7.5, seen=lambda body, now: now < cutoff or now >= 7.1 or None)
    lines = told(pick(was), after)
    assert lines[0].endswith("Cannot tell yet: 1 could not be measured.")
    assert "Later run: no reading of cube in the second before the robot moved" in lines
    assert lines[-1].startswith("Next:   check tracking or the recorder, then repeat both runs.")
    assert any("moved" in line and "1.5 s after the robot stopped" in line for line in lines)


def test_two_misses_from_the_same_start_cannot_show_why(pick) -> None:
    lines = told(pick(0.0, moves_at=7.5), pick(0.0, moves_at=7.5))
    assert "OBJECTS STARTED IN THE SAME PLACE" in lines
    assert "Later run: cube moved 100.0 mm, seen 1.5 s after the robot stopped" in lines
    assert lines[-1].startswith("Next:   compare with a run that passed.")


def test_help_is_neither_a_pass_nor_a_plain_miss(evaluate, record, monkeypatch) -> None:
    def ask(key: str, off_m: float = 0.0) -> Path:
        monkeypatch.setattr("sys.stdin", StringIO(f"{key}\n"))
        return evaluate(wrench=(human("hang the wrench"), record(_wrench(off_m))))

    runs = {key: ask(key) for key in "ahnu"}
    lines = told(runs["a"], runs["h"])
    assert lines[:2] == ["Safe to keep the change? Not yet: 1 needed help.", "needed help: 1"]
    assert "Before: passed, the operator said" in lines
    assert "After:  finished with help, the operator said" in lines
    moved = told(runs["a"], ask("h", 0.018))
    assert moved[0].endswith("Not yet: 1 needed help, but the setup changed.")
    # The robot did not do it alone before either, so nothing broke.
    for before, after, verdict, count in (
        ("n", "h", "1 finished with help", "finished with help: 1"),
        ("h", "n", "1 still missed", "still fails: 1"),
    ):
        lines = told(runs[before], runs[after])
        assert f"Nothing broke, but {verdict}." in lines[0]
        assert lines[1] == count
    assert told(runs["h"], runs["a"])[1] == "fixed: 1"
    assert "After:  not measured, the operator couldn't tell" in told(runs["a"], runs["u"])

    # Whatever a file written by hand says, help is not a pass.
    _edit(runs["h"], passed=True, score=1.0)
    assert told(runs["a"], runs["h"])[1] == "needed help: 1"
    # The operator saw the miss, whatever became of the recording.
    _edit(runs["n"], recording="", graded_bodies=["tool_hole1_root"])
    assert told(runs["a"], runs["n"])[1] == "broke: 1"


def test_what_the_engineer_changed_is_named(evaluate, record) -> None:
    before, after = (evaluate(cube=(lift, record(_cube(0.1)))) for _ in range(2))
    _save(before, checkpoint="/data/run-7/model.pt", force=20, aim={"x": 1, "y": 2})
    _save(after, checkpoint="/data/run-8/model.pt", force=20, aim={"x": 1, "y": 3}, code="b" * 40)
    assert told(before, after)[2] == (
        "Changed: code version aaaaaaaaaa -> bbbbbbbbbb, "
        "checkpoint run-7/model.pt -> run-8/model.pt, aim 'y': 2} -> 'y': 3}."
    )

    _save(after, **dict.fromkeys("abcde", 1))
    assert told(before, after)[2].endswith("a None -> 1, 4 more in manifest.json.")
    _save(after, suite="/home/me/other.py", **dict.fromkeys("abcde", 1))
    assert told(before, after)[2].startswith("Changed: suite ")  # it is never cut off
    for run in (before, after):
        path = run / "manifest.json"
        manifest = json.loads(path.read_text())
        manifest["agent"]["kwargs"] = {"suite": "fixed"}
        path.write_text(json.dumps(manifest))
    assert told(before, after)[2] == "Changed: suite  -> /home/me/other.py."

    prompt = "Pick up the red cup by its handle and place it on the {} shelf"
    _save(before, prompt=prompt.format("upper"), suite="/home/me/station.py:near")
    _save(after, prompt=prompt.format("lower"), suite="/home/me/station.py:far", dirty=True)
    assert told(before, after)[2] == (
        "Changed: suite near -> far, "
        "prompt and place it on the upper shelf -> and place it on the lower shelf. "
        "Code had uncommitted changes, which are not compared."
    )

    _save(before, module="station.come")
    _save(after)
    assert "agent station.come -> station.pick" in told(before, after)[2]
    _save(before)
    assert "nothing in the saved agent, its settings or the code. Only" in told(before, after)[2]
    (after / "manifest.json").unlink()
    assert told(before, after)[2] == "Changed: unknown, no manifest.json in case-1."


def test_the_photo_shows_each_camera_as_the_robot_first_moved(
    evaluate, record, photos, monkeypatch
) -> None:
    """A physical station: cameras, but no object positions. The robot is surely at rest at 3.8 s."""

    def station(
        result: float, bodies: Bodies | None = None, rad_s: float = 0.0, **cameras: Any
    ) -> tuple[Grade, Path]:
        busy = {"joints": lambda now: [rad_s * now]} if rad_s else {}
        path = record(bodies or {}, cameras=cameras, **busy)
        with SqliteStore(path=path) as store:
            depth = Image(np.ones((24, 32), np.float32), ImageFormat.DEPTH)
            store.stream("depth", Image, codec="lz4+lcm").append(depth, ts=0.0)
            front = Image(np.full((24, 32, 3), (10, 100, 200), np.uint8), ImageFormat.RGB)
            compressed = CompressedImage.from_image(front)
            store.stream("front", CompressedImage).append(compressed, ts=0.0)
            compressed.data = compressed.data[:99]
            store.stream("torn", CompressedImage).append(compressed, ts=0.0)
        return lambda outcome: result, path

    labels = []
    draw = cv2.putText

    def label(cell, text, *args):
        labels.append(text)
        return draw(cell, text, *args)

    monkeypatch.setattr(cv2, "putText", label)
    red, infrared = ImageFormat.RGB, ImageFormat.GRAY
    before = evaluate(
        insert=station(1.0, scene=(40, red), side=(0, infrared)),
        place=station(1.0, rad_s=0.3),  # already moving, so its first picture has to do
        same=station(1.0, scene=(40, red)),
        still=station(0.0),
        alike=station(0.0, _cube(0.0)),
        blind=(lambda outcome: 1.0, record({})),
    )
    after = evaluate(
        insert=station(0.0, scene=(90, red), side=(0, infrared), wrist=(140, red)),
        place=station(0.0, rad_s=0.3),
        same=station(1.0, scene=(90, red)),
        still=station(0.0),
        alike=station(0.0, _cube(0.0)),
        blind=station(0.0),
    )
    report = compare_runs(before, after)

    assert "no object positions recorded (body_poses)" in report
    path = next(photos.glob("case-0_case-1_*/001_insert.png"))
    assert f"one for each case (insert, place)\n            {path.parent} (insert, place)" in report
    # A case that still misses has to be checked by eye as well. One that passes both times has not.
    assert f"            {path.with_name('004_still.png')}\n" in report
    saved = sorted(photo.stem for photo in photos.rglob("*.png"))
    assert saved == ["001_insert", "002_place", "004_still"]
    sheet = cv2.imread(str(path)).astype(int)
    assert labels[:2] == ["BEFORE front", "AFTER front"]
    assert labels[6] == "BEFORE wrist: no picture"
    assert sheet.shape == (4 * (32 + 24), 2 * 32, 3)
    front, scene, side, wrist = (sheet[32 + 12 + 56 * row] for row in range(4))
    at_rest = 3 * 38
    for pixel, color in (
        (front[16], (200, 100, 10)),
        (scene[16], (200, at_rest, 40)),
        (scene[32 + 16], (200, at_rest, 90)),
        (side[16], (at_rest,) * 3),
        (side[32 + 16], (at_rest,) * 3),
        (wrist[16], (0, 0, 0)),  # the run before did not have this camera
        (wrist[32 + 16], (200, at_rest, 140)),
    ):
        assert np.abs(pixel - color).max() < 3  # JPEG is not exact, and 3 is one picture later

    # Two pairs of runs with the same names, as on two computers, keep their own photos.
    for run in (before, after):
        shutil.copytree(run, run.parent.with_name("elsewhere") / run.name)
    compare_runs(*(run.parent.with_name("elsewhere") / run.name for run in (before, after)))
    assert len(list(photos.glob("case-0_case-1_*/001_insert.png"))) == 2


def test_cases_with_the_same_explanation_share_it(evaluate, record) -> None:
    before = evaluate(near=(lift, record(_cube(0))), far=(lift, record(_cube(0), moves_at=7.5)))
    after = evaluate(near=(lift, record(_cube(0.1))), far=(lift, record(_cube(0.1))))
    lines = told(before, after)
    assert lines[lines.index("FIXED") + 1] == "near, far"
    assert lines[1] == "fixed: 2"
    assert "the motion or policy may be the reason" in lines[-2]
    assert lines.count("OBJECTS STARTED IN THE SAME PLACE") == 1
    assert "Earlier run: cube moved 100.0 mm, seen 1.5 s after the robot stopped (far)" in lines


@pytest.mark.parametrize(
    ("jumps_at", "offset", "moves_at"), [(4.6, 0.7, 7.5), (6.4, 0.7, 5.0), (5.5, 1.5, 4.6)]
)
def test_a_clock_that_jumps_back_midway_changes_nothing(pick, jumps_at, offset, moves_at) -> None:
    def run(offset):
        return pick(
            0.1,
            start_x=0.47,
            moves_at=moves_at,
            stamp=lambda now: now - offset * (now >= jumps_at),
        )

    before = pick(0.0)
    report = compare_runs(before, run(offset))
    assert report == compare_runs(before, run(0))
    assert ("Later run: cube moved" in report) == (moves_at > 7)


@pytest.mark.parametrize(
    ("stamp", "joint_stamp"),
    [
        (lambda now: now + 0.6, lambda now: now + 0.6 * (now < 6.5)),
        (float, lambda now: now + 0.1 * now * (now < 6.5)),
        (float, lambda now: now - 0.6 * (now >= 0.5)),
    ],
    ids=["ahead-all-along", "ran-ahead", "right-at-first"],
)
def test_the_clock_is_set_back_but_not_that_of_the_simulator(
    pick, evaluate, record, stamp, joint_stamp
) -> None:
    """Then the result still counts, but nobody can tell what the objects did at which time."""
    way = {"way": lambda now: 0 if now < 5 else 1.1 if now < 7.4 else 1}  # it slips after the stop
    after = pick(0.06, **way, stamp=stamp, joint_stamp=joint_stamp)
    lines = told(after, pick(0.0))
    assert "Not yet: 1 broke, but the setup could not be checked." in lines[0]
    assert "Earlier run: the computer's clock was set back during the recording" in lines
    assert told(pick(0.0), after)[1] == "passed, cause unknown: 1"
    # Without objects there is nothing to line up.
    idle = record({}, joints=lambda now: [0.5], stamp=joint_stamp)
    lines = told(evaluate(cube=(lambda outcome: 0.0, idle)), pick(0.1))
    assert "Earlier run: no joint of the robot moved" in lines
    # Its last reading may seem to come long before the end.
    assert told(pick(0.1), pick(0.0, stamp=stamp, joint_stamp=joint_stamp))[1] == "broke: 1"


@pytest.mark.parametrize(
    "stamp",
    [lambda now: now - 0.7 * (now >= 7.5), lambda now: min(now, 7.8)],
    ids=["latest-is-not-last", "latest-is-shared"],
)
def test_a_clock_that_jumps_back_at_the_end_leaves_the_result_open(pick, stamp) -> None:
    lines = told(pick(0.1), pick(0.0, stamp=stamp))
    assert lines[1] == "could not be measured: 1"
    assert any("After:  not measured, the clock stopped or jumped back" in line for line in lines)


@pytest.mark.parametrize(
    "joint",
    [
        lambda now: [0.3 * now],
        lambda now: [0.01 * now],
        lambda now: [0.1 * (round(10 * now) % 3)],
    ],
    ids=["already-moving", "creeping", "returns-within-window"],
)
def test_a_robot_that_moves_as_the_recording_begins_and_ends(pick, joint) -> None:
    """The time ran out. A tracker that is slower than the joints then ends before them."""
    after = pick(0, joints=joint, seen=lambda body, now: round(10 * now) % 3 == 0 or None)
    lines = told(pick(0.1), after)
    assert "Not yet: 1 broke, but the setup could not be checked." in lines[0]
    assert "Later run: the recording does not show when the robot began to move" in lines
    assert lines[-1].startswith("Next:   check by eye that every part is back where it was.")


@pytest.mark.parametrize(
    ("start", "joints"),
    [
        (6.5, None),
        (5.5, lambda now: None if 0.5 < now < 2.1 else [_turns(now)]),
        (0.2, lambda now: [min(now, 0.5)]),
        (3.2, lambda now: None if 2.6 < now < 3 else [max(0.0, min(now - 3, 0.5))]),
        (4.1, lambda now: None if now == 4.1 else [_turns(now)]),
    ],
    ids=["after-stop", "joint-gap", "immediate", "short-pause", "missing-step"],
)
def test_a_miss_first_seen_after_the_robot_moved_is_not_measured(pick, start, joints) -> None:
    after = pick(
        0.08, moves_at=min(start, 5.0), seen=lambda body, now: now >= start or None, joints=joints
    )
    assert "After:  not measured, no reading of cube before the robot moved" in told(
        pick(0.08), after
    )


def test_a_case_that_neither_run_got_to_is_told(evaluate, record) -> None:
    """Both runs were stopped after the first of two cases, one of them as it saved the second."""
    runs = [evaluate(**{name: (lift, record(_cube(0.1))) for name in "ab"}) for _ in range(2)]
    for run, cut_off in zip(runs, (False, True), strict=True):
        results = run / "results.jsonl"
        first, second = results.read_text().splitlines()
        results.write_text(f"{first}\n{second[:40]}" if cut_off else first)
    lines = told(*runs)
    assert lines[1] == "could not be measured: 1 | passed both times: 1"
    assert "Before: not run" in lines and "After:  not run" in lines


def test_a_part_that_rose_after_it_was_first_seen_did_pass(pick) -> None:
    first, late, again = (
        pick(0.08, seen=lambda body, now, first=first: now >= first or None)
        for first in (0, 4.6, 4.6)
    )
    assert told(first, late)[1] == "passed both times, not comparable: 1"
    assert told(late, again)[1] == "passed both times, not comparable: 1"
    assert told(late, first)[1] == "passed both times: 1"


def test_a_door_that_swung_open_in_the_first_second_is_not_the_robots(evaluate, record) -> None:
    def swung(degrees: float) -> Path:
        path = record(_door(0, degrees), moves_at=0.5, joints=lambda now: [0.0])
        return evaluate(door=(opened_door, path))

    assert told(swung(30), swung(30))[1] == "passed, cause unknown: 1"
    assert told(swung(30), swung(0))[1] == "could not be measured: 1"


@pytest.mark.parametrize(
    ("joints", "last"),
    [(None, 3.8), (lambda now: [0.1 * now], 0.2)],
    ids=["rests-first", "moves-at-once"],
)
def test_a_camera_that_comes_late_does_not_show_the_start(evaluate, record, joints, last) -> None:
    def station(now: float, score: float) -> Path:
        path = record({}, joints=joints)
        with SqliteStore(path=path) as store:
            image = Image(np.ones((24, 32, 3), np.uint8), ImageFormat.RGB)
            store.stream("scene", Image, codec="jpeg").append(image, ts=now)
        return evaluate(task=(lambda outcome: score, path))

    assert "Photos:" in compare_runs(station(last, 1.0), station(last, 0.0))
    assert "Photos:" not in compare_runs(station(last, 1.0), station(last + 0.1, 0.0))


def test_a_robot_without_joints_or_objects_shows_its_first_pictures(
    evaluate, record, photos
) -> None:
    """As a Go2, which records its cameras and where it walks."""

    def walk(score: float, late: float) -> Path:
        path = record(
            {},
            joints=lambda now: None,
            cameras={"scene": (40, ImageFormat.RGB)},
            stamp=lambda now: 1.8e9 + now,
        )
        with SqliteStore(path=path) as store:
            image = Image(np.ones((24, 32, 3), np.uint8), ImageFormat.RGB)
            store.stream("second", Image, codec="jpeg").append(image, ts=1.8e9 + late)
        return evaluate(task=(lambda outcome: score, path))

    # After more than a quarter second, it may be on its way.
    for before, late, cameras in (("case-0", 0.2, 2), ("case-2", 0.4, 1)):
        assert "Photos:" in compare_runs(walk(1.0, late), walk(0.0, late))
        (photo,) = photos.glob(f"{before}_*/001_task.png")
        picture = cv2.imread(str(photo))
        assert len(picture) == cameras * (32 + 24)
        assert picture[32 + 12, 16, 1] < 3  # green tells the time


def test_a_robot_that_moves_at_once_was_at_rest_if_its_driver_says_so(pick) -> None:
    """A simulated bench whose first action is already a motion."""

    def run(rise_m: float, start_x: float = 0.45, first: tuple = (0.0,), then: float = 0.3) -> Path:
        speeds = lambda now: [then] if now else [*first]  # noqa: E731
        return pick(rise_m, start_x, joints=lambda now: [0.3 * now], speeds=speeds)

    assert "Not yet: 1 broke. " in told(run(0.1), run(0.0))[0]
    assert "1 broke, but the setup changed." in told(run(0.1), run(0.0, start_x=0.474))[0]
    # Its gripper reports speeds, but the arm does not.
    arm = pick(
        0.0,
        joints=lambda now: [0.3 * now, 0.1 * max(now - 4, 0)],
        speeds=lambda now: [0.0, 0.1 * (now > 4)],
    )
    # It was moving already, or its driver says nothing at first, or always 0.
    for unknown in (run(0.0, first=(0.3,)), run(0.0, first=()), run(0.0, then=0.0), arm):
        assert "1 broke, but the setup could not be checked." in told(run(0.1), unknown)[0]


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
    assert "? Better by more than chance." in compare_repeats(runs("i i m"), runs("p p p"))
    # Stopping one run before the second case cannot supply its missing start.
    said = compare_repeats(runs("mi mi mi mi mi m."), runs("mp mp mp mp mp"))
    assert "? Cannot tell yet: better by more than chance, but" in said


def test_a_robot_that_did_nothing_missed(runs) -> None:
    lines = compare_repeats(runs("p p p"), runs("i i i")).splitlines()
    assert "? Worse by more than chance. 3 of 3 passed before, 0 of 3 after." in lines[0]
    did_nothing = (
        "No joint of the robot moved in these misses: case-3 (a), case-4 (a) and case-5 (a)."
    )
    assert lines[2] == did_nothing and len(lines) == 4


def test_the_setup_moved_between_the_two_sides(runs) -> None:
    before = runs("m m m")
    said = compare_repeats(before, runs("e e e"))
    assert "? Cannot tell yet: better by more than chance, but the setup could not be" in said
    assert said.endswith("The setup could not be compared: cube started in different places (a).")
    said = compare_repeats(runs("p p p"), runs("e e e"))
    assert "? Nothing broke, but the setup could not be compared. 3 of 3 passed" in said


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


def test_the_robot_need_not_move_to_answer_a_question(evaluate, record) -> None:
    still = record({"cube": _cube(0.0)["cube"][:1] * 2}, joints=lambda now: [0.5])
    wrong, right = ((lambda outcome, score=score: score, still) for score in (0.0, 1.0))
    said = compare_repeats(*([evaluate(a=answer) for _ in range(3)] for answer in (wrong, right)))
    assert "but the setup could not be compared. 0 of 3 passed before, 3 of 3 after." in said
    assert "Left out" not in said and "in these misses" not in said


def test_the_usual_place_is_that_of_most_runs(evaluate, record, runs) -> None:
    def make(rise: float, where: float, **seen: Any) -> Path:
        tray = {"tray": _cube(0.0, 0.8)["cube"]}
        return evaluate(a=(lift, record(_cube(rise, where) | tray, **seen)))

    # One run has a tray too, which is no reason to leave out the others.
    said = compare_repeats([make(0.0, 0.45), *runs("m m")], runs("p p p"))
    assert "? Better by more than chance." in said and "Left out" not in said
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
        assert "? Cannot tell yet. 3 of 6 passed before, 3 of 6 after.\nThis can be" in said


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


def test_cli_compares_several_runs(runs) -> None:
    def invoke(*args: Path | str) -> Any:
        return CliRunner().invoke(app, ["evals", "compare", *map(str, args)])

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
