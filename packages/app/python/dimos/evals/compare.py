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

"""``dimos evals compare``: what a change broke or fixed, and whether the setup moved as well.

Whether a case passed is its own scorer's word. The recordings add what a score cannot say: whether
its readings count, where objects were before the robot moved, and what moved after it stopped.
"""

from __future__ import annotations

from collections import Counter
from contextlib import suppress
from dataclasses import dataclass, field
from enum import Enum
import hashlib
from itertools import pairwise
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import tempfile
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.constants import STATE_DIR
from dimos.evals.environments.lib.recorded_poses import is_finite_pose
from dimos.evals.environments.live import LiveEnvironmentConfig
from dimos.evals.types import OperatorAnswer
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

Shift = tuple[float, float]  # mm and degrees
Times = NDArray[np.float64]
SAME_PLACE = 1.0, 1.0  # two starts closer than this are the same, whatever the task
SAME = "Every tracked object started within 1 mm and 1 degree of its place in the other run."
TREMBLE = 4.0, 10.0  # in a second; a gripped part does up to 2.5 mm and 7.5 degrees in simulation
CREEP_RAD = 0.002  # in a second; that moves the hand by a millimetre or two
SETTLE_S = 1.0  # a part that drops as the robot stops lies still by then; older readings are old
MOVE_WINDOW_S = 0.25  # long enough to tell a slow joint from a noisy one
LABEL_PX = 32  # above each picture
JOINTS = "coordinator_joint_state"
WAIT = "Leave the motion alone until then"
CHANCE = "One run of each cannot rule out chance"
SIDES = "the start, BEFORE on the left and AFTER on the right"
UNSAVED = "could not be saved in"


class Group(Enum):
    """What became of a case, what the first line answers then, and what it calls such cases."""

    BROKE = "BROKE", "Not yet", "broke"
    HELPED = "NEEDED HELP", "Not yet", "needed help"
    UNMEASURED = "COULD NOT BE MEASURED", "Cannot tell yet", "could not be measured"
    UNSURE = "PASSED, CAUSE UNKNOWN", "Cannot tell yet", "passed this time"
    FAILS = "STILL FAILS", "Nothing broke", "still missed"
    STILL_HELPED = "FINISHED WITH HELP", "Nothing broke", "finished with help"
    APART = "PASSED BOTH TIMES, NOT COMPARABLE", "Nothing broke", "could not be compared"
    FIXED = "FIXED", "Nothing broke", ""
    UNCHANGED = "PASSED BOTH TIMES", "Nothing broke", ""


STILL = "no joint of the robot moved"
WAS_STILL = "NO JOINT OF THE ROBOT MOVED IN THE EARLIER RUN"
MOVED = "SETUP CHANGED BETWEEN RUNS"
UNSEEN = "CANNOT TELL WHETHER THE SETUP CHANGED"
LATE = "SOMETHING MOVED AFTER THE ROBOT STOPPED"
COUNTED = tuple(group for group in Group if group.value[2])
SETUP = Group.BROKE, Group.HELPED, Group.UNSURE, Group.APART
CAVEATS = {  # what the first line adds for whoever reads no further, and to which counts
    STILL.upper(): (STILL, COUNTED),
    WAS_STILL: (f"{STILL} in the earlier run", COUNTED),
    MOVED: ("the setup changed", SETUP),
    UNSEEN: ("the setup could not be checked", SETUP),
    LATE: ("something moved after the robot stopped", (Group.UNSURE,)),
}


@dataclass
class _Side:
    """How one run of a case ended, and what its recording adds."""

    outcome: str  # as saved; empty without a result
    said: str
    fix: str = ""  # what to do when that says nothing about the robot
    graded: list[str] = field(default_factory=list)  # the objects the score was read from
    seen: set[str] = field(default_factory=set)  # every object with a reading
    start: dict[str, Transform] = field(default_factory=dict)  # just before the robot moved
    gap: str = ""  # why there is no start
    late: list[str] = field(default_factory=list)  # what moved after the robot stopped
    views: dict[str, NDArray[Any]] = field(default_factory=dict)  # each camera at the start


def compare_runs(before: Path, after: Path) -> str:
    """What changed between two run folders, broken cases first."""
    before, after = before.resolve(), after.resolve()
    if before == after:
        raise ValueError("BEFORE and AFTER are the same folder")
    runs = _load(before), _load(after)
    changed = _changes(before, after)
    if not runs[0].keys() & runs[1].keys():
        why = "the runs have no case in common, as with another suite or renamed cases"
        return f"Safe to keep the change? Cannot tell: {why}.\n{changed}"
    # Cases that share a finding and what to do about it are told together.
    groups: dict[Group, dict[tuple[str, ...], dict[str, Any]]] = {group: {} for group in Group}
    caveats: Counter[tuple[str, str]] = Counter()
    photos = STATE_DIR / "evals" / "compare" / _file_name(before, after)
    for number, case_id in enumerate(runs[0] | runs[1], 1):
        earlier, later = (_side(run.get(case_id, {})) for run in runs)
        group, said = _compare(earlier, later)
        head = "".join(said[""][:1])
        look = earlier.outcome != later.outcome or head in (MOVED, UNSEEN)
        if look and group != Group.UNCHANGED and earlier.views and later.views:
            # The number keeps apart what looks the same as a file name, and sorts like the suite.
            name = re.sub(r"[^\w.-]", "_", case_id)
            said["Photos:"] = _save_photo(photos / f"{number:03}_{name}.png", earlier, later)
        groups[group].setdefault((head, *said["Next:"]), {})[case_id] = said
        caveat, concerns = CAVEATS.get(head, ("", ()))
        caveats[group.value[1], caveat] += group in concerns

    counts = {group: sum(map(len, blocks.values())) for group, blocks in groups.items()}
    answer = next(group.value[1] for group in Group if counts[group])
    named = [group for group in COUNTED if counts[group] and group.value[1] == answer]
    total = sum(counts[group] for group in named)
    whys = {why: count for (told, why), count in caveats.items() if told == answer and count}
    found = _names([f"{counts[group]} {group.value[2]}" for group in named])
    caveat = _names([why + f" in {count}" * (count < total) for why, count in whys.items()])
    fine = answer == "Nothing broke"
    first, second = (", but ", ": ") if fine else (": ", ", but ")
    answer += first * bool(found) + found + second * bool(caveat) + caveat
    chance = f" {CHANCE}." if fine or counts[Group.BROKE] else ""
    report = [f"Safe to keep the change? {answer}.{chance}"]
    one, other = (_began(run, cases) for run, cases in zip((before, after), runs, strict=True))
    if one[:1] == other[:1] and one > other:  # both a time, or both a name
        report.insert(0, "BEFORE is the newer run. If you swapped them, broke and fixed swap too.")
    report.append(
        " | ".join(f"{group.value[0].lower()}: {count}" for group, count in counts.items() if count)
    )
    report.append(changed)
    for group, blocks in groups.items():
        if blocks and group != Group.UNCHANGED:
            lines = [line for cases in blocks.values() for line in _block(cases)]
            report += [group.value[0], *lines, ""]
    return "\n".join(report).rstrip()


def save_answer(before: Path, after: Path, report: str) -> None:
    """Save the report next to the later run, for a viewer that shows both runs."""
    before, after = before.resolve(), after.resolve()
    # Others may read it, on other computers.
    texts = report, str(before), str(after)
    report, *folders = (text.replace(str(Path.home()), "~") for text in texts)
    # A viewer knows runs by their names, but another benchmark can give all of its runs the same.
    names = folders if before.name == after.name else [before.name, after.name]
    lines = report.splitlines()
    answer = " ".join(lines[: 1 + lines[0].startswith("BEFORE")])  # with the warning about a swap
    path = after.parent / "compare" / f"{_file_name(before, after)}.json"
    path.parent.mkdir(exist_ok=True)
    saved = {"before": names[:1], "after": names[1:], "folders": folders}
    with tempfile.TemporaryDirectory(dir=path.parent) as folder:
        partial = Path(folder) / "answer.tmp"
        partial.write_text(json.dumps(saved | {"answer": answer, "report": report}))
        partial.replace(path)  # at once, so that nobody reads half an answer


def _file_name(before: Path, after: Path) -> str:
    """The name of what is saved about two runs, also if other runs have the same names."""
    tag = hashlib.sha256(f"{before}\n{after}".encode()).hexdigest()[:8]
    return f"{before.name}_{after.name}_{tag}"


def _block(cases: dict[str, dict[str, list[str]]]) -> list[str]:
    """Cases that share an explanation, and the explanation once."""
    lines = [f"  {', '.join(cases)}"]
    for label in ("", "Before:", "After:", "Photos:", "Next:"):
        holds: dict[str, list[str]] = {}
        for case_id, said in cases.items():
            for text in said.get(label, ()):
                holds.setdefault(text, []).append(case_id)
        if label == "Photos:" and len(holds) > 2:
            folder = next(str(Path(text).parent) for text in holds if text.endswith(".png"))
            each = {f"{SIDES}, one for each case": holds[SIDES], folder: holds[SIDES]}
            holds = each | {text: ids for text, ids in holds.items() if text.startswith(UNSAVED)}
        for index, (text, ids) in enumerate(holds.items()):
            only = "" if len(ids) == len(cases) else f" ({', '.join(ids)})"
            lines.append(f"    {'' if index else label:{8 * bool(label)}}{text}{only}")
    return lines


def _changes(*runs: Path) -> str:
    """What the two manifests say was changed."""
    if missing := [run.name for run in runs if not (run / "manifest.json").exists()]:
        return f"Changed: unknown, no manifest.json in {_names(missing)}."
    saved, dirty = [], False
    for manifest in (json.loads((run / "manifest.json").read_text()) for run in runs):
        agent, code, suite = (manifest.get(key) or {} for key in ("agent", "code", "source"))
        # The suite first, since another one can mean other cases by the same names.
        facts = {"suite": suite.get("value"), "agent": agent.get("module")}
        facts["code version"] = str(code.get("git_sha"))[:10]
        for key, value in (agent.get("kwargs") or {}).items():
            facts[f"agent.{key}" if key in facts else key] = value
        saved.append(facts)
        dirty |= bool(code.get("dirty"))
    changed = []
    for key in saved[0] | saved[1]:
        if saved[0].get(key) != saved[1].get(key):
            one, other = (str(run.get(key)) for run in saved)
            # Without the folder or values they share, but with the key of a value that differs.
            shared = os.path.commonprefix([one, other]).replace(": ", "  ")
            cut = max(len(shared) - 20, *(shared.rfind(mark) + 1 for mark in "/:,{[("))
            changed.append(f"{key} {one[cut:].strip():.40} -> {other[cut:].strip():.40}")
    changed[4:] = [f"{len(changed) - 4} more in manifest.json"] * (len(changed) > 4)
    text = (
        f"Changed: {', '.join(changed) or 'nothing in the saved agent, its settings or the code'}."
    )
    if dirty:
        return f"{text} Code had uncommitted changes, which are not compared."
    why = " Only the setup, an unsaved change or chance can explain a new result."
    return text if changed else text + why


def _load(run_dir: Path) -> dict[str, dict[str, Any]]:
    """The results of a run by case, with the full path of each recording."""
    *lines, last = (run_dir / "results.jsonl").read_text().split("\n")
    done = [json.loads(line) for line in lines if line]
    with suppress(json.JSONDecodeError):  # cut off, if the run was killed or the disk was full
        done.append(json.loads(last))
    rows = {row["case_id"]: row for row in done}
    if not rows:
        raise ValueError(f"{run_dir} ran no cases")
    for row in rows.values():
        if row.get("recording"):
            row["recording"] = (run_dir / row["recording"]).resolve()
    manifest = run_dir / "manifest.json"
    selection = json.loads(manifest.read_text()).get("selection") if manifest.exists() else None
    # A run that was stopped did not get to every case, and the other may not have either.
    return {case_id: {} for case_id in (selection or {}).get("case_ids", ())} | rows


def _began(run: Path, cases: dict[str, dict[str, Any]]) -> str:
    """When the first case of a run was put to the agent, or else the name dimOS gave the run."""
    for case_id, row in cases.items():
        # A copied run has it here, and another benchmark where its results say.
        for path in (run / case_id / "trajectory.json", run / (row.get("trajectory") or case_id)):
            if path.is_file() and (steps := json.loads(path.read_text())["steps"]):
                return str(steps[0]["timestamp"])
    return run.name[:19] if re.match(r"run-\d{8}-\d{6}", run.name) else ""


def _side(row: dict[str, Any]) -> _Side:
    """How one run of a case ended, from its line in the results and from its recording."""
    if not row:
        return _Side("", "not run", "run this case both times.")
    answer, path = row.get("operator_answer"), row.get("recording", "")
    if answer == OperatorAnswer.UNKNOWN:
        return _Side("", "not measured, the operator couldn't tell", "run it again.")
    if row["error"]:
        said = f"not measured, an error stopped it: {' '.join(row['error'].split())}"
        return _Side("", said, "clear the error, then run it again.")
    helped = answer == OperatorAnswer.WITH_HELP
    outcome = "finished with help" if helped else "passed" if row["passed"] else "missed"
    score = min(row["score"], 0.99)  # a near miss is no full score
    part = f" (score {score:.2f})" if not row["passed"] and score >= 0.005 else ""
    side = _Side(outcome, outcome + (", the operator said" if answer else part))
    if path is None:
        return side  # a question about an old recording, which has no robot and no setup
    needed = bool(row.get("graded_bodies"))
    why, problem = [], "its results name no recording"
    try:
        if path:
            with SqliteStore(path=path, read_only=True) as store:
                why = _read(store, row, side)
            more = "its recording covers more than this case (attach=True)"
            problem = more if row.get("attached") else ""
            needed = False
    except FileNotFoundError:
        problem = f"its recording is gone: {path}"
    except (sqlite3.DatabaseError, ImportError, AttributeError, ValueError):
        # Damaged, or recorded by a dimOS with message types that this one does not have.
        problem = f"its recording cannot be read: {path}"
    # A pass or a part score had its readings; a 0 is also what a lost reading scores.
    if needed and not (row["passed"] or row["score"]):
        why = [f"it scored 0 and {problem}"]
    if why and not answer:
        side.said = f"not measured, {_names(why)}"
        side.fix = "check tracking or the recording, then run it again."
    return _Side(outcome, side.said, side.fix, gap=problem) if problem else side


def _read(store: SqliteStore, row: dict[str, Any], side: _Side) -> list[str]:
    """Add what the recording shows, and return why the score may not rest on it."""
    records, states = (
        list(store.streams[name]) if name in store.streams else []
        for name in ("body_poses", JOINTS)
    )
    clock, ticks = _clock(records), _clock(states)
    if apart := bool(records) and _set_back(states) and not _set_back(records):
        # The objects have a clock of their own, as in a simulator, and nobody knows since when the
        # other was wrong. So the joints cannot tell where the objects were as the robot moved.
        states, ticks = [], ticks[:0]
    both = sorted([*clock, *ticks]) or [math.nan]
    side.gap, began, stopped, ended, window = _robot(states, ticks, both)
    if apart:
        side.gap = "the computer's clock was set back during the recording"
    moved = math.nan if side.gap else began
    # Use the first quarter second as a fallback for cameras that start after the joints.
    _look(store, max(both[0] + MOVE_WINDOW_S, window), side.views)
    seen: dict[str, dict[int, Transform]] = {}
    for index, record in enumerate(records):
        for pose in record.data.transforms:
            if is_finite_pose(pose.translation, pose.rotation):
                seen.setdefault(pose.child_frame_id, {})[index] = pose
    if not seen and side.gap != STILL:
        side.gap = "no object positions recorded (body_poses)"
    side.seen, side.graded = set(seen), row.get("graded_bodies", [])
    # The recording starts before the agent does and ends once the robot is at rest.
    lasted = max(row["agent_duration_s"], row.get("settled_s", 0.0))
    short = lasted - (both[-1] - both[0])
    step = np.median(np.diff(clock)) if len(clock) > 1 else 0.0  # of the tracker
    lost = dict.fromkeys(side.graded, "no reading of {}")
    for body, poses in seen.items():
        if row.get("attached") and body in row.get("missing_bodies", ()):
            continue  # a later case supplied this reading
        lost[body] = ""
        if row.get("attached"):
            continue  # what happened to it in another case is no reason to doubt this one
        first, last = min(poses), max(poses)
        rest = both[-1] - clock[last]
        if short > SETTLE_S:  # and nobody knows at which end
            lost[body] = f"the recording is {short:.1f} s shorter than the run"
        elif rest > SETTLE_S or clock[-1] - clock[last] > MOVE_WINDOW_S:
            # It may have left the view as it fell.
            lost[body] = f"tracking of {{}} stopped {rest:.1f} s before the end"
        elif clock[last] < ended and (last < len(records) - 1 or rest > 1.5 * step):
            # A part can drop in the moment before. But if the time ran out as the robot moved, a
            # tracker that is slower than the joints had not come to its next reading.
            lost[body] = "the last reading of {} came before the robot stopped moving"
        elif sum(records[index].ts >= records[last].ts for index in poses) > 1:
            lost[body] = "the clock stopped or jumped back, so the last reading of {} is uncertain"
        elif not row["passed"] and clock[first] > began:
            # It may have been lifted before anyone saw it. A pass that rose since then did rise.
            lost[body] = "no reading of {} before the robot moved"

        before = max((index for index in poses if clock[index] <= moved), default=first)
        rise = 1000 * (poses[before].translation.z - poses[first].translation.z)
        if row["passed"] and rise > TREMBLE[0] and not lost[body]:
            lost[body] = f"{{}} rose {rise:.1f} mm before the robot moved, which may have counted"
        if 0 <= moved - clock[before] <= SETTLE_S:
            side.start[body] = poses[before]

        # From the last reading within a second of the stop. If the part was hidden then, from the
        # one before that: a hand that pushes a part in also hides it.
        known = max((index for index in poses if clock[index] < stopped + SETTLE_S), default=first)
        if side.gap == STILL:
            # What spawned in the air settles straight down. Anything else was moved.
            far_mm, turned = _apart(poses[first], poses[last])
            up_mm = 1000 * (poses[last].translation.z - poses[first].translation.z)
            if up_mm > 0 or _amount((math.sqrt(max(far_mm**2 - up_mm**2, 0.0)), turned), TREMBLE):
                known = first
        far = _amount(_apart(poses[known], poses[last]), SAME_PLACE)
        if far and body in (side.graded or seen):
            settled = [index for index in poses if index >= known]
            path, times = [poses[index] for index in settled], clock[settled]
            # Any two readings within a second, or neighbours across a longer gap if hidden.
            ends = times.searchsorted(times + SETTLE_S, "right")
            if any(
                _amount(_apart(path[i], other), TREMBLE)
                for i, end in enumerate(ends)
                for other in path[i + 1 : max(i + 2, end)]
            ):
                # It left when it got nearer to where it ended. Before, it may only have swung.
                nearer = [sum(_apart(path[0], at)) >= sum(_apart(at, path[-1])) for at in path]
                when = f", seen {times[nearer.index(True)] - stopped:.1f} s after the robot stopped"
                side.late.append(f"{body} moved {far}" + when * (side.gap != STILL))
    return list(dict.fromkeys(lost[body].format(body) for body in side.graded if lost[body]))


def _set_back(records: list[Any]) -> bool:
    return any(then.ts < now.ts for now, then in pairwise(records))


def _clock(records: list[Any]) -> Times:
    """When each reading was saved, with the computer's jumps back in time taken out."""
    stamps = np.array([record.ts for record in records])
    if not records:
        return stamps
    steady = np.diff(stamps, prepend=stamps[0]).clip(min=0.0).cumsum()
    # Right at its latest, so that streams line up whether or not they saw the jump.
    return np.asarray(steady + (stamps - steady)[stamps.argmax()])


def _robot(
    states: list[Any], clock: Times, both: list[float]
) -> tuple[str, float, float, float, float]:
    """Start problem, last still sample, stop, tracking deadline and camera cutoff."""
    unknown = f"robot joints were not recorded for over a second ({JOINTS})"
    names = {name for state in states for name in state.data.name}
    if not names:
        return unknown, math.nan, math.inf, -math.inf, math.nan
    # From positions, because some drivers report no speeds.
    read = [dict(zip(state.data.name, state.data.position, strict=False)) for state in states]
    at = np.array([[joints.get(name, math.nan) for name in names] for joints in read])
    known = np.isfinite(at)
    gap = max(np.diff(clock[joint], prepend=both[0], append=both[-1]).max() for joint in known.T)
    # A joint that is missing from a reading is where it was before.
    rows = np.where(known, np.arange(len(at))[:, None], known.argmax(axis=0))
    at = np.take_along_axis(at, np.maximum.accumulate(rows), axis=0)
    ahead = np.searchsorted(clock, clock + MOVE_WINDOW_S).clip(max=len(clock) - 1)
    swing = np.array([np.ptp(at[now : then + 1], axis=0) for now, then in enumerate(ahead)])
    rest = LiveEnvironmentConfig.model_fields["at_rest_rad_s"].default
    slow = rest * MOVE_WINDOW_S
    moving = np.flatnonzero((swing > slow).any(axis=1))

    def last_motion(index: int) -> float:
        # The last moving window can contain several smaller steps above the rest speed.
        window = slice(index, ahead[index] + 1)
        delta = np.abs(np.diff(at[window], axis=0))
        elapsed = np.diff(clock[window])
        steps = np.flatnonzero((delta > rest * elapsed[:, None]).any(axis=1))
        return float(clock[index + (steps[-1] if steps.size else 0) + 1])

    began, ended = math.nan, -math.inf
    if moving.size:
        began, ended = clock[moving[0]], last_motion(moving[-1])
    if gap > SETTLE_S:
        return unknown, began, math.inf, ended, math.nan
    span = np.ptp(at, axis=0)
    if (span <= slow).all():
        # By then, what spawned in the air has landed.
        return STILL, began, both[0], ended, math.nan
    why = "the recording does not show when the robot began to move"
    if not moving.size:  # it crept, too slowly for any window to show
        return why, began, math.inf, ended, math.nan
    moves = np.split(moving, np.flatnonzero(np.diff(clock[moving]) > SETTLE_S) + 1)
    # A gripper that snaps shut as the part slips out is not the robot still working. After a rest,
    # one joint alone goes less than a tenth of the way it went in the run.
    final = np.ptp(at[moves[-1][0] : ahead[moves[-1][-1]] + 1], axis=0)
    stopped = ended
    if len(moves) > 1 and (final > slow).sum() < 2 and (final <= span / 10).all():
        stopped = last_motion(moves[-2][-1])
    # Below the rest speed, an arm can still creep on with the part in its hand. It has stopped once
    # no two joints go further within a second. A gripper alone does that as a part slips out.
    for now in range(int(clock.searchsorted(stopped)), len(clock)):
        second = at[now : clock.searchsorted(clock[now] + SETTLE_S, "right")]
        if (np.ptp(second, axis=0) > CREEP_RAD).sum() < 2:
            stopped = float(clock[now])
            break
    # NaN where the driver reports no speeds. The coordinator makes 0 of that.
    read = [dict(zip(state.data.name, state.data.velocity or (), strict=False)) for state in states]
    speeds = np.abs([[joints.get(name, math.nan) for name in names] for joints in read])
    # A robot that moves at once was still at the first reading if the drivers of the joints that
    # move then say so, and do report speeds.
    says_still = (speeds[0] <= rest) & (speeds > rest).any(axis=0)
    still = moving[0] or says_still[swing[0] > slow].all()
    window = began if still else math.nan
    if still:
        # Keep photos at the window start. The last sample before the first step still shows
        # the setup, even when the step is smaller than the motion threshold.
        start = moving[0]
        delta = np.diff(at[start : ahead[start] + 1], axis=0)
        first_step = np.flatnonzero((np.abs(delta) > 0).any(axis=1))[0]
        began = clock[start + first_step]
    # Tracking must cover both the arm's creep and any later gripper step.
    return "" if still else why, began, stopped, max(ended, stopped), window


def _look(store: SqliteStore, until: float, views: dict[str, NDArray[Any]]) -> None:
    """Add each camera's last picture until then. One that came later does not show the start.

    Without joints or object positions, as on a Go2, that time is NaN. Then its first has to do, if
    that came within a quarter second of the first of any camera.
    """
    taken: dict[str, float] = {}
    for name in store.list_streams():
        try:
            stream = store.streams[name]
            if issubclass(stream.data_type or object, Image | CompressedImage):
                frames = list(stream)
                clock = _clock(frames)
                in_time = 1 if math.isnan(until) else int((clock <= until).sum())
                for frame, when in list(zip(frames, clock, strict=True))[:in_time][-1:]:
                    picture = frame.data if isinstance(frame.data, Image) else frame.data.decode()
                    if picture.format not in (ImageFormat.DEPTH, ImageFormat.DEPTH16):
                        views[name], taken[name] = picture.to_bgr().data, when
        except Exception:
            continue  # a damaged picture, or a type of message that this computer does not have
    if math.isnan(until):
        for name, when in taken.items():
            if when > min(taken.values()) + MOVE_WINDOW_S:
                del views[name]  # the robot may have been on its way


def _save_photo(path: Path, *sides: _Side) -> list[str]:
    """Show the start as the cameras saw it, one row for each."""
    unsaved = [f"{UNSAVED} {path.parent}"]
    try:
        import cv2  # Only needed to render the photo.
    except ImportError:
        return unsaved

    cameras = sorted(sides[0].views | sides[1].views)
    height, width = np.max([view.shape[:2] for side in sides for view in side.views.values()], 0)
    sheet = np.zeros((len(cameras), LABEL_PX + height, 2, width, 3), np.uint8)
    for row, camera in enumerate(cameras):
        for column, side in enumerate(sides):
            cell = sheet[row, :, column]
            view = side.views.get(camera, cell[:0])
            cell[LABEL_PX : LABEL_PX + len(view), : view.shape[1]] = view
            label = f"{('BEFORE', 'AFTER')[column]} {camera}{'' if len(view) else ': no picture'}"
            cv2.putText(cell, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255))
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        saved = cv2.imwrite(str(path), sheet.reshape(-1, 2 * width, 3))
    except OSError:
        saved = False
    return [SIDES, str(path)] if saved else unsaved


def _compare(earlier: _Side, later: _Side) -> tuple[Group, dict[str, list[str]]]:
    """The group a case belongs to, and what to say about it."""
    was, now = earlier.outcome == "passed", later.outcome == "passed"
    both = {
        body: _apart(start, later.start[body])
        for body, start in earlier.start.items()
        if body in later.start
    }
    moved = {body: far for body, shift in both.items() if (far := _amount(shift, SAME_PLACE))}
    if moved:
        # Told on the line of the run that missed, or of the later one if both ended alike.
        missed, reference = (earlier, "later") if now and not was else (later, "earlier")
        shifts = _names([f"{body} started {far}" for body, far in moved.items()])
        they = "it" if len(moved) == 1 else "they"
        missed.said += f". {shifts} from where {they} started in the {reference} run"
    said: dict[str, list[str]] = {"": [], "Before:": [earlier.said], "After:": [later.said]}
    if fixes := sorted({earlier.fix, later.fix} - {""}):
        fixes += [f"{WAIT}: a run without a reading is not a miss."] * bool(later.fix)
        return Group.UNMEASURED, said | {"Next:": fixes}

    used = {*earlier.graded, *later.graded}
    notes, late, unread = [], [], False
    for run, side in (("Earlier", earlier), ("Later", later)):
        lacks = sorted((earlier.seen | later.seen) - side.start.keys())
        if lacks and not side.gap:  # of an object, not of the whole recording
            unread |= bool(used.intersection(lacks))  # a spare part does not change the score
            side.gap = f"no reading of {_names(lacks)} in the second before the robot moved"
        if side.gap:
            notes.append(f"{run} run: {side.gap}")
        # A part that started elsewhere explains the miss. What it did after that would hide it.
        if not moved or side.outcome == "passed":
            late += [f"{run} run: {text}" for text in side.late]
    late_pass = (now and later.late) or (was and earlier.late)
    if was and now and not late_pass:
        # Joints or objects that neither run has are how the suite is recorded, and no news.
        blind = later.gap and (unread or later.gap != earlier.gap)
        news = moved.keys() & (used or moved) or blind
        group = Group.APART if news else Group.UNCHANGED
    elif unread or (was and not now and (earlier.late or earlier.gap == STILL != later.gap)):
        group = Group.UNMEASURED
    elif now:
        group = Group.UNSURE if moved or notes or late_pass else Group.FIXED
    elif later.outcome == "finished with help":
        group = Group.HELPED if was else Group.STILL_HELPED
    else:
        group = Group.BROKE if was else Group.FAILS

    if later.gap == STILL:
        head = STILL.upper()
        then = ["check the emergency stop, that the arm is enabled, the command and joint driver."]
        then += ["Do not credit the robot for that pass."] * now
    elif earlier.gap == STILL:
        head, then = WAS_STILL, ["repeat the earlier run, where the robot did nothing."]
        then += ["Do not credit your change for this pass until then."] * now
    elif moved:
        head, rest = MOVED, "Leave the motion alone for now."
        if used and not moved.keys() & used:
            rest = f"The score only uses {_names(sorted(used))}, so check the motion or policy too."
        then = [f"find out what moved {_names([*moved])}. {rest}"]
        if now and not was:
            then.append("Do not credit your change for this pass: the start was different.")
    elif unread or (notes and not late_pass):
        head, look = UNSEEN, "check by eye that every part is back where it was"
        if unread or JOINTS in "".join(notes):
            part = "the joint driver" if JOINTS in "".join(notes) else "tracking"
            look = f"check {part} or the recorder, then repeat both runs"
        then = [f"{look}. {WAIT}."]
    elif late_pass or (was and later.late):
        head, then = LATE, ["find out why: it may have slipped, dropped or been pushed."]
        which = "that" if later.late or not now else "the earlier"
        then += [f"Do not credit the robot for {which} pass."] * bool(late_pass)
    else:
        part = "motion or policy" if both else "agent or its model"
        look = f"the {part} may be the reason." if now else f"check the {part}."
        then = [look, f"{CHANCE}, so repeat both before you decide."]
        if not both:
            return group, said | {"Next:": then}
        head, notes = "OBJECTS STARTED IN THE SAME PLACE", [SAME]
        if earlier.views and later.views:
            then[0] = f"If not, {look}"
            then.insert(
                0,
                "see in the photos if the camera or the light changed. The objects do not show it.",
            )
        if not was and not now:
            then = ["compare with a run that passed. These two started alike and cannot show why."]
    return group, said | {"": [head, *notes, *late], "Next:": then}


def _apart(one: Transform, other: Transform) -> Shift:
    """Millimetres and degrees between two poses."""
    turned = math.degrees(one.rotation.angle_to(other.rotation))
    return 1000 * one.translation.distance(other.translation), turned


def _amount(shift: Shift, limit: Shift) -> str:
    """How far something shifted, e.g. ``18.0 mm and 3.2 degrees``. Empty within the limit."""
    units = zip(shift, limit, ("mm", "degrees"), strict=True)
    return _names([f"{far:.1f} {unit}" for far, most, unit in units if far > most])


def _names(parts: list[str]) -> str:
    parts = parts[:6] + [f"{len(parts) - 6} more"] * (len(parts) > 6)
    return " and ".join(filter(None, (", ".join(parts[:-1]), *parts[-1:])))
